"""Blocos CRTP sintéticos, sem rádio nem processos de simulação."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from estagio import formacao, voo
from estagio.config import C
from estagio.drone import Drone, SUPERVISOR_TOMBADO, SUPERVISOR_TRAVADO
from estagio.ponte import Ponte


class SupervisaoLighthouse(TestCase):
    def setUp(self):
        tempo = patch("estagio.drone.time.monotonic", return_value=0.0)
        self.agora = tempo.start()
        self.addCleanup(tempo.stop)
        d = self.d = Drone.__new__(Drone)
        d.tem_lighthouse, d.simulado = True, False
        d.conexao_perdida = d.em_emergencia = d.estimador_saltou = False
        d._anterior = d._t_anterior = d.leitura_lh = None
        d._desvios, d._contagem = [], {}
        d.dados = {"pm.vbat": 4., "pm.state": 0, "stabilizer.thrust": 0.,
                   "stateEstimate.roll": 0., "stateEstimate.pitch": 0., "stateEstimate.yaw": 0.}
        self.desde = [{}]
        self.pose(0)
        self.lh(0, 3)

    def pose(self, ms, x=0.):
        self.agora.return_value = ms / 1000
        self.d._chegou(ms, {"stateEstimate.x": x, "stateEstimate.y": 0., "stateEstimate.z": 0.5},
                       SimpleNamespace(name="estagio0"))

    def lh(self, ms, mascara, timestamp=None, sync=1, supervisor=0):
        self.agora.return_value = ms / 1000
        self.d._chegou(ms if timestamp is None else timestamp, {
            "lighthouse.bsActive": mascara, "lighthouse.comSync": sync, "supervisor.info": supervisor,
        }, SimpleNamespace(name="estagio1"))

    def conferir(self):
        formacao._conferir([self.d], 0, None, self.desde, [0])

    def test_atraso_nao_confirma_perda_e_pousa_sem_descida_as_cegas(self):
        limite = int(round(C.envelope.radio_silencio_max * 1000))
        for inicio, mascara in ((0, 3), (limite + 100, 0)):
            with self.subTest(mascara=mascara):
                self.lh(inicio + 50, mascara)
                self.pose(inicio + 50 + limite - 50)
                self.conferir()
                self.pose(inicio + 50 + limite + 10)
                with self.assertRaisesRegex(voo.Parar, "telemetria Lighthouse") as erro:
                    self.conferir()
                self.assertFalse(erro.exception.as_cegas)
                self.assertFalse(self.d.lighthouse_perdido)
                self.assertFalse(self.d.radio_mudo)
                self.lh(inicio + 50 + limite + 20, 3)
                self.conferir()

    def test_bloco_de_taxas_nao_mantem_pose_nem_lighthouse_ativos(self):
        limite = int(round(C.envelope.radio_silencio_max * 1000))
        agora_ms = 50 + limite + 50
        self.lh(50, 0)
        self.agora.return_value = agora_ms / 1000
        self.d._chegou(agora_ms, {"lighthouse.posRt": 0}, SimpleNamespace(name="estagio2"))
        self.assertFalse(self.d.radio_mudo)
        self.assertFalse(self.d.lighthouse_perdido)
        with self.assertRaisesRegex(voo.Parar, "telemetria de posição") as erro:
            self.conferir()
        self.assertFalse(erro.exception.as_cegas)
        self.pose(agora_ms + 10)
        with self.assertRaisesRegex(voo.Parar, "telemetria Lighthouse"):
            self.conferir()
        self.lh(agora_ms + 20, 0)
        self.conferir()

    def test_retorno_da_estacao_interrompe_contagem_de_zero(self):
        for ms in (50, 100, 150, 200):
            self.lh(ms, 0)
            self.conferir()
        self.lh(250, 1)
        self.pose(300)
        self.lh(300, 0)
        self.conferir()
        self.assertEqual(self.d.leitura_lh.sem_estacao_ms, 0)

    def test_perda_confirmada_no_tempo_do_drone_e_respostas_do_hover_e_formacao(self):
        # A fila aumenta 30 ms no fim. O PC já passou de 800 ms quando o drone chega a 799 ms.
        for ms in range(50, 850, 50):
            self.pose(ms)
            self.lh(ms, 0)
            self.conferir()
        self.pose(879)
        self.lh(879, 0, timestamp=849)
        self.assertEqual(self.d.leitura_lh.sem_estacao_ms, 799)
        self.conferir()
        voo._conferir(self.d, self.d.posicao, self.desde[0], [0])
        self.lh(880, 0, timestamp=850)
        with self.assertRaisesRegex(voo.Parar, "zero por 800 ms") as erro:
            self.conferir()
        self.assertTrue(erro.exception.as_cegas)
        with self.assertRaisesRegex(voo.Parar, "zero por 800 ms") as hover:
            voo._conferir(self.d, self.d.posicao, {}, [0])
        self.assertFalse(hover.exception.as_cegas)
        self.lh(930, 0, timestamp=900)
        with self.assertRaisesRegex(voo.Parar, "zero por 850 ms"):
            self.conferir()

    def test_perda_parcial_continua_ate_o_limite(self):
        limite = int(round(C.lighthouse.ausente_max * 1000))
        for ms in range(50, limite + 50, 50):
            self.pose(ms)
            self.lh(ms, 1)
            self.conferir()
        self.pose(limite + 79)
        self.lh(limite + 79, 1, timestamp=limite + 49)
        self.assertEqual(self.d.leitura_lh.sem_minimo_ms, limite - 1)
        self.conferir()
        self.pose(limite + 80)
        self.lh(limite + 80, 1, timestamp=limite + 50)
        with self.assertRaisesRegex(voo.Parar, "1 de 2") as erro:
            self.conferir()
        self.assertFalse(erro.exception.as_cegas)

    def test_alternancia_parcial_e_zero_pousa_no_limite_e_recuperacao_zera(self):
        limite = int(round(C.lighthouse.ausente_max * 1000))
        for ms in range(50, 50 + limite, 50):
            self.pose(ms)
            self.lh(ms, 1 if (ms // 50) % 2 else 0)
            self.conferir()
        self.pose(50 + limite)
        self.lh(50 + limite, 0)
        with self.assertRaisesRegex(voo.Parar, f"menos de 2 estações há {C.lighthouse.ausente_max:.1f} s") as erro:
            self.conferir()
        self.assertFalse(erro.exception.as_cegas)
        # Recuperar as duas estações reinicia tanto a contagem parcial quanto a de zero.
        t = 50 + limite + 50
        self.pose(t)
        self.lh(t, 3)
        self.conferir()
        self.assertEqual(self.d.leitura_lh.sem_minimo_ms, 0)
        self.assertEqual(self.d.leitura_lh.sem_estacao_ms, 0)
        for ms in range(t + 50, t + 50 + limite, 50):
            self.pose(ms)
            self.lh(ms, 1)
            self.conferir()
        self.pose(t + 50 + limite)
        self.lh(t + 50 + limite, 1)
        with self.assertRaisesRegex(voo.Parar, "1 de 2") as erro:
            self.conferir()
        self.assertFalse(erro.exception.as_cegas)

    def test_pacote_repetido_ou_antigo_nao_renova_bloco(self):
        self.lh(50, 3)
        self.lh(245, 0, timestamp=50)
        self.lh(255, 0, timestamp=20)
        self.assertEqual(self.d.estacoes, 2)
        self.assertEqual(self.d.leitura_lh.recebido, .05)

    def test_repeticao_apos_silencio_nao_revalida_estacoes_nem_pose(self):
        limite = int(round(C.envelope.radio_silencio_max * 1000))
        self.pose(100)
        self.lh(100, 0)
        t = 100 + limite + 10
        self.lh(t, 3, timestamp=100)
        self.agora.return_value = (t + 10) / 1000
        self.d._chegou(100, {"stateEstimate.x": 0.}, SimpleNamespace(name="estagio0"))
        self.assertTrue(self.d.radio_mudo)
        self.assertEqual(self.d.instante_pose, .1)
        self.assertEqual(self.d.estacoes, 0)

    def test_volta_do_timestamp_de_24_bits_e_lacuna(self):
        limite = int(round(C.envelope.radio_silencio_max * 1000))
        self.d.leitura_lh = None
        self.lh(50, 0, timestamp=(1 << 24) - 100)
        for ms in range(150, 850, 100):
            self.lh(ms, 0, timestamp=ms - 150)
            self.assertFalse(self.d.lighthouse_perdido)
        self.lh(850, 0, timestamp=700)
        self.assertTrue(self.d.lighthouse_perdido)
        self.lh(850 + limite + 50, 0, timestamp=1050)
        self.assertFalse(self.d.lighthouse_perdido)

    def test_pose_parada_e_radio_mudo_sao_distintos(self):
        limite = int(round(C.envelope.radio_silencio_max * 1000))
        t = limite + 10
        self.lh(t, 3)
        with self.assertRaisesRegex(voo.Parar, "telemetria de posição"):
            self.conferir()
        self.agora.return_value = (t + limite + 10) / 1000
        with self.assertRaisesRegex(voo.Parar, "sem dados do rádio"):
            self.conferir()

    def test_salto_e_falha_do_deck_nao_dependem_do_timeout(self):
        self.lh(50, 0, sync=0)
        with self.assertRaisesRegex(voo.Parar, "sincronismo UART") as erro:
            self.conferir()
        self.assertTrue(erro.exception.as_cegas)
        self.lh(100, 3)
        self.pose(100, x=1.)
        with self.assertRaisesRegex(voo.Parar, "saltou"):
            self.conferir()

    def test_ponte_anota_mudancas_do_supervisor_e_estacoes(self):
        saida = Mock()
        ponte = Ponte(saida, sim=False)
        vaga = next(iter(ponte.vagas.values()))
        vaga.drone = self.d
        ponte.registrar_diagnostico(vaga)
        ponte.registrar_diagnostico(vaga)
        saida.anotar.assert_called_once()
        self.lh(50, 0, supervisor=SUPERVISOR_TOMBADO)
        ponte.registrar_diagnostico(vaga)
        self.assertIn("bsActive=0x0000", saida.anotar.call_args.args[0])
        self.assertIn("supervisor=0x0020", saida.anotar.call_args.args[0])
        self.lh(100, 0, supervisor=SUPERVISOR_TRAVADO)
        ponte.registrar_diagnostico(vaga)
        self.assertIn("supervisor=0x0040", saida.anotar.call_args.args[0])

    def test_salto_implausivel_de_timestamp_nao_trava_pose_nem_envenena_enlace(self):
        import collections
        self.d._desvios = collections.deque(maxlen=2000)
        self.d._enlace_t0 = 0.0
        self.d._blocos = []
        self.d.enlace = {"latencia_ms": None, "atraso_ms": None, "registros": None, "ritmo": None,
                         "congestao": None, "qualidade": None}
        self.pose(20, x=0.1)
        self.pose(40, x=0.2)
        self.assertEqual(self.d._t_anterior, 40)

        # Pacote estagio0 corrompido com bit-flip +2^17 ms (+131072 ms) e velocidade NaN
        self.agora.return_value = 0.06
        self.d._chegou(
            40 + (1 << 17),
            {"stateEstimate.x": 9.9, "stateEstimate.y": 0.0, "stateEstimate.z": 0.5,
             "stateEstimate.vx": float("nan")},
            SimpleNamespace(name="estagio0"),
        )
        # Rejeitado: _t_anterior e dados não foram envenenados
        self.assertEqual(self.d._t_anterior, 40)
        self.assertAlmostEqual(self.d.posicao[0], 0.2)
        self.assertNotIn("stateEstimate.vx", self.d.dados)
        self.assertTrue(all(t_drone < 1.0 for _, t_drone in self.d._desvios))

        # Próximo pacote válido é aceito normalmente (sem 37 s de congelamento!)
        self.pose(80, x=0.25)
        self.assertEqual(self.d._t_anterior, 80)
        self.assertAlmostEqual(self.d.posicao[0], 0.25)
        self.d.medir_enlace()

        # Mesmo guard no estagio1 (Lighthouse): bit-flip +2^17 ms não trava leitura_lh.t_ms
        self.lh(100, 3)
        self.lh(120, 0, timestamp=100 + (1 << 17))
        self.assertEqual(self.d.leitura_lh.t_ms, 100)
        self.assertEqual(self.d.estacoes, 2)
        self.lh(150, 1)
        self.assertEqual(self.d.leitura_lh.t_ms, 150)
        self.assertEqual(self.d.estacoes, 1)
