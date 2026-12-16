"""Crash do rádio depois do pouso, diagnóstico por dongle e resiliência JSON da ponte."""
import io
import json
import os
import threading
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from estagio import config, enlace, radio
from estagio.ponte import Ponte, Saida


class RadioPosPousoTest(TestCase):
    def setUp(self):
        radio.limpar_falhas()
        enlace.limpar_cache_radios()
        self.ponte = Ponte(Mock(), sim=False)
        self.ponte.saida.caminho_registro = None
        for v in self.ponte.vagas.values():
            v.drone = SimpleNamespace(conexao_perdida=False)

    def tearDown(self):
        radio.limpar_falhas()
        enlace.limpar_cache_radios()

    def pousar(self):
        self.ponte._em_voo = True
        with patch.object(enlace, "radio_presente", return_value=True):
            self.ponte.verificar_radio_pos_pouso()

    def test_quando_todas_as_ligacoes_de_radio_caem_registra_e_pede_reinicio(self):
        self.pousar()
        self.assertIsNotNone(self.ponte._pos_pouso)
        for v in self.ponte.vagas.values():
            v.drone.conexao_perdida = True
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", return_value=True):
                self.ponte.verificar_radio_pos_pouso()
            incidente = (Path(tmp) / "incidentes_radio.log").read_text()
        self.assertIn("todas as ligações de rádio caíram depois do pouso: cf1, cf2, cf3", incidente)
        self.assertIn(str(self.ponte.vagas["cf1"].uri), incidente)
        self.assertTrue(self.ponte.encerrar.is_set())
        self.assertTrue(self.ponte._parar_telemetria.is_set())
        reinicios = [c.args[0] for c in self.ponte.saida.call_args_list
                     if c.args and isinstance(c.args[0], dict) and c.args[0].get("ev") == "reiniciar"]
        self.assertEqual(len(reinicios), 1)
        self.assertEqual(reinicios[0]["drones"], ["cf1", "cf2", "cf3"])
        self.assertTrue(reinicios[0]["arquivo"].endswith("incidentes_radio.log"))
        logs = [c.args[0]["texto"] for c in self.ponte.saida.call_args_list
                if c.args and isinstance(c.args[0], dict) and c.args[0].get("ev") == "log"
                and c.args[0].get("nivel") == "erro"]
        self.assertTrue(any("reiniciando a ponte automaticamente" in t for t in logs))

    def test_drone_que_perde_o_radio_no_pouso_continua_no_monitoramento(self):
        self.ponte.vagas["cf1"].pedidos = [0]
        with patch.object(enlace, "radio_presente", return_value=True):
            self.ponte.verificar_radio_pos_pouso()          # voando: guarda a URI do cf1
        self.ponte.vagas["cf1"].pedidos = None
        self.ponte.vagas["cf1"].drone.conexao_perdida = True  # caiu antes de o voo terminar
        with patch.object(enlace, "radio_presente", return_value=True):
            self.ponte.verificar_radio_pos_pouso()
        self.assertIn("cf1", self.ponte._pos_pouso["drones"])

    def test_falha_usb_do_crazyradio_depois_do_pouso_dispara_reinicio(self):
        self.pousar()
        radio.registrar_falha(1, OSError("Input/Output Error"))
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", return_value=True):
                self.ponte.verificar_radio_pos_pouso()
            incidente = (Path(tmp) / "incidentes_radio.log").read_text()
        self.assertIn("Crazyradio 1 falhou depois do pouso: Input/Output Error", incidente)
        self.assertTrue(self.ponte.encerrar.is_set())

    def test_erro_de_abertura_do_radio_depois_do_pouso_dispara_reinicio(self):
        self.pousar()
        self.ponte._nota_erro_radio(
            "radio://0/80/2M/E7E7E7E702 não respondeu (Couldn't load link driver: [Errno 5] Input/Output Error)."
        )
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", return_value=True):
                self.ponte.verificar_radio_pos_pouso()
            self.assertIn("Couldn't load link driver", (Path(tmp) / "incidentes_radio.log").read_text())
        self.assertTrue(self.ponte.encerrar.is_set())

    def test_nao_dispara_durante_o_voo_nem_por_desconexao_intencional(self):
        self.ponte.vagas["cf1"].pedidos = [0]
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", return_value=True):
                self.ponte._nota_erro_radio("Couldn't load link driver: [Errno 5] Input/Output Error")
                self.ponte.verificar_radio_pos_pouso()
                self.assertFalse(self.ponte.encerrar.is_set())
        self.ponte.vagas["cf1"].pedidos = None
        self.pousar()
        for v in self.ponte.vagas.values():
            v.drone = None
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", return_value=True):
                self.ponte.verificar_radio_pos_pouso()
            self.assertFalse((Path(tmp) / "incidentes_radio.log").exists())
        self.assertFalse(self.ponte.encerrar.is_set())

    def test_dongle_0_com_erro_nao_esconde_dongle_1(self):
        class DevFalho:
            @property
            def serial_number(self):
                raise OSError("[Errno 5] Input/Output Error")

        class DevOk:
            serial_number = "SER-DONGLE-1"

        with patch("cflib.drivers.crazyradio._find_devices", return_value=[DevFalho(), DevOk()]):
            diag = enlace.diagnostico_radios()
            self.assertEqual(diag["disponiveis"], ["SER-DONGLE-1"])
            self.assertEqual(len(diag["falhos"]), 1)
            self.assertEqual(diag["falhos"][0]["id"], 0)
            self.assertIn("Input/Output Error", diag["falhos"][0]["erro"])
            self.assertTrue(enlace.radio_presente())
            self.assertFalse(enlace.radio_presente(0))
            self.assertTrue(enlace.radio_presente(1))
            self.assertEqual(enlace.radios_disponiveis(), ["SER-DONGLE-1"])

            # cf1 usa radio://0/... (falho), cf2 usa radio://1/... (saudável)
            erro_cf1 = self.ponte._sem_enlace(self.ponte.vagas["cf1"])
            self.assertIsNotNone(erro_cf1)
            self.assertIn("Crazyradio 0", erro_cf1)
            self.assertIn("Input/Output Error", erro_cf1)
            self.assertIsNone(self.ponte._sem_enlace(self.ponte.vagas["cf2"]))

    def test_pronto_e_estado_emitem_radio_presente_e_radios(self):
        for v in self.ponte.vagas.values():
            v.drone = None
        self.ponte._radio_presente = True
        self.ponte._radios = ["SER-A", "SER-B"]
        self.ponte.pronto()
        self.ponte._emitir_estado()
        eventos = [c.args[0] for c in self.ponte.saida.call_args_list]
        pronto = next(e for e in eventos if e["ev"] == "pronto")
        estado = next(e for e in eventos if e["ev"] == "estado")
        self.assertIs(pronto["radio_presente"], True)
        self.assertEqual(pronto["radios"], ["SER-A", "SER-B"])
        self.assertIs(estado["radio_presente"], True)
        self.assertEqual(estado["radios"], ["SER-A", "SER-B"])

        ponte_sim = Ponte(Mock(), sim=True)
        ponte_sim.pronto()
        ponte_sim._emitir_estado()
        eventos_sim = [c.args[0] for c in ponte_sim.saida.call_args_list]
        self.assertIsNone(next(e for e in eventos_sim if e["ev"] == "pronto")["radio_presente"])
        self.assertEqual(next(e for e in eventos_sim if e["ev"] == "estado")["radios"], [])

    def test_saida_sanitiza_nan_inf_e_numpy_com_allow_nan_false(self):
        r_fd, w_fd = os.pipe()
        saida = Saida(w_fd)
        try:
            saida({
                "ev": "estado",
                "t": float("nan"),
                "inf": float("inf"),
                "ninf": float("-inf"),
                "np_nan": np.float64(np.nan),
                "np_int": np.int64(7),
                "np_arr": np.array([1.25, np.inf, -2.5]),
            })
        finally:
            saida._arquivo.close()
        with os.fdopen(r_fd, "r", encoding="utf8") as leitor:
            linha = leitor.readline()
        self.assertNotIn("NaN", linha)
        self.assertNotIn("Infinity", linha)

        def rejeitar_constante(token):
            raise AssertionError(f"JSON fora do padrão: {token}")

        dado = json.loads(linha, parse_constant=rejeitar_constante)
        self.assertIsNone(dado["t"])
        self.assertIsNone(dado["inf"])
        self.assertIsNone(dado["ninf"])
        self.assertIsNone(dado["np_nan"])
        self.assertEqual(dado["np_int"], 7)
        self.assertEqual(dado["np_arr"], [1.25, None, -2.5])

    def test_estado_de_e_formacao_nao_emitem_null_dentro_de_vetor_fixo(self):
        v = self.ponte.vagas["cf1"]
        v.drone = SimpleNamespace(
            conexao_perdida=False,
            posicao=np.array([0.1, 0.2, 0.5]),
            velocidade=np.array([0.0, float("nan"), 0.0]),
            atitude=np.array([0.0, 0.0, float("inf")]),
            bateria=4.0,
            dados={"pm.state": 0},
            estacoes_mascara=3,
            taxas_estacoes=[120.0, float("nan")],
            lighthouse_status=2,
            supervisor_info=9,
            empuxo=15000.0,
            motores_pwm=np.array([1000.0, float("nan"), 1100.0, 1200.0]),
            radio_mudo=False,
            enlace={"latencia_ms": 5.0, "atraso_ms": float("nan")},
        )
        est = self.ponte.estado_de(v)
        self.assertEqual(est["pos"], [0.1, 0.2, 0.5])
        self.assertIsNone(est["vel"])
        self.assertIsNone(est["att"])
        self.assertIsNone(est["taxas"])
        self.assertEqual(est["motores"], [1000.0, None, 1100.0, 1200.0])
        self.assertIsNone(est["enlace"]["atraso_ms"])

        self.ponte.formacao = {
            "vagas": [v],
            "progresso": {
                "trajetoria": "circulo",
                "forma": "triangulo",
                "fase": "trajetória",
                "t": 1.0,
                "duracao": 10.0,
                "ref": np.array([0.1, float("nan"), 0.5]),
                "centro_area": np.array([0.0, 0.0, 0.5]),
                "area": np.array([1.5, float("inf")]),
                "erros": [0.05, float("nan")],
                "distancia_min": 50.0,
                "caminho": [np.array([0.0, 0.0, 0.5]), np.array([float("nan"), 0.0, 0.5])],
            },
        }
        ef = self.ponte.estado_formacao()
        self.assertIsNone(ef["ref"])
        self.assertEqual(ef["centro_area"], [0.0, 0.0, 0.5])
        self.assertIsNone(ef["area"])
        self.assertEqual(ef["erros"], [0.05, None])
        refs = [c.args[0] for c in self.ponte.saida.call_args_list if c.args[0].get("ev") == "referencia"]
        self.assertEqual(refs[-1]["caminho"], [[0.0, 0.0, 0.5]])

    def test_telemetria_nao_morre_se_estado_falhar(self):
        for v in self.ponte.vagas.values():
            v.drone = None
        self.addCleanup(self.ponte._parar_telemetria.set)
        emitidos = threading.Event()
        chamadas = {"n": 0}
        original_estado_de = self.ponte.estado_de

        def estado_instavel(v):
            chamadas["n"] += 1
            if chamadas["n"] == 1:
                raise RuntimeError("falha simulada na serialização")
            return original_estado_de(v)

        def registrar_saida(ev):
            if ev.get("ev") == "estado":
                emitidos.set()
                self.ponte._parar_telemetria.set()

        self.ponte.saida = Mock(side_effect=registrar_saida)
        with patch.object(self.ponte, "estado_de", side_effect=estado_instavel), \
                patch("sys.stderr", new_callable=io.StringIO) as err:
            t = threading.Thread(target=self.ponte.telemetria, daemon=True)
            t.start()
            self.assertTrue(emitidos.wait(timeout=2.0))
            t.join(timeout=1.0)
            self.assertFalse(t.is_alive())
            self.assertIn("falha simulada na serialização", err.getvalue())
        self.assertTrue(self.ponte.saida.anotar.called)

    def test_verificar_radio_pos_pouso_usa_cache_quando_cabos_ativo(self):
        self.pousar()
        self.ponte._cabos_ativo = True
        self.ponte._radio_presente = True
        self.ponte._radios_diag = {
            "radios": [
                {"id": 0, "serial": None, "ok": False, "erro": "[Errno 5] Input/Output Error"},
                {"id": 1, "serial": "SER-1", "ok": True, "erro": None},
            ],
            "disponiveis": ["SER-1"],
            "falhos": [{"id": 0, "serial": None, "ok": False, "erro": "[Errno 5] Input/Output Error"}],
            "erro": None,
        }
        self.ponte._proxima_checagem_radio = 0.0
        with TemporaryDirectory() as tmp:
            with patch.object(config, "REGISTROS", Path(tmp)), \
                    patch.object(enlace, "radio_presente", side_effect=AssertionError("não pode consultar USB na telemetria")):
                self.ponte.verificar_radio_pos_pouso()
            incidente = (Path(tmp) / "incidentes_radio.log").read_text()
        self.assertIn("Crazyradio 0 falhou no USB depois do pouso", incidente)
        self.assertTrue(self.ponte.encerrar.is_set())

    def test_cache_por_porta_evita_reabrir_dongle_e_remove_ao_desconectar(self):
        leituras = {"d0": 0, "d1": 0}

        class DevContado:
            def __init__(self, chave, bus, address, serial):
                self._chave = chave
                self.bus = bus
                self.address = address
                self._serial = serial

            @property
            def serial_number(self):
                leituras[self._chave] += 1
                return self._serial

        d0 = DevContado("d0", 1, 5, "SER-0")
        d1 = DevContado("d1", 1, 6, "SER-1")
        with patch("cflib.drivers.crazyradio._find_devices", return_value=[d0, d1]) as achar, \
                patch("usb.util.dispose_resources") as liberar:
            diag1 = enlace.diagnostico_radios()
            diag2 = enlace.diagnostico_radios()
            self.assertEqual(diag1["disponiveis"], ["SER-0", "SER-1"])
            self.assertEqual(diag2["disponiveis"], ["SER-0", "SER-1"])
            # Serial lido só na primeira descoberta; segunda sondagem reutiliza o cache sem tocar no dongle
            self.assertEqual(leituras, {"d0": 1, "d1": 1})
            self.assertEqual(liberar.call_count, 2)

            # _sem_enlace enumera o USB uma única vez (sem dupla enumeração)
            achar.reset_mock()
            self.assertIsNone(self.ponte._sem_enlace(self.ponte.vagas["cf1"]))
            self.assertEqual(achar.call_count, 1)
            self.assertEqual(leituras, {"d0": 1, "d1": 1})

            # Invalidar só a porta do dongle 0 não mexe no cache do dongle 1
            enlace.invalidar_radio_porta(d0)
            enlace.diagnostico_radios()
            self.assertEqual(leituras, {"d0": 2, "d1": 1})

        # Ao desconectar o dongle 0 do USB, sua porta sai do cache; ao reconectar, é lida de novo
        with patch("cflib.drivers.crazyradio._find_devices", return_value=[d1]):
            diag_sem_0 = enlace.diagnostico_radios()
            self.assertEqual(diag_sem_0["disponiveis"], ["SER-1"])
            self.assertNotIn((1, 5), enlace._radios_por_porta)
            self.assertIn((1, 6), enlace._radios_por_porta)

        with patch("cflib.drivers.crazyradio._find_devices", return_value=[d0, d1]):
            enlace.diagnostico_radios()
            self.assertEqual(leituras, {"d0": 3, "d1": 1})
