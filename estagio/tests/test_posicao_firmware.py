"""Ensaios de formação sem abrir rádio. A cflib recebe somente posições ou velocidade de contingência."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from estagio import config, formacao, voo
from estagio.drone import Drone
from estagio.ponte import Ponte


class DroneDeTeste:
    simulado = True
    em_emergencia = supervisor_travado = radio_mudo = lighthouse_perdido = bateria_fraca = False
    motivo_telemetria = motivo_lighthouse_perdido = None
    tem_lighthouse = True
    estacoes = 2
    bateria = 4.0
    inclinacao = 0.0
    comandar_posicao = Drone.comandar_posicao
    comandar_descida = Drone.comandar_descida
    pousar = Drone.pousar

    def __init__(self, i, pos):
        self.uri = f"teste{i}"
        self.posicao = pos.copy()
        self.velocidade = np.zeros(3)
        self.atitude = [0.0, 0.0, np.radians(5 * i)]
        self.cf = Mock()
        self.cf.commander.send_position_setpoint.side_effect = self.seguir
        self.manter_vivo = Mock()
        self.armar = Mock(return_value=True)
        self.desligar_motores = Mock()

    def decolar(self, altura, tempo, psi):
        self.posicao[2] = altura

    def seguir(self, x, y, z, yaw):
        self.posicao = np.array([x, y, z])


class PosicaoFirmwareTest(TestCase):
    def test_posicoes_planejadas_ate_o_retorno_e_prioridade_antes_de_pousar(self):
        origens = formacao.deslocamentos(3)
        drones = [DroneDeTeste(i, pos) for i, pos in enumerate(origens, 1)]
        # O relógio avança sem depender de tempo real ou da duração das threads.
        relogio = Mock()
        relogio.time.side_effect = range(10000)
        relogio.monotonic.side_effect = (k / formacao.F_CTRL for k in range(10000))
        with patch.object(formacao, "pre_voo", return_value=[]), patch.object(formacao, "time", relogio), \
                patch.object(voo, "time", relogio):
            registro, D = formacao.voar(drones, "circulo", pedidos=[0], log=lambda _: None)
        self.assertEqual({a.fase for a in registro}, {"trajetória", "retorno"})
        self.assertTrue(all(a.enviado for a in registro))
        _, X, _ = formacao.planejar("circulo", None, origens, D, formacao.semieixos_area(formacao.F.area))
        np.testing.assert_allclose([a.alvo for a in registro if a.fase == "trajetória"], X[:, :, :3])
        np.testing.assert_allclose(registro[-1].alvo[:, :2], origens[:, :2])
        for i, d in enumerate(drones):
            chamadas = d.cf.commander.send_position_setpoint.call_args_list
            np.testing.assert_allclose([c.args for c in chamadas],
                                       [[*a.alvo[i], 5 * (i+1)] for a in registro])
            d.cf.commander.send_setpoint.assert_not_called()
            d.cf.high_level_commander.stop.assert_not_called()
            self.assertEqual([c[0] for c in d.cf.mock_calls[-2:]],
                             ["commander.send_notify_setpoint_stop", "high_level_commander.land"])
            d.armar.assert_called_with(False)

    def test_retorno_preserva_referencia_sem_ignorar_posicao_medida(self):
        partida = formacao.deslocamentos(2)
        partida[:, 2] = 0.5
        centro = partida.mean(0)
        area = formacao.semieixos_area(formacao.F.area)
        ultimo = partida + [0.1, 0, 0]
        medido = ultimo + [0.08, 0.02, -0.03]
        _, ref, _ = formacao.planejar_retorno(medido, partida, ultimo[None], centro, area, manter_referencia=True)
        np.testing.assert_allclose(ref[0, :, :3], ultimo)
        np.testing.assert_allclose(ref[-1, :, :3], partida)
        with self.assertRaises(ValueError):
            formacao.planejar_retorno(medido[::-1], partida, ultimo[None], centro, area, manter_referencia=True)

    def test_perda_de_posicao_na_formacao_delega_velocidade_ao_firmware(self):
        drone = DroneDeTeste(1, np.array([0., 0., 0.5]))
        with patch.object(voo, "time") as relogio:
            relogio.time.side_effect = [0, 0.02, voo.D.tempo_max + 1]
            voo.descida_as_cegas(drone, log=lambda _: None)
        drone.cf.commander.send_velocity_world_setpoint.assert_called_once_with(0., 0., voo.D.velocidade, 0.)
        drone.cf.commander.send_setpoint.assert_not_called()
        drone.desligar_motores.assert_called_once()

    def test_separacao_no_retorno_registra_o_ciclo_interrompido(self):
        partida = formacao.deslocamentos(2)
        partida[:, 2] = 0.5
        drones = [DroneDeTeste(i, p) for i, p in enumerate(partida)]
        centro = partida.mean(0)
        area = formacao.semieixos_area(formacao.F.area)
        registro = []
        def checar(erro, pos):
            formacao._conferir_todos(drones, erro, [{}, {}], [0], centro, area, horizontal=True, P=pos)

        def aproximar(*_):
            drones[1].posicao = drones[0].posicao + [0, 0.24, 0.15]
        drones[1].cf.commander.send_position_setpoint.side_effect = aproximar
        with self.assertRaisesRegex(voo.Parar, r"drones 1 e 2 a 24\.0 cm"):
            formacao._voltar_as_partidas(drones, partida, partida[None], centro, area, checar, [0, 0],
                                          {}, lambda _: None, 1/formacao.F_CTRL, area, registro)
        self.assertEqual([a.enviado for a in registro], [True, False])
        self.assertAlmostEqual(formacao.metricas(registro, partida)["distancia_min"], 24.)
        with TemporaryDirectory() as tmp, patch.object(config, "REGISTROS", Path(tmp)):
            caminho = formacao.salvar(registro, 2, "hover", log=lambda _: None)
            with caminho.open() as arq:
                linhas = list(csv.DictReader(arq))
        self.assertEqual(linhas[-1]["fase"], "retorno")
        self.assertEqual(linhas[-1]["enviado"], "0")
        self.assertIn("vy2", linhas[-1])
        self.assertNotIn("pwm1", linhas[-1])

    def test_ponte_recusa_comando_da_malha_antiga(self):
        eventos = []
        ponte = Ponte(eventos.append, sim=True)
        ponte.voar_formacao({"lei": "consenso", "integral": True})
        self.assertIsNone(ponte.formacao)
        self.assertIn("malha antiga", eventos[-1]["texto"])
