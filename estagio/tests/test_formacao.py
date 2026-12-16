from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

import numpy as np

from estagio.config import C
from estagio.formacao import (
    FORMA_PARTIDA, F, _BordaDaFormacao, _antecipar_retorno_na_borda, _conferir,
    _distancia_minima_trajetoria, geometria_da_partida, planejar, planejar_retorno,
    previa_detalhada, semieixos_area,
)
from estagio.ponte import Ponte
from estagio.voo import Parar, perda_parcial_lighthouse


class FormacaoTest(TestCase):
    def test_centro_editado_centraliza_circulo_e_preserva_decolagem(self):
        solo = np.array([[0.0, -0.40, 0.0], [0, 0, 0], [0.01, 0.40, 0.0]])
        D = geometria_da_partida(solo, FORMA_PARTIDA)
        area, centro = [1.8, 1.8], [0.14, 0.0]
        _, Xr, _ = planejar("circulo", None, solo, D, semieixos_area(area), centro_area=centro)
        xy = Xr[:, :, :2]
        np.testing.assert_allclose(xy[0], solo[:, :2], atol=1e-9)
        np.testing.assert_allclose((xy.min(axis=(0, 1)) + xy.max(axis=(0, 1))) / 2, centro, atol=1e-9)
        p = previa_detalhada("circulo", None, solo, area, FORMA_PARTIDA, centro_area=centro)
        self.assertEqual(p["centro"][:2], centro)
        self.assertIsNone(p["erro"])
        self.assertIn("no chão", previa_detalhada("circulo", None, solo, area, FORMA_PARTIDA, centro_area=[0.9, 0])["erro"])

    def test_protecao_antecipa_retorno_e_aceita_reentrada_apos_limite_interno(self):
        partidas = np.array([[0.0, -0.42, 0.5], [0, 0, 0.5], [0, 0.42, 0.5]])
        centro = partidas.mean(axis=0)
        semieixos = semieixos_area([1.5, 1.5])
        perto = partidas + [0.58, 0, 0]
        com_velocidade = np.repeat([[0.32, 0, 0]], 3, axis=0)
        with self.assertRaises(_BordaDaFormacao):
            _antecipar_retorno_na_borda(perto, com_velocidade, centro, semieixos - F.raio_drone)
        _antecipar_retorno_na_borda(perto, -com_velocidade, centro, semieixos - F.raio_drone)

        atual = partidas + [0.68, 0, 0]
        _, Xr, _ = planejar_retorno(atual, partidas, partidas[None], centro, semieixos, limite_entrada=semieixos)
        self.assertTrue(np.all(np.diff(Xr[:, :, 0], axis=0) <= 1e-9))
        np.testing.assert_allclose(Xr[-1, :, :3], partidas)
        with self.assertRaisesRegex(ValueError, "fora do limite de recuperação"):
            planejar_retorno(atual + [0.10, 0, 0], partidas, partidas[None], centro, semieixos, limite_entrada=semieixos)

    def test_retorno_direto_termina_nos_pontos_de_decolagem(self):
        partidas = np.array([[0, -0.42, 0.5], [0, 0, 0.5], [0, 0.42, 0.5]])
        atual = partidas + [0.30, 0.04, 0.03]
        _, Xr, _ = planejar_retorno(atual, partidas, partidas[None], partidas.mean(axis=0), semieixos_area([1.5, 1.5]))
        np.testing.assert_allclose(Xr[0, :, :3], atual)
        np.testing.assert_allclose(Xr[-1, :, :3], partidas)
        self.assertLessEqual(np.linalg.norm(Xr[:, :, 3:6], axis=2).max(), F.velocidade_retorno + 1e-6)

    def test_retorno_refaz_rotacao_quando_atalho_cruzaria_drones(self):
        angulos = np.linspace(0.0, np.pi, 101)
        horizontal = np.stack((np.cos(angulos), np.sin(angulos)), axis=1)
        pos = np.zeros((len(angulos), 3, 3))
        pos[:, :, :2] = horizontal[:, None, :] * np.array([-0.42, 0, 0.42])[None, :, None]
        pos[:, :, 2] = 0.5
        _, Xr, _ = planejar_retorno(pos[-1], pos[0], pos, pos[0].mean(axis=0), semieixos_area([1.5, 1.5]))
        separacao = np.linalg.norm(Xr[:, 0, :2] - Xr[:, 1, :2], axis=1)
        self.assertGreater(separacao.min(), F.d_seg)
        np.testing.assert_allclose(Xr[-1, :, :3], pos[0])
        with self.assertRaisesRegex(ValueError, "aproximam dois drones"):
            planejar_retorno(pos[-1], pos[0], pos[-1:], pos[0].mean(axis=0), semieixos_area([1.5, 1.5]))

    def test_retorno_sequencial_resolve_cruzamento_com_volta_longa(self):
        # Pontos e posição final do voo real de 2026-12-15: a volta simultânea direta cruza
        # os drones 1 e 2, e a volta inversa passa do orçamento de tempo.
        partidas = np.array([
            [-0.0647, 0.3347, 0.5],
            [-0.0628, -0.0342, 0.5],
            [-0.0930, -0.4111, 0.5],
        ])
        atual = np.array([
            [-0.2070, -0.0369, 0.5],
            [-0.6401, 0.2131, 0.5],
            [-0.6401, -0.2869, 0.5],
        ])
        centro = np.r_[partidas[:, :2].mean(axis=0), 0.0]
        semieixos = semieixos_area([1.5, 1.5])
        # Trajetória de 3,2 m indo e voltando: a inversa simultânea é segura, mas levaria ~28 s.
        angulo = np.linspace(0.0, 40 * 2 * np.pi, 801)
        percorrido = atual[None] + np.stack((0.02 * np.sin(angulo), np.zeros_like(angulo),
                                             np.zeros_like(angulo)), axis=1)[:, None, :]

        limite_retorno = np.broadcast_to(semieixos - F.raio_drone, (3, 2)).copy()
        t, Xr, _ = planejar_retorno(atual, partidas, percorrido, centro, semieixos,
                                    limite_entrada=limite_retorno, manter_referencia=True)
        pos = Xr[:, :, :3]
        np.testing.assert_allclose(pos[0], atual)
        np.testing.assert_allclose(pos[-1], partidas, atol=1e-9)
        menor, _ = _distancia_minima_trajetoria(pos[:, :, :2])
        self.assertGreaterEqual(menor, F.d_seg - 1e-6)
        self.assertLessEqual(t[-1], F.tempo_max_retorno - 4.0 + 1e-6)
        movendo = np.linalg.norm(Xr[:, :, 3:6], axis=2) > 1e-4
        self.assertLessEqual(int(movendo.sum(axis=1).max()), 1)

    def test_circulo_da_linha_y_usa_x_sem_alargar_a_area(self):
        solo = np.array([[0.001, 0.436, 0.0], [-0.011, 0.017, 0.0], [0.030, -0.396, 0.0]])
        semieixos = semieixos_area([1.5, 1.5])
        D = geometria_da_partida(solo, FORMA_PARTIDA)

        _, Xr, _ = planejar("circulo", None, solo, D, semieixos)
        pos = Xr[:, :, :2]
        centroide = pos.mean(axis=1)
        partida = solo[:, :2].mean(axis=0)

        np.testing.assert_allclose(pos[0], solo[:, :2])
        self.assertGreater(np.ptp(centroide[:, 0]), 0.34)
        self.assertLess(np.max(np.abs(centroide[:, 1] - partida[1])), 0.20)
        self.assertTrue(np.all(np.abs(pos - partida) <= semieixos - F.folga_borda + 1e-9))

        _, personalizada, _ = planejar("personalizada", None, solo, D, semieixos, pontos_formacao=[[0, 0.1]])
        np.testing.assert_allclose(personalizada[-1, :, :2].mean(axis=0), partida + [0, 0.1])

    def test_rota_usa_os_deslocamentos_medidos_e_cabe_na_area(self):
        posicoes = np.array([[0.41, -0.2, 0.0], [-0.11, -0.33, 0.01], [0.01, 0.19, -0.01]])
        area = [1.5, 1.5]
        altura = 0.5
        D = geometria_da_partida(posicoes, FORMA_PARTIDA)
        _, Xr, _ = planejar("circulo", None, posicoes, D, semieixos_area(area), altura=altura)
        previa = previa_detalhada("circulo", None, posicoes, area, forma=FORMA_PARTIDA, altura=altura)

        self.assertIsNone(previa["erro"])
        np.testing.assert_allclose(Xr[0, :, :2], posicoes[:, :2])
        np.testing.assert_allclose(np.array(previa["trilhas"])[:, 0], Xr[0, :, :3])
        np.testing.assert_allclose(
            Xr[:, 1, :2] - Xr[:, 0, :2],
            np.broadcast_to(posicoes[1, :2] - posicoes[0, :2], Xr[:, 0, :2].shape),
        )

    def test_previa_invalida_mostra_o_par_no_chao_e_as_partidas_reais(self):
        posicoes = np.array([[0.0, 0.0, 0.01], [0.27, 0.0, -0.01], [0.12, 0.52, 0.0]])
        nomes = ["cf1", "cf2", "cf3"]
        for forma in (FORMA_PARTIDA, "triangulo"):
            with self.subTest(forma=forma):
                previa = previa_detalhada("circulo", None, posicoes, [1.5, 1.5], forma=forma, nomes=nomes)
                self.assertIn("cf1 e cf2 a 27 cm no chão", previa["erro"])
                self.assertLessEqual(previa["distancia_min"], 27.0 + 1e-6)
                np.testing.assert_allclose(np.array(previa["trilhas"])[:, 0, :2], posicoes[:, :2], atol=1e-9)

    def test_recuperar_a_estacao_reinicia_a_tolerancia(self):
        drone = SimpleNamespace(tem_lighthouse=True, estacoes=1)
        desde = {}
        limite = C.lighthouse.ausente_max
        with patch("estagio.voo.time.monotonic",
                   side_effect=[0.0, 0.7, 1.0, 1.0 + limite - 0.01, 1.0 + limite + 0.01]):
            self.assertIsNone(perda_parcial_lighthouse(drone, desde))
            self.assertIsNone(perda_parcial_lighthouse(drone, desde))
            drone.estacoes = 2
            self.assertIsNone(perda_parcial_lighthouse(drone, desde))
            drone.estacoes = 1
            self.assertIsNone(perda_parcial_lighthouse(drone, desde))
            self.assertIsNone(perda_parcial_lighthouse(drone, desde))
            self.assertIn(f"{limite:.1f} s", perda_parcial_lighthouse(drone, desde))

    def test_formacao_mantem_as_duas_respostas_a_perda_de_estacoes(self):
        drone = SimpleNamespace(
            tem_lighthouse=True, estacoes=1, motivo_telemetria=None, motivo_lighthouse_perdido=None,
            em_emergencia=False, supervisor_travado=False, radio_mudo=False,
            posicao=(0, 0, 0.5), inclinacao=0, bateria=4.0, bateria_fraca=False,
        )
        desde = [{"estacao": 0.0}]
        with patch("estagio.voo.time.monotonic", return_value=C.lighthouse.ausente_max + 0.01):
            with self.assertRaises(Parar) as parcial:
                _conferir([drone], 0, None, desde, [0])
        self.assertFalse(parcial.exception.as_cegas)
        drone.estacoes = 0
        drone.motivo_lighthouse_perdido = "sem estações"
        with self.assertRaises(Parar) as total:
            _conferir([drone], 0, None, [{}], [0])
        self.assertTrue(total.exception.as_cegas)

    def test_perder_terceiro_drone_impede_iniciar_com_dois(self):
        eventos = []
        ponte = Ponte(eventos.append, sim=False)
        nomes = list(ponte.vagas)
        for nome in nomes[:2]:
            ponte.vagas[nome].drone = SimpleNamespace(conexao_perdida=False)
        with patch("estagio.formacao.voar") as voar:
            ponte.voar_formacao({"trajetoria": "hover", "drones": nomes})
        voar.assert_not_called()
        self.assertIsNone(ponte.formacao)
        self.assertIn("drones selecionados", eventos[-1]["texto"])
