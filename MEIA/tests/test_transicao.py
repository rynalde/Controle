import unittest

import numpy as np

from MEIA.transicao import D_MIN, T_ASSENTAR, Z_MIN, inclinacao_maxima, planear, segurar, separacao_minima
from simulador.modelo import G
from simulador.malha_externa import INCLINACAO_MAX

LUGAR = {"F1": np.array([0.0, 0, 1]), "F2": np.array([1.0, 0, 1]), "F3": np.array([2.0, 0, 1])}
ANTES = {"A1": LUGAR["F1"], "A2": LUGAR["F2"], "A3": LUGAR["F3"]}
DEPOIS = {"A1": LUGAR["F3"], "A2": LUGAR["F2"], "A3": LUGAR["F1"]}
DT = 0.02


class Transicao(unittest.TestCase):
    def test_troca_por_faixas_respeita_separacao(self):
        _, refs, _ = planear(ANTES, DEPOIS, DT)
        self.assertGreaterEqual(separacao_minima(refs), D_MIN)

    def test_linha_reta_seria_recusada(self):
        _, refs, _ = planear(ANTES, DEPOIS, DT, direto=True)
        self.assertLess(separacao_minima(refs), D_MIN)

    def test_chega_ao_destino_e_quem_fica_nao_se_mexe(self):
        _, refs, _ = planear(ANTES, DEPOIS, DT)
        for i in DEPOIS:
            np.testing.assert_allclose(refs[i][0][-1, 0:3], DEPOIS[i], atol=1e-6)
        self.assertLess(np.ptp(refs["A2"][0][:, 0:3], axis=0).max(), 1e-9)

    def test_ninguem_se_move(self):
        _, refs, info = planear(ANTES, ANTES, DT)
        self.assertEqual(info, {})
        self.assertGreaterEqual(separacao_minima(refs), D_MIN)

    def test_inclinacao_dentro_do_limite(self):
        _, refs, _ = planear(ANTES, DEPOIS, DT)
        self.assertLess(inclinacao_maxima(refs), INCLINACAO_MAX)


class Exequibilidade(unittest.TestCase):
    """O caso que falhou no CrazySim: A1 com 80 % do empuxo, a descer a 0,94 m/s quando decide trocar."""
    VEL = {"A1": np.array([0, 0, -0.3 * np.pi]), "A2": np.zeros(3), "A3": np.zeros(3)}
    LIM = {"A1": 0.8 * 13.776 - 0.3, "A2": 13.776 - 0.3, "A3": 13.776 - 0.3}

    def test_segurar_mantem_a_posicao_ate_parar(self):
        p = segurar([0, 0, 1.0], [0, 0, -0.94], 1.2, DT)
        self.assertAlmostEqual(len(p) * DT, 0.94 / 1.2 + T_ASSENTAR, delta=DT)
        self.assertEqual(np.ptp(p, axis=0).max(), 0.0)
        self.assertEqual(len(segurar([0, 0, 1.0], [0, 0, 0], 1.2, DT)), 1)

    def test_plano_cabe_na_capacidade_do_degradado(self):
        _, refs, info = planear(ANTES, DEPOIS, DT, vel=self.VEL, q_lim=self.LIM, reserva=0.3)
        for i in ("A1", "A3"):
            self.assertTrue(info[i]["exequivel"], info[i])
            self.assertLessEqual(info[i]["q_req"], self.LIM[i])
        self.assertGreaterEqual(info["A1"]["z_min"], Z_MIN)
        self.assertAlmostEqual(info["A1"]["queda_minima"], (0.3 * np.pi) ** 2 / (2 * (0.8 * 13.776 - G)), places=6)
        self.assertGreaterEqual(separacao_minima(refs), D_MIN)

    def test_sem_capacidade_para_pairar_e_recusado(self):
        lim = dict(self.LIM, A1=G - 0.1)
        _, _, info = planear(ANTES, DEPOIS, DT, vel=self.VEL, q_lim=lim)
        self.assertFalse(info["A1"]["exequivel"])


if __name__ == "__main__":
    unittest.main()
