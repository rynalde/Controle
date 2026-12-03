import unittest

import numpy as np

from MEIA.estimacao import Estimador
from MEIA.modelo import G

L, DT = 60000, 0.02


def pwm_para(q_real: float, a_z: float = 0.0, cos: float = 1.0) -> float:
    """PWM que dá a aceleração vertical a_z a um drone de capacidade q_real (empuxo ∝ PWM)."""
    return L * (G + a_z) / (q_real * cos)


def voar(est: Estimador, q_real, n: int, t0: float = 0.0, amplitude=0.0, periodo=2.0):
    """Sobe-desce z = A·sin(ωt) com a física ideal; q_real pode ser função do tempo."""
    w = 2 * np.pi / periodo
    for k in range(n):
        t = t0 + k * DT
        q = q_real(t) if callable(q_real) else q_real
        est.atualizar(pwm_para(q, -amplitude * w**2 * np.sin(w * t)), amplitude * w * np.cos(w * t))
    return t0 + n * DT


class Estimacao(unittest.TestCase):
    def test_hover_dentro_da_banda_nao_publica(self):
        e = Estimador(13.78, DT)
        voar(e, 13.6, 400)
        self.assertEqual(e.publicada, 13.78)
        self.assertAlmostEqual(e.janela_atual, 13.6, places=6)

    def test_oscilacao_nao_enviesa(self):
        e = Estimador(13.78, DT)
        voar(e, 11.0, 500, amplitude=0.3, periodo=2.0)
        self.assertAlmostEqual(e.publicada, 11.0, delta=0.02)

    def test_inclinacao_corrigida(self):
        e = Estimador(13.78, DT)
        c = np.cos(0.25) ** 2
        for _ in range(400):
            e.atualizar(pwm_para(13.78, cos=c), 0.0, 0.25, 0.25)
        self.assertAlmostEqual(e.janela_atual, 13.78, places=6)

    def test_queda_curta_nao_passa_falha_persistente_passa(self):
        e = Estimador(13.78, DT)
        t = voar(e, 13.78, 200)                                     # janela cheia
        t = voar(e, lambda s: 13.78 if s < t + 0.3 or s > t + 0.6 else 10.0, 50, t)   # 0,3 s de queda
        self.assertEqual(e.publicada, 13.78)
        t = voar(e, 13.78, 200, t)
        t_falha = t
        while e.publicada == 13.78 and t < t_falha + 10:
            t = voar(e, 11.0, 1, t)
        self.assertLess(e.publicada, 13.78 - 0.3)
        self.assertLess(t - t_falha, 2.0)

    def test_forcar_publicacao_usa_a_janela_atual(self):
        e = Estimador(13.78, DT)
        voar(e, 11.0, 200)
        self.assertAlmostEqual(e.forcar_publicacao(), 11.0, places=6)

    def test_capacidade_conservadora(self):
        e = Estimador(13.78, DT, incerteza=0.1)
        self.assertAlmostEqual(e.capacidade(13.78).conservadora, 13.68)


if __name__ == "__main__":
    unittest.main()
