"""O LQR do voo real: a malha externa de simulador/ (a mesma testada no CrazySim), com os limites de
config/limites.toml [comando]. O empuxo vira PWM pelo empuxo de hover medido em voo, não pelo modelo."""
import numpy as np

from simulador.malha_externa import MalhaExterna
from simulador.modelo import G, dlqr

from .config import LIMITES


class ControladorHover:
    def __init__(self, alvo, psi_alvo=0.0):
        dt = 1 / LIMITES.missao.frequencia_controle
        self.malha = MalhaExterna(dlqr(dt), dt)
        self.x_ref = np.zeros(12)
        self.x_ref[0:3], self.x_ref[8] = alvo, psi_alvo
        self.u_ref = np.array([G, 0.0, 0.0, 0.0])
        self.alvo = np.asarray(alvo, float)

    def comando_bruto(self, estado):
        """(φ, θ, u1) sem os limites do voo real."""
        return self.malha.comando(estado.posicao.copy(), estado.velocidade.copy(), estado.psi, self.x_ref, self.u_ref)

    def comando(self, estado, pwm_hover):
        """(φ, θ, PWM, u1) limitados."""
        phi, theta, u1 = self.comando_bruto(estado)
        limite = np.radians(LIMITES.comando.inclinacao_max)
        phi, theta = float(np.clip(phi, -limite, limite)), float(np.clip(theta, -limite, limite))
        pwm = np.clip(pwm_hover * u1 / G, LIMITES.comando.empuxo_min * pwm_hover,
                      LIMITES.comando.empuxo_max * pwm_hover)
        return phi, theta, int(pwm), u1
