"""Estimador da capacidade a partir da telemetria do próprio drone (substitui o oracle).

Em cada passo, sobre a última janela de T segundos:
    Q̂ = PWM_lim · (g + Δv_z/T) / média(PWM · cosφ · cosθ)
É o balanço vertical m·(g + a_z) = k·PWM·cosφ·cosθ, com a média de a_z tirada da variação da
velocidade medida. Assim, Q̂ não exige hover. Hipótese, não validada: empuxo proporcional ao PWM
e perda de eficiência igual nos 4 rotores.

A estimativa publicada aos outros agentes só muda quando todas as janelas dos últimos
`confirmacao` segundos se afastam mais de `banda` do valor publicado. O novo valor é a mediana
dessas janelas. Assim, as quedas curtas causadas pela oscilação das funções não chegam à negociação.
Valores padrão escolhidos offline nos voos de 2026-11-25 (README, secção 10).
"""
from collections import deque

import numpy as np

from simulador.malha_externa import PWM_LIMITE_RPYT

from .modelo import G, Capacidade

JANELA = 3.0          # s
BANDA = 0.3           # m/s²
CONFIRMACAO = 0.6     # s
INCERTEZA = 0.1       # m/s², desvio-padrão típico de Q̂ com janela de 3 s (offline)


class Estimador:
    def __init__(self, q_inicial: float, dt: float, janela: float = JANELA, banda: float = BANDA,
                 confirmacao: float = CONFIRMACAO, incerteza: float = INCERTEZA, pwm_lim: float = PWM_LIMITE_RPYT):
        self.dt, self.banda, self.incerteza, self.pwm_lim = dt, banda, incerteza, pwm_lim
        self.n = int(round(janela / dt))
        self.empuxo = deque(maxlen=self.n + 1)          # PWM · cosφ · cosθ
        self.vz = deque(maxlen=self.n + 1)
        self.janelas = deque(maxlen=max(1, int(round(confirmacao / dt))))
        self.publicada = q_inicial
        self.janela_atual: float | None = None

    def atualizar(self, pwm: float, vz: float, phi: float = 0.0, theta: float = 0.0) -> bool:
        """Junta uma amostra. Devolve True se a estimativa publicada mudou."""
        self.empuxo.append(pwm * np.cos(phi) * np.cos(theta))
        self.vz.append(vz)
        if len(self.vz) <= self.n:
            return False
        self.janela_atual = self.pwm_lim * (G + (self.vz[-1] - self.vz[0]) / (self.n * self.dt)) / np.mean(self.empuxo)
        self.janelas.append(self.janela_atual)
        if (len(self.janelas) == self.janelas.maxlen
                and all(abs(q - self.publicada) > self.banda for q in self.janelas)):
            self.publicada = float(np.median(self.janelas))
            return True
        return False

    def forcar_publicacao(self) -> float:
        """Publica já a janela atual (usado depois de esperar uma janela inteira de dados novos)."""
        if self.janela_atual is not None:
            self.publicada = float(self.janela_atual)
            self.janelas.clear()
        return self.publicada

    def capacidade(self, real: float) -> Capacidade:
        return Capacidade(real=real, estimada=self.publicada, incerteza=self.incerteza)
