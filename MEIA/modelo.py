"""Capacidade, exigência, margem e custo (secção 4 de PROMPT.md).

Todas as capacidades e exigências estão em m/s² (empuxo máximo por unidade de massa).
"""
from dataclasses import dataclass

import numpy as np

G = 9.81


@dataclass(frozen=True)
class Funcao:
    nome: str
    q_req: float                            # m/s²
    posicao: tuple[float, float, float]     # m, ponto de referência da função (lugar na formação)
    peso: float = 1.0                       # peso em P(t)


@dataclass(frozen=True)
class Capacidade:
    """As três capacidades que o PROMPT manda separar. Na Fase B a estimada é o oracle."""
    real: float          # oracle do simulador: só para avaliação
    estimada: float      # o que o agente acredita
    incerteza: float = 0.0

    @property
    def conservadora(self) -> float:
        return self.estimada - self.incerteza


@dataclass(frozen=True)
class Pesos:
    """Parâmetros de engenharia da função de custo; não são valores validados."""
    alpha: float = 1.0
    beta: float = 1.0
    gamma: float = 0.5
    delta: float = 0.3       # m/s², reserva mínima (valor ilustrativo do PROMPT)
    epsilon: float = 1e-3
    d_ref: float = 1.0       # m


def q_hat(pwm_lim: float, pwm_hover: float) -> float:
    """Capacidade preliminar g·PWM_lim/PWM_hover. Hipótese não validada (empuxo ∝ PWM, hover estável)."""
    return G * pwm_lim / pwm_hover


def q_req_trajetoria(ax, ay, az) -> float:
    """Exigência de uma trajetória: max_t |(ax, ay, g + az)|, sobre as amostras dadas (o horizonte)."""
    ax, ay, az = map(np.asarray, (ax, ay, az))
    return float(np.max(np.sqrt(ax**2 + ay**2 + (G + az) ** 2)))


def q_req_referencia(X: np.ndarray, dt: float) -> float:
    """Q_req de uma referência de estado (colunas 3:6 = velocidade), sobre todo o seu horizonte."""
    acc = np.gradient(X[:, 3:6], dt, axis=0)
    return q_req_trajetoria(acc[:, 0], acc[:, 1], acc[:, 2])


def margem(q_conservadora: float, q_req: float) -> float:
    return q_conservadora - q_req


def admissivel(m: float, p: Pesos) -> bool:
    return m >= p.delta


def distancia(a, b) -> float:
    return float(np.linalg.norm(np.subtract(a, b)))


def custo(d: float, m: float, troca: bool, p: Pesos) -> float:
    """J_ij. Só tem sentido para atribuições admissíveis (m ≥ delta)."""
    return p.alpha * d / p.d_ref + p.beta * p.delta / (m + p.epsilon) + p.gamma * float(troca)
