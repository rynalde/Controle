"""Simulação do modelo de Cowling et al. (2010) em espaço de estados: teste de hover.

Modelo (NED, guinada nula nas equações de translação), 12 estados e 4 entradas:

    x = [x, y, z, ẋ, ẏ, ż, φ, θ, ψ, φ̇, θ̇, ψ̇]ᵀ      u = [u1, u2, u3, u4]ᵀ

    ẍ = −u1 cosφ sinθ      ÿ = u1 sinφ      z̈ = g − u1 cosφ cosθ
    φ̈ = u2                 θ̈ = u3           ψ̈ = u4

Dois modelos são integrados lado a lado com Runge-Kutta de 4ª ordem:

  - não linear:   ẋ = g(x, u)
  - linearizado:  δẋ = A δx + B δu,  com δx = x − xe e δu = u − ue (A e B do hover)

Teste de hover: o drone parte do ponto de equilíbrio xe e recebe a entrada de
equilíbrio ue = [g, 0, 0, 0]ᵀ, em malha aberta. Se o equilíbrio estiver correto,
nenhum estado se move nos dois modelos.

Rode (na raiz do repositório):
    python3 scripts/sim_cowling_hover.py
    uv run --with numpy --with matplotlib python scripts/sim_cowling_hover.py
"""
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.81                     # m/s², gravidade
DT = 0.001                   # s, passo de integração
T_FINAL = 5.0                # s, duração da simulação
SAIDA = Path(__file__).resolve().parent.parent / "dados" / "simulacao_cowling"

NOMES = ["x", "y", "z", "ẋ", "ẏ", "ż", "φ", "θ", "ψ", "φ̇", "θ̇", "ψ̇"]


# ----------------------------------------------------------------------------------------------
# Modelo não linear  ẋ = g(x, u)   (Eq. 11 de Cowling, 2010)
# ----------------------------------------------------------------------------------------------
def g_nl(x, u):
    _, _, _, vx, vy, vz, phi, theta, _, dphi, dtheta, dpsi = x
    u1, u2, u3, u4 = u
    return np.array([
        vx, vy, vz,
        -u1 * np.cos(phi) * np.sin(theta),
        u1 * np.sin(phi),
        G - u1 * np.cos(phi) * np.cos(theta),
        dphi, dtheta, dpsi,
        u2, u3, u4,
    ])


# ----------------------------------------------------------------------------------------------
# Ponto de equilíbrio de hover e modelo linearizado  δẋ = A δx + B δu
# ----------------------------------------------------------------------------------------------
def equilibrio_hover(pos=(0.0, 0.0, 0.0)):
    xe = np.zeros(12)
    xe[0:3] = pos                    # qualquer posição é um equilíbrio
    ue = np.array([G, 0.0, 0.0, 0.0])
    return xe, ue


def matrizes_hover():
    A = np.zeros((12, 12))
    A[0, 3] = A[1, 4] = A[2, 5] = 1.0       # posição integra a velocidade
    A[6, 9] = A[7, 10] = A[8, 11] = 1.0     # ângulo integra a taxa
    A[3, 7] = -G                            # ∂ẍ/∂θ
    A[4, 6] = G                             # ∂ÿ/∂φ
    B = np.zeros((12, 4))
    B[5, 0] = -1.0                          # ∂z̈/∂u1
    B[9, 1] = B[10, 2] = B[11, 3] = 1.0     # u2, u3, u4 = acelerações angulares
    return A, B


def jacobiano_numerico(xe, ue, h=1e-6):
    """Confere A e B por diferenças centrais sobre g_nl."""
    A = np.zeros((12, 12))
    B = np.zeros((12, 4))
    for j in range(12):
        d = np.zeros(12); d[j] = h
        A[:, j] = (g_nl(xe + d, ue) - g_nl(xe - d, ue)) / (2 * h)
    for j in range(4):
        d = np.zeros(4); d[j] = h
        B[:, j] = (g_nl(xe, ue + d) - g_nl(xe, ue - d)) / (2 * h)
    return A, B


# ----------------------------------------------------------------------------------------------
# Integração (Runge-Kutta de 4ª ordem, entrada constante em cada passo)
# ----------------------------------------------------------------------------------------------
def rk4(f, x, u, dt):
    k1 = f(x, u)
    k2 = f(x + dt / 2 * k1, u)
    k3 = f(x + dt / 2 * k2, u)
    k4 = f(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular(f, x0, entrada, t):
    X = np.zeros((len(t), 12))
    X[0] = x0
    for k in range(len(t) - 1):
        X[k + 1] = rk4(f, X[k], entrada(t[k]), DT)
    return X


# ----------------------------------------------------------------------------------------------
# Teste de hover
# ----------------------------------------------------------------------------------------------
def main():
    xe, ue = equilibrio_hover(pos=(0.0, 0.0, -1.0))   # 1 m de altura (z negativo no NED)
    A, B = matrizes_hover()

    print("1) Equilíbrio de hover")
    print(f"   xe = {xe}")
    print(f"   ue = {ue}")
    print(f"   g(xe, ue) = {g_nl(xe, ue)}")
    print(f"   max |g(xe, ue)| = {np.max(np.abs(g_nl(xe, ue))):.2e}  (deve ser 0)\n")

    An, Bn = jacobiano_numerico(xe, ue)
    print("2) Jacobianos analíticos x numéricos (diferenças centrais)")
    print(f"   max |A − A_num| = {np.max(np.abs(A - An)):.2e}")
    print(f"   max |B − B_num| = {np.max(np.abs(B - Bn)):.2e}\n")

    t = np.arange(0.0, T_FINAL + DT / 2, DT)
    entrada = lambda _t: ue

    X_nl = simular(g_nl, xe, entrada, t)
    f_lin = lambda dx, u: A @ dx + B @ (u - ue)
    X_lin = simular(f_lin, np.zeros(12), entrada, t) + xe   # δx → x

    print(f"3) Simulação em malha aberta com u = ue por {T_FINAL:.0f} s (RK4, dt = {DT*1e3:.0f} ms)")
    print(f"   desvio máximo do equilíbrio, não linear : {np.max(np.abs(X_nl - xe)):.2e}")
    print(f"   desvio máximo do equilíbrio, linearizado: {np.max(np.abs(X_lin - xe)):.2e}")
    print(f"   diferença máxima entre os dois modelos  : {np.max(np.abs(X_nl - X_lin)):.2e}")

    # Figura: posição (altura = −z), velocidades e ângulos
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    grupos = [(range(0, 3), "Posição [m]"), (range(3, 6), "Velocidade [m/s]"), (range(6, 9), "Ângulos [rad]")]
    for a, (idx, rot) in zip(ax, grupos):
        for i in idx:
            sinal = -1 if i == 2 else 1                       # mostra altura positiva para cima
            nome = "altura (−z)" if i == 2 else NOMES[i]
            a.plot(t, sinal * X_nl[:, i], lw=2, label=f"{nome} não linear")
            a.plot(t, sinal * X_lin[:, i], "--", lw=1.5, label=f"{nome} linear")
        a.set_ylabel(rot); a.grid(alpha=0.3); a.legend(ncol=3, fontsize=8)
    ax[0].set_ylim(-0.2, 1.2)
    ax[1].set_ylim(-0.1, 0.1)
    ax[2].set_ylim(-0.1, 0.1)
    ax[-1].set_xlabel("t [s]")
    fig.suptitle("Cowling (2010), teste de hover em malha aberta: u = ue = [g, 0, 0, 0]")
    fig.tight_layout()
    SAIDA.mkdir(parents=True, exist_ok=True)
    arq = SAIDA / "hover_malha_aberta.png"
    fig.savefig(arq, dpi=130)
    print(f"\nFigura salva em {arq.relative_to(SAIDA.parent.parent)}")


if __name__ == "__main__":
    main()
