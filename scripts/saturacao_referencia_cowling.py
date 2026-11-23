"""Saturação da referência: até onde o drone aguenta sem capotar?

Sem saturação, o LQR vê a distância inteira até o alvo como erro de uma vez:
u3 = 200·(erro em x) → ~37° de inclinação por metro → capota a partir de ~2,4 m.

Com saturação, o erro de posição que chega ao ganho K é limitado a E_MAX (em norma, para
manter a direção):

    e_pos = x_pos − x_desejado
    e_sat = e_pos · min(1, E_MAX / ‖e_pos‖)
    u     = ue − K · [e_sat, demais estados]

Efeito: longe do alvo, o controlador "enxerga" sempre o mesmo erro E_MAX e o drone viaja
a velocidade constante v = (K_pos / K_vel)·E_MAX; perto do alvo, volta a ser o LQR normal.

Rode (na raiz do repositório):
    uv run --with numpy --with scipy --with control --with matplotlib \
        python scripts/saturacao_referencia_cowling.py
"""
from pathlib import Path
import time

import control
import matplotlib
import numpy as np
from scipy.integrate import solve_ivp

matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.81
U1_MAX = 0.58 / 0.030
SAIDA = Path(__file__).resolve().parent.parent / "dados" / "simulacao_cowling"

A = np.zeros((12, 12)); B = np.zeros((12, 4))
A[0, 3] = A[1, 4] = A[2, 5] = 1; A[6, 9] = A[7, 10] = A[8, 11] = 1
A[3, 7] = -G; A[4, 6] = G
B[5, 0] = -1; B[9, 1] = B[10, 2] = B[11, 3] = 1
x_max = np.array([0.1] * 3 + [0.5] * 3 + [np.radians(10)] * 3 + [2.0] * 3)
u_max = np.array([0.5 * G, 20.0, 20.0, 20.0])
K = np.asarray(control.lqr(A, B, np.diag(1 / x_max**2), np.diag(1 / u_max**2))[0])
ue = np.array([G, 0.0, 0.0, 0.0])


def g_nl(x, u):
    _, _, _, vx, vy, vz, ph, th, _, p, q, r = x
    u1, u2, u3, u4 = u
    return np.array([vx, vy, vz, -u1 * np.cos(ph) * np.sin(th), u1 * np.sin(ph),
                     G - u1 * np.cos(ph) * np.cos(th), p, q, r, u2, u3, u4])


def simular(alvo, e_max=None, T=20.0):
    """alvo = (x, y, subida) em metros; e_max = None desliga a saturação."""
    xd = np.zeros(12); xd[:3] = [alvo[0], alvo[1], -alvo[2]]

    def lei(x):
        e = x - xd
        if e_max is not None:
            n = np.linalg.norm(e[:3])
            if n > e_max:
                e[:3] *= e_max / n
        u = ue - K @ e
        u[0] = np.clip(u[0], 0.0, U1_MAX)
        return u

    s = solve_ivp(lambda t, x: g_nl(x, lei(x)), (0, T), np.zeros(12),
                  max_step=5e-3, rtol=1e-6, atol=1e-8)
    X = s.y.T
    ang = np.degrees(np.max(np.abs(X[:, 6:8])))
    queda = max(0.0, np.max(X[:, 2]))          # maior queda: z NED > 0 é abaixo do ponto inicial
    erro = np.linalg.norm(X[-1, :3] - xd[:3])
    dist = np.linalg.norm(X[:, :3] - xd[:3], axis=1)
    t_chega = s.t[np.argmax(dist < 0.05)] if np.any(dist < 0.05) else np.nan
    vmax = np.max(np.linalg.norm(X[:, 3:6], axis=1))
    return dict(t=s.t, X=X, ang=ang, queda=queda, erro=erro, t_chega=t_chega, vmax=vmax)


def main():
    v_cruzeiro = K[2, 0] / K[2, 3]
    print(f"Velocidade de cruzeiro prevista: v = (K_x / K_ẋ)·E_MAX = {v_cruzeiro:.2f}·E_MAX m/s\n")
    DEGRAUS = [1, 2, 3, 5, 10]
    CASOS = [None, 1.0, 0.5, 0.25]
    res = {}
    print(f"{'degrau x':>9} | " + " | ".join(f"{'sem sat.' if c is None else f'E_MAX={c} m':^24}" for c in CASOS))
    print(f"{'':>9} | " + " | ".join(f"{'ângulo  queda  chega':^24}" for _ in CASOS))
    for d in DEGRAUS:
        linha = []
        for c in CASOS:
            r = simular((d, 0.0, 0.0), c, T=max(8.0, 2.5 * d / max(v_cruzeiro * (c or 5), 0.1) + 5))
            res[(d, c)] = r
            ok = r["ang"] < 90 and r["queda"] < 1.0 and r["erro"] < 0.01
            tc = f"{r['t_chega']:4.1f}s" if not np.isnan(r["t_chega"]) else "  — "
            linha.append(f"{r['ang']:5.1f}° {r['queda']:5.2f}m {tc} {'✓' if ok else '✗'}")
        print(f"{d:7.0f} m | " + " | ".join(f"{l:^24}" for l in linha))
    print("\nângulo = inclinação máxima; queda = maior perda de altura; chega = tempo até 5 cm do alvo")
    print("✓ = não capota (< 90°), não cai 1 m e chega ao alvo")

    # figura: degrau de 5 m, sem saturação × E_MAX = 0,5 m
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for c, cor in [(None, "#D85A30"), (0.5, "#1D9E75")]:
        r = simular((5.0, 0.0, 0.0), c, T=12.0)
        rot = "sem saturação" if c is None else f"E_MAX = {c} m"
        ax[0].plot(r["t"], r["X"][:, 0], color=cor, lw=2, label=rot)
        ax[1].plot(r["t"], np.degrees(r["X"][:, 7]), color=cor, lw=2, label=rot)
        ax[2].plot(r["t"], -r["X"][:, 2], color=cor, lw=2, label=rot)
    ax[0].axhline(5, color="gray", ls=":"); ax[0].set_ylabel("x [m]"); ax[0].set_ylim(-1, 9)
    ax[1].axhline(90, color="red", ls="--", lw=0.8); ax[1].axhline(-90, color="red", ls="--", lw=0.8)
    ax[1].set_ylabel("θ [graus]"); ax[1].set_ylim(-200, 200)
    ax[2].set_ylabel("variação de altura [m]"); ax[2].set_ylim(-3, 1); ax[2].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    fig.suptitle("Degrau de 5 m em x: LQR puro × LQR com saturação do erro de posição")
    fig.tight_layout()
    SAIDA.mkdir(parents=True, exist_ok=True)
    fig.savefig(SAIDA / "saturacao_referencia.png", dpi=130)
    print(f"\nFigura: {(SAIDA / 'saturacao_referencia.png').relative_to(SAIDA.parent.parent)}")


if __name__ == "__main__":
    t0 = time.time(); main(); print(f"({time.time()-t0:.0f} s)")
