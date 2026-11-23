"""Passo 5a: LQR aplicado à planta NÃO LINEAR de Cowling et al. (2010).

Lei de controle (com compensação de gravidade):  u = ue − K (x − x_ref)

O ganho K vem de scripts/lqr_cowling.py (projetado no modelo linear do hover).
Aqui ele é testado na planta não linear ẋ = g(x, u) e, para comparação, no modelo linear.
O empuxo u1 é saturado no intervalo físico do Crazyflie: 0 ≤ u1 ≤ U1_MAX.

Dois cenários de degrau na referência de posição, partindo do hover em (0, 0, 1 m):
  pequeno: (x, y, altura) = (0,2 m, 0,2 m, 1,2 m)
  grande : (x, y, altura) = (2,0 m, 2,0 m, 2,0 m)

Rode (na raiz do repositório):
    uv run --with numpy --with scipy --with matplotlib python scripts/sim_cowling_lqr.py
"""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from sim_cowling_hover import G, DT, SAIDA, g_nl, equilibrio_hover, matrizes_hover, rk4
from lqr_cowling import projetar_lqr, X_MAX, U_MAX

T_FINAL = 4.0
U1_MAX = 0.58 / 0.030          # m/s², empuxo máx. 0,58 N / massa 30 g (documento, Tabela 1) ≈ 1,97 g

CENARIOS = {
    "pequeno": (0.2, 0.2, 1.2),
    "grande": (2.0, 2.0, 2.0),
}


def simular_malha_fechada(f, x0, xref, ue, K, t, linear=False):
    X = np.zeros((len(t), 12)); Uh = np.zeros((len(t), 4)); sat = 0
    X[0] = x0
    for k in range(len(t)):
        u = ue - K @ (X[k] - xref)
        if not linear:
            u1 = np.clip(u[0], 0.0, U1_MAX)
            sat += u1 != u[0]
            u[0] = u1
        Uh[k] = u
        if k < len(t) - 1:
            X[k + 1] = rk4(f, X[k], u, DT)
    return X, Uh, sat


def main():
    A, B = matrizes_hover()
    K, _ = projetar_lqr(A, B, np.diag(1 / X_MAX**2), np.diag(1 / U_MAX**2))
    xe, ue = equilibrio_hover(pos=(0.0, 0.0, -1.0))
    t = np.arange(0.0, T_FINAL + DT / 2, DT)
    f_lin = lambda x, u: A @ (x - xe) + B @ (u - ue)   # linear em torno do hover (posição livre)

    fig, ax = plt.subplots(3, 2, figsize=(12, 9), sharex=True)
    for c, (nome, (xr, yr, hr)) in enumerate(CENARIOS.items()):
        xref = np.zeros(12); xref[:3] = [xr, yr, -hr]
        Xn, Un, sat = simular_malha_fechada(g_nl, xe, xref, ue, K, t)
        Xl, Ul, _ = simular_malha_fechada(f_lin, xe, xref, ue, K, t, linear=True)

        err = np.abs(Xn[-1, :3] - xref[:3])
        print(f"\nCenário {nome}: referência x = {xr} m, y = {yr} m, altura = {hr} m")
        print(f"   erro final de posição (não linear): {np.max(err)*100:.2f} cm")
        print(f"   maior inclinação |φ|, |θ| (não linear): {np.degrees(np.max(np.abs(Xn[:, 6:8]))):.1f}°"
              f"   (linear: {np.degrees(np.max(np.abs(Xl[:, 6:8]))):.1f}°)")
        print(f"   u1 mín/máx: {Un[:,0].min():.2f} / {Un[:,0].max():.2f} m/s²  (limite 0 / {U1_MAX:.2f});"
              f" saturou em {sat*DT*1e3:.0f} ms")
        print(f"   pico de u2, u3: {np.max(np.abs(Un[:,1:3])):.0f} rad/s²")
        print(f"   diferença máx. linear × não linear na posição: {np.max(np.abs(Xn[:, :3]-Xl[:, :3]))*100:.1f} cm")

        a = ax[0, c]
        for i, (n, s) in enumerate([("x", 1), ("y", 1), ("altura", -1)]):
            a.plot(t, s * Xn[:, i], lw=2, label=f"{n} não linear")
            a.plot(t, s * Xl[:, i], "--", lw=1.2, color=a.lines[-1].get_color(), label=f"{n} linear")
        a.axhline(xr, color="gray", lw=0.6, ls=":"); a.axhline(hr, color="gray", lw=0.6, ls=":")
        a.set_title(f"Degrau {nome}: posição [m]", fontsize=10); a.legend(fontsize=7, ncol=3)
        a = ax[1, c]
        a.plot(t, np.degrees(Xn[:, 6]), lw=2, label="φ não linear")
        a.plot(t, np.degrees(Xl[:, 6]), "--", lw=1.2, label="φ linear")
        a.plot(t, np.degrees(Xn[:, 7]), lw=2, label="θ não linear")
        a.plot(t, np.degrees(Xl[:, 7]), "--", lw=1.2, label="θ linear")
        a.set_title("Ângulos [graus]", fontsize=10); a.legend(fontsize=7, ncol=2)
        a = ax[2, c]
        a.plot(t, Un[:, 0], lw=2, label="u₁ aplicado (saturado)")
        a.plot(t, Ul[:, 0], "--", lw=1.2, label="u₁ linear (sem limite)")
        a.axhline(U1_MAX, color="red", lw=0.8, ls="--", label="limite físico")
        a.axhline(G, color="gray", lw=0.6, ls=":", label="hover (g)")
        a.set_ylim(-5, 30)
        a.set_title("Empuxo normalizado u₁ [m/s²]", fontsize=10); a.legend(fontsize=7, ncol=2)
        a.set_xlabel("t [s]")
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.suptitle("Cowling (2010) + LQR do hover: planta não linear × modelo linear")
    fig.tight_layout()
    arq = SAIDA / "lqr_malha_fechada.png"
    fig.savefig(arq, dpi=120)
    print(f"\nFigura salva em {arq.relative_to(SAIDA.parent.parent)}")


if __name__ == "__main__":
    main()
