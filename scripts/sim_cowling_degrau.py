"""Resposta ao degrau do modelo de Cowling et al. (2010) em malha aberta.

Parte do equilíbrio de hover (xe, ue) e soma um degrau a UMA entrada por vez em t = 0:

    experimento   entrada          degrau             saída afetada (cadeia)
    -----------   --------------   ----------------   -----------------------------------
    u1            empuxo           +0,1 g             z̈ → ż → z           (2 integradores)
    u2            φ̈ (rolagem)      +0,5 rad/s²        φ̈ → φ → ÿ → y       (4 integradores)
    u3            θ̈ (arfagem)      +0,5 rad/s²        θ̈ → θ → ẍ → x       (4 integradores)
    u4            ψ̈ (guinada)      +0,5 rad/s²        ψ̈ → ψ               (2 integradores)

O modelo não linear ẋ = g(x, u) e o linearizado δẋ = A δx + B δu são integrados com RK4
e comparados com a solução analítica do modelo linear (cadeias de integradores):

    u1:  δz = −½ Δu1 t²
    u2:  δφ = ½ a t²,   δy = g a t⁴ / 24
    u3:  δθ = ½ a t²,   δx = −g a t⁴ / 24
    u4:  δψ = ½ a t²

Rode (na raiz do repositório):
    python3 scripts/sim_cowling_degrau.py
"""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from sim_cowling_hover import G, DT, SAIDA, g_nl, equilibrio_hover, matrizes_hover, simular

T_FINAL = 2.0   # s
A_ANG = 0.5     # rad/s², degrau nas acelerações angulares
D_U1 = 0.1 * G  # m/s², degrau no empuxo normalizado (10 % acima do hover)

EXPERIMENTOS = {
    "u1": dict(j=0, amp=D_U1,  ang=None, pos=2, titulo="Degrau em u₁ (empuxo +0,1 g)",
               ana_ang=None, ana_pos=lambda t: -0.5 * D_U1 * t**2),
    "u2": dict(j=1, amp=A_ANG, ang=6, pos=1, titulo="Degrau em u₂ = φ̈ (+0,5 rad/s²)",
               ana_ang=lambda t: 0.5 * A_ANG * t**2, ana_pos=lambda t: G * A_ANG * t**4 / 24),
    "u3": dict(j=2, amp=A_ANG, ang=7, pos=0, titulo="Degrau em u₃ = θ̈ (+0,5 rad/s²)",
               ana_ang=lambda t: 0.5 * A_ANG * t**2, ana_pos=lambda t: -G * A_ANG * t**4 / 24),
    "u4": dict(j=3, amp=A_ANG, ang=8, pos=None, titulo="Degrau em u₄ = ψ̈ (+0,5 rad/s²)",
               ana_ang=lambda t: 0.5 * A_ANG * t**2, ana_pos=None),
}
ROT_POS = {0: "x [m]", 1: "y [m]", 2: "altura −z [m]"}
ROT_ANG = {6: "φ [graus]", 7: "θ [graus]", 8: "ψ [graus]"}


def main():
    xe, ue = equilibrio_hover(pos=(0.0, 0.0, -1.0))
    A, B = matrizes_hover()
    t = np.arange(0.0, T_FINAL + DT / 2, DT)
    f_lin = lambda dx, u: A @ dx + B @ (u - ue)

    fig, ax = plt.subplots(4, 2, figsize=(11, 11))
    print(f"Degrau em t = 0 a partir do hover, malha aberta, {T_FINAL:.0f} s, RK4 dt = {DT*1e3:.0f} ms\n")
    print(f"{'exp':4} {'estado':6} {'não linear':>11} {'linear':>11} {'analítico':>11} {'erro lin.':>10}")

    for r, (nome, e) in enumerate(EXPERIMENTOS.items()):
        u = ue.copy(); u[e["j"]] += e["amp"]
        entrada = lambda _t, u=u: u
        X_nl = simular(g_nl, xe, entrada, t) - xe        # desvios em relação ao hover
        X_li = simular(f_lin, np.zeros(12), entrada, t)

        # coluna 0: ângulo (ou velocidade vertical no caso de u1)
        a0 = ax[r, 0]
        if e["ang"] is not None:
            i = e["ang"]
            a0.plot(t, np.degrees(X_nl[:, i]), lw=2, label="não linear")
            a0.plot(t, np.degrees(X_li[:, i]), "--", lw=1.5, label="linear")
            a0.plot(t[::200], np.degrees(e["ana_ang"](t[::200])), "k.", label="analítico")
            a0.set_ylabel(ROT_ANG[i])
            linha = (nome, ROT_ANG[i].split()[0], np.degrees(X_nl[-1, i]), np.degrees(X_li[-1, i]),
                     np.degrees(e["ana_ang"](t[-1])))
            print(f"{linha[0]:4} {linha[1]:6} {linha[2]:10.2f}° {linha[3]:10.2f}° {linha[4]:10.2f}° "
                  f"{abs(linha[3]-linha[4]):9.1e}")
        else:
            a0.plot(t, -X_nl[:, 5], lw=2, label="não linear")
            a0.plot(t, -X_li[:, 5], "--", lw=1.5, label="linear")
            a0.plot(t[::200], D_U1 * t[::200], "k.", label="analítico")
            a0.set_ylabel("velocidade de subida −ż [m/s]")
        a0.set_title(e["titulo"], fontsize=10)

        # coluna 1: posição
        a1 = ax[r, 1]
        if e["pos"] is not None:
            i = e["pos"]; s = -1 if i == 2 else 1
            a1.plot(t, s * X_nl[:, i], lw=2, label="não linear")
            a1.plot(t, s * X_li[:, i], "--", lw=1.5, label="linear")
            a1.plot(t[::200], s * e["ana_pos"](t[::200]), "k.", label="analítico")
            a1.set_ylabel(ROT_POS[i])
            print(f"{nome:4} {ROT_POS[i].split()[0]:6} {s*X_nl[-1, i]:10.3f}m {s*X_li[-1, i]:10.3f}m "
                  f"{s*e['ana_pos'](t[-1]):10.3f}m {abs(X_li[-1, i]-e['ana_pos'](t[-1])):9.1e}")
            if nome in ("u2", "u3"):
                print(f"{'':4} {'altura':6} {-X_nl[-1, 2]:10.3f}m {-X_li[-1, 2]:10.3f}m "
                      f"{'0.000':>10}m   (perda de altura só no não linear)")
        else:
            a1.plot(t, -X_nl[:, 2], lw=2, label="não linear")
            a1.plot(t, -X_li[:, 2], "--", lw=1.5, label="linear")
            a1.set_ylabel("altura −z [m]")
            a1.set_ylim(-0.5, 0.5)
            print(f"{nome:4} {'x,y,z':6} {np.max(np.abs(X_nl[-1, :3])):10.3f}m {np.max(np.abs(X_li[-1, :3])):10.3f}m "
                  f"{'0.000':>10}m   (guinada não move a posição)")
        a1.set_title("posição", fontsize=10)

    for a in ax.flat:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    for a in ax[-1]:
        a.set_xlabel("t [s]")
    fig.suptitle("Cowling (2010): resposta ao degrau em malha aberta a partir do hover (desvios δx)")
    fig.tight_layout()
    arq = SAIDA / "degrau_malha_aberta.png"
    fig.savefig(arq, dpi=130)
    print(f"\nFigura salva em {arq.relative_to(SAIDA.parent.parent)}")


if __name__ == "__main__":
    main()
