"""Passo 4: projeto do ganho LQR para o modelo linearizado de Cowling et al. (2010).

    x̃̇ = A x̃ + B ũ,   ũ = −K x̃,   K = R⁻¹ Bᵀ P,   AᵀP + PA − PBR⁻¹BᵀP + Q = 0

Pesos pela regra de Bryson: cada peso é 1 / (maior valor aceitável)², de modo que
"um erro do tamanho máximo aceitável" custa 1 em qualquer estado ou entrada.
Os valores máximos abaixo são ESCOLHAS DE PROJETO (exemplo didático), não dados medidos.

Rode (na raiz do repositório; precisa de scipy):
    uv run --with numpy --with scipy --with matplotlib python scripts/lqr_cowling.py
"""
import numpy as np
from scipy.linalg import solve_continuous_are

from sim_cowling_hover import G, SAIDA, NOMES, matrizes_hover

# ----------------------------------------------------------------------------------------------
# Regra de Bryson: maiores desvios aceitáveis (escolhas de projeto)
# ----------------------------------------------------------------------------------------------
X_MAX = np.array([
    0.10, 0.10, 0.10,                  # x, y, z            [m]
    0.50, 0.50, 0.50,                  # ẋ, ẏ, ż            [m/s]
    np.radians(10), np.radians(10), np.radians(10),   # φ, θ, ψ   [rad]
    2.0, 2.0, 2.0,                     # φ̇, θ̇, ψ̇            [rad/s]
])
U_MAX = np.array([
    0.5 * G,                           # ũ1 = u1 − g        [m/s²]  (saturação real ≈ 0,97 g)
    20.0, 20.0, 20.0,                  # u2, u3, u4 = φ̈, θ̈, ψ̈ [rad/s²]
])
ENTRADAS = ["ũ1", "u2", "u3", "u4"]


def projetar_lqr(A, B, Q, R):
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)
    return K, P


def main():
    A, B = matrizes_hover()
    Q = np.diag(1.0 / X_MAX**2)
    R = np.diag(1.0 / U_MAX**2)

    print("1) Pesos (regra de Bryson: 1 / máximo²)")
    for n, xm, q in zip(NOMES, X_MAX, np.diag(Q)):
        print(f"   Q[{n:2}]  máx {xm:7.3f}  →  peso {q:9.2f}")
    for n, um, r in zip(ENTRADAS, U_MAX, np.diag(R)):
        print(f"   R[{n:3}] máx {um:7.3f}  →  peso {r:9.5f}")

    K, P = projetar_lqr(A, B, Q, R)
    res = A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T) @ P + Q
    print(f"\n2) Riccati resolvida: resíduo máximo = {np.max(np.abs(res)):.1e}   (P simétrica e > 0: "
          f"{np.allclose(P, P.T) and np.all(np.linalg.eigvalsh(P) > 0)})")

    print("\n3) Ganho K (4×12), ũ = −K x̃   [valores menores que 1e-6 mostrados como ·]")
    print("        " + "".join(f"{n:>8}" for n in NOMES))
    for i, n in enumerate(ENTRADAS):
        print(f"   {n:4} " + "".join(f"{v:8.2f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
    nz = np.argwhere(np.abs(K) > 1e-6)
    print(f"   elementos não nulos: {len(nz)} de 48")

    Acl = A - B @ K
    lam = np.linalg.eigvals(Acl)
    lam = lam[np.argsort(lam.real)]
    print("\n4) Autovalores em malha fechada, eig(A − BK)")
    for l in lam:
        tau = -1 / l.real
        print(f"   {l.real:8.3f} {l.imag:+8.3f}j   (constante de tempo ≈ {tau:5.2f} s)")
    print(f"   todos com parte real < 0: {np.all(lam.real < 0)}  →  malha fechada estável")

    SAIDA.mkdir(parents=True, exist_ok=True)
    np.savez(SAIDA / "K_lqr.npz", K=K, Q=Q, R=R, P=P, X_MAX=X_MAX, U_MAX=U_MAX)
    print("\nGanho salvo em dados/simulacao_cowling/K_lqr.npz")


if __name__ == "__main__":
    main()
