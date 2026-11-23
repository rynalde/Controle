"""Linearização simbólica do modelo de Cowling et al. (2010): matrizes A e B.

Passo a passo (o mesmo do documento LaTeX, Seções 2.4 e 2.5), feito com SymPy a partir
do modelo não linear ẋ = g(x, u), sem nenhuma derivada escrita à mão:

  1. Monta g(x, u) simbólico (12 estados, 4 entradas, NED, ψ = 0 na translação).
  2. Calcula os Jacobianos gerais  A(x, u) = ∂g/∂x  e  B(x, u) = ∂g/∂u.
  3. Resolve g(x, u) = 0 para obter o equilíbrio de hover (xe, ue).
  4. Avalia A e B no hover e mostra os elementos não nulos com a posição na matriz.
  5. Confere com as matrizes do script de simulação e com Jacobianos numéricos.
  6. Salva A e B em dados/simulacao_cowling/AB_hover.npz (e em LaTeX, AB_hover.tex).

Rode (na raiz do repositório):
    python3 scripts/linearizacao_cowling.py
"""
import numpy as np
import sympy as sp

from sim_cowling_hover import G, SAIDA, matrizes_hover, jacobiano_numerico, equilibrio_hover

# ----------------------------------------------------------------------------------------------
# 1. Modelo não linear simbólico
# ----------------------------------------------------------------------------------------------
x, y, z, vx, vy, vz, phi, theta, psi, p, q, r = sp.symbols(
    "x y z xdot ydot zdot phi theta psi phidot thetadot psidot", real=True)
u1, u2, u3, u4 = sp.symbols("u1 u2 u3 u4", real=True)
g = sp.Symbol("g", positive=True)

X = sp.Matrix([x, y, z, vx, vy, vz, phi, theta, psi, p, q, r])
U = sp.Matrix([u1, u2, u3, u4])
GX = sp.Matrix([
    vx, vy, vz,
    -u1 * sp.cos(phi) * sp.sin(theta),
    u1 * sp.sin(phi),
    g - u1 * sp.cos(phi) * sp.cos(theta),
    p, q, r,
    u2, u3, u4,
])
NX = ["x", "y", "z", "ẋ", "ẏ", "ż", "φ", "θ", "ψ", "φ̇", "θ̇", "ψ̇"]
NU = ["u₁", "u₂", "u₃", "u₄"]
NG = ["ẋ", "ẏ", "ż", "ẍ", "ÿ", "z̈", "φ̇", "θ̇", "ψ̇", "φ̈", "θ̈", "ψ̈"]


def titulo(s):
    print("\n" + s + "\n" + "─" * len(s))


def nao_nulos(M, nomes_col, rotulo):
    """Lista os elementos não nulos de M: posição (1-indexada), derivada e valor."""
    for i in range(M.rows):
        for j in range(M.cols):
            if M[i, j] != 0:
                print(f"  {rotulo}[{i+1:2},{j+1:2}] = ∂({NG[i]})/∂{nomes_col[j]:3} = {sp.simplify(M[i, j])}")


def main():
    titulo("1. Modelo não linear  ẋ = g(x, u)")
    for i in range(12):
        print(f"  g{i+1:<2} : {NG[i]:2} = {GX[i]}")

    # ------------------------------------------------------------------------------------------
    titulo("2. Jacobianos gerais A(x, u) = ∂g/∂x e B(x, u) = ∂g/∂u (elementos não nulos)")
    A_ger = GX.jacobian(X)
    B_ger = GX.jacobian(U)
    nao_nulos(A_ger, NX, "A")
    nao_nulos(B_ger, NU, "B")

    # ------------------------------------------------------------------------------------------
    titulo("3. Equilíbrio: resolver g(x, u) = 0")
    eq = {}
    # linhas lineares: cada uma zera uma variável diretamente
    for i_g, var in [(0, vx), (1, vy), (2, vz), (6, p), (7, q), (8, r), (9, u2), (10, u3), (11, u4)]:
        eq[var] = sp.solve(GX[i_g], var)[0]
    print("  g1–g3, g7–g12 = 0  →  velocidades, taxas e u₂, u₃, u₄ nulos")
    # g6 = 0 exige u1·cosφ·cosθ = g > 0, logo u1 ≠ 0; então g5 = u1·sinφ = 0 → sinφ = 0
    s_phi = [v for v in sp.solve(sp.sin(phi), phi) if abs(float(v)) < float(sp.pi / 2)]
    eq[phi] = s_phi[0]
    print(f"  g5 = u₁ sinφ = 0, u₁ ≠ 0  →  sinφ = 0, soluções {sp.solve(sp.sin(phi), phi)}; com |φ| < 90°: φ = {eq[phi]}")
    s_th = [v for v in sp.solve(GX[3].subs(phi, eq[phi]) / (-u1), theta) if abs(float(v)) < float(sp.pi / 2)]
    eq[theta] = s_th[0]
    print(f"  g4 = −u₁ cosφ sinθ = 0  →  sinθ = 0; com |θ| < 90°: θ = {eq[theta]}")
    eq[u1] = sp.solve(GX[5].subs({phi: eq[phi], theta: eq[theta]}), u1)[0]
    print(f"  g6 = g − u₁ cosφ cosθ = 0 com φ = θ = 0  →  u₁ = {eq[u1]}")
    print("  Equilíbrio:")
    for k, v in eq.items():
        print(f"  {str(k):9} = {v}")
    print("  x, y, z, ψ: livres (não aparecem em g) → adotados xe, ye, ze e ψe = 0")
    eq_full = {**eq, psi: 0}
    resid = sp.simplify(GX.subs(eq_full))
    print(f"  conferência: g(xe, ue) = {list(resid)}")

    # ------------------------------------------------------------------------------------------
    titulo("4. A e B avaliadas no hover (φ = θ = 0, u₁ = g)")
    A_h = sp.simplify(A_ger.subs(eq_full))
    B_h = sp.simplify(B_ger.subs(eq_full))
    nao_nulos(A_h, NX, "A")
    nao_nulos(B_h, NU, "B")
    sp.init_printing(use_unicode=True)
    print("\n  A =")
    sp.pprint(A_h, wrap_line=False)
    print("\n  B =")
    sp.pprint(B_h, wrap_line=False)

    # ------------------------------------------------------------------------------------------
    titulo("5. Conferência")
    A_num_sym = np.array(A_h.subs(g, G), dtype=float)
    B_num_sym = np.array(B_h.subs(g, G), dtype=float)
    A_man, B_man = matrizes_hover()
    xe, ue = equilibrio_hover()
    A_fd, B_fd = jacobiano_numerico(xe, ue)
    print(f"  SymPy x matrizes à mão (sim_cowling_hover): "
          f"|ΔA| = {np.max(np.abs(A_num_sym - A_man)):.1e}, |ΔB| = {np.max(np.abs(B_num_sym - B_man)):.1e}")
    print(f"  SymPy x diferenças finitas sobre g_nl     : "
          f"|ΔA| = {np.max(np.abs(A_num_sym - A_fd)):.1e}, |ΔB| = {np.max(np.abs(B_num_sym - B_fd)):.1e}")

    # ------------------------------------------------------------------------------------------
    titulo("6. Arquivos")
    SAIDA.mkdir(parents=True, exist_ok=True)
    np.savez(SAIDA / "AB_hover.npz", A=A_num_sym, B=B_num_sym, g=G,
             estados=np.array(NX), entradas=np.array(NU))
    with open(SAIDA / "AB_hover.tex", "w") as f:
        f.write("% Gerado por scripts/linearizacao_cowling.py\n")
        f.write("A = " + sp.latex(A_h, mat_delim="[") + "\n\n")
        f.write("B = " + sp.latex(B_h, mat_delim="[") + "\n")
    print("  dados/simulacao_cowling/AB_hover.npz  (A, B numéricas com g = 9,81)")
    print("  dados/simulacao_cowling/AB_hover.tex  (A, B simbólicas em LaTeX)")


if __name__ == "__main__":
    main()
