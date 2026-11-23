"""Roteiro completo, do equilíbrio ao teste não linear, para o modelo de Cowling et al. (2010).

Um passo por bloco, cada um com uma checagem que imprime [✓] ou [✗]:

  1. Travar o drone no ar      xe = 0, ue = [g, 0, 0, 0]ᵀ e g(xe, ue) = 0
  2. Matrizes A (12×12), B (12×4)  por pequenos ângulos (sin a ≈ a, cos a ≈ 1)
                                  e conferidas contra os Jacobianos exatos
  3. Controlabilidade          rank(ctrb(A, B)) == 12
  4. Ganho LQR                 K = lqr(A, B, Q, R), Q e R pela regra de Bryson
  5. Lei de controle           u = [g, 0, 0, 0]ᵀ − K (x − x_desejado)
  6. Teste na planta não linear (solve_ivp na Eq. 25), posição chega ao alvo sem capotar

Rode (na raiz do repositório Controle):
    uv run --with numpy --with scipy --with sympy --with control --with matplotlib \
        python scripts/checklist_cowling.py
"""
from pathlib import Path

import control
import matplotlib
import numpy as np
import sympy as sp
from scipy.integrate import solve_ivp

matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.81
U1_MAX = 0.58 / 0.030                      # m/s², empuxo máx. / massa (Tabela 1 do documento)
ALVO = (1.0, 0.5, 1.5)                     # x [m], y [m], altura [m] desejados
SAIDA = Path(__file__).resolve().parent.parent / "dados" / "simulacao_cowling"
NOMES = ["x", "y", "z", "ẋ", "ẏ", "ż", "φ", "θ", "ψ", "φ̇", "θ̇", "ψ̇"]
resumo = []


def check(passo, ok, texto):
    marca = "✓" if ok else "✗"
    print(f"   [{marca}] {texto}")
    resumo.append((passo, ok, texto))


def g_nl(x, u):
    """Eq. (25): modelo não linear de Cowling (NED, ψ = 0 na translação)."""
    _, _, _, vx, vy, vz, phi, th, _, p, q, r = x
    u1, u2, u3, u4 = u
    return np.array([vx, vy, vz,
                     -u1 * np.cos(phi) * np.sin(th),
                     u1 * np.sin(phi),
                     G - u1 * np.cos(phi) * np.cos(th),
                     p, q, r, u2, u3, u4])


# --------------------------------------------------------------------------------------------
print("\nPasso 1. Travar o drone no ar (ponto de equilíbrio)")
xe = np.zeros(12)
ue = np.array([G, 0.0, 0.0, 0.0])
print(f"   xe = 0 (12 estados),  ue = {ue}")
check(1, np.allclose(g_nl(xe, ue), 0), "g(xe, ue) = 0: com u1 = g o drone fica parado")

# --------------------------------------------------------------------------------------------
print("\nPasso 2. Matrizes A e B por pequenos ângulos")
phi, th, du1, g = sp.symbols("phi theta du1 g")
u1 = g + du1                                            # empuxo = hover + desvio
linhas = {"ẍ": -u1 * sp.cos(phi) * sp.sin(th), "ÿ": u1 * sp.sin(phi), "z̈": g - u1 * sp.cos(phi) * sp.cos(th)}
peq = {sp.sin(phi): phi, sp.sin(th): th, sp.cos(phi): 1, sp.cos(th): 1}
lin = {}
for nome, expr in linhas.items():
    e1 = sp.expand(expr.subs(peq))                       # sin a → a, cos a → 1
    e2 = sum(t for t in e1.as_ordered_terms()            # descarta produtos de dois desvios
             if sp.Poly(t, phi, th, du1).total_degree() <= 1)
    lin[nome] = e2
    print(f"   {nome} = {expr}  →  {e1}  →  {e2}")
print("   (o produto δu1·θ é de segunda ordem: pequeno vezes pequeno, e sai)")

A = np.zeros((12, 12)); B = np.zeros((12, 4))
A[0, 3] = A[1, 4] = A[2, 5] = 1                          # velocidades → posições
A[6, 9] = A[7, 10] = A[8, 11] = 1                        # taxas → ângulos
A[3, 7] = float(lin["ẍ"].coeff(th).subs(g, G))           # −g
A[4, 6] = float(lin["ÿ"].coeff(phi).subs(g, G))          # +g
B[5, 0] = float(lin["z̈"].coeff(du1))                     # −1
B[9, 1] = B[10, 2] = B[11, 3] = 1                        # u2, u3, u4

h = 1e-6                                                  # Jacobianos exatos (diferenças centrais)
Aj = np.column_stack([(g_nl(xe + h * e, ue) - g_nl(xe - h * e, ue)) / (2 * h) for e in np.eye(12)])
Bj = np.column_stack([(g_nl(xe, ue + h * e) - g_nl(xe, ue - h * e)) / (2 * h) for e in np.eye(4)])
print(f"   A tem {np.count_nonzero(A)} elementos não nulos, B tem {np.count_nonzero(B)}")
check(2, np.allclose(A, Aj, atol=1e-6) and np.allclose(B, Bj, atol=1e-6),
      "pequenos ângulos dá o mesmo A e B que os Jacobianos exatos")

# --------------------------------------------------------------------------------------------
print("\nPasso 3. Controlabilidade")
Cc = control.ctrb(A, B)
rk = np.linalg.matrix_rank(Cc)
print(f"   ctrb(A, B) tem dimensão {Cc.shape}, rank = {rk}")
check(3, rk == 12, f"rank(ctrb(A, B)) = {rk} == 12: luz verde")

# --------------------------------------------------------------------------------------------
print("\nPasso 4. Ganho LQR")
x_max = np.array([0.1] * 3 + [0.5] * 3 + [np.radians(10)] * 3 + [2.0] * 3)   # escolhas de projeto
u_max = np.array([0.5 * G, 20.0, 20.0, 20.0])
Q = np.diag(1 / x_max**2); R = np.diag(1 / u_max**2)
K, P, polos = control.lqr(A, B, Q, R)
K = np.asarray(K)
print("   K (4×12), linhas ũ1, u2, u3, u4; zeros como ·")
for i, n in enumerate(["ũ1", "u2", "u3", "u4"]):
    print(f"   {n:3} " + "".join(f"{v:8.1f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
check(4, np.all(np.real(polos) < 0), f"polos de A − BK no semiplano esquerdo (mais lento: {max(np.real(polos)):.2f})")

# --------------------------------------------------------------------------------------------
print("\nPasso 5. Lei de controle  u = [g, 0, 0, 0]ᵀ − K (x − x_desejado)")
x_des = np.zeros(12); x_des[:3] = [ALVO[0], ALVO[1], -ALVO[2]]   # altura positiva = −z (NED)


def lei(x):
    u = ue - K @ (x - x_des)
    u[0] = np.clip(u[0], 0.0, U1_MAX)                    # o motor só empurra, e tem limite
    return u


u0 = lei(xe)
print(f"   no instante inicial: u = {np.round(u0, 2)}")
check(5, np.isclose(lei(x_des)[0], G), "no alvo, a lei devolve u1 = g (compensa a gravidade)")

# --------------------------------------------------------------------------------------------
print(f"\nPasso 6. Teste na planta não linear: de (0, 0, 0 m) até {ALVO}")
sol = solve_ivp(lambda t, x: g_nl(x, lei(x)), (0, 5), xe, max_step=1e-3, rtol=1e-8, atol=1e-10)
X = sol.y.T; t = sol.t
erro = np.abs(X[-1, :3] - x_des[:3])
ang = np.degrees(np.max(np.abs(X[:, 6:8])))
print(f"   erro final de posição: {np.max(erro)*100:.2f} cm,   maior inclinação: {ang:.1f}°")
check(6, np.max(erro) < 0.01 and ang < 90, "posição chega ao alvo (erro < 1 cm) sem capotar (|φ|, |θ| < 90°)")

fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
for i, (n, s) in enumerate([("x", 1), ("y", 1), ("altura (−z)", -1)]):
    ax[0].plot(t, s * X[:, i], lw=2, label=n)
    ax[0].axhline(ALVO[i], color=ax[0].lines[-1].get_color(), ls=":", lw=1)
ax[0].set_ylabel("posição [m]"); ax[0].legend(); ax[0].grid(alpha=0.3)
ax[1].plot(t, np.degrees(X[:, 6]), lw=2, label="φ (rolagem)")
ax[1].plot(t, np.degrees(X[:, 7]), lw=2, label="θ (arfagem)")
ax[1].set_ylabel("ângulo [graus]"); ax[1].set_xlabel("t [s]"); ax[1].legend(); ax[1].grid(alpha=0.3)
fig.suptitle("Passo 6: LQR na planta não linear de Cowling (pontilhado = alvo)")
fig.tight_layout()
SAIDA.mkdir(parents=True, exist_ok=True)
fig.savefig(SAIDA / "checklist_passo6.png", dpi=130)

print("\n" + "=" * 60 + "\nChecklist")
for passo, ok, texto in resumo:
    print(f"  [{'✓' if ok else '✗'}] {passo}. {texto}")
print(f"\nFigura: {(SAIDA / 'checklist_passo6.png').relative_to(SAIDA.parent.parent)}")
