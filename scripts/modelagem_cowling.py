"""Modelo de Cowling et al. (2010) para o Crazyflie: do modelo não linear ao LQR validado.

Reproduz todos os números e figuras do documento "Modelagem do Crazyflie" (referencial NED,
z para baixo), de cima para baixo:

  Passo 1  Modelo não linear ẋ = g(x, u)                (12 estados, 4 entradas)
  Passo 2  Equilíbrio de hover e linearização simbólica  (A e B pelo SymPy)
  Passo 3  Malha aberta                                  (polos, controlabilidade, hover, degraus)
  Passo 4  Ganho LQR                                     (Bryson + Riccati)
  Passo 5  LQR na planta não linear                      (degraus pequeno e grande, alvo)
  Passo 6  Quando o drone capota                         (varredura do tamanho do degrau)
  Passo 7  Saturação do erro de posição                  (até onde o drone aguenta)

Cada passo termina com checagens [✓]/[✗]; o resumo de todas sai no fim.
Arquivos em dados/simulacao_cowling/: AB_hover.npz e .tex, K_lqr.npz e as figuras
hover_malha_aberta, degrau_malha_aberta, lqr_malha_fechada e saturacao_referencia.

Rode (na raiz do repositório):
    uv run --with numpy --with scipy --with sympy --with matplotlib python scripts/modelagem_cowling.py
    ... python scripts/modelagem_cowling.py --rapido      # pula os passos 6 e 7 (os mais demorados)

O documento de controle de trajetória usa outro referencial (o do Bitcraze, z para cima);
os scripts dele são traj_comum.py, controle_trajetoria_cowling.py e mujoco_crazyflie.py.
"""
import argparse
import time
from pathlib import Path

import matplotlib
import numpy as np
import sympy as sp
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are

matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.81                       # m/s², gravidade
DT = 0.001                     # s, passo do Runge-Kutta
U1_MAX = 0.58 / 0.030          # m/s², empuxo máximo / massa (Tabela 1 do documento) ≈ 1,97 g
SAIDA = Path(__file__).resolve().parent.parent / "dados" / "simulacao_cowling"
NOMES = ["x", "y", "z", "ẋ", "ẏ", "ż", "φ", "θ", "ψ", "φ̇", "θ̇", "ψ̇"]
ENTRADAS = ["δu1", "u2", "u3", "u4"]
CHECAGENS = []


def titulo(texto):
    print(f"\n{texto}\n" + "─" * len(texto))


def confere(ok, texto):
    CHECAGENS.append((bool(ok), texto))
    print(f"   [{'✓' if ok else '✗'}] {texto}")


def salvar(fig, nome, dpi=130):
    SAIDA.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(SAIDA / nome, dpi=dpi)
    plt.close(fig)
    print(f"   figura: dados/simulacao_cowling/{nome}")


# =============================================================================================
# PASSO 1 — MODELO NÃO LINEAR (NED, ψ = 0 nas equações de translação; Eq. 11 de Cowling)
# =============================================================================================
#   x = [x, y, z, ẋ, ẏ, ż, φ, θ, ψ, φ̇, θ̇, ψ̇]      u = [u1, u2, u3, u4] = [empuxo/massa, φ̈, θ̈, ψ̈]
#   ẍ = −u1 cosφ sinθ      ÿ = u1 sinφ      z̈ = g − u1 cosφ cosθ      φ̈, θ̈, ψ̈ = u2, u3, u4
def g_nl(x, u):
    _, _, _, vx, vy, vz, phi, theta, _, dphi, dtheta, dpsi = x
    u1, u2, u3, u4 = u
    return np.array([vx, vy, vz,
                     -u1 * np.cos(phi) * np.sin(theta),
                     u1 * np.sin(phi),
                     G - u1 * np.cos(phi) * np.cos(theta),
                     dphi, dtheta, dpsi, u2, u3, u4])


def rk4(f, x, u, dt=DT):
    k1 = f(x, u); k2 = f(x + dt / 2 * k1, u); k3 = f(x + dt / 2 * k2, u); k4 = f(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular(f, x0, u_de_x, t):
    """Integra com RK4; u_de_x(x) devolve a entrada (constante ou realimentada) em cada passo."""
    X = np.zeros((len(t), 12)); U = np.zeros((len(t), 4))
    X[0] = x0
    for k in range(len(t)):
        U[k] = u_de_x(X[k])
        if k < len(t) - 1:
            X[k + 1] = rk4(f, X[k], U[k])
    return X, U


# =============================================================================================
# PASSO 2 — EQUILÍBRIO E LINEARIZAÇÃO SIMBÓLICA
# =============================================================================================
def matrizes_a_mao():
    """O que a conta à mão dá: integradores, ẍ = −g·θ, ÿ = g·φ e z̈ = −δu1."""
    A = np.zeros((12, 12)); B = np.zeros((12, 4))
    A[0, 3] = A[1, 4] = A[2, 5] = 1          # posição integra a velocidade
    A[6, 9] = A[7, 10] = A[8, 11] = 1        # ângulo integra a taxa
    A[3, 7] = -G                             # ∂ẍ/∂θ
    A[4, 6] = G                              # ∂ÿ/∂φ
    B[5, 0] = -1                             # ∂z̈/∂u1
    B[9, 1] = B[10, 2] = B[11, 3] = 1        # u2, u3, u4 = acelerações angulares
    return A, B


def jacobiano_numerico(xe, ue, h=1e-6):
    A = np.column_stack([(g_nl(xe + h * e, ue) - g_nl(xe - h * e, ue)) / (2 * h) for e in np.eye(12)])
    B = np.column_stack([(g_nl(xe, ue + h * e) - g_nl(xe, ue - h * e)) / (2 * h) for e in np.eye(4)])
    return A, B


def passo2():
    titulo("Passo 2 — Equilíbrio de hover e linearização simbólica")
    x, y, z, vx, vy, vz, phi, theta, psi, p, q, r = sp.symbols(
        "x y z xdot ydot zdot phi theta psi phidot thetadot psidot", real=True)
    u1, u2, u3, u4 = sp.symbols("u1 u2 u3 u4", real=True)
    g = sp.Symbol("g", positive=True)
    X = sp.Matrix([x, y, z, vx, vy, vz, phi, theta, psi, p, q, r])
    U = sp.Matrix([u1, u2, u3, u4])
    GX = sp.Matrix([vx, vy, vz, -u1 * sp.cos(phi) * sp.sin(theta), u1 * sp.sin(phi),
                    g - u1 * sp.cos(phi) * sp.cos(theta), p, q, r, u2, u3, u4])

    # Equilíbrio, equação por equação: as lineares zeram velocidades, taxas e u2..u4;
    # g6 = 0 exige u1 ≠ 0, então g5 = u1·sinφ = 0 dá φ = 0, g4 dá θ = 0 e g6 dá u1 = g.
    eq = {var: sp.solve(GX[i], var)[0]
          for i, var in [(0, vx), (1, vy), (2, vz), (6, p), (7, q), (8, r), (9, u2), (10, u3), (11, u4)]}
    eq[phi] = [v for v in sp.solve(sp.sin(phi), phi) if abs(float(v)) < float(sp.pi / 2)][0]
    eq[theta] = [v for v in sp.solve(GX[3].subs(phi, eq[phi]) / (-u1), theta) if abs(float(v)) < float(sp.pi / 2)][0]
    eq[u1] = sp.solve(GX[5].subs({phi: eq[phi], theta: eq[theta]}), u1)[0]
    eq[psi] = 0                                      # x, y, z e ψ são livres
    print(f"   equilíbrio: velocidades, taxas, φ, θ, ψ, u2, u3, u4 = 0 e u1 = {eq[u1]} (posição livre)")
    confere(all(sp.simplify(e) == 0 for e in GX.subs(eq)), "g(xe, ue) = 0: com u1 = g o drone fica parado")

    A_s = sp.simplify(GX.jacobian(X).subs(eq))
    B_s = sp.simplify(GX.jacobian(U).subs(eq))
    for M, nomes, rot in [(A_s, NOMES, "A"), (B_s, ENTRADAS, "B")]:
        for i, j in ((i, j) for i in range(M.rows) for j in range(M.cols) if M[i, j] != 0):
                print(f"   {rot}[{i+1:2},{j+1:2}] = ∂(linha {NOMES[i]}')/∂{nomes[j]:3} = {M[i, j]}")
    A = np.array(A_s.subs(g, G), dtype=float); B = np.array(B_s.subs(g, G), dtype=float)
    A_mao, B_mao = matrizes_a_mao()
    A_fd, B_fd = jacobiano_numerico(np.zeros(12), np.array([G, 0, 0, 0]))
    confere(np.allclose(A, A_mao) and np.allclose(B, B_mao), "A e B do SymPy iguais às deduzidas à mão")
    confere(np.allclose(A, A_fd, atol=1e-6) and np.allclose(B, B_fd, atol=1e-6),
            "A e B iguais aos Jacobianos numéricos (diferenças centrais)")

    SAIDA.mkdir(parents=True, exist_ok=True)
    np.savez(SAIDA / "AB_hover.npz", A=A, B=B, g=G, estados=np.array(NOMES), entradas=np.array(ENTRADAS))
    with open(SAIDA / "AB_hover.tex", "w") as f:
        f.write("% Gerado por scripts/modelagem_cowling.py\n")
        f.write("A = " + sp.latex(A_s, mat_delim="[") + "\n\nB = " + sp.latex(B_s, mat_delim="[") + "\n")
    print("   arquivos: dados/simulacao_cowling/AB_hover.npz e AB_hover.tex")
    return A, B


# =============================================================================================
# PASSO 3 — MALHA ABERTA
# =============================================================================================
def passo3(A, B):
    titulo("Passo 3 — Malha aberta: polos, controlabilidade, hover e degraus")
    polos = np.linalg.eigvals(A)
    print(f"   polos de A: os 12 em s = 0 (maior módulo {np.abs(polos).max():.1e}); A⁴ = 0: {np.allclose(np.linalg.matrix_power(A, 4), 0)}")
    ctrb = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(12)])
    postos = [np.linalg.matrix_rank(ctrb[:, :4 * (k + 1)]) for k in range(4)]
    print(f"   posto acumulado de [B, AB, A²B, A³B]: {postos}")
    confere(np.linalg.matrix_rank(ctrb) == 12, "controlável: posto da matriz de controlabilidade = 12")

    xe = np.zeros(12); xe[2] = -1.0                  # hover a 1 m de altura (z negativo no NED)
    ue = np.array([G, 0.0, 0.0, 0.0])
    linear = lambda x, u: A @ (x - xe) + B @ (u - ue)

    # Hover: com u = ue, nada pode se mover nos dois modelos.
    t = np.arange(0.0, 5.0 + DT / 2, DT)
    Xn, _ = simular(g_nl, xe, lambda x: ue, t)
    Xl, _ = simular(linear, xe, lambda x: ue, t)
    confere(np.max(np.abs(Xn - xe)) < 1e-12 and np.max(np.abs(Xl - xe)) < 1e-12,
            f"hover em malha aberta por 5 s: desvio máximo {max(np.abs(Xn - xe).max(), np.abs(Xl - xe).max()):.0e}")
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for a, (idx, rot) in zip(ax, [(range(0, 3), "Posição [m]"), (range(3, 6), "Velocidade [m/s]"), (range(6, 9), "Ângulos [rad]")]):
        for i in idx:
            s = -1 if i == 2 else 1
            nome = "altura (−z)" if i == 2 else NOMES[i]
            a.plot(t, s * Xn[:, i], lw=2, label=f"{nome} não linear")
            a.plot(t, s * Xl[:, i], "--", lw=1.5, label=f"{nome} linear")
        a.set_ylabel(rot); a.grid(alpha=0.3); a.legend(ncol=3, fontsize=8)
    ax[0].set_ylim(-0.2, 1.2); ax[1].set_ylim(-0.1, 0.1); ax[2].set_ylim(-0.1, 0.1); ax[-1].set_xlabel("t [s]")
    fig.suptitle("Cowling (2010), teste de hover em malha aberta: u = ue = [g, 0, 0, 0]")
    salvar(fig, "hover_malha_aberta.png")

    # Degraus: uma entrada por vez, comparados com a solução analítica das cadeias de integradores.
    T, a_ang, du1 = 2.0, 0.5, 0.1 * G
    t = np.arange(0.0, T + DT / 2, DT)
    casos = [  # nome, entrada, amplitude, índice do ângulo, índice da posição, ângulo e posição analíticos
        ("u1", 0, du1, None, 2, None, lambda t: -0.5 * du1 * t**2, "Degrau em u₁ (empuxo +0,1 g)"),
        ("u2", 1, a_ang, 6, 1, lambda t: 0.5 * a_ang * t**2, lambda t: G * a_ang * t**4 / 24, "Degrau em u₂ = φ̈ (+0,5 rad/s²)"),
        ("u3", 2, a_ang, 7, 0, lambda t: 0.5 * a_ang * t**2, lambda t: -G * a_ang * t**4 / 24, "Degrau em u₃ = θ̈ (+0,5 rad/s²)"),
        ("u4", 3, a_ang, 8, None, lambda t: 0.5 * a_ang * t**2, None, "Degrau em u₄ = ψ̈ (+0,5 rad/s²)"),
    ]
    print(f"\n   degrau a partir do hover, {T:.0f} s:   {'não linear':>11} {'linear':>9} {'analítico':>10}")
    fig, ax = plt.subplots(4, 2, figsize=(11, 11))
    erro_max = 0.0
    for r, (nome, j, amp, i_ang, i_pos, ana_ang, ana_pos, tit) in enumerate(casos):
        u = ue.copy(); u[j] += amp
        Xn = simular(g_nl, xe, lambda x: u, t)[0] - xe
        Xl = simular(linear, xe, lambda x: u, t)[0] - xe
        a0, a1 = ax[r]
        if i_ang is not None:
            erro_max = max(erro_max, abs(Xl[-1, i_ang] - ana_ang(t[-1])))
            print(f"   {nome} {NOMES[i_ang]:7}{'':16}{np.degrees(Xn[-1, i_ang]):10.2f}° {np.degrees(Xl[-1, i_ang]):8.2f}° {np.degrees(ana_ang(t[-1])):9.2f}°")
            a0.plot(t, np.degrees(Xn[:, i_ang]), lw=2, label="não linear")
            a0.plot(t, np.degrees(Xl[:, i_ang]), "--", lw=1.5, label="linear")
            a0.plot(t[::200], np.degrees(ana_ang(t[::200])), "k.", label="analítico")
            a0.set_ylabel(f"{NOMES[i_ang]} [graus]")
        else:
            a0.plot(t, -Xn[:, 5], lw=2, label="não linear"); a0.plot(t, -Xl[:, 5], "--", lw=1.5, label="linear")
            a0.plot(t[::200], du1 * t[::200], "k.", label="analítico"); a0.set_ylabel("velocidade de subida −ż [m/s]")
        a0.set_title(tit, fontsize=10)
        if i_pos is not None:
            s = -1 if i_pos == 2 else 1
            erro_max = max(erro_max, abs(Xl[-1, i_pos] - ana_pos(t[-1])))
            rot = "altura" if i_pos == 2 else NOMES[i_pos]
            print(f"   {nome} {rot:7}{'':16}{s * Xn[-1, i_pos]:10.3f}m {s * Xl[-1, i_pos]:8.3f}m {s * ana_pos(t[-1]):9.3f}m")
            if nome in ("u2", "u3"):
                print(f"   {nome} {'altura':7}{'':16}{-Xn[-1, 2]:10.3f}m {-Xl[-1, 2]:8.3f}m {0:9.3f}m   (só o não linear perde altura)")
            a1.plot(t, s * Xn[:, i_pos], lw=2, label="não linear"); a1.plot(t, s * Xl[:, i_pos], "--", lw=1.5, label="linear")
            a1.plot(t[::200], s * ana_pos(t[::200]), "k.", label="analítico")
            a1.set_ylabel("altura −z [m]" if i_pos == 2 else f"{NOMES[i_pos]} [m]")
        else:
            a1.plot(t, -Xn[:, 2], lw=2, label="não linear"); a1.plot(t, -Xl[:, 2], "--", lw=1.5, label="linear")
            a1.set_ylabel("altura −z [m]"); a1.set_ylim(-0.5, 0.5)
            print(f"   {nome} {'x, y, z':7}{'':16}{np.abs(Xn[-1, :3]).max():10.3f}m {np.abs(Xl[-1, :3]).max():8.3f}m {0:9.3f}m   (guinada não move a posição)")
        a1.set_title("posição", fontsize=10)
    for a in ax.flat:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    for a in ax[-1]:
        a.set_xlabel("t [s]")
    fig.suptitle("Cowling (2010): resposta ao degrau em malha aberta a partir do hover (desvios δx)")
    salvar(fig, "degrau_malha_aberta.png")
    confere(erro_max < 1e-9, f"degraus: modelo linear igual à solução analítica (erro {erro_max:.0e})")


# =============================================================================================
# PASSO 4 — GANHO LQR (regra de Bryson: peso = 1 / maior valor aceitável²)
# =============================================================================================
X_MAX = np.array([0.10] * 3 + [0.50] * 3 + [np.radians(10)] * 3 + [2.0] * 3)   # m, m/s, rad, rad/s
U_MAX = np.array([0.5 * G, 20.0, 20.0, 20.0])                                   # m/s², rad/s²


def passo4(A, B):
    titulo("Passo 4 — Ganho LQR")
    Q, R = np.diag(1 / X_MAX**2), np.diag(1 / U_MAX**2)
    print("   pesos: " + ", ".join(f"{n} {q:.2f}" for n, q in zip(["pos", "vel", "âng", "taxa"], np.diag(Q)[::3]))
          + f" | R: δu1 {R[0, 0]:.5f}, u2..u4 {R[1, 1]:.5f}")
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)
    residuo = np.abs(A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T) @ P + Q).max()
    print(f"   Riccati: resíduo {residuo:.1e}; P simétrica e positiva: {np.allclose(P, P.T) and np.all(np.linalg.eigvalsh(P) > 0)}")
    print("   K (4×12); zeros como ·")
    print("        " + "".join(f"{n:>8}" for n in NOMES))
    for i, n in enumerate(ENTRADAS):
        print(f"   {n:4} " + "".join(f"{v:8.2f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
    polos = np.linalg.eigvals(A - B @ K)
    polos = polos[np.argsort(polos.real)]
    print("   polos de A − BK: " + ", ".join(f"{p.real:.2f}{p.imag:+.2f}j" for p in polos[::2]) + " (e conjugados)")
    confere(np.all(polos.real < 0), f"malha fechada estável; constante de tempo dominante {-1 / polos.real.max():.2f} s")
    np.savez(SAIDA / "K_lqr.npz", K=K, Q=Q, R=R, P=P, X_MAX=X_MAX, U_MAX=U_MAX)
    print("   arquivo: dados/simulacao_cowling/K_lqr.npz")
    return K


def lei_lqr(K, x_ref, e_max=None, saturar=True):
    """u = ue − K (x − x_ref), com empuxo limitado a [0, U1_MAX] e, se e_max, erro de posição limitado."""
    ue = np.array([G, 0.0, 0.0, 0.0])

    def u(x):
        e = x - x_ref
        if e_max is not None and np.linalg.norm(e[:3]) > e_max:
            e[:3] *= e_max / np.linalg.norm(e[:3])
        v = ue - K @ e
        if saturar:
            v[0] = np.clip(v[0], 0.0, U1_MAX)
        return v
    return u


def solve(K, x_ref, T, x0=None, max_step=2e-3, **lei):
    """Malha fechada com solve_ivp (passos 5 a 7)."""
    x0 = np.zeros(12) if x0 is None else x0
    u = lei_lqr(K, x_ref, **lei)
    s = solve_ivp(lambda t, x: g_nl(x, u(x)), (0, T), x0, max_step=max_step, rtol=1e-7, atol=1e-9)
    return s.t, s.y.T, s.success


def ref(x, y, subida):
    r = np.zeros(12); r[:3] = [x, y, -subida]        # altura positiva = −z no NED
    return r


# =============================================================================================
# PASSO 5 — LQR NA PLANTA NÃO LINEAR
# =============================================================================================
def passo5(A, B, K):
    titulo("Passo 5 — LQR na planta não linear (u = ue − K(x − x_ref), empuxo saturado)")
    xe = np.zeros(12); xe[2] = -1.0
    ue = np.array([G, 0.0, 0.0, 0.0])
    linear = lambda x, u: A @ (x - xe) + B @ (u - ue)
    t = np.arange(0.0, 4.0 + DT / 2, DT)
    fig, ax = plt.subplots(3, 2, figsize=(12, 9), sharex=True)
    for c, (nome, alvo) in enumerate([("pequeno", (0.2, 0.2, 1.2)), ("grande", (2.0, 2.0, 2.0))]):
        x_ref = np.zeros(12); x_ref[:3] = [alvo[0], alvo[1], -alvo[2]]
        Xn, Un = simular(g_nl, xe, lei_lqr(K, x_ref), t)
        Xl, Ul = simular(linear, xe, lei_lqr(K, x_ref, saturar=False), t)
        u_bruto = ue[0] - (Xn - x_ref) @ K[0]
        print(f"   degrau {nome} até {alvo}: erro final {np.abs(Xn[-1, :3] - x_ref[:3]).max() * 100:.2f} cm | "
              f"inclinação {np.degrees(np.abs(Xn[:, 6:8]).max()):.1f}° (linear {np.degrees(np.abs(Xl[:, 6:8]).max()):.1f}°) | "
              f"u1 saturado {np.sum((u_bruto < 0) | (u_bruto > U1_MAX)) * DT * 1e3:.0f} ms | "
              f"pico u2,u3 {np.abs(Un[:, 1:3]).max():.0f} rad/s² | linear × não linear {np.abs(Xn[:, :3] - Xl[:, :3]).max() * 100:.1f} cm")
        a = ax[0, c]
        for i, (n, s) in enumerate([("x", 1), ("y", 1), ("altura", -1)]):
            a.plot(t, s * Xn[:, i], lw=2, label=f"{n} não linear")
            a.plot(t, s * Xl[:, i], "--", lw=1.2, color=a.lines[-1].get_color(), label=f"{n} linear")
        a.axhline(alvo[0], color="gray", lw=0.6, ls=":"); a.axhline(alvo[2], color="gray", lw=0.6, ls=":")
        a.set_title(f"Degrau {nome}: posição [m]", fontsize=10); a.legend(fontsize=7, ncol=3)
        a = ax[1, c]
        for i, n in [(6, "φ"), (7, "θ")]:
            a.plot(t, np.degrees(Xn[:, i]), lw=2, label=f"{n} não linear")
            a.plot(t, np.degrees(Xl[:, i]), "--", lw=1.2, label=f"{n} linear")
        a.set_title("Ângulos [graus]", fontsize=10); a.legend(fontsize=7, ncol=2)
        a = ax[2, c]
        a.plot(t, Un[:, 0], lw=2, label="u₁ aplicado (saturado)")
        a.plot(t, Ul[:, 0], "--", lw=1.2, label="u₁ linear (sem limite)")
        a.axhline(U1_MAX, color="red", lw=0.8, ls="--", label="limite físico")
        a.axhline(G, color="gray", lw=0.6, ls=":", label="hover (g)")
        a.set_ylim(-5, 30); a.set_title("Empuxo normalizado u₁ [m/s²]", fontsize=10); a.legend(fontsize=7, ncol=2)
        a.set_xlabel("t [s]")
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.suptitle("Cowling (2010) + LQR do hover: planta não linear × modelo linear")
    salvar(fig, "lqr_malha_fechada.png", dpi=120)
    confere(np.isclose(lei_lqr(K, ref(1, 0.5, 1.5))(ref(1, 0.5, 1.5))[0], G), "no alvo, a lei devolve u1 = g (compensa a gravidade)")
    _, X, _ = solve(K, ref(1.0, 0.5, 1.5), 5.0, max_step=1e-3)
    erro, ang = np.abs(X[-1, :3] - ref(1.0, 0.5, 1.5)[:3]).max(), np.degrees(np.abs(X[:, 6:8]).max())
    confere(erro < 0.01 and ang < 90, f"do chão até (1; 0,5; 1,5) m: erro final {erro * 100:.2f} cm, inclinação máx. {ang:.1f}°")


# =============================================================================================
# PASSO 6 — QUANDO O DRONE CAPOTA
# =============================================================================================
def passo6(K):
    titulo("Passo 6 — Quando o drone capota (degrau de posição com o LQR do hover)")

    def voo(dx, dy, subida):
        _, X, ok = solve(K, ref(dx, dy, subida), 8.0)
        return np.degrees(np.abs(X[:, 6:8]).max()), np.min(-X[:, 2])

    print("   degrau só em x:   " + "  ".join(f"{d:.1f} m → {voo(d, 0, 0)[0]:.0f}°" for d in [0.5, 1, 1.5, 2, 2.5, 3]))

    def limiar(cond, lo, hi, n=14):
        for _ in range(n):
            m = (lo + hi) / 2
            lo, hi = (lo, m) if cond(m) else (m, hi)
        return (lo + hi) / 2

    for nome, (fx, fy, sub) in [("só x", (1, 0, 0)), ("diagonal x = y", (1, 1, 0)), ("x e subir 1 m", (1, 0, 1))]:
        d90 = limiar(lambda d: voo(fx * d, fy * d, sub)[0] > 90, 0.5, 4)
        dch = limiar(lambda d: voo(fx * d, fy * d, sub)[1] < -1.0, 0.5, 4.5)
        print(f"   {nome:15}: passa de 90° com {d90:.2f} m; cai mais de 1 m com {dch:.2f} m")
        if nome == "só x":
            confere(2.3 < d90 < 2.6, f"capota a partir de ~{d90:.1f} m de degrau (ganho de ~{np.degrees(-K[2, 0] / K[2, 7]):.0f}°/m)")


# =============================================================================================
# PASSO 7 — SATURAÇÃO DO ERRO DE POSIÇÃO
# =============================================================================================
def passo7(K):
    titulo("Passo 7 — Saturação do erro de posição: e_sat = e·min(1, E_MAX/‖e‖)")
    v = -K[2, 0] / -K[2, 3]
    print(f"   longe do alvo o drone viaja a v = (K_x/K_ẋ)·E_MAX = {v:.2f}·E_MAX m/s")
    casos = [None, 1.0, 0.5, 0.25]
    print("   degrau x | " + " | ".join(f"{'sem saturação' if c is None else f'E_MAX = {c} m':^22}" for c in casos))
    tudo_ok = True
    for d in [1, 2, 3, 5, 10]:
        linha = []
        for c in casos:
            T = max(8.0, 2.5 * d / max(v * (c or 5), 0.1) + 5)
            t, X, _ = solve(K, ref(d, 0, 0), T, max_step=5e-3, e_max=c)
            ang, queda = np.degrees(np.abs(X[:, 6:8]).max()), max(0.0, X[:, 2].max())
            dist = np.linalg.norm(X[:, :3] - ref(d, 0, 0)[:3], axis=1)
            chega = f"{t[np.argmax(dist < 0.05)]:4.1f} s" if np.any(dist < 0.05) else "   —  "
            ok = ang < 90 and queda < 1.0 and dist[-1] < 0.01
            tudo_ok &= ok if c == 0.5 else True
            linha.append(f"{ang:5.1f}° {queda:4.2f} m {chega} {'✓' if ok else '✗'}")
        print(f"   {d:6.0f} m | " + " | ".join(linha))
    print("   (inclinação máxima, maior queda, tempo até 5 cm do alvo; ✓ = não capota, não cai 1 m e chega)")
    confere(tudo_ok, "com E_MAX = 0,5 m o drone chega até 10 m sem capotar (inclinação ~19°)")

    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for c, cor in [(None, "#D85A30"), (0.5, "#1D9E75")]:
        t, X, _ = solve(K, ref(5, 0, 0), 12.0, max_step=5e-3, e_max=c)
        rot = "sem saturação" if c is None else f"E_MAX = {c} m"
        ax[0].plot(t, X[:, 0], color=cor, lw=2, label=rot)
        ax[1].plot(t, np.degrees(X[:, 7]), color=cor, lw=2, label=rot)
        ax[2].plot(t, -X[:, 2], color=cor, lw=2, label=rot)
    ax[0].axhline(5, color="gray", ls=":"); ax[0].set_ylabel("x [m]"); ax[0].set_ylim(-1, 9)
    for s in (1, -1):
        ax[1].axhline(90 * s, color="red", ls="--", lw=0.8)
    ax[1].set_ylabel("θ [graus]"); ax[1].set_ylim(-200, 200)
    ax[2].set_ylabel("variação de altura [m]"); ax[2].set_ylim(-3, 1); ax[2].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3); a.legend(fontsize=8)
    fig.suptitle("Degrau de 5 m em x: LQR puro × LQR com saturação do erro de posição")
    salvar(fig, "saturacao_referencia.png")


# =============================================================================================
def main():
    args = argparse.ArgumentParser(description="Modelo de Cowling (NED): linearização, LQR e validação.")
    args.add_argument("--rapido", action="store_true", help="pula os passos 6 e 7")
    args = args.parse_args()
    inicio = time.time()

    titulo("Passo 1 — Modelo não linear (NED)")
    print("   12 estados: " + " ".join(NOMES) + " | entradas: u1 = empuxo/massa, u2..u4 = φ̈, θ̈, ψ̈")
    A, B = passo2()
    passo3(A, B)
    K = passo4(A, B)
    passo5(A, B, K)
    if not args.rapido:
        passo6(K)
        passo7(K)

    titulo(f"Resumo ({time.time() - inicio:.0f} s)")
    for ok, texto in CHECAGENS:
        print(f"   [{'✓' if ok else '✗'}] {texto}")


if __name__ == "__main__":
    main()
