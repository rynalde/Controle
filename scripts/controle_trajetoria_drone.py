"""Modelo em espaço de estados do Crazyflie com a entrada que o firmware aceita e controlador de trajetória.

Folha do professor: item 2 (modelo não linear), item 3 (modelo linear) e item 1 (DLQR, DLQT).
Confere todos os números e fórmulas da seção 03b do Caderno de Controle de Formação
(caderno/content/formacao/04b-s3b.html).

Entrada do modelo: velocidade pedida no referencial do mundo, u = [vx_cmd, vy_cmd, vz_cmd],
que é o setpoint velocityWorld do firmware (cflib send_velocity_world_setpoint, com yawrate = 0).
Estado: x = [x, y, z, vx, vy, vz, phi, theta]. Saída: posição. Referencial ENU (z para cima),
o do firmware. A translação é a de Cowling et al. (2010) reescrita com z para cima; a rotação
e os motores são substituídos pelas malhas do firmware (ganhos de modelo_nao_linear_drone.py).

Rodar:
    uv run --with numpy --with scipy --with sympy python scripts/controle_trajetoria_drone.py

Partes (passe os nomes como argumentos para rodar só algumas):
    modelo        f(x,u), equilíbrio e Jacobianas em voo pairado
    estrutura     subsistemas, funções de transferência, polos, controlabilidade, observabilidade
    zoh           discretização a 20 Hz
    planicidade   referência de estado e de entrada a partir da trajetória de posição
    polinomio     polinômio de 5º grau repouso a repouso
    projeto       DLQR (Riccati algébrica) e DLQT (recursões de horizonte finito)
    simulacao     rastreamento no modelo de 8 estados e no modelo completo do item 2
    graficos      grava as figuras da seção 03b (só quando pedido; acrescente --with matplotlib)

Os pesos Q e R, a trajetória e o erro inicial são VALORES DE EXEMPLO. A massa é de catálogo
e os ganhos são os padrões do firmware 2026.08; nada foi medido no drone.
"""
import math
import os
import sys

import numpy as np
import sympy as sp
from scipy.linalg import solve_discrete_are

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import modelo_nao_linear_drone as mnl  # noqa: E402

np.set_printoptions(precision=4, suppress=True, linewidth=160)

P = mnl.reduced_numbers()
G = P['g']                      # 9,81 m/s², o mesmo do item 2
KV = P['k_v']                   # rad por (m/s): ganho P da malha de velocidade xy (25 °/(m/s))
KA = P['k_a']                   # 1/s: ganho P da malha de atitude
AZ = P['k_pz'] / P['m']         # 1/s: ganho P da malha de velocidade z, dividido pela massa
ANG_MAX = math.radians(mnl.RP_LIMIT)                 # limite do ângulo pedido (20°)
TM_MIN = 4 * mnl.K_PWM * mnl.THRUST_MIN_PWM / P['m']  # empuxo/massa mínimo
TM_MAX = 4 * mnl.K_PWM * mnl.PWM_MAX / P['m']         # empuxo/massa máximo

TS = 0.05                       # s, passo da malha externa (20 Hz), caderno 03a
V_MAX = 0.3                     # m/s, limite da velocidade pedida (formation.py, velocity_command)
TF = 10.0                       # s, duração da trajetória de exemplo
T_SIM = 12.0                    # s, duração da simulação (2 s parado no destino)
P0 = np.array([0.0, 0.0, 0.5])  # m, partida (ENU)
PF = np.array([1.0, 0.5, 1.0])  # m, destino: 1 m em x, 0,5 m em y, 0,5 m acima
QY = np.eye(3) / 0.05**2        # Bryson: 5 cm de erro aceitável por eixo
R = np.eye(3) / V_MAX**2        # Bryson: 0,3 m/s de comando aceitável por eixo
E0 = np.array([0.10, -0.10, 0.05])   # m, erro inicial de exemplo

NOMES = ['x', 'y', 'z', 'vx', 'vy', 'vz', 'phi', 'theta']


def titulo(txt):
    print("\n" + "=" * 78 + "\n" + txt + "\n" + "=" * 78)


# ----------------------------------------------------------------------------- modelo
def matrizes():
    A = np.zeros((8, 8))
    A[0:3, 3:6] = np.eye(3)
    A[3, 7] = G                 # vx' = g theta
    A[4, 6] = -G                # vy' = -g phi
    A[5, 5] = -AZ               # vz' = az (vz_cmd - vz)
    A[6, 4], A[6, 6] = KA * KV, -KA     # phi' = ka (-kv (vy_cmd - vy) - phi)
    A[7, 3], A[7, 7] = -KA * KV, -KA    # theta' = ka (kv (vx_cmd - vx) - theta)
    B = np.zeros((8, 3))
    B[5, 2] = AZ
    B[6, 1] = -KA * KV
    B[7, 0] = KA * KV
    C = np.zeros((3, 8))
    C[:, 0:3] = np.eye(3)
    return A, B, C


def f_nl(x, u):
    """Modelo não linear de 8 estados, com as saturações do firmware."""
    v, phi, th = x[3:6], x[6], x[7]
    th_d = np.clip(KV * (u[0] - v[0]), -ANG_MAX, ANG_MAX)
    phi_d = -np.clip(KV * (u[1] - v[1]), -ANG_MAX, ANG_MAX)
    tm = np.clip(G + AZ * (u[2] - v[2]), TM_MIN, TM_MAX)
    acc = [tm * math.cos(phi) * math.sin(th), -tm * math.sin(phi), tm * math.cos(phi) * math.cos(th) - G]
    return np.concatenate([v, acc, [KA * (phi_d - phi), KA * (th_d - th)]])


def parte_modelo():
    titulo("modelo · f(x,u), equilíbrio e Jacobianas")
    print(f"g = {G} m/s²; k_v = {KV:.4f} rad/(m/s) (25 °/(m/s)); k_a = {KA:.1f} 1/s; "
          f"a_z = k_pz/m = {P['k_pz']:.4f}/{P['m']} = {AZ:.3f} 1/s")
    print(f"limites: ângulo pedido ±{mnl.RP_LIMIT:.0f}°; empuxo/massa entre {TM_MIN:.2f} e {TM_MAX:.2f} m/s²")
    tb, kiz = P['T_b'], P['k_iz']
    print(f"malha vertical: T_b = {tb:.4f} N (sustenta {tb / G * 1000:.1f} g); k_iz = {kiz:.4f} N/m; "
          f"integral em voo pairado i_z* = (m g - T_b)/k_iz = {(P['m'] * G - tb) / kiz:.4f} m; "
          f"empuxo entre {TM_MIN * P['m']:.4f} e {TM_MAX * P['m']:.4f} N")
    print(f"aceleração máxima: horizontal g tan(20°) = {G * math.tan(ANG_MAX):.2f} m/s²; "
          f"vertical +{TM_MAX - G:.2f} e -{G - TM_MIN:.2f} m/s²")
    xs = sp.symbols('x y z v_x v_y v_z phi theta', real=True)
    us = sp.symbols('v_xc v_yc v_zc', real=True)
    g, kv, ka, az = sp.symbols('g k_v k_a a_z', positive=True)
    vx, vy, vz, phi, th = xs[3:]
    tm = g + az * (us[2] - vz)
    f = sp.Matrix([vx, vy, vz,
                   tm * sp.cos(phi) * sp.sin(th), -tm * sp.sin(phi), tm * sp.cos(phi) * sp.cos(th) - g,
                   ka * (-kv * (us[1] - vy) - phi), ka * (kv * (us[0] - vx) - th)])
    eq = {s: 0 for s in xs[3:] + us}
    print("f(x*, u*) em voo pairado =", list(f.subs(eq)))
    Aj, Bj = f.jacobian(xs).subs(eq), f.jacobian(us).subs(eq)
    print("A = df/dx em voo pairado (linhas vx, vy, vz, phi, theta; colunas vx, vy, vz, phi, theta):")
    sp.pprint(Aj[3:, 3:])
    print("B = df/du (linhas vz, phi, theta):")
    sp.pprint(Bj[5:, :])
    val = {g: G, kv: KV, ka: KA, az: AZ}
    A, B, _ = matrizes()
    ok = np.allclose(np.array(Aj.subs(val), float), A) and np.allclose(np.array(Bj.subs(val), float), B)
    print("Jacobianas simbólicas conferem com as matrizes numéricas usadas no projeto:", ok)
    print("A =\n", A, "\nB =\n", B)


# -------------------------------------------------------------------------- estrutura
def postos(A, B, C):
    n = A.shape[0]
    ctrb = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    obsv = np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(n)])
    return np.linalg.matrix_rank(ctrb), np.linalg.matrix_rank(obsv)


def parte_estrutura():
    titulo("estrutura · subsistemas, polos, controlabilidade, observabilidade")
    A, B, C = matrizes()
    print("posto de controlabilidade e de observabilidade (8 estados): %d e %d de 8" % postos(A, B, C))
    wn = math.sqrt(KA * KV * G)
    print(f"eixos x e y: G(s) = wn²/[s(s² + k_a s + wn²)], wn = sqrt(k_a k_v g) = {wn:.3f} rad/s, "
          f"zeta = k_a/(2 wn) = {KA / (2 * wn):.3f}, k_a k_v = {KA * KV:.3f}, k_a k_v g = {KA * KV * G:.2f}")
    print(f"eixo z: G(s) = 1/[s(tau_z s + 1)], tau_z = 1/a_z = {1 / AZ:.3f} s")
    for nome, ix, iu in (("x [x, vx, theta]", [0, 3, 7], 0), ("y [y, vy, phi]", [1, 4, 6], 1), ("z [z, vz]", [2, 5], 2)):
        As, Bs, Cs = A[np.ix_(ix, ix)], B[np.ix_(ix, [iu])], C[np.ix_([iu], ix)]
        pc, po = postos(As, Bs, Cs)
        print(f"\nsubsistema {nome}: polos {np.round(np.linalg.eigvals(As), 3)}, postos {pc} e {po} de {len(ix)}")
        print("A =\n", As, "\nB =", Bs.ravel())
    s = sp.Symbol('s')
    ix = [0, 3, 7]
    Gx = sp.simplify((sp.Matrix(C[np.ix_([0], ix)]) * (s * sp.eye(3) - sp.Matrix(A[np.ix_(ix, ix)])).inv()
                      * sp.Matrix(B[np.ix_(ix, [0])]))[0])
    print("\nG_x(s) = C (sI - A)^-1 B =", sp.nsimplify(Gx, tolerance=1e-9).evalf(5))


# -------------------------------------------------------------------------------- zoh
def parte_zoh():
    titulo(f"zoh · discretização com T_s = {TS} s")
    A, B, C = matrizes()
    Ad, Bd = mnl.zoh(A, B, TS)
    for nome, ix, iu in (("x [x, vx, theta], entrada vx_cmd", [0, 3, 7], 0),
                         ("y [y, vy, phi], entrada vy_cmd", [1, 4, 6], 1),
                         ("z [z, vz], entrada vz_cmd", [2, 5], 2)):
        print(f"\nbloco {nome}:\nA_d =\n{Ad[np.ix_(ix, ix)]}\nB_d = {np.array2string(Bd[ix, iu], precision=5)}")
        print("polos discretos:", np.round(np.linalg.eigvals(Ad[np.ix_(ix, ix)]), 4))
    a = math.exp(-AZ * TS)
    print(f"\neixo z pela fórmula da seção 03a: a = exp(-T_s/tau_z) = {a:.4f}; tau_z (1 - a) = {(1 - a) / AZ:.5f}; "
          f"T_s - tau_z (1 - a) = {TS - (1 - a) / AZ:.5f}")
    print("posto de controlabilidade e de observabilidade de (A_d, B_d, C): %d e %d de 8" % postos(Ad, Bd, C))


# -------------------------------------------------------- planicidade e polinômio
def referencia():
    """Polinômio de 5º grau repouso a repouso em x, y, z. Devolve x_ref(t) (8) e u_ref(t) (3)."""
    t = sp.Symbol('t', real=True)
    sig = t / TF
    s = 10 * sig**3 - 15 * sig**4 + 6 * sig**5
    p = [sp.Float(P0[i]) + sp.Float(PF[i] - P0[i]) * s for i in range(3)]
    v = [sp.diff(pi, t) for pi in p]
    a = [sp.diff(pi, t, 2) for pi in p]
    tm = sp.sqrt(a[0]**2 + a[1]**2 + (a[2] + G)**2)
    th = sp.atan(a[0] / (a[2] + G))
    phi = -sp.asin(a[1] / tm)
    u = [v[0] + (th + sp.diff(th, t) / KA) / KV,
         v[1] - (phi + sp.diff(phi, t) / KA) / KV,
         v[2] + (tm - G) / AZ]
    fx = sp.lambdify(t, p + v + [phi, th], 'numpy')
    fu = sp.lambdify(t, u, 'numpy')
    x_fim = np.concatenate([PF, np.zeros(5)])

    def x_ref(tt):
        return np.array(fx(tt), float) if tt < TF else x_fim

    def u_ref(tt):
        return np.array(fu(tt), float) if tt < TF else np.zeros(3)

    return x_ref, u_ref, s, t


def parte_planicidade():
    titulo("planicidade · a referência satisfaz o modelo não linear")
    x_ref, u_ref, _, _ = referencia()
    pior = 0.0
    h = 1e-6
    for tt in np.linspace(0.05, TF - 0.05, 400):
        dx = (x_ref(tt + h) - x_ref(tt - h)) / (2 * h)
        pior = max(pior, np.abs(dx - f_nl(x_ref(tt), u_ref(tt))).max())
    print(f"maior |d x_ref/dt - f(x_ref, u_ref)| em 400 instantes: {pior:.1e} (derivada numérica, passo 1e-6)")


def parte_polinomio():
    titulo("polinômio · 5º grau, repouso a repouso")
    x_ref, u_ref, s, t = referencia()
    for nome, e in (("s", s), ("s'", sp.diff(s, t)), ("s''", sp.diff(s, t, 2))):
        print(f"{nome}(0) = {float(e.subs(t, 0)):.3g}   {nome}(T) = {float(e.subs(t, TF)):.3g}")
    sd = sp.lambdify(t, [sp.diff(s, t), sp.diff(s, t, 2)], 'numpy')
    tt = np.linspace(0, TF, 4001)
    v, a = sd(tt)
    print(f"pico de s' = {v.max() * TF:.4f}/T (em t = T/2); pico de |s''| = {np.abs(a).max() * TF**2:.4f}/T²")
    X = np.array([x_ref(k) for k in tt[:-1]])
    U = np.array([u_ref(k) for k in tt[:-1]])
    print(f"trajetória de exemplo: de {P0} a {PF} m em {TF} s")
    print(f"  maior velocidade de referência (módulo): {np.linalg.norm(X[:, 3:6], axis=1).max():.3f} m/s")
    print(f"  maior |theta_ref| = {np.rad2deg(np.abs(X[:, 7]).max()):.3f}°, maior |phi_ref| = {np.rad2deg(np.abs(X[:, 6]).max()):.3f}°")
    print(f"  maior velocidade pedida de referência (módulo): {np.linalg.norm(U, axis=1).max():.3f} m/s (limite {V_MAX})")
    print(f"  u_ref em t = 0: {U[0].round(4)} m/s (não nula: o jerk do polinômio não é zero nas pontas)")


# ---------------------------------------------------------------------------- projeto
def dlqr(Ad, Bd, Q, Rm):
    Pm = solve_discrete_are(Ad, Bd, Q, Rm)
    K = np.linalg.solve(Rm + Bd.T @ Pm @ Bd, Bd.T @ Pm @ Ad)
    return K, Pm


def dlqt(Ad, Bd, C, Qy, Rm, S, r):
    """Rastreador LQ discreto de horizonte finito. r tem N+1 linhas (r_0 ... r_N).

    Recursões para trás, com P_N = C'SC e v_N = C'S r_N:
        K_k  = (R + B'P_{k+1}B)^-1 B'P_{k+1}A
        Kv_k = (R + B'P_{k+1}B)^-1 B'
        P_k  = A'P_{k+1}(A - B K_k) + C'QC
        v_k  = (A - B K_k)'v_{k+1} + C'Q r_k
    Lei: u_k = -K_k x_k + Kv_k v_{k+1}.
    """
    N = len(r) - 1
    n, m = Bd.shape
    Pm = C.T @ S @ C
    v = np.zeros((N + 1, n))
    v[N] = C.T @ S @ r[N]
    Ks = np.zeros((N, m, n))
    Kvs = np.zeros((N, m, n))
    for k in range(N - 1, -1, -1):
        M = np.linalg.inv(Rm + Bd.T @ Pm @ Bd)
        Ks[k] = M @ Bd.T @ Pm @ Ad
        Kvs[k] = M @ Bd.T
        Acl = Ad - Bd @ Ks[k]
        v[k] = Acl.T @ v[k + 1] + C.T @ Qy @ r[k]
        Pm = Ad.T @ Pm @ Acl + C.T @ Qy @ C
        Pm = (Pm + Pm.T) / 2
    return Ks, Kvs, v


def parte_projeto(mostrar=True):
    A, B, C = matrizes()
    Ad, Bd = mnl.zoh(A, B, TS)
    Q = C.T @ QY @ C
    K, Pm = dlqr(Ad, Bd, Q, R)
    if mostrar:
        titulo("projeto · DLQR e DLQT")
        print(f"T_s = {TS} s; Q_y = {QY[0, 0]:.0f} I3 (1/0,05²); R = {R[0, 0]:.2f} I3 (1/0,3²)")
        res = Ad.T @ Pm @ Ad - Pm - Ad.T @ Pm @ Bd @ K + Q
        print(f"resíduo relativo da Riccati algébrica: {np.abs(res).max() / np.abs(Pm).max():.1e}")
        polos = np.linalg.eigvals(Ad - Bd @ K)
        print(f"maior |autovalor| de A_d - B_d K: {np.abs(polos).max():.4f}")
        print("polos de malha fechada:", np.round(polos[np.argsort(-np.abs(polos))], 4))
        print("K (3 x 8), colunas", NOMES, ":\n", K.round(3))
        N = int(round(T_SIM / TS))
        Ks, _, _ = dlqt(Ad, Bd, C, QY, R, QY, np.zeros((N + 1, 3)))
        print(f"DLQT, horizonte N = {N}: maior |K_0 - K_DLQR| = {np.abs(Ks[0] - K).max():.1e}; "
              f"maior |K_(N-1) - K_DLQR| = {np.abs(Ks[-1] - K).max():.2f} (o ganho cai no fim do horizonte)")
    return Ad, Bd, C, K


# -------------------------------------------------------------------------- simulação
def limitar(u):
    n = np.linalg.norm(u)
    return u if n <= V_MAX else u * V_MAX / n


def simular_8(lei, x0, N, sub=50):
    """Modelo não linear de 8 estados, RK4 a 1 ms, comando segurado a cada T_s."""
    X = np.zeros((N + 1, 8))
    U = np.zeros((N, 3))
    X[0] = x0
    h = TS / sub
    for k in range(N):
        U[k] = lei(k, X[k])
        x = X[k]
        for _ in range(sub):
            k1 = f_nl(x, U[k])
            k2 = f_nl(x + h / 2 * k1, U[k])
            k3 = f_nl(x + h / 2 * k2, U[k])
            k4 = f_nl(x + h * k3, U[k])
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        X[k + 1] = x
    return X, U


def simular_completo(lei, x0, N):
    """Modelo completo do item 2: corpo rígido, mixer e a cascata PID do firmware a 1 kHz."""
    x12 = np.zeros(12)
    x12[0:8] = x0
    U = []

    def fn(t, x):
        u = lei(int(round(t / TS)), x[0:8])
        U.append(u)
        return u

    out = mnl.simulate(N * TS, fn, x0=x12, ts_cmd=TS, trim=True)
    passo = int(round(TS * mnl.RATE_MAIN))
    idx = np.arange(0, N * passo, passo)
    X = np.column_stack([out[k][idx] for k in ['x', 'y', 'z', 'vx', 'vy', 'vz', 'phi', 'theta']])
    return X, np.array(U[:N])


def metricas(nome, X, U, Xref):
    n = len(X)
    d = np.linalg.norm(X[:, :3] - Xref[:n, :3], axis=1)
    kf = int(round(TF / TS))
    print(f"{nome}\n  erro de posição: inicial {d[0] * 100:.1f} cm | RMS {np.sqrt((d**2).mean()) * 100:.2f} cm | "
          f"máximo {d.max() * 100:.2f} cm | em t = {TF:.0f} s {d[min(kf, n - 1)] * 100:.2f} cm | final {d[-1] * 100:.2f} cm")
    print(f"  maior inclinação: phi {np.rad2deg(np.abs(X[:, 6]).max()):.2f}°, theta {np.rad2deg(np.abs(X[:, 7]).max()):.2f}° | "
          f"maior velocidade pedida {np.linalg.norm(U, axis=1).max():.3f} m/s "
          f"(no limite em {np.mean(np.linalg.norm(U, axis=1) > V_MAX - 1e-9) * 100:.0f} % dos passos)")


def cenario():
    """Referência amostrada e as três leis de controle, usadas na simulação e nos gráficos."""
    Ad, Bd, C, K = parte_projeto(mostrar=False)
    x_ref, u_ref, _, _ = referencia()
    N = int(round(T_SIM / TS))
    tk = np.arange(N + 1) * TS
    Xref = np.array([x_ref(t) for t in tk])
    Uref = np.array([u_ref(t) for t in tk])
    Ks, Kvs, v = dlqt(Ad, Bd, C, QY, R, QY, Xref @ C.T)

    def lei_a(k, x):                       # realimentação do erro com antecipação pela planicidade
        k = min(k, N - 1)
        return limitar(Uref[k] - K @ (x - Xref[k]))

    def lei_b(k, x):                       # DLQT, referência só de posição
        k = min(k, N - 1)
        return limitar(-Ks[k] @ x + Kvs[k] @ v[k + 1])

    def lei_p(k, x):                       # lei proporcional da formação, k = 1 1/s (comparação)
        k = min(k, N - 1)
        return limitar(1.0 * (Xref[k, :3] - x[:3]))

    return Ad, Bd, K, Ks, Kvs, v, Xref, N, tk, (lei_a, lei_b, lei_p)


def parte_simulacao():
    titulo("simulação · rastreamento da trajetória")
    Ad, Bd, K, Ks, Kvs, v, Xref, N, tk, (lei_a, lei_b, lei_p) = cenario()
    print(f"trajetória: de {P0} a {PF} m em {TF} s, mais {T_SIM - TF:.0f} s parado; T_s = {TS} s; |v_cmd| limitado a {V_MAX} m/s")
    leis = (("(A) u = u_ref - K (x - x_ref), K do DLQR", lei_a),
            ("(B) DLQT de horizonte finito", lei_b),
            ("(P) lei proporcional atual, u = k (p_ref - p), k = 1 1/s", lei_p))
    for rotulo, e0 in (("sem erro inicial", np.zeros(3)), (f"com erro inicial de posição {E0} m", E0)):
        x0 = Xref[0] + np.concatenate([e0, np.zeros(5)])
        for planta, sim in (("modelo de 8 estados (esta seção)", simular_8),
                            ("modelo completo do item 2 (corpo rígido + mixer + cascata PID)", simular_completo)):
            print(f"\n--- {rotulo} · {planta} ---")
            for nome, lei in leis:
                X, U = sim(lei, x0, N)
                metricas(nome, X, U, Xref)

    x = Xref[0].copy()
    d = [0.0]
    for k in range(N):
        x = Ad @ x + Bd @ (-Ks[k] @ x + Kvs[k] @ v[k + 1])
        d.append(np.linalg.norm(x[:3] - Xref[k + 1, :3]))
    d = np.array(d)
    print(f"\n(B) no modelo LINEAR discreto, sem erro inicial: RMS {np.sqrt((d**2).mean()) * 100:.2f} cm, máximo {d.max() * 100:.2f} cm")


# --------------------------------------------------------------------------- gráficos
def parte_graficos():
    """Grava as figuras da seção 03b em caderno/public/figuras/formacao-03b/ (SVG, fundo transparente)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    titulo("gráficos · figuras da seção 03b")
    pasta = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                          '..', 'caderno', 'public', 'figuras', 'formacao-03b'))
    os.makedirs(pasta, exist_ok=True)
    cinza, c1, c2, c3 = '#8B8B8B', '#D97757', '#6A9BCC', '#7FB069'
    plt.rcParams.update({'font.size': 10, 'text.color': cinza, 'axes.labelcolor': cinza, 'axes.edgecolor': cinza,
                         'xtick.color': cinza, 'ytick.color': cinza, 'axes.grid': True, 'grid.color': cinza,
                         'grid.alpha': 0.25, 'legend.frameon': False, 'svg.fonttype': 'none',
                         'axes.spines.top': False, 'axes.spines.right': False})

    def salvar(fig, nome):
        fig.tight_layout()
        fig.savefig(os.path.join(pasta, nome), transparent=True)
        plt.close(fig)
        print("gravado:", os.path.join(pasta, nome))

    Ad, Bd, K, Ks, Kvs, v, Xref, N, tk, (lei_a, lei_b, lei_p) = cenario()
    hover = np.concatenate([P0, np.zeros(5)])

    # 1. degrau de velocidade: modelo de 8 estados contra o modelo completo
    fig, eixos = plt.subplots(1, 2, figsize=(8, 3))
    for ax, i, nome in zip(eixos, (0, 2), ('x', 'z')):
        cmd = np.zeros(3)
        cmd[i] = 0.2
        X8, _ = simular_8(lambda k, x: cmd, hover, 40)
        Xc, _ = simular_completo(lambda k, x: cmd, hover, 40)
        ax.axhline(0.2, color=cinza, ls=':', label='pedida')
        ax.plot(tk[:41], X8[:, 3 + i], color=c1, label='modelo de 8 estados')
        ax.plot(tk[:40], Xc[:, 3 + i], color=c2, ls='--', label='modelo completo')
        ax.set(xlabel='t (s)', ylabel=f'v_{nome} (m/s)', title=f'degrau de 0,2 m/s em {nome}')
        print(f"degrau em {nome}: maior diferença entre os dois modelos = "
              f"{np.abs(X8[:40, 3 + i] - Xc[:, 3 + i]).max() * 1000:.1f} mm/s; pico do completo = {Xc[:, 3 + i].max():.4f} m/s")
    eixos[0].legend()
    salvar(fig, 'degrau.svg')

    # 2. polos no plano z
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    ang = np.linspace(0, 2 * np.pi, 400)
    ax.plot(np.cos(ang), np.sin(ang), color=cinza, lw=1)
    pa, pf = np.linalg.eigvals(Ad), np.linalg.eigvals(Ad - Bd @ K)
    ax.plot(pa.real, pa.imag, 'x', color=c2, ms=8, mew=2, label='malha aberta (A_d)')
    ax.plot(pf.real, pf.imag, 'o', color=c1, ms=6, mfc='none', mew=2, label='malha fechada (A_d − B_d K)')
    ax.set(xlabel='Re(z)', ylabel='Im(z)', xlim=(0.4, 1.1), ylim=(-0.35, 0.35), aspect='equal')
    ax.legend(loc='upper left', fontsize=9)
    salvar(fig, 'polos.svg')

    # 3. rastreamento no modelo completo
    fig, eixos = plt.subplots(1, 2, figsize=(8, 3.2))
    x0 = Xref[0] + np.concatenate([E0, np.zeros(5)])
    Xb, Ub = simular_completo(lei_b, x0, N)
    for i, (nome, cor) in enumerate(zip('xyz', (c1, c2, c3))):
        eixos[0].plot(tk, Xref[:, i], color=cor, ls=':')
        eixos[0].plot(tk[:N], Xb[:, i], color=cor, label=nome)
    eixos[0].set(xlabel='t (s)', ylabel='posição (m)', title='DLQT, erro inicial de 15 cm')
    eixos[0].legend(title='pontilhado: referência', fontsize=9)
    for lei, nome, cor in ((lei_a, 'DLQR + nominal', c1), (lei_b, 'DLQT', c2), (lei_p, 'proporcional', c3)):
        X, _ = simular_completo(lei, Xref[0], N)
        eixos[1].semilogy(tk[1:N], np.linalg.norm(X[1:, :3] - Xref[1:N, :3], axis=1) * 100, color=cor, label=nome)
    eixos[1].set(xlabel='t (s)', ylabel='erro de posição (cm)', title='sem erro inicial')
    eixos[1].legend(fontsize=9)
    salvar(fig, 'rastreamento.svg')

    # 4. esforço de controle no caso com erro inicial
    fig, eixos = plt.subplots(1, 2, figsize=(8, 3))
    for i, (nome, cor) in enumerate(zip('xyz', (c1, c2, c3))):
        eixos[0].step(tk[:N], Ub[:, i], where='post', color=cor, label=f'v_{nome},cmd')
    eixos[0].set(xlabel='t (s)', ylabel='velocidade pedida (m/s)', title='comando do DLQT')
    eixos[0].legend(fontsize=9)
    eixos[1].plot(tk[:N], np.rad2deg(Xb[:, 7]), color=c1, label='θ (arfagem)')
    eixos[1].plot(tk[:N], np.rad2deg(Xb[:, 6]), color=c2, label='φ (rolagem)')
    eixos[1].set(xlabel='t (s)', ylabel='inclinação (°)', title='inclinação do veículo')
    eixos[1].legend(fontsize=9)
    salvar(fig, 'comando.svg')


PARTES = {'modelo': parte_modelo, 'estrutura': parte_estrutura, 'zoh': parte_zoh,
          'planicidade': parte_planicidade, 'polinomio': parte_polinomio,
          'projeto': parte_projeto, 'simulacao': parte_simulacao}
EXTRAS = {'graficos': parte_graficos}   # só roda quando pedido; precisa de matplotlib

if __name__ == '__main__':
    for p in (sys.argv[1:] or list(PARTES)):
        {**PARTES, **EXTRAS}[p]()
