"""Item 1 da folha, aplicado ao Crazyflie 2.X: recalcula todos os numeros de
docs/item1_controle_drone.md

Rodar (da raiz do repositorio):
    uv run --with numpy --with scipy --with control --with sympy python scripts/controle_drone_item1.py
    uv run ... python scripts/controle_drone_item1.py E0      # so uma etapa
    uv run ... python scripts/controle_drone_item1.py anexo_param anexo_hover

Convencao: ENU (z para cima), como em PLANO_Q2 IV.B.1.

Arquitetura: o firmware do Crazyflie (estimador Kalman + PID) fecha as malhas de
taxa, atitude e empuxo. O item 1 projeta a malha EXTERNA: a planta e o drone ja
estabilizado, com entrada = velocidade comandada (o que as leis de formacao do
repositorio CrazySim ja calculam) e saida = posicao estimada.

Os parametros fisicos (massa, J, k_f...) NAO entram no item 1; ficam no anexo
(funcoes anexo_*) so como referencia do que o firmware faz por dentro.
"""
import sys

import numpy as np
import sympy as sp

G = 9.81  # m/s^2

# Valores de catalogo/literatura, NAO medidos. Fontes ao lado.
M_CF21 = 0.029        # kg, decolagem do CF2.1 com bateria de fabrica (datasheet Rev 3)
M_LH_DECK = 0.0027    # kg, Lighthouse positioning deck (pagina do produto Bitcraze)
M_REF = M_CF21 + M_LH_DECK  # kg, soma de catalogo; drone-models cf2x_L250 usa 0,0319
J_REF = np.diag([16.571710e-6, 16.655602e-6, 29.261652e-6])  # kg m^2, IMRCLab/KIDYCO "crazyflie-21"
BRACO = 0.046         # m, CG ao eixo do motor (92 mm motor a motor / 2)
K_TAU = 0.005964552   # m, torque de guinada / empuxo (Forster 2015, via crazyflie-simulation #60)
K_F = 2.023532265845548e-08  # N/(rad/s)^2, IMRCLab/KIDYCO
T_MAX = 57.9e-3 * G   # N, empuxo total a 93,75 % PWM, CF2.1 em fonte (Bitcraze, pwm-to-thrust)
M_PAYLOAD_MAX = 0.015  # kg, carga maxima recomendada (datasheet CF2.1)

PARAM_FONTES = {
    "m_cf21": "Bitcraze, Datasheet Crazyflie 2.1 Rev 3",
    "m_deck": "Bitcraze, Lighthouse positioning deck, product page",
    "J": "IMRCLab KIDYCO, modelo crazyflie-21 (atribuicao a Forster 2015 nao confirmada)",
    "k_tau": "Forster (2015), citado em bitcraze/crazyflie-simulation issue #60",
    "k_f": "IMRCLab KIDYCO, modelo crazyflie-21",
    "T_max": "Bitcraze docs, crazyflie-firmware, PWM to thrust (2021, CF2.1)",
}


def anexo_param():
    titulo("Parametros de referencia (catalogo/literatura, NAO medidos)")
    print(f"m = {M_CF21} + {M_LH_DECK} = {M_REF:.4f} kg  (deck usa {M_LH_DECK / M_PAYLOAD_MAX:.0%} da carga max. de 15 g)")
    print(f"J = diag{tuple(np.diag(J_REF))} kg m^2")
    print(f"braco l = {BRACO} m, projecao l/sqrt2 = {BRACO / np.sqrt(2):.5f} m")
    print(f"k_tau = {K_TAU} m, k_f = {K_F:.4e} N/(rad/s)^2")
    print(f"T* = m g = {M_REF * G:.4f} N  -> f_i* = {M_REF * G / 4:.4f} N por motor")
    print(f"Omega_i* = sqrt(f_i*/k_f) = {np.sqrt(M_REF * G / 4 / K_F):.0f} rad/s")
    print(f"T_max = {T_MAX:.4f} N  -> T_max/(m g) = {T_MAX / (M_REF * G):.3f}")
    print(f"faixa de dT: [{-M_REF * G:.4f}, {T_MAX - M_REF * G:.4f}] N")


def titulo(txt):
    print("\n" + "=" * 70 + "\n" + txt + "\n" + "=" * 70)


# ----------------------------------------------------------------------------
# ANEXO . Linearizacao fisica em hover (nao usada no projeto do item 1)
# ----------------------------------------------------------------------------
def modelo_nao_linear_simbolico():
    """f(x,u) de PLANO_Q2 IV.B.3 (sem arrasto), em ENU, ZYX."""
    px, py, pz, vx, vy, vz = sp.symbols("x y z vx vy vz", real=True)
    phi, th, psi, pb, qb, rb = sp.symbols("phi theta psi p_b q_b r_b", real=True)
    T, tx, ty, tz = sp.symbols("T tau_x tau_y tau_z", real=True)
    m, g, Jxx, Jyy, Jzz = sp.symbols("m g J_xx J_yy J_zz", positive=True)

    Re3 = sp.Matrix([
        sp.cos(phi) * sp.sin(th) * sp.cos(psi) + sp.sin(phi) * sp.sin(psi),
        sp.cos(phi) * sp.sin(th) * sp.sin(psi) - sp.sin(phi) * sp.cos(psi),
        sp.cos(phi) * sp.cos(th),
    ])
    W = sp.Matrix([
        [1, sp.sin(phi) * sp.tan(th), sp.cos(phi) * sp.tan(th)],
        [0, sp.cos(phi), -sp.sin(phi)],
        [0, sp.sin(phi) / sp.cos(th), sp.cos(phi) / sp.cos(th)],
    ])
    J = sp.diag(Jxx, Jyy, Jzz)
    w = sp.Matrix([pb, qb, rb])
    tau = sp.Matrix([tx, ty, tz])

    v = sp.Matrix([vx, vy, vz])
    vdot = (-m * g * sp.Matrix([0, 0, 1]) + Re3 * T) / m
    etadot = W * w
    wdot = J.inv() * (tau - w.cross(J * w))

    x = sp.Matrix([px, py, pz, vx, vy, vz, phi, th, psi, pb, qb, rb])
    u = sp.Matrix([T, tx, ty, tz])
    f = sp.Matrix.vstack(v, vdot, etadot, wdot)
    hover = {px: 0, py: 0, pz: 0, vx: 0, vy: 0, vz: 0, phi: 0, th: 0, psi: 0,
             pb: 0, qb: 0, rb: 0, T: m * g, tx: 0, ty: 0, tz: 0}
    return f, x, u, hover, (m, g, Jxx, Jyy, Jzz)


def anexo_hover():
    titulo("ANEXO . Linearizacao em hover (Jacobianas simbolicas, ENU, psi*=0)")
    f, x, u, hover, (m, g, Jxx, Jyy, Jzz) = modelo_nao_linear_simbolico()

    f_eq = sp.simplify(f.subs(hover))
    print("f(x*,u*) =", list(f_eq), "-> hover e equilibrio:", all(e == 0 for e in f_eq))

    A = sp.simplify(f.jacobian(x).subs(hover))
    B = sp.simplify(f.jacobian(u).subs(hover))
    nomes = [str(s) for s in x]
    print("\nLinhas nao nulas de A e B (12x12, 12x4):")
    for i in range(12):
        termos = [f"{A[i, j]}*d{nomes[j]}" for j in range(12) if A[i, j] != 0]
        termos += [f"{B[i, j]}*d{str(u[j])}" for j in range(4) if B[i, j] != 0]
        print(f"  d{nomes[i]}' = " + " + ".join(termos))

    # Subsistemas: indices em x e coluna de u
    sub = {
        "altitude": ([2, 5], 0),
        "guinada": ([8, 11], 3),
        "longitudinal": ([0, 3, 7, 10], 2),
        "lateral": ([1, 4, 6, 9], 1),
    }
    s = sp.symbols("s")
    # Confere que os blocos sao desacoplados: A permutado e bloco-diagonal
    ordem = sum((idx for idx, _ in sub.values()), [])
    Ap = A.extract(ordem, ordem)
    Bp = B.extract(ordem, [0, 3, 2, 1])
    blocos = sp.diag(*[A.extract(idx, idx) for idx, _ in sub.values()])
    bblocos = sp.diag(*[B.extract(idx, [c]) for idx, c in sub.values()])
    print("\nA permutado == blkdiag(A_i):", sp.simplify(Ap - blocos) == sp.zeros(12, 12))
    print("B permutado == blkdiag(B_i):", sp.simplify(Bp - bblocos) == sp.zeros(12, 4))

    print("\nTabela dos 4 subsistemas:")
    for nome, (idx, c) in sub.items():
        Ai = A.extract(idx, idx)
        Bi = B.extract(idx, [c])
        Ci = sp.zeros(1, len(idx))
        Ci[0, 0] = 1
        Gi = sp.simplify((Ci * (s * sp.eye(len(idx)) - Ai).inv() * Bi)[0, 0])
        print(f"  {nome:13s} estados={[nomes[k] for k in idx]} entrada={u[c]} "
              f"ordem={len(idx)} G(s)={Gi} autovalores={list(Ai.eigenvals().items())}")

    titulo("ANEXO . Subsistema de altitude fisico: x=[dz, dzdot], u=dT, y=dz")
    idx, c = sub["altitude"]
    Az = A.extract(idx, idx)
    Bz = B.extract(idx, [c])
    print("A =", Az.tolist(), " B =", Bz.tolist(), " C = [[1, 0]]  D = [[0]]")
    Az_n = np.array(Az, dtype=float)
    Bz_n = np.array(Bz.subs(m, M_REF), dtype=float)
    print(f"Com m = {M_REF:.4f} kg (catalogo, nao medido): B = {Bz_n.ravel().round(4).tolist()} 1/kg")
    print(f"T* = m g = {M_REF * G:.4f} N")
    print("Outros blocos com J_REF: 1/J_zz = %.0f, g/J_yy = %.4e, -g/J_xx = %.4e"
          % (1 / J_REF[2, 2], G / J_REF[1, 1], -G / J_REF[0, 0]))
    return dict(A=Az_n, B=Bz_n, C=np.array([[1.0, 0.0]]), D=np.zeros((1, 1)))


# ----------------------------------------------------------------------------
# E0 . Modelo por eixo do drone estabilizado pelo firmware
# ----------------------------------------------------------------------------
TS_SETPOINT = 1 / 20.0  # s, RATE_HZ = 20 em CrazySim (branch formacao-v0, mission.py); escolha de codigo
VMAX = 0.3              # m/s, vmax padrao de velocity_command (formation.py)


def etapa_E0():
    titulo("E0 . Modelo por eixo: entrada = velocidade comandada, saida = posicao")
    s, tau = sp.symbols("s tau", positive=True)

    # (a) cinematico: p' = v_cmd (o firmware segue a velocidade instantaneamente)
    Aa, Ba, Ca = sp.Matrix([[0]]), sp.Matrix([[1]]), sp.Matrix([[1]])
    Ga = sp.simplify((Ca * (s * sp.eye(1) - Aa).inv() * Ba)[0, 0])
    print("(a) x=[p]       A =", Aa.tolist(), " B =", Ba.tolist(), " C =", Ca.tolist(), " G(s) =", Ga)

    # (b) com atraso de 1a ordem: v' = (v_cmd - v)/tau
    Ab = sp.Matrix([[0, 1], [0, -1 / tau]])
    Bb = sp.Matrix([[0], [1 / tau]])
    Cb = sp.Matrix([[1, 0]])
    Gb = sp.factor(sp.simplify((Cb * (s * sp.eye(2) - Ab).inv() * Bb)[0, 0]))
    print("(b) x=[p, v]    A =", Ab.tolist(), " B =", Bb.tolist(), " C =", Cb.tolist(), " G(s) =", Gb)
    print("    autovalores (b):", list(Ab.eigenvals()))
    print("    limite tau->0 de G_b:", sp.limit(Gb, tau, 0), " (recupera o modelo (a))")

    # 3 eixos: blocos identicos e desacoplados
    A3 = sp.kronecker_product(sp.eye(3), Ab)
    B3 = sp.kronecker_product(sp.eye(3), Bb)
    print(f"3 eixos (b): A {A3.shape}, B {B3.shape}, bloco-diagonal =",
          A3 == sp.diag(Ab, Ab, Ab) and B3 == sp.diag(Bb, Bb, Bb))

    print(f"\nT_s do envio de setpoints = {TS_SETPOINT} s ({1 / TS_SETPOINT:.0f} Hz, valor do codigo)")
    print(f"limite de velocidade vmax = {VMAX} m/s (valor do codigo)")
    print("tau: [DADO A OBTER] -> identificar por degrau de velocidade no CrazySim e no drone")
    return dict(Aa=Aa, Ba=Ba, Ab=Ab, Bb=Bb, Cb=Cb)


# ----------------------------------------------------------------------------
# E1 . Controlabilidade, observabilidade e discretizacao ZOH
# ----------------------------------------------------------------------------
TS_POSE_SWARM2 = 1 / 20.0  # s, pose em /cfN/pose (crazyflie_*.yaml do CrazySim: frequency 20)
TS_LOG_CFLIB = 0.020       # s, LogConfig period_in_ms=20 (CrazySim src/drone.py)
TS_FW_POS = 0.010          # s, laco de posicao do firmware a 100 Hz (PLANO IV.E; confirmar na versao)
TAU_EXEMPLO = 0.2          # s, VALOR DE EXEMPLO so para conferir numericamente o ZOH; NAO e dado


def zoh_numerico(A, B, Ts):
    """A_d, B_d por uma exponencial da matriz aumentada [[A, B], [0, 0]] Ts."""
    from scipy.linalg import expm
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A, B
    E = expm(M * Ts)
    return E[:n, :n], E[:n, n:]


def etapa_E1():
    titulo("E1 . Controlabilidade e observabilidade (continuo)")
    s, tau, Ts, t = sp.symbols("s tau T_s t", positive=True)
    A = sp.Matrix([[0, 1], [0, -1 / tau]])
    B = sp.Matrix([[0], [1 / tau]])
    C = sp.Matrix([[1, 0]])
    Co = sp.Matrix.hstack(B, A * B)
    Ob = sp.Matrix.vstack(C, C * A)
    print("(a) Co = [1], Ob = [1] -> posto 1 (controlavel e observavel)")
    print("(b) Co =", Co.tolist(), " det =", sp.simplify(Co.det()), " posto =", Co.rank())
    print("(b) Ob (C=[1 0], so posicao) =", Ob.tolist(), " det =", Ob.det(), " posto =", Ob.rank())
    A3, B3 = sp.kronecker_product(sp.eye(3), A), sp.kronecker_product(sp.eye(3), B)
    C3 = sp.kronecker_product(sp.eye(3), C)
    Co3 = sp.Matrix.hstack(*[A3 ** i * B3 for i in range(6)])
    Ob3 = sp.Matrix.vstack(*[C3 * A3 ** i for i in range(6)])
    print("(b) 3 eixos: posto Co =", Co3.rank(), "/ 6, posto Ob =", Ob3.rank(), "/ 6")

    titulo("E1 . Discretizacao ZOH: deducao simbolica")
    Ad = sp.simplify((A * t).exp().subs(t, Ts))
    sig = sp.symbols("sigma", positive=True)
    Bd = sp.simplify(sp.integrate((A * sig).exp(), (sig, 0, Ts)) * B)
    print("(a) A_d = [1], B_d = [T_s]")
    print("(b) A_d =", Ad.tolist())
    print("    B_d =", Bd.tolist())
    print("    autovalores de A_d:", list(Ad.eigenvals()), " = e^{lambda_i T_s}")
    print("    limite tau->0:  A_d ->", Ad.applyfunc(lambda e: sp.limit(e, tau, 0)).tolist(),
          " B_d ->", Bd.applyfunc(lambda e: sp.limit(e, tau, 0)).tolist())
    Cod = sp.Matrix.hstack(Bd, Ad * Bd)
    print("    det Co_d =", sp.factor(sp.simplify(Cod.det())), " (!=0 para T_s>0: o ZOH nao perde controlabilidade)")
    Obd = sp.Matrix.vstack(C, C * Ad)
    print("    det Ob_d =", sp.simplify(Obd.det()))

    titulo("E1 . Conferencia numerica (expm da matriz aumentada)")
    erro = 0.0
    for tau_v in (0.05, 0.1, 0.2, 0.5, 1.0):
        for ts_v in (TS_FW_POS, TS_LOG_CFLIB, TS_POSE_SWARM2, 0.1):
            An = np.array(A.subs(tau, tau_v), dtype=float)
            Bn = np.array(B.subs(tau, tau_v), dtype=float)
            Adn, Bdn = zoh_numerico(An, Bn, ts_v)
            Ads = np.array(Ad.subs({tau: tau_v, Ts: ts_v}), dtype=float)
            Bds = np.array(Bd.subs({tau: tau_v, Ts: ts_v}), dtype=float)
            erro = max(erro, np.abs(Adn - Ads).max(), np.abs(Bdn - Bds).max())
    print(f"max |formula - expm| em 20 combinacoes (tau, T_s): {erro:.2e}")
    Adn, Bdn = zoh_numerico(np.array(A.subs(tau, TAU_EXEMPLO), dtype=float),
                            np.array(B.subs(tau, TAU_EXEMPLO), dtype=float), TS_POSE_SWARM2)
    print(f"exemplo tau={TAU_EXEMPLO} s (VALOR DE EXEMPLO), T_s={TS_POSE_SWARM2} s:")
    print("  A_d =", Adn.round(6).tolist(), " B_d =", Bdn.round(6).ravel().tolist())
    Ae = np.eye(2) + np.array(A.subs(tau, TAU_EXEMPLO), dtype=float) * TS_POSE_SWARM2
    print("  Euler I + A T_s =", Ae.round(6).tolist(), " (erra o (1,2) e o (2,2))")

    titulo("E1 . Criterios para T_s (malha externa)")
    print(f"periodo da pose no Crazyswarm2: {TS_POSE_SWARM2} s; log cflib: {TS_LOG_CFLIB} s; "
          f"laco de posicao do firmware: {TS_FW_POS} s")
    for ts_v in (TS_LOG_CFLIB, TS_POSE_SWARM2):
        for fator in (20, 30):
            print(f"  T_s={ts_v} s, w_s >= {fator} w_BW  ->  w_BW <= {2 * np.pi / (fator * ts_v):.2f} rad/s")
    print("separacao de escalas: w_BW <= (1/tau)/5 a (1/tau)/10 -> depende de tau [DADO A OBTER]")
    k_form = 1.0
    print(f"lei de formacao atual: k = {k_form} 1/s -> polo em -{k_form} rad/s, "
          f"discreto 1 - k T_s = {1 - k_form * TS_POSE_SWARM2}")

    titulo("E1 . Atraso de comunicacao (d amostras) mantem a controlabilidade?")
    for d in (1, 2):
        Aa = np.array(Ad.subs({tau: TAU_EXEMPLO, Ts: TS_POSE_SWARM2}), dtype=float)
        Ba = np.array(Bd.subs({tau: TAU_EXEMPLO, Ts: TS_POSE_SWARM2}), dtype=float)
        n = 2 + d
        Ax = np.zeros((n, n)); Bx = np.zeros((n, 1))
        Ax[:2, :2] = Aa; Ax[:2, 2:3] = Ba
        for i in range(2, n - 1):
            Ax[i, i + 1] = 1.0
        Bx[n - 1, 0] = 1.0
        Cox = np.hstack([np.linalg.matrix_power(Ax, i) @ Bx for i in range(n)])
        print(f"  d={d}: estado [p, v, u_(k-{d})..u_(k-1)], posto Co = {np.linalg.matrix_rank(Cox)} / {n}")
    return dict(Ad=Ad, Bd=Bd)


ETAPAS = {"E0": etapa_E0, "E1": etapa_E1, "anexo_param": anexo_param, "anexo_hover": anexo_hover}

if __name__ == "__main__":
    pedidas = sys.argv[1:] or [k for k in ETAPAS if not k.startswith("anexo")]
    for e in pedidas:
        ETAPAS[e]()
