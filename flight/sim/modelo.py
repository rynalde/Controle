"""Modelo de projeto do Crazyflie (Cowling et al., 2010), LQR, trajetórias e simulador em Python.

Referencial do Bitcraze (o mesmo do firmware e do MuJoCo): x para a frente, y para a esquerda,
z para cima. Rolagem φ em torno de x, arfagem θ em torno de y (θ > 0 abaixa o nariz e acelera
para a frente), guinada ψ em torno de z. O estado z é a própria altura.

Estado   x = [x, y, z, ẋ, ẏ, ż, φ, θ, ψ, φ̇, θ̇, ψ̇]
Entrada  u = [u1, u2, u3, u4] = [empuxo/massa, φ̈, θ̈, ψ̈]
"""
from pathlib import Path

import control
import numpy as np

RAIZ = Path(__file__).resolve().parents[2]
FIGURAS = RAIZ / "knowledge" / "documents" / "trajectory" / "figures"   # figuras do documento
SAIDA = RAIZ / "out"                                     # registros de voo (fora do git)

G = 9.81
M = 0.030                         # kg, Crazyflie 2.1 + Lighthouse Deck
KF = 2.12e-8                      # N·s²/rad², empuxo por rotor (F_i = KF·ω_i²)
OMEGA_MAX = 2618.0                # rad/s, rotação máxima dos motores (25 000 RPM)
U1_MAX = 4 * KF * OMEGA_MAX**2 / M  # m/s², empuxo máximo normalizado (≈ 1,97 g)
BRACO_XY = 0.046 / np.sqrt(2)     # m, projeção do braço em x e em y (configuração em X)
K_TORQUE = 0.0069929              # m, razão torque de reação / empuxo (THRUST2TORQUE do firmware)
# Alocação do Crazyflie: M1 frente-direita, M2 trás-direita, M3 trás-esquerda, M4 frente-esquerda.
MIXER = np.array([[1, 1, 1, 1],
                  [-BRACO_XY, -BRACO_XY, BRACO_XY, BRACO_XY],     # τx = Σ y_i F_i
                  [-BRACO_XY, BRACO_XY, BRACO_XY, -BRACO_XY],     # τy = −Σ x_i F_i
                  [-K_TORQUE, K_TORQUE, -K_TORQUE, K_TORQUE]])    # τz: reação dos rotores
ANG_MAX_DEG = 20.0                # graus, inclinação máxima do firmware (PID_VEL_ROLL/PITCH_MAX)
DT_SIM = 1e-3                     # s, passo da planta (RK4)
ALTURA = 1.0                      # m, altura de voo


# ---------------------------------------------------------------------------------------------
# Modelo
# ---------------------------------------------------------------------------------------------
def g_nl(x, u, eficiencia=1.0, vento=(0.0, 0.0, 0.0)):
    """Modelo não linear com ψ = 0 na translação. 'eficiencia' escala o empuxo real (0,9 = bateria
    fraca) e 'vento' soma uma aceleração externa constante [m/s²]; ambos são perturbações de teste."""
    _, _, _, vx, vy, vz, ph, th, _, p, q, r = x
    u1, u2, u3, u4 = u
    u1 = eficiencia * u1
    return np.array([vx, vy, vz, u1 * np.cos(ph) * np.sin(th) + vento[0], -u1 * np.sin(ph) + vento[1],
                     u1 * np.cos(ph) * np.cos(th) - G + vento[2], p, q, r, u2, u3, u4])


def omega(u1):
    """Rotação média dos rotores [rad/s] para o empuxo normalizado u1: m·u1 = 4·KF·ω²."""
    return np.sqrt(M * np.maximum(u1, 0) / (4 * KF))


def matrizes():
    """A, B e C do hover (C mede x, y, z e ψ)."""
    A = np.zeros((12, 12)); B = np.zeros((12, 4))
    A[0, 3] = A[1, 4] = A[2, 5] = 1; A[6, 9] = A[7, 10] = A[8, 11] = 1
    A[3, 7] = G; A[4, 6] = -G                          # ẍ = g θ ;  ÿ = −g φ
    B[5, 0] = 1; B[9, 1] = B[10, 2] = B[11, 3] = 1
    C = np.zeros((4, 12)); C[0, 0] = C[1, 1] = C[2, 2] = C[3, 8] = 1
    return A, B, C


# ---------------------------------------------------------------------------------------------
# LQR
# ---------------------------------------------------------------------------------------------
def pesos(pos=0.1, vel=0.5, ang_deg=10.0, taxa=2.0, du1=0.5 * G, acc_ang=20.0):
    """Regra de Bryson: peso = 1 / (máximo aceitável)²."""
    xm = np.array([pos] * 3 + [vel] * 3 + [np.radians(ang_deg)] * 3 + [taxa] * 3)
    um = np.array([du1, acc_ang, acc_ang, acc_ang])
    return np.diag(1 / xm**2), np.diag(1 / um**2)


def lqr(Q=None, R=None):
    A, B, _ = matrizes()
    if Q is None:
        Q, R = pesos()
    return np.asarray(control.lqr(A, B, Q, R)[0])


def discretizar(dt):
    A, B, _ = matrizes()
    sd = control.c2d(control.ss(A, B, np.eye(12), 0), dt, method="zoh")
    return sd.A, sd.B


def dlqr(dt, Q=None, R=None):
    """Ganho do LQR discreto (ZOH), com Q e R escalados por dt para equivaler ao contínuo."""
    if Q is None:
        Q, R = pesos()
    Ad, Bd = discretizar(dt)
    return np.asarray(control.dlqr(Ad, Bd, Q * dt, R * dt)[0])


# ---------------------------------------------------------------------------------------------
# Trajetórias: devolvem t e a posição p(t) = [x, y, z]
# ---------------------------------------------------------------------------------------------
def suave7(s):
    """Polinômio de 7ª ordem de 0 a 1 com velocidade, aceleração e jerk nulos nas pontas."""
    s = np.clip(s, 0, 1)
    return 35 * s**4 - 84 * s**5 + 70 * s**6 - 20 * s**7


def fase_com_rampa(t, w, t_rampa, t_parada=1.0):
    """Ângulo de uma trajetória periódica: a velocidade angular sobe suave de 0 a w, mantém-se e
    desce suave a 0; o drone fica parado no último t_parada segundos."""
    dt = t[1] - t[0]
    t_desce = t[-1] + dt - t_parada - t_rampa
    wt = w * suave7(t / t_rampa) * (1 - suave7((t - t_desce) / t_rampa))
    return np.cumsum(wt) * dt


def circulo(T=13.0, raio=0.5, periodo=4.0, altura=ALTURA, t_rampa=2.0, dt=DT_SIM):
    t = np.arange(0, T, dt)
    a = fase_com_rampa(t, 2 * np.pi / periodo, t_rampa)
    return t, np.stack([raio * np.sin(a), raio * (1 - np.cos(a)), altura + 0 * t], 1)


def oito(T=15.0, a=0.6, periodo=6.0, altura=ALTURA, t_rampa=2.0, dt=DT_SIM):
    t = np.arange(0, T, dt)
    f = fase_com_rampa(t, 2 * np.pi / periodo, t_rampa)
    return t, np.stack([a * np.sin(f), 0.5 * a * np.sin(2 * f), altura + 0 * t], 1)


def waypoints(pts=((0, 0, 1.0), (1, 0, 1.5), (1, 1, 1.5), (0, 1, 1.0), (0, 0, 1.0)), t_seg=2.5, t_fim=2.0,
              dt=DT_SIM):
    """Trechos de 7ª ordem entre waypoints, parando em cada um."""
    pts = np.array(pts, float)
    n = len(pts) - 1
    t = np.arange(0, n * t_seg + t_fim, dt)
    i = np.minimum((t // t_seg).astype(int), n - 1)
    s = (t - i * t_seg) / t_seg
    return t, pts[i] + (pts[i + 1] - pts[i]) * suave7(s)[:, None]


def ponto(x, y, z, T, dt=DT_SIM):
    t = np.arange(0, T, dt)
    return t, np.tile([x, y, z], (len(t), 1)).astype(float)


def trajetoria(nome, dt=DT_SIM, duracao_hover=6.0):
    """As cinco trajetórias dos voos: hover, degrau (30 cm em x e y, 20 cm em z, em t = 1 s),
    círculo, oito e waypoints."""
    if nome == "hover":
        return ponto(0, 0, ALTURA, duracao_hover, dt)
    if nome == "degrau":
        t = np.arange(0, 6.0, dt)
        return t, np.array([0, 0, ALTURA]) + np.tile([0.3, 0.3, 0.2], (len(t), 1)) * (t[:, None] >= 1.0)
    return {"circulo": circulo, "oito": oito, "waypoints": waypoints}[nome](dt=dt)


# ---------------------------------------------------------------------------------------------
# Planicidade diferencial: estado e entrada de referência a partir da posição (ψ = 0)
# ---------------------------------------------------------------------------------------------
def planicidade(t, p):
    dt = t[1] - t[0]
    pos = np.asarray(p, float)
    vel = np.gradient(pos, dt, axis=0)
    acc = np.gradient(vel, dt, axis=0)
    ax, ay, az = acc.T
    u1 = np.sqrt(ax**2 + ay**2 + (G + az) ** 2)        # empuxo
    phi = np.arcsin(np.clip(-ay / u1, -1, 1))            # de ÿ = −u1 sinφ
    th = np.arctan2(ax, G + az)                          # de ẍ = u1 cosφ sinθ e z̈ = u1 cosφ cosθ − g
    dphi = np.gradient(phi, dt); dth = np.gradient(th, dt)
    X = np.zeros((len(t), 12))
    X[:, 0:3] = pos; X[:, 3:6] = vel
    X[:, 6] = phi; X[:, 7] = th; X[:, 9] = dphi; X[:, 10] = dth
    U = np.stack([u1, np.gradient(dphi, dt), np.gradient(dth, dt), 0 * t], 1)
    return X, U


def referencia(t, p, nivel=3):
    """nivel 1: só posição; 2: posição + velocidade; 3: planicidade completa (estado + u_ref)."""
    Xf, Uf = planicidade(t, p)
    if nivel >= 3:
        return Xf, Uf
    X = np.zeros_like(Xf); X[:, 0:3] = Xf[:, 0:3]
    if nivel >= 2:
        X[:, 3:6] = Xf[:, 3:6]
    return X, np.tile([G, 0, 0, 0], (len(t), 1)).astype(float)


# ---------------------------------------------------------------------------------------------
# Simulação: planta não linear a 1 kHz (RK4), controlador digital a f_ctrl (ZOH)
# ---------------------------------------------------------------------------------------------
def rk4(f, x, u, dt):
    k1 = f(x, u); k2 = f(x + dt / 2 * k1, u); k3 = f(x + dt / 2 * k2, u); k4 = f(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular(t, Xr, Ur, K, f_ctrl=1000.0, x0=None, u1_max=U1_MAX, **pert):
    """u = u_ref − K (x − x_ref), atualizado a f_ctrl; 'pert' vai para g_nl (eficiencia, vento)."""
    n_hold = max(1, int(round(1 / (f_ctrl * DT_SIM))))
    f = lambda x, u: g_nl(x, u, **pert)
    x = Xr[0].copy() if x0 is None else x0.copy()
    x[3:] = 0 if x0 is None else x[3:]                   # parte parado no início da trajetória
    X = np.zeros((len(t), 12)); Uh = np.zeros((len(t), 4))
    u = Ur[0].copy()
    for k in range(len(t)):
        if k % n_hold == 0:
            u = Ur[k] - K @ (x - Xr[k])
            u[0] = np.clip(u[0], 0.0, u1_max)
        X[k] = x; Uh[k] = u
        x = rk4(f, x, u, DT_SIM)
        if not np.all(np.isfinite(x)) or abs(x[2] - Xr[k, 2]) > 50:
            X[k:] = np.nan; break
    return X, Uh


def erro_pos(X, Xr):
    return np.linalg.norm(X[:, :3] - Xr[:, :3], axis=1)
