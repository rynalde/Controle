"""Modelo não linear do Crazyflie com o controlador PID do firmware (folha, item 2).

Três camadas, todas em tempo de simulação de 1 kHz (o laço principal do firmware):

  1. Corpo rígido Newton–Euler, 12 estados, ENU, ZYX (plano IV.B.3).
  2. Mixer "legacy" e mapa PWM → empuxo com compensação de bateria (firmware 2026.08).
  3. Cascata PID do firmware: velocidade a 100 Hz, atitude e taxa a 500 Hz, com os mesmos
     ganhos, limites, integradores e convenções de sinal do código C.

Entrada: velocidade comandada no mundo (setpoint velocityWorld, como em
cflib send_velocity_world_setpoint), segurada entre envios. Saída: posição.

O estimador Kalman é suposto perfeito: o firmware recebe o estado verdadeiro, exceto o
giroscópio, que passa pelo mesmo filtro de 80 Hz do driver do sensor. Sem ruído,
sem atraso de rádio, sem efeito solo, sem arrasto, motores sem dinâmica (τ_m = 0, opcional).

O arquivo também guarda a matemática do modelo, feita com SymPy e impressa passo a passo:

  deducao         de onde saem as equações: matriz de rotação R = Rz·Ry·Rx, direção do empuxo
                  R·e3, Newton na translação, relação entre taxas do corpo e dos ângulos (W),
                  Euler na rotação, matriz Γ dos motores, e a comparação com Cowling (2010).
  linearizacao    Jacobianas A = ∂f/∂x e B = ∂f/∂u no pairado, simbólicas, do corpo rígido
                  (12 estados) e do modelo reduzido (firmware como bloco pronto).
  espaco_estados  matrizes A, B, C de cada subsistema, funções de transferência, polos,
                  controlabilidade, observabilidade e discretização ZOH a 20 Hz.

Rode:
  uv run --with numpy --with scipy --with sympy python scripts/modelo_nao_linear_drone.py           # tudo
  uv run --with numpy --with scipy --with sympy python scripts/modelo_nao_linear_drone.py deducao   # uma parte
Partes: deducao linearizacao espaco_estados param hover degrau amplitude malha_externa reduzido
"""
import math
import sys

import numpy as np
import sympy as sp
from scipy.linalg import expm
from scipy.optimize import curve_fit

G = 9.81

# ---------------------------------------------------------------------------------------------
# Parâmetros físicos (catálogo/literatura, não medidos; ver docs/item1_controle_drone.md, Anexo A)
# ---------------------------------------------------------------------------------------------
M = 0.0317                                   # kg, CF2.1 29 g + Lighthouse deck 2,7 g
J = np.diag([16.57e-6, 16.66e-6, 29.26e-6])  # kg·m², IMRCLab crazyflie-21
ARM = 0.046                                  # m, CG ao motor (ARM_LENGTH do firmware)
ARM_XY = ARM / math.sqrt(2)                  # projeção em x e em y, configuração X
K_TAU = 0.0069928948992470565                # m, THRUST2TORQUE (2.1+), torque de guinada / empuxo
TAU_MOTOR = 0.0                              # s, dinâmica do motor; [DADO A OBTER], 0 = instantâneo

# ---------------------------------------------------------------------------------------------
# Constantes do firmware 2026.08, plataforma CF2 (arquivos citados em docs/firmware_crazyflie.md)
# ---------------------------------------------------------------------------------------------
PWM_MAX = 65535
THRUST_MAX = 0.12                 # N por motor (compensação de bateria, hélices 2.1+)
THRUST_MIN = 0.012817578393224994  # N; abaixo disso o motor recebe 0
K_PWM = THRUST_MAX / PWM_MAX      # N por unidade de PWM, por motor

RATE_MAIN, RATE_ATT, RATE_POS = 1000, 500, 100
DT_ATT, DT_POS = 1 / RATE_ATT, 1 / RATE_POS

THRUST_BASE, THRUST_MIN_PWM, THRUST_SCALE = 36000.0, 20000.0, 1000.0
RP_LIMIT = 20.0                   # graus, PID_VEL_ROLL/PITCH_MAX
RP_OVERHEAD = 1.10

GAINS = {  # kp, ki, kd, iLimit, outputLimit
    'vx':  (25.0, 1.0, 0.0, 5000.0, RP_LIMIT * RP_OVERHEAD),
    'vy':  (25.0, 1.0, 0.0, 5000.0, RP_LIMIT * RP_OVERHEAD),
    'vz':  (25.0, 15.0, 0.0, 5000.0, PWM_MAX / 2 / THRUST_SCALE),
    'roll':  (6.0, 3.0, 0.0, 20.0, 0.0),
    'pitch': (6.0, 3.0, 0.0, 20.0, 0.0),
    'yaw':   (6.0, 1.0, 0.35, 360.0, 0.0),
    'rollRate':  (250.0, 500.0, 2.5, 33.3, 0.0),
    'pitchRate': (250.0, 500.0, 2.5, 33.3, 0.0),
    'yawRate':   (120.0, 16.7, 0.0, 166.7, 0.0),
}


class Pid:
    """Cópia de utils/src/pid.c sem filtros (desligados na CF2 para estas malhas, ou kd = 0)."""

    def __init__(self, name, dt):
        self.kp, self.ki, self.kd, self.ilimit, self.olimit = GAINS[name]
        self.dt = dt
        self.reset(0.0)

    def reset(self, actual):
        self.integ, self.prev = 0.0, actual

    def update(self, desired, measured, is_yaw=False):
        err = desired - measured
        delta = -(measured - self.prev)
        if is_yaw:
            err = (err + 180) % 360 - 180
            delta = (delta + 180) % 360 - 180
        out = self.kp * err + self.kd * delta / self.dt
        self.integ = float(np.clip(self.integ + err * self.dt, -self.ilimit, self.ilimit))
        out += self.ki * self.integ
        if self.olimit:
            out = float(np.clip(out, -self.olimit, self.olimit))
        self.prev = measured
        return out


class Lpf2p:
    """utils/src/filter.c: Butterworth de 2ª ordem discreto (lpf2pSetCutoffFreq / lpf2pApply)."""

    def __init__(self, fs, fc):
        ohm = math.tan(math.pi * fc / fs)
        c = 1 + 2 * math.cos(math.pi / 4) * ohm + ohm * ohm
        self.b0 = ohm * ohm / c
        self.b1, self.b2 = 2 * self.b0, self.b0
        self.a1 = 2 * (ohm * ohm - 1) / c
        self.a2 = (1 - 2 * math.cos(math.pi / 4) * ohm + ohm * ohm) / c
        self.d1 = self.d2 = 0.0

    def apply(self, x):
        d0 = x - self.d1 * self.a1 - self.d2 * self.a2
        y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
        self.d2, self.d1 = self.d1, d0
        return y


GYRO_LPF_HZ = 80  # sensors_bmi088_bmp3xx.c, GYRO_LPF_CUTOFF_FREQ, aplicado a 1 kHz


def sat_int16(x):
    return float(np.clip(int(x), -32768, 32767))


class FirmwarePid:
    """controller_pid.c + position_controller_pid.c + attitude_pid_controller.c, modo velocityWorld."""

    def __init__(self, state):
        self.pid = {n: Pid(n, DT_POS if n.startswith('v') else DT_ATT) for n in GAINS}
        roll, pitch, yaw = fw_attitude(state)
        self.pid['roll'].reset(roll)
        self.pid['pitch'].reset(pitch)
        self.pid['yaw'].reset(yaw)
        self.att_des = [roll, pitch, yaw]   # graus, convenção do firmware
        self.thrust = 0.0
        self.out = (0.0, 0.0, 0.0)          # roll, pitch, yaw do rate PID (unidades de PWM)
        self.gyro_lpf = [Lpf2p(RATE_MAIN, GYRO_LPF_HZ) for _ in range(3)]
        self.gyro = np.zeros(3)
        self.log = {}

    def step(self, tick, state, v_cmd_world):
        roll, pitch, yaw = fw_attitude(state)
        # giroscópio lido e filtrado a cada 1 ms (graus/s, referencial do corpo)
        self.gyro = np.array([flt.apply(w) for flt, w in zip(self.gyro_lpf, np.degrees(state[9:12]))])
        if tick % (RATE_MAIN // RATE_POS) == 0:
            cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            vw = state[3:6]
            sp_bx = v_cmd_world[0] * cy + v_cmd_world[1] * sy
            sp_by = v_cmd_world[1] * cy - v_cmd_world[0] * sy
            st_bx = vw[0] * cy + vw[1] * sy
            st_by = -vw[0] * sy + vw[1] * cy
            pitch_d = -self.pid['vx'].update(sp_bx, st_bx)
            roll_d = -self.pid['vy'].update(sp_by, st_by)
            self.att_des[0] = float(np.clip(roll_d, -RP_LIMIT, RP_LIMIT))
            self.att_des[1] = float(np.clip(pitch_d, -RP_LIMIT, RP_LIMIT))
            raw = self.pid['vz'].update(v_cmd_world[2], vw[2])
            t = raw * THRUST_SCALE + THRUST_BASE
            self.thrust = float(np.clip(max(t, THRUST_MIN_PWM), 0, PWM_MAX))
        if tick % (RATE_MAIN // RATE_ATT) == 0:
            # yawrate = 0 em velocityWorld: o yaw desejado fica parado
            rr = self.pid['roll'].update(self.att_des[0], roll)
            pr = self.pid['pitch'].update(self.att_des[1], pitch)
            yr = self.pid['yaw'].update(self.att_des[2], yaw, is_yaw=True)
            gx, gy, gz = self.gyro
            r_out = sat_int16(self.pid['rollRate'].update(rr, gx))
            p_out = sat_int16(self.pid['pitchRate'].update(pr, -gy))
            y_out = sat_int16(self.pid['yawRate'].update(yr, gz))
            self.out = (r_out, p_out, -y_out)
        self.log = {'roll_d': self.att_des[0], 'pitch_d': self.att_des[1], 'thrust': self.thrust}
        return mixer(self.thrust, *self.out)


def fw_attitude(state):
    """Atitude como o firmware a vê: graus, pitch com sinal trocado (kalman_core.c: pitch = -θ)."""
    phi, theta, psi = state[6:9]
    return math.degrees(phi), -math.degrees(theta), math.degrees(psi)


def mixer(thrust, r, p, y):
    """power_distribution_quadrotor.c, modo legacy, + powerDistributionCap. Devolve PWM por motor."""
    r, p = float(int(r / 2)), float(int(p / 2))
    m = np.array([thrust - r + p + y, thrust - r - p - y, thrust + r - p + y, thrust + r + p - y])
    excess = m.max() - PWM_MAX
    if excess > 0:
        m -= excess
    return np.clip(m, 0, PWM_MAX)


def pwm_to_force(pwm):
    """motors.c com compensação de bateria: empuxo pedido = pwm/65535·THRUST_MAX; abaixo do mínimo, 0."""
    f = pwm / PWM_MAX * THRUST_MAX
    return np.where(f < THRUST_MIN, 0.0, f)


# Geometria inferida de powerDistributionForceTorque (M1 frente-direita, M2 trás-direita,
# M3 trás-esquerda, M4 frente-esquerda; x para a frente, y para a esquerda, z para cima).
GAMMA = np.array([
    [1, 1, 1, 1],
    [-ARM_XY, -ARM_XY, ARM_XY, ARM_XY],     # τx = Σ y_i f_i
    [-ARM_XY, ARM_XY, ARM_XY, -ARM_XY],     # τy = −Σ x_i f_i
    [-K_TAU, K_TAU, -K_TAU, K_TAU],         # τz (reação dos rotores)
])


def rot(phi, theta, psi):
    cf, sf, ct, st, cp, sp = map(lambda f, a: f(a), [math.cos, math.sin] * 3,
                                 [phi, phi, theta, theta, psi, psi])
    return np.array([
        [cp * ct, cp * st * sf - sp * cf, cp * st * cf + sp * sf],
        [sp * ct, sp * st * sf + cp * cf, sp * st * cf - cp * sf],
        [-st, ct * sf, ct * cf],
    ])


def rigid_body(x, u):
    """ẋ = f(x, u). x = [p, v, η, ω]; u = [T, τx, τy, τz]."""
    phi, theta, psi = x[6:9]
    w = x[9:12]
    T, tau = u[0], u[1:]
    acc = np.array([0, 0, -G]) + rot(phi, theta, psi)[:, 2] * T / M
    W = np.array([
        [1, math.sin(phi) * math.tan(theta), math.cos(phi) * math.tan(theta)],
        [0, math.cos(phi), -math.sin(phi)],
        [0, math.sin(phi) / math.cos(theta), math.cos(phi) / math.cos(theta)],
    ])
    dw = np.linalg.solve(J, tau - np.cross(w, J @ w))
    return np.concatenate([x[3:6], acc, W @ w, dw])


def rk4(x, u, dt):
    k1 = rigid_body(x, u)
    k2 = rigid_body(x + dt / 2 * k1, u)
    k3 = rigid_body(x + dt / 2 * k2, u)
    k4 = rigid_body(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(t_end, v_cmd_fn, x0=None, ts_cmd=0.05, settle=0.0, trim=False):
    """Simula a 1 kHz. v_cmd_fn(t, x) dá a velocidade no mundo; é amostrada a cada ts_cmd (rádio).
    trim=True começa com o integrador de vz já carregado (hover longo, sem a queda da decolagem)."""
    dt = 1 / RATE_MAIN
    x = np.zeros(12) if x0 is None else x0.copy()
    fw = FirmwarePid(x)
    if trim:
        fw.pid['vz'].integ = (M * G / (4 * K_PWM) - THRUST_BASE) / (THRUST_SCALE * GAINS['vz'][1])
    f = np.full(4, M * G / 4)
    n = int(round((settle + t_end) / dt))
    every = int(round(ts_cmd / dt))
    out = {k: np.zeros(n) for k in ['t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'phi', 'theta', 'thrust', 'cx', 'cz']}
    cmd = np.zeros(3)
    for k in range(n):
        t = k * dt - settle
        if k % every == 0:
            cmd = np.zeros(3) if t < 0 else np.asarray(v_cmd_fn(t, x), float)
        pwm = fw.step(k, x, cmd)
        f_cmd = pwm_to_force(pwm)
        f = f_cmd if TAU_MOTOR == 0 else f + dt / TAU_MOTOR * (f_cmd - f)
        x = rk4(x, GAMMA @ f, dt)
        for key, val in zip(['t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'phi', 'theta', 'thrust', 'cx', 'cz'],
                            [t, *x[0:6], *x[6:8], fw.thrust, cmd[0], cmd[2]]):
            out[key][k] = val
    keep = out['t'] >= 0
    return {k: v[keep] for k, v in out.items()}


# ---------------------------------------------------------------------------------------------
# Partes
# ---------------------------------------------------------------------------------------------
def parte_param():
    print("== Parâmetros ==")
    print(f"m = {M * 1000:.1f} g, J = diag({', '.join(f'{j * 1e6:.2f}' for j in np.diag(J))})·1e-6 kg·m², "
          f"braço = {ARM * 1000:.0f} mm (projeção {ARM_XY * 1000:.2f} mm), k_tau = {K_TAU:.5f} m")
    print("Γ (u = Γ f):")
    print(np.array2string(GAMMA, precision=5, suppress_small=True))
    # conferência: o mixer force-torque do firmware é a inversa de Γ
    fw_inv = np.array([
        [0.25, -0.25 / ARM_XY, -0.25 / ARM_XY, -0.25 / K_TAU],
        [0.25, -0.25 / ARM_XY, 0.25 / ARM_XY, 0.25 / K_TAU],
        [0.25, 0.25 / ARM_XY, 0.25 / ARM_XY, -0.25 / K_TAU],
        [0.25, 0.25 / ARM_XY, -0.25 / ARM_XY, 0.25 / K_TAU],
    ]) / np.array([1, 4, 4, 4]) * np.array([1, 4, 4, 4])
    print(f"Γ · (mixer force-torque do firmware) = I ? erro máx {np.abs(GAMMA @ fw_inv - np.eye(4)).max():.1e}")
    # efeito do mixer legacy em torque, por unidade de comando
    for nome, args in [('roll', (0, 1000, 0, 0)), ('pitch', (0, 0, 1000, 0)), ('yaw', (0, 0, 0, 1000))]:
        m = np.array([args[0] - args[1] / 2 + args[2] / 2 + args[3], args[0] - args[1] / 2 - args[2] / 2 - args[3],
                      args[0] + args[1] / 2 - args[2] / 2 + args[3], args[0] + args[1] / 2 + args[2] / 2 - args[3]])
        print(f"comando legacy {nome} = 1000 → [T, τx, τy, τz] = {np.round(GAMMA @ (m * K_PWM), 8)}")


def parte_hover():
    print("\n== Hover: equilíbrio do corpo rígido e do firmware ==")
    x = np.zeros(12)
    x[2] = 0.5
    print(f"f(x*, u*) com T = mg: máx |ẋ| = {np.abs(rigid_body(x, np.array([M * G, 0, 0, 0]))).max():.1e}")
    r = simulate(8.0, lambda t, x: (0, 0, 0), x0=x)
    i_end = r['t'] > 6
    print(f"PWM de hover previsto mg/(4·k_pwm) = {M * G / (4 * K_PWM):.0f}; "
          f"simulado (média 6–8 s) = {r['thrust'][i_end].mean():.0f}")
    print(f"queda máxima de altura até o integrador de vz carregar: {0.5 - r['z'].min():.4f} m "
          f"(em t = {r['t'][np.argmin(r['z'])]:.2f} s)")
    deficit = M * G / (4 * K_PWM) - THRUST_BASE
    print(f"queda final prevista = déficit/(1000·Ki_vz) = {deficit:.0f}/{THRUST_SCALE * GAINS['vz'][1]:.0f}"
          f" = {deficit / (THRUST_SCALE * GAINS['vz'][1]):.4f} m (sem malha de posição, nada a desfaz)")


# ---------------------------------------------------------------------------------------------
# Matemática do modelo (SymPy): dedução, linearização e espaço de estados
# ---------------------------------------------------------------------------------------------
def show(nome, Mx):
    """Imprime uma matriz simbólica, uma linha por linha da matriz, com colunas alinhadas."""
    Mx = sp.Matrix(Mx)
    cells = [[sp.sstr(Mx[i, j]) for j in range(Mx.cols)] for i in range(Mx.rows)]
    w = [max(len(cells[i][j]) for i in range(Mx.rows)) for j in range(Mx.cols)]
    print(f"{nome} =")
    for row in cells:
        print("   [ " + "   ".join(c.rjust(w[j]) for j, c in enumerate(row)) + " ]")


def shown(nome, arr):
    print(f"{nome} =")
    print("   " + np.array2string(np.asarray(arr, float), precision=4, suppress_small=True).replace("\n", "\n   "))


def rot_sym(phi, theta, psi):
    """R = Rz(ψ)·Ry(θ)·Rx(φ): leva um vetor escrito no corpo para o mundo."""
    c, sn = sp.cos, sp.sin
    Rx = sp.Matrix([[1, 0, 0], [0, c(phi), -sn(phi)], [0, sn(phi), c(phi)]])
    Ry = sp.Matrix([[c(theta), 0, sn(theta)], [0, 1, 0], [-sn(theta), 0, c(theta)]])
    Rz = sp.Matrix([[c(psi), -sn(psi), 0], [sn(psi), c(psi), 0], [0, 0, 1]])
    return Rx, Ry, Rz, Rz * Ry * Rx


def rigid_body_sym():
    """f(x, u) simbólico do corpo rígido. Devolve (f, x, u, parâmetros)."""
    px, py, pz, vx, vy, vz, phi, theta, psi, p, q, r = xs = sp.symbols('x y z v_x v_y v_z phi theta psi p q r', real=True)
    T, tx, ty, tz = us = sp.symbols('T tau_x tau_y tau_z', real=True)
    m, g, Jx, Jy, Jz = sp.symbols('m g J_x J_y J_z', positive=True)
    Rx, Ry, Rz, R = rot_sym(phi, theta, psi)
    e3 = sp.Matrix([0, 0, 1])
    acc = R * e3 * T / m - g * e3
    E = sp.Matrix.hstack(sp.Matrix([1, 0, 0]), Rx.T * sp.Matrix([0, 1, 0]), Rx.T * Ry.T * e3)   # ω = E·η̇
    W = sp.simplify(E.inv())
    w = sp.Matrix([p, q, r])
    Jm = sp.diag(Jx, Jy, Jz)
    dw = Jm.inv() * (sp.Matrix([tx, ty, tz]) - w.cross(Jm * w))
    f = sp.Matrix([vx, vy, vz]).col_join(acc).col_join(W * w).col_join(dw)
    return sp.simplify(f), sp.Matrix(xs), sp.Matrix(us), (m, g, Jx, Jy, Jz), (R, E, W)


def parte_deducao():
    print("\n================ DEDUÇÃO DAS EQUAÇÕES ================")
    phi, theta, psi = sp.symbols('phi theta psi', real=True)
    T, m, g = sp.symbols('T m g', positive=True)
    Rx, Ry, Rz, R = rot_sym(phi, theta, psi)
    e3 = sp.Matrix([0, 0, 1])

    print("\n-- Passo 1. Rotação do corpo para o mundo: R = Rz(ψ)·Ry(θ)·Rx(φ) --")
    show("Rx(φ)", Rx)
    show("Ry(θ)", Ry)
    show("Rz(ψ)", Rz)
    show("R", R)
    print(f"R é ortogonal (Rᵀ·R = I)? {sp.simplify(R.T * R) == sp.eye(3)};  det R = {sp.simplify(R.det())}")

    print("\n-- Passo 2. Direção do empuxo. No corpo o empuxo é T·e3 = [0, 0, T]. No mundo é T·R·e3 --")
    d = sp.simplify(R * e3)
    show("R·e3", d)
    num = np.array(d.subs({phi: 0.3, theta: -0.2, psi: 0.7})).astype(float).ravel()
    print(f"confere com rot() do simulador em (φ, θ, ψ) = (0,3; −0,2; 0,7)? erro {np.abs(num - rot(0.3, -0.2, 0.7)[:, 2]).max():.1e}")

    print("\n-- Passo 3. Newton na translação: m·a = T·R·e3 − m·g·e3 --")
    acc = sp.simplify(d * T / m - g * e3)
    show("[ẍ, ÿ, z̈] (ψ qualquer)", acc)
    acc0 = acc.subs(psi, 0)
    show("[ẍ, ÿ, z̈] com ψ = 0", acc0)
    print("pairado: φ = θ = 0 e T = m·g  ⇒ ", list(sp.simplify(acc0.subs({phi: 0, theta: 0, T: m * g}))))

    print("\n-- Passo 4. Comparação com Cowling et al. (2010), eqs. (8)–(10) --")
    print("Cowling usa z para baixo (NED): a gravidade é +g e o empuxo aponta para −z do corpo. Com u1 = T/m:")
    u1 = sp.Symbol('u_1', positive=True)
    cow = sp.simplify(g * e3 - u1 * (Ry * Rx * e3))
    show("[ẍ, ÿ, z̈] de Cowling", cow)
    print(f"as nossas (z para cima, ψ = 0) são exatamente o oposto? {sp.simplify(acc0.subs(T, u1 * m) + cow) == sp.zeros(3, 1)}")

    print("\n-- Passo 5. Ângulos de Euler × taxas do corpo: ω = E(η)·η̇, logo η̇ = W(η)·ω com W = E⁻¹ --")
    print("ω soma três giros: φ̇ em torno de x do corpo, θ̇ em torno do y intermediário, ψ̇ em torno do z do mundo.")
    f, xs, us, par, (R2, E, W) = rigid_body_sym()
    show("E(η)  (colunas: e1, Rxᵀ·e2, Rxᵀ·Ryᵀ·e3)", E)
    show("W(η) = E⁻¹", W)
    print(f"no pairado W(0) é a identidade (η̇ = ω)? {W.subs({xs[6]: 0, xs[7]: 0}) == sp.eye(3)};  W é singular em θ = ±90° (cos θ = 0)")

    print("\n-- Passo 6. Euler na rotação: J·ω̇ = τ − ω × (J·ω), com J = diag(Jx, Jy, Jz) --")
    show("[ṗ, q̇, ṙ]", f[9:12, 0])

    print("\n-- Passo 7. Dos motores para [T, τx, τy, τz]: u = Γ·f --")
    print("motor i em (x_i, y_i) faz a força f_i·e3. Torque = r × F = (y_i·f_i, −x_i·f_i, 0); guinada = s_i·k_τ·f_i")
    l, kt = sp.symbols('l k_tau', positive=True)
    pos = [(l, -l), (-l, -l), (-l, l), (l, l)]          # M1 frente-direita, M2 trás-direita, M3 trás-esq., M4 frente-esq.
    spin = [-1, 1, -1, 1]
    Gs = sp.Matrix([[1] * 4, [y for _, y in pos], [-x for x, _ in pos], [sg * kt for sg in spin]])
    show("Γ  (l = braço/√2)", Gs)
    Gn = np.array(Gs.subs({l: ARM_XY, kt: K_TAU})).astype(float)
    print(f"confere com GAMMA do simulador? erro {np.abs(Gn - GAMMA).max():.1e}")

    print("\n-- Passo 8. O modelo completo ẋ = f(x, u), 12 estados --")
    for nome, expr in zip(['ẋ', 'ẏ', 'ż', 'v̇x', 'v̇y', 'v̇z', 'φ̇', 'θ̇', 'ψ̇', 'ṗ', 'q̇', 'ṙ'], f):
        print(f"   {nome:3s} = {sp.sstr(expr)}")
    x0 = np.array([0.1, -0.2, 0.5, 0.3, -0.1, 0.2, 0.2, -0.15, 0.4, 0.5, -0.3, 0.2])
    u0 = np.array([0.35, 1e-5, -2e-5, 1e-6])
    m_, g_, Jx, Jy, Jz = par
    fn = np.array(f.subs(dict(zip(xs, x0))).subs(dict(zip(us, u0))).subs({m_: M, g_: G, Jx: J[0, 0], Jy: J[1, 1], Jz: J[2, 2]})).astype(float).ravel()
    print(f"confere com rigid_body() do simulador num ponto qualquer? erro {np.abs(fn - rigid_body(x0, u0)).max():.1e}")


def reduced_sym():
    """Modelo reduzido no plano x–z (φ = 0), sem saturações: ẋ = f(x, u).
    Estados: [x, z, vx, vz, θ, i_vx, i_vz, i_θ]. Entradas: [vx_cmd, vz_cmd]."""
    x, z, vx, vz, th, ivx, ivz, ith = xs = sp.symbols('x z v_x v_z theta i_vx i_vz i_theta', real=True)
    vxc, vzc = us = sp.symbols('v_xc v_zc', real=True)
    m, g, kv, kiv, ka, kia, kpz, kiz, Tb = par = sp.symbols('m g k_v k_iv k_a k_ia k_pz k_iz T_b', positive=True)
    th_d = kv * (vxc - vx) + kiv * ivx                       # ângulo pedido (rad)
    T = Tb + kpz * (vzc - vz) + kiz * ivz                    # empuxo pedido (N)
    f = sp.Matrix([vx, vz, T / m * sp.sin(th), T / m * sp.cos(th) - g,
                   ka * (th_d - th) + kia * ith, vxc - vx, vzc - vz, th_d - th])
    return f, sp.Matrix(xs), sp.Matrix(us), par


def reduced_numbers():
    kt = 4 * K_PWM
    return {'m': M, 'g': G, 'k_v': math.radians(GAINS['vx'][0]), 'k_iv': math.radians(GAINS['vx'][1]),
            'k_a': GAINS['pitch'][0], 'k_ia': GAINS['pitch'][1],
            'k_pz': kt * THRUST_SCALE * GAINS['vz'][0], 'k_iz': kt * THRUST_SCALE * GAINS['vz'][1], 'T_b': kt * THRUST_BASE}


def parte_linearizacao():
    print("\n================ LINEARIZAÇÃO NO PAIRADO ================")
    print("Linearizar: perto do equilíbrio (x*, u*), δẋ ≈ A·δx + B·δu, com A = ∂f/∂x e B = ∂f/∂u calculadas em (x*, u*).")

    print("\n-- 1. Corpo rígido (12 estados, entrada [T, τx, τy, τz]) --")
    f, xs, us, par, _ = rigid_body_sym()
    m, g, Jx, Jy, Jz = par
    eq = {**{v: 0 for v in xs}, us[0]: m * g, us[1]: 0, us[2]: 0, us[3]: 0}
    print("equilíbrio: v = 0, φ = θ = ψ = 0, ω = 0, T = m·g, τ = 0 (a posição é qualquer)")
    print("f(x*, u*) =", list(sp.simplify(f.subs(eq))))
    Afull, Bfull = f.jacobian(xs), f.jacobian(us)
    print("\nduas derivadas feitas por extenso, antes de substituir o equilíbrio:")
    print("   ∂v̇x/∂θ =", sp.sstr(sp.simplify(Afull[3, 7])), "  → no pairado:", sp.sstr(sp.simplify(Afull[3, 7].subs(eq))))
    print("   ∂v̇z/∂θ =", sp.sstr(sp.simplify(Afull[5, 7])), "  → no pairado:", sp.sstr(sp.simplify(Afull[5, 7].subs(eq))),
          " (seno de zero: inclinar pouco não muda a força vertical)")
    print("   ∂q̇/∂p  =", sp.sstr(sp.simplify(Afull[10, 9])), "  → no pairado:", sp.sstr(sp.simplify(Afull[10, 9].subs(eq))),
          " (ω × Jω é produto de taxas: some com ω = 0)")
    A, B = sp.simplify(Afull.subs(eq)), sp.simplify(Bfull.subs(eq))
    show("A (12×12)", A)
    show("B (12×4)", B)
    print("equações lineares (só os termos não nulos):")
    nomes = ['δx', 'δy', 'δz', 'δvx', 'δvy', 'δvz', 'δφ', 'δθ', 'δψ', 'δp', 'δq', 'δr']
    ent = ['δT', 'δτx', 'δτy', 'δτz']
    for i in range(12):
        termos = [f"({sp.sstr(A[i, j])})·{nomes[j]}" for j in range(12) if A[i, j] != 0]
        termos += [f"({sp.sstr(B[i, j])})·{ent[j]}" for j in range(4) if B[i, j] != 0]
        print(f"   d({nomes[i]})/dt = " + " + ".join(termos))
    vals = {m: M, g: G, Jx: J[0, 0], Jy: J[1, 1], Jz: J[2, 2]}
    An, Bn = np.array(A.subs(vals)).astype(float), np.array(B.subs(vals)).astype(float)
    x0, u0, eps = np.zeros(12), np.array([M * G, 0, 0, 0]), 1e-6
    Ad = np.column_stack([(rigid_body(x0 + eps * e, u0) - rigid_body(x0 - eps * e, u0)) / (2 * eps) for e in np.eye(12)])
    Bd = np.column_stack([(rigid_body(x0, u0 + eps * e) - rigid_body(x0, u0 - eps * e)) / (2 * eps) for e in np.eye(4)])
    print(f"conferência por diferenças finitas no simulador: erro máx. em A = {np.abs(An - Ad).max():.1e}, "
          f"erro relativo máx. em B = {(np.abs(Bn - Bd) / np.maximum(np.abs(Bn), 1)).max():.1e}")
    print(f"valores: g = {G}, 1/m = {1 / M:.4f}, 1/Jx = {1 / J[0, 0]:.1f}, 1/Jy = {1 / J[1, 1]:.1f}, 1/Jz = {1 / J[2, 2]:.1f}")

    print("\n-- 2. Modelo reduzido (firmware como bloco pronto), plano x–z, entrada [vx_cmd, vz_cmd] --")
    f, xs, us, par = reduced_sym()
    m, g, kv, kiv, ka, kia, kpz, kiz, Tb = par
    print("não linear (sem as saturações):")
    for nome, expr in zip(['ẋ', 'ż', 'v̇x', 'v̇z', 'θ̇', 'd(i_vx)/dt', 'd(i_vz)/dt', 'd(i_θ)/dt'], f):
        print(f"   {nome:11s} = {sp.sstr(expr)}")
    ivz_eq = (m * g - Tb) / kiz
    eq = {**{v: 0 for v in xs}, **{u: 0 for u in us}}
    eq[xs[6]] = ivz_eq
    print(f"equilíbrio: tudo zero, menos o integrador de vz, que guarda a falta de empuxo: i_vz* = (m·g − T_b)/k_iz"
          f" = {float(ivz_eq.subs({sym: reduced_numbers()[sym.name] for sym in par})):.4f} m")
    print("f(x*, u*) =", list(sp.simplify(f.subs(eq))))
    A, B = sp.simplify(f.jacobian(xs).subs(eq)), sp.simplify(f.jacobian(us).subs(eq))
    show("A (8×8), estados [x, z, vx, vz, θ, i_vx, i_vz, i_θ]", A)
    show("B (8×2), entradas [vx_cmd, vz_cmd]", B)
    ix, iz = [0, 2, 4, 5, 7], [1, 3, 6]
    cruz = all(A[i, j] == 0 and A[j, i] == 0 for i in ix for j in iz) and all(B[i, 1] == 0 for i in ix) and all(B[i, 0] == 0 for i in iz)
    print(f"os eixos x e z ficam desacoplados no modelo linear (blocos cruzados nulos)? {cruz}")
    print("no não linear eles se acoplam: v̇z tem cos θ (inclinar tira empuxo vertical) e v̇x tem T (subir acelera mais para o lado).")


def tf_sym(A, B, C):
    s = sp.Symbol('s')
    return sp.factor(sp.simplify((C * (s * sp.eye(A.rows) - A).inv() * B)[0, 0])), s


def ranks(A, B, C):
    n = A.shape[0]
    ctrb = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    obsv = np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(n)])
    return np.linalg.matrix_rank(ctrb), np.linalg.matrix_rank(obsv), n


def zoh(A, B, ts):
    n, mm = A.shape[0], B.shape[1]
    Mx = np.zeros((n + mm, n + mm))
    Mx[:n, :n], Mx[:n, n:] = A, B
    Ex = expm(Mx * ts)
    return Ex[:n, :n], Ex[:n, n:]


def parte_espaco_estados():
    print("\n================ ESPAÇO DE ESTADOS ================")
    print("Forma geral: ẋ = A·x + B·u, y = C·x. Função de transferência: G(s) = C·(sI − A)⁻¹·B.")

    print("\n-- 1. Drone físico (entrada = empuxo e torques): quatro subsistemas desacoplados --")
    f, xs, us, par, _ = rigid_body_sym()
    m, g, Jx, Jy, Jz = par
    eq = {**{v: 0 for v in xs}, us[0]: m * g, us[1]: 0, us[2]: 0, us[3]: 0}
    A, B = sp.simplify(f.jacobian(xs).subs(eq)), sp.simplify(f.jacobian(us).subs(eq))
    vals = {m: M, g: G, Jx: J[0, 0], Jy: J[1, 1], Jz: J[2, 2]}
    subs = [("Altitude", [2, 5], 0, "[δz, δvz]", "δT"), ("Guinada", [8, 11], 3, "[δψ, δr]", "δτz"),
            ("Longitudinal", [0, 3, 7, 10], 2, "[δx, δvx, δθ, δq]", "δτy"),
            ("Lateral", [1, 4, 6, 9], 1, "[δy, δvy, δφ, δp]", "δτx")]
    usados = sorted(i for _, idx, *_ in subs for i in idx)
    perm = [i for _, idx, *_ in subs for i in idx]
    Ap = A.extract(perm, perm)
    blocos, k = True, 0
    for _, idx, *_ in subs:
        n = len(idx)
        for i in range(k, k + n):
            for j in list(range(0, k)) + list(range(k + n, 12)):
                blocos = blocos and Ap[i, j] == 0
        k += n
    print(f"os 12 estados se dividem nos quatro grupos (todos usados: {usados == list(range(12))}); A fica bloco-diagonal? {blocos}")
    for nome, idx, iu, est, entr in subs:
        As, Bs = A.extract(idx, idx), B.extract(idx, [iu])
        Cs = sp.Matrix([[1] + [0] * (len(idx) - 1)])
        Gs, s = tf_sym(As, Bs, Cs)
        print(f"\n{nome}: estado {est}, entrada {entr}, saída = 1º estado")
        show("  A", As)
        show("  B", Bs)
        print(f"  C = {list(Cs)}   G(s) = {sp.sstr(Gs)}")
        An, Bn, Cn = (np.array(Mx.subs(vals)).astype(float) for Mx in (As, Bs, Cs))
        rc, ro, n = ranks(An, Bn, Cn)
        print(f"  autovalores: {np.round(np.linalg.eigvals(An), 6)};  controlabilidade: posto {rc}/{n};  observabilidade: posto {ro}/{n}")
    print("\ntodos os polos em s = 0: sem controle o drone não volta sozinho. É o que o firmware resolve.")

    print("\n-- 2. Drone estabilizado pelo firmware (entrada = velocidade pedida): o modelo do item 1 --")
    f, xs, us, par = reduced_sym()
    m, g, kv, kiv, ka, kia, kpz, kiz, Tb = par
    eq = {**{v: 0 for v in xs}, **{u: 0 for u in us}}
    eq[xs[6]] = (m * g - Tb) / kiz
    A, B = sp.simplify(f.jacobian(xs).subs(eq)), sp.simplify(f.jacobian(us).subs(eq))
    num = {sym: reduced_numbers()[sym.name] for sym in par}
    print("constantes: " + ", ".join(f"{k} = {v:.5g}" for k, v in reduced_numbers().items()))
    print("(k_v e k_iv em rad: 25°/(m/s) e 1°/m do firmware vezes π/180;  k_pz, k_iz e T_b em newtons)")

    print("\n2a. Eixo x, versão curta (sem as partes integrais): estado [x, vx, θ], entrada vx_cmd, saída x")
    print("    ẋ = vx;   v̇x = g·θ;   θ̇ = k_a·(k_v·(vx_cmd − vx) − θ)")
    i3 = [0, 2, 4]
    A3 = A.extract(i3, i3).subs({kiv: 0, kia: 0})
    B3 = B.extract(i3, [0])
    C3 = sp.Matrix([[1, 0, 0]])
    show("  A", A3)
    show("  B", B3)
    print("  C = [1, 0, 0]")
    G3, s = tf_sym(A3, B3, C3)
    print(f"  G(s) = X(s)/Vcmd(s) = {sp.sstr(G3)}")
    print("  forma padrão: G(s) = (1/s)·ωn²/(s² + 2ζωn·s + ωn²), com ωn = √(k_a·k_v·g) e ζ = k_a/(2ωn)")
    wn = math.sqrt(num[ka] * num[kv] * num[g])
    print(f"  ωn = {wn:.4f} rad/s, ζ = {num[ka] / (2 * wn):.4f}")
    A3n, B3n, C3n = (np.array(Mx.subs(num)).astype(float) for Mx in (A3, B3, C3))
    shown("  A numérica", A3n)
    shown("  B numérica", B3n)
    rc, ro, n = ranks(A3n, B3n, C3n)
    print(f"  polos: {np.round(np.linalg.eigvals(A3n), 4)};  controlabilidade: posto {rc}/{n};  observabilidade: posto {ro}/{n}")
    Ad, Bd = zoh(A3n, B3n, 0.05)
    shown("  A_d (ZOH, T_s = 0,05 s)", Ad)
    shown("  B_d", Bd)
    print(f"  polos discretos: {np.round(np.linalg.eigvals(Ad), 4)}  (= exp(polo·T_s): {np.round(np.exp(np.linalg.eigvals(A3n) * 0.05), 4)})")

    print("\n2b. Eixo x, versão fiel ao firmware (com as partes integrais): estado [x, vx, θ, i_vx, i_θ]")
    i5 = [0, 2, 4, 5, 7]
    A5, B5 = A.extract(i5, i5), B.extract(i5, [0])
    C5 = sp.Matrix([[1, 0, 0, 0, 0]])
    show("  A", A5)
    show("  B", B5)
    G5, s = tf_sym(A5, B5, C5)
    print(f"  G(s) = {sp.sstr(G5)}")
    A5n, B5n, C5n = (np.array(Mx.subs(num)).astype(float) for Mx in (A5, B5, C5))
    rc, ro, n = ranks(A5n, B5n, C5n)
    print(f"  polos: {np.round(np.sort_complex(np.linalg.eigvals(A5n)), 4)};  controlabilidade: posto {rc}/{n};  observabilidade: posto {ro}/{n}")
    print("  o par complexo é o mesmo da previsão da parte `degrau`; os dois polos lentos e o zero duplo vêm dos integradores.")

    print("\n2c. Eixo z: estado [z, vz, i_vz] (desvios), entrada vz_cmd, saída z")
    print("    ż = vz;   m·v̇z = k_pz·(vz_cmd − vz) + k_iz·i_vz;   d(i_vz)/dt = vz_cmd − vz")
    iz = [1, 3, 6]
    Az, Bz = A.extract(iz, iz), B.extract(iz, [1])
    Cz = sp.Matrix([[1, 0, 0]])
    show("  A", Az)
    show("  B", Bz)
    Gz, s = tf_sym(Az, Bz, Cz)
    print(f"  G(s) = Z(s)/Vcmd(s) = {sp.sstr(Gz)}")
    Azn, Bzn, Czn = (np.array(Mx.subs(num)).astype(float) for Mx in (Az, Bz, Cz))
    shown("  A numérica", Azn)
    shown("  B numérica", Bzn)
    rc, ro, n = ranks(Azn, Bzn, Czn)
    print(f"  polos: {np.round(np.sort_complex(np.linalg.eigvals(Azn)), 4)};  controlabilidade: posto {rc}/{n};  observabilidade: posto {ro}/{n}")
    Ad, Bd = zoh(Azn, Bzn, 0.05)
    shown("  A_d (ZOH, T_s = 0,05 s)", Ad)
    shown("  B_d", Bd)

    print("\n-- 3. O modelo linear confere com o não linear? degrau de velocidade, 3 s --")
    for nome, An, Bn, iv, sim_kw, eixo, amps in [("eixo x (2b)", A5n, B5n, 1, {'att_ki': True}, 0, (0.2, 1.0)),
                                                 ("eixo x (2a), sem a integral da atitude", A3n, B3n, 1, {'att_ki': False}, 0, (0.2,)),
                                                 ("eixo z (2c)", Azn, Bzn, 1, {}, 2, (0.2,))]:
        Ad, Bd = zoh(An, Bn, 1e-3)
        for amp in amps:
            cmd = [0.0, 0.0, 0.0]
            cmd[eixo] = amp
            red = simulate_reduced(3.0, lambda t, st, c=tuple(cmd): c, **sim_kw)
            xl, vl = np.zeros(An.shape[0]), []
            for _ in range(len(red['t'])):
                xl = Ad @ xl + Bd[:, 0] * amp
                vl.append(xl[iv])
            err = np.abs(np.array(vl) - red['vx' if eixo == 0 else 'vz']).max()
            print(f"{nome}, degrau de {amp:.1f} m/s: erro máx. linear − não linear reduzido = {err * 1000:.2f} mm/s ({err / amp * 100:.2f} % do degrau)")


def first_order(t, K, tau, d):
    s = np.clip(t - d, 0, None)
    return K * (1 - np.exp(-s / tau))


def second_order(t, K, wn, zeta, d):
    s = np.clip(t - d, 0, None)
    if zeta < 1:
        wd = wn * math.sqrt(1 - zeta ** 2)
        phi = math.acos(zeta)
        return K * (1 - np.exp(-zeta * wn * s) * np.sin(wd * s + phi) / math.sqrt(1 - zeta ** 2))
    r1, r2 = -wn * (zeta - math.sqrt(zeta ** 2 - 1)), -wn * (zeta + math.sqrt(zeta ** 2 - 1))
    if abs(r1 - r2) < 1e-9:
        return K * (1 - (1 - r1 * s) * np.exp(r1 * s))
    return K * (1 + (r2 * np.exp(r1 * s) - r1 * np.exp(r2 * s)) / (r1 - r2))


def fit_step2(t, y, amp):
    (K, wn, zeta, d), _ = curve_fit(second_order, t, y / amp, p0=[1, 6, 0.6, 0.01],
                                    bounds=([0, 0.5, 0.05, 0], [2, 50, 3, 0.3]))
    rms = np.sqrt(np.mean((second_order(t, K, wn, zeta, d) - y / amp) ** 2))
    return K, wn, zeta, d, rms


def fit_step(t, y, amp):
    (K, tau, d), _ = curve_fit(first_order, t, y / amp, p0=[1, 0.2, 0.02], bounds=([0, 1e-3, 0], [2, 5, 0.5]))
    rms = np.sqrt(np.mean((first_order(t, K, tau, d) - y / amp) ** 2))
    return K, tau, d, rms


def parte_degrau():
    print("\n== Previsão linear da malha de velocidade x (taxa ideal; atitude PI 6/3; velocidade PI 25/1) ==")
    # v = g·θ/s;  θ = (6s+3)/(s²+6s+3)·θd;  θd = (π/180)(25 + 1/s)(v_cmd − v)
    c = G * math.pi / 180
    num = np.polymul([c * 25, c * 1], [6, 3])
    den = np.polyadd(np.polymul([1, 0, 0], [1, 6, 3]), num)
    p = np.roots(den)
    print(f"polos de malha fechada: {np.round(np.sort_complex(p), 3)}")
    cplx = p[np.abs(p.imag) > 1e-9][0]
    print(f"par complexo: ωn = {abs(cplx):.3f} rad/s, ζ = {-cplx.real / abs(cplx):.3f}")

    print("\n== Degrau de velocidade (0,2 m/s) no modelo não linear: ajustes de 1ª e 2ª ordem ==")
    x = np.zeros(12)
    x[2] = 0.5
    pred = {'x': 1 / (G * 25 * math.pi / 180), 'z': M / (4 * K_PWM * THRUST_SCALE * 25)}
    for eixo, idx in [('x', 0), ('z', 2)]:
        amp = 0.2
        cmd = [0, 0, 0]
        cmd[idx] = amp
        r = simulate(3.0, lambda t, x, c=tuple(cmd): c, x0=x, settle=1.0, trim=True)
        v = r['v' + eixo]
        K, tau, d, rms = fit_step(r['t'], v, amp)
        t63 = r['t'][np.argmax(v >= 0.632 * amp)]
        K2, wn, zeta, d2, rms2 = fit_step2(r['t'], v, amp)
        print(f"eixo {eixo}: previsão (só P, malhas internas ideais): τ = {pred[eixo]:.4f} s;  t(63,2 %) = {t63:.3f} s;"
              f" sobressinal = {max(0, v.max() / amp - 1) * 100:.1f} %")
        print(f"         1ª ordem: ganho {K:.3f}, τ = {tau:.4f} s, atraso {d:.4f} s, RMS {rms:.4f}")
        print(f"         2ª ordem: ganho {K2:.3f}, ωn = {wn:.3f} rad/s, ζ = {zeta:.3f}, atraso {d2:.4f} s, RMS {rms2:.4f}")
        if eixo == 'x':
            print(f"         pico de θ = {math.degrees(r['theta'].max()):.2f}°; "
                  f"queda de z durante o degrau = {(r['z'][0] - r['z'].min()) * 1000:.2f} mm")
        if eixo == 'z':
            print(f"         v_z em 3 s = {v[-1]:.4f} m/s (o integrador de vz leva a resposta ao comando)")


def parte_amplitude():
    print("\n== Não linearidade: degrau de velocidade em x com amplitude crescente ==")
    x = np.zeros(12)
    x[2] = 0.5
    for amp in (0.1, 0.3, 0.5, 0.8, 1.0, 1.5):
        r = simulate(4.0, lambda t, x, a=amp: (a, 0, 0), x0=x, settle=1.0, trim=True)
        K2, wn, zeta, d2, rms2 = fit_step2(r['t'], r['vx'], amp)
        t90 = r['t'][np.argmax(r['vx'] >= 0.9 * amp)]
        print(f"v_cmd = {amp:.1f} m/s: θ máx = {math.degrees(r['theta'].max()):5.2f}°, t(90 %) = {t90:.3f} s, "
              f"sobressinal = {max(0, r['vx'].max() / amp - 1) * 100:4.1f} %, ωn = {wn:.2f}, ζ = {zeta:.3f}, "
              f"Δz no degrau = {(r['z'].min() - r['z'][0]) * 1000:+.1f} mm")


def parte_malha_externa():
    print("\n== Malha externa a 20 Hz: lei proporcional da formação (k = 1 s⁻¹, |v| ≤ 0,3 m/s), degrau de 0,5 m em x ==")
    k, vmax, ref, ts = 1.0, 0.3, 0.5, 0.05
    x = np.zeros(12)
    x[2] = 0.5

    def law(t, x):
        return (float(np.clip(k * (ref - x[0]), -vmax, vmax)), 0.0, float(np.clip(k * (0.5 - x[2]), -vmax, vmax)))

    r = simulate(8.0, law, x0=x, settle=1.0, trim=True, ts_cmd=ts)
    # modelo (a) cinemático e (b) com τ, discretos, mesma lei
    def kin(tau):
        n = int(8.0 / ts)
        p, v, ys = 0.0, 0.0, []
        a = math.exp(-ts / tau) if tau > 0 else 0.0
        for _ in range(n):
            u = float(np.clip(k * (ref - p), -vmax, vmax))
            if tau > 0:
                p, v = p + tau * (1 - a) * v + (ts - tau * (1 - a)) * u, a * v + (1 - a) * u
            else:
                p = p + ts * u
            ys.append(p)
        return np.arange(1, n + 1) * ts, np.array(ys)

    ta, ya = kin(0.0)
    tb, yb = kin(0.2336)
    for nome, tt, yy in [('não linear', r['t'], r['x']), ('(a) 1/s', ta, ya), ('(b) τ = 0,234 s', tb, yb)]:
        t90 = tt[np.argmax(yy >= 0.9 * ref)]
        print(f"{nome:16s}: t(90 %) = {t90:.2f} s, sobressinal = {max(0, yy.max() - ref) * 1000:.1f} mm, "
              f"x(8 s) = {yy[-1]:.4f} m")
    yb_i = np.interp(r['t'], tb, yb)
    ya_i = np.interp(r['t'], ta, ya)
    print(f"erro máx. não linear − (a): {np.abs(r['x'] - ya_i).max() * 1000:.1f} mm;"
          f"  não linear − (b): {np.abs(r['x'] - yb_i).max() * 1000:.1f} mm")


# ---------------------------------------------------------------------------------------------
# Modelo reduzido (didático): o firmware já controla os motores
# ---------------------------------------------------------------------------------------------
def simulate_reduced(t_end, v_cmd_fn, ts_cmd=0.05, att_ki=True, z0=0.5):
    """Modelo reduzido, no estilo de Cowling et al. (2010): só a translação é não linear.
    Estado: p (3), v (3), φ, θ, mais os integradores dos PIs do firmware.
      v̇x = (T/m) cosφ senθ,  v̇y = −(T/m) senφ,  v̇z = (T/m) cosφ cosθ − g      (ψ = 0)
      θ_d = sat20°[25 e_x + ∫e_x],  φ_d = −sat20°[25 e_y + ∫e_y]                 (graus)
      T   = 4 k_pwm sat[36000 + 1000 (25 e_z + 15 ∫e_z)]
      θ̇ = 6 (θ_d − θ) + 3 ∫(θ_d − θ)   (malha de atitude; a de taxa e os motores são ideais)
    Começa em hover equilibrado (integrador de vz carregado)."""
    dt = 1 / RATE_MAIN
    n = int(round(t_end / dt))
    every = int(round(ts_cmd / dt))
    p, v = np.array([0.0, 0.0, z0]), np.zeros(3)
    phi = theta = 0.0
    iv = np.array([0.0, 0.0, (M * G / (4 * K_PWM) - THRUST_BASE) / (THRUST_SCALE * GAINS['vz'][1])])
    ia = np.zeros(2)
    lim = math.radians(RP_LIMIT)
    out = {k: np.zeros(n) for k in ['t', 'x', 'z', 'vx', 'vz', 'theta']}
    cmd = np.zeros(3)
    for k in range(n):
        t = k * dt
        if k % every == 0:
            cmd = np.asarray(v_cmd_fn(t, np.concatenate([p, v])), float)
        e = cmd - v
        iv += e * dt
        theta_d = float(np.clip(math.radians(GAINS['vx'][0] * e[0] + GAINS['vx'][1] * iv[0]), -lim, lim))
        phi_d = -float(np.clip(math.radians(GAINS['vy'][0] * e[1] + GAINS['vy'][1] * iv[1]), -lim, lim))
        pwm = float(np.clip(THRUST_BASE + THRUST_SCALE * (GAINS['vz'][0] * e[2] + GAINS['vz'][1] * iv[2]),
                            THRUST_MIN_PWM, PWM_MAX))
        T = 4 * K_PWM * pwm
        ea = np.array([phi_d - phi, theta_d - theta])
        ia += ea * dt
        kia = GAINS['roll'][1] if att_ki else 0.0
        phi += dt * (GAINS['roll'][0] * ea[0] + kia * ia[0])
        theta += dt * (GAINS['pitch'][0] * ea[1] + kia * ia[1])
        acc = np.array([T / M * math.cos(phi) * math.sin(theta), -T / M * math.sin(phi),
                        T / M * math.cos(phi) * math.cos(theta) - G])
        p = p + dt * v
        v = v + dt * acc
        for key, val in zip(out, [t, p[0], p[2], v[0], v[2], theta]):
            out[key][k] = val
    return out


def parte_reduzido():
    print("\n== Modelo reduzido: a malha de velocidade z do firmware em newtons ==")
    kt = 4 * K_PWM
    hover = M * G / kt
    print(f"T_base = {kt * THRUST_BASE:.4f} N (sustenta {kt * THRUST_BASE / G * 1000:.1f} g);  "
          f"kp = {kt * THRUST_SCALE * GAINS['vz'][0]:.4f} N/(m/s);  ki = {kt * THRUST_SCALE * GAINS['vz'][1]:.4f} N/m;  "
          f"T entre {kt * THRUST_MIN_PWM:.4f} e {kt * PWM_MAX:.4f} N")
    print(f"falta de empuxo com m = {M * 1000:.1f} g: {(hover - THRUST_BASE) / hover * 100:.1f} % do peso")
    print("\n== Modelo reduzido (firmware como bloco pronto) contra o modelo completo ==")
    x = np.zeros(12)
    x[2] = 0.5
    for eixo, idx in [('x', 0), ('z', 2)]:
        for amp in ((0.2, 1.0) if eixo == 'x' else (0.2,)):
            cmd = [0.0, 0.0, 0.0]
            cmd[idx] = amp
            full = simulate(3.0, lambda t, x, c=tuple(cmd): c, x0=x, settle=1.0, trim=True)
            n = len(full['t'])
            for nome, ki in [('atitude PI 6/3', True), ('atitude só P 6', False)]:
                red = simulate_reduced(3.0, lambda t, s, c=tuple(cmd): c, att_ki=ki)
                err = np.abs(red['v' + eixo][:n] - full['v' + eixo][:n]).max()
                K2, wn, zeta, d2, rms2 = fit_step2(red['t'], red['v' + eixo], amp)
                print(f"degrau de {amp:.1f} m/s em {eixo}, {nome:15s}: erro máx. de velocidade = {err * 1000:5.1f} mm/s "
                      f"({err / amp * 100:4.1f} % do degrau); ωn = {wn:.2f}, ζ = {zeta:.3f}, "
                      f"sobressinal = {max(0, red['v' + eixo].max() / amp - 1) * 100:.1f} %")
    print("\n-- curva para o caderno: degrau de 0,2 m/s em x, completo × reduzido (PI) × 1ª ordem τ = 0,234 s --")
    full = simulate(2.0, lambda t, x: (0.2, 0, 0), x0=x, settle=1.0, trim=True)
    red = simulate_reduced(2.0, lambda t, s: (0.2, 0, 0))
    for t in np.arange(0, 2.0001, 0.1):
        i = int(round(t * 1000))
        i = min(i, len(full['t']) - 1)
        print(f"t = {t:.1f} s: completo {full['vx'][i]:.4f}  reduzido {red['vx'][i]:.4f}  "
              f"1ª ordem {0.2 * (1 - math.exp(-t / 0.2336)):.4f}  θ completo {math.degrees(full['theta'][i]):+.2f}°")


PARTES = {'deducao': parte_deducao, 'linearizacao': parte_linearizacao, 'espaco_estados': parte_espaco_estados,
          'param': parte_param, 'hover': parte_hover,
          'degrau': parte_degrau, 'amplitude': parte_amplitude, 'malha_externa': parte_malha_externa, 'reduzido': parte_reduzido}

if __name__ == '__main__':
    for nome in (sys.argv[1:] or PARTES):
        PARTES[nome]()
