"""Do LQR ao firmware: a malha externa, as conversões de unidade e o firmware emulado.

O LQR calcula acelerações angulares (u2, u3), mas pelo rádio só se comanda (roll, pitch, yawrate,
empuxo). A linha de u3 do ganho é
    u3 = u3_ref − Kθ·(θ − θ_cmd) − Kθ̇·(θ̇ − θ̇_ref),   com  θ_cmd = θ_ref − (Kx·ex + Kvx·evx) / Kθ
ou seja, o LQR de 12 estados já é uma cascata: a malha externa (nossa) transforma erro de posição
e de velocidade em ângulo desejado; a interna (a malha de atitude do firmware) leva o drone até ele.

Plantas usadas na comparação:
  a) modelo    o modelo de projeto com o LQR completo de 12 estados a 500 Hz;
  b) emulado   corpo rígido + cópia das malhas de atitude e de taxa do firmware 2026.08 (PID),
               mixer e mapa PWM → empuxo; a malha externa roda a 50 Hz;
  c) CrazySim  o firmware real (ver crazysim.py), com a mesma malha externa de (b).
"""
import numpy as np

from .modelo import G, DT_SIM, rk4, dlqr, simular, trajetoria, referencia, erro_pos

# Simulador / firmware (firmware 2026.08 e modelo cf2x_L250 do CrazySim)
MASSA = 0.0319                # kg, modelo cf2x_L250 do CrazySim
INERCIA = np.diag([16.57e-6, 16.66e-6, 29.26e-6])   # kg·m²
BRACO_XY = 0.046 / np.sqrt(2) # m
K_TORQUE = 0.0069929          # m, torque de reação / empuxo de cada rotor
PWM_MAX = 65535
EMPUXO_POR_PWM = 4 * 0.12 / PWM_MAX   # N por unidade de PWM (4 motores, mapa linear do firmware)
PWM_LIMITE_RPYT = 60000       # maior empuxo aceito pelo setpoint roll/pitch/yawrate/thrust
F_CTRL = 50.0                 # Hz, malha externa
F_FIRMWARE = 500.0            # Hz, malhas de atitude e de taxa do firmware
INCLINACAO_MAX = np.radians(20.0)
ERRO_XY_MAX = 0.40            # m, erro horizontal máximo que chega ao ganho (limita a inclinação)
KI_Z = 20.0                   # (m/s²)/(m·s), integrador de altura: absorve erro de massa e de empuxo
INTEGRADOR_Z_MAX = 0.15       # m·s


class MalhaExterna:
    """Erro de posição e de velocidade → (roll, pitch, empuxo) desejados. Roda a F_CTRL."""

    def __init__(self, Kd, dt):
        self.dt = dt
        self.kz, self.kvz = Kd[0, 2], Kd[0, 5]                          # altura → empuxo
        self.kx, self.kvx = Kd[2, 0] / Kd[2, 7], Kd[2, 3] / Kd[2, 7]    # x → arfagem
        self.ky, self.kvy = Kd[1, 1] / Kd[1, 6], Kd[1, 4] / Kd[1, 6]    # y → rolagem
        self.integrador_z = 0.0

    def comando(self, pos, vel, psi, x_ref, u_ref):
        e_pos, e_vel = pos - x_ref[0:3], vel - x_ref[3:6]
        distancia = np.linalg.norm(e_pos[:2])
        if distancia > ERRO_XY_MAX:                                     # longe do alvo: inclina no máximo ~19°
            e_pos[:2] *= ERRO_XY_MAX / distancia
        u1 = u_ref[0] - self.kz * e_pos[2] - self.kvz * e_vel[2] - KI_Z * self.integrador_z
        u1_limitado = float(np.clip(u1, 0.0, PWM_LIMITE_RPYT * EMPUXO_POR_PWM / MASSA))
        if u1 == u1_limitado:                                           # anti-windup
            self.integrador_z = float(np.clip(self.integrador_z + e_pos[2] * self.dt,
                                              -INTEGRADOR_Z_MAX, INTEGRADOR_Z_MAX))
        theta = x_ref[7] - self.kx * e_pos[0] - self.kvx * e_vel[0]
        phi = x_ref[6] - self.ky * e_pos[1] - self.kvy * e_vel[1]
        theta, phi = (np.cos(psi) * theta - np.sin(psi) * phi,          # nos eixos do drone girado de ψ
                      np.sin(psi) * theta + np.cos(psi) * phi)
        limite = 0.95 * INCLINACAO_MAX
        return float(np.clip(phi, -limite, limite)), float(np.clip(theta, -limite, limite)), u1_limitado


def atitude_do_firmware(roll_graus, pitch_graus, yaw_graus):
    """stateEstimate.roll/pitch/yaw → (φ, θ, ψ) em rad. O firmware guarda o pitch com o sinal trocado."""
    return np.radians(roll_graus), -np.radians(pitch_graus), np.radians(yaw_graus)


def setpoint_para_firmware(phi, theta, u1):
    """(φ, θ, u1) → argumentos de commander.send_setpoint(roll, pitch, yawrate, thrust).
    O pitch do setpoint NÃO tem o sinal trocado (só o do log tem)."""
    pwm = int(np.clip(MASSA * u1 / EMPUXO_POR_PWM, 0, PWM_LIMITE_RPYT))
    return float(np.degrees(phi)), float(np.degrees(theta)), 0.0, pwm


# ---------------------------------------------------------------------------------------------
# Firmware emulado: atitude (PID) → taxa (PID) → mixer → PWM → empuxo por motor
# ---------------------------------------------------------------------------------------------
MIXER = np.array([[1, 1, 1, 1],
                  [-BRACO_XY, -BRACO_XY, BRACO_XY, BRACO_XY],
                  [-BRACO_XY, BRACO_XY, BRACO_XY, -BRACO_XY],
                  [-K_TORQUE, K_TORQUE, -K_TORQUE, K_TORQUE]])


class Pid:
    def __init__(self, kp, ki, kd, limite_integral, dt):
        self.kp, self.ki, self.kd, self.limite, self.dt = kp, ki, kd, limite_integral, dt
        self.integral, self.anterior = 0.0, 0.0

    def passo(self, desejado, medido):
        erro = desejado - medido
        derivada = -(medido - self.anterior) / self.dt           # derivada da medida, como no firmware
        self.integral = float(np.clip(self.integral + erro * self.dt, -self.limite, self.limite))
        self.anterior = medido
        return self.kp * erro + self.ki * self.integral + self.kd * derivada


class FirmwareEmulado:
    """Malhas de atitude e de taxa (500 Hz), nas unidades e sinais do firmware."""

    def __init__(self):
        dt = 1 / F_FIRMWARE
        self.atitude = [Pid(6, 3, 0, 20, dt), Pid(6, 3, 0, 20, dt), Pid(6, 1, 0.35, 360, dt)]
        self.taxa = [Pid(250, 500, 2.5, 33.3, dt), Pid(250, 500, 2.5, 33.3, dt), Pid(120, 16.7, 0, 166.7, dt)]
        self.yaw_desejado = 0.0

    def passo(self, x, setpoint):
        roll_d, pitch_d, yawrate, pwm = setpoint
        roll, pitch, yaw = np.degrees(x[6]), -np.degrees(x[7]), np.degrees(x[8])     # pitch invertido
        gx, gy, gz = np.degrees(x[9:12])
        self.yaw_desejado += -yawrate / F_FIRMWARE
        taxa_d = [self.atitude[0].passo(roll_d, roll), self.atitude[1].passo(-pitch_d, pitch),
                  self.atitude[2].passo(self.yaw_desejado, yaw)]
        r = self.taxa[0].passo(taxa_d[0], gx)
        p = self.taxa[1].passo(taxa_d[1], -gy)
        y = -self.taxa[2].passo(taxa_d[2], gz)
        motores = np.array([pwm - r / 2 + p / 2 + y, pwm - r / 2 - p / 2 - y,
                            pwm + r / 2 - p / 2 + y, pwm + r / 2 + p / 2 - y])
        return np.clip(motores, 0, PWM_MAX) * EMPUXO_POR_PWM / 4                      # N por motor


def corpo_rigido(x, forcas):
    """Newton–Euler. x = [posição, velocidade, φ θ ψ, p q r]; os três últimos são taxas no corpo."""
    phi, theta, psi = x[6:9]
    w = x[9:12]
    empuxo, tau = (MIXER @ forcas)[0], (MIXER @ forcas)[1:]
    direcao = np.array([np.cos(phi) * np.sin(theta) * np.cos(psi) + np.sin(phi) * np.sin(psi),
                        np.cos(phi) * np.sin(theta) * np.sin(psi) - np.sin(phi) * np.cos(psi),
                        np.cos(phi) * np.cos(theta)])
    aceleracao = direcao * empuxo / MASSA - [0, 0, G]
    euler = np.array([[1, np.sin(phi) * np.tan(theta), np.cos(phi) * np.tan(theta)],
                      [0, np.cos(phi), -np.sin(phi)],
                      [0, np.sin(phi) / np.cos(theta), np.cos(phi) / np.cos(theta)]]) @ w
    dw = np.linalg.solve(INERCIA, tau - np.cross(w, INERCIA @ w))
    return np.concatenate([x[3:6], aceleracao, euler, dw])


def simular_emulado(t, x_ref, u_ref, Kd, erro_massa=0.0):
    """Malha externa a F_CTRL + firmware emulado a 500 Hz + corpo rígido a 1 kHz.
    erro_massa = 0,1 faz o drone 10 % mais pesado do que o controle supõe."""
    externa = MalhaExterna(Kd, 1 / F_CTRL)
    firmware = FirmwareEmulado()
    passos_ctrl, passos_fw = int(round(1 / (F_CTRL * DT_SIM))), int(round(1 / (F_FIRMWARE * DT_SIM)))
    planta = lambda x, f: corpo_rigido(x, f / (1 + erro_massa))
    x = x_ref[0].copy(); x[3:] = 0
    X = np.zeros((len(t), 12)); CMD = np.zeros((len(t), 3))
    for k in range(len(t)):
        if k % passos_ctrl == 0:
            phi, theta, u1 = externa.comando(x[0:3].copy(), x[3:6].copy(), x[8], x_ref[k], u_ref[k])
            setpoint = setpoint_para_firmware(phi, theta, u1)
        if k % passos_fw == 0:
            forcas = firmware.passo(x, setpoint)
        X[k] = x; CMD[k] = [phi, theta, u1]
        x = rk4(planta, x, forcas, DT_SIM)
    return X, CMD


# ---------------------------------------------------------------------------------------------
# Comparação a) modelo × b) emulado (× c) CrazySim, se houver voo)
# ---------------------------------------------------------------------------------------------
def comparar(nome, log=print, voo_crazysim=None):
    """Simula a) e b) na trajetória 'nome'; 'voo_crazysim' = (t, X, x_ref) de um voo no CrazySim."""
    t, p = trajetoria(nome)
    x_ref, u_ref = referencia(t, p, 1 if nome == "degrau" else 3)
    Xa, _ = simular(t, x_ref, u_ref, dlqr(1 / F_FIRMWARE), f_ctrl=F_FIRMWARE, u1_max=PWM_MAX * EMPUXO_POR_PWM / MASSA)
    Xb, _ = simular_emulado(t, x_ref, u_ref, dlqr(1 / F_CTRL))
    resultados = [("a) modelo de projeto", "#1D9E75", (t, Xa, x_ref)), ("b) firmware emulado", "#7F77DD", (t, Xb, x_ref))]
    if voo_crazysim is not None:
        resultados.append(("c) CrazySim", "#D85A30", voo_crazysim))
    for rotulo, _, (tt, X, xr) in resultados:
        e = erro_pos(X, xr)
        log(f"   {rotulo:22} erro RMS {np.sqrt(np.mean(e**2)) * 100:6.2f} cm | máximo {e.max() * 100:6.2f} cm | "
            f"final {e[-1] * 100:5.2f} cm | inclinação máx. {np.degrees(np.max(np.abs(X[:, 6:8]))):4.1f}°")
    return resultados, x_ref


def figura_comparacao(fig, nome, resultados, x_ref):
    ax = fig.subplots(1, 3)
    ax[0].plot(x_ref[:, 0], x_ref[:, 1], "k--", lw=1, label="referência")
    for rotulo, cor, (t, X, xr) in resultados:
        ax[0].plot(X[:, 0], X[:, 1], color=cor, lw=1.6, label=rotulo)
        ax[1].plot(t, erro_pos(X, xr) * 100, color=cor, lw=1.6, label=rotulo)
        ax[2].plot(t, X[:, 2], color=cor, lw=1.6, label=rotulo)
    t0, _, xr0 = resultados[0][2]
    ax[2].plot(t0, xr0[:, 2], "k--", lw=1)
    ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].set_aspect("equal", "datalim")
    ax[0].set_title("Vista de cima"); ax[0].legend(fontsize=8)
    ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("erro de posição [cm]"); ax[1].set_title("Erro de seguimento")
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("z [m]"); ax[2].set_title("Altura")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"LQR no Crazyflie — trajetória: {nome}")
