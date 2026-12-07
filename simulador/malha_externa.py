"""Do LQR ao firmware: a malha externa e as conversões de unidade para o setpoint do cflib.

O LQR calcula acelerações angulares (u2, u3), mas pelo rádio só se comanda (roll, pitch, yawrate,
empuxo). A linha de u3 do ganho é
    u3 = u3_ref − Kθ·(θ − θ_cmd) − Kθ̇·(θ̇ − θ̇_ref),   com  θ_cmd = θ_ref − (Kx·ex + Kvx·evx) / Kθ
ou seja, o LQR de 12 estados já é uma cascata: a malha externa (nossa) transforma erro de posição
e de velocidade em ângulo desejado; a interna (a malha de atitude do firmware) leva o drone até ele.

Comparação: a) o modelo de projeto com o LQR completo de 12 estados a 500 Hz;
b) o CrazySim, firmware real (ver crazysim.py) com a malha externa a 50 Hz.
"""
import numpy as np

from .modelo import dlqr, simular, trajetoria, referencia, erro_pos

# Simulador / firmware (firmware 2026.08 e modelo cf2x_L250 do CrazySim)
MASSA = 0.0319                # kg, modelo cf2x_L250 do CrazySim
PWM_MAX = 65535
EMPUXO_POR_PWM = 4 * 0.12 / PWM_MAX   # N por unidade de PWM (4 motores, mapa linear do firmware)
PWM_LIMITE_RPYT = 60000       # maior empuxo aceito pelo setpoint roll/pitch/yawrate/thrust
F_CTRL = 50.0                 # Hz, malha externa
F_FIRMWARE = 500.0            # Hz, LQR completo do modelo de projeto (a malha de atitude do firmware)
INCLINACAO_MAX = np.radians(20.0)
ERRO_XY_MAX = 0.40            # m, erro horizontal máximo que chega ao ganho (limita a inclinação)
KI_Z = 20.0                   # (m/s²)/(m·s), integrador de altura: absorve erro de massa e de empuxo
INTEGRADOR_Z_MAX = 0.15       # m·s


class MalhaExterna:
    """Erro de posição e de velocidade → (roll, pitch, empuxo) desejados. Roda a F_CTRL."""

    def __init__(self, Kd, dt, ki_xy=0.0, integrador_xy_max=0.0, ki_z=KI_Z):
        """ki_xy [rad/(m·s)]: integrador horizontal (LQI), desligado por padrão; os voos do documento não o usam."""
        self.dt, self.ki_z = dt, ki_z
        self.kz, self.kvz = Kd[0, 2], Kd[0, 5]                          # altura → empuxo
        self.kx, self.kvx = Kd[2, 0] / Kd[2, 7], Kd[2, 3] / Kd[2, 7]    # x → arfagem
        self.ky, self.kvy = Kd[1, 1] / Kd[1, 6], Kd[1, 4] / Kd[1, 6]    # y → rolagem
        self.ki_xy, self.integrador_xy_max = ki_xy, integrador_xy_max
        self.integrador_z = 0.0
        self.integrador_xy = np.zeros(2)

    def comando(self, pos, vel, psi, x_ref, u_ref):
        e_pos, e_vel = pos - x_ref[0:3], vel - x_ref[3:6]
        distancia = np.linalg.norm(e_pos[:2])
        if distancia > ERRO_XY_MAX:                                     # longe do alvo: inclina no máximo ~19°
            e_pos[:2] *= ERRO_XY_MAX / distancia
        u1 = u_ref[0] - self.kz * e_pos[2] - self.kvz * e_vel[2] - self.ki_z * self.integrador_z
        u1_limitado = float(np.clip(u1, 0.0, PWM_LIMITE_RPYT * EMPUXO_POR_PWM / MASSA))
        if u1 == u1_limitado:                                           # anti-windup
            self.integrador_z = float(np.clip(self.integrador_z + e_pos[2] * self.dt,
                                              -INTEGRADOR_Z_MAX, INTEGRADOR_Z_MAX))
        ix, iy = self.ki_xy * self.integrador_xy
        theta = x_ref[7] - self.kx * e_pos[0] - self.kvx * e_vel[0] - ix
        phi = x_ref[6] - self.ky * e_pos[1] - self.kvy * e_vel[1] + iy   # ky < 0: o sinal de y é o oposto
        theta, phi = (np.cos(psi) * theta - np.sin(psi) * phi,          # nos eixos do drone girado de ψ
                      np.sin(psi) * theta + np.cos(psi) * phi)
        limite = 0.95 * INCLINACAO_MAX
        if self.ki_xy and max(abs(phi), abs(theta)) < limite:          # anti-windup
            self.integrador_xy = np.clip(self.integrador_xy + e_pos[:2] * self.dt,
                                         -self.integrador_xy_max, self.integrador_xy_max)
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
# Comparação a) modelo × b) CrazySim
# ---------------------------------------------------------------------------------------------
def comparar(nome, voo_crazysim, log=print):
    """Simula a) na trajetória 'nome' e põe ao lado o voo b) = (t, X, x_ref) do CrazySim."""
    t, p = trajetoria(nome)
    x_ref, u_ref = referencia(t, p, 1 if nome == "degrau" else 3)
    Xa, _ = simular(t, x_ref, u_ref, dlqr(1 / F_FIRMWARE), f_ctrl=F_FIRMWARE, u1_max=PWM_MAX * EMPUXO_POR_PWM / MASSA)
    resultados = [("a) modelo de projeto", "#1D9E75", (t, Xa, x_ref)), ("b) CrazySim", "#D85A30", voo_crazysim)]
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
