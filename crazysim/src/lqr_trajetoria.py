"""Controle de trajetória do Crazyflie por LQR: do espaço de estados ao voo no simulador.

Este arquivo percorre, de cima para baixo, o projeto inteiro do documento
"Controle de Trajetória do Micro-VANT Crazyflie 2.X":

  Passo 1  Modelo não linear ẋ = f(x, u)           (12 estados, 4 entradas)
  Passo 2  Equilíbrio de hover e linearização       (matrizes A e B)
  Passo 3  Análise em malha aberta                  (polos, controlabilidade, observabilidade)
  Passo 4  Ganho LQR contínuo e discreto            (Bryson, Riccati, ZOH)
  Passo 5  Trajetórias e referências                (polinômios de 7ª ordem + planicidade)
  Passo 6  Do LQR ao firmware                       (o mesmo ganho, dividido em cascata)
  Passo 7  Simulação                                (três plantas, da mais simples à mais real)

As três plantas do Passo 7:

  a) modelo    o próprio modelo de projeto, com o LQR completo de 12 estados.
               Confere a matemática: o erro de seguimento tem de ser praticamente zero.
  b) emulado   corpo rígido + cópia das malhas de atitude e de taxa do firmware (PID),
               mixer e mapa PWM → empuxo. O LQR entra como malha externa, a 50 Hz,
               mandando (roll, pitch, empuxo) como faria pelo rádio. Roda em qualquer computador.
  c) crazysim  o firmware de verdade no CrazySim (MuJoCo), pelo cflib. Mesma malha externa de (b).

Referencial: o do Bitcraze, igual ao do firmware e ao do MuJoCo.
  x para a frente, y para a esquerda, z para cima.
  φ (rolagem) em torno de x, θ (arfagem) em torno de y, ψ (guinada) em torno de z, regra da mão direita.
  θ > 0 abaixa o nariz e acelera para a frente; φ > 0 abaixa o lado direito e acelera para a direita (−y).
Posição e velocidade do estimador do firmware entram no controle sem conversão. Os ângulos do
firmware vêm em graus, e o pitch do LOG (stateEstimate.pitch) tem o sinal trocado; o pitch do
SETPOINT não tem. As conversões estão em um só lugar (Passo 6).

Como rodar
  Em qualquer computador (plantas a e b; precisa de numpy e scipy, matplotlib é opcional):
      python3 lqr_trajetoria.py                       # tudo, com a trajetória "oito"
      python3 lqr_trajetoria.py --trajetoria circulo  # hover | degrau | circulo | oito | waypoints

  No CrazySim (planta c), dentro do contêiner do repositório crazysim:
      terminal 1:  make sim-only
      terminal 2:  python3 src/lqr_trajetoria.py --sim --trajetoria oito

O script só aceita endereços udp:// (simulador). Ele não foi validado para o drone real.
"""
import argparse
import csv
import sys
import time
from pathlib import Path

import numpy as np
from scipy.linalg import expm, solve_continuous_are, solve_discrete_are

RAIZ = Path(__file__).resolve().parents[1]
SAIDA = RAIZ / "out"


# =============================================================================================
# PARÂMETROS
# =============================================================================================
G = 9.81                      # m/s², gravidade

# Simulador / firmware (valores do repositório: docs/firmware_crazyflie.md e modelo_nao_linear_drone.py)
MASSA = 0.0319                # kg, modelo cf2x_L250 do CrazySim
INERCIA = np.diag([16.57e-6, 16.66e-6, 29.26e-6])   # kg·m²
BRACO_XY = 0.046 / np.sqrt(2) # m, projeção do braço em x e em y (configuração em X)
K_TORQUE = 0.0069929          # m, torque de reação / empuxo de cada rotor
PWM_MAX = 65535
EMPUXO_POR_PWM = 4 * 0.12 / PWM_MAX   # N por unidade de PWM (4 motores, mapa linear do firmware)
PWM_LIMITE_RPYT = 60000       # maior empuxo aceito pelo setpoint roll/pitch/yawrate/thrust
URI_SIM = "udp://127.0.0.1:19850"

# Controle
F_CTRL = 50.0                 # Hz, malha externa (LQR) quando o firmware faz a malha interna
F_FIRMWARE = 500.0            # Hz, malhas de atitude e de taxa do firmware
DT_SIM = 0.001                # s, passo de integração das plantas (a) e (b)
ALTURA = 1.0                  # m, altura de voo das trajetórias
INCLINACAO_MAX = np.radians(20.0)   # limite de roll/pitch do firmware
ERRO_XY_MAX = 0.40            # m, erro horizontal máximo que chega ao ganho (limita a inclinação)
KI_Z = 20.0                   # (m/s²)/(m·s), integrador de altura: absorve erro de massa e de empuxo
INTEGRADOR_Z_MAX = 0.15       # m·s, limite do integrador de altura

NOMES = ["x", "y", "z", "vx", "vy", "vz", "φ", "θ", "ψ", "φ̇", "θ̇", "ψ̇"]


def titulo(texto):
    print(f"\n{texto}\n" + "─" * len(texto))


def confere(ok, texto):
    print(f"   [{'✓' if ok else '✗'}] {texto}")
    return ok


# =============================================================================================
# PASSO 1 — MODELO NÃO LINEAR
# =============================================================================================
# Estado   x = [x, y, z, vx, vy, vz, φ, θ, ψ, φ̇, θ̇, ψ̇]            (posição, velocidade, ângulos, taxas)
# Entrada  u = [u1, u2, u3, u4] = [empuxo/massa, φ̈, θ̈, ψ̈]          (entradas virtuais, não são os motores)
#
# O empuxo aponta sempre para o "cima" do drone. Inclinado, parte dele vai para a horizontal:
#     ẍ = u1 (cosφ sinθ cosψ + sinφ sinψ)
#     ÿ = u1 (cosφ sinθ sinψ − sinφ cosψ)
#     z̈ = u1 cosφ cosθ − g
# A rotação é modelada, como em Cowling et al. (2010), por três duplos integradores.
def f_nao_linear(x, u):
    vx, vy, vz = x[3:6]
    phi, theta, psi = x[6:9]
    u1, u2, u3, u4 = u
    ax = u1 * (np.cos(phi) * np.sin(theta) * np.cos(psi) + np.sin(phi) * np.sin(psi))
    ay = u1 * (np.cos(phi) * np.sin(theta) * np.sin(psi) - np.sin(phi) * np.cos(psi))
    az = u1 * np.cos(phi) * np.cos(theta) - G
    return np.array([vx, vy, vz, ax, ay, az, x[9], x[10], x[11], u2, u3, u4])


# =============================================================================================
# PASSO 2 — EQUILÍBRIO E LINEARIZAÇÃO
# =============================================================================================
# Hover: drone parado e nivelado, com o empuxo igual ao peso (u1 = g). Qualquer posição serve.
X_HOVER = np.zeros(12)
U_HOVER = np.array([G, 0.0, 0.0, 0.0])


def linearizar():
    """A = ∂f/∂x e B = ∂f/∂u no hover, por diferenças centrais (as derivadas saem do próprio modelo)."""
    h = 1e-6
    A = np.column_stack([(f_nao_linear(X_HOVER + h * e, U_HOVER) - f_nao_linear(X_HOVER - h * e, U_HOVER)) / (2 * h)
                         for e in np.eye(12)])
    B = np.column_stack([(f_nao_linear(X_HOVER, U_HOVER + h * e) - f_nao_linear(X_HOVER, U_HOVER - h * e)) / (2 * h)
                         for e in np.eye(4)])
    return np.round(A, 6), np.round(B, 6)


def matrizes_esperadas():
    """O que a conta à mão dá: integradores, ẍ = g·θ, ÿ = −g·φ e z̈ = δu1."""
    A = np.zeros((12, 12)); B = np.zeros((12, 4))
    A[0, 3] = A[1, 4] = A[2, 5] = 1          # posição integra a velocidade
    A[6, 9] = A[7, 10] = A[8, 11] = 1        # ângulo integra a taxa
    A[3, 7] = G                              # arfagem acelera em x
    A[4, 6] = -G                             # rolagem acelera em −y
    B[5, 0] = 1                              # empuxo acelera em z
    B[9, 1] = B[10, 2] = B[11, 3] = 1        # u2, u3, u4 são as acelerações angulares
    return A, B


# =============================================================================================
# PASSO 3 — ANÁLISE EM MALHA ABERTA
# =============================================================================================
def posto_controlabilidade(A, B):
    blocos = [B]
    for _ in range(A.shape[0] - 1):
        blocos.append(A @ blocos[-1])
    return np.linalg.matrix_rank(np.hstack(blocos))


def posto_observabilidade(A, C):
    return posto_controlabilidade(A.T, C.T)   # dualidade


# =============================================================================================
# PASSO 4 — GANHO LQR
# =============================================================================================
def pesos_bryson():
    """Peso = 1 / (maior valor aceitável)². Os máximos são escolhas de projeto."""
    x_max = np.array([0.10] * 3 + [0.50] * 3 + [np.radians(10)] * 3 + [2.0] * 3)   # m, m/s, rad, rad/s
    u_max = np.array([0.5 * G, 20.0, 20.0, 20.0])                                  # m/s², rad/s²
    return np.diag(1 / x_max**2), np.diag(1 / u_max**2)


def lqr_continuo(A, B, Q, R):
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def discretizar(A, B, dt):
    """Segurador de ordem zero: o comando fica constante entre duas amostras."""
    n, m = B.shape
    bloco = np.zeros((n + m, n + m))
    bloco[:n, :n], bloco[:n, n:] = A, B
    e = expm(bloco * dt)
    return e[:n, :n], e[:n, n:]


def lqr_discreto(A, B, Q, R, dt):
    Ad, Bd = discretizar(A, B, dt)
    Qd, Rd = Q * dt, R * dt
    P = solve_discrete_are(Ad, Bd, Qd, Rd)
    Kd = np.linalg.solve(Rd + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    raio_espectral = np.max(np.abs(np.linalg.eigvals(Ad - Bd @ Kd)))
    return Kd, raio_espectral


# =============================================================================================
# PASSO 5 — TRAJETÓRIAS E REFERÊNCIAS
# =============================================================================================
def suave(s):
    """Polinômio de 7ª ordem de 0 a 1, com velocidade, aceleração e jerk nulos nas pontas."""
    s = np.clip(s, 0, 1)
    return 35 * s**4 - 84 * s**5 + 70 * s**6 - 20 * s**7


def _fase(t, periodo, t_rampa=2.0, t_parado=1.0):
    """Ângulo percorrido em uma trajetória periódica: acelera suave, mantém, freia suave e para."""
    dt = t[1] - t[0]
    t_freio = t[-1] + dt - t_parado - t_rampa
    velocidade = 2 * np.pi / periodo * suave(t / t_rampa) * (1 - suave((t - t_freio) / t_rampa))
    return np.cumsum(velocidade) * dt


def trajetoria(nome, dt, duracao_hover=6.0):
    """Posição desejada p(t) = [x, y, z], começando e terminando parada em (0, 0, ALTURA)."""
    if nome == "hover":                         # parado; use --duracao para testes de perturbação
        t = np.arange(0, duracao_hover, dt)
        p = np.zeros((len(t), 3))
    elif nome == "degrau":                      # 30 cm em x e em y, 20 cm em z, de uma vez
        t = np.arange(0, 6.0, dt)
        p = np.tile([0.3, 0.3, 0.2], (len(t), 1)) * (t[:, None] >= 1.0)
    elif nome == "circulo":                     # raio 0,5 m, uma volta a cada 4 s
        t = np.arange(0, 13.0, dt)
        a = _fase(t, 4.0)
        p = np.stack([0.5 * np.sin(a), 0.5 * (1 - np.cos(a)), 0 * t], 1)
    elif nome == "oito":                        # lemniscata, um ciclo a cada 6 s
        t = np.arange(0, 15.0, dt)
        a = _fase(t, 6.0)
        p = np.stack([0.6 * np.sin(a), 0.3 * np.sin(2 * a), 0 * t], 1)
    elif nome == "waypoints":                   # quadrado de 1 m, subindo e descendo 0,5 m
        pontos = np.array([(0, 0, 0), (1, 0, 0.5), (1, 1, 0.5), (0, 1, 0), (0, 0, 0)], float)
        t_trecho = 2.5
        t = np.arange(0, 4 * t_trecho + 2.0, dt)
        p = np.zeros((len(t), 3))
        for k, tk in enumerate(t):
            i = min(int(tk // t_trecho), 3)
            p[k] = pontos[i] + (pontos[i + 1] - pontos[i]) * suave((tk - i * t_trecho) / t_trecho)
    else:
        raise ValueError(f"trajetória desconhecida: {nome}")
    return t, p + [0.0, 0.0, ALTURA]


def referencia(t, p, suave_no_tempo=True):
    """Planicidade diferencial: da posição desejada saem o estado e a entrada de referência.

    Para o drone acelerar com (ẍ, ÿ, z̈), o empuxo e a inclinação têm de ser (com ψ = 0):
        u1 = √(ẍ² + ÿ² + (g + z̈)²),   θ = atan2(ẍ, g + z̈),   φ = arcsin(−ÿ / u1)
    e as entradas u2, u3 são as segundas derivadas de φ e θ.

    Um degrau não tem derivada: nele a referência é só "fique parado no alvo" (hover deslocado).
    """
    if not suave_no_tempo:
        x_ref = np.zeros((len(t), 12)); x_ref[:, 0:3] = p
        return x_ref, np.tile(U_HOVER, (len(t), 1))
    dt = t[1] - t[0]
    d = lambda v: np.gradient(v, dt, axis=0)
    vel = d(p); acc = d(vel)
    u1 = np.sqrt(acc[:, 0]**2 + acc[:, 1]**2 + (G + acc[:, 2])**2)
    theta = np.arctan2(acc[:, 0], G + acc[:, 2])
    phi = np.arcsin(np.clip(-acc[:, 1] / u1, -1, 1))
    x_ref = np.column_stack([p, vel, phi, theta, 0 * t, d(phi), d(theta), 0 * t])
    u_ref = np.column_stack([u1, d(d(phi)), d(d(theta)), 0 * t])
    return x_ref, u_ref


# =============================================================================================
# PASSO 6 — DO LQR AO FIRMWARE
# =============================================================================================
# O LQR calcula acelerações angulares (u2, u3), mas pelo rádio só se comanda (roll, pitch, yawrate,
# empuxo). A linha de u3 do ganho, por exemplo, é
#
#     u3 = u3_ref − Kx·ex − Kvx·evx − Kθ·(θ − θ_ref) − Kθ̇·(θ̇ − θ̇_ref)
#        = u3_ref − Kθ·(θ − θ_cmd) − Kθ̇·(θ̇ − θ̇_ref),     com  θ_cmd = θ_ref − (Kx·ex + Kvx·evx) / Kθ
#
# Ou seja, o LQR de 12 estados já é uma cascata: uma malha externa que transforma erro de posição e
# de velocidade em um ângulo desejado (θ_cmd), e uma malha interna que leva o drone a esse ângulo.
# Aqui a malha externa é a nossa; a interna passa a ser a malha de atitude do firmware.
class MalhaExterna:
    """Erro de posição e de velocidade → (roll, pitch, empuxo) desejados. Roda a F_CTRL."""

    def __init__(self, Kd, dt):
        self.dt = dt
        self.kz, self.kvz = Kd[0, 2], Kd[0, 5]                    # altura → empuxo
        self.kx, self.kvx = Kd[2, 0] / Kd[2, 7], Kd[2, 3] / Kd[2, 7]    # x → arfagem  [rad/m, rad/(m/s)]
        self.ky, self.kvy = Kd[1, 1] / Kd[1, 6], Kd[1, 4] / Kd[1, 6]    # y → rolagem
        self.integrador_z = 0.0

    def comando(self, pos, vel, psi, x_ref, u_ref):
        e_pos, e_vel = pos - x_ref[0:3], vel - x_ref[3:6]

        # Erro horizontal limitado: longe do alvo, o drone viaja inclinado no máximo ~19°.
        distancia = np.linalg.norm(e_pos[:2])
        if distancia > ERRO_XY_MAX:
            e_pos[:2] *= ERRO_XY_MAX / distancia

        # Altura → empuxo (u1, em m/s²). O integrador corrige erro de massa e de bateria.
        u1 = u_ref[0] - self.kz * e_pos[2] - self.kvz * e_vel[2] - KI_Z * self.integrador_z
        u1_limitado = float(np.clip(u1, 0.0, PWM_LIMITE_RPYT * EMPUXO_POR_PWM / MASSA))
        if u1 == u1_limitado:                                     # anti-windup: não integra saturado
            self.integrador_z = float(np.clip(self.integrador_z + e_pos[2] * self.dt,
                                              -INTEGRADOR_Z_MAX, INTEGRADOR_Z_MAX))

        # Posição → inclinação, nos eixos do mundo (como se ψ = 0).
        theta = x_ref[7] - self.kx * e_pos[0] - self.kvx * e_vel[0]
        phi = x_ref[6] - self.ky * e_pos[1] - self.kvy * e_vel[1]

        # Se o drone estiver girado de ψ, a mesma inclinação é pedida nos eixos dele.
        theta, phi = (np.cos(psi) * theta - np.sin(psi) * phi,
                      np.sin(psi) * theta + np.cos(psi) * phi)
        limite = 0.95 * INCLINACAO_MAX
        return float(np.clip(phi, -limite, limite)), float(np.clip(theta, -limite, limite)), u1_limitado


# --- Conversões entre o controle (rad, mão direita) e o firmware (graus; pitch do log invertido) --
def atitude_do_firmware(roll_graus, pitch_graus, yaw_graus):
    """stateEstimate.roll/pitch/yaw → (φ, θ, ψ) em rad. O firmware guarda o pitch com o sinal trocado."""
    return np.radians(roll_graus), -np.radians(pitch_graus), np.radians(yaw_graus)


def setpoint_para_firmware(phi, theta, u1):
    """(φ, θ, u1) → argumentos de commander.send_setpoint(roll, pitch, yawrate, thrust).

    Atenção: o pitch do setpoint NÃO tem o sinal trocado (pitch > 0 = nariz para baixo = frente,
    como o manche do cfclient). Só o log stateEstimate.pitch é invertido. Conferido no CrazySim:
    com o sinal trocado aqui, o drone acelera para o lado oposto ao pedido e foge no hover.
    """
    pwm = int(np.clip(MASSA * u1 / EMPUXO_POR_PWM, 0, PWM_LIMITE_RPYT))
    return float(np.degrees(phi)), float(np.degrees(theta)), 0.0, pwm


# =============================================================================================
# PASSO 7a — PLANTA "MODELO": o modelo de projeto com o LQR completo
# =============================================================================================
def rk4(f, x, u, dt):
    k1 = f(x, u); k2 = f(x + dt / 2 * k1, u); k3 = f(x + dt / 2 * k2, u); k4 = f(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular_modelo(t, x_ref, u_ref, Kd, f_ctrl):
    """u = u_ref − Kd·(x − x_ref), atualizado a f_ctrl e mantido entre amostras."""
    passos = int(round(1 / (f_ctrl * DT_SIM)))
    x = x_ref[0].copy(); x[3:] = 0
    X = np.zeros((len(t), 12))
    for k in range(len(t)):
        if k % passos == 0:
            u = u_ref[k] - Kd @ (x - x_ref[k])
            u[0] = np.clip(u[0], 0.0, PWM_MAX * EMPUXO_POR_PWM / MASSA)
        X[k] = x
        x = rk4(f_nao_linear, x, u, DT_SIM)
    return X


# =============================================================================================
# PASSO 7b — PLANTA "EMULADO": corpo rígido + malhas internas do firmware
# =============================================================================================
# Cópia compacta do que o firmware faz em modo roll/pitch/yawrate/thrust (ver
# scripts/modelo_nao_linear_drone.py para a versão completa e comentada):
#   atitude (PID, graus → graus/s) → taxa (PID, giroscópio) → mixer → PWM → empuxo de cada motor.
MIXER = np.array([[1, 1, 1, 1],                                  # empuxo total
                  [-BRACO_XY, -BRACO_XY, BRACO_XY, BRACO_XY],    # τx: motores da esquerda (M3, M4) sobem
                  [-BRACO_XY, BRACO_XY, BRACO_XY, -BRACO_XY],    # τy: motores de trás (M2, M3) sobem
                  [-K_TORQUE, K_TORQUE, -K_TORQUE, K_TORQUE]])   # τz: reação dos rotores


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
        """x: estado do corpo rígido; setpoint: (roll, pitch, yawrate, pwm) como no send_setpoint."""
        roll_d, pitch_d, yawrate, pwm = setpoint
        roll, pitch, yaw = np.degrees(x[6]), -np.degrees(x[7]), np.degrees(x[8])     # pitch invertido
        gx, gy, gz = np.degrees(x[9:12])                                              # giroscópio
        self.yaw_desejado += -yawrate / F_FIRMWARE
        # O setpoint chega com pitch > 0 = nariz para baixo; internamente o firmware usa a convenção
        # do log (nariz para cima), por isso o sinal trocado em -pitch_d.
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


# =============================================================================================
# PASSO 7c — PLANTA "CRAZYSIM": o firmware de verdade, pelo cflib
# =============================================================================================
def voar_no_crazysim(nome, Kd, uri, duracao_hover=6.0):
    """Decola com o high-level commander, segue a trajetória com a nossa malha externa e pousa."""
    if not uri.startswith("udp://"):
        raise RuntimeError("Este script só voa no simulador (endereço udp://).")

    import threading
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    dt = 1 / F_CTRL
    t, p = trajetoria(nome, dt, duracao_hover)
    x_ref, u_ref = referencia(t, p, suave_no_tempo=(nome != "degrau"))
    externa = MalhaExterna(Kd, dt)

    cflib.crtp.init_drivers()
    (RAIZ / "cache").mkdir(exist_ok=True)
    print(f"Conectando a {uri} ...")
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(RAIZ / "cache"))) as scf:
        cf = scf.cf
        cf.param.set_value("stabilizer.estimator", "2")      # Kalman
        cf.param.set_value("stabilizer.controller", "1")     # PID (dele usamos as malhas de atitude e taxa)
        cf.param.set_value("commander.enHighLevel", "1")

        # Estado medido: dois blocos de log (cada um cabe em um pacote), a cada 10 ms.
        estado, chegou = {}, threading.Event()
        blocos = [("pos_vel", ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
                               "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"]),
                  ("atitude", ["stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw"])]
        logs = []
        for nome_bloco, variaveis in blocos:
            log = LogConfig(name=nome_bloco, period_in_ms=10)
            for v in variaveis:
                log.add_variable(v, "float")
            cf.log.add_config(log)
            log.data_received_cb.add_callback(lambda _ts, dados, _log: (estado.update(dados), chegou.set()))
            log.start(); logs.append(log)
        if not chegou.wait(10.0):
            raise RuntimeError("O simulador não mandou dados em 10 s.")
        time.sleep(1.0)

        def medir():
            pos = np.array([estado["stateEstimate.x"], estado["stateEstimate.y"], estado["stateEstimate.z"]])
            vel = np.array([estado["stateEstimate.vx"], estado["stateEstimate.vy"], estado["stateEstimate.vz"]])
            atitude = atitude_do_firmware(estado["stateEstimate.roll"], estado["stateEstimate.pitch"],
                                          estado["stateEstimate.yaw"])
            return pos, vel, atitude

        hl = cf.high_level_commander
        registro = []
        try:
            # O setpoint roll/pitch/empuxo começa travado; um pacote com empuxo zero, no chão, destrava.
            cf.commander.send_setpoint(0, 0, 0, 0)
            cf.commander.send_notify_setpoint_stop()
            cf.supervisor.send_arming_request(True)
            time.sleep(1.0)

            print(f"Decolando para {ALTURA} m (high-level commander) ...")
            hl.takeoff(ALTURA, 4.0)
            time.sleep(6.0)
            origem = medir()[0] - [0.0, 0.0, ALTURA]             # a trajetória é relativa a este ponto
            print(f"Em hover em {np.round(medir()[0], 2)}. Passando o comando para o LQR ({F_CTRL:.0f} Hz) ...")

            inicio = time.time()
            for k in range(len(t)):
                pos, vel, (phi_m, theta_m, psi_m) = medir()
                pos = pos - origem
                erro = np.linalg.norm(pos - x_ref[k, 0:3])
                if erro > 1.0 or max(abs(phi_m), abs(theta_m)) > np.radians(40) or pos[2] < 0.15:
                    print(f"   ABORTADO em t = {t[k]:.2f} s: erro {erro:.2f} m, inclinação "
                          f"{np.degrees(max(abs(phi_m), abs(theta_m))):.0f}°, altura {pos[2]:.2f} m.")
                    break
                phi, theta, u1 = externa.comando(pos.copy(), vel.copy(), psi_m, x_ref[k], u_ref[k])
                cf.commander.send_setpoint(*setpoint_para_firmware(phi, theta, u1))
                registro.append([t[k], *pos, *vel, phi_m, theta_m, psi_m, phi, theta, u1, *x_ref[k, 0:3]])
                time.sleep(max(0.0, inicio + (k + 1) * dt - time.time()))
        finally:
            print("Devolvendo o comando ao high-level commander e pousando ...")
            cf.commander.send_notify_setpoint_stop()
            hl.land(0.0, 3.0)
            time.sleep(3.5)
            hl.stop()
            for log in logs:
                log.stop()

    registro = np.array(registro)
    SAIDA.mkdir(exist_ok=True)
    arquivo = SAIDA / f"lqr_{nome}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with open(arquivo, "w", newline="") as f:
        linhas = csv.writer(f)
        linhas.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "phi", "theta", "psi",
                         "phi_cmd", "theta_cmd", "u1_cmd", "x_ref", "y_ref", "z_ref"])
        linhas.writerows(registro)
    print(f"Registro do voo: {arquivo.relative_to(RAIZ)}")
    X = np.zeros((len(registro), 12)); X[:, 0:9] = registro[:, 1:10]
    return registro[:, 0], X, x_ref[:len(registro)], registro[:, 10:13]


# =============================================================================================
# RESULTADOS
# =============================================================================================
def resumo(nome, t, X, x_ref):
    erro = np.linalg.norm(X[:, 0:3] - x_ref[:, 0:3], axis=1)
    inclinacao = np.degrees(np.max(np.abs(X[:, 6:8])))
    print(f"   {nome:34} erro RMS {np.sqrt(np.mean(erro**2)) * 100:6.2f} cm | máximo {erro.max() * 100:6.2f} cm | "
          f"final {erro[-1] * 100:5.2f} cm | inclinação máx. {inclinacao:4.1f}°")
    return erro


def figura(nome, resultados, x_ref_fino, arquivo):
    """Vista de cima, erro de posição e altura. Só é feita se o matplotlib estiver instalado."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("   (matplotlib não instalado: sem figura)")
        return
    fig, ax = plt.subplots(1, 3, figsize=(14, 4))
    ax[0].plot(x_ref_fino[:, 0], x_ref_fino[:, 1], "k--", lw=1, label="referência")
    for rotulo, cor, (t, X, x_ref) in resultados:
        erro = np.linalg.norm(X[:, 0:3] - x_ref[:, 0:3], axis=1)
        ax[0].plot(X[:, 0], X[:, 1], color=cor, lw=1.6, label=rotulo)
        ax[1].plot(t, erro * 100, color=cor, lw=1.6, label=rotulo)
        ax[2].plot(t, X[:, 2], color=cor, lw=1.6, label=rotulo)
    ax[2].plot(resultados[0][2][0], resultados[0][2][2][:, 2], "k--", lw=1)
    ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].set_aspect("equal", "datalim")
    ax[0].set_title("Vista de cima"); ax[0].legend(fontsize=8)
    ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("erro de posição [cm]"); ax[1].set_title("Erro de seguimento")
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("z [m]"); ax[2].set_title("Altura")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"LQR no Crazyflie — trajetória: {nome}")
    fig.tight_layout()
    SAIDA.mkdir(exist_ok=True)
    fig.savefig(arquivo, dpi=120); plt.close(fig)
    print(f"   figura: {arquivo.relative_to(RAIZ)}")


# =============================================================================================
# PROGRAMA PRINCIPAL
# =============================================================================================
def projetar():
    """Passos 1 a 4. Devolve tudo o que os passos seguintes usam."""
    titulo("Passo 1 — Modelo não linear")
    print("   12 estados:", " ".join(NOMES))
    print("   4 entradas: u1 = empuxo/massa, u2 = φ̈, u3 = θ̈, u4 = ψ̈")

    titulo("Passo 2 — Equilíbrio de hover e linearização")
    confere(np.allclose(f_nao_linear(X_HOVER, U_HOVER), 0), "f(x_hover, u_hover) = 0: com u1 = g o drone fica parado")
    A, B = linearizar()
    A_esp, B_esp = matrizes_esperadas()
    confere(np.allclose(A, A_esp, atol=1e-5) and np.allclose(B, B_esp, atol=1e-5),
            "A e B numéricas iguais às deduzidas à mão (ẍ = g·θ, ÿ = −g·φ, z̈ = δu1)")

    titulo("Passo 3 — Análise em malha aberta")
    C = np.zeros((4, 12)); C[0, 0] = C[1, 1] = C[2, 2] = C[3, 8] = 1        # saídas: x, y, z, ψ
    polos = np.linalg.eigvals(A)
    print(f"   polos de A: os 12 em s = 0 (maior módulo {np.abs(polos).max():.1e}) → instável sem controle")
    confere(posto_controlabilidade(A, B) == 12, "controlável: posto 12 de 12")
    confere(posto_observabilidade(A, C) == 12, "observável medindo só x, y, z e ψ: posto 12 de 12")

    titulo("Passo 4 — Ganho LQR")
    Q, R = pesos_bryson()
    K = lqr_continuo(A, B, Q, R)
    print("   K contínuo (4×12); zeros como ·")
    print("        " + "".join(f"{n:>8}" for n in NOMES))
    for i, n in enumerate(["δu1", "u2", "u3", "u4"]):
        print(f"   {n:4} " + "".join(f"{v:8.1f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
    polos_mf = np.linalg.eigvals(A - B @ K)
    confere(np.all(polos_mf.real < 0), f"malha fechada estável: partes reais de {polos_mf.real.min():.2f} a {polos_mf.real.max():.2f}")
    ganhos = {}
    for f in (F_FIRMWARE, F_CTRL):
        ganhos[f], raio = lqr_discreto(A, B, Q, R, 1 / f)
        confere(raio < 1, f"LQR discreto a {f:.0f} Hz estável: raio espectral {raio:.3f}")
    return ganhos


def main():
    sys.stdout.reconfigure(line_buffering=True)
    args = argparse.ArgumentParser(description="LQR de trajetória para o Crazyflie: projeto e simulação.")
    args.add_argument("--trajetoria", default="oito", choices=["hover", "degrau", "circulo", "oito", "waypoints"])
    args.add_argument("--sim", action="store_true", help="voa no CrazySim (precisa do simulador rodando)")
    args.add_argument("--uri", default=URI_SIM, help="endereço do simulador")
    args.add_argument("--duracao", type=float, default=6.0, help="duração do hover [s] (testes de perturbação)")
    args = args.parse_args()
    nome = args.trajetoria

    ganhos = projetar()

    titulo(f"Passo 5 — Trajetória '{nome}' e referências por planicidade")
    t, p = trajetoria(nome, DT_SIM, args.duracao)
    x_ref, u_ref = referencia(t, p, suave_no_tempo=(nome != "degrau"))
    print(f"   duração {t[-1]:.1f} s; a referência pede no máximo {np.degrees(np.abs(x_ref[:, 6:8]).max()):.1f}° "
          f"de inclinação (limite do firmware: {np.degrees(INCLINACAO_MAX):.0f}°)")

    titulo("Passo 6 — Do LQR ao firmware: a malha externa")
    externa = MalhaExterna(ganhos[F_CTRL], 1 / F_CTRL)
    print(f"   posição → inclinação:   {np.degrees(externa.kx):5.1f} °/m          (o mesmo em y, com sinal oposto)")
    print(f"   velocidade → inclinação: {np.degrees(externa.kvx):5.1f} °/(m/s)      (firmware usa 25 °/(m/s) na malha de velocidade)")
    print(f"   altura → empuxo:        {externa.kz:5.1f} (m/s²)/m, {externa.kvz:.1f} (m/s²)/(m/s), integrador {KI_Z:.0f}")
    print(f"   empuxo de hover: {MASSA * G / EMPUXO_POR_PWM:.0f} de {PWM_MAX} (PWM)")

    titulo("Passo 7 — Simulação")
    resultados = []
    X = simular_modelo(t, x_ref, u_ref, ganhos[F_FIRMWARE], F_FIRMWARE)
    resumo("a) modelo, LQR completo a 500 Hz", t, X, x_ref)
    resultados.append(("a) modelo de projeto", "#1D9E75", (t, X, x_ref)))

    X, _ = simular_emulado(t, x_ref, u_ref, ganhos[F_CTRL])
    resumo("b) firmware emulado, LQR a 50 Hz", t, X, x_ref)
    resultados.append(("b) firmware emulado", "#7F77DD", (t, X, x_ref)))

    X, _ = simular_emulado(t, x_ref, u_ref, ganhos[F_CTRL], erro_massa=0.10)
    resumo("b) idem, drone 10 % mais pesado", t, X, x_ref)

    if args.sim:
        t_c, X_c, x_ref_c, _ = voar_no_crazysim(nome, ganhos[F_CTRL], args.uri, args.duracao)
        resumo("c) CrazySim, LQR a 50 Hz", t_c, X_c, x_ref_c)
        resultados.append(("c) CrazySim", "#D85A30", (t_c, X_c, x_ref_c)))
    else:
        print("   c) CrazySim: rode com --sim, com o simulador aberto (make sim-only)")

    figura(nome, resultados, x_ref, SAIDA / f"lqr_{nome}.png")


if __name__ == "__main__":
    main()
