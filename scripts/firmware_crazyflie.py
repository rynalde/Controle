"""Números derivados do firmware do Crazyflie (release 2026.08, plataforma CF2, controlador PID).

Folha, item 2 (modelo não linear do drone): o que o firmware faz entre o comando de velocidade
enviado pelo rádio e o empuxo dos motores. Todas as constantes abaixo foram copiadas do código-fonte
(tag 2026.08 de github.com/bitcraze/crazyflie-firmware); o arquivo de origem está ao lado de cada uma.

Rode:  uv run --with numpy python scripts/firmware_crazyflie.py
"""
import math

import numpy as np

G = 9.81  # m/s²

# --- Constantes do firmware -----------------------------------------------------------------------
PWM_MAX = 65535                 # UINT16_MAX
THRUST_MAX = 0.12               # N por motor, CRAZYFLIE_21_PLUS (padrão)   platform_defaults_cf2.h
THRUST_SCALE = 1000.0           # position_controller_pid.c
THRUST_BASE = 36000             # PID_VEL_THRUST_BASE                       platform_defaults_cf2.h
THRUST_MIN_PWM = 20000          # PID_VEL_THRUST_MIN                        platform_defaults_cf2.h
KP_VXY, KI_VXY = 25.0, 1.0      # PID_VEL_X/Y_KP, _KI  (saída em graus)    platform_defaults_cf2.h
KP_VZ, KI_VZ = 25.0, 15.0       # PID_VEL_Z_KP, _KI    (saída /1000 PWM)   platform_defaults_cf2.h
KP_POS = 2.0                    # PID_POS_X/Y/Z_KP                          platform_defaults_cf2.h
KP_ATT = 6.0                    # PID_ROLL/PITCH_KP                         platform_defaults_cf2.h
KP_RATE = 250.0                 # PID_ROLL/PITCH_RATE_KP                    platform_defaults_cf2.h
RP_LIMIT_DEG = 20.0             # PID_VEL_ROLL/PITCH_MAX                    platform_defaults_cf2.h
CF_MASS_FW = 0.029              # CF_MASS sem deck                          platform_defaults_cf2.h

# --- Massas (catálogo, não pesadas) ---------------------------------------------------------------
M_DOC = 0.0317                  # CF2.1 + Lighthouse deck, docs/item1_controle_drone.md, Anexo A
M_SIM = 0.0319                  # drone-models cf2x_L250 (modelo do MuJoCo no CrazySim)


def pwm_to_total_thrust(pwm):
    """Com compensação de bateria (padrão), o PWM pedido é linear no empuxo: f_i = pwm/65535·THRUST_MAX."""
    return 4 * pwm / PWM_MAX * THRUST_MAX


def main():
    print("== Mapa PWM → empuxo (compensação de bateria ligada) ==")
    print(f"df_i/dPWM_i (um motor)     = {THRUST_MAX / PWM_MAX:.4e} N por unidade de PWM")
    k_pwm = 4 * THRUST_MAX / PWM_MAX
    print(f"dT/dPWM (4 motores iguais) = {k_pwm:.4e} N por unidade de PWM")
    print(f"empuxo máximo total        = {pwm_to_total_thrust(PWM_MAX):.4f} N"
          f"  (= {pwm_to_total_thrust(PWM_MAX) / G * 1000:.1f} gf)")
    print(f"thrustBase {THRUST_BASE}        → {pwm_to_total_thrust(THRUST_BASE):.4f} N"
          f"  = peso de {pwm_to_total_thrust(THRUST_BASE) / G * 1000:.1f} g")
    for nome, m in [("firmware (sem deck)", CF_MASS_FW), ("CF2.1+deck, catálogo", M_DOC), ("cf2x_L250 (sim)", M_SIM)]:
        pwm_h = m * G / k_pwm
        print(f"PWM de hover, m = {m * 1000:.1f} g ({nome}): {pwm_h:.0f}"
              f"  → o integrador de vz cobre {pwm_h - THRUST_BASE:+.0f}")
    print(f"razão empuxo máx / peso (m = {M_DOC * 1000:.1f} g): {pwm_to_total_thrust(PWM_MAX) / (M_DOC * G):.2f}")

    print("\n== Conferência com os voos no CrazySim (crazysim/out/flight_50_*.csv, mediana de stabilizer.thrust com z > 0,3 m) ==")
    pwm_sim = 42716  # mediana medida nos 5 voos simulados (42714–42718)
    m_eq = pwm_to_total_thrust(pwm_sim) / G
    print(f"PWM {pwm_sim} → {pwm_to_total_thrust(pwm_sim):.4f} N → massa equivalente {m_eq * 1000:.2f} g"
          f"  (cf2x_L250: {M_SIM * 1000:.1f} g)")

    print("\n== Malha de velocidade horizontal (x ou y), inner loops supostos ideais ==")
    # θ_des [graus] = KP_VXY·(v_cmd − v);  ẍ = g·θ [rad]  ⇒  v̇ = g·KP·π/180·(v_cmd − v)
    a_xy = G * KP_VXY * math.pi / 180
    tau_xy = 1 / a_xy
    print(f"v̇ = {a_xy:.3f}·(v_cmd − v)   ⇒   τ_xy ≈ {tau_xy:.4f} s   (polo em {-a_xy:.3f} rad/s)")
    print(f"saturação do ângulo ±{RP_LIMIT_DEG:.0f}° atinge com erro de velocidade {RP_LIMIT_DEG / KP_VXY:.2f} m/s;"
          f" aceleração máxima g·tan(20°) = {G * math.tan(math.radians(RP_LIMIT_DEG)):.2f} m/s²")
    # com o integrador KI: θ_des = KP·e + KI·∫e  ⇒  s² + a·s + a·KI/KP = 0
    p = np.roots([1, a_xy, a_xy * KI_VXY / KP_VXY])
    print(f"com KI = {KI_VXY}: polos da malha de velocidade = {np.round(p, 4)}")

    print("\n== Malha de velocidade vertical (z) ==")
    # T = k_pwm·(THRUST_BASE + 1000·(KP·e + KI·∫e));  m·v̇ = T − m·g
    for nome, m in [("catálogo", M_DOC), ("cf2x_L250", M_SIM)]:
        a_z = k_pwm * THRUST_SCALE * KP_VZ / m
        p = np.roots([1, a_z, k_pwm * THRUST_SCALE * KI_VZ / m])
        print(f"m = {m * 1000:.1f} g ({nome}): só P → τ_z ≈ {1 / a_z:.4f} s;  com KI = {KI_VZ}: polos {np.round(p, 3)}")

    print("\n== Malha de posição do próprio firmware (modo posição, cmdPosition / go_to) ==")
    print(f"KP_pos = {KP_POS} s⁻¹ ⇒ polo dominante em −{KP_POS} rad/s se a malha de velocidade for ideal;"
          f" separação para a malha de velocidade xy: {a_xy / KP_POS:.1f}×")

    print("\n== Malha de atitude (P puro, rate ideal) ==")
    print(f"KP_att = {KP_ATT} s⁻¹ ⇒ τ_att ≈ {1 / KP_ATT:.3f} s; separação para a malha de velocidade xy:"
          f" {KP_ATT / a_xy:.2f}×  (pequena: a hipótese de inner loop ideal precisa ser conferida no CrazySim)")

    print("\n== Carga da bateria pela tabela do firmware (pm_stm32f4.c), interpolação linear ==")
    v_tab = [3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10]
    c_tab = [0, 10, 20, 30, 40, 50, 60, 70, 80, 90]
    for v in (3.8, 3.9):
        print(f"{v:.2f} V → {np.interp(v, v_tab, c_tab):.0f} %  (limites do basic_flight.py)")


if __name__ == "__main__":
    main()
