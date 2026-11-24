"""Pré-voo, decolagem pelo firmware, LQR segurando 0,5 m, pouso."""
import time

import numpy as np

from . import config
from .checagens import checar_pre_voo
from .controlador import ControladorHover
from .registro import Registro
from .seguranca import Parar, Vigia, descida_as_cegas, pousar


def voar_hover(drone, so_firmware=False, testar_motores=True, log=print):
    log("\n== Pré-voo ==")
    problemas = checar_pre_voo(drone, testar_motores, log)
    if problemas:
        for p in problemas:
            log(f"   PROBLEMA: {p}")
        raise SystemExit("Pré-voo reprovado. Nada foi ligado.")

    inicio = drone.estado()
    alvo = np.array([inicio.posicao[0], inicio.posicao[1], config.ALTURA_HOVER])
    controlador = ControladorHover(alvo, inicio.psi)
    vigia = Vigia(drone, alvo, inicio.posicao, log)
    registro = Registro()
    pwm_hover = config.PWM_HOVER_PADRAO
    parada = None

    try:
        drone.manter_vivo()                       # liga o watchdog do supervisor
        drone.armar(); time.sleep(0.5)
        log(f"\n== Decolando até {config.ALTURA_HOVER} m em {config.TEMPO_DECOLAGEM:.0f} s ==")
        log("   Ctrl+C pousa. Ctrl+C duas vezes corta os motores.")
        drone.alto_nivel.takeoff(config.ALTURA_HOVER, config.TEMPO_DECOLAGEM, yaw=inicio.psi)
        vigia.esperar(config.TEMPO_DECOLAGEM + config.TEMPO_ESTABILIZAR)
        pwm_hover = drone.empuxo_de_hover()
        log(f"   empuxo de hover medido: {pwm_hover:.0f} PWM")

        if so_firmware:
            log(f"\n== Hover só com o firmware por {config.TEMPO_HOVER_SO_FIRMWARE:.0f} s ==")
            vigia.esperar(config.TEMPO_HOVER_SO_FIRMWARE)
        else:
            log(f"\n== LQR no comando por {config.TEMPO_LQR:.0f} s (alvo {np.round(alvo, 3)}) ==")
            passos, dt, t0 = int(config.TEMPO_LQR * config.FREQUENCIA_CONTROLE), 1 / config.FREQUENCIA_CONTROLE, time.time()
            for k in range(passos):
                vigia.conferir(lqr_no_comando=True)
                estado = drone.estado()
                phi, theta, pwm, u1 = controlador.comando(estado, pwm_hover)
                drone.comandar_atitude(phi, theta, pwm)
                drone.manter_vivo()
                registro.anotar(estado, phi, theta, u1, pwm, alvo, drone.estacoes_ativas, drone.bateria)
                time.sleep(max(0.0, t0 + (k + 1) * dt - time.time()))
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p

    try:
        if drone.em_emergencia:
            pass
        elif parada is not None and parada.cortar_motores:
            drone.parada_de_emergencia()
        elif parada is not None and parada.lighthouse_perdido:
            descida_as_cegas(drone, pwm_hover, log)
        else:
            pousar(drone, vigia, pwm_hover, inicio.psi, log)
        drone.armar(False)
    finally:
        vigia.soltar()
        registro.salvar("hover", log)
