"""Hover: pré-voo, decolagem pelo firmware, LQR segurando a altura, pouso.

Serve ao drone real e ao CrazySim (no CrazySim as checagens de Lighthouse e de saúde não se aplicam).
"""
import time

import numpy as np

from ..checagens import pre_voo
from ..config import LIMITES
from ..controle import ControladorHover
from ..registro import Registro
from ..seguranca import Parar, Vigia, encerrar

M, E = LIMITES.missao, LIMITES.envelope


def voar(drone, altura=M.altura_hover, tempo=None, so_firmware=False, testar_motores=True, log=print):
    """tempo: s de hover (padrão: tempo_lqr, ou tempo_hover_so_firmware com so_firmware)."""
    if not E.altura_min <= altura <= E.altura_max:
        raise SystemExit(f"Altura {altura} m fora do envelope ({E.altura_min}–{E.altura_max} m, config/limites.toml).")
    tempo = tempo if tempo is not None else (M.tempo_hover_so_firmware if so_firmware else M.tempo_lqr)

    log("\n== Pré-voo ==")
    problemas = pre_voo.checar(drone, testar_motores, log)
    if problemas:
        raise SystemExit("Pré-voo reprovado. Nada foi ligado.")

    inicio = drone.estado()
    alvo = np.array([inicio.posicao[0], inicio.posicao[1], altura])
    controlador = ControladorHover(alvo, inicio.psi)
    vigia = Vigia(drone, alvo, inicio.posicao, log)
    registro = Registro()
    pwm_hover, parada = M.pwm_hover_padrao, None

    try:
        drone.manter_vivo()                       # liga o watchdog do supervisor
        drone.armar(); time.sleep(0.5)
        log(f"\n== Decolando até {altura} m em {M.tempo_decolagem:.0f} s ==")
        log("   Ctrl+C pousa. Ctrl+C duas vezes corta os motores.")
        drone.alto_nivel.takeoff(altura, M.tempo_decolagem, yaw=inicio.psi)
        vigia.esperar(M.tempo_decolagem + M.tempo_estabilizar)
        pwm_hover = drone.empuxo_de_hover()
        log(f"   empuxo de hover medido: {pwm_hover:.0f} PWM")

        if so_firmware:
            log(f"\n== Hover só com o firmware por {tempo:.0f} s ==")
            vigia.esperar(tempo)
        else:
            log(f"\n== LQR no comando por {tempo:.0f} s (alvo {np.round(alvo, 3)}) ==")
            _lqr(drone, controlador, vigia, registro, alvo, pwm_hover, tempo)
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p

    try:
        encerrar(drone, parada, pwm_hover, inicio.psi, log)
    finally:
        vigia.soltar()
        registro.salvar("hover_sim" if drone.simulado else "hover", log)


def _lqr(drone, controlador, vigia, registro, alvo, pwm_hover, tempo):
    dt = 1 / M.frequencia_controle
    t0 = time.time()
    for k in range(int(tempo * M.frequencia_controle)):
        vigia.conferir(lqr_no_comando=True)
        estado = drone.estado()
        phi, theta, pwm, u1 = controlador.comando(estado, pwm_hover)
        drone.comandar_atitude(phi, theta, pwm)
        drone.manter_vivo()
        registro.anotar(estado, phi, theta, u1, pwm, alvo, drone.estacoes_ativas, drone.bateria)
        time.sleep(max(0.0, t0 + (k + 1) * dt - time.time()))
