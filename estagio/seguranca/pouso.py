"""Como o voo termina: pouso normal, descida às cegas (sem Lighthouse) ou corte dos motores."""
import time

import numpy as np

from simulador.modelo import G

from ..config import LIMITES

D = LIMITES.descida


def descida_as_cegas(drone, pwm_hover, log=print):
    """Nivelado, sem corrigir posição, desce pela vz do Kalman (só IMU, por isso com tempo
    limitado) e corta os motores. O empuxo não passa do de hover para o drone não pular no chão."""
    log(f"!!! Posição não confiável ({drone.estacoes_ativas} estações ativas). Descendo nivelado, sem corrigir posição.")
    altura = max(drone.estado().posicao[2], 0.1)
    fim = time.time() + min(altura / -D.velocidade + 1.0, D.tempo_max)
    while time.time() < fim and not drone.em_emergencia:
        vz = drone.estado().velocidade[2]
        fator = np.clip(1 + D.ganho * (D.velocidade - vz) / G, D.empuxo_min, D.empuxo_max)
        drone.comandar_atitude(0.0, 0.0, pwm_hover * fator)
        drone.manter_vivo()
        time.sleep(1 / LIMITES.missao.frequencia_controle)
    drone.desligar_motores()
    log("Motores desligados.")


def pousar(drone, pwm_hover, psi, log=print):
    """Pouso pelo high-level commander; troca para a descida às cegas se o Lighthouse cair."""
    tempo = LIMITES.missao.tempo_pouso
    drone.devolver_ao_alto_nivel()
    log(f"Pousando em {tempo:.0f} s (high-level commander) ...")
    drone.alto_nivel.land(0.0, tempo, yaw=psi)
    fim = time.time() + tempo + 0.5
    while time.time() < fim and not drone.em_emergencia:
        if drone.lighthouse_perdido:
            descida_as_cegas(drone, pwm_hover, log)
            return
        drone.manter_vivo()
        time.sleep(0.05)
    drone.alto_nivel.stop()


def encerrar(drone, parada, pwm_hover, psi, log=print):
    """Termina o voo do jeito que a parada pede (None = fim normal da missão) e desarma."""
    if drone.em_emergencia:
        pass                                          # motores já cortados
    elif parada is not None and parada.cortar_motores:
        drone.parada_de_emergencia()
    elif parada is not None and parada.lighthouse_perdido:
        descida_as_cegas(drone, pwm_hover, log)
    else:
        pousar(drone, pwm_hover, psi, log)
    drone.armar(False)
