"""Hover pelo firmware (high-level commander), com o pré-voo antes e o envelope conferido o tempo todo.

| Situação                                                                       | Fim do voo         |
|--------------------------------------------------------------------------------|--------------------|
| Ctrl+C, inclinação, desvio, altura, estação perdida, bateria, rádio mudo        | pouso normal       |
| nenhuma estação vista, salto na posição, z impossível                           | descida às cegas   |
| motores perto do máximo e o drone não sai do chão                               | corta os motores   |
| Ctrl+C duas vezes                                                               | corta os motores   |
| este programa trava                                                             | o watchdog corta em 1 s |
"""
import signal
import time

import numpy as np

from simulador.modelo import G

from .checagens import pre_voo
from .config import C

E, D = C.envelope, C.descida


class Parar(Exception):
    def __init__(self, motivo, as_cegas=False, cortar=False):
        super().__init__(motivo)
        self.as_cegas, self.cortar = as_cegas, cortar


def _conferir(drone, ponto, estacoes_no_inicio, sem_subir_desde, ctrl_c):
    """Levanta Parar se algo saiu do envelope. Devolve o novo sem_subir_desde."""
    if drone.em_emergencia or ctrl_c[0] > 1:
        raise Parar("parada de emergência", cortar=True)
    if ctrl_c[0]:
        raise Parar("Ctrl+C")
    if drone.radio_mudo:
        raise Parar(f"sem dados do rádio há {E.radio_silencio_max} s")
    if drone.lighthouse_perdido or (drone.tem_lighthouse and drone.estacoes == 0):
        raise Parar("Lighthouse perdido", as_cegas=True)
    if drone.estacoes < estacoes_no_inicio:
        raise Parar(f"só {drone.estacoes} de {estacoes_no_inicio} estações")
    p = drone.posicao
    if p[2] < E.z_impossivel:
        raise Parar(f"posição impossível (z = {p[2]:.2f} m)", as_cegas=True)
    if drone.empuxo > E.empuxo_sem_subir and p[2] - ponto[2] < 0.05:
        sem_subir_desde = sem_subir_desde or time.time()
        if time.time() - sem_subir_desde > E.tempo_sem_subir:
            raise Parar("motores quase no máximo e o drone não sobe: hélice, motor ou bateria", cortar=True)
    else:
        sem_subir_desde = None
    if drone.inclinacao > np.radians(E.inclinacao_max):
        raise Parar(f"inclinação de {np.degrees(drone.inclinacao):.0f}°")
    if np.linalg.norm(p[:2] - ponto[:2]) > E.desvio_horizontal_max:
        raise Parar(f"desvio horizontal de {np.linalg.norm(p[:2] - ponto[:2]) * 100:.0f} cm")
    if p[2] > E.altura_max:
        raise Parar(f"altura de {p[2]:.2f} m")
    if drone.bateria < E.bateria_min or drone.bateria_fraca:
        raise Parar(f"bateria em {drone.bateria:.2f} V")
    return sem_subir_desde


def descida_as_cegas(drone, pwm_hover, log=print):
    """Nivelado, sem corrigir posição, desce pela vz do Kalman (só IMU, por isso com tempo limitado) e corta."""
    log("!!! Posição não confiável. Descendo nivelado, sem corrigir posição.")
    fim = time.time() + min(max(drone.posicao[2], 0.1) / -D.velocidade + 1.0, D.tempo_max)
    while time.time() < fim and not drone.em_emergencia:
        fator = np.clip(1 + D.ganho * (D.velocidade - drone.velocidade[2]) / G, D.empuxo_min, D.empuxo_max)
        drone.comandar_atitude(0.0, 0.0, pwm_hover * fator)
        drone.manter_vivo()
        time.sleep(0.02)
    drone.desligar_motores()


def pousar(drone, pwm_hover, psi, log=print):
    log(f"Pousando em {C.voo.tempo_pouso:.0f} s ...")
    drone.pousar(C.voo.tempo_pouso, psi)
    fim = time.time() + C.voo.tempo_pouso + 0.5
    while time.time() < fim and not drone.em_emergencia:
        if drone.lighthouse_perdido:
            return descida_as_cegas(drone, pwm_hover, log)
        drone.manter_vivo()
        time.sleep(0.05)
    drone.desligar_motores()


def hover(drone, altura=C.voo.altura, tempo=C.voo.tempo_hover, testar_helices=True, log=print):
    if not 0.2 <= altura <= E.altura_max - 0.1:
        raise SystemExit(f"Altura {altura} m fora de 0,2–{E.altura_max - 0.1:.1f} m (config.toml).")
    log("\n== Pré-voo ==")
    if pre_voo(drone, testar_helices, log):
        raise SystemExit("Pré-voo reprovado. Nada foi ligado.")

    ponto, psi = drone.posicao, drone.atitude[2]
    estacoes_no_inicio, sem_subir, pwm_hover, parada = drone.estacoes, None, C.voo.pwm_hover_padrao, None
    ctrl_c = [0]

    def ao_ctrl_c(_s, _q):
        ctrl_c[0] += 1
        if ctrl_c[0] == 1:
            log("\n   Ctrl+C: pousando. (De novo = corta os motores.)")
        else:
            drone.parada_de_emergencia()
    signal.signal(signal.SIGINT, ao_ctrl_c)

    try:
        drone.manter_vivo()
        drone.armar(); time.sleep(0.5)
        log(f"\n== Decolando até {altura} m, hover de {tempo:.0f} s ==  (Ctrl+C pousa; duas vezes corta)")
        drone.decolar(altura, C.voo.tempo_decolagem, psi)
        fim = time.time() + C.voo.tempo_decolagem + tempo
        while time.time() < fim:
            sem_subir = _conferir(drone, ponto, estacoes_no_inicio, sem_subir, ctrl_c)
            drone.manter_vivo()
            if time.time() > fim - tempo:
                pwm_hover = drone.empuxo_de_hover()
            time.sleep(0.05)
        log(f"   empuxo de hover: {pwm_hover:.0f} PWM")
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p
    try:
        if drone.em_emergencia:
            pass
        elif parada and parada.cortar:
            drone.parada_de_emergencia()
        elif parada and parada.as_cegas:
            descida_as_cegas(drone, pwm_hover, log)
        else:
            pousar(drone, pwm_hover, psi, log)
        drone.armar(False)
        log("Motores desligados.")
    finally:
        signal.signal(signal.SIGINT, signal.default_int_handler)
