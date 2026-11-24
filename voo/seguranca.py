"""Envelope de voo, Ctrl+C, pouso e descida sem Lighthouse."""
import signal
import time

import numpy as np

from . import config
from .controlador import G


class Parar(Exception):
    """Fim de voo. lighthouse_perdido: posição não confiável, desce às cegas. cortar_motores: corta na hora."""

    def __init__(self, motivo, lighthouse_perdido=False, cortar_motores=False):
        super().__init__(motivo)
        self.lighthouse_perdido, self.cortar_motores = lighthouse_perdido, cortar_motores


class Vigia:
    """1º Ctrl+C pousa; 2º corta os motores."""

    def __init__(self, drone, ponto_decolagem, ponto_chao, log=print):
        self.drone, self.log = drone, log
        self.ponto = np.asarray(ponto_decolagem, float)
        self.ponto_chao = np.asarray(ponto_chao, float)
        self.estacoes_no_inicio = drone.estacoes_ativas
        self.ctrl_c = 0
        self._sem_subir_desde = None
        signal.signal(signal.SIGINT, self._ctrl_c)

    def _ctrl_c(self, _sinal, _quadro):
        self.ctrl_c += 1
        if self.ctrl_c == 1:
            self.log("\n   Ctrl+C: pousando. (De novo = corta os motores.)")
        else:
            self.drone.parada_de_emergencia()

    def soltar(self):
        signal.signal(signal.SIGINT, signal.default_int_handler)

    def conferir(self, lqr_no_comando=False):
        d = self.drone
        if d.em_emergencia:
            raise Parar("parada de emergência")
        if self.ctrl_c:
            raise Parar("Ctrl+C")
        if d.radio_mudo:
            raise Parar(f"sem dados do rádio há {config.RADIO_SILENCIO_MAX} s")
        if d.lighthouse_perdido:
            raise Parar("Lighthouse perdido", lighthouse_perdido=True)
        if d.estacoes_ativas < self.estacoes_no_inicio:
            raise Parar(f"só {d.estacoes_ativas} de {self.estacoes_no_inicio} estações ativas")
        e = d.estado()
        if e.posicao[2] < -0.15:
            raise Parar(f"posição impossível (z = {e.posicao[2]:.2f} m)", lighthouse_perdido=True)
        if d.dados["stabilizer.thrust"] > config.EMPUXO_SEM_SUBIR and e.posicao[2] - self.ponto_chao[2] < 0.05:
            self._sem_subir_desde = self._sem_subir_desde or time.time()
            if time.time() - self._sem_subir_desde > 0.5:
                raise Parar("motores quase no máximo e o drone não sobe: hélice, motor ou bateria",
                            cortar_motores=True)
        else:
            self._sem_subir_desde = None
        if e.inclinacao > np.radians(config.INCLINACAO_MAX_MEDIDA):
            raise Parar(f"inclinação de {np.degrees(e.inclinacao):.0f}°")
        desvio = np.linalg.norm(e.posicao[:2] - self.ponto[:2])
        if desvio > config.DESVIO_HORIZONTAL_MAX:
            raise Parar(f"desvio horizontal de {desvio * 100:.0f} cm")
        if lqr_no_comando and not config.ALTURA_MIN <= e.posicao[2] <= config.ALTURA_MAX:
            raise Parar(f"altura de {e.posicao[2]:.2f} m")
        if d.bateria < config.BATERIA_MIN_VOO or d.bateria_fraca:
            raise Parar(f"bateria em {d.bateria:.2f} V")

    def esperar(self, segundos, lqr_no_comando=False):
        fim = time.time() + segundos
        while time.time() < fim:
            self.conferir(lqr_no_comando)
            self.drone.manter_vivo()
            time.sleep(0.05)


def descida_as_cegas(drone, pwm_hover, log=print):
    """Nivelado, sem corrigir posição, desce pela vz do Kalman (só IMU, por isso com tempo
    limitado) e corta os motores. O empuxo não passa do de hover para o drone não pular no chão."""
    log(f"!!! Posição não confiável ({drone.estacoes_ativas} estações ativas). Descendo nivelado, sem corrigir posição.")
    altura = max(drone.estado().posicao[2], 0.1)
    fim = time.time() + min(altura / -config.DESCIDA_VELOCIDADE + 1.0, config.DESCIDA_TEMPO_MAX)
    while time.time() < fim and not drone.em_emergencia:
        vz = drone.estado().velocidade[2]
        fator = 1 + config.DESCIDA_GANHO * (config.DESCIDA_VELOCIDADE - vz) / G
        fator = np.clip(fator, config.DESCIDA_EMPUXO_MIN, config.DESCIDA_EMPUXO_MAX)
        drone.comandar_atitude(0.0, 0.0, pwm_hover * fator)
        drone.manter_vivo()
        time.sleep(1 / config.FREQUENCIA_CONTROLE)
    drone.desligar_motores()
    log("Motores desligados.")


def pousar(drone, vigia, pwm_hover, psi, log=print):
    """Pouso pelo high-level; troca para a descida às cegas se o Lighthouse cair."""
    drone.devolver_ao_alto_nivel()
    log(f"Pousando em {config.TEMPO_POUSO:.0f} s (high-level commander) ...")
    drone.alto_nivel.land(0.0, config.TEMPO_POUSO, yaw=psi)
    fim = time.time() + config.TEMPO_POUSO + 0.5
    while time.time() < fim and not drone.em_emergencia:
        if drone.lighthouse_perdido:
            descida_as_cegas(drone, pwm_hover, log)
            return
        drone.manter_vivo()
        time.sleep(0.05)
    drone.alto_nivel.stop()
