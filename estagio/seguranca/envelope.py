"""O envelope de voo (config/limites.toml [envelope]) e o Ctrl+C.

| Situação                                                              | Parada                  |
|-----------------------------------------------------------------------|-------------------------|
| Ctrl+C, inclinação, desvio, altura, estação perdida, bateria, rádio   | pouso normal            |
| nenhuma estação vista, salto na posição, z impossível                 | descida às cegas        |
| motores perto do máximo e o drone não sai do chão                     | corta os motores        |
| Ctrl+C duas vezes                                                     | corta os motores na hora|
"""
import signal
import time

import numpy as np

from ..config import LIMITES

E = LIMITES.envelope


class Parar(Exception):
    """Fim de voo. lighthouse_perdido: posição não confiável, desce às cegas. cortar_motores: corta na hora."""

    def __init__(self, motivo, lighthouse_perdido=False, cortar_motores=False):
        super().__init__(motivo)
        self.lighthouse_perdido, self.cortar_motores = lighthouse_perdido, cortar_motores


class Vigia:
    """Confere o envelope. 1º Ctrl+C pousa; 2º corta os motores."""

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
            raise Parar(f"sem dados do rádio há {E.radio_silencio_max} s")
        if d.lighthouse_perdido:
            raise Parar("Lighthouse perdido", lighthouse_perdido=True)
        if d.estacoes_ativas < self.estacoes_no_inicio:
            raise Parar(f"só {d.estacoes_ativas} de {self.estacoes_no_inicio} estações ativas")
        e = d.estado()
        if e.posicao[2] < E.z_impossivel:
            raise Parar(f"posição impossível (z = {e.posicao[2]:.2f} m)", lighthouse_perdido=True)
        self._conferir_empuxo(e)
        if e.inclinacao > np.radians(E.inclinacao_max):
            raise Parar(f"inclinação de {np.degrees(e.inclinacao):.0f}°")
        desvio = np.linalg.norm(e.posicao[:2] - self.ponto[:2])
        if desvio > E.desvio_horizontal_max:
            raise Parar(f"desvio horizontal de {desvio * 100:.0f} cm")
        if lqr_no_comando and not E.altura_min <= e.posicao[2] <= E.altura_max:
            raise Parar(f"altura de {e.posicao[2]:.2f} m")
        if d.bateria < E.bateria_min or d.bateria_fraca:
            raise Parar(f"bateria em {d.bateria:.2f} V")

    def _conferir_empuxo(self, e):
        """Motores perto do máximo e o drone ainda no chão: hélice, motor ou bateria."""
        if self.drone.empuxo > E.empuxo_sem_subir and e.posicao[2] - self.ponto_chao[2] < 0.05:
            self._sem_subir_desde = self._sem_subir_desde or time.time()
            if time.time() - self._sem_subir_desde > E.tempo_sem_subir:
                raise Parar("motores quase no máximo e o drone não sobe: hélice, motor ou bateria",
                            cortar_motores=True)
        else:
            self._sem_subir_desde = None

    def esperar(self, segundos, lqr_no_comando=False):
        """Espera conferindo o envelope e mantendo o watchdog do supervisor."""
        fim = time.time() + segundos
        while time.time() < fim:
            self.conferir(lqr_no_comando)
            self.drone.manter_vivo()
            time.sleep(0.05)
