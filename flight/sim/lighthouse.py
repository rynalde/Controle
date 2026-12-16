"""Estações Lighthouse V2 simuladas: os ângulos de varredura dos 4 sensores do deck, a partir da pose verdadeira.

O firmware SITL (flight/sim/lighthouse.patch, aplicado por instalar()) recebe esses ângulos no lugar dos pulsos que o deck manda pela
UART e segue o caminho real dali em diante: calibração, geometria guardada na "flash" (eeprom.bin do cf2),
estimador de Kalman, estatísticas e a memória que o cflib lê e grava. Com o Lighthouse ligado, a pose
verdadeira (EXT_POSE) que o CrazySim manda ao Kalman é bloqueada: a posição vem só das estações.

Cada estação gira a ~50 Hz; numa volta, ela manda os dois ângulos LH2 (planos inclinados ±30°) de cada
sensor, a mesma conta de LighthouseBsVector.lh_v2_angle_1/2 da cflib. Calibração ideal (zero): o firmware a
"recebe pelo ar" na primeira volta de cada estação.
"""
import struct
from pathlib import Path

import numpy as np

SALA = Path(__file__).parent / "lighthouse_sala.yaml"   # as estações da sala simulada (a verdade)
SENSOR_LH_SIM = 7                    # tipo de pacote do patch do firmware (sensors_sitl.c)
CRTP_SIM = 0x90                      # porta de simulação, canal 0
PERIODO = 0.02                       # s, uma volta do rotor (~50 Hz)
CAMPO_HORIZONTAL = np.radians(75)    # metade do campo de visão da estação V2 (150° × 110°)
CAMPO_VERTICAL = np.radians(55)
T = np.pi / 6                        # inclinação dos planos de luz do LH2
# Sensores do deck no referencial do drone (iguais a LhDeck4SensorPositions e ao firmware)
SENSORES = np.array([[-0.015, 0.0075, 0.0], [-0.015, -0.0075, 0.0], [0.015, 0.0075, 0.0], [0.015, -0.0075, 0.0]])


class Estacoes:
    """As estações da sala. tapadas: conjunto de estações (0-index) cuja luz não chega ao drone."""

    def __init__(self, arquivo=SALA, ruido=5e-5, semente=None):
        from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
        geos, _, _ = LighthouseConfigFileManager.read(str(arquivo))
        self.ids = sorted(geos)
        self.origens = {bs: np.array(geos[bs].origin) for bs in self.ids}
        self.rotacoes = {bs: np.array(geos[bs].rotation_matrix) for bs in self.ids}
        self.ruido = ruido                       # rad, desvio do ruído dos ângulos
        self.rng = np.random.default_rng(semente)
        self.tapadas = set()

    def angulos(self, bs, posicao, rotacao):
        """Os dois ângulos LH2 de cada sensor (4 × 2), ou None se a estação não vê os 4 sensores."""
        if bs in self.tapadas:
            return None
        mundo = posicao + SENSORES @ rotacao.T
        v = (mundo - self.origens[bs]) @ self.rotacoes[bs]          # no referencial da estação (x para a frente)
        if np.any(v[:, 0] <= 0):
            return None
        h, vert = np.arctan2(v[:, 1], v[:, 0]), np.arctan2(v[:, 2], v[:, 0])
        if np.any(np.abs(h) > CAMPO_HORIZONTAL) or np.any(np.abs(vert) > CAMPO_VERTICAL):
            return None
        q = np.tan(vert) / np.sqrt(1 + np.tan(h) ** 2)
        a = np.stack([h + np.arcsin(q * np.tan(-T)), h + np.arcsin(q * np.tan(T))], axis=1)
        return a + self.rng.normal(0.0, self.ruido, a.shape)

    def pacotes(self, bs, posicao, rotacao):
        """Os pacotes de uma volta da estação bs: sensores 0-1 e 2-3, cada um com os dois ângulos."""
        a = self.angulos(bs, posicao, rotacao)
        if a is None:
            return []
        return [struct.pack("<BBBB4f", CRTP_SIM, SENSOR_LH_SIM, bs, metade, *a[2 * metade:2 * metade + 2].ravel())
                for metade in (0, 1)]


class SocketSemPose:
    """O socket de um agente do CrazySim que não deixa passar a pose verdadeira (CRTP EXT_POSE) ao firmware."""
    EXT_POSE = bytes([0x65, 0x08])

    def __init__(self, sock):
        self._sock = sock

    def sendto(self, dados, endereco):
        if dados[:2] == self.EXT_POSE:
            return len(dados)
        return self._sock.sendto(dados, endereco)

    def __getattr__(self, nome):
        return getattr(self._sock, nome)
