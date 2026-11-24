"""Conexão com o Crazyflie: registros a 100 Hz e comandos básicos."""
import threading
import time
from dataclasses import dataclass

import numpy as np

from . import config


@dataclass
class Estado:
    """Estimativa do Kalman nas convenções do projeto (θ > 0 = nariz para baixo)."""
    posicao: np.ndarray
    velocidade: np.ndarray
    phi: float
    theta: float
    psi: float

    @property
    def inclinacao(self):
        return max(abs(self.phi), abs(self.theta))


# Cada bloco cabe num pacote de rádio (≤ 26 bytes).
REGISTROS = [
    ("posicao_velocidade", 10, [("stateEstimate.x", "float"), ("stateEstimate.y", "float"),
                                ("stateEstimate.z", "float"), ("stateEstimate.vx", "float"),
                                ("stateEstimate.vy", "float"), ("stateEstimate.vz", "float")]),
    ("atitude_e_status", 10, [("stateEstimate.roll", "float"), ("stateEstimate.pitch", "float"),
                              ("stateEstimate.yaw", "float"), ("stabilizer.thrust", "float"),
                              ("lighthouse.bsActive", "uint16_t"), ("supervisor.info", "uint16_t")]),
    ("lentos", 100, [("pm.vbat", "float"), ("pm.state", "int8_t"), ("kalman.varPX", "float"),
                     ("kalman.varPY", "float"), ("kalman.varPZ", "float"),
                     ("lighthouse.estBs0Rt", "float"), ("lighthouse.estBs1Rt", "float")]),
]


def _contar_bits(n):
    return bin(int(n)).count("1")


class Drone:
    def __init__(self, uri=None, log=print):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

        cflib.crtp.init_drivers()
        uri = config.DRONES.get(uri or config.DRONE_PADRAO, uri)
        self.log, self.uri = log, uri
        cache = config.PASTA_REGISTROS / "cflib_cache"
        cache.mkdir(parents=True, exist_ok=True)
        log(f"Conectando a {uri} ...")
        self._scf = SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(cache)))
        try:
            self._scf.open_link()
        except Exception as e:
            if "Resource busy" in str(e):
                raise SystemExit("O Crazyradio está em uso por outro programa: feche o app de calibração "
                                 "('python -m voo web', Ctrl+C), o cfclient ou outro script e tente de novo.") from e
            raise SystemExit(f"{uri} não respondeu ({str(e).splitlines()[0]}). O drone está ligado? "
                             "O cfclient está fechado?") from e
        self._scf.wait_for_params()
        self.cf = self._scf.cf

        self.dados = {}
        self.instante_ultimo_dado = 0.0
        self.instante_lighthouse_ok = time.time()
        self.estimador_saltou = False
        self.em_emergencia = False
        self._posicao_anterior = None
        self._empuxos = []
        self._iniciar_registros()

    def _iniciar_registros(self):
        from cflib.crazyflie.log import LogConfig
        self._blocos = []
        for nome, periodo_ms, variaveis in REGISTROS:
            bloco = LogConfig(name=nome, period_in_ms=periodo_ms)
            for variavel, tipo in variaveis:
                bloco.add_variable(variavel, tipo)
            self.cf.log.add_config(bloco)
            bloco.data_received_cb.add_callback(self._chegou)
            bloco.start()
            self._blocos.append(bloco)
        total = sum(len(v) for _, _, v in REGISTROS)
        inicio = time.time()
        while len(self.dados) < total:
            if time.time() - inicio > 5:
                raise RuntimeError("O drone não mandou os registros em 5 s.")
            time.sleep(0.05)

    def _chegou(self, _timestamp, dados, _bloco):
        agora = time.time()
        self.dados.update(dados)
        self.instante_ultimo_dado = agora
        if "stateEstimate.x" in dados:
            p = np.array([dados["stateEstimate.x"], dados["stateEstimate.y"], dados["stateEstimate.z"]])
            if self._posicao_anterior is not None and np.linalg.norm(p - self._posicao_anterior) > config.SALTO_MAX:
                self.estimador_saltou = True
            self._posicao_anterior = p
        if "lighthouse.bsActive" in dados:
            if dados["lighthouse.bsActive"]:
                self.instante_lighthouse_ok = agora
            self._empuxos = (self._empuxos + [dados["stabilizer.thrust"]])[-200:]

    def estado(self):
        d = self.dados
        return Estado(
            posicao=np.array([d["stateEstimate.x"], d["stateEstimate.y"], d["stateEstimate.z"]]),
            velocidade=np.array([d["stateEstimate.vx"], d["stateEstimate.vy"], d["stateEstimate.vz"]]),
            phi=np.radians(d["stateEstimate.roll"]),
            theta=-np.radians(d["stateEstimate.pitch"]),   # o log do firmware troca o sinal do pitch
            psi=np.radians(d["stateEstimate.yaw"]),
        )

    @property
    def bateria(self):
        return self.dados["pm.vbat"]

    @property
    def no_usb(self):
        return int(self.dados["pm.state"]) in (1, 2)          # carregando ou carregado

    @property
    def bateria_fraca(self):
        return int(self.dados["pm.state"]) == 3

    @property
    def estacoes_ativas(self):
        return _contar_bits(self.dados.get("lighthouse.bsActive", 0))

    @property
    def taxas_estacoes(self):
        """Medições/s de cada estação que o estimador está usando (o firmware só registra as estações 1 e 2)."""
        return [self.dados["lighthouse.estBs0Rt"], self.dados["lighthouse.estBs1Rt"]]

    @property
    def lighthouse_perdido(self):
        return time.time() - self.instante_lighthouse_ok > config.LIGHTHOUSE_PERDIDO_APOS or self.estimador_saltou

    @property
    def radio_mudo(self):
        return time.time() - self.instante_ultimo_dado > config.RADIO_SILENCIO_MAX

    @property
    def supervisor_travado(self):
        info = int(self.dados["supervisor.info"])
        return bool(info & (1 << 5) or info & (1 << 6))     # bit 5 tombado, bit 6 travado

    def empuxo_de_hover(self):
        """Empuxo médio (PWM) do último 1 s."""
        amostras = [v for v in self._empuxos[-100:] if v > 1000]
        return float(np.mean(amostras)) if len(amostras) > 20 else config.PWM_HOVER_PADRAO

    def ler_mapa(self):
        """(geometrias, calibrações) válidas guardadas no drone, por estação."""
        from cflib.crazyflie.mem import LighthouseMemHelper
        ajudante, lido = LighthouseMemHelper(self.cf), []
        for ler in (ajudante.read_all_geos, ajudante.read_all_calibs):
            pronto, dados = threading.Event(), {}
            ler(lambda d: (dados.update(d), pronto.set()))
            if not pronto.wait(10):
                raise RuntimeError("O drone não devolveu o mapa do Lighthouse em 10 s.")
            lido.append({k: v for k, v in dados.items() if v.valid})
        return tuple(lido)

    def configurar(self):
        self.cf.param.set_value("stabilizer.estimator", "2")
        self.cf.param.set_value("stabilizer.controller", "1")
        self.cf.param.set_value("commander.enHighLevel", "1")

    def tem_deck_lighthouse(self):
        return str(self.cf.param.get_value("deck.bcLighthouse4")) == "1"

    def reiniciar_estimador(self):
        """Como cflib.utils.reset_estimator."""
        self.cf.param.set_value("kalman.resetEstimation", "1"); time.sleep(0.1)
        self.cf.param.set_value("kalman.resetEstimation", "0")
        historico, inicio = [], time.time()
        while time.time() - inicio < config.KALMAN_ESPERA_MAX:
            time.sleep(0.1)
            d = self.dados
            historico = (historico + [[d["kalman.varPX"], d["kalman.varPY"], d["kalman.varPZ"]]])[-10:]
            if len(historico) == 10 and np.all(np.ptp(historico, axis=0) < config.KALMAN_VARIACAO_MAX):
                self.estimador_saltou, self._posicao_anterior = False, None
                return True
        return False

    @property
    def alto_nivel(self):
        return self.cf.high_level_commander

    def armar(self, armado=True):
        self.cf.supervisor.send_arming_request(armado)

    def manter_vivo(self):
        """Sem keepalive por 1 s, o firmware corta os motores."""
        self.cf.supervisor.send_emergency_stop_watchdog()

    def comandar_atitude(self, phi, theta, pwm):
        self.cf.commander.send_setpoint(float(np.degrees(phi)), float(np.degrees(theta)), 0.0, int(pwm))

    def devolver_ao_alto_nivel(self):
        self.cf.commander.send_notify_setpoint_stop()

    def desligar_motores(self):
        for _ in range(10):
            self.comandar_atitude(0.0, 0.0, 0); time.sleep(0.02)
        self.cf.commander.send_stop_setpoint()
        self.cf.commander.send_notify_setpoint_stop()

    def parada_de_emergencia(self):
        self.em_emergencia = True
        for _ in range(3):
            self.cf.supervisor.send_emergency_stop(); time.sleep(0.01)
        self.log("!!! PARADA DE EMERGÊNCIA: motores cortados. Reinicie o drone antes de voar de novo.")

    def fechar(self):
        for bloco in self._blocos:
            try:
                bloco.stop()
            except Exception:
                pass
        self._scf.close_link()
