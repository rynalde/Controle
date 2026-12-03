"""Ligação com um Crazyflie pelo cflib: registros a 100 Hz, estado, comandos básicos.

Só fala com o drone; não decide nada (decidir é de checagens/ e seguranca/).
O mesmo código serve ao drone real (radio://) e ao CrazySim (udp://): o que o firmware tem
(deck Lighthouse, testes de saúde) é lido do próprio firmware, em Capacidades.
"""
import threading
import time
from dataclasses import dataclass

import numpy as np

from simulador.malha_externa import atitude_do_firmware

from . import config
from .config import LIMITES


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


@dataclass
class Capacidades:
    """O que este firmware oferece. No CrazySim não há Lighthouse nem testes de saúde."""
    lighthouse: bool      # deck Lighthouse e seus registros
    saude: bool           # health.startPropTest / startBatTest (teste de hélices e de bateria)

    @property
    def descricao(self):
        return ", ".join(f"{nome} {'sim' if tem else 'não'}" for nome, tem in
                         [("Lighthouse", self.lighthouse), ("teste de saúde", self.saude)])


# Cada bloco cabe num pacote de rádio (≤ 26 bytes). Variáveis que o firmware não tem ficam de fora.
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

PM_CARREGANDO, PM_CARREGADO, PM_BATERIA_FRACA = 1, 2, 3
SUPERVISOR_TOMBADO, SUPERVISOR_TRAVADO = 1 << 5, 1 << 6


def _tem(toc, nome):
    grupo, variavel = nome.split(".")
    return grupo in toc.toc and variavel in toc.toc[grupo]


class Drone:
    def __init__(self, drone=None, log=print, tentativas=None):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

        cflib.crtp.init_drivers()
        self.uri, self.log = config.uri(drone), log
        self.simulado = self.uri.startswith("udp://")
        cache = config.REGISTROS / "cflib_cache"
        cache.mkdir(parents=True, exist_ok=True)
        tentativas = tentativas or (5 if self.simulado else 1)   # o SITL às vezes não responde logo ao ligar
        log(f"Conectando a {self.uri} ...")
        for tentativa in range(1, tentativas + 1):
            self._scf = SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache=str(cache)))
            try:
                self._scf.open_link()
                break
            except Exception as e:
                if tentativa < tentativas:
                    time.sleep(1.0)
                    continue
                if "Resource busy" in str(e):
                    raise SystemExit("O Crazyradio está em uso por outro programa: feche o app de calibração "
                                     "('python -m estagio web', Ctrl+C), o cfclient ou outro script.") from e
                raise SystemExit(f"{self.uri} não respondeu ({str(e).splitlines()[0]}). O drone está ligado? "
                                 "O cfclient está fechado?") from e
        self._scf.wait_for_params()
        self.cf = self._scf.cf
        self.capacidades = Capacidades(
            lighthouse=_tem(self.cf.log.toc, "lighthouse.bsActive")
            and str(self.cf.param.get_value("deck.bcLighthouse4")) == "1",
            saude=_tem(self.cf.param.toc, "health.startPropTest"))

        self.dados = {}
        self.instante_ultimo_dado = 0.0
        self.instante_lighthouse_ok = time.time()
        self.estimador_saltou = False
        self.em_emergencia = False
        self._posicao_anterior = None
        self._empuxos = []
        self._iniciar_registros()

    # ------------------------------------------------------------------ registros
    def _iniciar_registros(self):
        from cflib.crazyflie.log import LogConfig
        self._blocos, esperadas = [], 0
        for nome, periodo_ms, variaveis in REGISTROS:
            bloco = LogConfig(name=nome, period_in_ms=periodo_ms)
            for variavel, tipo in variaveis:
                if _tem(self.cf.log.toc, variavel):
                    bloco.add_variable(variavel, tipo)
                    esperadas += 1
            self.cf.log.add_config(bloco)
            bloco.data_received_cb.add_callback(self._chegou)
            bloco.start()
            self._blocos.append(bloco)
        inicio = time.time()
        while len(self.dados) < esperadas:
            if time.time() - inicio > 5:
                raise RuntimeError("O drone não mandou os registros em 5 s.")
            time.sleep(0.05)

    def _chegou(self, _timestamp, dados, _bloco):
        agora = time.time()
        self.dados.update(dados)
        self.instante_ultimo_dado = agora
        if "stateEstimate.x" in dados:
            p = np.array([dados["stateEstimate.x"], dados["stateEstimate.y"], dados["stateEstimate.z"]])
            if (self._posicao_anterior is not None
                    and np.linalg.norm(p - self._posicao_anterior) > LIMITES.lighthouse.salto_max):
                self.estimador_saltou = True
            self._posicao_anterior = p
        if "stabilizer.thrust" in dados:
            if dados.get("lighthouse.bsActive"):
                self.instante_lighthouse_ok = agora
            self._empuxos = (self._empuxos + [dados["stabilizer.thrust"]])[-200:]

    # ------------------------------------------------------------------ leitura
    def estado(self):
        d = self.dados
        phi, theta, psi = atitude_do_firmware(d["stateEstimate.roll"], d["stateEstimate.pitch"], d["stateEstimate.yaw"])
        return Estado(
            posicao=np.array([d["stateEstimate.x"], d["stateEstimate.y"], d["stateEstimate.z"]]),
            velocidade=np.array([d["stateEstimate.vx"], d["stateEstimate.vy"], d["stateEstimate.vz"]]),
            phi=phi, theta=theta, psi=psi)

    @property
    def bateria(self):
        return self.dados["pm.vbat"]

    @property
    def no_usb(self):
        return int(self.dados["pm.state"]) in (PM_CARREGANDO, PM_CARREGADO)

    @property
    def bateria_fraca(self):
        return int(self.dados["pm.state"]) == PM_BATERIA_FRACA

    @property
    def empuxo(self):
        return self.dados["stabilizer.thrust"]

    @property
    def estacoes_ativas(self):
        return bin(int(self.dados.get("lighthouse.bsActive", 0))).count("1")

    @property
    def taxas_estacoes(self):
        """Medições/s de cada estação que o estimador usa (o firmware só registra as estações 1 e 2)."""
        return [self.dados.get("lighthouse.estBs0Rt", 0.0), self.dados.get("lighthouse.estBs1Rt", 0.0)]

    @property
    def lighthouse_perdido(self):
        """Posição não confiável: nenhuma estação há algum tempo, ou o estimador saltou."""
        sem_estacao = (self.capacidades.lighthouse
                       and time.time() - self.instante_lighthouse_ok > LIMITES.lighthouse.perdido_apos)
        return sem_estacao or self.estimador_saltou

    @property
    def radio_mudo(self):
        return time.time() - self.instante_ultimo_dado > LIMITES.envelope.radio_silencio_max

    @property
    def supervisor_travado(self):
        info = int(self.dados["supervisor.info"])
        return bool(info & (SUPERVISOR_TOMBADO | SUPERVISOR_TRAVADO))

    def empuxo_de_hover(self):
        """Empuxo médio (PWM) do último 1 s."""
        amostras = [v for v in self._empuxos[-100:] if v > 1000]
        return float(np.mean(amostras)) if len(amostras) > 20 else LIMITES.missao.pwm_hover_padrao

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

    # ------------------------------------------------------------------ comandos
    def configurar(self):
        """Kalman, PID do firmware e high-level commander (como no crazyflie_hw.yaml do Crazyswarm2)."""
        self.cf.param.set_value("stabilizer.estimator", "2")
        self.cf.param.set_value("stabilizer.controller", "1")
        self.cf.param.set_value("commander.enHighLevel", "1")

    def reiniciar_estimador(self):
        """Reinicia o Kalman e espera a variância da posição estabilizar (como cflib.utils.reset_estimator)."""
        self.cf.param.set_value("kalman.resetEstimation", "1"); time.sleep(0.1)
        self.cf.param.set_value("kalman.resetEstimation", "0")
        historico, inicio = [], time.time()
        while time.time() - inicio < LIMITES.pre_voo.kalman_espera_max:
            time.sleep(0.1)
            d = self.dados
            historico = (historico + [[d["kalman.varPX"], d["kalman.varPY"], d["kalman.varPZ"]]])[-10:]
            if len(historico) == 10 and np.all(np.ptp(historico, axis=0) < LIMITES.pre_voo.kalman_variacao_max):
                self.estimador_saltou, self._posicao_anterior = False, None
                return True
        return False

    @property
    def alto_nivel(self):
        return self.cf.high_level_commander

    def armar(self, armado=True):
        """Também destrava o empuxo do setpoint de atitude: o firmware (crtp_commander_rpyt.c) ignora o empuxo
        até receber um setpoint com empuxo 0; sem isso, o LQR assume com os motores parados."""
        if armado:
            self.comandar_atitude(0.0, 0.0, 0)
            self.cf.commander.send_notify_setpoint_stop()     # devolve o comando ao high-level commander
        self.cf.supervisor.send_arming_request(armado)

    def manter_vivo(self):
        """Sem keepalive por 1 s, o firmware corta os motores."""
        self.cf.supervisor.send_emergency_stop_watchdog()

    def comandar_atitude(self, phi, theta, pwm):
        """O pitch do setpoint NÃO tem o sinal trocado (só o do log tem)."""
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
