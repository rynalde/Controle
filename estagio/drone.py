"""Ligação com o Crazyflie (rádio ou CrazySim): registros a 100 Hz e comandos básicos. Não decide nada."""
import time

import numpy as np

from simulador.malha_externa import atitude_do_firmware

from . import config
from .config import C

# Cada bloco cabe num pacote de rádio. Variáveis que o firmware não tem (deck Lighthouse ausente) ficam de fora.
REGISTROS = [
    (10, ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
          "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"]),
    (10, ["stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw", "stabilizer.thrust",
          "lighthouse.bsActive:uint16_t", "supervisor.info:uint16_t"]),
    (100, ["pm.vbat", "pm.state:int8_t", "kalman.varPX", "kalman.varPY", "kalman.varPZ",
           "lighthouse.estBs0Rt", "lighthouse.estBs1Rt"]),
]
PM_CARREGANDO, PM_CARREGADO, PM_BATERIA_FRACA = 1, 2, 3
SUPERVISOR_TOMBADO, SUPERVISOR_TRAVADO = 1 << 5, 1 << 6


def _existe(toc, nome):
    grupo, variavel = nome.split(".")
    return variavel in toc.toc.get(grupo, {})


class Drone:
    def __init__(self, drone=None, log=print):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

        cflib.crtp.init_drivers()
        self.uri, self.log = config.uri(drone), log
        self.simulado = self.uri.startswith("udp://")
        cache = config.REGISTROS / "cflib_cache"
        cache.mkdir(parents=True, exist_ok=True)
        log(f"Conectando a {self.uri} ...")
        for tentativa in range(5 if self.simulado else 1):      # o CrazySim às vezes demora a responder
            self._scf = SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache=str(cache)))
            try:
                self._scf.open_link()
                break
            except Exception as e:
                if self.simulado and tentativa < 4:
                    time.sleep(1.0)
                    continue
                raise SystemExit(f"{self.uri} não respondeu ({str(e).splitlines()[0]}). O drone está ligado? "
                                 "O cfclient e outros scripts estão fechados?") from e
        self._scf.wait_for_params()
        self.cf = self._scf.cf
        self.tem_lighthouse = (_existe(self.cf.log.toc, "lighthouse.bsActive")
                               and str(self.cf.param.get_value("deck.bcLighthouse4")) == "1")
        self.tem_teste_helices = _existe(self.cf.param.toc, "health.startPropTest")

        self.sim = None                   # o Simulador do CrazySim, quando é ele (põe o drone nos pontos)
        self.dados, self.em_emergencia = {}, False
        self.instante_ultimo_dado = self.instante_lighthouse_ok = time.time()
        self.estimador_saltou, self._anterior, self._empuxos = False, None, []
        self._iniciar_registros()

    # ------------------------------------------------------------------ registros
    def _iniciar_registros(self):
        from cflib.crazyflie.log import LogConfig
        self._blocos, esperadas = [], 0
        for periodo, variaveis in REGISTROS:
            bloco = LogConfig(name=f"estagio{len(self._blocos)}", period_in_ms=periodo)
            for v in variaveis:
                nome, _, tipo = v.partition(":")
                if _existe(self.cf.log.toc, nome):
                    bloco.add_variable(nome, tipo or "float")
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

    def _chegou(self, _t, dados, _bloco):
        agora = time.time()
        self.dados.update(dados)
        self.instante_ultimo_dado = agora
        if "stateEstimate.x" in dados:
            p = self.posicao
            if self._anterior is not None and np.linalg.norm(p - self._anterior) > C.lighthouse.salto_max:
                self.estimador_saltou = True
            self._anterior = p
        if "stabilizer.thrust" in dados:
            if dados.get("lighthouse.bsActive"):
                self.instante_lighthouse_ok = agora
            self._empuxos = (self._empuxos + [dados["stabilizer.thrust"]])[-100:]

    # ------------------------------------------------------------------ leitura
    @property
    def posicao(self):
        d = self.dados
        return np.array([d["stateEstimate.x"], d["stateEstimate.y"], d["stateEstimate.z"]])

    @property
    def velocidade(self):
        d = self.dados
        return np.array([d["stateEstimate.vx"], d["stateEstimate.vy"], d["stateEstimate.vz"]])

    @property
    def atitude(self):
        """(φ, θ, ψ) em rad, θ > 0 = nariz para baixo (o log do firmware traz o pitch com o sinal trocado)."""
        d = self.dados
        return atitude_do_firmware(d["stateEstimate.roll"], d["stateEstimate.pitch"], d["stateEstimate.yaw"])

    @property
    def inclinacao(self):
        phi, theta, _ = self.atitude
        return max(abs(phi), abs(theta))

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
    def estacoes(self):
        """Quantas estações o drone vê agora."""
        return bin(int(self.dados.get("lighthouse.bsActive", 0))).count("1")

    @property
    def taxas_estacoes(self):
        """Medições/s que o estimador usa das estações 1 e 2."""
        return [self.dados.get("lighthouse.estBs0Rt", 0.0), self.dados.get("lighthouse.estBs1Rt", 0.0)]

    @property
    def lighthouse_perdido(self):
        sem_estacao = self.tem_lighthouse and time.time() - self.instante_lighthouse_ok > C.lighthouse.perdido_apos
        return sem_estacao or self.estimador_saltou

    @property
    def radio_mudo(self):
        return time.time() - self.instante_ultimo_dado > C.envelope.radio_silencio_max

    @property
    def supervisor_travado(self):
        return bool(int(self.dados["supervisor.info"]) & (SUPERVISOR_TOMBADO | SUPERVISOR_TRAVADO))

    def empuxo_de_hover(self):
        """Empuxo médio (PWM) do último 1 s de voo."""
        amostras = [v for v in self._empuxos if v > 1000]
        return float(np.mean(amostras)) if len(amostras) > 20 else C.voo.pwm_hover_padrao

    # ------------------------------------------------------------------ comandos
    def configurar(self):
        """Kalman, PID do firmware e high-level commander."""
        self.cf.param.set_value("stabilizer.estimator", "2")
        self.cf.param.set_value("stabilizer.controller", "1")
        self.cf.param.set_value("commander.enHighLevel", "1")

    def reiniciar_estimador(self):
        """Reinicia o Kalman e espera a variância da posição estabilizar. False se não convergir."""
        self.cf.param.set_value("kalman.resetEstimation", "1"); time.sleep(0.1)
        self.cf.param.set_value("kalman.resetEstimation", "0")
        historico, fim = [], time.time() + C.pre_voo.kalman_espera_max
        while time.time() < fim:
            time.sleep(0.1)
            d = self.dados
            historico = (historico + [[d["kalman.varPX"], d["kalman.varPY"], d["kalman.varPZ"]]])[-10:]
            if len(historico) == 10 and np.all(np.ptp(historico, axis=0) < C.pre_voo.kalman_variacao_max):
                self.estimador_saltou, self._anterior = False, None
                return True
        return False

    def armar(self, armado=True):
        """Ao armar, manda também um setpoint de empuxo 0: o firmware (crtp_commander_rpyt.c) ignora o empuxo
        dos setpoints de atitude até receber um, e a descida às cegas depende deles."""
        if armado:
            self.comandar_atitude(0.0, 0.0, 0)
            self.cf.commander.send_notify_setpoint_stop()
        self.cf.supervisor.send_arming_request(armado)

    def manter_vivo(self):
        """Watchdog do supervisor: sem isto por 1 s, o firmware corta os motores."""
        self.cf.supervisor.send_emergency_stop_watchdog()

    def decolar(self, altura, tempo, yaw):
        self.cf.high_level_commander.takeoff(altura, tempo, yaw=yaw)

    def pousar(self, tempo, yaw):
        self.cf.commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.land(0.0, tempo, yaw=yaw)

    def comandar_atitude(self, phi, theta, pwm):
        self.cf.commander.send_setpoint(float(np.degrees(phi)), float(np.degrees(theta)), 0.0, int(pwm))

    def desligar_motores(self):
        for _ in range(10):
            self.comandar_atitude(0.0, 0.0, 0); time.sleep(0.02)
        self.cf.commander.send_stop_setpoint()
        self.cf.high_level_commander.stop()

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
