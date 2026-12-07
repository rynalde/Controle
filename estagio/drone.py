"""Ligação com o Crazyflie (rádio ou CrazySim): registros a 100 Hz e comandos básicos. Não decide nada."""
import threading
import time

import numpy as np

from simulador.malha_externa import atitude_do_firmware

from . import config
from .config import C

# Cada bloco cabe num pacote de rádio (≤ 26 bytes). Variáveis ausentes no firmware (sem deck) ficam de fora.
REGISTROS = [
    (10, ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
          "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"]),
    (10, ["stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw", "stabilizer.thrust",
          "lighthouse.bsActive:uint16_t", "supervisor.info:uint16_t",
          "lighthouse.status:uint8_t", "lighthouse.comSync:uint8_t"]),
    (10, ["motor.m1:uint16_t", "motor.m2:uint16_t", "motor.m3:uint16_t", "motor.m4:uint16_t"]),
    (100, ["pm.vbat", "pm.state:int8_t", "kalman.varPX", "kalman.varPY", "kalman.varPZ",
           "lighthouse.estBs0Rt", "lighthouse.estBs1Rt"]),
    (100, ["lighthouse.posRt", "lighthouse.bsGeoVal:uint16_t", "lighthouse.bsCalVal:uint16_t"]),
]
PM_CARREGANDO, PM_CARREGADO, PM_BATERIA_FRACA = 1, 2, 3
# Bits oficiais de supervisor.info (cflib.crazyflie.supervisor / supervisor.c)
SUPERVISOR_PODE_ARMAR = 1 << 0
SUPERVISOR_ARMADO = 1 << 1
SUPERVISOR_AUTO_ARMADO = 1 << 2
SUPERVISOR_PODE_VOAR = 1 << 3
SUPERVISOR_VOANDO = 1 << 4
SUPERVISOR_TOMBADO = 1 << 5
SUPERVISOR_TRAVADO = 1 << 6
SUPERVISOR_ACIDENTADO = 1 << 7
SUPERVISOR_HL_DESABILITADO = 1 << 10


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
        self.tem_teste_bateria = (_existe(self.cf.param.toc, "health.startBatTest")
                                  and _existe(self.cf.log.toc, "health.batterySag")
                                  and _existe(self.cf.log.toc, "health.batteryPass"))
        # Em qualquer firmware (CRTP < 12 ou >= 12), o emergency stop watchdog de 1 s, uma vez ativado, nunca
        # desarma até reiniciar o drone. Mantemos uma thread alimentando-o enquanto a conexão ficar aberta (ex.: `ver`),
        # e ele para se o programa travar ou encerrar (fechar()).
        self._watchdog = None
        self.conexao_perdida = False
        self.cf.connection_lost.add_callback(lambda _uri, _msg: setattr(self, "conexao_perdida", True))

        self.sim = None                   # o Simulador do CrazySim, quando é ele (põe o drone nos pontos)
        self.dados, self.em_emergencia = {}, False
        self.instante_ultimo_dado = self.instante_lighthouse_ok = time.time()
        self.estimador_saltou, self._anterior, self._t_anterior, self._empuxos = False, None, None, []
        self.salto = 0.0                  # m, o salto da posição que disparou estimador_saltou
        self._iniciar_registros()

    # ------------------------------------------------------------------ registros
    def _iniciar_registros(self):
        from cflib.crazyflie.log import LogConfig
        self._blocos, esperadas = [], 0
        for periodo, variaveis in REGISTROS:
            bloco = LogConfig(name=f"estagio{len(self._blocos)}", period_in_ms=periodo)
            adicionadas = 0
            for v in variaveis:
                nome, _, tipo = v.partition(":")
                if _existe(self.cf.log.toc, nome):
                    bloco.add_variable(nome, tipo or "float")
                    adicionadas += 1
            if not adicionadas:
                continue
            esperadas += adicionadas
            self.cf.log.add_config(bloco)
            bloco.data_received_cb.add_callback(self._chegou)
            bloco.start()
            self._blocos.append(bloco)
        inicio = time.time()
        while len(self.dados) < esperadas:
            if time.time() - inicio > 5:
                raise RuntimeError("O drone não mandou os registros em 5 s.")
            time.sleep(0.05)

    def _chegou(self, t_ms, dados, _bloco):
        agora = time.time()
        self.dados.update(dados)
        self.instante_ultimo_dado = agora
        if "stateEstimate.x" in dados:
            p = self.posicao
            if self._anterior is not None:
                dt = max((t_ms - self._t_anterior) / 1000.0, 0.01) if self._t_anterior is not None and t_ms > self._t_anterior else 0.01
                salto = float(np.linalg.norm(p - self._anterior))
                if salto > max(C.lighthouse.salto_max, C.lighthouse.salto_vel_max * dt):
                    self.estimador_saltou, self.salto = True, salto
            self._anterior, self._t_anterior = p, t_ms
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
    def motores_pwm(self):
        d = self.dados
        return np.array([d.get(f"motor.m{i}", float("nan")) for i in range(1, 5)], dtype=float)

    @property
    def pwm_motores_medio(self):
        """PWM médio efetivo nos 4 motores (já compensado pela tensão da bateria); cai para empuxo se indisponível."""
        m = self.motores_pwm
        return float(np.nanmean(m)) if not np.isnan(m).all() else float(self.empuxo)

    @property
    def estacoes_mascara(self):
        return int(self.dados.get("lighthouse.bsActive", 0))

    @property
    def estacoes(self):
        """Quantas estações o drone vê agora."""
        return bin(self.estacoes_mascara).count("1")

    @property
    def taxas_estacoes(self):
        """Medições/s que o estimador usa das estações 1 e 2."""
        return [self.dados.get("lighthouse.estBs0Rt", 0.0), self.dados.get("lighthouse.estBs1Rt", 0.0)]

    @property
    def lighthouse_taxa_total(self):
        """Medições/s totais entregues ao estimador por todas as estações (qualquer canal)."""
        return float(self.dados.get("lighthouse.posRt", sum(self.taxas_estacoes)))

    @property
    def lighthouse_status(self):
        """0 = sem recepção, 1 = falta geometria/calibração, 2 = alimentando o estimador."""
        return int(self.dados.get("lighthouse.status", 2 if not self.tem_lighthouse else 0))

    @property
    def lighthouse_com_sync(self):
        """True se a comunicação UART1 com a FPGA do deck Lighthouse está sincronizada (não existe no SITL)."""
        return True if self.simulado or not self.tem_lighthouse else bool(self.dados.get("lighthouse.comSync", 1))

    @property
    def lighthouse_geo_validas(self):
        return bin(int(self.dados.get("lighthouse.bsGeoVal", 0))).count("1")

    @property
    def lighthouse_cal_validas(self):
        return bin(int(self.dados.get("lighthouse.bsCalVal", 0))).count("1")

    @property
    def lighthouse_perdido(self):
        sem_estacao = self.tem_lighthouse and time.time() - self.instante_lighthouse_ok > C.lighthouse.perdido_apos
        return sem_estacao or self.estimador_saltou

    @property
    def motivo_lighthouse_perdido(self):
        if self.estimador_saltou:
            return f"a posição estimada saltou {self.salto * 100:.0f} cm"
        extra = " (deck sem sincronismo UART: possível queda de tensão)" if not self.lighthouse_com_sync else ""
        return f"nenhuma estação há {time.time() - self.instante_lighthouse_ok:.1f} s{extra}"

    @property
    def radio_mudo(self):
        return time.time() - self.instante_ultimo_dado > C.envelope.radio_silencio_max

    @property
    def supervisor_info(self):
        return int(self.dados["supervisor.info"])

    @property
    def supervisor_travado(self):
        return bool(self.supervisor_info & (SUPERVISOR_TOMBADO | SUPERVISOR_TRAVADO | SUPERVISOR_ACIDENTADO))

    @property
    def supervisor_pode_armar(self):
        return bool(self.supervisor_info & (SUPERVISOR_PODE_ARMAR | SUPERVISOR_AUTO_ARMADO))

    @property
    def supervisor_pode_voar(self):
        return bool(self.supervisor_info & SUPERVISOR_PODE_VOAR)

    @property
    def supervisor_hl_desabilitado(self):
        return bool(self.supervisor_info & SUPERVISOR_HL_DESABILITADO)

    @property
    def motivo_supervisor(self):
        info = self.supervisor_info
        motivos = []
        if info & SUPERVISOR_TOMBADO:
            motivos.append("tombado")
        if info & SUPERVISOR_TRAVADO:
            motivos.append("travado (reinicie o drone)")
        if info & SUPERVISOR_ACIDENTADO:
            motivos.append("acidentado (crashed)")
        if info & SUPERVISOR_HL_DESABILITADO:
            motivos.append("high-level commander desabilitado")
        if not motivos and not (info & (SUPERVISOR_PODE_ARMAR | SUPERVISOR_AUTO_ARMADO)):
            motivos.append("pré-voo interno do firmware não liberado (can_be_armed=0)")
        elif not motivos and not (info & SUPERVISOR_PODE_VOAR):
            motivos.append("não autorizado a voar (can_fly=0)")
        return ", ".join(motivos) or "pronto"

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
        """Reinicia o Kalman e espera a variância estabilizar na janela oficial da cflib (10 × 0,5 s = 5 s),
        além da posição parada e do status=2 do Lighthouse. False se não convergir."""
        self.cf.param.set_value("kalman.resetEstimation", "1"); time.sleep(0.1)
        self.cf.param.set_value("kalman.resetEstimation", "0")
        passo = C.pre_voo.kalman_passo_s
        historico, posicoes, fim = [], [], time.time() + C.pre_voo.kalman_espera_max
        while time.time() < fim:
            time.sleep(passo)
            d = self.dados
            historico = (historico + [[d["kalman.varPX"], d["kalman.varPY"], d["kalman.varPZ"]]])[-10:]
            posicoes = (posicoes + [self.posicao])[-10:]
            lh_ok = (not self.tem_lighthouse) or (self.lighthouse_status == 2 and self.estacoes > 0)
            if (len(historico) == 10 and lh_ok
                    and np.all(np.ptp(historico, axis=0) < C.pre_voo.kalman_variacao_max)
                    and np.ptp(posicoes, axis=0).max() < C.conferencia.variacao_max):
                self.estimador_saltou, self._anterior, self._t_anterior = False, None, None
                return True
        return False

    def armar(self, armado=True, espera=1.0):
        """Envia o pedido ao supervisor e, ao armar, confirma can_fly (bit 3 de supervisor.info). Devolve bool."""
        self.cf.supervisor.send_arming_request(armado)
        if not armado:
            return True
        fim = time.time() + espera
        while time.time() < fim:
            if self.supervisor_pode_voar:
                return True
            time.sleep(0.05)
        return self.supervisor_pode_voar

    def preparar_comando_atitude(self):
        """Transição segura do high-level commander para setpoints RPYT: envia empuxo 0 para destravar
        thrustLocked (crtp_commander_rpyt.c) e encerra o planejador HL."""
        self.comandar_atitude(0.0, 0.0, 0)
        self.cf.high_level_commander.stop()

    def manter_vivo(self):
        """Watchdog do supervisor (1 s): uma vez ativado, segue numa thread até fechar() em qualquer firmware."""
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            self.cf.supervisor.send_emergency_stop_watchdog()
        if self._watchdog is None:
            self._watchdog = threading.Thread(target=self._alimentar_watchdog, daemon=True)
            self._watchdog.start()

    def _alimentar_watchdog(self):
        """Mantém o watchdog enquanto a conexão estiver aberta (evita travamento pós-pouso; morre com o processo)."""
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            while self._watchdog is not None and not self.conexao_perdida:
                try:
                    self.cf.supervisor.send_emergency_stop_watchdog()
                except Exception:
                    pass
                time.sleep(0.1)

    def decolar(self, altura, tempo, yaw):
        self.cf.high_level_commander.takeoff(altura, tempo, yaw=yaw)

    def ir(self, x, y, z, yaw, duracao):
        """Leva o setpoint do high-level commander a (x, y, z) em duracao s (posição absoluta, na sala)."""
        self.cf.high_level_commander.go_to(float(x), float(y), float(z), float(yaw), float(duracao))

    def pousar(self, tempo, yaw):
        self.cf.commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.land(0.0, tempo, yaw=yaw)

    def comandar_atitude(self, phi, theta, pwm):
        self.cf.commander.send_setpoint(float(np.degrees(phi)), float(np.degrees(theta)), 0.0, int(pwm))

    def desligar_motores(self):
        self.cf.high_level_commander.stop()
        for _ in range(3):
            self.cf.commander.send_stop_setpoint()
            time.sleep(0.02)
        self.cf.commander.send_notify_setpoint_stop()

    def parada_de_emergencia(self):
        self.em_emergencia = True
        for _ in range(3):
            self.cf.supervisor.send_emergency_stop(); time.sleep(0.01)
        self.log("!!! PARADA DE EMERGÊNCIA: motores cortados. Reinicie o drone antes de voar de novo.")

    def fechar(self):
        self._watchdog = None
        for bloco in self._blocos:
            try:
                bloco.stop()
            except Exception:
                pass
        self._scf.close_link()
