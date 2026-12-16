"""Ligação com o Crazyflie (rádio ou CrazySim): registros compactos (72 pkt/s por drone) e comandos básicos."""
import collections
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from flight.sim.malha_externa import atitude_do_firmware

from . import config
from .config import C

# Cada bloco cabe num pacote de rádio (≤ 26 bytes). Variáveis ausentes no firmware (sem deck) ficam de fora.
# Posição (x, y, z) vai em float32 (12 B) para evitar o bug de arredondamento do single2half (FP16) do firmware
# perto de potências de 2 (ex.: z ≈ 0,50 m → salto fantasma de 25 cm); velocidade e atitude vão em FP16 (12 B)
# no mesmo pacote de 50 Hz (24 B). Motores, bateria, supervisor e flags do Lighthouse cabem no pacote de 20 Hz
# (23 B), mantendo 72 pkt/s por drone no Crazyradio. kalman.varPX/Y/Z entra só sob demanda em reiniciar_estimador().
REGISTROS = [
    (20, ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
          "stateEstimate.vx:FP16", "stateEstimate.vy:FP16", "stateEstimate.vz:FP16",
          "stateEstimate.roll:FP16", "stateEstimate.pitch:FP16", "stateEstimate.yaw:FP16"]),
    (50, ["stabilizer.thrust", "motor.m1:uint16_t", "motor.m2:uint16_t",
          "motor.m3:uint16_t", "motor.m4:uint16_t", "pm.vbat", "pm.state:int8_t",
          "lighthouse.bsActive:uint16_t", "supervisor.info:uint16_t",
          "lighthouse.status:uint8_t", "lighthouse.comSync:uint8_t"]),
    (500, ["lighthouse.estBs0Rt", "lighthouse.estBs1Rt", "lighthouse.posRt",
           "lighthouse.bsGeoVal:uint16_t", "lighthouse.bsCalVal:uint16_t"]),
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


PRAZO_CONEXAO = 30.0   # s para abrir o enlace e baixar TOCs e parâmetros (do cache é 1-2 s; sem cache, ~10 s no rádio)


def _abrir(scf):
    """scf.open_link() + scf.wait_for_params(), com prazo e sem travar se o enlace cair no meio. O cflib 0.1.34 não
    acorda open_link() quando o enlace cai enquanto baixa os TOCs (estado CONNECTED: chama disconnected, não
    connection_failed), nem wait_for_params() se cair depois: esperariam para sempre."""
    cf, pronto, caiu, motivo = scf.cf, threading.Event(), threading.Event(), {}
    cf.fully_connected.add_callback(lambda _uri: pronto.set())
    cf.connection_lost.add_callback(lambda _uri, msg: motivo.setdefault("msg", msg))

    def desligou(_uri):
        caiu.set()
        espera = getattr(scf, "_connect_event", None)
        if espera is not None:
            espera.set()                                  # open_link vê o enlace fechado e levanta a exceção
    cf.disconnected.add_callback(desligou)

    def venceu():
        motivo.setdefault("msg", f"não terminou de conectar em {PRAZO_CONEXAO:.0f} s")
        cf.close_link()
    prazo = threading.Timer(PRAZO_CONEXAO, venceu)
    prazo.daemon = True
    prazo.start()
    try:
        scf.open_link()
        while not pronto.wait(0.1):
            if caiu.is_set():
                raise ConnectionError(motivo.get("msg", "o enlace caiu"))
    except Exception as e:
        if caiu.is_set() and "msg" not in motivo:
            time.sleep(0.1)                               # o cflib chama connection_lost logo após disconnected
        try:
            cf.close_link()
        except Exception:
            pass
        if "msg" in motivo:
            raise ConnectionError(motivo["msg"]) from e
        raise
    finally:
        prazo.cancel()
    return scf


SALTO_TEMPO_MAX_MS = 5000.0  # ms acima de 2*dt_pc aceitos no relógio de 24 bits (rejeita bit-flip de t_ms)


def _intervalo_ms(atual, anterior):
    """Relógio de 24 bits da cflib. Devolve zero para duplicatas e pacotes fora de ordem."""
    dt = (atual - anterior) % (1 << 24)
    return dt if dt < (1 << 23) else 0


def _salto_tempo_implausivel(dt_ms, dt_pc_s):
    """Rejeita saltos à frente implausíveis (ex.: bit-flip +2^17 ms) sem travar _t_anterior nem _desvios."""
    return dt_ms > max(dt_pc_s, 0.0) * 2000.0 + SALTO_TEMPO_MAX_MS


@dataclass(frozen=True)
class LeituraLighthouse:
    """Um bloco de telemetria. As durações sem estações só avançam com novas leituras do drone."""
    mascara: int
    recebido: float
    t_ms: int
    sem_estacao_ms: int = 0
    sem_minimo_ms: int = 0

    def atualizar(self, mascara, recebido, t_ms):
        dt_ms = _intervalo_ms(t_ms, self.t_ms)
        if not dt_ms or _salto_tempo_implausivel(dt_ms, recebido - self.recebido):
            return self
        limite = C.envelope.radio_silencio_max
        continuo = recebido - self.recebido < limite and dt_ms < limite * 1000
        sem_estacao = self.sem_estacao_ms + dt_ms if continuo and not mascara and not self.mascara else 0
        minimo = C.lighthouse.estacoes_min
        parcial = continuo and mascara.bit_count() < minimo and self.mascara.bit_count() < minimo
        sem_minimo = self.sem_minimo_ms + dt_ms if parcial else 0
        return LeituraLighthouse(mascara, recebido, t_ms, sem_estacao, sem_minimo)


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
            try:
                self._scf = _abrir(SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache=str(cache))))
                break
            except Exception as e:
                if self.simulado and tentativa < 4:
                    time.sleep(1.0)
                    continue
                raise SystemExit(f"{self.uri} não respondeu ({(str(e) or type(e).__name__).splitlines()[0]}). "
                                 "O drone está ligado? O cfclient e outros scripts estão fechados?") from e
        self.cf = self._scf.cf
        self.tem_lighthouse = (_existe(self.cf.log.toc, "lighthouse.bsActive")
                               and str(self.cf.param.get_value("deck.bcLighthouse4")) == "1")
        self.tem_teste_helices = _existe(self.cf.param.toc, "health.startPropTest")
        self.helices_testadas = False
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
        self.instante_ultimo_dado = self.instante_pose = time.monotonic()
        self.leitura_lh = None
        self.estimador_saltou, self._anterior, self._t_anterior, self._empuxos = False, None, None, []
        self.salto = 0.0                  # m, o salto da posição que disparou estimador_saltou
        self._blocos = []
        try:
            self._iniciar_enlace()
            self._iniciar_registros()
        except Exception:
            try:
                self.fechar()
            except Exception as erro:
                log(f"Falha ao fechar o enlace após erro de inicialização: {erro}")
            raise

    # ------------------------------------------------------------------ registros
    def _iniciar_registros(self):
        from cflib.crazyflie.log import LogConfig
        esperadas = 0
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
            self._blocos.append(bloco)
            bloco.start()
        inicio = time.time()
        while len(self.dados) < esperadas:
            if time.time() - inicio > 5:
                raise RuntimeError("O drone não mandou os registros em 5 s.")
            time.sleep(0.05)

    # ------------------------------------------------------------------ enlace
    def _iniciar_enlace(self):
        """Medidas do enlace, sem pacote extra: o cflib já pinga o drone a 10 Hz (latência p95) e, no rádio, conta
        os pacotes e os nulos (congestionamento). Aqui se somam a taxa de cada bloco de registro e o atraso deles: o
        relógio do drone (t_ms) contra o do PC (ver medir_enlace)."""
        self._contagem = {}                               # bloco → pacotes desde a última medida
        self._desvios = collections.deque(maxlen=2000)    # (instante no PC, t do registro no drone), 30 s a 50 Hz
        self._enlace_t0 = time.time()
        self.enlace = {"latencia_ms": None, "atraso_ms": None, "registros": None, "ritmo": None, "congestao": None,
                       "qualidade": None}
        ls = self.cf.link_statistics
        ls.latency_updated.add_callback(lambda v: self.enlace.__setitem__("latencia_ms", float(v)))
        ls.link_quality_updated.add_callback(lambda v: self.enlace.__setitem__("qualidade", float(v)))
        ls.downlink_congestion_updated.add_callback(lambda v: self.enlace.__setitem__("congestao", float(v)))

    def medir_enlace(self):
        """Atualiza self.enlace (chame ~1 vez/s). registros: fração dos pacotes de registro que chegou, dos que o drone
        mandou no ritmo do relógio dele (a falta é perda no enlace).
        ritmo: quanto o relógio dos registros anda por segundo do PC, na reta dos últimos 30 s (1,00 no drone real; menos
        é fila crescendo no enlace ou, no CrazySim, o firmware abaixo do tempo real). atraso_ms: quanto os registros do
        último segundo chegam depois do mais adiantado da janela, tirada essa reta: a fila do momento."""
        agora = time.time()
        dt, self._enlace_t0 = agora - self._enlace_t0, agora
        contagem, self._contagem = self._contagem, {}
        # deque.copy() evita RuntimeError ("deque mutated during iteration") com _chegou concorrente
        desvios = self._desvios.copy()
        amostras = np.array([a for a in desvios if agora - a[0] < 30.0])
        if len(amostras) >= 50 and amostras[-1, 0] - amostras[0, 0] > 3.0:
            pc, drone = amostras[:, 0] - amostras[0, 0], amostras[:, 1]
            if np.isfinite(pc).all() and np.isfinite(drone).all() and float(np.ptp(pc)) > 0.0:
                try:
                    ritmo, base = np.polyfit(pc, drone, 1)
                except (np.linalg.LinAlgError, ValueError):
                    ritmo = base = float("nan")
                if math.isfinite(ritmo) and math.isfinite(base):
                    atras = (ritmo * pc + base - drone) / max(float(ritmo), 0.1)
                    recentes = atras[amostras[:, 0] > agora - 1.0]
                    if len(recentes):
                        atraso_ms = float(np.percentile(recentes, 95) - atras.min()) * 1000.0
                        if math.isfinite(atraso_ms):
                            self.enlace["atraso_ms"] = atraso_ms
                    self.enlace["ritmo"] = float(ritmo)
        # o drone só manda o que o relógio dele andou: com o ritmo abaixo de 1 vêm menos registros sem nenhum se perder
        ritmo_atual = self.enlace["ritmo"] or 0.0
        esperados = sum(dt * 1000.0 / b.period_in_ms for b in self._blocos) * ritmo_atual
        if math.isfinite(esperados) and esperados > 0:     # sem o ritmo ainda (3 s), não dá para dizer o que se perdeu
            taxa = min(sum(contagem.values()) / esperados, 1.0)
            if math.isfinite(taxa):
                self.enlace["registros"] = float(taxa)
        return dict(self.enlace)

    def _chegou(self, t_ms, dados, _bloco):
        agora = time.time()
        recebido = time.monotonic()
        dt_ms = None
        if "stateEstimate.x" in dados and self._t_anterior is not None:
            dt_ms = _intervalo_ms(t_ms, self._t_anterior)
            dt_pc = recebido - getattr(self, "instante_pose", recebido)
            if dt_ms == 0 or _salto_tempo_implausivel(dt_ms, dt_pc):
                return
        leitura = None
        if "lighthouse.bsActive" in dados:
            mascara = int(dados["lighthouse.bsActive"])
            anterior = self.leitura_lh
            leitura = (LeituraLighthouse(mascara, recebido, t_ms) if anterior is None
                       else anterior.atualizar(mascara, recebido, t_ms))
            if leitura is anterior:
                return  # pacote repetido/antigo ou t_ms corrompido, inclusive comSync e supervisor.info
        self._contagem[_bloco.name] = self._contagem.get(_bloco.name, 0) + 1
        if _bloco.name == "estagio0":                     # pose a 50 Hz: o bloco que mede o atraso
            if self._desvios and t_ms / 1000.0 < self._desvios[-1][1] - 1000.0:
                self._desvios.clear()                     # o relógio de 24 bits do registro deu a volta (4,7 h)
            self._desvios.append((agora, t_ms / 1000.0))
        if leitura is not None:
            self.leitura_lh = leitura
        self.dados.update(dados)
        if "supervisor.info" in dados and self.supervisor_travado:
            self.helices_testadas = False
        self.instante_ultimo_dado = recebido
        if "stateEstimate.x" in dados:
            self.instante_pose = recebido
            p = self.posicao
            if self._anterior is not None:
                dt = max((dt_ms or 0) / 1000.0, 0.01)
                salto = float(np.linalg.norm(p - self._anterior))
                if salto > max(C.lighthouse.salto_max, C.lighthouse.salto_vel_max * dt):
                    self.estimador_saltou, self.salto = True, salto
            self._anterior, self._t_anterior = p, t_ms
        if "stabilizer.thrust" in dados:
            self._empuxos = (self._empuxos + [dados["stabilizer.thrust"]])[-20:]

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
        return self.leitura_lh.mascara if self.leitura_lh is not None else 0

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
        return self.motivo_lighthouse_perdido is not None

    @property
    def motivo_lighthouse_perdido(self):
        if self.estimador_saltou:
            return f"a posição estimada saltou {self.salto * 100:.0f} cm"
        lh = self.leitura_lh
        if not self.tem_lighthouse or lh is None:
            return None
        if not self.lighthouse_com_sync:
            return "deck sem sincronismo UART"
        if not lh.mascara and lh.sem_estacao_ms >= C.lighthouse.perdido_apos * 1000:
            return f"bsActive zero por {lh.sem_estacao_ms} ms no drone"
        return None

    @property
    def motivo_telemetria(self):
        """Um bloco de bateria ou taxas não pode manter uma pose ou um bsActive antigo válido."""
        agora = time.monotonic()
        limite = C.envelope.radio_silencio_max
        if agora - self.instante_ultimo_dado >= limite:
            return f"sem dados do rádio há {agora - self.instante_ultimo_dado:.2f} s"
        if agora - self.instante_pose >= limite:
            return f"telemetria de posição sem atualização há {agora - self.instante_pose:.2f} s"
        lh = self.leitura_lh
        if self.tem_lighthouse:
            if lh is None:
                return "telemetria Lighthouse ainda não recebida"
            if agora - lh.recebido >= limite:
                return (f"telemetria Lighthouse sem atualização há {agora - lh.recebido:.2f} s "
                        f"(último bsActive=0x{lh.mascara:04x})")
        return None

    @property
    def radio_mudo(self):
        return time.monotonic() - self.instante_ultimo_dado >= C.envelope.radio_silencio_max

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
        return float(np.mean(amostras)) if len(amostras) >= 5 else C.voo.pwm_hover_padrao

    # ------------------------------------------------------------------ comandos
    def configurar(self):
        """Kalman, PID do firmware e high-level commander."""
        self.cf.param.set_value("stabilizer.estimator", "2")
        self.cf.param.set_value("stabilizer.controller", "1")
        self.cf.param.set_value("commander.enHighLevel", "1")

    def reiniciar_estimador(self):
        """Reinicia o Kalman e espera a variância estabilizar na janela oficial da cflib (10 × 0,5 s = 5 s),
        além da posição parada e do status=2 do Lighthouse. False se não convergir."""
        from cflib.crazyflie.log import LogConfig
        bloco, variancia = LogConfig(name="kalman_var", period_in_ms=200), {}
        for v in ("kalman.varPX", "kalman.varPY", "kalman.varPZ"):
            bloco.add_variable(v, "float")
        bloco.data_received_cb.add_callback(lambda _t, d, _b: variancia.update(d))
        self.cf.log.add_config(bloco)
        bloco.start()
        try:
            self.cf.param.set_value("kalman.resetEstimation", "1"); time.sleep(0.1)
            self.cf.param.set_value("kalman.resetEstimation", "0")
            passo = C.pre_voo.kalman_passo_s
            historico, posicoes, fim = [], [], time.time() + C.pre_voo.kalman_espera_max
            while time.time() < fim:
                time.sleep(passo)
                if len(variancia) < 3:
                    continue
                historico = (historico + [[variancia["kalman.varPX"], variancia["kalman.varPY"],
                                           variancia["kalman.varPZ"]]])[-10:]
                posicoes = (posicoes + [self.posicao])[-10:]
                lh_ok = (not self.tem_lighthouse) or (self.lighthouse_status == 2 and self.estacoes > 0)
                if (len(historico) == 10 and lh_ok
                        and np.all(np.ptp(historico, axis=0) < C.pre_voo.kalman_variacao_max)
                        and np.ptp(posicoes, axis=0).max() < C.conferencia.variacao_max):
                    self.estimador_saltou, self._anterior, self._t_anterior = False, None, None
                    return True
            return False
        finally:
            try:
                bloco.stop()
                bloco.delete()
            except Exception:
                pass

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
        """Watchdog do supervisor (1 s): uma vez ativado, segue numa thread a 5 Hz até fechar()."""
        if self._watchdog is not None:
            return
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            self.cf.supervisor.send_emergency_stop_watchdog()
        self._watchdog = threading.Thread(target=self._alimentar_watchdog, daemon=True)
        self._watchdog.start()

    def _alimentar_watchdog(self):
        """Mantém o watchdog a 5 Hz enquanto a conexão estiver aberta (morre com o processo ou fechar())."""
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            while self._watchdog is not None and not self.conexao_perdida:
                time.sleep(0.2)
                if self._watchdog is None or self.conexao_perdida:
                    break
                try:
                    self.cf.supervisor.send_emergency_stop_watchdog()
                except Exception:
                    pass

    def decolar(self, altura, tempo, yaw):
        self.cf.high_level_commander.takeoff(altura, tempo, yaw=yaw)

    def ir(self, x, y, z, yaw, duracao):
        """Leva o setpoint do high-level commander a (x, y, z) em duracao s (posição absoluta, na sala)."""
        self.cf.high_level_commander.go_to(float(x), float(y), float(z), float(yaw), float(duracao))

    def pousar(self, tempo, yaw):
        self.cf.commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.land(0.0, tempo, yaw=yaw)

    def comandar_posicao(self, x, y, z, yaw):
        """Posição absoluta na sala (m). A API de posição recebe a guinada em graus."""
        self.cf.commander.send_position_setpoint(float(x), float(y), float(z), float(np.degrees(yaw)))

    def comandar_descida(self, vz):
        """Velocidade vertical (m/s) pelo controlador embarcado, sem alvo de posição."""
        self.cf.commander.send_velocity_world_setpoint(0.0, 0.0, float(vz), 0.0)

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
        self.helices_testadas = False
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
