"""Hover pelo firmware (high-level commander), com o pré-voo antes e o envelope conferido o tempo todo.

| Situação                                                                       | Fim do voo         |
|--------------------------------------------------------------------------------|--------------------|
| Ctrl+C, inclinação, desvio, altura, estação perdida, bateria, rádio mudo        | pouso normal       |
| nenhuma estação vista, salto na posição, z impossível                           | descida às cegas   |
| motores perto do máximo e o drone não sai do chão                               | corta os motores   |
| Ctrl+C duas vezes                                                               | corta os motores   |
| este programa trava                                                             | o watchdog corta em 1 s |
"""
import csv
import signal
import threading
import time
from datetime import datetime, timezone

import numpy as np

from simulador.modelo import G

from . import config
from .checagens import pre_voo
from .config import C

E, D = C.envelope, C.descida
# Onde o alvo do hover pode ir (mover, na ponte): com folga dentro do envelope, que pousa o drone.
ALTURA_MIN, ALTURA_MAX = 0.2, E.altura_max - 0.1        # m
DESVIO_ALVO_MAX = E.desvio_horizontal_max - 0.05         # m do ponto de decolagem
VELOCIDADE_ALVO = 0.25                                   # m/s do go_to até o alvo novo


def limitar_alvo(alvo, ponto):
    """O alvo [x, y, z] dentro dos limites acima, em torno do ponto de decolagem. Devolve (alvo, limitou)."""
    alvo = np.array(alvo, dtype=float)
    desvio = alvo[:2] - np.asarray(ponto, dtype=float)[:2]
    distancia = float(np.linalg.norm(desvio))
    if distancia > DESVIO_ALVO_MAX:
        alvo[:2] = np.asarray(ponto, dtype=float)[:2] + desvio * DESVIO_ALVO_MAX / distancia
    limitou = distancia > DESVIO_ALVO_MAX or not ALTURA_MIN <= alvo[2] <= ALTURA_MAX
    alvo[2] = np.clip(alvo[2], ALTURA_MIN, ALTURA_MAX)
    return alvo, limitou


class Gravador:
    """Grava o voo a 100 Hz num CSV em out/voo_real (ou out/voo_sim): pose, atitude, empuxo, os 4 motores,
    bateria, estações, status do Lighthouse/supervisor e a fase do voo."""
    COLUNAS = ["t", "fase", "x", "y", "z", "roll_graus", "pitch_graus", "yaw_graus", "empuxo",
               "m1", "m2", "m3", "m4", "vbat", "estacoes", "taxa_bs1", "taxa_bs2",
               "status_lh", "com_sync", "supervisor"]

    def __init__(self, drone, log=print):
        nome = next((n for n, u in config.DRONES.items() if u == drone.uri), "sim" if drone.simulado else drone.uri.rsplit("/", 1)[-1])
        config.REGISTROS.mkdir(parents=True, exist_ok=True)
        self.arquivo = config.REGISTROS / f"voo_{nome}_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.csv"
        self.drone, self.log, self.fase, self.linhas = drone, log, "pre_voo", []
        self.ativo, self.inicio = True, time.time()
        self.thread = threading.Thread(target=self._gravar, daemon=True)
        self.thread.start()

    def _gravar(self):
        with open(self.arquivo, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.COLUNAS)
            while self.ativo:
                d, dados = self.drone, dict(self.drone.dados)
                try:
                    phi, theta, psi = np.degrees(d.atitude)
                    linha = [f"{time.time() - self.inicio:.3f}", self.fase, *(f"{v:.4f}" for v in d.posicao),
                             f"{phi:.2f}", f"{theta:.2f}", f"{psi:.2f}", f"{d.empuxo:.0f}",
                             *(f"{dados.get(f'motor.m{i}', float('nan')):.0f}" for i in range(1, 5)),
                             f"{d.bateria:.3f}", d.estacoes, *(f"{t:.0f}" for t in d.taxas_estacoes),
                             d.lighthouse_status, int(d.lighthouse_com_sync), f"0x{d.supervisor_info:04x}"]
                    w.writerow(linha)
                    self.linhas.append(linha)
                except Exception:
                    pass
                time.sleep(0.01)

    def marcar(self, fase):
        self.fase = fase

    def fechar(self):
        self.ativo = False
        self.thread.join(timeout=1)
        self.log(f"   voo gravado em {self.arquivo}")
        ligados = [l for l in self.linhas if l[8] != "nan" and float(l[8]) > 1000]
        if ligados:
            motores = np.array([[float(v) for v in l[9:13]] for l in ligados])
            incl = np.array([[abs(float(l[5])), abs(float(l[6]))] for l in ligados]).max()
            vbat = min(float(l[13]) for l in ligados)
            if not np.isnan(motores).all():
                self.log("   PWM médio com motores ligados: " + "  ".join(
                    f"M{i + 1} {m:.0f}" for i, m in enumerate(np.nanmean(motores, axis=0))))
            self.log(f"   inclinação máxima {incl:.1f}°, bateria mínima {vbat:.2f} V")


class Parar(Exception):
    def __init__(self, motivo, as_cegas=False, cortar=False):
        super().__init__(motivo)
        self.as_cegas, self.cortar = as_cegas, cortar


def _conferir(drone, ponto, estacoes_no_inicio, desde, ctrl_c, pedido="Ctrl+C"):
    """Levanta Parar se algo saiu do envelope. desde: instantes em que começaram as condições que só valem se
    durarem ("sem_subir", "estacao", "bateria"); é atualizado aqui. pedido: o motivo quando ctrl_c[0] = 1."""
    if drone.em_emergencia or ctrl_c[0] > 1:
        raise Parar("parada de emergência", cortar=True)
    if drone.supervisor_travado:
        raise Parar(f"supervisor: {drone.motivo_supervisor}", cortar=True)
    if drone.supervisor_hl_desabilitado:
        raise Parar("high-level commander desabilitado pelo supervisor")
    if ctrl_c[0]:
        raise Parar(pedido)
    if drone.radio_mudo:
        raise Parar(f"sem dados do rádio há {E.radio_silencio_max} s")
    if drone.lighthouse_perdido:
        raise Parar(f"Lighthouse perdido: {drone.motivo_lighthouse_perdido}", as_cegas=True)
    if drone.estacoes < estacoes_no_inicio:   # uma estação some por um instante com frequência: só conta se durar
        desde["estacao"] = desde.get("estacao") or time.time()
        if time.time() - desde["estacao"] > C.lighthouse.ausente_max:
            raise Parar(f"só {drone.estacoes} de {estacoes_no_inicio} estações há {C.lighthouse.ausente_max} s")
    else:
        desde["estacao"] = None
    p = drone.posicao
    if p[2] < E.z_impossivel:
        raise Parar(f"posição impossível (z = {p[2]:.2f} m)", as_cegas=True)
    if max(drone.empuxo, drone.pwm_motores_medio) > E.empuxo_sem_subir and p[2] - ponto[2] < 0.05:
        desde["sem_subir"] = desde.get("sem_subir") or time.time()
        if time.time() - desde["sem_subir"] > E.tempo_sem_subir:
            raise Parar("motores quase no máximo e o drone não sobe: hélice, motor ou bateria", cortar=True)
    else:
        desde["sem_subir"] = None
    if drone.inclinacao > np.radians(E.inclinacao_max):
        raise Parar(f"inclinação de {np.degrees(drone.inclinacao):.0f}°")
    if np.linalg.norm(p[:2] - ponto[:2]) > E.desvio_horizontal_max:
        raise Parar(f"desvio horizontal de {np.linalg.norm(p[:2] - ponto[:2]) * 100:.0f} cm")
    if p[2] > E.altura_max:
        raise Parar(f"altura de {p[2]:.2f} m")
    if drone.bateria < E.bateria_critica:     # abaixo de ~3,0 V o regulador do deck Lighthouse apaga antes dos 5 s do pm.state
        desde["bateria"] = desde.get("bateria") or time.time()
        if time.time() - desde["bateria"] > E.bateria_critica_tempo:
            raise Parar(f"bateria sob carga em {drone.bateria:.2f} V (< {E.bateria_critica} V há {E.bateria_critica_tempo} s)")
    else:
        desde["bateria"] = None
    if drone.bateria_fraca:                   # firmware (pm.state): abaixo de 3,2 V por 5 s
        raise Parar(f"bateria fraca pelo firmware ({drone.bateria:.2f} V)")


def descida_as_cegas(drone, pwm_hover, log=print):
    """Nivelado, sem corrigir posição, desce pela vz do Kalman (só IMU, por isso com tempo limitado) e corta.
    Se ainda estiver perto do chão (< altura_corte_direto), desliga os motores direto."""
    if drone.posicao[2] < E.altura_corte_direto:
        log(f"!!! Posição não confiável ainda perto do chão (z = {drone.posicao[2]:.2f} m). Cortando os motores.")
        drone.desligar_motores()
        return
    log("!!! Posição não confiável. Descendo nivelado, sem corrigir posição.")
    drone.preparar_comando_atitude()
    fim = time.time() + min(max(drone.posicao[2], 0.1) / -D.velocidade + 1.0, D.tempo_max)
    while time.time() < fim and not drone.em_emergencia and not drone.supervisor_travado:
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


def hover(drone, altura=C.voo.altura, tempo=C.voo.tempo_hover, testar_helices=True, log=print,
          exigir_conferencia=True, exigir_carga=True, pedidos=None, alvo=None):
    """pedidos: lista [n] de quem comanda de fora (a janela do `ver`, a ponte do painel): n = 1 pousa, n = 2 corta
    os motores (quem pede o corte chama também drone.parada_de_emergencia). Sem ela, o Ctrl+C do terminal faz o
    mesmo papel. tempo None: paira até o pouso ser pedido. alvo: lista [x, y, z] que este laço preenche na
    decolagem (ponto de decolagem, altura) e que quem comanda de fora pode trocar (por inteiro, alvo[:] = ...);
    cada troca vai ao firmware pelo go_to do high-level commander, limitada por limitar_alvo."""
    if not ALTURA_MIN <= altura <= ALTURA_MAX:
        raise SystemExit(f"Altura {altura} m fora de {ALTURA_MIN}–{ALTURA_MAX:.1f} m (config.toml).")
    log("\n== Pré-voo ==")
    if pre_voo(drone, testar_helices, log, exigir_conferencia, exigir_carga):
        raise SystemExit("Pré-voo reprovado. Nada foi ligado.")
    if pedidos is not None and pedidos[0]:
        raise SystemExit("Pouso pedido durante o pré-voo. Nada foi ligado.")
    gravador = Gravador(drone, log)

    ponto, psi = drone.posicao, drone.atitude[2]
    estacoes_no_inicio, desde, pwm_hover, parada = drone.estacoes, {}, C.voo.pwm_hover_padrao, None
    ctrl_c = pedidos if pedidos is not None else [0]

    def ao_ctrl_c(_s, _q):
        ctrl_c[0] += 1
        if ctrl_c[0] == 1:
            log("\n   Ctrl+C: pousando. (De novo = corta os motores.)")
        else:
            drone.parada_de_emergencia()
    if pedidos is None:                       # signal só funciona na thread principal; a janela usa os pedidos
        signal.signal(signal.SIGINT, ao_ctrl_c)

    try:
        drone.manter_vivo()
        if not drone.armar():
            raise Parar(f"firmware recusou armar ({drone.motivo_supervisor})", cortar=True)
        time.sleep(0.2)
        gravador.marcar("decolagem")
        duracao = f"hover de {tempo:.0f} s" if tempo is not None else "hover até o pouso ser pedido"
        log(f"\n== Decolando até {altura} m, {duracao} ==  "
            + ("(Ctrl+C pousa; duas vezes corta)" if pedidos is None else "(POUSAR pousa; CORTAR corta)"))
        if alvo is not None:
            alvo[:] = [float(ponto[0]), float(ponto[1]), float(altura)]
        enviado = list(alvo) if alvo is not None else None
        drone.decolar(altura, C.voo.tempo_decolagem, psi)
        inicio_hover = time.time() + C.voo.tempo_decolagem
        fim = inicio_hover + (tempo if tempo is not None else float("inf"))
        while time.time() < fim:
            _conferir(drone, ponto, estacoes_no_inicio, desde, ctrl_c,
                      "Ctrl+C" if pedidos is None else "pouso pedido")
            drone.manter_vivo()
            if time.time() > inicio_hover:
                gravador.marcar("hover")
                pwm_hover = drone.empuxo_de_hover()
                if alvo is not None and list(alvo) != enviado:
                    enviado = list(alvo)
                    novo, _ = limitar_alvo(enviado, ponto)
                    distancia = float(np.linalg.norm(novo - drone.posicao))
                    drone.ir(*novo, psi, max(1.0, distancia / VELOCIDADE_ALVO))
            time.sleep(0.05)
        log(f"   empuxo de hover: {pwm_hover:.0f} PWM")
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p
    gravador.marcar("parada: " + str(parada) if parada else "pouso")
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
        gravador.fechar()
        if pedidos is None:
            signal.signal(signal.SIGINT, signal.default_int_handler)
