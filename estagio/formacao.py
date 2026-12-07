"""Formação de 2 ou 3 Crazyflies (plano técnico, seções 3, 4 e 6): centroide numa trajetória, DLQI e consenso.

Sequência (seção 6):
  A. pré-voo de cada drone, decolagem simultânea pelo high-level commander, hover medindo o empuxo;
  B. laço a 50 Hz no PC: para cada drone, o erro composto da Eq. (6) entra na malha externa da Eq. (5)
     (simulador.malha_externa.MalhaExterna, com o integrador horizontal) e sai como (roll, pitch, empuxo);
  C. qualquer drone fora do envelope ([formacao] do config.toml) pousa todos pelo firmware.

Eq. (6):  e_i = (p_i − (p_c,ref + Δp_i)) + Σ_j γ [(p_i − p_j) − (Δp_i − Δp_j)] + f_rep,i
com f_rep,i = −k_rep Σ_j (d_seg − ‖p_i − p_j‖)⁺ (p_i − p_j)/‖p_i − p_j‖: um erro "para trás" que empurra o
drone para longe do vizinho só quando ele está a menos de d_seg.

Por enquanto só no CrazySim (--sim). O registro vai para out/voo_sim/formacao_*.csv.
"""
import csv
import signal
import threading
import time
from datetime import datetime, timezone

import numpy as np

from simulador.malha_externa import F_CTRL, MalhaExterna, setpoint_para_firmware
from simulador.modelo import G, dlqr, pesos, referencia, trajetoria

from . import config
from .checagens import pre_voo
from .config import C
from .voo import Parar, descida_as_cegas, pousar

F, E = C.formacao, C.envelope
TRAJETORIAS = ["hover", "circulo", "oito", "waypoints"]


# ---------------------------------------------------------------------------------------------- geometria
def deslocamentos(n, lado_linha=F.lado_linha, lado_triangulo=F.lado_triangulo):
    """Δp_i (n × 3) em torno do centroide: linha em y para 2 drones, triângulo equilátero (vértice em +x) para 3."""
    if n == 2:
        return np.array([[0.0, lado_linha / 2, 0.0], [0.0, -lado_linha / 2, 0.0]])
    if n == 3:
        r = lado_triangulo / np.sqrt(3)
        a = np.radians([0.0, 120.0, 240.0])
        return np.stack([r * np.cos(a), r * np.sin(a), 0 * a], 1)
    raise SystemExit("A formação é de 2 ou 3 drones.")


def erro_composto(P, alvo_centroide, D, gamma=F.gamma, d_seg=F.d_seg, k_rep=F.k_rep):
    """Eq. (6) para todos os drones. P: posições (n × 3); D: Δp (n × 3). Devolve n × 3."""
    n = len(P)
    Ep = P - (alvo_centroide + D)
    for i in range(n):
        for j in range(n):
            if j == i:
                continue
            Ep[i] += gamma * ((P[i] - P[j]) - (D[i] - D[j]))
            d = np.linalg.norm(P[i] - P[j])
            if 1e-6 < d < d_seg:
                Ep[i] -= k_rep * (d_seg - d) * (P[i] - P[j]) / d
    return Ep


def distancia_minima(P):
    return min(np.linalg.norm(P[i] - P[j]) for i in range(len(P)) for j in range(i + 1, len(P)))


def referencia_do_centroide(nome, centroide, altura=F.altura, dt=1 / F_CTRL):
    """Trajetória de simulador.modelo começando no centroide atual, à altura dada: t, x_ref (12), u_ref (4)."""
    t, p = trajetoria(nome, dt)
    p = p - p[0] + [centroide[0], centroide[1], altura]
    X, U = referencia(t, p, 3)
    return t, X, U


def ganho(dt=1 / F_CTRL):
    """Kd do LQR discreto com os pesos de [formacao]: os do plano e os da altura separados."""
    Q, R = pesos(pos=F.peso_pos_xy, vel=F.peso_vel_xy, du1=F.peso_empuxo * G)
    Q[2, 2], Q[5, 5] = 1 / F.peso_pos_z**2, 1 / F.peso_vel_z**2
    return dlqr(dt, Q, R)


# ---------------------------------------------------------------------------------------------- envelope
def _conferir(drones, i, Ep, desde, ctrl_c, pedido="Ctrl+C"):
    """Levanta Parar(drone=i) se o drone i saiu do envelope da formação. Ep = erro composto (None na decolagem)."""
    d = drones[i]

    def parar(motivo, **kw):
        p = Parar(f"drone {i + 1}: {motivo}", **kw)
        p.drone = i
        return p
    if d.em_emergencia or ctrl_c[0] > 1:
        raise parar("parada de emergência", cortar=True)
    if d.supervisor_travado:
        raise parar(f"supervisor: {d.motivo_supervisor}", cortar=True)
    if ctrl_c[0]:
        raise parar(pedido)
    if d.radio_mudo:
        raise parar(f"sem dados do rádio há {E.radio_silencio_max} s")
    if d.lighthouse_perdido:
        raise parar(f"Lighthouse perdido: {d.motivo_lighthouse_perdido}", as_cegas=True)
    p = d.posicao
    if p[2] < E.z_impossivel:
        raise parar(f"posição impossível (z = {p[2]:.2f} m)", as_cegas=True)
    if d.inclinacao > np.radians(F.inclinacao_max):
        raise parar(f"inclinação de {np.degrees(d.inclinacao):.0f}°")
    if p[2] > F.altura_max:
        raise parar(f"altura de {p[2]:.2f} m")
    if d.bateria < E.bateria_critica:
        desde[i]["bateria"] = desde[i].get("bateria") or time.time()
        if time.time() - desde[i]["bateria"] > E.bateria_critica_tempo:
            raise parar(f"bateria sob carga em {d.bateria:.2f} V (< {E.bateria_critica} V)")
    else:
        desde[i]["bateria"] = None
    if d.bateria_fraca:
        raise parar(f"bateria em {d.bateria:.2f} V")
    if Ep is not None and np.linalg.norm(Ep[i]) > F.erro_max:
        raise parar(f"erro composto de {np.linalg.norm(Ep[i]) * 100:.0f} cm")


def _conferir_todos(drones, Ep, desde, ctrl_c, pedido="Ctrl+C"):
    for i in range(len(drones)):
        _conferir(drones, i, Ep, desde, ctrl_c, pedido)
    P = np.array([d.posicao for d in drones])
    if distancia_minima(P) < F.distancia_min:
        p = Parar(f"drones a {distancia_minima(P) * 100:.0f} cm um do outro")
        p.drone = None
        raise p


# ---------------------------------------------------------------------------------------------- voo
def voar(drones, nome="circulo", integral=True, log=print, pedidos=None, progresso=None, **kw):
    """Pré-voo, decolagem, formação na trajetória 'nome' e pouso de todos. Devolve o registro (lista de linhas).
    pedidos: lista [n] de quem comanda de fora (o painel, pela ponte): n = 1 pousa todos, n = 2 corta; sem ela, o
    Ctrl+C do terminal. progresso: dicionário que o voo atualiza para quem mostra (fase, t, duracao, caminho do
    centroide, ref, alvos e erros de cada drone). kw: exigir_conferencia, exigir_carga do pré-voo."""
    prog = progresso if progresso is not None else {}
    prog.update(trajetoria=nome, fase="pré-voo", t=0.0, duracao=None, caminho=None, ref=None, alvos=None, erros=None)
    n = len(drones)
    D = deslocamentos(n)
    if nome not in TRAJETORIAS:
        raise SystemExit(f"Trajetória desconhecida: {nome} ({', '.join(TRAJETORIAS)}).")

    for k, d in enumerate(drones, 1):
        log(f"\n== Pré-voo do drone {k} ({d.uri}) ==")
        if pre_voo(d, testar_helices=not d.simulado, log=log, **kw):
            raise SystemExit(f"Pré-voo do drone {k} reprovado. Nada foi ligado.")
    P = np.array([d.posicao for d in drones])
    if distancia_minima(P) < F.d_seg:
        raise SystemExit(f"Drones a {distancia_minima(P) * 100:.0f} cm no chão (mínimo {F.d_seg * 100:.0f} cm).")

    dt = 1 / F_CTRL
    K = ganho(dt)
    malhas = [MalhaExterna(K, dt, F.ki_xy if integral else 0.0, F.integrador_xy_max, F.ki_z) for _ in drones]
    yaws = [d.atitude[2] for d in drones]
    pwm_hover = [C.voo.pwm_hover_padrao] * n
    ctrl_c, desde, parada, registro = pedidos if pedidos is not None else [0], [{} for _ in drones], None, []

    def ao_ctrl_c(_s, _q):
        ctrl_c[0] += 1
        if ctrl_c[0] == 1:
            log("\n   Ctrl+C: pousando todos. (De novo = corta os motores.)")
        else:
            for d in drones:
                d.parada_de_emergencia()
    pedido = "Ctrl+C" if pedidos is None else "pouso pedido"
    if pedidos is None:                       # signal só na thread principal; a ponte usa os pedidos
        signal.signal(signal.SIGINT, ao_ctrl_c)

    try:
        # ---- A. decolagem simultânea pelo firmware e hover
        for i, d in enumerate(drones):
            d.manter_vivo()
            if not d.armar():
                p = Parar(f"drone {i + 1}: firmware recusou armar ({d.motivo_supervisor})", cortar=True)
                p.drone = i
                raise p
        time.sleep(0.2)
        prog["fase"] = "decolagem"
        log(f"\n== Decolando {n} drones até {F.altura} m ==  (Ctrl+C pousa todos; duas vezes corta)")
        for d, psi in zip(drones, yaws):
            d.decolar(F.altura, C.voo.tempo_decolagem, psi)
        fim = time.time() + C.voo.tempo_decolagem + 2.0
        while time.time() < fim:
            _conferir_todos(drones, None, desde, ctrl_c, pedido)
            for d in drones:
                d.manter_vivo()
            time.sleep(0.05)
        pwm_hover = [d.empuxo_de_hover() for d in drones]
        log("   empuxo de hover: " + ", ".join(f"{p:.0f}" for p in pwm_hover) + " PWM")

        # ---- B. formação: laço a 50 Hz
        P = np.array([d.posicao for d in drones])
        centroide = (P - D).mean(axis=0)
        t, Xr, Ur = referencia_do_centroide(nome, centroide)
        prog.update(fase="trajetória", duracao=float(t[-1]), caminho=Xr[::5, 0:3].tolist())
        log(f"\n== Formação de {n} drones, trajetória '{nome}' ({t[-1]:.0f} s), "
            f"{'com' if integral else 'sem'} integrador horizontal ==")
        for d in drones:
            d.preparar_comando_atitude()
        inicio = time.time()
        for k in range(len(t)):
            P = np.array([d.posicao for d in drones])
            V = np.array([d.velocidade for d in drones])
            Ep = erro_composto(P, Xr[k, 0:3], D)
            _conferir_todos(drones, Ep, desde, ctrl_c, pedido)
            linha = [t[k]]
            for i, d in enumerate(drones):
                xr = Xr[k].copy()
                xr[0:3] = P[i] - Ep[i]                          # a malha externa vê o erro composto como erro de posição
                phi, theta, u1 = malhas[i].comando(P[i], V[i], d.atitude[2], xr, Ur[k])
                _, _, _, pwm = setpoint_para_firmware(phi, theta, u1)
                d.comandar_atitude(phi, theta, pwm)
                d.manter_vivo()
                linha += [*P[i], *(Xr[k, 0:3] + D[i]), *Ep[i], phi, theta, pwm]
            registro.append(linha)
            prog.update(t=float(t[k]), ref=Xr[k, 0:3].tolist(), alvos=(Xr[k, 0:3] + D).tolist(),
                        erros=np.linalg.norm(Ep, axis=1).tolist())
            time.sleep(max(0.0, inicio + (k + 1) * dt - time.time()))
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p

    # ---- C. pouso de todos, cada um na sua thread (descida às cegas só no drone que perdeu a posição)
    prog.update(fase="pouso", alvos=None)
    try:
        def terminar(i, d):
            if d.em_emergencia:
                return
            alvo = parada is not None and parada.drone in (i, None)
            if parada and parada.cortar and alvo:
                d.parada_de_emergencia()
            elif parada and parada.as_cegas and alvo:
                descida_as_cegas(d, pwm_hover[i], log)
            else:
                pousar(d, pwm_hover[i], yaws[i], log)
            d.armar(False)
        threads = [threading.Thread(target=terminar, args=(i, d)) for i, d in enumerate(drones)]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        log("Motores desligados.")
    finally:
        prog["fase"] = "fim"
        if pedidos is None:
            signal.signal(signal.SIGINT, signal.default_int_handler)
    return registro, D


# ---------------------------------------------------------------------------------------------- registro
def salvar(registro, n, nome, integral, log=print):
    cab = ["t"]
    for i in range(1, n + 1):
        cab += [f"{c}{i}" for c in ("x", "y", "z", "x_ref", "y_ref", "z_ref", "ex", "ey", "ez",
                                    "phi_cmd", "theta_cmd", "pwm")]
    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    quando = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    arquivo = config.REGISTROS / f"formacao_{n}drones_{nome}_{'lqi' if integral else 'lqr'}_{quando}.csv"
    with open(arquivo, "w", newline="") as f:
        csv.writer(f).writerows([cab, *registro])
    log(f"Registro: {arquivo}")
    return arquivo


def metricas(registro, D):
    """Seção 6, item 4: erro RMS de cada drone, erro geométrico da formação e distância mínima (cm)."""
    r = np.array(registro)
    n = len(D)
    P = np.stack([r[:, 1 + 12 * i:4 + 12 * i] for i in range(n)], 1)        # amostras × n × 3
    R = np.stack([r[:, 4 + 12 * i:7 + 12 * i] for i in range(n)], 1)
    rms = np.sqrt(np.mean(np.sum((P - R) ** 2, axis=2), axis=0)) * 100
    pares = [(i, j) for i in range(n) for j in range(i + 1, n)]
    geo = np.array([np.linalg.norm((P[:, i] - P[:, j]) - (D[i] - D[j]), axis=1) for i, j in pares])
    dist = np.array([np.linalg.norm(P[:, i] - P[:, j], axis=1) for i, j in pares])
    return dict(rms=rms, formacao_rms=np.sqrt(np.mean(geo ** 2)) * 100, formacao_max=geo.max() * 100,
                distancia_min=dist.min() * 100)


def resumo(m):
    return ("   erro RMS de rastreamento: " + ", ".join(f"drone {i + 1} {v:.1f} cm" for i, v in enumerate(m["rms"]))
            + f"\n   erro da formação: RMS {m['formacao_rms']:.1f} cm, máximo {m['formacao_max']:.1f} cm"
            + f"\n   menor distância entre drones: {m['distancia_min']:.0f} cm")
