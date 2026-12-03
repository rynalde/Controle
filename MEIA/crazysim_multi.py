"""Fase C: N Crazyflies no CrazySim, um agente lógico por drone (só simulação).

Reaproveita simulador/crazysim.py (Simulador com N drones, Ligacao cflib) e simulador/malha_externa.py
(MalhaExterna, conversões). Aqui ficam só o visualizador, a negociação e as missões.

Nunca há URI de rádio: só udp:// do simulador.
"""
import atexit
import csv
import json
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from simulador.crazysim import Ligacao, Simulador
from simulador.malha_externa import (EMPUXO_POR_PWM, F_CTRL, MASSA, PWM_LIMITE_RPYT, MalhaExterna, setpoint_para_firmware)
from simulador.modelo import ALTURA, SAIDA, G, dlqr, referencia, suave7

from .metodos import Drone, ca_cbaa
from .modelo import Capacidade, Funcao, Pesos, q_hat, q_req_referencia
from .experimento import RESULTADOS

TOLERANCIA = 0.10        # m: a função de hover está cumprida se o drone (pose verdadeira) está a < 10 cm do lugar
SLOTS = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]   # m, lugares no chão e na formação (1 m entre drones)


class SimuladorMulti(Simulador):
    """O Simulador de simulador/crazysim.py com N drones e o visualizador do MuJoCo.

    abrir_janela() abre o visualizador (MEIA/janela.py), com o rasto e o texto em self.texto.
    """

    def __init__(self, spawn: list[tuple[float, float]], log=print):
        self.texto, self.janela = "", None
        super().__init__(spawn, log=log)

    def abrir_janela(self):
        """Abre o visualizador (MEIA/janela.py) num processo próprio, que lê qpos e o texto de memória
        partilhada: o desenho não compete com a física. Chamar com os drones no chão e já ligados."""
        from multiprocessing import shared_memory
        from .janela import TEXTO_MAX
        modelo = SAIDA / "meia" / "modelo_multi.mjb"
        modelo.parent.mkdir(parents=True, exist_ok=True)
        mujoco.mj_saveModel(self.m, str(modelo), None)
        self._shm_q = shared_memory.SharedMemory(create=True, size=self.m.nq * 8)
        self._shm_t = shared_memory.SharedMemory(create=True, size=TEXTO_MAX)
        self._shm_t.buf[:] = bytes(TEXTO_MAX)
        self._qpos_partilhado = np.ndarray((self.m.nq,), np.float64, self._shm_q.buf)
        self.janela = subprocess.Popen([sys.executable, "-m", "MEIA.janela", str(modelo), self._shm_q.name,
                                        self._shm_t.name, *[str(a._body_id) for a in self.agentes]],
                                       cwd=Path(__file__).parent.parent)
        atexit.register(self.janela.kill)

    def _apos_passo(self, k):
        if self.janela is not None and k % 20 == 0:       # 50 Hz para a janela
            self._qpos_partilhado[:] = self.d.qpos
            t = self.texto.encode()[:len(self._shm_t.buf) - 1]
            self._shm_t.buf[:len(t) + 1] = t + b"\0"

    def fechar(self):
        self.rodando = False
        self.thread.join(timeout=2)
        if self.janela is not None:
            self.janela.terminate()
            self._shm_q.close(); self._shm_q.unlink()
            self._shm_t.close(); self._shm_t.unlink()
        super().fechar()


def arrancar(spawn, log=print, tentativas: int = 3):
    """Simulador + ligações cflib. Às vezes o cflib não chega a um firmware logo no arranque, sem nada
    nos logs (intermitente); nesse caso fecha tudo e recomeça."""
    for tentativa in range(1, tentativas + 1):
        sim, ligs = SimuladorMulti(spawn, log), []
        try:
            if not sim.conectado.wait(20):
                raise RuntimeError("Os firmwares não conectaram ao simulador em 20 s.")
            for q in range(len(spawn)):
                ligs.append(Ligacao(q, log))
            return sim, ligs
        except RuntimeError as erro:
            log(f"Arranque falhou ({erro}); tentativa {tentativa} de {tentativas}.")
            for l in ligs:
                l.fechar()
            sim.fechar()
            if tentativa == tentativas:
                raise
            time.sleep(2.0)


# Cenários. 'degradacao' é a degradação VIRTUAL (tipo 1 do PROMPT): só muda a capacidade comunicada,
# com as exigências sintéticas da Fase B. 'fisica' é a redução física simulada do empuxo (tipo 3):
# a força dos rotores do A1 cai para EFICIENCIA_A1; as funções têm exigências calculadas da referência.
CAP_VIRTUAL = {"A1": 13.5, "A2": 11.8, "A3": 13.5}
REQ_SINTETICA = {"F1": 12.0, "F2": 11.0, "F3": G}
A1_DEGRADADO, T_DEG = 10.5, 5.0          # m/s² (virtual), s depois do início da malha externa
EFICIENCIA_A1 = 0.80                     # cenário 'fisica': fração da força de cada rotor do A1
OSCILACAO = {"F1": (0.3, 2.0), "F2": (0.3, 2.6), "F3": (0.0, 1.0)}   # sobe-desce: amplitude (m), período (s)
CENARIOS = ("hover", "degradacao", "fisica")


def referencia_funcao(centro, amplitude: float, periodo: float, dt: float, duracao: float = 60.0):
    """Referência (X, U) da função a partir do seu início: sobe-desce vertical em volta do lugar,
    com a amplitude a subir suave em 2 s. Amplitude 0 = hover."""
    t = np.arange(0.0, duracao, dt)
    z = amplitude * suave7(t / 2.0) * np.sin(2 * np.pi * t / periodo)
    return referencia(t, np.asarray(centro, float) + np.stack([0 * t, 0 * t, z], 1), 3)


def missao(cenario: str = "hover", metodo: str = "ca_cbaa", n: int = 3, duracao: float = 10.0,
           ver: bool = False, estimador: bool = False, esperar: bool = False, log=print) -> dict:
    """Os agentes negociam (CA-CBAA), decolam e cumprem as funções com a malha externa.

    Capacidade: estimador=False usa o oracle (e × Q̂ do modelo); estimador=True usa a estimativa
    conservadora de cada agente a partir da própria telemetria (estimacao.py). Os estimadores correm
    sempre, para comparar com o oracle; só decidem com estimador=True.
    esperar=True (com o estimador): quando um agente publica uma queda de capacidade, larga a função,
    segura o centro do seu lugar e só comunica o novo valor depois de uma janela inteira de dados de depois
    da queda (JANELA s). Troca a reação imediata, que usa um valor ainda otimista, por uma só realocação.

    Em cada passo: capacidade comunicada → Gatilho (histerese) → CA-CBAA → plano de transição →
    separação prevista ≥ D_MIN? → executar. metodo='rigida' nunca renegoceia (linha de base).
    """
    from .estimacao import BANDA, JANELA, Estimador
    from .experimento import Gatilho, Histerese
    from .modelo import margem
    from .transicao import D_MIN, planear, separacao_minima

    if cenario not in CENARIOS or metodo not in ("ca_cbaa", "rigida"):
        raise ValueError(f"cenário em {CENARIOS}, método em ('ca_cbaa', 'rigida')")
    pesos, dt = Pesos(), 1 / F_CTRL
    spawn = SLOTS[:n]
    ids = [f"A{i + 1}" for i in range(n)]
    lugar = {f"F{k + 1}": np.array([x, y, ALTURA]) for k, (x, y) in enumerate(spawn)}
    oscila = {j: OSCILACAO[j] if cenario == "fisica" else (0.0, 1.0) for j in lugar}
    ref_f = {j: referencia_funcao(lugar[j], *oscila[j], dt) for j in lugar}
    req = dict(REQ_SINTETICA) if cenario == "degradacao" else {j: q_req_referencia(ref_f[j][0], dt) for j in lugar}
    q_modelo = q_hat(PWM_LIMITE_RPYT, MASSA * G / EMPUXO_POR_PWM)
    if cenario != "hover":
        duracao = max(duracao, 20.0)

    def eficiencia(t: float) -> dict:
        return {i: EFICIENCIA_A1 if cenario == "fisica" and i == "A1" and t >= T_DEG else 1.0 for i in ids}

    def comunicada(t: float) -> dict:
        if estimador:
            return dict(comunicado)
        if cenario == "degradacao":
            return dict(CAP_VIRTUAL, A1=A1_DEGRADADO) if t >= T_DEG else dict(CAP_VIRTUAL)
        return {i: e * q_modelo for i, e in eficiencia(t).items()}      # oracle: e × Q̂ do modelo

    est = {i: Estimador(q_modelo, dt) for i in ids}
    comunicado = {i: est[i].capacidade(0.0).conservadora for i in ids}   # o que os outros agentes veem
    espera, segura = {}, {}                        # drone → instante da deteção / ponto onde segura
    publicacoes = []                               # (t, drone, valor publicado)
    funcoes = [Funcao(j, req[j], tuple(lugar[j])) for j in lugar]
    log("Exigências: " + ", ".join(f"{j} {req[j]:.2f} m/s²" for j in lugar))

    def negociar(pos: dict, cap: dict, atual: dict):
        drones = [Drone(i, tuple(pos[i]), Capacidade(real=q_modelo * eficiencia(t)[i], estimada=cap[i])) for i in ids]
        t0 = time.perf_counter()
        atrib, info = ca_cbaa(drones, funcoes, atual, pesos)
        return atrib, info["resultado"], time.perf_counter() - t0

    t = 0.0
    atrib, r, _ = negociar({i: (*spawn[k], 0.0) for k, i in enumerate(ids)}, comunicada(0.0), {})
    log(f"Negociação inicial (CA-CBAA): {atrib} ({r.estado}, {r.rondas} rondas, {r.mensagens} mensagens)")
    if r.estado != "completa":
        raise RuntimeError("Sem atribuição completa: a missão não começa.")
    eventos = [dict(t=None, motivo="inicial", depois=dict(atrib), estado=r.estado, rondas=r.rondas,
                    mensagens=r.mensagens)]

    fase = {i: 0 for i in ids}                     # passo em que o drone começou a sua função
    plano = None                                   # (k0, refs, móveis) da transição em curso
    gatilho = Gatilho(pesos, Histerese(), comunicada(0.0))

    def ref_de(i: str, k: int):
        X, U = ref_f[atrib[i]]
        idx = min(k - fase[i], len(X) - 1)
        return X[idx], U[idx]

    sim, ligs = arrancar(spawn, log)
    reg, P, transito, abortado = [], [], [], None
    try:
        if ver:
            sim.abrir_janela()
            time.sleep(2.0)
        time.sleep(1.0)
        # referencial: o agente sabe onde decolou (spawn); a estimativa no chão vira esse ponto
        desvio = [np.array([*spawn[q], 0.0]) - ligs[q].medir()[0] for q in range(n)]
        externas = [MalhaExterna(dlqr(dt), dt) for _ in range(n)]
        for l in ligs:
            l.cf.commander.send_setpoint(0, 0, 0, 0)
            l.cf.commander.send_notify_setpoint_stop()
            l.cf.supervisor.send_arming_request(True)
        time.sleep(1.0)
        log(f"Decolando os {n} para {ALTURA} m (high-level commander) ...")
        sim.texto = "decolando"
        for l in ligs:
            l.cf.high_level_commander.takeoff(ALTURA, 4.0)
        time.sleep(6.0)
        log(f"Malha externa ({F_CTRL:.0f} Hz) por {duracao:.0f} s, cenário '{cenario}', método '{metodo}' ...")
        inicio = time.time()
        for k in range(int(duracao * F_CTRL)):
            t = k * dt
            ef = eficiencia(t)
            sim.eficiencia = [ef[i] for i in ids]
            reais = sim.poses()
            medidas = [l.medir() for l in ligs]
            pos = {i: medidas[q][0] + desvio[q] for q, i in enumerate(ids)}

            liberar = [i for i in espera if t >= espera[i] + JANELA]
            for i in liberar:                            # janela inteira depois da queda: comunica
                del espera[i]
                comunicado[i] = est[i].forcar_publicacao() - est[i].incerteza
                publicacoes.append((round(t, 3), i, est[i].publicada))
                log(f"   t = {t:.2f} s: {i} comunica Q̂ = {est[i].publicada:.2f} m/s² depois de esperar {JANELA:.0f} s")

            # agentes: capacidade comunicada → gatilho → negociação → plano → verificação
            cap = comunicada(t)
            margens = {i: margem(cap[i], req[atrib[i]]) if atrib[i] else None for i in ids}
            # durante uma transição só a inviabilidade interrompe (replaneia a partir do estado medido)
            inviavel = any(m is not None and m < pesos.delta for m in margens.values())
            motivo = gatilho(t, margens, cap) if metodo == "ca_cbaa" and (plano is None or inviavel) else None
            if motivo:
                nova, r, latencia = negociar(pos, cap, atrib)
                ev = dict(t=round(t, 3), motivo=motivo, antes=dict(atrib), depois=dict(nova), estado=r.estado,
                          rondas=r.rondas, mensagens=r.mensagens, latencia_s=latencia)
                moveis = [i for i in ids if nova[i] and (nova[i] != atrib[i] or (plano and i in plano[2]))]
                origem = {i: pos[i] if i in moveis else ref_de(i, k)[0][0:3] for i in ids}   # quem se move parte do estado medido
                destino = {i: lugar[nova[i]] if i in moveis else origem[i] for i in ids}
                _, refs, plano_info = planear(origem, destino, dt, vel={i: medidas[q][1] for q, i in enumerate(ids)},
                                              q_lim={i: cap[i] - pesos.delta for i in ids},
                                              reserva=pesos.delta)
                L = len(refs[ids[0]][0])
                for i in ids:                            # quem fica continua a sua função durante a transição
                    if i in segura and i not in moveis:
                        refs[i] = (np.tile(np.r_[segura[i], np.zeros(9)], (L, 1)), np.tile([G, 0, 0, 0], (L, 1)))
                    elif i not in moveis:
                        X, U = ref_f[atrib[i]]
                        idx = np.minimum(np.arange(k - fase[i], k - fase[i] + L), len(X) - 1)
                        refs[i] = (X[idx], U[idx])
                ev["separacao_prevista_m"] = separacao_minima(refs)
                ev["plano"] = plano_info
                ev["executado"] = (r.estado == "completa" and ev["separacao_prevista_m"] >= D_MIN and bool(moveis)
                                   and all(x["exequivel"] for x in plano_info.values()))
                if ev["executado"]:                      # senão, estado seguro: todos mantêm o que fazem
                    atrib, plano = nova, (k, refs, moveis)
                    for i in moveis:
                        segura.pop(i, None)
                planos = ", ".join(f"{i} Q_req {x['q_req']:.2f}/{x['q_lim']:.2f} z_min {x['z_min']:.2f}"
                                   for i, x in plano_info.items())
                log(f"   t = {t:.2f} s: {motivo} → {nova} ({r.estado}, {r.rondas} rondas, "
                    f"separação prevista {ev['separacao_prevista_m']:.2f} m, plano {planos}, "
                    f"{'executado' if ev['executado'] else 'NÃO executado'})")
                eventos.append(ev)

            for i in liberar:                            # esperou e ninguém o mandou mover: volta à função
                if i in segura and not (plano and i in plano[2]):
                    segura.pop(i); fase[i] = k

            linha, cumpre = [t], {}
            for q, i in enumerate(ids):
                em_plano = plano is not None and i in plano[2]
                if em_plano:
                    x_ref, u_ref = plano[1][i][0][k - plano[0]], plano[1][i][1][k - plano[0]]
                elif i in segura:
                    x_ref = np.r_[segura[i], np.zeros(9)]; u_ref = np.array([G, 0.0, 0.0, 0.0])
                else:
                    x_ref, u_ref = ref_de(i, k)
                cumpre[i] = (not em_plano and i not in segura and atrib[i] is not None
                             and np.linalg.norm(reais[q] - x_ref[0:3]) < TOLERANCIA)
                p, vel, (phi_m, theta_m, psi_m) = pos[i], medidas[q][1], medidas[q][2]
                erro = np.linalg.norm(p - x_ref[0:3])
                if erro > 1.0 or max(abs(phi_m), abs(theta_m)) > np.radians(40) or p[2] < 0.15:
                    abortado = f"{i} em t = {t:.2f} s: erro {erro:.2f} m, altura {p[2]:.2f} m"
                    break
                phi, theta, u1 = externas[q].comando(p.copy(), vel.copy(), psi_m, x_ref, u_ref)
                sp = setpoint_para_firmware(phi, theta, u1)
                ligs[q].cf.commander.send_setpoint(*sp)
                if est[i].atualizar(sp[3], vel[2], phi_m, theta_m):
                    publicacoes.append((round(t, 3), i, est[i].publicada))
                    log(f"   t = {t:.2f} s: {i} publica Q̂ = {est[i].publicada:.2f} m/s²")
                    novo = est[i].capacidade(0.0).conservadora
                    if esperar and i not in espera and novo < comunicado[i] - BANDA:
                        espera[i], segura[i] = t, lugar[atrib[i]].copy()   # centro do lugar: a malha trava a queda com o empuxo máximo
                        log(f"   t = {t:.2f} s: {i} detecta queda: larga a função e segura a posição por {JANELA:.0f} s")
                    elif i not in espera:
                        comunicado[i] = novo
                linha += [*p, *reais[q], *x_ref[0:3], sp[3],
                          np.nan if est[i].janela_atual is None else est[i].janela_atual, est[i].publicada]
            if abortado:
                log(f"   ABORTADO: {abortado}")
                break
            transito.append(plano is not None)
            if plano and k + 1 - plano[0] >= len(plano[1][ids[0]][0]):
                for i in plano[2]:
                    fase[i] = k + 1                      # chegou: a função nova começa agora
                plano = None
            # P(t): função cumprida se o drone atribuído a ela está a < TOLERANCIA da referência da função
            P.append(np.mean([any(atrib[i] == j and cumpre[i] for i in ids) for j in lugar]))
            sim.texto = (f"t = {t:4.1f} s   P = {P[-1]:.2f}   {'TRANSIÇÃO' if plano else ''}\n"
                         + "\n".join(f"{i} → {atrib[i] or '-'}   Q = {cap[i]:5.2f}   empuxo {ef[i]:.0%}"
                                     for i in ids))
            reg.append(linha)
            time.sleep(max(0.0, inicio + (k + 1) * dt - time.time()))
    finally:
        log("Pousando ...")
        sim.texto = "pousando"
        for l in ligs:
            l.cf.commander.send_notify_setpoint_stop()
            l.cf.high_level_commander.land(0.0, 3.0)
        time.sleep(3.5)
        for l in ligs:
            l.cf.high_level_commander.stop()
            l.fechar()
        sim.fechar()

    nome = (cenario + ("" if metodo == "ca_cbaa" else f"_{metodo}") + ("_estimador" if estimador else "")
            + ("_esperar" if esperar and estimador else ""))
    return _guardar(nome, np.array(reg), np.array(P), np.array(transito), ids, atrib, eventos, req,
                    {i: q_modelo * e for i, e in eficiencia(t).items()}, sim.atraso_max, abortado, n,
                    passos=int(duracao * F_CTRL), publicacoes=publicacoes, q_nominal=q_modelo)


COLUNAS = ("x", "y", "z", "x_real", "y_real", "z_real", "x_ref", "y_ref", "z_ref", "pwm", "q_janela", "q_pub")


def _guardar(nome, reg, P, transito, ids, atrib, eventos, req, q_real_final, atraso_max, abortado, n,
             passos: int, publicacoes: list, q_nominal: float) -> dict:
    cab = ["t"] + [f"{i}_{c}" for i in ids for c in COLUNAS]
    (SAIDA / "meia").mkdir(parents=True, exist_ok=True)
    arquivo = SAIDA / "meia" / f"fase_c_{nome}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with open(arquivo, "w", newline="") as f:
        csv.writer(f).writerows([cab, *reg.tolist()])
    t = reg[:, 0]
    nc = len(COLUNAS)
    col = lambda q, a, b: reg[:, 1 + nc * q + a:1 + nc * q + b]
    real = np.stack([col(q, 3, 6) for q in range(n)], axis=1)            # (k, drone, xyz)
    ref = np.stack([col(q, 6, 9) for q in range(n)], axis=1)
    pwm = np.stack([col(q, 9, 10)[:, 0] for q in range(n)], axis=1)
    q_janela = np.stack([col(q, 10, 11)[:, 0] for q in range(n)], axis=1)
    q_pub = np.stack([col(q, 11, 12)[:, 0] for q in range(n)], axis=1)
    erro = np.linalg.norm(real - ref, axis=2)
    dist = min(np.linalg.norm(real[:, a] - real[:, b], axis=1).min() for a in range(n) for b in range(a + 1, n))
    pares = [e for e in eventos if e["t"] is not None]
    t_rec = None
    if t[-1] >= T_DEG and P[t >= T_DEG].min() < 1.0:
        falha = np.nonzero((t >= T_DEG) & (P < 1.0))[0]
        t_rec = float(t[falha[-1]] + (t[1] - t[0]) - T_DEG) if t[falha[-1]] < t[-1] - 1.0 else None
    # estimador: deteção = primeira publicação depois de T_DEG mais de uma banda abaixo do nominal
    det = [(tp, i, v) for tp, i, v in publicacoes if tp >= T_DEG and v < q_nominal - 0.3]
    estim = dict(publicacoes=publicacoes,
                 t_detecao_s={i: next((tp - T_DEG for tp, j, _ in det if j == i), None) for i in ids},
                 publicada_final={i: float(q_pub[-1, q]) for q, i in enumerate(ids)},
                 janela_media_ultimos_3s={i: float(np.nanmean(q_janela[t >= t[-1] - 3, q])) for q, i in enumerate(ids)},
                 janela_min_antes_da_falha={i: float(np.nanmin(q_janela[t < T_DEG, q])) if np.any(~np.isnan(q_janela[t < T_DEG, q])) else None
                                            for q, i in enumerate(ids)})
    res = dict(cenario=nome, arquivo=str(arquivo), exigencias=req, atribuicao_final=atrib, eventos=eventos,
               abortado=abortado, duracao=float(t[-1]),
               R=float(P.sum() / passos),     # depois de um abort, P = 0 até o fim previsto: nada sai do denominador
               t_recuperacao_s=t_rec, saturacao_pwm={i: float(np.mean(pwm[:, q] >= PWM_LIMITE_RPYT))
                                                      for q, i in enumerate(ids)},
               erro_rms_cm={i: float(np.sqrt(np.mean(erro[:, q] ** 2)) * 100) for q, i in enumerate(ids)},
               erro_max_cm={i: float(erro[:, q].max() * 100) for q, i in enumerate(ids)},
               distancia_min_m=float(dist), atraso_max_fisica_s=float(atraso_max),
               estimador=estim, q_real_final=q_real_final,
               tolerancia_m=TOLERANCIA)
    RESULTADOS.mkdir(exist_ok=True)
    (RESULTADOS / f"fase_c_{nome}.json").write_text(json.dumps(res, indent=1, ensure_ascii=False, default=str))
    _figura(nome, t, real, ref, P, pares, ids, q_janela, q_pub, q_nominal)
    return res


def _figura(nome, t, real, ref, P, eventos, ids, q_janela, q_pub, q_nominal):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a, c, b, d) = plt.subplots(1, 4, figsize=(19, 3.8))
    for q, i in enumerate(ids):
        linha, = a.plot(real[:, q, 0], real[:, q, 1], lw=1.5, label=f"{i} (verdadeira)")
        a.plot(ref[:, q, 0], ref[:, q, 1], "--", color=linha.get_color(), lw=0.8)
        c.plot(t, real[:, q, 2], lw=1.3, color=linha.get_color(), label=i)
        c.plot(t, ref[:, q, 2], "--", lw=0.8, color=linha.get_color())
        d.plot(t, q_janela[:, q], lw=0.7, alpha=0.5, color=linha.get_color())
        d.step(t, q_pub[:, q], where="post", lw=1.6, color=linha.get_color(), label=f"{i} publicada")
    a.set(xlabel="x (m)", ylabel="y (m)", title="Vista de cima (tracejado: referência)")
    a.set_aspect("equal", "datalim"); a.legend(fontsize=8); a.grid(alpha=0.3)
    c.set(xlabel="t (s)", ylabel="z (m)", title="Altura (tracejado: referência)"); c.grid(alpha=0.3)
    c.axvline(T_DEG, color="#e34948", ls=":", lw=1)
    b.step(t, P, where="post", color="#2a78d6")
    for e in eventos:
        b.axvline(e["t"], color="gray", ls=":", lw=1)
    b.set(xlabel="t (s)", ylabel="P(t)", ylim=(-0.05, 1.05), title="Desempenho funcional (pontilhado: renegociação)")
    b.grid(alpha=0.3)
    d.axhline(q_nominal, color="gray", ls="--", lw=0.8)
    d.axhline(EFICIENCIA_A1 * q_nominal, color="#e34948", ls="--", lw=0.8)
    d.axvline(T_DEG, color="#e34948", ls=":", lw=1)
    d.set(xlabel="t (s)", ylabel="Q (m/s²)", title="Capacidade estimada (fina: janela; tracejado: oracle)")
    d.legend(fontsize=8); d.grid(alpha=0.3)
    fig.suptitle(f"CrazySim, cenário '{nome}' (simulação; vermelho: degradação)", fontsize=10)
    fig.tight_layout()
    fig.savefig(RESULTADOS / f"fase_c_{nome}.png", dpi=130)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Missão com 3 Crazyflies no CrazySim (só simulação).")
    ap.add_argument("cenario", nargs="?", default="hover", choices=CENARIOS)
    ap.add_argument("metodo", nargs="?", default="ca_cbaa", choices=("ca_cbaa", "rigida"))
    ap.add_argument("--ver", action="store_true", help="abre o visualizador do MuJoCo")
    ap.add_argument("--estimador", action="store_true", help="capacidade estimada da telemetria em vez do oracle")
    ap.add_argument("--esperar", action="store_true", help="com --estimador: segura e espera uma janela antes de negociar")
    a = ap.parse_args()
    print(json.dumps(missao(a.cenario, a.metodo, ver=a.ver, estimador=a.estimador, esperar=a.esperar), indent=1, ensure_ascii=False, default=str))
