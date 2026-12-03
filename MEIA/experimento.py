"""Fase B: experiência sintética de degradação, sem física (secções 6, 7B, 10 de PROMPT.md).

Três drones, três funções, capacidade do A1 cai em degrau em t = T_DEG. A estimativa é o oracle
(estimada = real, incerteza 0): testa a negociação sem o estimador. As transições são instantâneas,
porque aqui não há dinâmica; tempo de recuperação e erro de trajetória só fazem sentido na Fase C.

Critério de cumprimento (definido antes): a função j está cumprida em t se algum drone está
atribuído a ela e a sua capacidade REAL é ≥ Q_req_j. Funções sem drone contam como não cumpridas.
"""
import json
import math
import platform
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from .metodos import METODOS, Drone
from .modelo import G, Capacidade, Funcao, Pesos, margem, q_hat

RESULTADOS = Path(__file__).parent / "results"
DT, T_FIM, T_DEG = 0.1, 20.0, 5.0     # s
SEMENTE = 0

FUNCOES = [Funcao("F1", 12.0, (0.0, 0.0, 1.0)),       # exigente
           Funcao("F2", 11.0, (1.0, 0.0, 1.0)),       # moderada
           Funcao("F3", G, (2.0, 0.0, 1.0))]          # simples (hover)
CAP_INICIAL = {"A1": 13.5, "A2": 11.8, "A3": 13.5}    # m/s², teste sintético de lógica, não dados de voo
ATRIBUICAO_INICIAL = {"A1": "F1", "A2": "F2", "A3": "F3"}
CENARIOS = {"leve": 13.0, "significativa": 10.5, "critica": 9.0}   # capacidade do A1 depois de T_DEG


@dataclass(frozen=True)
class Histerese:
    """Parâmetros de engenharia, a investigar. Margens em m/s², tempo em s."""
    limiar_inicio: float = 0.5
    limiar_recuperacao: float = 0.8
    intervalo_min: float = 1.0


class Gatilho:
    """Decide quando renegociar. Só há o que decidir quando as capacidades mudaram desde a última
    negociação. Inviabilidade (margem < delta) passa por cima da histerese."""

    def __init__(self, p: Pesos, h: Histerese | None, caps: dict[str, float]):
        self.p, self.h, self.caps_negociadas = p, h, dict(caps)
        self.armado, self.t_ultima = True, -math.inf

    def __call__(self, t: float, margens: dict[str, float | None], caps: dict[str, float]) -> str | None:
        ms = [m for m in margens.values() if m is not None]
        m_min = min(ms, default=math.inf)
        if self.h is not None and m_min > self.h.limiar_recuperacao:
            self.armado = True
        if caps == self.caps_negociadas:
            return None
        if m_min < self.p.delta:
            motivo = "inviabilidade"
        elif self.h is None:
            motivo = "estimativa mudou"
        elif self.armado and m_min < self.h.limiar_inicio and t - self.t_ultima >= self.h.intervalo_min:
            motivo, self.armado = "margem baixa", False
        else:
            return None
        self.caps_negociadas, self.t_ultima = dict(caps), t
        return motivo


def desempenho(atrib: dict[str, str | None], cap_real: dict[str, float], funcoes=FUNCOES) -> float:
    """P(t): proporção ponderada das funções originais cumpridas."""
    req = {f.nome: f.q_req for f in funcoes}
    cumpridas = {j for i, j in atrib.items() if j is not None and cap_real[i] >= req[j]}
    return sum(f.peso for f in funcoes if f.nome in cumpridas) / sum(f.peso for f in funcoes)


def correr(cenario: str, metodo: str, p: Pesos = Pesos(), h: Histerese | None = Histerese()) -> dict:
    tempos = np.arange(0.0, T_FIM + DT / 2, DT)
    req = {f.nome: f.q_req for f in FUNCOES}
    posicao = {f.nome: f.posicao for f in FUNCOES}
    pos = {i: posicao[j] for i, j in ATRIBUICAO_INICIAL.items()}
    atrib = dict(ATRIBUICAO_INICIAL)
    gatilho = Gatilho(p, h, CAP_INICIAL)
    P, eventos, msgs, rondas, m_min = [], [], 0, 0, math.inf
    for t in tempos:
        cap = dict(CAP_INICIAL, A1=CENARIOS[cenario]) if t >= T_DEG else dict(CAP_INICIAL)
        caps = {i: Capacidade(real=c, estimada=c) for i, c in cap.items()}     # oracle
        margens = {i: margem(caps[i].conservadora, req[j]) if j else None for i, j in atrib.items()}
        motivo = None if metodo == "rigida" else gatilho(t, margens, {i: c.estimada for i, c in caps.items()})
        if motivo:
            drones = [Drone(i, pos[i], caps[i]) for i in sorted(caps)]
            nova, info = METODOS[metodo](drones, FUNCOES, atrib, p)
            r = info.get("resultado")
            if r:
                msgs, rondas = msgs + r.mensagens, rondas + r.rondas
            trocas = sum(nova[i] != atrib[i] for i in atrib)
            eventos.append(dict(t=round(float(t), 3), motivo=motivo, antes=atrib, depois=nova, trocas=trocas,
                                estado=r.estado if r else None, rondas=r.rondas if r else None,
                                mensagens=r.mensagens if r else None))
            atrib = nova
            pos.update({i: posicao[j] for i, j in atrib.items() if j})   # transição instantânea
            margens = {i: margem(caps[i].conservadora, req[j]) if j else None for i, j in atrib.items()}
        m_min = min([m_min] + [m for m in margens.values() if m is not None])
        P.append(desempenho(atrib, cap))
    P = np.array(P)
    return dict(cenario=cenario, metodo=metodo, histerese=h is not None,
                R=float(np.mean(P)),     # (1/T)∫P dt com amostragem uniforme
                renegociacoes=len(eventos), trocas=sum(e["trocas"] for e in eventos),
                mensagens=msgs, rondas=rondas, margem_min=m_min,
                nao_atribuidas_final=sorted(set(req) - set(atrib.values())),
                atribuicao_final=atrib, eventos=eventos, t=tempos.tolist(), P=P.tolist())


def _versao() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                              cwd=Path(__file__).parent).stdout.strip()
    except OSError:
        return "?"


def q_hat_modelo() -> dict:
    """Q_hat do modelo cf2x_L250 (mapa PWM → empuxo linear de simulador/malha_externa.py). Não validado."""
    from simulador.malha_externa import EMPUXO_POR_PWM, MASSA, PWM_LIMITE_RPYT
    pwm_hover = MASSA * G / EMPUXO_POR_PWM
    return dict(pwm_hover=pwm_hover, pwm_lim=PWM_LIMITE_RPYT, q_hat=q_hat(PWM_LIMITE_RPYT, pwm_hover))


def principal() -> None:
    RESULTADOS.mkdir(exist_ok=True)
    p = Pesos()
    corridas = [correr(c, m, p, h) for c in CENARIOS for m in METODOS for h in (Histerese(), None)]
    meta = dict(git=_versao(), python=platform.python_version(), numpy=np.__version__, semente=SEMENTE,
                dt=DT, t_fim=T_FIM, t_deg=T_DEG, pesos=asdict(p), histerese=asdict(Histerese()),
                funcoes=[asdict(f) for f in FUNCOES], cap_inicial=CAP_INICIAL, cenarios=CENARIOS,
                q_hat_modelo=q_hat_modelo())
    (RESULTADOS / "fase_b.json").write_text(json.dumps(dict(meta=meta, corridas=corridas), indent=1,
                                                       ensure_ascii=False, default=str))

    print(f"{'cenário':14}{'método':11}{'hist':>5}{'R':>7}{'reneg':>6}{'trocas':>7}{'msgs':>6}"
          f"{'margem_min':>11}  atribuição final")
    for c in corridas:
        print(f"{c['cenario']:14}{c['metodo']:11}{'sim' if c['histerese'] else 'não':>5}{c['R']:7.3f}"
              f"{c['renegociacoes']:6d}{c['trocas']:7d}{c['mensagens']:6d}{c['margem_min']:11.2f}  "
              f"{c['atribuicao_final']}")
    q = meta["q_hat_modelo"]
    print(f"\nQ_hat do modelo cf2x_L250: PWM_hover = {q['pwm_hover']:.0f}, Q_hat = {q['q_hat']:.2f} m/s² (não validado)")
    _figura([c for c in corridas if c["histerese"]])
    print(f"Resultados: {RESULTADOS / 'fase_b.json'}, {RESULTADOS / 'fase_b.png'}")


def _figura(corridas: list[dict]) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, eixos = plt.subplots(1, len(CENARIOS), figsize=(12, 3.4), sharey=True)
    for ax, cen in zip(eixos, CENARIOS):
        for k, c in enumerate(x for x in corridas if x["cenario"] == cen):
            ax.step(c["t"], np.array(c["P"]) - 0.015 * k, where="post", label=c["metodo"])
        ax.axvline(T_DEG, color="gray", ls=":", lw=1)
        ax.set(title=f"{cen}: A1 → {CENARIOS[cen]} m/s²", xlabel="t (s)", ylim=(0, 1.08))
    eixos[0].set_ylabel("P(t)")
    fig.suptitle("Fase B, oracle de capacidade (curvas deslocadas 0,015 para não se taparem)", fontsize=9)
    eixos[-1].legend(fontsize=8, loc="lower left")
    fig.tight_layout()
    fig.savefig(RESULTADOS / "fase_b.png", dpi=130)
