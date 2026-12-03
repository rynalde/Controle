"""CBAA (Choi, Brunet e How, 2009) e a extensão CA-CBAA, com troca de mensagens entre agentes.

Cada agente guarda só o seu estado local e conhece os outros pelas mensagens (y, z) dos vizinhos.
Uma ronda = fase de leilão (cada agente, sozinho) + fase de consenso (com o que recebeu).
Não há otimizador central: o observador só conta rondas e mensagens e verifica o consenso no fim.

Lances são tuplos comparáveis; o maior ganha. O último elemento é -ordem: desempate determinístico,
a menor ordem ganha. Os lances são calculados no início da negociação e ficam fixos.
"""
import random
from dataclasses import dataclass, field
from typing import Callable

from .modelo import Capacidade, Funcao, Pesos, admissivel, custo, distancia, margem

Lance = tuple


@dataclass
class Agente:
    id: str
    ordem: int
    posicao: tuple[float, float, float]
    capacidade: Capacidade
    funcao_atual: str | None = None
    lances: dict[str, Lance | None] = field(default_factory=dict)
    y: dict[str, Lance | None] = field(default_factory=dict)     # lance vencedor conhecido por função
    z: dict[str, str | None] = field(default_factory=dict)       # vencedor conhecido por função
    atribuida: str | None = None
    caixa: list[tuple[dict, dict]] = field(default_factory=list)
    estado: str = "ocioso"

    def iniciar(self, lances: dict[str, Lance | None]) -> None:
        self.lances = lances
        self.y = {j: None for j in lances}
        self.z = {j: None for j in lances}
        self.atribuida, self.caixa, self.estado = None, [], "a negociar"

    def leilao(self) -> None:
        if self.atribuida is not None:
            return
        validos = {j: c for j, c in self.lances.items() if c is not None and (self.y[j] is None or c > self.y[j])}
        if validos:
            j = max(validos, key=validos.get)
            self.atribuida, self.y[j], self.z[j] = j, validos[j], self.id

    def mensagem(self) -> tuple[dict, dict]:
        return dict(self.y), dict(self.z)

    def consenso(self) -> None:
        for y_k, z_k in self.caixa:
            for j, c in y_k.items():
                if c is not None and (self.y[j] is None or c > self.y[j]):
                    self.y[j], self.z[j] = c, z_k[j]
        self.caixa = []
        if self.atribuida is not None and self.z[self.atribuida] != self.id:
            self.atribuida = None                 # perdeu o leilão: volta a licitar na próxima ronda


Pontuacao = Callable[[Agente, list[Funcao], Pesos], dict[str, Lance | None]]


def pontuacao_cbaa(ag: Agente, funcoes: list[Funcao], p: Pesos) -> dict[str, Lance | None]:
    """CBAA convencional: deslocamento e troca de função. Ignora a capacidade."""
    return {f.nome: (1 / (1 + p.alpha * distancia(ag.posicao, f.posicao) / p.d_ref
                          + p.gamma * (f.nome != ag.funcao_atual)), -ag.ordem) for f in funcoes}


def pontuacao_ca(ag: Agente, funcoes: list[Funcao], p: Pesos) -> dict[str, Lance | None]:
    """CA-CBAA: só licita funções admissíveis (M_ij ≥ delta); lance = (−nº de opções, 1/(1+J_ij)).

    O primeiro termo (decisão de engenharia, hipótese a testar) dá prioridade a quem tem menos
    funções admissíveis, para que um agente degradado não fique sem função por guloseima do leilão.
    """
    m = {f.nome: margem(ag.capacidade.conservadora, f.q_req) for f in funcoes}
    ok = [f for f in funcoes if admissivel(m[f.nome], p)]
    lances: dict[str, Lance | None] = {f.nome: None for f in funcoes}
    for f in ok:
        j = custo(distancia(ag.posicao, f.posicao), m[f.nome], f.nome != ag.funcao_atual, p)
        lances[f.nome] = (-len(ok), 1 / (1 + j), -ag.ordem)
    return lances


@dataclass
class Resultado:
    atribuicao: dict[str, str | None]
    rondas: int
    mensagens: int
    consenso: bool
    completa: bool

    @property
    def estado(self) -> str:
        if not self.consenso:
            return "sem consenso"
        return "completa" if self.completa else "incompleta"


def negociar(agentes: list[Agente], funcoes: list[Funcao], pontuar: Pontuacao, p: Pesos,
             vizinhos: dict[str, list[str]] | None = None, perda: float = 0.0, semente: int = 0,
             max_rondas: int = 100) -> Resultado:
    """Rondas até o estado local de todos ficar parado por len(agentes) rondas seguidas (ou max_rondas).

    vizinhos=None é grafo completo. perda é a probabilidade de cada mensagem se perder.
    """
    rng = random.Random(semente)
    por_id = {a.id: a for a in agentes}
    if vizinhos is None:
        vizinhos = {a.id: [b.id for b in agentes if b is not a] for a in agentes}
    for a in agentes:
        a.iniciar(pontuar(a, funcoes, p))

    mensagens, parado, anterior, r = 0, 0, None, 0
    for r in range(1, max_rondas + 1):
        for a in agentes:
            a.leilao()
        for a in agentes:
            msg = a.mensagem()
            for v in vizinhos[a.id]:
                mensagens += 1
                if rng.random() >= perda:
                    por_id[v].caixa.append(msg)
        for a in agentes:
            a.consenso()
        agora = [(a.atribuida, tuple(a.y.items()), tuple(a.z.items())) for a in agentes]
        parado = parado + 1 if agora == anterior else 0
        anterior = agora
        if parado >= len(agentes):
            break

    atribuicao = {a.id: a.atribuida for a in agentes}
    donos = [j for j in atribuicao.values() if j is not None]
    consenso = (len(donos) == len(set(donos))
                and all(a.z == agentes[0].z for a in agentes)
                and all(a.z[j] == a.id for a in agentes if (j := a.atribuida) is not None))
    completa = {f.nome for f in funcoes} <= set(donos)
    for a in agentes:
        a.estado = "consenso" if consenso else "sem consenso"
    return Resultado(atribuicao, r, mensagens, consenso, completa)
