"""Interface comum dos cinco métodos (secção 8 de PROMPT.md).

metodo(drones, funcoes, atual, p) -> (atribuição {drone: função ou None}, info)
Todos recebem a mesma capacidade conservadora, as mesmas funções e os mesmos pesos.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment

from .modelo import Capacidade, admissivel, custo, distancia, margem
from .negociacao import Agente, negociar, pontuacao_ca, pontuacao_cbaa


@dataclass(frozen=True)
class Drone:
    id: str
    posicao: tuple[float, float, float]
    capacidade: Capacidade


def rigida(drones, funcoes, atual, p):
    """Formação rígida: nunca realoca."""
    return dict(atual), {}


def heuristica(drones, funcoes, atual, p):
    """Mais capaz com a mais exigente, enquanto for admissível."""
    livres = sorted(funcoes, key=lambda f: -f.q_req)
    out = {}
    for d in sorted(drones, key=lambda d: -d.capacidade.conservadora):
        f = next((f for f in livres if admissivel(margem(d.capacidade.conservadora, f.q_req), p)), None)
        out[d.id] = f.nome if f else None
        if f:
            livres.remove(f)
    return out, {}


def hungaro(drones, funcoes, atual, p):
    """Húngaro centralizado com o mesmo J_ij; inadmissível custa mais que qualquer soma admissível."""
    grande = 1e6
    C = np.full((len(drones), len(funcoes)), grande)
    for i, d in enumerate(drones):
        for k, f in enumerate(funcoes):
            m = margem(d.capacidade.conservadora, f.q_req)
            if admissivel(m, p):
                C[i, k] = custo(distancia(d.posicao, f.posicao), m, f.nome != atual.get(d.id), p)
    out = {d.id: None for d in drones}
    for i, k in zip(*linear_sum_assignment(C)):
        if C[i, k] < grande:
            out[drones[i].id] = funcoes[k].nome
    return out, {}


def _leilao(pontuar):
    def metodo(drones, funcoes, atual, p, **rede):
        ags = [Agente(d.id, i, d.posicao, d.capacidade, atual.get(d.id)) for i, d in enumerate(drones)]
        r = negociar(ags, funcoes, pontuar, p, **rede)
        if not r.consenso:      # estado seguro: ninguém troca; quem ficou inadmissível sai (pouso)
            cap = {d.id: d.capacidade.conservadora for d in drones}
            req = {f.nome: f.q_req for f in funcoes}
            return {i: j if j is not None and admissivel(margem(cap[i], req[j]), p) else None
                    for i, j in atual.items()}, {"resultado": r}
        return r.atribuicao, {"resultado": r}
    return metodo


cbaa = _leilao(pontuacao_cbaa)
ca_cbaa = _leilao(pontuacao_ca)

METODOS = {"rigida": rigida, "heuristica": heuristica, "hungaro": hungaro, "cbaa": cbaa, "ca_cbaa": ca_cbaa}
