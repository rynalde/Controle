"""Checagens com os motores desligados, todas no mesmo formato.

Uma checagem é uma função `f(drone, log) -> (detalhe, problemas)`:
    detalhe    texto curto do que foi medido ("4,05 V")
    problemas  lista de frases; vazia = passou
Se não se aplica a este drone (ex.: Lighthouse no CrazySim), levanta NaoSeAplica.

executar() roda uma lista ordenada de (nome, função) e relatorio() imprime uma linha por checagem.

    pre_voo.py   a lista do pré-voo (bateria, mapa, Kalman, estações, pose de decolagem, ...)
    motores.py   teste de hélices e de bateria do firmware (gira os motores no chão)
    sinais.py    teste à mão: o sinal de cada eixo e do comando do LQR
"""
from dataclasses import dataclass, field


class NaoSeAplica(Exception):
    """A checagem não vale para este drone; o motivo vai para o relatório."""


@dataclass
class Resultado:
    nome: str
    detalhe: str = ""
    problemas: list = field(default_factory=list)
    aplicavel: bool = True

    @property
    def passou(self):
        return not self.problemas


def executar(checagens, drone, log=print):
    """Roda as checagens em ordem, todas, mesmo se uma falhar (o relatório mostra tudo de uma vez)."""
    resultados = []
    for nome, funcao in checagens:
        try:
            detalhe, problemas = funcao(drone, log)
            resultados.append(Resultado(nome, detalhe, list(problemas)))
        except NaoSeAplica as motivo:
            resultados.append(Resultado(nome, str(motivo), aplicavel=False))
    return resultados


def relatorio(resultados, log=print):
    """Uma linha por checagem. Devolve a lista de todos os problemas (vazia = aprovado)."""
    largura = max(len(r.nome) for r in resultados)
    for r in resultados:
        marca = "  --  " if not r.aplicavel else "  OK  " if r.passou else "FALHOU"
        log(f"   [{marca}] {r.nome:<{largura}}  {r.detalhe}")
        for p in r.problemas:
            log(f"            {'':<{largura}}  ↳ {p}")
    return [p for r in resultados for p in r.problemas]
