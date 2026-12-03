"""O pré-voo: drone parado no ponto de decolagem, nariz para +x, motores desligados.

A ordem importa: o teste de motores vem antes do Kalman (o firmware pausa o estimador com os motores
girando), e as estações e a pose são medidas com o Kalman já convergido.
"""
import time

import numpy as np

from ..config import LIMITES
from ..lighthouse import conferencia, mapa
from . import NaoSeAplica, executar, motores, relatorio

P, LH = LIMITES.pre_voo, LIMITES.lighthouse


def _exigir_lighthouse(drone):
    if drone.simulado:
        raise NaoSeAplica("o CrazySim não simula o Lighthouse")
    if not drone.capacidades.lighthouse:
        raise NaoSeAplica("sem deck Lighthouse (ver acima)")


def deck_lighthouse(drone, log):
    if drone.simulado:
        raise NaoSeAplica("o CrazySim não simula o deck")
    return ("detectado", []) if drone.capacidades.lighthouse else ("ausente", ["deck Lighthouse não detectado"])


def configuracao(drone, log):
    drone.configurar()
    return "Kalman, PID do firmware, high-level commander", []


def bateria(drone, log):
    problemas = []
    if drone.no_usb:
        problemas.append("cabo USB conectado (carregando): desconecte antes de voar")
    if drone.bateria < P.bateria_min:
        problemas.append(f"bateria em {drone.bateria:.2f} V (mínimo {P.bateria_min} V em solo)")
    return f"{drone.bateria:.2f} V", problemas


def mapa_do_drone(drone, log):
    _exigir_lighthouse(drone)
    problemas = mapa.comparar_com_sala(drone, log=lambda *_: None)
    return ("igual ao mapa da sala" if not problemas else "difere do mapa da sala"), problemas


def conferencia_do_mapa(drone, log):
    _exigir_lighthouse(drone)
    motivo = conferencia.validade()
    c = conferencia.ultima()
    return (f"aprovada em {c['quando']}" if not motivo else "pendente"), [motivo] if motivo else []


def kalman(drone, log):
    log("   reiniciando o estimador e esperando convergir (drone parado) ...")
    if drone.reiniciar_estimador():
        return "convergiu", []
    return "não convergiu", [f"o Kalman não convergiu em {P.kalman_espera_max:.0f} s"]


def estacoes(drone, log):
    """Por alguns segundos em repouso: todas as estações vistas, usadas pelo estimador, posição sem ruído."""
    _exigir_lighthouse(drone)
    falha = maior_falha = 0.0
    posicoes, taxas, fim = [], [], time.time() + LH.tempo_teste
    while time.time() < fim:
        falha = falha + 0.1 if drone.estacoes_ativas < LH.estacoes_min else 0.0
        maior_falha = max(maior_falha, falha)
        posicoes.append(drone.estado().posicao)
        taxas.append(drone.taxas_estacoes)
        time.sleep(0.1)
    taxas = np.mean(taxas, axis=0)
    espalhamento = np.ptp(posicoes, axis=0).max()
    problemas = [f"estação {i + 1} quase não é usada pelo estimador ({t:.0f} medições/s, mínimo "
                 f"{LH.taxa_min_estacao:.0f}): confira se está ligada, apontada para a área e sem obstáculos"
                 for i, t in enumerate(taxas) if t < LH.taxa_min_estacao]
    if maior_falha > LH.falha_max:
        problemas.append(f"estação base sumiu por {maior_falha:.1f} s: as duas têm de estar ligadas, em "
                         "canais diferentes e à vista do drone")
    if espalhamento > LH.espalhamento_max:
        problemas.append(f"posição em repouso varia {espalhamento * 100:.1f} cm (máx. {LH.espalhamento_max * 100:.0f} cm)")
    detalhe = (", ".join(f"estação {i + 1} {t:.0f}/s" for i, t in enumerate(taxas))
               + f"; maior falha {maior_falha:.1f} s; ruído {espalhamento * 100:.1f} cm")
    return detalhe, problemas


def pose_de_decolagem(drone, log):
    e = drone.estado()
    x, y, z = e.posicao
    problemas = []
    if abs(z) > P.altura_no_chao_max:
        problemas.append(f"no chão o z deveria ser ~0, está em {z:+.3f} m: o mapa do Lighthouse não confere")
    if e.inclinacao > np.radians(P.inclinacao_no_chao_max):
        problemas.append("drone fora de nível (ou de cabeça para baixo)")
    if abs(e.psi) > np.radians(P.guinada_no_chao_max):
        problemas.append(f"guinada de {np.degrees(e.psi):+.0f}°: gire o drone com o nariz para +x da sala "
                         "(perto de 180° = drone virado ou mapa espelhado)")
    if np.hypot(x, y) > P.distancia_origem_max:
        problemas.append(f"decolagem a {np.hypot(x, y):.2f} m da origem (máximo {P.distancia_origem_max} m)")
    detalhe = (f"({x:+.3f}, {y:+.3f}, {z:+.3f}) m, φ {np.degrees(e.phi):+.1f}°, θ {np.degrees(e.theta):+.1f}°, "
               f"ψ {np.degrees(e.psi):+.1f}°")
    return detalhe, problemas


def supervisor(drone, log):
    if drone.supervisor_travado:
        return "tombado ou travado", ["supervisor tombado ou travado: reinicie o drone"]
    return "pronto", []


def lista(testar_motores=False):
    """As checagens do pré-voo, em ordem."""
    checagens = [("Deck Lighthouse", deck_lighthouse),
                 ("Configuração", configuracao),
                 ("Bateria e USB", bateria)]
    if testar_motores:
        checagens.append(("Hélices e bateria sob carga", motores.testar))
    checagens += [("Mapa no drone", mapa_do_drone),
                  ("Conferência do mapa", conferencia_do_mapa),
                  ("Kalman", kalman),
                  ("Estações base", estacoes),
                  ("Pose de decolagem", pose_de_decolagem),
                  ("Supervisor", supervisor)]
    return checagens


def checar(drone, testar_motores=False, log=print):
    """Roda o pré-voo e imprime o relatório. Devolve a lista de problemas (vazia = pode decolar)."""
    return relatorio(executar(lista(testar_motores), drone, log), log)
