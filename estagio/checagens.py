"""Pré-voo, com o drone parado no ponto de decolagem, nariz para +x, motores desligados.

Cada checagem devolve (detalhe, problemas); detalhe None = não se aplica (no CrazySim não há Lighthouse
nem teste de hélices). A ordem importa: o teste de hélices vem antes do Kalman (o firmware pausa o estimador
com os motores girando), e estações e pose são medidas com o Kalman convergido.
"""
import time

import numpy as np

from . import mapa
from .config import C

P = C.pre_voo


def configuracao(drone):
    drone.configurar()
    return "Kalman, PID do firmware, high-level commander", []


def bateria(drone):
    problemas = []
    if drone.no_usb:
        problemas.append("cabo USB conectado: desconecte antes de voar")
    if drone.bateria < P.bateria_min:
        problemas.append(f"bateria em {drone.bateria:.2f} V (mínimo {P.bateria_min} V em solo)")
    return f"{drone.bateria:.2f} V", problemas


def mapa_do_drone(drone):
    if not drone.tem_lighthouse:
        return None, ([] if drone.simulado else ["deck Lighthouse não detectado"])
    problemas = mapa.diferencas(drone)
    return ("igual ao mapa da sala" if not problemas else "ERRADO"), problemas


def conferencia(drone):
    if not drone.tem_lighthouse:
        return None, []
    motivo = mapa.conferencia_pendente()
    return ("aprovada" if not motivo else "pendente"), [motivo] if motivo else []


def helices(drone):
    """Teste de hélices do firmware (o da aba Console do cfclient): gira os motores um a um no chão."""
    if not drone.tem_teste_helices:
        return None, []
    from cflib.crazyflie.log import LogConfig
    bloco, saude = LogConfig(name="saude", period_in_ms=100), {}
    bloco.add_variable("health.motorTestCount", "uint16_t")
    bloco.add_variable("health.motorPass", "uint8_t")
    bloco.data_received_cb.add_callback(lambda _t, d, _b: saude.update(d))
    drone.cf.log.add_config(bloco); bloco.start()
    try:
        while not saude:
            time.sleep(0.05)
        contagem, fim = saude["health.motorTestCount"], time.time() + 10
        drone.log("   girando os motores um a um (mãos longe) ...")
        drone.cf.param.set_value("health.startPropTest", "1")
        while saude["health.motorTestCount"] == contagem:
            if time.time() > fim:
                return "não terminou", ["o teste de hélices não terminou em 10 s"]
            time.sleep(0.05)
    finally:
        bloco.stop()
    if float(drone.cf.param.get_value("health.propTestThreshold")) <= 0:
        return "motores giraram (hélices não avaliadas: health.propTestThreshold = 0)", []
    ruins = [m + 1 for m in range(4) if not saude["health.motorPass"] & (1 << m)]
    return ("ok" if not ruins else f"motores {ruins} reprovados"), [f"hélice/motor {m} reprovado" for m in ruins]


def kalman(drone):
    if drone.reiniciar_estimador():
        return "convergiu", []
    return "não convergiu", [f"o Kalman não convergiu em {P.kalman_espera_max:.0f} s"]


def estacoes(drone):
    """Alguns segundos em repouso: as estações vistas o tempo todo e a posição sem ruído."""
    if not drone.tem_lighthouse:
        return None, []
    vistas, posicoes, taxas, fim = [], [], [], time.time() + P.tempo_estacoes
    while time.time() < fim:
        vistas.append(drone.estacoes); posicoes.append(drone.posicao); taxas.append(drone.taxas_estacoes)
        time.sleep(0.1)
    taxas, ruido = np.mean(taxas, axis=0), np.ptp(posicoes, axis=0).max()
    problemas = [f"estação {i + 1}: {t:.0f} medições/s (mínimo {C.lighthouse.taxa_min_estacao:.0f}); está ligada "
                 "e à vista?" for i, t in enumerate(taxas) if t < C.lighthouse.taxa_min_estacao]
    if min(vistas) < C.lighthouse.estacoes_min:
        problemas.append(f"em algum momento só {min(vistas)} estação(ões) vista(s)")
    if ruido > C.conferencia.variacao_max:
        problemas.append(f"posição em repouso varia {ruido * 100:.1f} cm")
    return ", ".join(f"estação {i + 1} {t:.0f}/s" for i, t in enumerate(taxas)) + f", ruído {ruido * 100:.1f} cm", \
        problemas


def pose_de_decolagem(drone):
    (x, y, z), (phi, theta, psi) = drone.posicao, drone.atitude
    problemas = []
    if abs(z) > P.altura_no_chao_max:
        problemas.append(f"no chão o z deveria ser ~0 e está em {z:+.3f} m: o mapa não confere")
    if drone.inclinacao > np.radians(P.inclinacao_no_chao_max):
        problemas.append("drone fora de nível")
    if abs(psi) > np.radians(P.guinada_no_chao_max):
        problemas.append(f"guinada de {np.degrees(psi):+.0f}°: nariz para +x da sala (≈180° = virado ou mapa espelhado)")
    if np.hypot(x, y) > P.distancia_origem_max:
        problemas.append(f"a {np.hypot(x, y):.2f} m da origem (máximo {P.distancia_origem_max} m)")
    return f"({x:+.3f}, {y:+.3f}, {z:+.3f}) m, ψ {np.degrees(psi):+.0f}°", problemas


def supervisor(drone):
    if drone.supervisor_travado:
        return "travado", ["supervisor tombado ou travado: reinicie o drone"]
    return "pronto", []


CHECAGENS = [("Configuração", configuracao), ("Bateria e USB", bateria), ("Mapa no drone", mapa_do_drone),
             ("Conferência do mapa", conferencia), ("Hélices", helices), ("Kalman", kalman),
             ("Estações base", estacoes), ("Pose de decolagem", pose_de_decolagem), ("Supervisor", supervisor)]


def pre_voo(drone, testar_helices=True, log=print):
    """Roda e imprime as checagens. Devolve todos os problemas (lista vazia = pode decolar)."""
    todos = []
    for nome, checar in CHECAGENS:
        if checar is helices and not testar_helices:
            continue
        detalhe, problemas = checar(drone)
        marca = "  --  " if detalhe is None and not problemas else ("FALHOU" if problemas else "  OK  ")
        log(f"   [{marca}] {nome:<20} {detalhe or 'não se aplica'}")
        for p in problemas:
            log(f"            ↳ {p}")
        todos += problemas
    return todos
