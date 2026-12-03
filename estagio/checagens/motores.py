"""Teste de hélices e de bateria do firmware (os botões da aba Console do cfclient). Gira os motores no chão."""
import time

from ..config import LIMITES
from . import NaoSeAplica

VARIAVEIS = [("health.motorTestCount", "uint16_t"), ("health.motorPass", "uint8_t"),
             ("health.batteryPass", "uint8_t"), ("health.batterySag", "float")]


def testar(drone, log):
    if not drone.capacidades.saude:
        raise NaoSeAplica("este firmware não tem os testes de saúde (o CrazySim não tem)")
    from cflib.crazyflie.log import LogConfig
    bloco = LogConfig(name="saude", period_in_ms=100)
    for v, tipo in VARIAVEIS:
        bloco.add_variable(v, tipo)
    saude = {}
    bloco.data_received_cb.add_callback(lambda _t, d, _b: saude.update(d))
    drone.cf.log.add_config(bloco); bloco.start()
    try:
        while not saude:
            time.sleep(0.05)
        contagem = saude["health.motorTestCount"]
        log("   teste de hélices: os motores giram um a um (mãos longe) ...")
        drone.cf.param.set_value("health.startPropTest", "1")
        fim = time.time() + LIMITES.pre_voo.tempo_teste_motores
        while saude["health.motorTestCount"] == contagem:
            if time.time() > fim:
                return "", [f"o teste de hélices não terminou em {LIMITES.pre_voo.tempo_teste_motores:.0f} s"]
            time.sleep(0.05)
        drone.cf.param.set_value("health.startBatTest", "1"); time.sleep(1.0)
    finally:
        bloco.stop()

    problemas, detalhes = [], []
    if float(drone.cf.param.get_value("health.propTestThreshold")) > 0:
        ruins = [m + 1 for m in range(4) if not saude["health.motorPass"] & (1 << m)]
        if ruins:
            problemas.append(f"hélice/motor reprovado: {ruins}")
        detalhes.append("hélices ok" if not ruins else f"hélices {ruins} reprovadas")
    else:
        detalhes.append("hélices não avaliadas (health.propTestThreshold = 0)")
    detalhes.append(f"queda da bateria {saude['health.batterySag']:.2f} V")
    if not saude["health.batteryPass"]:
        problemas.append(f"bateria caiu {saude['health.batterySag']:.2f} V sob carga: troque a bateria")
    return "; ".join(detalhes), problemas
