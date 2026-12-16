"""Pré-voo, com o drone parado no ponto de decolagem, nariz para +x, motores desligados.

Cada checagem devolve (detalhe, problemas); detalhe None = não se aplica. A ordem importa: o teste de hélices vem antes do Kalman (o firmware pausa o estimador
com os motores girando), e estações e pose são medidas com o Kalman convergido.
"""
import time

import numpy as np

from . import mapa
from .drone import _existe
from .config import C

P = C.pre_voo


def configuracao(drone):
    drone.configurar()
    return "Kalman, PID do firmware, high-level commander", []


def bateria(drone, exigir_carga=True):
    problemas = []
    if drone.no_usb:
        problemas.append("cabo USB conectado: desconecte antes de voar")
    if not exigir_carga:
        return f"{drone.bateria:.2f} V (mínimo em solo desativado)", problemas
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
    if motivo:
        return "pendente", [motivo]
    return f"aceito ({mapa.metodo_do_aceite()})", []


def helices(drone):
    """Roda o ciclo de hélices no chão e verifica os comandos de PWM dos quatro motores."""
    drone.helices_testadas = False
    if not drone.tem_teste_helices:
        return None, []
    from cflib.crazyflie.log import LogConfig
    bloco, saude = LogConfig(name="saude", period_in_ms=50), {}
    canais = [f"motor.m{i}" for i in range(1, 5)]
    acionados = set()
    monitorando = False

    def receber(_t, dados, _bloco):
        if monitorando:
            acionados.update(i for i, canal in enumerate(canais, 1) if dados[canal] > 0)
        saude.update(dados)

    bloco.add_variable("health.motorTestCount", "uint16_t")
    bloco.add_variable("health.motorPass", "uint8_t")
    for canal in canais:
        bloco.add_variable(canal, "uint16_t")
    bloco.data_received_cb.add_callback(receber)
    drone.cf.log.add_config(bloco)
    try:
        bloco.start()
        fim = time.monotonic() + 3
        while not saude:
            if time.monotonic() >= fim:
                return "sem telemetria", ["o drone não enviou os dados do teste de hélices em 3 s"]
            time.sleep(0.05)
        if any(saude[canal] for canal in canais):
            return "motores ativos", ["aguarde os motores pararem para testar as hélices"]
        contagem, fim = saude["health.motorTestCount"], time.monotonic() + 10
        drone.log("   girando os motores um a um (mãos longe) ...")
        monitorando = True
        drone.cf.param.set_value("health.startPropTest", "1")
        while saude["health.motorTestCount"] == contagem:
            if time.monotonic() >= fim:
                return "não terminou", ["o teste de hélices não terminou em 10 s"]
            time.sleep(0.05)
    finally:
        try:
            bloco.stop()
            bloco.delete()
        except Exception:
            pass
    faltam = sorted({1, 2, 3, 4} - acionados)
    if faltam:
        return f"sem PWM registrado em M{', M'.join(map(str, faltam))}", [
            f"o comando de PWM dos motores {faltam} não apareceu na telemetria do teste"
        ]
    limiar_ativo = (not _existe(drone.cf.param.toc, "health.propTestThreshold")
                    or float(drone.cf.param.get_value("health.propTestThreshold")) > 0)
    vibracao = [i for i in range(1, 5) if not saude["health.motorPass"] & (1 << (i - 1))]
    if limiar_ativo and vibracao:
        drone.log(f"   aviso: vibração fora da faixa nos motores {vibracao}. "
                  "O apoio influencia a medição. Confira o giro das hélices no solo.")
    elif not drone.supervisor_travado and not drone.em_emergencia and not drone.conexao_perdida:
        drone.helices_testadas = True
    return "ciclo concluído, PWM registrado nos 4 motores; confira o giro visualmente", []


def bateria_sob_carga(drone, exigir_carga=True):
    """Teste de queda de bateria sob carga do firmware (health.startBatTest): gira brevemente os 4 motores no chão."""
    if not drone.tem_teste_bateria:
        return None, []
    from cflib.crazyflie.log import LogConfig
    bloco, saude = LogConfig(name="saude_bat", period_in_ms=100), {}
    bloco.add_variable("health.batterySag", "float")
    bloco.add_variable("health.batteryPass", "uint8_t")
    bloco.data_received_cb.add_callback(lambda _t, d, _b: saude.update(d))
    drone.cf.log.add_config(bloco); bloco.start()
    try:
        inicio = time.time()
        while not saude and time.time() - inicio < 2.0:
            time.sleep(0.05)
        drone.log("   testando queda da bateria sob carga ...")
        drone.cf.param.set_value("health.startBatTest", "1")
        time.sleep(1.2)
    finally:
        try:
            bloco.stop()
            bloco.delete()
        except Exception:
            pass
    sag = float(saude.get("health.batterySag", float("nan")))
    passou = bool(saude.get("health.batteryPass", 0))
    if not exigir_carga:
        return f"queda {sag:.2f} V (ignorado: --sem-bateria)", []
    problemas = []
    if not passou or sag > P.bateria_sag_max:
        problemas.append(f"queda de {sag:.2f} V sob carga (máximo {P.bateria_sag_max} V): troque ou carregue a bateria")
    return f"queda {sag:.2f} V ({'ok' if not problemas else 'ALTA'})", problemas


def kalman(drone):
    if drone.reiniciar_estimador():
        return "convergiu", []
    return "não convergiu", [f"o Kalman não convergiu em {P.kalman_espera_max:.0f} s"]


def estacoes(drone):
    """Alguns segundos em repouso: estações, status/sincronismo do deck, taxas e ruído da posição."""
    if not drone.tem_lighthouse:
        return None, []
    vistas, posicoes, taxas, totais, fim = [], [], [], [], time.time() + P.tempo_estacoes
    while time.time() < fim:
        vistas.append(drone.estacoes); posicoes.append(drone.posicao)
        taxas.append(drone.taxas_estacoes); totais.append(drone.lighthouse_taxa_total)
        time.sleep(0.1)
    taxas, taxa_total, ruido = np.mean(taxas, axis=0), float(np.mean(totais)), np.ptp(posicoes, axis=0).max()
    problemas = []
    if not drone.lighthouse_com_sync:
        problemas.append("deck Lighthouse sem sincronismo UART (comSync=0): verifique conexão e bateria")
    if drone.lighthouse_status != 2:
        desc = {0: "sem recepção de estações", 1: "falta geometria ou calibração"}.get(drone.lighthouse_status, str(drone.lighthouse_status))
        problemas.append(f"lighthouse.status = {drone.lighthouse_status} ({desc}; esperado 2)")
    if drone.lighthouse_geo_validas < C.lighthouse.estacoes_min:
        problemas.append(f"só {drone.lighthouse_geo_validas} geometria(s) válida(s) na RAM do drone")
    if drone.lighthouse_cal_validas < C.lighthouse.estacoes_min:
        problemas.append(f"só {drone.lighthouse_cal_validas} calibração(ões) válida(s) na RAM do drone")
    if (drone.estacoes_mascara & 0b11) == 0b11:
        problemas += [f"estação {i + 1}: {t:.0f} medições/s (mínimo {C.lighthouse.taxa_min_estacao:.0f}); está ligada "
                      "e à vista?" for i, t in enumerate(taxas) if t < C.lighthouse.taxa_min_estacao]
        detalhe_taxas = ", ".join(f"estação {i + 1} {t:.0f}/s" for i, t in enumerate(taxas))
    else:
        min_total = C.lighthouse.taxa_min_estacao * C.lighthouse.estacoes_min
        if taxa_total < min_total:
            problemas.append(f"taxa total do Lighthouse {taxa_total:.0f}/s (mínimo {min_total:.0f}/s)")
        detalhe_taxas = f"taxa total {taxa_total:.0f}/s ({min(vistas)} estações)"
    seguidas = maior = 0                      # amostras de 0,1 s seguidas com estação faltando
    for v in vistas:
        seguidas = seguidas + 1 if v < C.lighthouse.estacoes_min else 0
        maior = max(maior, seguidas)
    if maior * 0.1 >= C.lighthouse.ausente_max_pre_voo:
        problemas.append(f"só {min(vistas)} estação(ões) vista(s) por {maior * 0.1:.1f} s seguidos")
    if ruido > C.conferencia.variacao_max:
        problemas.append(f"posição em repouso varia {ruido * 100:.1f} cm")
    return f"{detalhe_taxas}, status {drone.lighthouse_status}, ruído {ruido * 100:.1f} cm", problemas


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
    problemas = []
    if drone.supervisor_travado or drone.supervisor_hl_desabilitado or not drone.supervisor_pode_armar:
        problemas.append(f"supervisor não liberado: {drone.motivo_supervisor}")
    return ("pronto" if not problemas else drone.motivo_supervisor), problemas


CHECAGENS = [("Configuração", configuracao), ("Bateria e USB", bateria), ("Mapa no drone", mapa_do_drone),
             ("Aceite do mapa", conferencia), ("Hélices", helices), ("Bateria sob carga", bateria_sob_carga),
             ("Kalman", kalman), ("Estações base", estacoes), ("Pose de decolagem", pose_de_decolagem),
             ("Supervisor", supervisor)]


# Identificadores aceitos pela ponte para as verificações opcionais de solo.
OPCOES = {
    "Bateria e USB": "bateria", "Mapa no drone": "mapa", "Aceite do mapa": "conferencia",
    "Hélices": "helices", "Bateria sob carga": "carga", "Kalman": "kalman",
    "Estações base": "estacoes", "Pose de decolagem": "pose", "Supervisor": "supervisor",
}


def pre_voo(drone, testar_helices=True, log=print, exigir_conferencia=True, exigir_carga=True,
            reaproveitar_helices=False, pular_checagens=()):
    """Executa os diagnósticos de solo selecionados e devolve os problemas encontrados."""
    todos = []
    simulado = getattr(drone, "simulado", False)
    if simulado:
        log("CrazySim: verificações de solo desativadas. Preparando o estimador simulado.")
    for nome, checar in CHECAGENS:
        opcao = OPCOES.get(nome)
        if simulado and opcao not in (None, "kalman"):
            continue
        if checar in (helices, bateria_sob_carga) and not testar_helices:
            continue
        if checar is helices and reaproveitar_helices and "helices" not in pular_checagens and drone.helices_testadas:
            log(f"   [  OK  ] {nome:<20} teste já concluído nesta conexão")
            continue
        if not simulado and opcao != "bateria" and (
            opcao in pular_checagens or (checar is conferencia and not exigir_conferencia)
        ):
            log(f"   [PULADA] {nome:<20} desativada no pré-voo")
            continue
        if checar in (bateria, bateria_sob_carga):
            detalhe, problemas = checar(drone, exigir_carga and opcao not in pular_checagens)
        else:
            detalhe, problemas = checar(drone)
        marca = "  --  " if detalhe is None and not problemas else ("FALHOU" if problemas else "  OK  ")
        log(f"   [{marca}] {nome:<20} {detalhe or 'não se aplica'}")
        for p in problemas:
            log(f"            ↳ {p}")
        todos += problemas
    if not todos:
        try:
            pose_valida = np.isfinite([*drone.posicao, *drone.atitude]).all()
        except (AttributeError, KeyError, TypeError, ValueError):
            pose_valida = False
        if not pose_valida:
            motivo = "Telemetria de posição e atitude indisponível para decolar."
            log(f"   [FALHOU] {motivo}")
            todos.append(motivo)
    return todos
