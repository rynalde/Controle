"""Checagens com os motores desligados."""
import time

import numpy as np

from . import config, mapa
from .controlador import ControladorHover, G


def checar_pre_voo(drone, testar_motores=False, log=print):
    """Lista de problemas; vazia = pode decolar. testar_motores gira cada motor por um instante."""
    problemas = []
    if not drone.tem_deck_lighthouse():
        problemas.append("deck Lighthouse não detectado")
    drone.configurar()

    log(f"   bateria: {drone.bateria:.2f} V")
    if drone.no_usb:
        problemas.append("cabo USB conectado (carregando): desconecte antes de voar")
    if drone.bateria < config.BATERIA_MIN_SOLO:
        problemas.append(f"bateria em {drone.bateria:.2f} V (mínimo {config.BATERIA_MIN_SOLO} V em solo)")
    if testar_motores:
        problemas += _testar_motores(drone, log)       # antes do Kalman: o firmware o pausa com os motores girando

    problemas += mapa.comparar_com_sala(drone, log)
    motivo = mapa.conferencia_valida()
    if motivo:
        problemas.append(motivo)

    log("   reiniciando o estimador e esperando convergir (drone parado) ...")
    if not drone.reiniciar_estimador():
        problemas.append(f"o Kalman não convergiu em {config.KALMAN_ESPERA_MAX:.0f} s")
    problemas += _observar_lighthouse(drone, log)

    e = drone.estado()
    x, y, z = e.posicao
    log(f"   posição ({x:+.3f}, {y:+.3f}, {z:+.3f}) m | φ {np.degrees(e.phi):+.1f}°  "
        f"θ {np.degrees(e.theta):+.1f}°  ψ {np.degrees(e.psi):+.1f}°")
    if abs(z) > config.ALTURA_NO_CHAO_MAX:
        problemas.append(f"no chão o z deveria ser ~0, está em {z:+.3f} m: o mapa do Lighthouse não confere")
    if e.inclinacao > np.radians(config.INCLINACAO_NO_CHAO_MAX):
        problemas.append("drone fora de nível (ou de cabeça para baixo)")
    if abs(e.psi) > np.radians(config.GUINADA_NO_CHAO_MAX):
        problemas.append(f"guinada de {np.degrees(e.psi):+.0f}°: gire o drone com o nariz para +x da sala "
                         "(perto de 180° = drone virado ou mapa espelhado)")
    if np.hypot(x, y) > config.DISTANCIA_ORIGEM_MAX:
        problemas.append(f"decolagem a {np.hypot(x, y):.2f} m da origem (máximo {config.DISTANCIA_ORIGEM_MAX} m)")
    if drone.supervisor_travado:
        problemas.append("supervisor tombado ou travado: reinicie o drone")
    return problemas


def _observar_lighthouse(drone, log):
    """Por alguns segundos em repouso: todas as estações vistas, usadas pelo estimador e posição sem ruído."""
    n = config.ESTACOES_MIN
    falha = maior_falha = 0.0
    posicoes, taxas, fim = [], [], time.time() + config.LIGHTHOUSE_TESTE
    while time.time() < fim:
        falha = falha + 0.1 if drone.estacoes_ativas < n else 0.0
        maior_falha = max(maior_falha, falha)
        posicoes.append(drone.estado().posicao)
        taxas.append(drone.taxas_estacoes)
        time.sleep(0.1)
    taxas = np.mean(taxas, axis=0)
    log("   medições/s usadas pelo estimador: " + ", ".join(f"estação {i + 1} {t:.0f}" for i, t in enumerate(taxas)))
    espalhamento = np.ptp(posicoes, axis=0).max()
    log(f"   Lighthouse: maior falha {maior_falha:.1f} s, posição varia {espalhamento * 100:.1f} cm em repouso")
    problemas = [f"estação {i + 1} quase não é usada pelo estimador ({t:.0f} medições/s, mínimo "
                 f"{config.TAXA_MIN_ESTACAO:.0f}): confira se está ligada, apontada para a área e sem obstáculos"
                 for i, t in enumerate(taxas) if t < config.TAXA_MIN_ESTACAO]
    if maior_falha > config.LIGHTHOUSE_FALHA_MAX:
        problemas.append(f"estação base sumiu por {maior_falha:.1f} s: as duas têm de estar ligadas, em "
                         "canais diferentes e à vista do drone")
    if espalhamento > config.POSICAO_ESPALHAMENTO_MAX:
        problemas.append(f"posição em repouso varia {espalhamento * 100:.1f} cm (máx. "
                         f"{config.POSICAO_ESPALHAMENTO_MAX * 100:.0f} cm)")
    return problemas


def _testar_motores(drone, log):
    """Testes de hélice e de bateria do firmware (os botões da aba Console do cfclient)."""
    from cflib.crazyflie.log import LogConfig
    bloco = LogConfig(name="saude", period_in_ms=100)
    for v, tipo in [("health.motorTestCount", "uint16_t"), ("health.motorPass", "uint8_t"),
                    ("health.batteryPass", "uint8_t"), ("health.batterySag", "float")]:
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
        fim = time.time() + 10
        while saude["health.motorTestCount"] == contagem:
            if time.time() > fim:
                return ["o teste de hélices não terminou em 10 s"]
            time.sleep(0.05)
        drone.cf.param.set_value("health.startBatTest", "1"); time.sleep(1.0)
    finally:
        bloco.stop()
    problemas = []
    if float(drone.cf.param.get_value("health.propTestThreshold")) > 0:
        ruins = [m + 1 for m in range(4) if not saude["health.motorPass"] & (1 << m)]
        if ruins:
            problemas.append(f"hélice/motor reprovado: {ruins}")
    else:
        log("   hélices: não avaliadas (health.propTestThreshold = 0 neste drone)")
    log(f"   queda da bateria sob carga: {saude['health.batterySag']:.2f} V")
    if not saude["health.batteryPass"]:
        problemas.append(f"bateria caiu {saude['health.batterySag']:.2f} V sob carga: troque a bateria")
    return problemas


def _esperar_movimento(chegou, mostrar, prazo=15.0):
    inicio = time.time()
    while time.time() - inicio < prazo:
        if chegou():
            print()
            return True
        print("\r      " + mostrar(), end="", flush=True)
        time.sleep(0.1)
    print()
    return False


def testar_sinais(drone, log=print):
    """Teste à mão: confere o sinal de cada eixo e do comando do LQR."""
    inicial = drone.estado()
    p0, psi0 = inicial.posicao.copy(), inicial.psi
    controlador = ControladorHover(alvo=p0, psi_alvo=psi0)

    def comando():
        controlador.malha.integrador_z = 0.0
        e = drone.estado()
        e.velocidade = 0 * e.velocidade
        return controlador.comando_bruto(e)

    def deslocamento():
        """(frente, esquerda, cima) no referencial inicial do drone."""
        dx, dy, dz = drone.estado().posicao - p0
        return np.cos(psi0) * dx + np.sin(psi0) * dy, -np.sin(psi0) * dx + np.cos(psi0) * dy, dz

    def leitura():
        e = drone.estado()
        phi_c, theta_c, u1 = comando()
        return (f"pos ({e.posicao[0]:+.2f}, {e.posicao[1]:+.2f}, {e.posicao[2]:+.2f})  φ {np.degrees(e.phi):+5.1f}°  "
                f"θ {np.degrees(e.theta):+5.1f}°  ψ {np.degrees(e.psi):+6.1f}°  |  LQR pede φ {np.degrees(phi_c):+5.1f}°  "
                f"θ {np.degrees(theta_c):+5.1f}°  u1 {u1:5.2f}   ")

    um_grau = np.radians(1)
    passos = [
        ("Levante o drone uns 20 cm, sem girar",
         lambda: deslocamento()[2] > 0.15, lambda: comando()[2] < G - 0.5,
         "z aumenta e o LQR pede MENOS empuxo (u1 < 9,81)"),
        ("Ainda no ar, abaixe o NARIZ uns 20°",
         lambda: drone.estado().theta > np.radians(15), None,
         "θ fica POSITIVO"),
        ("Nivele e abaixe o lado DIREITO uns 20°",
         lambda: drone.estado().phi > np.radians(15), None,
         "φ fica POSITIVO"),
        ("Nivelado, leve o drone 20 cm para a FRENTE (para onde o nariz aponta)",
         lambda: deslocamento()[0] > 0.15, lambda: comando()[1] < -um_grau,
         "o LQR pede θ NEGATIVO (levantar o nariz para voltar)"),
        ("Volte e leve o drone 20 cm para a ESQUERDA",
         lambda: deslocamento()[1] > 0.15, lambda: comando()[0] > um_grau,
         "o LQR pede φ POSITIVO (abaixar a direita para voltar)"),
    ]
    problemas = []
    for instrucao, chegou, lqr_certo, esperado in passos:
        log(f"\n   >>> {instrucao}.\n       Esperado: {esperado}.")
        if not _esperar_movimento(chegou, leitura):
            log(f"   FALHOU: movimento não detectado em 15 s (eixo ou sinal trocado?). {leitura()}")
            problemas.append(f"sinal não confirmado: {instrucao}")
            continue
        time.sleep(0.3)
        if lqr_certo is not None and not lqr_certo():
            log(f"   FALHOU: o LQR pede o sinal errado. {leitura()}")
            problemas.append(f"comando do LQR com sinal errado: {instrucao}")
        else:
            log("   ok")
    log(f"\n   Guinada inicial: ψ = {np.degrees(psi0):+.1f}°. O LQR compensa qualquer ψ, mas no 1º voo "
        "deixe o nariz para +x da geometria (ψ ≈ 0).")
    return problemas
