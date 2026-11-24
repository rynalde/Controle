"""O mapa do Lighthouse: igual ao da sala, conferido em pontos medidos, e salvo."""
import hashlib
import json
import time
from datetime import datetime, timezone

import numpy as np

from . import config

ARQUIVO_CONFERENCIA = config.PASTA_REGISTROS / "ultima_conferencia_mapa.json"


def _hash_mapa():
    return hashlib.sha256(config.MAPA_SALA.read_bytes()).hexdigest()


def comparar_com_sala(drone, log=print):
    """O mapa guardado no drone tem de ser o de mapa_sala.yaml: pega estações trocadas e calibração falsa."""
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos, calibs = drone.ler_mapa()
    log(f"   estações no drone: geometria {sorted(geos)}, calibração {sorted(calibs)}")
    problemas = []
    if len(geos) < config.ESTACOES_MIN or set(geos) - set(calibs):
        problemas.append("geometria ou calibração incompleta no drone")
    falsas = [bs for bs, c in calibs.items() if c.uid in config.CALIBRACOES_FALSAS]
    if falsas:
        problemas.append(f"calibração falsa nas estações {falsas} (escrita pelo gawane.py): espere ~20 s "
                         "com as estações à vista")
    sala, _, _ = LighthouseConfigFileManager.read(str(config.MAPA_SALA))
    igual = geos.keys() == sala.keys() and all(
        np.allclose(geos[bs].origin, g.origin, atol=1e-3)
        and np.allclose(geos[bs].rotation_matrix, g.rotation_matrix, atol=1e-3) for bs, g in sala.items())
    if igual:
        log("   geometria do drone = mapa da sala")
    else:
        problemas.append(f"a geometria do drone difere do mapa da sala ({config.MAPA_SALA.name}). Se a do drone "
                         "foi refeita de propósito, rode 'python -m voo salvar-mapa' e depois 'conferir-mapa'")
    return problemas


def salvar(drone, log=print):
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos, calibs = drone.ler_mapa()
    if len(geos) < config.ESTACOES_MIN:
        raise SystemExit(f"O drone só tem {len(geos)} estação(ões) com geometria; nada foi salvo.")
    LighthouseConfigFileManager.write(str(config.MAPA_SALA), geos, calibs)
    log(f"Mapa da sala salvo em {config.MAPA_SALA} (estações {sorted(geos)}). Confira-o com 'conferir-mapa'.")


def gravar_geometria(drone, geos, log=print):
    """Grava a geometria nova no drone (flash) e a torna o mapa da sala; o mapa antigo vai para out/voo_real/.
    As calibrações ficam as que o drone recebeu das estações."""
    import threading
    from cflib.localization.lighthouse_config_manager import LighthouseConfigWriter
    cf = drone.cf
    vagas = int(cf.param.get_value("lighthouse.bsAvailable")).bit_length()   # o deck tem 4, não 16
    pronto, ok, salvo = threading.Event(), [], []

    def ao_salvar(pacote):     # o escritor da cflib ignora o "salvo na flash" do drone; guardamos aqui
        if pacote.type == cf.loc.LH_PERSIST_DATA:
            salvo.append(pacote.data)

    cf.loc.receivedLocationPacket.add_callback(ao_salvar)
    try:
        LighthouseConfigWriter(cf, nr_of_base_stations=vagas).write_and_store_config(
            lambda sucesso: (ok.append(sucesso), pronto.set()), geos=geos)
        if not pronto.wait(15.0):
            raise RuntimeError("o drone não confirmou a gravação do mapa em 15 s")
    finally:
        cf.loc.receivedLocationPacket.remove_callback(ao_salvar)
    if not ok[0] or not salvo or not salvo[0]:
        raise RuntimeError("o drone informou falha ao salvar o mapa na flash")
    if config.MAPA_SALA.exists():
        config.PASTA_REGISTROS.mkdir(parents=True, exist_ok=True)
        copia = config.PASTA_REGISTROS / f"mapa_sala_antes_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.yaml"
        copia.write_bytes(config.MAPA_SALA.read_bytes())
        log(f"Mapa antigo guardado em {copia}")
    salvar(drone, log)


# ---------------------------------------------------------------------------------------------
def medir_parado(drone, segundos=2.0):
    """Média da posição com o drone parado, quanto ela variou, a guinada, o menor nº de estações vistas
    e a menor taxa média de medições entre as estações."""
    posicoes, guinadas, estacoes, taxas = [], [], [], []
    fim = time.time() + segundos
    while time.time() < fim:
        e = drone.estado()
        posicoes.append(e.posicao); guinadas.append(e.psi); estacoes.append(drone.estacoes_ativas)
        taxas.append(drone.taxas_estacoes)
        time.sleep(0.05)
    posicoes = np.array(posicoes)
    return (posicoes.mean(axis=0), np.ptp(posicoes, axis=0).max(), float(np.mean(guinadas)), min(estacoes),
            float(np.mean(taxas, axis=0).min()))


def _pontos(altura_caixa, distancia=config.DISTANCIA_EIXO_X):
    d, cm = distancia, f"{distancia * 100:.0f} cm"
    pontos = [("origem, nariz para +x", np.array([0.0, 0.0, 0.0])),
              (f"{cm} no sentido +x (à frente da origem), nariz para +x", np.array([d, 0.0, 0.0])),
              (f"{cm} no sentido +y (à esquerda da origem), nariz para +x", np.array([0.0, d, 0.0]))]
    if altura_caixa:
        pontos.append((f"em cima da caixa de {altura_caixa * 100:.1f} cm, sobre a origem, nariz para +x",
                       np.array([0.0, 0.0, altura_caixa])))
    pontos.append(("de volta à origem, nariz para +x (ponto de decolagem)", np.array([0.0, 0.0, 0.0])))
    return pontos


def esperar_estacoes(drone, log=print):
    """Antes de medir: dá tempo de a pessoa se afastar e espera o drone ver todas as estações de novo.
    Quem se debruça sobre o drone tapa uma estação; sem ela o estimador deriva e o ponto reprova à toa."""
    time.sleep(config.ESPERA_AFASTAR)
    fim, avisou = time.time() + config.ESPERA_ESTACOES_MAX, False
    while time.time() < fim:
        if drone.estacoes_ativas >= config.ESTACOES_MIN and min(drone.taxas_estacoes) >= config.TAXA_MIN_ESTACAO:
            if avisou:
                log("    estações de volta; medindo")
            drone.reiniciar_estimador()       # descarta a deriva do tempo sem estação
            return True
        if not avisou:
            log(f"    o drone vê {drone.estacoes_ativas} estação(ões): afaste-se dele e não fique entre ele e as "
                "estações ...")
            avisou = True
        time.sleep(0.1)
    return False


def avaliar_ponto(drone, i, onde, esperado, log=print):
    """Mede o drone parado num ponto marcado com trena. Devolve (registro do ponto, problema ou None)."""
    esperar_estacoes(drone, log)
    medido, variacao, psi, estacoes, taxa = medir_parado(drone)
    erro = np.linalg.norm(medido - esperado)
    ok = bool(erro <= config.TOLERANCIA_PONTO and variacao <= config.POSICAO_ESPALHAMENTO_MAX
              and estacoes >= config.ESTACOES_MIN and abs(psi) <= np.radians(config.GUINADA_NO_CHAO_MAX)
              and taxa >= config.TAXA_MIN_ESTACAO)
    ponto = dict(onde=onde, esperado=esperado.tolist(), medido=medido.tolist(), erro_m=float(erro),
                 variacao_m=float(variacao), psi_graus=float(np.degrees(psi)), estacoes=int(estacoes),
                 taxa_pior_estacao=taxa, ok=ok)
    problema = None if ok else (f"ponto {i} ({onde}): erro {erro * 100:.1f} cm, ψ {np.degrees(psi):+.0f}°, "
                                f"variação {variacao * 100:.1f} cm, {estacoes} estações, pior estação {taxa:.0f}/s")
    return ponto, problema


def gravar_conferencia(drone, altura_caixa, problemas, pontos, distancia=config.DISTANCIA_EIXO_X):
    config.PASTA_REGISTROS.mkdir(parents=True, exist_ok=True)
    ARQUIVO_CONFERENCIA.write_text(json.dumps(dict(
        quando=datetime.now(timezone.utc).isoformat(timespec="seconds"), drone=drone.uri, mapa_sha256=_hash_mapa(),
        tolerancia_m=config.TOLERANCIA_PONTO, caixa_m=altura_caixa, distancia_eixo_m=distancia, aprovado=not problemas, problemas=problemas,
        pontos=pontos), indent=2, ensure_ascii=False))


def conferir_pontos(drone, perguntar=input, log=print, distancia=config.DISTANCIA_EIXO_X):
    """Guia a amostragem: o drone parado em pontos medidos com trena; a estimativa tem de bater."""
    cm = f"{distancia * 100:.0f} cm"
    log(f"Marque no chão, com trena: a origem, {cm} em +x e {cm} em +y. Motores desligados.")
    resposta = perguntar("Altura da caixa em cm para conferir o z (Enter para pular): ").strip().replace(",", ".")
    altura_caixa = float(resposta) / 100 if resposta else None

    problemas = comparar_com_sala(drone, log)
    perguntar("\nPonha o drone na ORIGEM, nariz para +x, parado. Enter para reiniciar o estimador ...")
    if not drone.reiniciar_estimador():
        problemas.append("o Kalman não convergiu")

    pontos = []
    for i, (onde, esperado) in enumerate(_pontos(altura_caixa, distancia), 1):
        perguntar(f"\n[{i}] Ponha o drone {onde}. Solte e tire a mão. Enter para medir ...")
        ponto, problema = avaliar_ponto(drone, i, onde, esperado)
        log(f"    esperado {np.round(esperado, 3)}  medido {np.round(ponto['medido'], 3)}  "
            f"erro {ponto['erro_m'] * 100:.1f} cm  variação {ponto['variacao_m'] * 100:.1f} cm  "
            f"ψ {ponto['psi_graus']:+.0f}°  estações {ponto['estacoes']}  "
            f"pior estação {ponto['taxa_pior_estacao']:.0f} medições/s  {'ok' if ponto['ok'] else 'FALHOU'}")
        pontos.append(ponto)
        if problema:
            problemas.append(problema)

    gravar_conferencia(drone, altura_caixa, problemas, pontos, distancia)
    log(f"\nRegistro: {ARQUIVO_CONFERENCIA}")
    return problemas


def ultima_conferencia():
    return json.loads(ARQUIVO_CONFERENCIA.read_text()) if ARQUIVO_CONFERENCIA.exists() else None


def conferencia_valida():
    """None se há uma conferência aprovada recente deste mapa; senão, o motivo."""
    if not ARQUIVO_CONFERENCIA.exists():
        return "o mapa nunca foi conferido: rode 'python -m voo conferir-mapa'"
    c = json.loads(ARQUIVO_CONFERENCIA.read_text())
    idade_h = (datetime.now(timezone.utc) - datetime.fromisoformat(c["quando"])).total_seconds() / 3600
    if not c["aprovado"]:
        return "a última conferência do mapa reprovou: rode 'python -m voo conferir-mapa'"
    if c["mapa_sha256"] != _hash_mapa():
        return "o mapa da sala mudou desde a última conferência: rode 'python -m voo conferir-mapa'"
    if idade_h > config.VALIDADE_CONFERENCIA_H:
        return f"a conferência do mapa tem {idade_h:.0f} h (vale {config.VALIDADE_CONFERENCIA_H} h): rode 'conferir-mapa'"
    return None
