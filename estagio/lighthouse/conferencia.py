"""Conferência do mapa com trena: o drone parado em pontos marcados no chão; a estimativa tem de bater.

Pontos: origem, `distancia` em +x, `distancia` em +y, em cima de uma caixa (opcional), de volta à origem;
sempre com o nariz para +x. O resultado fica em out/voo_real/ultima_conferencia_mapa.json, e o pré-voo
exige uma conferência aprovada recente do mapa atual (validade()).
"""
import json
import time
from datetime import datetime, timezone

import numpy as np

from .. import config
from ..config import LIMITES
from .mapa import comparar_com_sala, hash_mapa

ARQUIVO = config.REGISTROS / "ultima_conferencia_mapa.json"
C = LIMITES.conferencia


def pontos(altura_caixa=None, distancia=C.distancia_eixo):
    """[(onde, posição esperada)] na ordem em que o drone é posto."""
    d, cm = distancia, f"{distancia * 100:.0f} cm"
    lista = [("origem, nariz para +x", np.array([0.0, 0.0, 0.0])),
             (f"{cm} no sentido +x (à frente da origem), nariz para +x", np.array([d, 0.0, 0.0])),
             (f"{cm} no sentido +y (à esquerda da origem), nariz para +x", np.array([0.0, d, 0.0]))]
    if altura_caixa:
        lista.append((f"em cima da caixa de {altura_caixa * 100:.1f} cm, sobre a origem, nariz para +x",
                      np.array([0.0, 0.0, altura_caixa])))
    lista.append(("de volta à origem, nariz para +x (ponto de decolagem)", np.array([0.0, 0.0, 0.0])))
    return lista


def validar_distancia(cm):
    """Distância dos pontos em +x e +y, em m, a partir de um valor em cm (vazio = o padrão)."""
    d = C.distancia_eixo if cm in (None, "") else float(str(cm).replace(",", ".")) / 100
    if not C.distancia_min <= d <= C.distancia_max:
        raise ValueError(f"distância em +x fora de {C.distancia_min * 100:.0f}–{C.distancia_max * 100:.0f} cm")
    return d


def medir_parado(drone, segundos=C.tempo_medida):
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


def esperar_estacoes(drone, log=print):
    """Antes de medir: dá tempo de a pessoa se afastar e espera o drone ver todas as estações de novo.
    Quem se debruça sobre o drone tapa uma estação; sem ela o estimador deriva e o ponto reprova à toa."""
    time.sleep(C.espera_afastar)
    fim, avisou = time.time() + C.espera_estacoes_max, False
    while time.time() < fim:
        if (drone.estacoes_ativas >= LIMITES.lighthouse.estacoes_min
                and min(drone.taxas_estacoes) >= LIMITES.lighthouse.taxa_min_estacao):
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
    ok = bool(erro <= C.tolerancia_ponto and variacao <= LIMITES.lighthouse.espalhamento_max
              and estacoes >= LIMITES.lighthouse.estacoes_min
              and abs(psi) <= np.radians(LIMITES.pre_voo.guinada_no_chao_max)
              and taxa >= LIMITES.lighthouse.taxa_min_estacao)
    ponto = dict(onde=onde, esperado=esperado.tolist(), medido=medido.tolist(), erro_m=float(erro),
                 variacao_m=float(variacao), psi_graus=float(np.degrees(psi)), estacoes=int(estacoes),
                 taxa_pior_estacao=taxa, ok=ok)
    problema = None if ok else (f"ponto {i} ({onde}): erro {erro * 100:.1f} cm, ψ {np.degrees(psi):+.0f}°, "
                                f"variação {variacao * 100:.1f} cm, {estacoes} estações, pior estação {taxa:.0f}/s")
    return ponto, problema


def gravar(drone, altura_caixa, problemas, lista, distancia=C.distancia_eixo):
    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    ARQUIVO.write_text(json.dumps(dict(
        quando=datetime.now(timezone.utc).isoformat(timespec="seconds"), drone=drone.uri, mapa_sha256=hash_mapa(),
        tolerancia_m=C.tolerancia_ponto, caixa_m=altura_caixa, distancia_eixo_m=distancia,
        aprovado=not problemas, problemas=problemas, pontos=lista), indent=2, ensure_ascii=False))


def conferir(drone, perguntar=input, log=print, distancia=C.distancia_eixo):
    """Guia a conferência pelo terminal. Devolve a lista de problemas (vazia = mapa aprovado)."""
    cm = f"{distancia * 100:.0f} cm"
    log(f"Marque no chão, com trena: a origem, {cm} em +x e {cm} em +y. Motores desligados.")
    resposta = perguntar("Altura da caixa em cm para conferir o z (Enter para pular): ").strip().replace(",", ".")
    altura_caixa = float(resposta) / 100 if resposta else None

    problemas = comparar_com_sala(drone, log)
    perguntar("\nPonha o drone na ORIGEM, nariz para +x, parado. Enter para reiniciar o estimador ...")
    if not drone.reiniciar_estimador():
        problemas.append("o Kalman não convergiu")

    lista = []
    for i, (onde, esperado) in enumerate(pontos(altura_caixa, distancia), 1):
        perguntar(f"\n[{i}] Ponha o drone {onde}. Solte e tire a mão. Enter para medir ...")
        ponto, problema = avaliar_ponto(drone, i, onde, esperado, log)
        log(f"    esperado {np.round(esperado, 3)}  medido {np.round(ponto['medido'], 3)}  "
            f"erro {ponto['erro_m'] * 100:.1f} cm  variação {ponto['variacao_m'] * 100:.1f} cm  "
            f"ψ {ponto['psi_graus']:+.0f}°  estações {ponto['estacoes']}  "
            f"pior estação {ponto['taxa_pior_estacao']:.0f} medições/s  {'ok' if ponto['ok'] else 'FALHOU'}")
        lista.append(ponto)
        if problema:
            problemas.append(problema)

    gravar(drone, altura_caixa, problemas, lista, distancia)
    log(f"\nRegistro: {ARQUIVO}")
    return problemas


def ultima():
    return json.loads(ARQUIVO.read_text()) if ARQUIVO.exists() else None


def validade():
    """None se há uma conferência aprovada recente deste mapa; senão, o motivo."""
    c = ultima()
    if c is None:
        return "o mapa nunca foi conferido: rode 'python -m estagio conferir-mapa'"
    if not c["aprovado"]:
        return "a última conferência do mapa reprovou: rode 'python -m estagio conferir-mapa'"
    if c["mapa_sha256"] != hash_mapa():
        return "o mapa da sala mudou desde a última conferência: rode 'python -m estagio conferir-mapa'"
    idade_h = (datetime.now(timezone.utc) - datetime.fromisoformat(c["quando"])).total_seconds() / 3600
    if idade_h > C.validade_h:
        return f"a conferência do mapa tem {idade_h:.0f} h (vale {C.validade_h} h): rode 'conferir-mapa'"
    return None
