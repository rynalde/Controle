"""O mapa do Lighthouse: geometria nova, gravação no drone, conferência com trena.

Três travas impedem voar com um mapa errado:
1. `diferencas`: o mapa no drone tem de ser igual ao `mapa_sala.yaml`, completo e sem calibração falsa.
2. `gravar`: depois de gravar, o mapa é lido de volta do drone e comparado com o que foi enviado.
3. `conferencia_pendente`: o `mapa_sala.yaml` atual tem de ter passado na conferência com trena há pouco tempo.

A geometria nova segue o procedimento da Bitcraze (cfclient, aba Lighthouse) com o estimador da própria cflib
(LhGeoEstimationManager): amostra na origem, uma no eixo X (dá a escala), algumas no plano do chão e, opcional,
algumas no espaço.
"""
import hashlib
import json
import threading
import time
from datetime import datetime, timezone

import numpy as np

from . import config
from .config import C

# No CrazySim, os pontos do chão (x, y, guinada) em que o simulador põe o drone no passo 3 da geometria
PONTOS_SIM_CHAO = [(0.0, 0.8, 1.0), (0.7, -0.6, -2.0), (-0.6, 0.5, 2.5)]


def _agora():
    return datetime.now(timezone.utc)


def _conferencia():
    return config.REGISTROS / "ultima_conferencia_mapa.json"


def hash_mapa():
    return hashlib.sha256(config.MAPA_SALA.read_bytes()).hexdigest()


# ---------------------------------------------------------------------------------------- ler e comparar
def ler_do_drone(drone):
    """(geometrias, calibrações) válidas guardadas no drone, por estação (0-index)."""
    from cflib.crazyflie.mem import LighthouseMemHelper
    ajudante, lido = LighthouseMemHelper(drone.cf), []
    for ler in (ajudante.read_all_geos, ajudante.read_all_calibs):
        pronto, dados = threading.Event(), {}
        ler(lambda d: (dados.update(d), pronto.set()))
        if not pronto.wait(10):
            raise RuntimeError("O drone não devolveu o mapa do Lighthouse em 10 s.")
        lido.append({k: v for k, v in dados.items() if v.valid})
    return tuple(lido)


def ler_arquivo():
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos, calibs, _ = LighthouseConfigFileManager.read(str(config.MAPA_SALA))
    return geos, calibs


def _iguais(a, b):
    return a.keys() == b.keys() and all(
        np.allclose(a[bs].origin, b[bs].origin, atol=1e-4)
        and np.allclose(a[bs].rotation_matrix, b[bs].rotation_matrix, atol=1e-4) for bs in a)


def diferencas(drone):
    """Problemas do mapa que está no drone (lista vazia = é o mapa da sala, completo)."""
    geos, calibs = ler_do_drone(drone)
    problemas = []
    if len(geos) < C.lighthouse.estacoes_min:
        problemas.append(f"o drone só tem geometria de {len(geos)} estação(ões)")
    if set(geos) - set(calibs):
        problemas.append(f"falta a calibração das estações {sorted(b + 1 for b in set(geos) - set(calibs))}: "
                         "deixe o drone ~20 s à vista delas")
    falsas = [bs + 1 for bs, c in calibs.items() if c.uid in C.lighthouse.calibracoes_falsas]
    if falsas:
        problemas.append(f"calibração falsa nas estações {falsas}: deixe o drone ~20 s à vista delas")
    if not config.MAPA_SALA.exists():
        problemas.append("não há mapa da sala: rode 'python -m estagio geometria'")
    elif not _iguais(geos, ler_arquivo()[0]):
        problemas.append(f"a geometria no drone difere do {config.MAPA_SALA.name}: rode "
                         "'python -m estagio geometria' (ou use outro drone)")
    return problemas


# ---------------------------------------------------------------------------------------- geometria nova
def _amostra(drone):
    """Média dos ângulos das estações com o drone parado, ou None se menos de 2 estações foram vistas."""
    from cflib.localization.lighthouse_cf_pose_sample import LhCfPoseSample
    from cflib.localization.lighthouse_sweep_angle_reader import LighthouseSweepAngleAverageReader
    pronto, medias = threading.Event(), {}
    leitor = LighthouseSweepAngleAverageReader(drone.cf, lambda m: (medias.update(m), pronto.set()))
    leitor.start_angle_collection()
    if not pronto.wait(C.geometria.tempo_amostra):
        leitor.stop_angle_collection()
    if len(medias) < C.lighthouse.estacoes_min:
        drone.log(f"    só {len(medias)} estação(ões) vista(s); afaste-se e tente de novo")
        return None
    drone.log(f"    ok: estações {sorted(b + 1 for b in medias)}")
    return LhCfPoseSample({bs: v[1] for bs, v in medias.items()})


def _por(drone, perguntar, texto, ponto):
    """Pede a quem está na sala que ponha o drone no ponto e devolve a resposta. No CrazySim, o simulador põe
    o drone no ponto (x, y, guinada) e responde Enter; sem ponto, responde 'f' (passo opcional encerrado)."""
    if drone.sim is None:
        return perguntar(texto).strip().lower()
    if ponto is None:
        return "f"
    drone.sim.colocar(*ponto)
    drone.log(f"{texto}(simulador: drone em x {ponto[0]:+.2f}, y {ponto[1]:+.2f}, ψ {np.degrees(ponto[2]):+.0f}°)")
    return ""


def _medir(drone, perguntar, texto, opcional=False, ponto=None):
    """Pede uma amostra até conseguir. Com opcional, 'f' encerra e devolve None."""
    while True:
        if opcional and _por(drone, perguntar, texto, ponto) == "f":
            return None
        if not opcional:
            _por(drone, perguntar, texto, ponto)
        time.sleep(1.0)                          # a mão sai de perto do drone
        amostra = _amostra(drone)
        if amostra is not None:
            return amostra
        if drone.sim is not None:
            raise SystemExit("O drone simulado não vê as estações nesse ponto (simulador/lighthouse_sala.yaml).")


def nova_geometria(drone, perguntar=input, log=print, eixo_x=C.geometria.eixo_x):
    """Guia o procedimento da Bitcraze, estima, mostra e, se aprovado e confirmado, grava no drone e na sala."""
    from cflib.localization.lighthouse_geo_estimation_manager import LhGeoEstimationManager, LhGeoInputContainer
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions, Pose

    log(f"Marque no chão, com trena: a ORIGEM e um ponto a {eixo_x:.2f} m em +x (o +x da sala).\n"
        "Em cada amostra o drone fica parado, no chão, com as duas estações à vista; a direção do nariz não importa.")
    c = LhGeoInputContainer(LhDeck4SensorPositions.positions)
    c.set_origin_sample(_medir(drone, perguntar, "\n[1/4] Drone na ORIGEM. Enter para medir ... ",
                               ponto=(0.0, 0.0, 0.5)))
    c.set_x_axis_sample(_medir(drone, perguntar, f"\n[2/4] Drone a {eixo_x:.2f} m em +x. Enter para medir ... ",
                               ponto=(eixo_x, 0.0, -0.5)))
    log("\n[3/4] Plano do chão: ponha o drone no chão fora do eixo X (por exemplo em +y e em -y, longe da origem).")
    while True:
        n = c.xy_plane_sample_count()
        amostra = _medir(drone, perguntar, f"    ponto {n + 1} no chão: Enter mede" + ("" if n == 0 else ", 'f' termina")
                         + " ... ", opcional=n > 0, ponto=PONTOS_SIM_CHAO[n] if n < len(PONTOS_SIM_CHAO) else None)
        if amostra is None:
            break
        c.append_xy_plane_sample(amostra)
    log("\n[4/4] Opcional, melhora a geometria: o drone parado acima do chão (caixa, suporte), em lugares variados.")
    while (amostra := _medir(drone, perguntar, f"    ponto {c.xyz_space_sample_count() + 1} no espaço: "
                             "Enter mede, 'f' termina ... ", opcional=True)) is not None:
        c.append_xyz_space_samples([amostra])

    log("\nEstimando a geometria (estimador da cflib) ...")
    solucao = LhGeoEstimationManager.estimate_geometry(c.get_data_copy())
    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    sessao = config.REGISTROS / f"geometria_{_agora():%Y%m%dT%H%M%SZ}.yaml"
    with open(sessao, "w", encoding="utf8") as f:
        c.save_as_yaml_file(f)
    log(f"Amostras guardadas em {sessao}")

    escala = eixo_x / LhGeoEstimationManager.REFERENCE_DIST     # a cflib põe a amostra do eixo X em 1 m
    poses = {bs: Pose(p.rot_matrix, p.translation * escala) for bs, p in solucao.bs_poses.items()}
    erro_max = solucao.error_stats.max * escala
    problemas = [info for ok, info in [(solucao.is_origin_sample_valid, f"origem: {solucao.origin_sample_info}"),
                                       (solucao.is_x_axis_samples_valid, f"eixo X: {solucao.x_axis_samples_info}"),
                                       (solucao.is_xy_plane_samples_valid, f"plano: {solucao.xy_plane_samples_info}"),
                                       (not solucao.general_failure_info, solucao.general_failure_info)] if not ok]
    if not solucao.progress_is_ok or not solucao.has_converged:
        problemas.append(f"o estimador não convergiu ({solucao.progress_info})")
    if len(poses) < C.lighthouse.estacoes_min:
        problemas.append(f"só {len(poses)} estação(ões) na solução")
    if erro_max > C.geometria.erro_max:
        problemas.append(f"erro de {erro_max * 100:.1f} cm numa amostra (máximo {C.geometria.erro_max * 100:.0f} cm)")

    for bs, p in sorted(poses.items()):
        log(f"   estação {bs + 1}: ({p.translation[0]:+.2f}, {p.translation[1]:+.2f}, {p.translation[2]:+.2f}) m")
    log(f"   erro dos feixes cruzados: médio {solucao.error_stats.mean * escala * 1000:.1f} mm, "
        f"máximo {erro_max * 1000:.1f} mm")
    if problemas:
        for p in problemas:
            log(f"   PROBLEMA: {p}")
        raise SystemExit("Geometria rejeitada. Nada foi gravado.")
    if drone.sim is None and perguntar("\nGravar no drone e como mapa da sala? [s/N] ").strip().lower() != "s":
        raise SystemExit("Nada foi gravado.")
    gravar(drone, poses, log)


def gravar(drone, poses, log=print):
    """Grava a geometria no drone (flash), confere lendo de volta e a torna o mapa da sala.
    O mapa antigo vai para out/voo_real/; a conferência com trena passa a ser exigida de novo."""
    from cflib.crazyflie.mem import LighthouseBsGeometry
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager, LighthouseConfigWriter
    geos = {}
    for bs, pose in poses.items():
        g = LighthouseBsGeometry()
        g.origin, g.rotation_matrix, g.valid = pose.translation.tolist(), pose.rot_matrix.tolist(), True
        geos[bs] = g

    cf = drone.cf
    vagas = int(cf.param.get_value("lighthouse.bsAvailable")).bit_length()
    pronto, ok, salvo = threading.Event(), [], []

    def ao_salvar(pacote):                     # a cflib ignora a resposta "salvo na flash"; guardamos aqui
        if pacote.type == cf.loc.LH_PERSIST_DATA:
            salvo.append(pacote.data)

    cf.loc.receivedLocationPacket.add_callback(ao_salvar)
    try:
        LighthouseConfigWriter(cf, nr_of_base_stations=vagas).write_and_store_config(
            lambda sucesso: (ok.append(sucesso), pronto.set()), geos=geos)
        if not pronto.wait(15.0):
            raise SystemExit("O drone não confirmou a gravação em 15 s. Rode 'geometria' de novo.")
    finally:
        cf.loc.receivedLocationPacket.remove_callback(ao_salvar)
    if not ok[0] or not salvo or not salvo[0]:
        raise SystemExit("O drone informou falha ao salvar na flash. Rode 'geometria' de novo.")

    lidas, calibs = ler_do_drone(drone)
    if not _iguais(lidas, geos):
        raise SystemExit("A geometria lida de volta do drone não é a gravada. O mapa da sala NÃO foi trocado.")
    if config.MAPA_SALA.exists():
        antigo = config.REGISTROS / f"mapa_sala_antes_{_agora():%Y%m%dT%H%M%SZ}.yaml"
        antigo.write_bytes(config.MAPA_SALA.read_bytes())
        log(f"Mapa antigo guardado em {antigo}")
    LighthouseConfigFileManager.write(str(config.MAPA_SALA), lidas, calibs)
    log(f"Geometria gravada no drone, conferida e salva em {config.MAPA_SALA.name}.\n"
        "Agora confira com trena: 'python -m estagio conferir'.")


# ---------------------------------------------------------------------------------------- conferência
def _parado(drone, segundos=C.conferencia.tempo_medida):
    """Média da posição, quanto ela variou, a guinada média e o menor nº de estações vistas."""
    pos, psi, est = [], [], []
    fim = time.time() + segundos
    while time.time() < fim:
        pos.append(drone.posicao); psi.append(drone.atitude[2]); est.append(drone.estacoes)
        time.sleep(0.05)
    pos = np.array(pos)
    return pos.mean(axis=0), np.ptp(pos, axis=0).max(), float(np.mean(psi)), min(est)


def conferir(drone, perguntar=input, log=print, distancia=C.conferencia.distancia):
    """Drone parado em pontos marcados com trena, nariz para +x; a posição estimada tem de bater.
    Devolve a lista de problemas (vazia = mapa aprovado) e grava o resultado."""
    problemas = diferencas(drone)
    if problemas:
        for p in problemas:
            log(f"   PROBLEMA: {p}")
        raise SystemExit("O mapa do drone não é o da sala; conferir não adianta.")
    cm = f"{distancia * 100:.0f} cm"
    log(f"Marque no chão, com trena: a origem, {cm} em +x e {cm} em +y. Motores desligados.")
    r = "" if drone.sim else perguntar("Altura de uma caixa em cm, para conferir o z (Enter pula): ").strip()
    r = r.replace(",", ".")
    caixa = float(r) / 100 if r else None
    pontos = [("na origem", [0, 0, 0]), (f"a {cm} em +x", [distancia, 0, 0]), (f"a {cm} em +y", [0, distancia, 0])]
    if caixa:
        pontos.append((f"em cima da caixa de {caixa * 100:.1f} cm, na origem", [0, 0, caixa]))

    registro = []
    for i, (onde, esperado) in enumerate(pontos, 1):
        _por(drone, perguntar, f"\n[{i}/{len(pontos)}] Drone {onde}, nariz para +x, parado. Tire a mão e Enter ... ",
             (esperado[0], esperado[1], 0.0))
        time.sleep(1.5)
        drone.reiniciar_estimador()
        medido, variacao, psi, estacoes = _parado(drone)
        erro = float(np.linalg.norm(medido - esperado))
        ok = (erro <= C.conferencia.tolerancia and variacao <= C.conferencia.variacao_max
              and estacoes >= C.lighthouse.estacoes_min and abs(psi) <= np.radians(C.pre_voo.guinada_no_chao_max))
        log(f"    medido {np.round(medido, 3)}  erro {erro * 100:.1f} cm  variação {variacao * 100:.1f} cm  "
            f"ψ {np.degrees(psi):+.0f}°  {estacoes} estações  {'ok' if ok else 'FALHOU'}")
        if not ok:
            problemas.append(f"{onde}: erro {erro * 100:.1f} cm, variação {variacao * 100:.1f} cm, "
                             f"ψ {np.degrees(psi):+.0f}°, {estacoes} estações")
        registro.append(dict(onde=onde, esperado=esperado, medido=medido.tolist(), erro_m=erro, ok=bool(ok)))

    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    _conferencia().write_text(json.dumps(dict(quando=_agora().isoformat(timespec="seconds"), drone=drone.uri,
                                           mapa_sha256=hash_mapa(), aprovado=not problemas, problemas=problemas,
                                           pontos=registro), indent=2, ensure_ascii=False))
    log(f"\nRegistro: {_conferencia()}")
    return problemas


def conferencia_pendente():
    """None se o mapa da sala atual passou na conferência há pouco; senão, o motivo."""
    if not _conferencia().exists():
        return "o mapa nunca foi conferido: rode 'python -m estagio conferir'"
    c = json.loads(_conferencia().read_text())
    if c["mapa_sha256"] != hash_mapa():
        return "o mapa mudou desde a última conferência: rode 'python -m estagio conferir'"
    if not c["aprovado"]:
        return "a última conferência reprovou o mapa: refaça a geometria ou confira de novo"
    idade_h = (_agora() - datetime.fromisoformat(c["quando"])).total_seconds() / 3600
    if idade_h > C.conferencia.validade_h:
        return f"a conferência tem {idade_h:.0f} h (vale {C.conferencia.validade_h} h): rode 'conferir'"
    return None
