"""O mapa do Lighthouse: geometria nova, gravação no drone, conferência com trena.

Três travas impedem voar com um mapa errado:
1. `diferencas`: o mapa no drone tem de ser igual ao `mapa_sala.yaml`, completo e sem calibração falsa.
2. `gravar`: depois de gravar, o mapa é lido de volta do drone e comparado com o que foi enviado.
3. `conferencia_pendente`: o `mapa_sala.yaml` atual tem de ter sido aceito há pouco tempo: por uma geometria gravada
   aqui (como no gawane.py e na Bitcraze, ela basta) ou pela conferência com trena, que é opcional.

A geometria nova segue o procedimento da Bitcraze (cfclient, aba Lighthouse) com o estimador da própria cflib
(LhGeoEstimationManager): amostra na origem, uma no eixo X (dá a escala), algumas no plano do chão e, opcional,
algumas no espaço.
"""
import hashlib
import json
import threading
import time
from contextlib import contextmanager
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
def _limpar_leitura_lh(cf, lh_mem):
    """Destrava a memória Lighthouse na cflib após timeout, evitando 'Read operation already ongoing'."""
    lh_mem._clear_update_cb()
    cf.mem._read_requests.pop(lh_mem.id, None)


def _limpar_escrita_lh(cf):
    """Destrava escrita pendente na memória Lighthouse na cflib após timeout."""
    from cflib.crazyflie.mem import MemoryElement
    for lh_mem in cf.mem.get_mems(MemoryElement.TYPE_LH):
        lh_mem._clear_write_cb()
        with cf.mem._write_requests_lock:
            cf.mem._write_requests.pop(lh_mem.id, None)


def _canais_lighthouse(drone, canais=None):
    """Canais (0-index) a ler: só os válidos, ativos ou pedidos (evita ler os 16 canais pelo rádio)."""
    d = getattr(drone, "dados", {})
    if canais is None and "lighthouse.bsGeoVal" not in d and "lighthouse.bsCalVal" not in d:
        vagas = int(drone.cf.param.get_value("lighthouse.bsAvailable")).bit_length()
        return list(range(max(vagas, 2)))
    base = set(canais) if canais is not None else {0, 1}
    mascara = (int(d.get("lighthouse.bsGeoVal", 0))
               | int(d.get("lighthouse.bsCalVal", 0))
               | int(d.get("lighthouse.bsActive", 0)))
    for b in range(16):
        if (mascara >> b) & 1:
            base.add(b)
    return sorted(base)


def ler_do_drone(drone, canais=None):
    """(geometrias, calibrações) válidas guardadas no drone, por estação (0-index)."""
    from cflib.crazyflie.mem import MemoryElement
    lh_mems = ()
    for _ in range(3):         # com o rádio perdendo pacotes, a lista de memórias da conexão pode vir vazia
        lh_mems = drone.cf.mem.get_mems(MemoryElement.TYPE_LH)
        if lh_mems:
            break
        pronto = threading.Event()
        drone.cf.mem.refresh(pronto.set, pronto.set)
        pronto.wait(5)
    if not lh_mems:
        raise RuntimeError("Memória Lighthouse não encontrada no drone.")
    lh_mem = lh_mems[0]
    _limpar_leitura_lh(drone.cf, lh_mem)       # limpa eventual leitura travada de uma tentativa anterior

    lista_canais = _canais_lighthouse(drone, canais)
    geos, calibs = {}, {}
    prazo = time.time() + 10.0

    def ler_item(chamar, bs):
        restante = prazo - time.time()
        if restante <= 0:
            raise RuntimeError("O drone não devolveu o mapa do Lighthouse em 10 s.")
        pronto, resultado, falhou = threading.Event(), [], []
        try:
            chamar(bs,
                   lambda _mem, dado: (resultado.append(dado), pronto.set()),
                   lambda _mem: (falhou.append(True), pronto.set()))
            if not pronto.wait(restante):
                _limpar_leitura_lh(drone.cf, lh_mem)
                raise RuntimeError("O drone não devolveu o mapa do Lighthouse em 10 s.")
        except Exception:
            _limpar_leitura_lh(drone.cf, lh_mem)
            raise
        if falhou or not resultado:
            raise RuntimeError(f"Falha ao ler os dados do Lighthouse (estação {bs + 1}).")
        return resultado[0]

    for bs in lista_canais:
        g = ler_item(lh_mem.read_geo_data, bs)
        if g.valid:
            geos[bs] = g
    for bs in lista_canais:
        c = ler_item(lh_mem.read_calib_data, bs)
        if c.valid:
            calibs[bs] = c
    return geos, calibs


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
    # LighthouseSweepAngleAverageReader encerra assim que a primeira estação chega a 50 amostras: conferir que todas
    # atingiram o mínimo evita aceitar uma segunda estação com apenas 1–2 amostras ruidosas.
    boas = {bs: v for bs, v in medias.items() if v[0] >= C.lighthouse.amostras_min_geometria}
    if len(boas) < C.lighthouse.estacoes_min:
        detalhe = ", ".join(f"BS{bs + 1}:{v[0]}" for bs, v in sorted(medias.items())) or "nenhuma"
        drone.log(f"    amostras insuficientes ({detalhe}; mínimo {C.lighthouse.amostras_min_geometria} por estação); "
                  "afaste-se e tente de novo")
        return None
    drone.log("    ok: " + ", ".join(f"estação {bs + 1} ({v[0]} amostras)" for bs, v in sorted(boas.items())))
    return LhCfPoseSample({bs: v[1] for bs, v in boas.items()})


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


@contextmanager
def _estacoes_afastadas(distancia_min):
    """Na estimativa inicial, a cflib escolhe a posição de uma estação vista da outra pelo grupo de candidatas mais
    cheio, supondo que as soluções-espelho do IPPE se espalham entre amostras distantes. Com as amostras numa área
    pequena (uma folha A4), as espelho também se repetem, perto de zero, e ganham. Aqui saem as candidatas com as
    estações a menos de distancia_min uma da outra, fisicamente impossíveis."""
    from cflib.localization.lighthouse_initial_estimator import LighthouseInitialEstimator as E
    original = E.__dict__["_find_most_likely_positions"]

    def filtrado(cls, permutacoes):
        return original.__func__(cls, {par: [[p for p in candidatas if np.linalg.norm(p) >= distancia_min] or candidatas
                                              for candidatas in listas] for par, listas in permutacoes.items()})
    E._find_most_likely_positions = classmethod(filtrado)
    try:
        yield
    finally:
        E._find_most_likely_positions = original


def nova_geometria(drone, perguntar=input, log=print, eixo_x=C.geometria.eixo_x, amostras=None):
    """Guia o procedimento da Bitcraze, estima, mostra e, se aprovado e confirmado, grava no drone e na sala.
    Com amostras (um geometria_*.yaml de out/voo_real/), não mede: estima de novo a partir delas."""
    from cflib.localization.lighthouse_geo_estimation_manager import LhGeoEstimationManager, LhGeoInputContainer
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions, Pose

    c = LhGeoInputContainer(LhDeck4SensorPositions.positions)
    if amostras:
        with open(amostras, encoding="utf8") as f:
            c.populate_from_file_yaml(f)
        log(f"Amostras de {amostras} (origem, eixo X a {eixo_x:.3f} m, {c.xy_plane_sample_count()} no chão, "
            f"{c.xyz_space_sample_count()} no espaço).")
    else:
        _amostrar(drone, perguntar, log, eixo_x, c)

    log("\nEstimando a geometria (estimador da cflib) ...")
    with _estacoes_afastadas(C.geometria.distancia_min_estacoes):
        solucao = LhGeoEstimationManager.estimate_geometry(c.get_data_copy())
    if not amostras:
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
    if not solucao.progress_is_ok:
        problemas.append(f"o estimador não convergiu ({solucao.progress_info})")
    if len(poses) < C.lighthouse.estacoes_min:
        problemas.append(f"só {len(poses)} estação(ões) na solução")
    if erro_max > C.geometria.erro_max:
        problemas.append(f"erro de {erro_max * 100:.1f} cm numa amostra (máximo {C.geometria.erro_max * 100:.0f} cm)")

    for bs, p in sorted(poses.items()):
        log(f"   estação {bs + 1}: ({p.translation[0]:+.2f}, {p.translation[1]:+.2f}, {p.translation[2]:+.2f}) m")
    log(f"   erro dos feixes cruzados: médio {solucao.error_stats.mean * escala * 1000:.1f} mm, "
        f"máximo {erro_max * 1000:.1f} mm")
    if solucao.progress_is_ok and not solucao.has_converged:
        # O refinamento (least_squares) parou no limite de iterações da cflib; o erro acima é o que decide.
        log("   (o refinamento parou no limite de iterações; vale o erro dos feixes cruzados)")
    if problemas:
        for p in problemas:
            log(f"   PROBLEMA: {p}")
        raise SystemExit("Geometria rejeitada. Nada foi gravado.")
    if drone.sim is None and perguntar("\nGravar no drone e como mapa da sala? [s/N] ").strip().lower() != "s":
        raise SystemExit("Nada foi gravado.")
    gravar(drone, poses, log)


PASSOS_SIMPLES = """Geometria simples (uma amostra, como o gawane.py e o antigo "Estimate Geometry Simple" da Bitcraze).
O drone na origem define a sala: onde ele está é (0, 0, 0) e o nariz dele é o +x.

  1. Ligue as duas estações e espere o LED verde fixo.
  2. Ponha o drone no chão, plano, no ponto que será a origem.
  3. Vire o nariz do drone para o lado que será o +x da sala.
  4. Confira que ele vê as duas estações, sem nada no caminho nem superfície brilhante perto.
  5. Afaste-se (seu corpo tapa as estações) e aperte Enter.
"""


def estimar_simples(amostra):
    """Cada estação resolvida sozinha pelos 4 sensores do deck (IPPE da cflib), no referencial do drone na origem.
    Das duas soluções espelhadas fica a que deixa a estação em pé. Devolve {estação (0-index): Pose}.
    Menos precisa que a de várias amostras: em 2026-12-04, 10 a 14 cm e até 4° dela."""
    from cflib.localization.lighthouse_types import LhDeck4SensorPositions
    solucoes = amostra._find_ippe_solutions(amostra.angles_calibrated, LhDeck4SensorPositions.positions)
    poses, problemas = {}, []
    for bs in sorted(solucoes):
        pose = max(solucoes[bs], key=lambda q: q.rot_matrix[2, 2])     # o eixo z da estação mais vertical
        t = pose.translation
        if t[2] < C.geometria.altura_min_estacao or np.abs(t).max() > 10 or pose.rot_matrix[2, 2] < 0.2:
            problemas.append(f"estação {bs + 1}: solução implausível em {np.round(t, 2)} m (o drone está parado, "
                             "plano e vendo a estação sem obstáculo?)")
        poses[bs] = pose
    return poses, problemas


def geometria_simples(drone, perguntar=input, log=print):
    """O procedimento de uma amostra: mede na origem, mostra, e só grava se aprovado e confirmado."""
    log(PASSOS_SIMPLES)
    amostra = _medir(drone, perguntar, "Drone na origem, nariz para +x. Enter para medir ... ", ponto=(0.0, 0.0, 0.0))
    poses, problemas = estimar_simples(amostra)
    if len(poses) < C.lighthouse.estacoes_min:
        problemas.append(f"só {len(poses)} estação(ões) vista(s)")
    for bs, p in sorted(poses.items()):
        t = p.translation
        log(f"   estação {bs + 1}: ({t[0]:+.2f}, {t[1]:+.2f}, {t[2]:+.2f}) m")
    if problemas:
        for p in problemas:
            log(f"   PROBLEMA: {p}")
        raise SystemExit("Geometria rejeitada. Nada foi gravado.")
    if drone.sim is None and perguntar("\nGravar no drone e como mapa da sala? [s/N] ").strip().lower() != "s":
        raise SystemExit("Nada foi gravado.")
    gravar(drone, poses, log, metodo="geometria simples")


def _amostrar(drone, perguntar, log, eixo_x, c):
    """As amostras do procedimento da Bitcraze, no container c."""
    log(f"Marque no chão, com trena: a ORIGEM e um ponto a {eixo_x:.2f} m em +x (o +x da sala).\n"
        "Em cada amostra o drone fica parado, no chão, com as duas estações à vista; a direção do nariz não importa.")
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


def gravar(drone, poses, log=print, metodo="geometria da Bitcraze"):
    """Grava a geometria no drone (flash), confere lendo de volta e a torna o mapa da sala, já aceito pelo pré-voo
    (como no gawane.py e na Bitcraze, a geometria basta; a conferência com trena é opcional).
    O mapa antigo vai para out/voo_real/."""
    from cflib.crazyflie.mem import LighthouseBsGeometry
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos = {}
    for bs, pose in poses.items():
        g = LighthouseBsGeometry()
        g.origin, g.rotation_matrix, g.valid = pose.translation.tolist(), pose.rot_matrix.tolist(), True
        geos[bs] = g
    lidas, calibs = _escrever(drone, geos)
    if config.MAPA_SALA.exists():
        antigo = config.REGISTROS / f"mapa_sala_antes_{_agora():%Y%m%dT%H%M%SZ}.yaml"
        antigo.write_bytes(config.MAPA_SALA.read_bytes())
        log(f"Mapa antigo guardado em {antigo}")
    LighthouseConfigFileManager.write(str(config.MAPA_SALA), lidas, calibs)
    _registrar(drone, metodo, aprovado=True, problemas=[], pontos=[])
    log(f"Geometria gravada no drone, conferida e salva em {config.MAPA_SALA.name}. Mapa aceito pelo pré-voo por "
        f"{C.conferencia.validade_h} h (a conferência com trena é opcional).")


def copiar_mapa_da_sala(drone, log=print):
    """Grava no drone a geometria do mapa_sala.yaml (já conferido com outro drone) e confere lendo de volta.
    É o que se faz com o segundo e o terceiro drone de uma formação. O mapa da sala não muda."""
    if not config.MAPA_SALA.exists():
        raise SystemExit("Não há mapa da sala: rode 'python -m estagio geometria' com um drone primeiro.")
    _escrever(drone, ler_arquivo()[0])
    log(f"   {drone.uri}: mapa da sala gravado e conferido.")


def _escrever(drone, geos):
    """Grava as geometrias na flash do drone e as lê de volta. Devolve (geometrias, calibrações) lidas."""
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager, LighthouseConfigWriter
    cf = drone.cf
    vagas = int(cf.param.get_value("lighthouse.bsAvailable")).bit_length()
    # Só envia system_type=2 (LH2) se o drone ainda estiver em outro modo (trocar system_type apaga a flash).
    tipo_atual = int(cf.param.get_value("lighthouse.systemType"))
    system_type = None if tipo_atual == LighthouseConfigFileManager.SYSTEM_TYPE_V2 else LighthouseConfigFileManager.SYSTEM_TYPE_V2
    pronto, ok, salvo = threading.Event(), [], []

    def ao_salvar(pacote):                     # a cflib ignora a resposta "salvo na flash"; guardamos aqui
        if pacote.type == cf.loc.LH_PERSIST_DATA:
            salvo.append(pacote.data)

    cf.loc.receivedLocationPacket.add_callback(ao_salvar)
    try:
        _limpar_escrita_lh(cf)
        LighthouseConfigWriter(cf, nr_of_base_stations=vagas).write_and_store_config(
            lambda sucesso: (ok.append(sucesso), pronto.set()), geos=geos, system_type=system_type)
        if not pronto.wait(15.0):
            _limpar_escrita_lh(cf)
            raise SystemExit("O drone não confirmou a gravação em 15 s. Rode 'geometria' de novo.")
    finally:
        cf.loc.receivedLocationPacket.remove_callback(ao_salvar)
    if not ok[0] or not salvo or not salvo[0]:
        raise SystemExit("O drone informou falha ao salvar na flash. Rode 'geometria' de novo.")

    lidas, calibs = ler_do_drone(drone, canais=geos.keys())
    if not _iguais(lidas, geos):
        raise SystemExit("A geometria lida de volta do drone não é a gravada. O mapa da sala NÃO foi trocado.")
    return lidas, calibs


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

    _registrar(drone, "trena", aprovado=not problemas, problemas=problemas, pontos=registro)
    log(f"\nRegistro: {_conferencia()}")
    return problemas


def _registrar(drone, metodo, **resultado):
    """O aceite do mapa da sala atual: por uma geometria gravada aqui ou pela conferência com trena."""
    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    _conferencia().write_text(json.dumps(dict(quando=_agora().isoformat(timespec="seconds"), drone=drone.uri,
                                           mapa_sha256=hash_mapa(), metodo=metodo, **resultado),
                                      indent=2, ensure_ascii=False))


def metodo_do_aceite():
    """Como o mapa da sala atual foi aceito: "geometria simples", "geometria da Bitcraze" ou "trena"."""
    return json.loads(_conferencia().read_text()).get("metodo", "trena")


def conferencia_pendente():
    """None se o mapa da sala atual foi aceito há pouco (geometria gravada aqui ou conferência com trena); senão,
    o motivo."""
    if not _conferencia().exists():
        return "o mapa da sala não veio de uma geometria feita aqui: faça a geometria (ou confira com trena)"
    c = json.loads(_conferencia().read_text())
    if c["mapa_sha256"] != hash_mapa():
        return "o mapa da sala mudou desde a última geometria: faça a geometria (ou confira com trena)"
    if not c["aprovado"]:
        return "a última conferência com trena reprovou o mapa: refaça a geometria"
    idade_h = (_agora() - datetime.fromisoformat(c["quando"])).total_seconds() / 3600
    if idade_h > C.conferencia.validade_h:
        return (f"o mapa tem {idade_h:.0f} h (vale {C.conferencia.validade_h} h): refaça a geometria "
                "(ou confira com trena)")
    return None
