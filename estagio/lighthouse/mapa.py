"""O mapa do Lighthouse: o do drone tem de ser o da sala (config/mapa_sala.yaml).

comparar_com_sala   pega estações trocadas, geometria incompleta e calibração falsa
salvar              a geometria do drone vira o mapa da sala
gravar_geometria    uma geometria nova vai para o drone (flash) e para o mapa da sala
"""
import hashlib
import threading
from datetime import datetime, timezone

import numpy as np

from .. import config
from ..config import LIMITES


def hash_mapa():
    return hashlib.sha256(config.MAPA_SALA.read_bytes()).hexdigest()


def ler_sala():
    """(geometrias, calibrações) de mapa_sala.yaml."""
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos, calibs, _ = LighthouseConfigFileManager.read(str(config.MAPA_SALA))
    return geos, calibs


def comparar_com_sala(drone, log=print):
    """Lista de problemas (vazia = o mapa do drone é o da sala e está completo)."""
    geos, calibs = drone.ler_mapa()
    log(f"   estações no drone: geometria {sorted(geos)}, calibração {sorted(calibs)}")
    problemas = []
    if len(geos) < LIMITES.lighthouse.estacoes_min or set(geos) - set(calibs):
        problemas.append("geometria ou calibração incompleta no drone")
    falsas = [bs for bs, c in calibs.items() if c.uid in LIMITES.lighthouse.calibracoes_falsas]
    if falsas:
        problemas.append(f"calibração falsa nas estações {falsas} (escrita pelo gawane.py): espere ~20 s "
                         "com as estações à vista")
    sala, _ = ler_sala()
    igual = geos.keys() == sala.keys() and all(
        np.allclose(geos[bs].origin, g.origin, atol=1e-3)
        and np.allclose(geos[bs].rotation_matrix, g.rotation_matrix, atol=1e-3) for bs, g in sala.items())
    if igual:
        log("   geometria do drone = mapa da sala")
    else:
        problemas.append(f"a geometria do drone difere do mapa da sala ({config.MAPA_SALA.name}). Se a do drone "
                         "foi refeita de propósito, rode 'python -m estagio salvar-mapa' e depois 'conferir-mapa'")
    return problemas


def salvar(drone, log=print):
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    geos, calibs = drone.ler_mapa()
    if len(geos) < LIMITES.lighthouse.estacoes_min:
        raise SystemExit(f"O drone só tem {len(geos)} estação(ões) com geometria; nada foi salvo.")
    _guardar_mapa_antigo(log)
    LighthouseConfigFileManager.write(str(config.MAPA_SALA), geos, calibs)
    log(f"Mapa da sala salvo em {config.MAPA_SALA} (estações {sorted(geos)}). Confira-o com 'conferir-mapa'.")


def gravar_geometria(drone, geos, log=print):
    """Grava a geometria nova no drone (flash) e a torna o mapa da sala.
    As calibrações ficam as que o drone recebeu das estações."""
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
    salvar(drone, log)


def _guardar_mapa_antigo(log):
    if config.MAPA_SALA.exists():
        config.REGISTROS.mkdir(parents=True, exist_ok=True)
        copia = config.REGISTROS / f"mapa_sala_antes_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.yaml"
        copia.write_bytes(config.MAPA_SALA.read_bytes())
        log(f"Mapa antigo guardado em {copia}")
