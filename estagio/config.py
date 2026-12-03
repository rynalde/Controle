"""Lê config.toml. Uso: `from .config import C` e `C.envelope.inclinacao_max`."""
import tomllib
from pathlib import Path
from types import SimpleNamespace

PASTA = Path(__file__).resolve().parent
MAPA_SALA = PASTA / "mapa_sala.yaml"                  # geometria das estações que o drone tem de ter
REGISTROS = PASTA.parent / "out" / "voo_real"         # conferências, sessões de geometria, mapas antigos


def _ns(d):
    return SimpleNamespace(**{k: _ns(v) if isinstance(v, dict) else v for k, v in d.items()})


with open(PASTA / "config.toml", "rb") as f:
    _dados = tomllib.load(f)
DRONES = _dados.pop("drones")
DRONE_PADRAO = DRONES.pop("padrao")
C = _ns(_dados)


def usar_simulador():
    """No CrazySim, o mapa da sala e os registros ficam à parte: o simulador nunca troca o mapa do laboratório."""
    global MAPA_SALA, REGISTROS
    REGISTROS = PASTA.parent / "out" / "voo_sim"
    MAPA_SALA = REGISTROS / "mapa_sala.yaml"


def uri(drone=None):
    """Nome (cf1, ...), URI (radio://, udp://) ou None (o padrão) → URI."""
    drone = drone or DRONE_PADRAO
    if drone in DRONES:
        return DRONES[drone]
    if "://" in drone:
        return drone
    raise SystemExit(f"Drone desconhecido: {drone} (conhecidos: {', '.join(DRONES)}, ou uma URI radio://...)")
