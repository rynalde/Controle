"""Configuração do voo real, lida dos arquivos desta pasta (o código não guarda números).

    drones.toml      URIs dos drones do laboratório
    limites.toml     missão, envelope de voo, Lighthouse, pré-voo, descida às cegas
    web.toml         servidor da calibração pelo celular e túnel
    mapa_sala.yaml   geometria das estações da sala (formato do cfclient)

Uso: `from estagio.config import LIMITES` e `LIMITES.envelope.inclinacao_max`.
"""
import tomllib
from pathlib import Path
from types import SimpleNamespace

PASTA = Path(__file__).resolve().parent
RAIZ = PASTA.parent.parent
REGISTROS = RAIZ / "out" / "voo_real"          # CSVs, conferências, mapas antigos (fora do git)
MAPA_SALA = PASTA / "mapa_sala.yaml"


def _ler(nome):
    with open(PASTA / nome, "rb") as f:
        return tomllib.load(f)


def _ns(dados):
    return SimpleNamespace(**{k: _ns(v) if isinstance(v, dict) else v for k, v in dados.items()})


_drones = _ler("drones.toml")
DRONES = {nome: d["uri"] for nome, d in _drones["drones"].items()}
DRONE_PADRAO = _drones["padrao"]
LIMITES = _ns(_ler("limites.toml"))
WEB = _ns(_ler("web.toml"))
WEB.tunel.token = Path.home() / WEB.tunel.token

if DRONE_PADRAO not in DRONES:
    raise ValueError(f"drones.toml: o padrão '{DRONE_PADRAO}' não está na lista de drones")


def uri(drone=None):
    """Nome do drone (cf1, ...), uma URI (radio://, udp://) ou None (o padrão) → URI."""
    drone = drone or DRONE_PADRAO
    if drone in DRONES:
        return DRONES[drone]
    if "://" in drone:
        return drone
    raise ValueError(f"drone desconhecido: {drone} (conhecidos: {', '.join(DRONES)}, ou uma URI radio://...)")
