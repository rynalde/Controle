"""Enlace de cada drone real: o cabo USB quando ele está no cabo, senão o Crazyradio.

O config.toml dá o endereço de rádio de cada drone (radio://0/80/2M/E7E7E7E702). O cflib fala com um Crazyflie só
pelo USB (usb://0); para saber qual drone está no cabo, a ponte lê o endereço de rádio gravado na EEPROM dele e o
procura no config.toml. Os outros seguem pelo rádio. No cabo o drone carrega: a tensão lida é a de carga, e o pré-voo
recusa voar (checagens.bateria).
"""
import re
import threading

USB = "usb://0"
_enderecos = {}          # (barramento, endereço USB) → endereço de rádio lido da EEPROM; muda ao religar o cabo


def endereco(uri):
    """radio://0/80/2M/E7E7E7E702 → 0xE7E7E7E702; None se a URI não tem endereço."""
    m = re.search(r"/([0-9A-Fa-f]{10})$", uri or "")
    return int(m.group(1), 16) if m else None


def radio_presente():
    try:
        from cflib.drivers.crazyradio import get_serials
        return bool(get_serials())
    except Exception:
        return False


def _usb_presente():
    """O Crazyflie no cabo (o dispositivo pyusb) ou None."""
    try:
        from cflib.drivers.cfusb import _find_devices
        devs = _find_devices()
        return devs[0] if devs else None
    except Exception:
        return None


def _ler_endereco_usb(espera=5.0):
    """Endereço de rádio da EEPROM do drone no cabo, por uma conexão curta. None se ele não responder."""
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.mem import MemoryElement
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    from . import config
    cflib.crtp.init_drivers()
    with SyncCrazyflie(USB, cf=Crazyflie(rw_cache=str(config.REGISTROS / "cflib_cache"))) as scf:
        mems = scf.cf.mem.get_mems(MemoryElement.TYPE_I2C)
        if not mems:
            return None
        lido = threading.Event()
        mems[0].update(lambda _m: lido.set())
        lido.wait(espera)
        return mems[0].elements.get("radio_address")


def endereco_usb(log=print):
    """Endereço de rádio do drone no cabo (com cache enquanto o cabo não sai), ou None sem cabo."""
    dev = _usb_presente()
    if dev is None:
        _enderecos.clear()
        return None
    chave = (getattr(dev, "bus", None), getattr(dev, "address", None))
    if chave not in _enderecos:
        resultado = {}

        def ler():
            try:
                resultado["end"] = _ler_endereco_usb()
            except Exception as e:
                resultado["erro"] = e
        t = threading.Thread(target=ler, name="usb", daemon=True)
        t.start()
        t.join(10.0)
        if "end" not in resultado or resultado["end"] is None:
            log(f"cabo USB: o drone não disse o endereço de rádio ({resultado.get('erro', 'sem resposta')})")
            return None
        _enderecos.clear()
        _enderecos[chave] = resultado["end"]
    return _enderecos[chave]


def escolher(drones, usb_em_uso=None, log=print):
    """drones: nome → URI de rádio do config.toml. Devolve nome → URI a usar (usb://0 para o drone que está no cabo).
    usb_em_uso: o nome do drone já conectado pelo cabo (o cabo não pode ser lido de novo enquanto está aberto)."""
    uris = dict(drones)
    if usb_em_uso is not None:
        uris[usb_em_uso] = USB
        return uris
    end = endereco_usb(log)
    if end is None:
        return uris
    nome = next((n for n, u in drones.items() if endereco(u) == end), None)
    if nome is None:
        log(f"cabo USB: drone de endereço {end:010X} não está no config.toml; segue sem ele")
        return uris
    uris[nome] = USB
    return uris
