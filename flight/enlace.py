"""Enlace de cada drone real: o cabo USB quando ele está num cabo, senão o Crazyradio.

O config.toml dá o endereço de rádio de cada drone (radio://0/80/2M/E7E7E7E702). Cada Crazyflie num cabo USB é um
usb://N do cflib (N na ordem em que o sistema os lista); para saber qual drone é cada um, a ponte lê o endereço de
rádio gravado na EEPROM dele e o procura no config.toml. Vários drones podem estar em cabos ao mesmo tempo; os outros
seguem pelo rádio. No cabo o drone carrega: a tensão lida é a de carga, e o pré-voo recusa voar (checagens.bateria).
"""
import re
import threading
import time

_radio_por_serial = {}   # serial USB do drone → endereço de rádio da EEPROM; o serial não muda ao religar o cabo
_falhas = {}             # serial → instante da última leitura que falhou (tenta de novo após ESPERA_FALHA)
ESPERA_FALHA = 15.0      # s
PRAZO_FECHAR_USB = 3.0   # s
_identificacoes_pendentes = {}  # serial → threads da tentativa anterior ainda liberando o cabo


def no_cabo(uri):
    return (uri or "").startswith("usb://")


def endereco(uri):
    """radio://0/80/2M/E7E7E7E702 → 0xE7E7E7E702; None se a URI não tem endereço."""
    m = re.search(r"/([0-9A-Fa-f]{10})$", uri or "")
    return int(m.group(1), 16) if m else None


_radios_por_porta = {}   # (barramento, endereço USB) → serial do Crazyradio; evita GET_DESCRIPTOR em dongle aberto


def limpar_cache_radios():
    """Esvazia o cache de seriais dos Crazyradios por porta USB (usado em testes)."""
    _radios_por_porta.clear()


def invalidar_radio_porta(dev):
    """Remove só a porta USB de `dev` do cache (ex.: após falha USB ou reset daquele dongle)."""
    bus = getattr(dev, "bus", None)
    addr = getattr(dev, "address", None)
    if bus is not None and addr is not None:
        _radios_por_porta.pop((bus, addr), None)


def radio_devid(uri):
    """radio://1/80/2M/E7E7E7E703 → 1; None se a URI não é de Crazyradio."""
    m = re.match(r"^radio://(\d+)(?:/|$)", uri or "")
    return int(m.group(1)) if m else None


def diagnostico_radios():
    """Inspeciona cada Crazyradio no USB individualmente para que uma falha no dongle 0 não esconda o dongle 1.

    Cacheia (bus, address) → serial (como cabos()) para não reabrir nem enviar GET_DESCRIPTOR a cada 1 s a um
    Crazyradio já em uso pelo cflib; remove do cache portas que sumirem do USB e libera o handle pyusb em finally.

    Devolve dict com:
      - radios: [{"id": int, "serial": str | None, "ok": bool, "erro": str | None}, ...]
      - disponiveis: [serial, ...] dos dongles que responderam
      - falhos: [item, ...] dos dongles listados no USB cujo serial falhou
      - erro: erro global ao consultar o USB, ou None
    """
    try:
        from cflib.drivers import crazyradio
    except Exception as e:
        return {"radios": [], "disponiveis": [], "falhos": [], "erro": str(e) or type(e).__name__}

    devs = None
    erro_global = None
    find_devices = getattr(crazyradio, "_find_devices", None)
    if callable(find_devices):
        try:
            devs = list(find_devices() or [])
        except Exception as e:
            erro_global = str(e) or type(e).__name__

    if devs is None:
        # Fallback caso _find_devices não exista ou falhe: tenta get_serials()
        try:
            serials = list(crazyradio.get_serials() or [])
        except Exception as e:
            return {"radios": [], "disponiveis": [], "falhos": [],
                    "erro": erro_global or str(e) or type(e).__name__}
        radios = [{"id": i, "serial": str(s), "ok": True, "erro": None} for i, s in enumerate(serials)]
        return {"radios": radios, "disponiveis": [r["serial"] for r in radios], "falhos": [], "erro": None}

    portas_vistas = set()
    radios = []
    for idx, dev in enumerate(devs):
        bus = getattr(dev, "bus", None)
        addr = getattr(dev, "address", None)
        porta = (bus, addr) if bus is not None and addr is not None else None
        if porta is not None:
            portas_vistas.add(porta)
            if porta in _radios_por_porta:
                radios.append({"id": idx, "serial": _radios_por_porta[porta], "ok": True, "erro": None})
                continue
        try:
            serial = dev.serial_number
            if serial is None or not str(serial).strip():
                raise ValueError("serial USB vazio")
            serial_str = str(serial)
            if porta is not None:
                _radios_por_porta[porta] = serial_str
            radios.append({"id": idx, "serial": serial_str, "ok": True, "erro": None})
        except Exception as e:
            radios.append({"id": idx, "serial": None, "ok": False, "erro": str(e) or type(e).__name__})
        finally:
            try:
                import usb.util
                usb.util.dispose_resources(dev)
            except Exception:
                pass
    for porta in set(_radios_por_porta) - portas_vistas:   # dongle desconectado do USB
        del _radios_por_porta[porta]
    del devs
    return {
        "radios": radios,
        "disponiveis": [r["serial"] for r in radios if r["ok"]],
        "falhos": [r for r in radios if not r["ok"]],
        "erro": None,
    }


def radios_disponiveis():
    """Lista os seriais dos Crazyradios que responderam no USB."""
    return diagnostico_radios()["disponiveis"]


def radio_presente(devid=None):
    """True se há Crazyradio respondendo (qualquer um, ou especificamente o índice `devid`)."""
    diag = diagnostico_radios()
    if devid is None:
        return bool(diag["disponiveis"])
    return any(r["id"] == devid and r["ok"] for r in diag["radios"])


def descrever_falha_radio(devid=None, diag=None):
    """Mensagem diagnóstica quando o Crazyradio pedido falta ou falhou no USB; None se está disponível."""
    diag = diagnostico_radios() if diag is None else diag
    radios = diag.get("radios", [])
    if devid is not None:
        alvo = next((r for r in radios if r["id"] == devid), None)
        if alvo is not None:
            if alvo["ok"]:
                return None
            return f"sem Crazyradio {devid}: falhou no USB ({alvo['erro']}); reconecte o dongle {devid}"
        if radios:
            resumo = ", ".join(
                f"{r['id']} ({r['serial']})" if r["ok"] else f"{r['id']} (erro: {r['erro']})"
                for r in radios
            )
            return f"sem Crazyradio {devid}: ausente (encontrados: {resumo}); conecte o Crazyradio {devid}"
    if diag.get("disponiveis"):
        return None
    if diag.get("falhos"):
        detalhes = "; ".join(f"Crazyradio {r['id']}: {r['erro']}" for r in diag["falhos"])
        return f"sem Crazyradio disponível ({detalhes}): reconecte o dongle USB"
    return "sem Crazyradio e o drone não está no cabo USB: conecte um dos dois"


_por_porta = {}          # (barramento, endereço USB) → serial, ou None se não é da Bitcraze; muda ao religar o cabo


def cabos():
    """[(usb://N, serial)] dos Crazyflies nos cabos, na ordem do cflib (o N de usb://N; muda quando um cabo sai ou
    entra, o serial não). Ler o serial abre o dispositivo, e um dispositivo aberto atrapalha a ligação que outro
    abre ao mesmo tempo: por isso cada cabo é lido uma vez só, quando aparece; depois basta a porta."""
    try:
        from cflib.drivers import cfusb
        devs = list(cfusb.usb.core.find(idVendor=cfusb.USB_VID, idProduct=cfusb.USB_PID, find_all=True,
                                        backend=cfusb.libusb_package.get_libusb1_backend()) or [])
    except Exception:
        return []
    portas, res = set(), []
    for dev in devs:
        porta = (dev.bus, dev.address)
        portas.add(porta)
        if porta not in _por_porta:
            try:
                _por_porta[porta] = dev.serial_number if dev.manufacturer == "Bitcraze AB" else None
            except Exception:
                continue                                   # ocupado agora: tenta na próxima vez
        if _por_porta[porta] is not None:                  # o cflib conta só os da Bitcraze (cfusb._find_devices)
            res.append((f"usb://{len(res)}", _por_porta[porta]))
    for porta in set(_por_porta) - portas:                 # cabo tirado
        del _por_porta[porta]
    del devs
    return res


def _ler_endereco(uri, espera=5.0, aberto=None):
    """Endereço de rádio da EEPROM do drone em uri (usb://N), por uma conexão curta. None se ele não responder.
    aberto (dict): recebe o Crazyflie em "cf", para quem espera poder fechar a ligação se ela travar."""
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.mem import MemoryElement
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    from . import config
    cflib.crtp.init_drivers()
    cf = Crazyflie(rw_cache=str(config.REGISTROS / "cflib_cache"))
    if aberto is not None:
        aberto["cf"] = cf
    with SyncCrazyflie(uri, cf=cf) as scf:
        mems = scf.cf.mem.get_mems(MemoryElement.TYPE_I2C)
        if not mems:
            return None
        lido = threading.Event()
        mems[0].update(lambda _m: lido.set())
        lido.wait(espera)
        return mems[0].elements.get("radio_address")


def _ler_com_prazo(uri, serial, log, prazo=10.0):
    """Uma falha é avisada uma vez por drone e só tentada de novo após ESPERA_FALHA (ex.: outro programa, como
    outro painel ou o cfclient, está com o cabo aberto)."""
    if time.time() - _falhas.get(serial, -ESPERA_FALHA) < ESPERA_FALHA:
        return None
    if any(t.is_alive() for t in _identificacoes_pendentes.get(serial, ())):
        return None
    _identificacoes_pendentes.pop(serial, None)
    resultado, aberto = {}, {}

    def ler():
        try:
            resultado["end"] = _ler_endereco(uri, aberto=aberto)
        except Exception as e:
            resultado.setdefault("erro", e)          # o prazo já explicou, se foi ele que fechou
    t = threading.Thread(target=ler, name=f"enlace {uri}", daemon=True)
    t.start()
    t.join(prazo)
    venceu = t.is_alive()
    if venceu:
        # a ligação travou (o drone não respondeu no cabo): fecha à força, senão ela segura o cabo e toda tentativa
        # seguinte, e a do Conectar, falha com "Access denied"
        resultado.setdefault("erro", f"sem resposta em {prazo:.0f} s; se repetir, tire e ponha o cabo")
        def fechar():
            try:
                if "cf" in aberto:
                    aberto["cf"].close_link()
            except Exception:
                pass

        fechar_usb = threading.Thread(target=fechar, name=f"fechar identificação {uri}", daemon=True)
        fechar_usb.start()
        fechar_usb.join(PRAZO_FECHAR_USB)
        _identificacoes_pendentes[serial] = (t, fechar_usb)
    if venceu or resultado.get("end") is None:
        if serial not in _falhas:
            erro = str(resultado.get("erro", "sem resposta"))
            if "Access denied" in erro or "Errno 13" in erro or "Crazyflie disconnected" in erro:
                erro = "o cabo está aberto por outro programa (outro painel, o cfclient?)"
            log(f"{uri}: não deu para saber qual drone está no cabo: {erro}; tento de novo a cada "
                f"{ESPERA_FALHA:.0f} s")
        _falhas[serial] = time.time()
        return None
    _falhas.pop(serial, None)
    return resultado.get("end")


def sem_identificar():
    """[usb://N] dos Crazyflies nos cabos que não responderam à identificação (ver _ler_com_prazo)."""
    return [uri for uri, serial in cabos() if serial in _falhas and serial not in _radio_por_serial]


def escolher(drones, abertos=(), log=print):
    """drones: nome → URI de rádio do config.toml; abertos: seriais com ligação aberta (não são lidos de novo).
    Devolve nome → (URI, serial): (usb://N, serial) para cada drone que está num cabo, (rádio, None) para os outros.
    Um drone é lido uma vez só (uma conexão curta à EEPROM); depois o serial basta, mesmo trocando de porta."""
    res = {n: (u, None) for n, u in drones.items()}
    for uri, serial in cabos():
        if serial is None:
            continue
        if serial not in _radio_por_serial and serial not in abertos:
            end = _ler_com_prazo(uri, serial, log)
            if end is None:
                continue
            _radio_por_serial[serial] = end
        end = _radio_por_serial.get(serial)
        if end is None:
            continue
        nome = next((n for n, u in drones.items() if endereco(u) == end), None)
        if nome is None:
            log(f"{uri}: drone de endereço {end:010X} não está no config.toml; segue sem ele")
        else:
            res[nome] = (uri, serial)
    return res
