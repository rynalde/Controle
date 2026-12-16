"""Contorna a espera sem prazo no rádio compartilhado do cflib 0.1.34."""

import logging
from queue import Empty
from threading import Event, Lock
from time import monotonic, time

from cflib.crtp import radiodriver
from cflib.drivers.crazyradio import _radio_ack

_LOG = logging.getLogger(__name__)
PRAZO_RESPOSTA = 10.0  # s; inclui as transferências USB pendentes dos outros drones
_FALHAS = []             # (quando, devid, erro) das falhas USB do worker; some com o processo
_FALHAS_TRAVA = Lock()


def registrar_falha(devid, erro):
    """Guarda a falha USB de um Crazyradio para a ponte perceber o crash mesmo depois do pouso."""
    with _FALHAS_TRAVA:
        _FALHAS.append((time(), devid, str(erro)))


def falhas_desde(instante):
    """[(quando, devid, erro)] das falhas USB registradas depois de instante."""
    with _FALHAS_TRAVA:
        return [f for f in _FALHAS if f[0] > instante]


def limpar_falhas():
    """Só para os testes: esvazia o registro de falhas do processo."""
    with _FALHAS_TRAVA:
        _FALHAS.clear()


def resetar_usb(radio_obj, devid=None):
    """Tenta um reset USB (libusb) no dispositivo do Crazyradio; best-effort, nunca propaga erro."""
    if radio_obj is None:
        return False
    dev = getattr(radio_obj, "dev", None)
    if dev is None:
        dev = getattr(radio_obj, "handle", None)
    reset = getattr(dev, "reset", None)
    if not callable(reset):
        return False
    rotulo = devid if devid is not None else getattr(radio_obj, "devid", "?")
    try:
        from . import enlace
        enlace.invalidar_radio_porta(dev)
    except Exception:
        pass
    try:
        reset()
        _LOG.info("Reset USB executado no Crazyradio %s", rotulo)
        return True
    except Exception as e:
        _LOG.warning("Reset USB falhou no Crazyradio %s: %s", rotulo, e)
        return False


def resetar_dongle_usb(devid):
    """Tenta um reset USB no Crazyradio `devid` via libusb; devolve (ok, detalhe)."""
    try:
        from cflib.drivers.crazyradio import _find_devices
        devs = list(_find_devices() or [])
    except Exception as e:
        return False, f"não foi possível listar Crazyradios no USB: {e}"
    if devid < 0 or devid >= len(devs):
        return False, f"Crazyradio {devid} não encontrado no USB ({len(devs)} encontrado(s))"
    dev = devs[devid]
    try:
        from . import enlace
        enlace.invalidar_radio_porta(dev)
    except Exception:
        pass
    try:
        reset = getattr(dev, "reset", None)
        if not callable(reset):
            return False, f"Crazyradio {devid} sem suporte a reset USB"
        reset()
        _LOG.info("Reset USB executado no Crazyradio %s", devid)
        return True, f"Crazyradio {devid} reiniciado no USB"
    except Exception as e:
        _LOG.warning("Reset USB falhou no Crazyradio %s: %s", devid, e)
        return False, f"reset USB do Crazyradio {devid} falhou: {e}"
    finally:
        try:
            import usb.util
            usb.util.dispose_resources(dev)
        except Exception:
            pass


class _SemResposta(TimeoutError):
    pass


class _Respostas:
    def __init__(self, fila, falha_radio):
        self._fila = fila
        self._falha_radio = falha_radio
        self.expirou = False

    def get(self):
        limite = monotonic() + PRAZO_RESPOSTA
        while not self.expirou and not self._falha_radio.is_set():
            restante = limite - monotonic()
            if restante <= 0:
                # Um ACK atrasado desta fila nunca pode responder ao próximo pacote.
                self.expirou = True
                _LOG.warning("Crazyradio não respondeu em %.0f s", PRAZO_RESPOSTA)
                break
            try:
                return self._fila.get(timeout=min(restante, 0.1))
            except Empty:
                continue
        raise _SemResposta("fila de respostas do Crazyradio indisponível")


class _Instancia:
    def __init__(self, instancia, falha_radio):
        self._instancia = instancia
        self._falha_radio = falha_radio
        self._respostas = _Respostas(instancia._rsp_queue, falha_radio)
        instancia._rsp_queue = self._respostas

    def __getattr__(self, nome):
        return getattr(self._instancia, nome)

    def send_packet(self, dados):
        # O cflib conta ACKs negativos e fecha o enlace. Ignora None e tenta
        # indefinidamente, inclusive se toda transferência USB estiver falhando.
        if not self._respostas.expirou and not self._falha_radio.is_set():
            try:
                resposta = self._instancia.send_packet(dados)
                if resposta is not None:
                    return resposta
            except _SemResposta:
                pass
        return _radio_ack()


class _RadioCompartilhado(radiodriver._SharedRadio):
    def __init__(self, devid):
        self._falhou = Event()
        super().__init__(devid)

    def open_instance(self):
        if self._falhou.is_set():
            raise OSError("o Crazyradio está fechando após uma falha USB; tente conectar novamente")
        return _Instancia(super().open_instance(), self._falhou)

    def run(self):
        try:
            super().run()
        except Exception as e:
            self._falhou.set()
            registrar_falha(self._devid, e)
            _LOG.exception("Falha na comunicação com o Crazyradio %s", self._devid)
            try:
                if self._radio is not None:
                    # Tenta destravar só este dongle antes de fechar o handle; nunca toca outros dongles.
                    resetar_usb(self._radio, self._devid)
                    self._radio.close()
            except Exception:
                _LOG.exception("Falha ao liberar o Crazyradio %s", self._devid)
            finally:
                self._radio = None
                try:
                    radiodriver.RadioManager.remove(self._devid)
                except IndexError:
                    pass


def instalar():
    """Mantém o driver CRTP e troca o worker que o cflib cria para cada dongle."""
    radiodriver._SharedRadio = _RadioCompartilhado
