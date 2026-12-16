from queue import Queue
from threading import Event
from unittest import TestCase
from unittest.mock import Mock, patch

from cflib.crtp import radiodriver
from cflib.drivers.crazyradio import _radio_ack

from estagio import radio


class RadioTest(TestCase):
    def setUp(self):
        radio.limpar_falhas()

    def tearDown(self):
        radio.limpar_falhas()

    def test_transferencia_usb_sem_resposta_conta_como_pacote_perdido(self):
        instancia = Mock(_rsp_queue=Queue())
        instancia.send_packet.return_value = None
        enlace = radio._Instancia(instancia, Event())

        self.assertFalse(enlace.send_packet(b"\xff").ack)

    def test_worker_libera_enlace_e_aceita_reconexao_apos_falha_usb(self):
        falho, novo = Mock(version=0.53), Mock(version=0.53)
        falho.set_address.side_effect = OSError("falha USB")
        ack = _radio_ack()
        ack.ack = True
        novo.send_packet.side_effect = [ack, OSError("fim do teste")]
        with (
            patch.object(radiodriver, "_SharedRadio", radio._RadioCompartilhado),
            patch.object(radiodriver, "Crazyradio", side_effect=[falho, novo]),
            patch.object(radiodriver.RadioManager, "_radios", []),
            self.assertLogs("estagio.radio", "ERROR"),
        ):
            enlace = radiodriver.RadioManager.open(0)
            anterior = radiodriver.RadioManager._radios[0]
            self.assertFalse(enlace.send_packet(b"\xff").ack)
            anterior.join(timeout=1)
            self.assertFalse(anterior.is_alive())
            falho.send_packet.assert_not_called()
            falho.close.assert_called_once()
            falhas = radio.falhas_desde(0)
            self.assertEqual(len(falhas), 1)
            self.assertEqual(falhas[0][1], 0)
            self.assertIn("falha USB", falhas[0][2])
            self.assertFalse(enlace.send_packet(b"\xff").ack)

            enlace = radiodriver.RadioManager.open(0)
            atual = radiodriver.RadioManager._radios[0]
            self.assertIs(enlace.send_packet(b"\xff"), ack)
            self.assertFalse(enlace.send_packet(b"\xff").ack)
            atual.join(timeout=1)
            self.assertFalse(atual.is_alive())

    def test_resposta_atrasada_nao_e_reutilizada(self):
        fila = Queue()
        instancia = Mock(_rsp_queue=fila)
        instancia.send_packet.side_effect = lambda _dados: instancia._rsp_queue.get()
        enlace = radio._Instancia(instancia, Event())

        with patch.object(radio, "PRAZO_RESPOSTA", 0.01), self.assertLogs("estagio.radio", "WARNING"):
            self.assertFalse(enlace.send_packet(b"\xff").ack)

        ack = _radio_ack()
        ack.ack = True
        fila.put_nowait(ack)
        self.assertFalse(enlace.send_packet(b"\xff").ack)
        instancia.send_packet.assert_called_once()

    def test_worker_tenta_reset_usb_antes_de_fechar_e_tolera_erro_no_reset(self):
        ordem = []
        dev = Mock()
        dev.reset.side_effect = lambda: (ordem.append("reset"), (_ for _ in ()).throw(OSError("reset falhou")))
        falho = Mock(version=0.53, dev=dev)
        falho.set_address.side_effect = OSError("[Errno 5] Input/Output Error")
        falho.close.side_effect = lambda: ordem.append("close")

        with (
            patch.object(radiodriver, "_SharedRadio", radio._RadioCompartilhado),
            patch.object(radiodriver, "Crazyradio", return_value=falho),
            patch.object(radiodriver.RadioManager, "_radios", []),
            self.assertLogs("estagio.radio", "WARNING"),
        ):
            enlace = radiodriver.RadioManager.open(0)
            worker = radiodriver.RadioManager._radios[0]
            self.assertFalse(enlace.send_packet(b"\xff").ack)
            worker.join(timeout=1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(ordem, ["reset", "close"])
            self.assertIsNone(worker._radio)
            self.assertIsNone(radiodriver.RadioManager._radios[0])

    def test_resetar_usb_e_resetar_dongle_usb_tratam_ausencia_e_erros(self):
        self.assertFalse(radio.resetar_usb(None))
        self.assertFalse(radio.resetar_usb(object()))

        dev_ok = Mock()
        with patch("cflib.drivers.crazyradio._find_devices", return_value=[dev_ok]):
            ok, msg = radio.resetar_dongle_usb(0)
            self.assertTrue(ok)
            self.assertIn("Crazyradio 0", msg)
            dev_ok.reset.assert_called_once()

            ok_ausente, msg_ausente = radio.resetar_dongle_usb(1)
            self.assertFalse(ok_ausente)
            self.assertIn("Crazyradio 1", msg_ausente)

        dev_err = Mock()
        dev_err.reset.side_effect = OSError("busy")
        with patch("cflib.drivers.crazyradio._find_devices", return_value=[dev_err]), \
                self.assertLogs("estagio.radio", "WARNING"):
            ok, msg = radio.resetar_dongle_usb(0)
            self.assertFalse(ok)
            self.assertIn("busy", msg)
