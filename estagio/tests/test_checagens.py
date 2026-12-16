from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from estagio import checagens


class TesteHelices(TestCase):
    def test_teste_manual_aprovado_e_reaproveitado_sem_pular_bateria(self):
        bloco = Mock()
        callbacks = []
        bloco.data_received_cb.add_callback.side_effect = callbacks.append
        drone = SimpleNamespace(
            cf=Mock(), log=Mock(), tem_teste_helices=True, helices_testadas=False,
            supervisor_travado=False, em_emergencia=False, conexao_perdida=False,
            posicao=(0, 0, 0), atitude=(0, 0, 0),
        )

        def amostra(contagem, pwm):
            dados = {"health.motorTestCount": contagem, "health.motorPass": 0b1111}
            dados.update({f"motor.m{i}": pwm for i in range(1, 5)})
            callbacks[-1](0, dados, bloco)

        bloco.start.side_effect = lambda: amostra(0, 0)
        drone.cf.param.set_value.side_effect = lambda *_: amostra(1, 1000)
        with patch("cflib.crazyflie.log.LogConfig", return_value=bloco), patch.object(checagens, "_existe", return_value=False):
            self.assertEqual(checagens.helices(drone)[1], [])
            self.assertTrue(drone.helices_testadas)

            bateria = Mock(return_value=("ok", []))
            log = Mock()
            with patch.object(checagens, "bateria_sob_carga", bateria), patch.object(
                checagens, "CHECAGENS", [("Hélices", checagens.helices), ("Bateria sob carga", bateria)]
            ):
                self.assertEqual(checagens.pre_voo(drone, log=log, reaproveitar_helices=True), [])
            drone.cf.param.set_value.assert_called_once_with("health.startPropTest", "1")
            bateria.assert_called_once_with(drone, True)
            self.assertIn("teste já concluído", log.call_args_list[0].args[0])

            drone.cf.param.set_value.side_effect = lambda *_: amostra(1, 0)
            self.assertTrue(checagens.helices(drone)[1])
            self.assertFalse(drone.helices_testadas)


class TestePreVoo(TestCase):
    def test_simulador_prepara_pose_sem_aceite_do_mapa_ou_testes_fisicos(self):
        drone = SimpleNamespace(
            simulado=True, configurar=Mock(), reiniciar_estimador=Mock(return_value=True),
            posicao=(0.1, 0.2, 0), atitude=(0, 0, 0), tem_lighthouse=True,
        )
        with patch.object(checagens.mapa, "conferencia_pendente", side_effect=AssertionError):
            self.assertEqual(checagens.pre_voo(drone, log=Mock()), [])
        drone.configurar.assert_called_once()
        drone.reiniciar_estimador.assert_called_once()

    def test_desativar_diagnosticos_reais_preserva_bloqueio_do_usb(self):
        drone = SimpleNamespace(
            simulado=False, configurar=Mock(), no_usb=True, bateria=2.9,
            posicao=(0, 0, 0), atitude=(0, 0, 0),
        )
        log = Mock()
        problemas = checagens.pre_voo(drone, log=log, pular_checagens=set(checagens.OPCOES.values()))
        self.assertEqual(problemas, ["cabo USB conectado: desconecte antes de voar"])
        self.assertTrue(any("[PULADA] Aceite do mapa" in c.args[0] for c in log.call_args_list))
        drone.configurar.assert_called_once()
