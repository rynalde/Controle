"""Testes da Fase B. Rodar da raiz do repositório: uv run python -m unittest discover -s MEIA/tests -t ."""
import unittest

from MEIA.experimento import ATRIBUICAO_INICIAL, CAP_INICIAL, FUNCOES, Gatilho, Histerese, correr
from MEIA.metodos import METODOS, Drone, ca_cbaa, cbaa, hungaro
from MEIA.modelo import G, Capacidade, Funcao, Pesos, q_hat, q_req_trajetoria
from MEIA.negociacao import Agente, negociar, pontuacao_ca

P = Pesos()
POS = {f.nome: f.posicao for f in FUNCOES}
ESPERADA = {"A1": "F3", "A2": "F2", "A3": "F1"}


def drones(a1: float) -> list[Drone]:
    cap = dict(CAP_INICIAL, A1=a1)
    return [Drone(i, POS[ATRIBUICAO_INICIAL[i]], Capacidade(cap[i], cap[i])) for i in sorted(cap)]


class Modelo(unittest.TestCase):
    def test_q_req_hover_e_g(self):
        self.assertAlmostEqual(q_req_trajetoria([0, 0], [0, 0], [0, 0]), G)

    def test_q_req_inclui_lateral(self):
        self.assertAlmostEqual(q_req_trajetoria([3.0], [0], [-G + 4.0]), 5.0)

    def test_q_hat(self):
        self.assertAlmostEqual(q_hat(60000, 30000), 2 * G)

    def test_conservadora(self):
        self.assertAlmostEqual(Capacidade(12, 11.5, 0.5).conservadora, 11.0)


class Realocacao(unittest.TestCase):
    def test_nominal_mantem(self):
        self.assertEqual(ca_cbaa(drones(13.5), FUNCOES, ATRIBUICAO_INICIAL, P)[0], ATRIBUICAO_INICIAL)

    def test_degradacao_ca_cbaa_encontra_viavel(self):
        atrib, info = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P)
        self.assertEqual(atrib, ESPERADA)
        self.assertEqual(info["resultado"].estado, "completa")

    def test_conflito_precisa_de_mais_de_uma_ronda(self):
        # A1 e A3 licitam F3 na 1ª ronda; A3 perde e só depois vai para F1
        r = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P)[1]["resultado"]
        self.assertGreater(r.rondas, 1)

    def test_hungaro_concorda(self):
        self.assertEqual(hungaro(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P)[0], ESPERADA)

    def test_cbaa_convencional_ignora_capacidade(self):
        self.assertEqual(cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P)[0], ATRIBUICAO_INICIAL)

    def test_todos_os_metodos_tem_a_mesma_interface(self):
        for nome, m in METODOS.items():
            atrib, _ = m(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P)
            self.assertEqual(set(atrib), set(CAP_INICIAL), nome)


class SemViavel(unittest.TestCase):
    def test_critica_sinaliza_incompleta(self):
        atrib, info = ca_cbaa(drones(9.0), FUNCOES, ATRIBUICAO_INICIAL, P)
        self.assertEqual(info["resultado"].estado, "incompleta")
        self.assertIsNone(atrib["A1"])
        self.assertEqual(sum(j is not None for j in atrib.values()), 2)

    def test_hungaro_tambem_nao_completa(self):
        atrib = hungaro(drones(9.0), FUNCOES, ATRIBUICAO_INICIAL, P)[0]
        self.assertIsNone(atrib["A1"])


class Empate(unittest.TestCase):
    def test_desempate_deterministico_pela_ordem(self):
        funcoes = [Funcao("X", 10.0, (1, 0, 0)), Funcao("Y", 10.0, (2, 0, 0))]
        for _ in range(3):
            ags = [Agente(i, k, (0, 0, 0), Capacidade(13.5, 13.5)) for k, i in enumerate(["B1", "B2"])]
            r = negociar(ags, funcoes, pontuacao_ca, P)
            self.assertEqual(r.atribuicao, {"B1": "X", "B2": "Y"})


class Comunicacao(unittest.TestCase):
    def test_linha_sem_perda_converge(self):
        linha = {"A1": ["A2"], "A2": ["A1", "A3"], "A3": ["A2"]}
        atrib, info = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P, vizinhos=linha)
        self.assertEqual(atrib, ESPERADA)

    def test_perda_total_cai_no_estado_seguro(self):
        atrib, info = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P, perda=1.0)
        self.assertEqual(info["resultado"].estado, "sem consenso")
        # ninguém troca; o A1, inadmissível em F1, sai da missão
        self.assertEqual(atrib, {"A1": None, "A2": "F2", "A3": "F3"})

    def test_perda_parcial_reprodutivel_pela_semente(self):
        a = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P, perda=0.3, semente=7)
        b = ca_cbaa(drones(10.5), FUNCOES, ATRIBUICAO_INICIAL, P, perda=0.3, semente=7)
        self.assertEqual(a[0], b[0])
        self.assertEqual(a[1]["resultado"].mensagens, b[1]["resultado"].mensagens)


class HistereseTeste(unittest.TestCase):
    caps0 = {"A1": 13.5}

    def test_sem_mudanca_nao_dispara(self):
        g = Gatilho(P, Histerese(), self.caps0)
        self.assertIsNone(g(0.0, {"A1": 0.1}, self.caps0))

    def test_inviabilidade_passa_por_cima(self):
        g = Gatilho(P, Histerese(intervalo_min=100), self.caps0)
        self.assertEqual(g(0.0, {"A1": 0.1}, {"A1": 12.1}), "inviabilidade")

    def test_oscilacao_pequena_dispara_uma_vez(self):
        g = Gatilho(P, Histerese(), self.caps0)
        disparos = [g(k * 0.1, {"A1": 0.45 if k % 2 else 0.55}, {"A1": 12.45 if k % 2 else 12.55})
                    for k in range(40)]
        self.assertEqual(sum(d is not None for d in disparos), 1)

    def test_sem_histerese_dispara_a_cada_mudanca(self):
        g = Gatilho(P, None, self.caps0)
        disparos = [g(k * 0.1, {"A1": 0.45 if k % 2 else 0.55}, {"A1": 12.45 if k % 2 else 12.55})
                    for k in range(40)]
        self.assertEqual(sum(d is not None for d in disparos), 40)

    def test_rearma_depois_de_recuperar(self):
        g = Gatilho(P, Histerese(), self.caps0)
        self.assertEqual(g(0.0, {"A1": 0.4}, {"A1": 12.4}), "margem baixa")
        self.assertIsNone(g(2.0, {"A1": 0.4}, {"A1": 12.41}))      # desarmado
        g(3.0, {"A1": 1.0}, {"A1": 13.0})                          # recuperou (> 0,8): rearma
        self.assertEqual(g(5.0, {"A1": 0.35}, {"A1": 12.35}), "margem baixa")


class Experiencia(unittest.TestCase):
    def test_tres_comportamentos(self):
        leve = correr("leve", "ca_cbaa")
        self.assertEqual((leve["renegociacoes"], leve["R"]), (0, 1.0))
        sig = correr("significativa", "ca_cbaa")
        self.assertEqual(sig["atribuicao_final"], ESPERADA)
        self.assertEqual(sig["R"], 1.0)
        crit = correr("critica", "ca_cbaa")
        self.assertEqual(len(crit["nao_atribuidas_final"]), 1)
        self.assertLess(crit["R"], 1.0)

    def test_rigida_perde_funcao(self):
        self.assertLess(correr("significativa", "rigida")["R"], 1.0)


if __name__ == "__main__":
    unittest.main()
