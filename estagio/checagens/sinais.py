"""Teste à mão: a pessoa move o drone (motores desligados) e o programa confere o sinal de cada eixo e
do comando do LQR. Pega eixo trocado, sinal trocado e mapa espelhado antes do primeiro voo."""
import time

import numpy as np

from simulador.modelo import G

from ..controle import ControladorHover

PRAZO = 15.0      # s para a pessoa fazer cada movimento


def _esperar_movimento(chegou, mostrar, prazo=PRAZO):
    inicio = time.time()
    while time.time() - inicio < prazo:
        if chegou():
            print()
            return True
        print("\r      " + mostrar(), end="", flush=True)
        time.sleep(0.1)
    print()
    return False


def testar(drone, log=print):
    """Lista de problemas (vazia = todos os sinais conferem)."""
    inicial = drone.estado()
    p0, psi0 = inicial.posicao.copy(), inicial.psi
    controlador = ControladorHover(alvo=p0, psi_alvo=psi0)

    def comando():
        controlador.malha.integrador_z = 0.0
        e = drone.estado()
        e.velocidade = 0 * e.velocidade
        return controlador.comando_bruto(e)

    def deslocamento():
        """(frente, esquerda, cima) no referencial inicial do drone."""
        dx, dy, dz = drone.estado().posicao - p0
        return np.cos(psi0) * dx + np.sin(psi0) * dy, -np.sin(psi0) * dx + np.cos(psi0) * dy, dz

    def leitura():
        e = drone.estado()
        phi_c, theta_c, u1 = comando()
        return (f"pos ({e.posicao[0]:+.2f}, {e.posicao[1]:+.2f}, {e.posicao[2]:+.2f})  φ {np.degrees(e.phi):+5.1f}°  "
                f"θ {np.degrees(e.theta):+5.1f}°  ψ {np.degrees(e.psi):+6.1f}°  |  LQR pede φ {np.degrees(phi_c):+5.1f}°  "
                f"θ {np.degrees(theta_c):+5.1f}°  u1 {u1:5.2f}   ")

    um_grau = np.radians(1)
    passos = [   # (instrução, movimento feito?, LQR com o sinal certo? ou None, o que se espera)
        ("Levante o drone uns 20 cm, sem girar",
         lambda: deslocamento()[2] > 0.15, lambda: comando()[2] < G - 0.5,
         "z aumenta e o LQR pede MENOS empuxo (u1 < 9,81)"),
        ("Ainda no ar, abaixe o NARIZ uns 20°",
         lambda: drone.estado().theta > np.radians(15), None,
         "θ fica POSITIVO"),
        ("Nivele e abaixe o lado DIREITO uns 20°",
         lambda: drone.estado().phi > np.radians(15), None,
         "φ fica POSITIVO"),
        ("Nivelado, leve o drone 20 cm para a FRENTE (para onde o nariz aponta)",
         lambda: deslocamento()[0] > 0.15, lambda: comando()[1] < -um_grau,
         "o LQR pede θ NEGATIVO (levantar o nariz para voltar)"),
        ("Volte e leve o drone 20 cm para a ESQUERDA",
         lambda: deslocamento()[1] > 0.15, lambda: comando()[0] > um_grau,
         "o LQR pede φ POSITIVO (abaixar a direita para voltar)"),
    ]
    problemas = []
    for instrucao, chegou, lqr_certo, esperado in passos:
        log(f"\n   >>> {instrucao}.\n       Esperado: {esperado}.")
        if not _esperar_movimento(chegou, leitura):
            log(f"   FALHOU: movimento não detectado em {PRAZO:.0f} s (eixo ou sinal trocado?). {leitura()}")
            problemas.append(f"sinal não confirmado: {instrucao}")
            continue
        time.sleep(0.3)
        if lqr_certo is not None and not lqr_certo():
            log(f"   FALHOU: o LQR pede o sinal errado. {leitura()}")
            problemas.append(f"comando do LQR com sinal errado: {instrucao}")
        else:
            log("   ok")
    log(f"\n   Guinada inicial: ψ = {np.degrees(psi0):+.1f}°. O LQR compensa qualquer ψ, mas no 1º voo "
        "deixe o nariz para +x da geometria (ψ ≈ 0).")
    return problemas
