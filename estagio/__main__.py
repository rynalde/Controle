"""Voo do Crazyflie pelo rádio, com Lighthouse. Leia estagio/README.md.

Sessão no drone real, nesta ordem:
    uv run python -m estagio geometria    geometria nova das estações (só quando o mapa falhar ou as estações mudarem)
    uv run python -m estagio conferir     o mapa em pontos medidos com trena
    uv run python -m estagio verificar    pré-voo, motores desligados
    uv run python -m estagio voar         pré-voo, decolagem, hover pelo firmware, pouso

No CrazySim, com as estações Lighthouse simuladas (simulador/lighthouse_sala.yaml): os mesmos comandos com --sim.
O simulador põe o drone em cada ponto; a "flash" do drone simulado guarda o mapa entre execuções.
O mapa e os registros do simulador ficam em out/voo_sim/, à parte do mapa_sala.yaml do laboratório.
"""
import argparse
from contextlib import contextmanager, nullcontext

from . import config
from .config import C


@contextmanager
def crazysim(apagar_flash):
    from simulador.crazysim import URI_BASE, Simulador, instalado
    if not instalado():
        raise SystemExit("CrazySim não instalado: uv run python -c \"from simulador.crazysim import instalar; instalar()\"")
    config.usar_simulador()
    sim = Simulador(lighthouse=True, apagar_flash=apagar_flash)
    sim.conectado.wait(20)
    try:
        yield f"udp://127.0.0.1:{URI_BASE}", sim
    finally:
        sim.fechar()


def main():
    ap = argparse.ArgumentParser(prog="python -m estagio", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("comando", choices=["geometria", "conferir", "verificar", "voar"])
    ap.add_argument("--drone", help=f"cf1, cf2, cf3 ou uma URI radio://... (padrão: {config.DRONE_PADRAO})")
    ap.add_argument("--sim", action="store_true", help="no CrazySim, com o Lighthouse simulado")
    ap.add_argument("--apagar-flash", action="store_true", help="com --sim, o drone simulado começa sem mapa")
    ap.add_argument("--altura", type=float, default=C.voo.altura, help="voar: m")
    ap.add_argument("--tempo", type=float, default=C.voo.tempo_hover, help="voar: s de hover")
    ap.add_argument("--sem-teste-helices", action="store_true", help="voar: pula o teste de hélices")
    ap.add_argument("--eixo-x", type=float, default=C.geometria.eixo_x, help="geometria: m da amostra do eixo X")
    ap.add_argument("--distancia", type=float, default=C.conferencia.distancia, help="conferir: m dos pontos +x e +y")
    a = ap.parse_args()

    from . import checagens, mapa, voo
    from .drone import Drone
    with (crazysim(a.apagar_flash) if a.sim else nullcontext((a.drone, None))) as (alvo, sim):
        drone = Drone(alvo)
        drone.sim = sim
        try:
            if a.comando == "geometria":
                mapa.nova_geometria(drone, eixo_x=a.eixo_x)
            elif a.comando == "conferir":
                problemas = mapa.conferir(drone, distancia=a.distancia)
                print("Mapa APROVADO." if not problemas else
                      "Mapa REPROVADO: rode 'geometria' e confira de novo.\n   " + "\n   ".join(problemas))
            elif a.comando == "verificar":
                problemas = checagens.pre_voo(drone, testar_helices=False)
                print("\nTudo certo para voar." if not problemas else "\nNÃO voe até resolver os problemas acima.")
            else:
                voo.hover(drone, a.altura, a.tempo, testar_helices=not a.sem_teste_helices)
        finally:
            drone.fechar()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrompido.")
