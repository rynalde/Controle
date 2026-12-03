"""Voo do Crazyflie pelo rádio, com Lighthouse. Leia estagio/README.md.

Sessão no drone real, nesta ordem:
    uv run python -m estagio geometria    geometria nova das estações (só quando o mapa falhar ou as estações mudarem)
    uv run python -m estagio conferir     o mapa em pontos medidos com trena
    uv run python -m estagio verificar    pré-voo, motores desligados
    uv run python -m estagio voar         pré-voo, decolagem, hover pelo firmware, pouso

No CrazySim (sem drone, sem Lighthouse): verificar --sim, voar --sim [--sem-janela]
"""
import argparse
from contextlib import contextmanager, nullcontext

from . import config
from .config import C


@contextmanager
def crazysim(janela):
    from simulador.crazysim import URI_BASE, CrazySim, Simulador, instalado
    if not instalado():
        raise SystemExit("CrazySim não instalado: uv run python -c \"from simulador.crazysim import instalar; instalar()\"")
    sim = CrazySim() if janela else Simulador()
    if not janela:
        sim.conectado.wait(20)
    try:
        yield f"udp://127.0.0.1:{URI_BASE}"
    finally:
        sim.fechar()


def main():
    ap = argparse.ArgumentParser(prog="python -m estagio", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("comando", choices=["geometria", "conferir", "verificar", "voar"])
    ap.add_argument("--drone", help=f"cf1, cf2, cf3 ou uma URI radio://... (padrão: {config.DRONE_PADRAO})")
    ap.add_argument("--sim", action="store_true", help="no CrazySim (verificar e voar)")
    ap.add_argument("--sem-janela", action="store_true", help="com --sim, sem o visualizador")
    ap.add_argument("--altura", type=float, default=C.voo.altura, help="voar: m")
    ap.add_argument("--tempo", type=float, default=C.voo.tempo_hover, help="voar: s de hover")
    ap.add_argument("--sem-teste-helices", action="store_true", help="voar: pula o teste de hélices")
    ap.add_argument("--eixo-x", type=float, default=C.geometria.eixo_x, help="geometria: m da amostra do eixo X")
    ap.add_argument("--distancia", type=float, default=C.conferencia.distancia, help="conferir: m dos pontos +x e +y")
    a = ap.parse_args()
    if a.sim and a.comando in ("geometria", "conferir"):
        ap.error(f"'{a.comando}' precisa do Lighthouse, que o CrazySim não simula")

    from . import checagens, mapa, voo
    from .drone import Drone
    with (crazysim(not a.sem_janela) if a.sim else nullcontext(a.drone)) as alvo:
        drone = Drone(alvo)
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
