"""Voo do Crazyflie real. Leia voo/README.md antes do primeiro voo.

    uv run python -m voo conferir-mapa         motores desligados: o mapa em pontos medidos com trena
    uv run python -m voo verificar             motores desligados: pré-voo e sinais
    uv run python -m voo hover --so-firmware   hover só com o firmware
    uv run python -m voo hover                 hover com o LQR
    uv run python -m voo salvar-mapa           a geometria do drone vira o mapa da sala
    uv run python -m voo web [--tunel]         calibração pelo celular (com --tunel, também pela internet)
"""
import argparse

from . import config, mapa
from .checagens import checar_pre_voo, testar_sinais
from .drone import Drone
from .hover import voar_hover


def verificar(drone):
    print("\n== 1. Pré-voo ==")
    problemas = checar_pre_voo(drone)
    print("\n== 2. Teste de sinais (mova o drone com a mão; os motores estão desligados) ==")
    problemas += testar_sinais(drone)
    print("\n== Resultado ==")
    for p in problemas:
        print(f"   PROBLEMA: {p}")
    print("   Tudo certo para o hover." if not problemas else "   NÃO voe até resolver os problemas acima.")


def main():
    ap = argparse.ArgumentParser(prog="python -m voo", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("missao", choices=["conferir-mapa", "verificar", "hover", "salvar-mapa", "web"])
    ap.add_argument("--drone", default=None,
                    help=f"{', '.join(f'{k} ({v[-2:]})' for k, v in config.DRONES.items())} ou um radio://... "
                         f"(padrão: {config.DRONE_PADRAO})")
    ap.add_argument("--so-firmware", action="store_true", help="no hover, não liga o LQR")
    ap.add_argument("--sem-teste-motores", action="store_true", help="no hover, pula o teste de hélices")
    ap.add_argument("--distancia", type=float, default=config.DISTANCIA_EIXO_X * 100,
                    help="no conferir-mapa, a distância (cm) dos pontos em +x e +y; use a mesma da geometria")
    ap.add_argument("--porta", type=int, default=config.TUNEL_PORTA, help="no web, a porta do servidor")
    ap.add_argument("--tunel", action="store_true", help=f"no web, publica também em https://{config.TUNEL_HOST}")
    args = ap.parse_args()

    if args.missao == "web":
        from .calibracao_web import servir
        servir(args.porta, args.drone, args.tunel)   # sem --drone, escolhe-se o drone na página
        return

    drone = Drone(args.drone)
    try:
        if args.missao == "verificar":
            verificar(drone)
        elif args.missao == "salvar-mapa":
            mapa.salvar(drone)
        elif args.missao == "conferir-mapa":
            problemas = mapa.conferir_pontos(drone, distancia=args.distancia / 100)
            for p in problemas:
                print(f"   PROBLEMA: {p}")
            print("   Mapa conferido: pode seguir para 'verificar'." if not problemas else
                  "   Mapa REPROVADO: refaça a geometria (cfclient ou lh_geometry.py --solve), 'salvar-mapa' "
                  "e confira de novo.")
        else:
            voar_hover(drone, so_firmware=args.so_firmware, testar_motores=not args.sem_teste_motores)
    finally:
        drone.fechar()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrompido.")
