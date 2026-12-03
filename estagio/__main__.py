"""Voo do Crazyflie (plano de estágio): rádio + Lighthouse no drone real, ou o CrazySim. Leia estagio/README.md.

Sessão no drone real, nesta ordem (os três primeiros com os motores desligados):
    uv run python -m estagio conferir-mapa         o mapa do Lighthouse em pontos medidos com trena
    uv run python -m estagio verificar             pré-voo e teste de sinais à mão
    uv run python -m estagio hover --so-firmware   hover só com o firmware
    uv run python -m estagio hover                 hover com o LQR

Mapa e calibração:
    uv run python -m estagio salvar-mapa           a geometria do drone vira o mapa da sala
    uv run python -m estagio web [--tunel]         calibração pelo celular (geometria, conferência, mapa 3D)

No CrazySim (sem drone):
    uv run python -m estagio hover --sim [--sem-janela] [--so-firmware]
    uv run python -m estagio verificar --sim
"""
import argparse
from contextlib import nullcontext

from . import config
from .config import LIMITES


def _drone(args):
    from .drone import Drone
    return Drone(args.uri or args.drone)


def conferir_mapa(drone, args):
    from .lighthouse import conferencia
    problemas = conferencia.conferir(drone, distancia=args.distancia / 100)
    for p in problemas:
        print(f"   PROBLEMA: {p}")
    print("   Mapa conferido: pode seguir para 'verificar'." if not problemas else
          "   Mapa REPROVADO: refaça a geometria ('python -m estagio web', aba Geometria, ou o cfclient), "
          "'salvar-mapa' e confira de novo.")


def verificar(drone, args):
    from .checagens import pre_voo, sinais
    print("\n== 1. Pré-voo ==")
    problemas = pre_voo.checar(drone)
    if drone.simulado:
        print("\n== 2. Teste de sinais: não se aplica no CrazySim (é feito movendo o drone com a mão) ==")
    else:
        print("\n== 2. Teste de sinais (mova o drone com a mão; os motores estão desligados) ==")
        problemas += sinais.testar(drone)
    print("\n== Resultado ==")
    for p in problemas:
        print(f"   PROBLEMA: {p}")
    print("   Tudo certo para o hover." if not problemas else "   NÃO voe até resolver os problemas acima.")


def salvar_mapa(drone, args):
    from .lighthouse import mapa
    mapa.salvar(drone)


def hover(drone, args):
    from .missoes import hover as missao
    missao.voar(drone, altura=args.altura, tempo=args.tempo, so_firmware=args.so_firmware,
                testar_motores=not args.sem_teste_motores)


COMANDOS = {"conferir-mapa": conferir_mapa, "verificar": verificar, "salvar-mapa": salvar_mapa, "hover": hover}
SO_DRONE_REAL = {"conferir-mapa", "salvar-mapa", "web"}      # precisam do Lighthouse


def main():
    ap = argparse.ArgumentParser(prog="python -m estagio", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("comando", choices=[*COMANDOS, "web"])
    ap.add_argument("--drone", default=None, choices=list(config.DRONES),
                    help=f"drone de config/drones.toml (padrão: {config.DRONE_PADRAO})")
    ap.add_argument("--uri", default=None, help="URI explícita (radio://...), no lugar de --drone")
    ap.add_argument("--sim", action="store_true", help="no CrazySim, sem drone (hover e verificar)")
    ap.add_argument("--sem-janela", action="store_true", help="com --sim, sem o visualizador do MuJoCo")
    ap.add_argument("--altura", type=float, default=LIMITES.missao.altura_hover, help="no hover, m")
    ap.add_argument("--tempo", type=float, default=None, help="no hover, s parado no ar")
    ap.add_argument("--so-firmware", action="store_true", help="no hover, não liga o LQR")
    ap.add_argument("--sem-teste-motores", action="store_true", help="no hover, pula o teste de hélices")
    ap.add_argument("--distancia", type=float, default=LIMITES.conferencia.distancia_eixo * 100,
                    help="no conferir-mapa, cm dos pontos em +x e +y; use a mesma da geometria")
    ap.add_argument("--porta", type=int, default=config.WEB.porta, help="no web, a porta do servidor")
    ap.add_argument("--tunel", action="store_true", help=f"no web, publica também em https://{config.WEB.tunel.host}")
    args = ap.parse_args()

    if args.sim and args.comando in SO_DRONE_REAL:
        ap.error(f"'{args.comando}' precisa do Lighthouse, que o CrazySim não simula")
    if args.comando == "web":
        from .web.servidor import servir
        servir(args.porta, args.drone, args.tunel)   # sem --drone, escolhe-se o drone na página
        return

    if args.sim:
        from .simulacao import crazysim
        contexto = crazysim(janela=not args.sem_janela)
    else:
        contexto = nullcontext(None)
    with contexto as uri_sim:
        if uri_sim:
            args.uri = uri_sim
        drone = _drone(args)
        try:
            COMANDOS[args.comando](drone, args)
        finally:
            drone.fechar()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrompido.")
