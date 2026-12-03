"""Voo no CrazySim: decola até uma altura, paira e pousa.

    uv run python -m estagio                 sobe a 0,5 m, paira 5 s, pousa
    uv run python -m estagio --altura 0.8 --tempo 10
    uv run python -m estagio --sem-janela    sem o visualizador
"""
import argparse
import time

from simulador.crazysim import CrazySim, Ligacao, Simulador


def voar(altura, tempo, janela=True, log=print):
    if janela:
        sim = CrazySim(log=log)              # firmware cf2 + física MuJoCo + visualizador
    else:
        sim = Simulador(log=log)             # mesma física, sem janela
        sim.conectado.wait(20)
    try:
        lig = Ligacao(0, log)
        cf, hl = lig.cf, lig.cf.high_level_commander
        try:
            time.sleep(1.0)
            cf.supervisor.send_arming_request(True)
            time.sleep(1.0)
            log(f"Decolando até {altura} m ...")
            hl.takeoff(altura, 4.0)
            time.sleep(4.0)
            fim = time.time() + tempo
            while time.time() < fim:
                pos = lig.medir()[0]
                log(f"   x={pos[0]:+.3f}  y={pos[1]:+.3f}  z={pos[2]:+.3f} m")
                time.sleep(0.5)
        finally:
            log("Pousando ...")
            hl.land(0.0, 3.0)
            time.sleep(3.5)
            hl.stop()
            lig.fechar()
    finally:
        sim.fechar()


def main():
    ap = argparse.ArgumentParser(prog="python -m estagio", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--altura", type=float, default=0.5, help="m (padrão 0,5)")
    ap.add_argument("--tempo", type=float, default=5.0, help="s em hover (padrão 5)")
    ap.add_argument("--sem-janela", action="store_true", help="sem o visualizador do MuJoCo")
    args = ap.parse_args()
    voar(args.altura, args.tempo, janela=not args.sem_janela)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrompido.")
