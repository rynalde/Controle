"""uv run python knowledge/references/scripts/trajectory/__main__.py              interface gráfica
uv run python knowledge/references/scripts/trajectory/__main__.py figuras      refaz as figuras do documento que não dependem do CrazySim
uv run python knowledge/references/scripts/trajectory/__main__.py mujoco       roda os ensaios do MuJoCo e imprime o resumo
uv run python knowledge/references/scripts/trajectory/__main__.py crazysim [teste ...]   voos no CrazySim sem a interface (padrão: as perturbações)
"""
import os
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[4]
if str(RAIZ) not in sys.path:
    sys.path.insert(0, str(RAIZ))

os.environ.setdefault("MUJOCO_GL", "egl")      # renderização do MuJoCo fora da tela


def figuras():
    from matplotlib.figure import Figure
    import analises, planta_mujoco
    from flight.sim.modelo import FIGURAS
    for nome, (titulo, fn, arquivo, tamanho) in analises.ANALISES.items():
        print(f"\n== {titulo} ==")
        fig = Figure(figsize=tamanho, layout="tight"); fn(fig)
        if arquivo:
            fig.savefig(FIGURAS / arquivo, dpi=130); print(f"   figura: {arquivo}")
    print("\n== Degraus nos motores (MuJoCo) ==")
    fig = Figure(figsize=(14, 3.6), layout="tight")
    planta_mujoco.figura_motores(fig, [planta_mujoco.Ensaio(n).rodar() for n in planta_mujoco.MOTORES])
    fig.savefig(FIGURAS / "mujoco_degrau_motores.png", dpi=130)


def mujoco():
    from matplotlib.figure import Figure
    import planta_mujoco
    planta_mujoco.figura_motores(Figure(), [planta_mujoco.Ensaio(n).rodar() for n in planta_mujoco.MOTORES])
    for n in planta_mujoco.MALHA_FECHADA:
        planta_mujoco.figura_malha_fechada(Figure(), planta_mujoco.Ensaio(n).rodar())


def voos(nomes):
    from matplotlib.figure import Figure
    from flight.sim import crazysim
    from flight.sim.modelo import SAIDA
    if not crazysim.instalado():
        crazysim.instalar()
    resultado = []
    for nome in nomes or crazysim.PERTURBACOES:
        print(f"\n== CrazySim: {crazysim.TESTES[nome]['titulo']} ==")
        v = crazysim.voar(nome)
        print(crazysim.resumo(v)); resultado.append(v)
    fig = Figure(figsize=(13, 3.0 * len(resultado)), layout="tight")
    crazysim.figura_perturbacoes(fig, resultado)
    fig.savefig(SAIDA / "crazysim" / "voos.png", dpi=130)
    print(f"\nFigura: {SAIDA / 'crazysim' / 'voos.png'}")


if __name__ == "__main__":
    comando = sys.argv[1] if len(sys.argv) > 1 else "app"
    if comando == "figuras":
        figuras()
    elif comando == "mujoco":
        mujoco()
    elif comando == "crazysim":
        voos(sys.argv[2:])
    else:
        from app import main
        main()
