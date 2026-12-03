"""O CrazySim no lugar do drone real: liga o simulador e devolve a URI udp:// do drone simulado.
O laço do simulador e o firmware vêm de simulador/crazysim.py (não são duplicados aqui)."""
from contextlib import contextmanager

from simulador.crazysim import URI_BASE, CrazySim, Simulador, instalado


@contextmanager
def crazysim(janela=True, log=print):
    if not instalado():
        raise SystemExit("CrazySim não instalado: rode `uv run python -c \"from simulador.crazysim import instalar; "
                         "instalar()\"` (ou o botão da GUI de simulador/).")
    if janela:
        sim = CrazySim(log=log)              # firmware cf2 + física MuJoCo + visualizador
    else:
        sim = Simulador(log=log)             # mesma física, sem janela
        sim.conectado.wait(20)
    try:
        yield f"udp://127.0.0.1:{URI_BASE}"
    finally:
        sim.fechar()
