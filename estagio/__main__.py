"""Voo do Crazyflie pelo rádio, com Lighthouse. Leia estagio/README.md.

Sessão no drone real, nesta ordem:
    uv run python -m estagio geometria    geometria nova das estações (só quando o mapa falhar ou as estações mudarem)
    uv run python -m estagio conferir     o mapa em pontos medidos com trena
    uv run python -m estagio ver          mapa 3D ao vivo: estações e posição estimada do drone (só lê)
    uv run python -m estagio verificar    pré-voo, motores desligados
    uv run python -m estagio voar         pré-voo, decolagem, hover pelo firmware, pouso
    uv run python -m estagio formacao --sim   2 ou 3 drones em formação com controle de posição no firmware
    uv run python -m estagio ponte        sem janela: os drones para o painel (estagio/painel), JSON pelo stdin/stdout

No CrazySim, com as estações Lighthouse simuladas (simulador/lighthouse_sala.yaml): os mesmos comandos com --sim.
O simulador põe o drone em cada ponto; a "flash" do drone simulado guarda o mapa entre execuções.
O mapa e os registros do simulador ficam em out/voo_sim/, à parte do mapa_sala.yaml do laboratório.
"""
import argparse
from contextlib import contextmanager, nullcontext

from . import config
from .config import C


@contextmanager
def crazysim(apagar_flash, spawn=((0.0, 0.0),), visor=False, vento=None, por_drone=None):
    """O CrazySim com um drone em cada (x, y) de spawn. Devolve as URIs udp:// e o Simulador.
    Com um drone, a física roda numa thread (geometria e conferir põem o drone nos pontos); com mais, num
    processo à parte, para ficar em tempo real."""
    from simulador.crazysim import URI_BASE, Simulador, SimuladorEmProcesso, instalado
    if not instalado():
        raise SystemExit("CrazySim não instalado: uv run python -c \"from simulador.crazysim import instalar; instalar()\"")
    config.usar_simulador()
    if len(spawn) == 1:
        sim = Simulador(spawn=spawn, lighthouse=True, apagar_flash=apagar_flash)
        sim.conectado.wait(20)
    else:
        sim = SimuladorEmProcesso(spawn=spawn, lighthouse=True, apagar_flash=apagar_flash, visor=visor, vento=vento,
                                  por_drone=por_drone)
    try:
        yield [f"udp://127.0.0.1:{URI_BASE + i}" for i in range(len(spawn))], sim
    finally:
        sim.fechar()


def realismo(a):
    """Vento e massa de cada drone para o CrazySim, de [realismo] do config.toml e das opções. Imprime o que vale."""
    from simulador.malha_externa import MASSA
    R = C.realismo
    if a.ideal:
        print("Simulação sem vento, rajadas, turbulência nem diferença de massa (--ideal).")
        return None, None
    vento = dict(speed=R.vento if a.vento is None else a.vento, direction_deg=R.direcao_vento,
                 gust_intensity=R.rajadas, turbulence=a.turbulencia or R.turbulencia)
    fatores = [1.0, 1.0 + R.variacao_massa, 1.0 - R.variacao_massa][:a.n]
    print(f"Realismo: vento {vento['speed']} m/s a {R.direcao_vento:.0f}°, rajadas {R.rajadas} m/s, "
          f"turbulência {vento['turbulence']}, massas " + ", ".join(f"{MASSA * f * 1000:.1f} g" for f in fatores)
          + " (sem downwash: cada drone tem a sua física)")
    return vento, [dict(massa=MASSA * f) for f in fatores]


def formacao(a):
    from . import formacao, mapa
    from .drone import Drone
    if not a.sim:
        raise SystemExit("A formação ainda só voa no CrazySim: use --sim.")
    D = formacao.deslocamentos(a.n, forma=a.forma, espacamento=a.espacamento, rotacao_deg=a.rotacao)
    vento, por_drone = realismo(a)
    with crazysim(a.apagar_flash, [tuple(d[:2]) for d in D], a.visor, vento, por_drone) as (uris, sim):
        drones = []
        try:
            for uri in uris:
                d = Drone(uri)
                d.sim = sim
                drones.append(d)
                if mapa.diferencas(d):                   # drones 2 e 3 recebem o mapa já conferido com o 1
                    mapa.copiar_mapa_da_sala(d)
            area = [a.area, a.area] if a.area is not None else None
            registro, D = formacao.voar(drones, a.trajetoria,
                                        area=area, forma=a.forma,
                                        espacamento=a.espacamento, rotacao=a.rotacao,
                                        altura=a.altura, escala=a.escala, velocidade=a.velocidade,
                                        exigir_conferencia=not a.sem_conferencia, exigir_carga=not a.sem_bateria)
            print(f"Maior atraso da física do simulador: {sim.atraso_max * 1000:.0f} ms"
                  + ("" if sim.atraso_max < 0.05 else " (fora do tempo real: o voo simulado não vale)"))
            if registro:
                formacao.salvar(registro, a.n, a.trajetoria, forma=a.forma)
                print(formacao.resumo(formacao.metricas(registro, D)))
        finally:
            for d in drones:
                d.fechar()


def main():
    ap = argparse.ArgumentParser(prog="python -m estagio", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("comando", choices=["geometria", "conferir", "verificar", "voar", "formacao", "ver", "ponte"])
    ap.add_argument("--drone", help=f"cf1, cf2, cf3 ou uma URI radio://... (padrão: {config.DRONE_PADRAO})")
    ap.add_argument("--sim", action="store_true", help="no CrazySim, com o Lighthouse simulado")
    ap.add_argument("--apagar-flash", action="store_true", help="com --sim, o drone simulado começa sem mapa")
    ap.add_argument("--altura", type=float, default=C.voo.altura, help="voar: m")
    ap.add_argument("--tempo", type=float, default=C.voo.tempo_hover, help="voar: s de hover")
    ap.add_argument("--sem-teste-helices", action="store_true", help="voar: pula o teste de hélices")
    ap.add_argument("--sem-conferencia", action="store_true",
                    help="verificar/voar/formacao: não exige a conferência com trena do mapa (aparece como PULADA)")
    ap.add_argument("--sem-bateria", action="store_true",
                    help="verificar/voar: ignora o mínimo de bateria em solo (em voo, pousa quando o firmware avisa bateria fraca)")
    ap.add_argument("--eixo-x", type=float, default=C.geometria.eixo_x, help="geometria: m da amostra do eixo X")
    ap.add_argument("--simples", action="store_true",
                    help="geometria: uma amostra só, drone na origem com o nariz para +x (como o gawane.py)")
    ap.add_argument("--amostras", help="geometria: estima de novo a partir de um out/voo_real/geometria_*.yaml, sem medir")
    ap.add_argument("--distancia", type=float, default=C.conferencia.distancia, help="conferir: m dos pontos +x e +y")
    ap.add_argument("--n", type=int, default=3, choices=[2, 3], help="formacao: número de drones")
    ap.add_argument("--trajetoria", default="circulo", choices=["hover", "circulo", "oito", "waypoints"],
                    help="formacao: trajetória do centroide")
    ap.add_argument("--forma", default="triangulo", choices=["triangulo", "v", "linha_x", "linha_y"],
                    help="formacao: geometria da formação")
    ap.add_argument("--espacamento", type=float, default=None, help="formacao: espaçamento entre drones (m)")
    ap.add_argument("--rotacao", type=float, default=0.0, help="formacao: rotação da formação (graus)")
    ap.add_argument("--escala", type=float, default=1.0, help="formacao: escala da trajetória (0.1 a 1.0)")
    ap.add_argument("--velocidade", type=float, default=1.0, help="formacao: multiplicador de velocidade (0.4 a 1.6)")
    ap.add_argument("--area", type=float, default=None, help="formacao: lado da área livre quadrada (m)")
    ap.add_argument("--visor", action="store_true", help="formacao: janela 3D com os drones (MuJoCo)")
    ap.add_argument("--vento", type=float, help="formacao --sim: vento constante em m/s (padrão: config.toml)")
    ap.add_argument("--turbulencia", choices=["none", "light", "moderate", "severe"],
                    help="formacao --sim: turbulência de Dryden (padrão: config.toml)")
    ap.add_argument("--ideal", action="store_true", help="formacao --sim: sem vento, turbulência nem variação de massa")
    a = ap.parse_args()
    if a.comando == "formacao":
        return formacao(a)
    if a.comando == "ponte":
        from . import ponte
        return ponte.main(sim=a.sim, ideal=a.ideal)

    from . import checagens, mapa, voo
    from .drone import Drone
    with (crazysim(a.apagar_flash) if a.sim else nullcontext(([a.drone], None))) as (alvos, sim):
        drone = Drone(alvos[0])
        drone.sim = sim
        try:
            if a.comando == "geometria" and a.simples:
                mapa.geometria_simples(drone)
            elif a.comando == "geometria":
                mapa.nova_geometria(drone, eixo_x=a.eixo_x, amostras=a.amostras)
            elif a.comando == "conferir":
                problemas = mapa.conferir(drone, distancia=a.distancia)
                print("Mapa APROVADO." if not problemas else
                      "Mapa REPROVADO: rode 'geometria' e confira de novo.\n   " + "\n   ".join(problemas))
            elif a.comando == "ver":
                from . import ver
                ver.mostrar(drone, exigir_conferencia=not a.sem_conferencia, exigir_carga=not a.sem_bateria)
            elif a.comando == "verificar":
                problemas = checagens.pre_voo(drone, testar_helices=False,
                                              exigir_conferencia=not a.sem_conferencia,
                                              exigir_carga=not a.sem_bateria)
                print("\nTudo certo para voar." if not problemas else "\nNÃO voe até resolver os problemas acima.")
            else:
                voo.hover(drone, a.altura, a.tempo, testar_helices=not a.sem_teste_helices,
                          exigir_conferencia=not a.sem_conferencia, exigir_carga=not a.sem_bateria)
        finally:
            drone.fechar()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrompido.")
