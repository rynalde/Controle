"""Painel do drone real: a cena do CrazySim com o drone na pose estimada, o mapa 3D (vista isométrica travada), a
geometria simples, os voos de teste, a bateria de cada drone e o seletor do drone em uso. Fechar a janela encerra
(se estiver voando, pousa antes).

- CrazySim (flight.sim.visor.Quadro): o modelo cf2x_L250 de verdade, desenhado pelo MuJoCo fora da tela, na pose que o
  Kalman do drone estima, com o rastro e as hélices girando com o empuxo. A câmera segue o drone.
- Geometria simples (método do gawane.py, mapa.geometria_simples): "Medir" mostra a proposta tracejada; só
  "Gravar" grava no drone e no mapa da sala.
- Voo: "Pré-voo" (motores desligados), "Hélices" (gira um motor de cada vez) e "Decolar" (voo.hover: pré-voo,
  decolagem, hover pelo firmware, pouso, com o envelope do config.toml). POUSAR e CORTAR valem a qualquer hora.
"""
import threading
import time
from collections import deque

import numpy as np

from . import checagens, config, mapa, voo


def quaternio(phi, theta, psi):
    """(φ, θ, ψ) em rad, θ > 0 nariz para baixo → (w, x, y, z) de Rz(ψ) Ry(θ) Rx(φ), como o qpos do MuJoCo."""
    cr, sr, cp, sp, cy, sy = (np.cos(phi / 2), np.sin(phi / 2), np.cos(theta / 2), np.sin(theta / 2),
                              np.cos(psi / 2), np.sin(psi / 2))
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def ler_bateria(uri, espera=4.0):
    """Tensão da bateria de um drone por uma conexão curta (só pm.vbat). None se ele não responder."""
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from .drone import _abrir
    cflib.crtp.init_drivers()
    try:
        scf = _abrir(SyncCrazyflie(uri, cf=Crazyflie(rw_cache=str(config.REGISTROS / "cflib_cache"))))
    except Exception:
        return None
    try:
        bloco, valor = LogConfig(name="vbat", period_in_ms=100), {}
        bloco.add_variable("pm.vbat", "float")
        bloco.data_received_cb.add_callback(lambda _t, d, _b: valor.update(d))
        scf.cf.log.add_config(bloco); bloco.start()
        fim = time.time() + espera
        while not valor and time.time() < fim:
            time.sleep(0.05)
        bloco.stop()
        return valor.get("pm.vbat")
    except Exception:
        return None
    finally:
        scf.close_link()


def mostrar(drone, rastro=200, exigir_conferencia=True, exigir_carga=True, testar_helices=False):
    """drone: o Drone já conectado (quem chamou o fecha). Trocar de drone pelo seletor abre outro; esse é fechado aqui."""
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, CheckButtons, RadioButtons, TextBox

    mensagens = deque(maxlen=12)
    trava = threading.Lock()
    atual = {"drone": drone}

    def D():
        return atual["drone"]

    def log(texto=""):
        print(texto, flush=True)
        with trava:
            for linha in str(texto).strip("\n").splitlines():
                mensagens.append(linha)

    fig = plt.figure("Crazyflie + Lighthouse", figsize=(14, 8.5))
    tela = fig.add_axes([0.01, 0.50, 0.52, 0.48]); tela.axis("off")
    ax = fig.add_axes([0.0, 0.0, 0.52, 0.50], projection="3d", proj_type="ortho")
    ax.view_init(elev=np.degrees(np.arctan(1 / np.sqrt(2))), azim=-45)   # isométrica: 35,26° e 45°
    ax.disable_mouse_rotation()                                           # a vista não gira com o mouse

    def eixo(x, y, w, h):
        return fig.add_axes([x, y, w, h])

    # ------------------------------------------------------------------ drone em uso e baterias
    nomes = list(config.DRONES)
    fig.text(0.58, 0.965, "Drone", fontsize=10, weight="bold")
    em_uso = next((n for n, u in config.DRONES.items() if u == drone.uri), None)
    seletor = RadioButtons(eixo(0.58, 0.84, 0.08, 0.12), nomes, active=nomes.index(em_uso) if em_uso else 0)
    baterias = {n: None for n in nomes}
    texto_baterias = fig.text(0.67, 0.945, "", fontsize=9, family="monospace", va="top")
    b_baterias = Button(eixo(0.86, 0.90, 0.12, 0.045), "Ler baterias")

    # ------------------------------------------------------------------ geometria
    fig.text(0.58, 0.815, "Geometria simples (método do gawane.py)", fontsize=10, weight="bold")
    passos = (mapa.PASSOS_SIMPLES.split("\n\n", 1)[1]
              .replace("e aperte Enter.", "e clique em Medir.\n  6. Confira a proposta tracejada e clique em Gravar."))
    fig.text(0.58, 0.80, passos.strip("\n"), fontsize=7.8, va="top")
    b_medir = Button(eixo(0.58, 0.635, 0.08, 0.042), "Medir")
    b_gravar = Button(eixo(0.67, 0.635, 0.08, 0.042), "Gravar")
    b_cancelar = Button(eixo(0.76, 0.635, 0.08, 0.042), "Cancelar")

    # ------------------------------------------------------------------ voo
    fig.text(0.58, 0.60, "Voo", fontsize=10, weight="bold")
    opcoes = CheckButtons(eixo(0.58, 0.47, 0.20, 0.12), ["sem conferência", "sem bateria", "testar hélices antes"],
                          [not exigir_conferencia, not exigir_carga, testar_helices])
    caixa_altura = TextBox(eixo(0.90, 0.55, 0.06, 0.035), "altura (m) ", initial=f"{config.C.voo.altura}")
    caixa_tempo = TextBox(eixo(0.90, 0.50, 0.06, 0.035), "hover (s) ", initial=f"{config.C.voo.tempo_hover:.0f}")
    b_prevoo = Button(eixo(0.58, 0.405, 0.12, 0.048), "Pré-voo")
    b_helices = Button(eixo(0.71, 0.405, 0.12, 0.048), "Hélices")
    b_decolar = Button(eixo(0.84, 0.405, 0.12, 0.048), "Decolar", color="#cfe8cf", hovercolor="#a9d6a9")
    b_pousar = Button(eixo(0.58, 0.34, 0.18, 0.052), "POUSAR", color="#ffe08a", hovercolor="#ffd04d")
    b_cortar = Button(eixo(0.78, 0.34, 0.18, 0.052), "CORTAR MOTORES", color="#ff9a9a", hovercolor="#ff6b6b")
    caixa_log = eixo(0.58, 0.01, 0.41, 0.31); caixa_log.axis("off")
    texto_log = caixa_log.text(0, 1, "", va="top", fontsize=7.5, family="monospace")

    # ------------------------------------------------------------------ tarefas em segundo plano (uma por vez)
    tarefa = {"thread": None, "pedidos": None, "nome": ""}

    def ocupado():
        return tarefa["thread"] is not None and tarefa["thread"].is_alive()

    def em_segundo_plano(nome, funcao):
        if ocupado():
            log(f"aguarde: ainda rodando ({tarefa['nome']})"); return

        def rodar():
            try:
                funcao()
            except SystemExit as e:
                log(str(e))
            except Exception as e:
                log(f"erro em {nome}: {e}")
            log(f"-- {nome}: fim")
        tarefa.update(nome=nome, thread=threading.Thread(target=rodar, daemon=True))
        log(f"-- {nome}")
        tarefa["thread"].start()

    def marcadas():
        conferencia, bateria, helices = opcoes.get_status()
        return dict(exigir_conferencia=not conferencia, exigir_carga=not bateria), helices

    def prevoo(_e):
        kw, _ = marcadas()
        em_segundo_plano(f"pré-voo do {em_uso_nome()} (motores desligados)", lambda: log(
            "Tudo certo para voar." if not checagens.pre_voo(D(), testar_helices=False, log=log, **kw)
            else "NÃO voe até resolver os problemas acima."))

    def helices(_e):
        def teste():
            log("girando os motores um a um (mãos longe) ...")
            detalhe, problemas = checagens.helices(D())
            log(f"hélices: {detalhe}")
            for p in problemas:
                log(f"   ↳ {p}")
        em_segundo_plano(f"teste de hélices do {em_uso_nome()}", teste)

    def decolar(_e):
        try:
            altura, tempo = float(caixa_altura.text.replace(",", ".")), float(caixa_tempo.text.replace(",", "."))
        except ValueError:
            log("altura e hover têm de ser números"); return
        kw, testar = marcadas()
        pedidos = [0]

        def voar():
            tarefa["pedidos"] = pedidos
            try:
                voo.hover(D(), altura, tempo, testar_helices=testar, log=log, pedidos=pedidos, **kw)
            finally:
                tarefa["pedidos"] = None
        em_segundo_plano(f"hover do {em_uso_nome()} a {altura:.2f} m por {tempo:.0f} s", voar)

    def pousar(_e):
        if tarefa["pedidos"] is None:
            log("não está voando"); return
        tarefa["pedidos"][0] = max(tarefa["pedidos"][0], 1)
        log("POUSAR pedido")

    def cortar(_e):
        if tarefa["pedidos"] is not None:
            tarefa["pedidos"][0] = 2
        D().parada_de_emergencia()

    def ler_baterias(_e):
        def ler():
            for n in nomes:
                uri = config.DRONES[n]
                baterias[n] = D().bateria if uri == D().uri else ler_bateria(uri)
                log(f"bateria {n}: " + (f"{baterias[n]:.2f} V" if baterias[n] else "não respondeu"))
        em_segundo_plano("leitura das baterias", ler)

    def em_uso_nome():
        return next((n for n, u in config.DRONES.items() if u == D().uri), D().uri)

    def trocar(nome):
        """Conecta em segundo plano: um drone que não responde leva vários segundos e não pode travar a janela."""
        if config.DRONES[nome] == D().uri and not D().conexao_perdida:
            return
        if ocupado():
            log("aguarde o fim do que está rodando para trocar de drone")
            pendente["seletor"] = True; return

        def conectar():
            from .drone import Drone
            try:
                novo = Drone(nome, log=log)
            except SystemExit as e:
                log(str(e)); pendente["seletor"] = True; return
            antigo = D()
            atual["drone"] = novo
            avisado["conexao"] = False
            if quadro is not None:
                quadro.rastro.clear()
            if antigo is not drone:
                antigo.fechar()
            proposta.clear(); pendente["historico"] = True
            carregar_mapa()
            novo.reiniciar_estimador()
            log(f"usando o {nome}")
        em_segundo_plano(f"conexão ao {nome}", conectar)

    b_prevoo.on_clicked(prevoo); b_helices.on_clicked(helices); b_decolar.on_clicked(decolar)
    b_pousar.on_clicked(pousar); b_cortar.on_clicked(cortar)
    b_baterias.on_clicked(ler_baterias); seletor.on_clicked(trocar)

    # ------------------------------------------------------------------ geometria
    desenhos, proposta = [], {}
    # O que as threads pedem à janela (matplotlib só desenha na thread principal).
    pendente = {"estacoes": True, "seletor": False, "historico": False}
    avisado = {"conexao": False}
    mapa_drone = {"geos": {}}

    def carregar_mapa():
        """Lê o mapa gravado no drone (pelo rádio, demora) e pede o redesenho."""
        try:
            mapa_drone["geos"], _ = mapa.ler_do_drone(D())
        except Exception as e:                                             # rádio ruim: mostra o mapa da sala
            mapa_drone["geos"], _ = mapa.ler_arquivo()
            log(f"não li o mapa do drone ({e}); mostrando o mapa da sala. Reinicie o drone.")
        pendente["estacoes"] = True

    def desenhar_estacoes():
        for d in desenhos:
            d.remove()
        desenhos.clear()
        geos = mapa_drone["geos"]
        estacoes = [(bs, np.array(g.origin), np.array(g.rotation_matrix), "-", 1.0) for bs, g in geos.items()]
        estacoes += [(bs, p.translation, p.rot_matrix, "--", 0.45) for bs, p in proposta.items()]
        for bs, o, R, estilo, alfa in estacoes:
            cor = f"C{bs + 1}"
            desenhos.append(ax.scatter(*o, s=120, marker="s", color=cor, alpha=alfa))
            desenhos.append(ax.quiver(*o, *(R[:, 0] * 0.5), color=cor, arrow_length_ratio=0.2, linestyle=estilo,
                                      alpha=alfa))
            rotulo = f"estação {bs + 1}" + (" (proposta)" if estilo == "--" else "")
            acima = [0, 0, 0.12] if estilo == "-" else [0, 0, -0.35]
            desenhos.append(ax.text(*(o + acima), f"{rotulo}\n({o[0]:+.2f}, {o[1]:+.2f}, {o[2]:+.2f})",
                                    fontsize=8, alpha=alfa))
        todos = [e[1] for e in estacoes] + [np.zeros(3)]
        lim = max(1.0, np.abs(todos).max() + 0.3)
        ax.set(xlim=(-lim, lim), ylim=(-lim, lim), zlim=(0, max(3.0, lim)))
        ax.set_aspect("equal")                                             # mesma escala nos 3 eixos

    def medir(_e):
        def medicao():
            log("(não se mexa perto do drone)")
            amostra = mapa._amostra(D())
            if amostra is None:
                log("só uma estação vista: afaste-se e meça de novo"); return
            poses, problemas = mapa.estimar_simples(amostra)
            for p in problemas:
                log(p)
            proposta.clear()
            if not problemas:
                proposta.update(poses)
                log("proposta tracejada no mapa: confira e clique em Gravar")
            pendente["estacoes"] = True
        em_segundo_plano("medição da geometria", medicao)

    def gravar(_e):
        if len(proposta) < 2:
            log("meça primeiro (Medir)"); return

        def gravacao():
            mapa.gravar(D(), dict(proposta), log=log, metodo="geometria simples")
            proposta.clear()
            carregar_mapa()
            D().reiniciar_estimador()
            pendente["historico"] = True
            if quadro is not None:
                quadro.trocar_estacoes(config.MAPA_SALA)                   # as estações novas no CrazySim
        em_segundo_plano(f"gravação da geometria no {em_uso_nome()}", gravacao)

    def cancelar(_e):
        proposta.clear(); pendente["estacoes"] = True; log("proposta descartada")

    b_medir.on_clicked(medir); b_gravar.on_clicked(gravar); b_cancelar.on_clicked(cancelar)

    # ------------------------------------------------------------------ cena
    for eixo3, cor in zip(np.eye(3) * 0.3, "rgb"):                       # origem: x vermelho, y verde, z azul
        ax.quiver(0, 0, 0, *eixo3, color=cor, arrow_length_ratio=0.2)
    gx, gy = np.meshgrid(np.linspace(-3, 3, 2), np.linspace(-3, 3, 2))
    ax.plot_surface(gx, gy, 0 * gx, alpha=0.08, color="gray")
    ax.set(xlabel="x (m)", ylabel="y (m)", zlabel="z (m)")
    historico = []
    carregar_mapa()
    drone.reiniciar_estimador()

    linha, = ax.plot([], [], [], color="C0", lw=1, alpha=0.6)
    ponto = ax.scatter([0], [0], [0], s=8, color="C0")
    texto = ax.text2D(0.02, 0.97, "", transform=ax.transAxes, family="monospace", fontsize=9, va="top")
    try:                                                                   # a cena do CrazySim
        from flight.sim.visor import Quadro
        quadro = Quadro(config.MAPA_SALA, largura=400, altura=300)       # por software: menor = mais leve
        imagem = tela.imshow(quadro.imagem(drone.posicao, quaternio(*drone.atitude)))
        tela.set_title("CrazySim (cf2x_L250) na pose estimada", fontsize=9)
    except Exception as e:
        quadro = None
        log(f"cena do CrazySim indisponível: {e}")

    plt.ion(); plt.show()
    try:
        while plt.fignum_exists(fig.number):
            if pendente["estacoes"]:
                pendente["estacoes"] = False; desenhar_estacoes()
            if pendente["seletor"]:
                pendente["seletor"] = False; seletor.set_active(nomes.index(em_uso_nome()))
            if pendente["historico"]:
                pendente["historico"] = False; historico.clear()
            d = D()
            if d.conexao_perdida and not avisado["conexao"]:
                avisado["conexao"] = True
                log(f"CONEXÃO PERDIDA com o {em_uso_nome()}: clique nele no seletor para reconectar")
            p = d.posicao
            historico.append(p); del historico[:-rastro]
            H = np.array(historico)
            linha.set_data_3d(H[:, 0], H[:, 1], H[:, 2])
            ponto._offsets3d = ([p[0]], [p[1]], [p[2]])
            if quadro is not None:
                imagem.set_data(quadro.imagem(p, quaternio(*d.atitude),
                                              d.empuxo if tarefa["pedidos"] is not None else 0.0))
            recente = H[-30:]
            baterias[em_uso_nome()] = d.bateria
            estado = "VOANDO" if tarefa["pedidos"] is not None else (tarefa["nome"] if ocupado() else "parado")
            texto.set_text(f"{em_uso_nome()}  ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m   "
                           f"ψ {np.degrees(d.atitude[2]):+4.0f}°\n"
                           f"variação (3 s) {np.ptp(recente, axis=0).max() * 100:4.1f} cm   "
                           f"estações {d.estacoes}   medições/s " + " ".join(f"{t:.0f}" for t in d.taxas_estacoes)
                           + f"\n{estado}")
            minimo = config.C.pre_voo.bateria_min
            texto_baterias.set_text("Baterias (mín. em solo "
                                    f"{minimo} V)\n" + "\n".join(
                                        f"{'▶' if n == em_uso_nome() else ' '} {n}: "
                                        + (f"{v:.2f} V {'ok' if v >= minimo else 'BAIXA'}" if v else "—")
                                        for n, v in baterias.items()))
            with trava:
                texto_log.set_text("\n".join(mensagens))
            plt.pause(0.1)
    finally:
        if tarefa["pedidos"] is not None:                                  # janela fechada em voo: pousa
            tarefa["pedidos"][0] = max(tarefa["pedidos"][0], 1)
        if tarefa["thread"] is not None:
            tarefa["thread"].join(timeout=15)
        if quadro is not None:
            quadro.fechar()
        if D() is not drone:
            D().fechar()
