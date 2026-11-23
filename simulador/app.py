"""Interface gráfica: botões dos testes à esquerda, cena do MuJoCo no centro, gráficos à direita
e o texto de saída embaixo.

Rode na raiz do repositório:  uv run python -m simulador
"""
import sys
import threading
import traceback
import warnings

import numpy as np
import mujoco
import matplotlib
from matplotlib.figure import Figure
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg, NavigationToolbar2QT
from PySide6.QtCore import Qt, QObject, QTimer, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QGroupBox, QHBoxLayout, QLabel, QMainWindow,
                               QPlainTextEdit, QPushButton, QScrollArea, QSplitter, QVBoxLayout, QWidget)

from . import analises, crazysim, firmware, planta_mujoco
from .modelo import FIGURAS, trajetoria

LARGURA, ALTURA_VISTA = 640, 480
matplotlib.rcParams.update({"font.size": 8, "axes.titlesize": 9, "figure.titlesize": 10, "legend.fontsize": 7})
warnings.filterwarnings("ignore", category=DeprecationWarning)
QUADRO_MS = 33                         # ~30 quadros/s


# ---------------------------------------------------------------------------------------------
# Cena do MuJoCo: renderização fora da tela, desenhada num QLabel; arraste gira, roda aproxima
# ---------------------------------------------------------------------------------------------
class Vista(QLabel):
    def __init__(self):
        super().__init__("Escolha um teste à esquerda")
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(320, 240)
        self.setStyleSheet("background:#1b2733; color:#c8d2dc;")
        self.r = None
        self._cache = {}
        self.cam = mujoco.MjvCamera(); self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self._arraste = None

    def definir(self, m, corpo, ref_pts, chave):
        """Novo ensaio: câmera enquadrando a referência e trilha vazia. O MuJoCo 4 não aguenta criar e
        fechar vários renderizadores: há um por tipo de modelo ('chave'), criado uma vez e reaproveitado
        (a geometria é a mesma; só mudam parâmetros físicos)."""
        if chave not in self._cache:
            w = min(LARGURA, m.vis.global_.offwidth); h = min(ALTURA_VISTA, m.vis.global_.offheight)
            self._cache[chave] = (m, mujoco.MjData(m), mujoco.Renderer(m, h, w))
        self.m, self.dr, self.r = self._cache[chave]
        self.corpo, self.ref = corpo, np.asarray(ref_pts).reshape(-1, 3)
        self.trilha = []
        pts = self.ref if len(self.ref) else np.array([[0, 0, 1.0]])
        lo, hi = pts.min(0), pts.max(0)
        span = max(hi[0] - lo[0], hi[1] - lo[1], 0.5)
        plana = (hi[1] - lo[1]) > 0.3                      # trajetória no plano xy → vista de cima
        self.cam.lookat[:] = (lo + hi) / 2 - [0, 0, 0.2]
        self.cam.distance = (1.0 + 0.9 * span) if plana else (1.2 + 0.75 * span)
        self.cam.azimuth = 120 if plana else 90
        self.cam.elevation = -55 if plana else -12

    def desenhar(self, qpos):
        if self.r is None or qpos is None or len(qpos) != self.m.nq:
            return                                          # modelo novo ainda não chegou
        self.dr.qpos[:] = qpos
        mujoco.mj_forward(self.m, self.dr)
        pos = self.dr.xpos[self.corpo].copy()
        if not self.trilha or np.linalg.norm(pos - self.trilha[-1]) > 0.01:
            self.trilha.append(pos)
        self.r.update_scene(self.dr, camera=self.cam)
        scn = self.r.scene

        def geom(tipo, tam, p, cor):
            if scn.ngeom < scn.maxgeom:
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], tipo, np.asarray(tam, float), np.asarray(p, float),
                                    np.eye(3).flatten(), np.array(cor, np.float32))
                scn.geoms[scn.ngeom].label = ""             # initGeom não limpa o rótulo
                scn.ngeom += 1
        esf = mujoco.mjtGeom.mjGEOM_SPHERE
        for p in self.ref:                                  # referência (verde)
            geom(esf, [0.012, 0, 0], p, [0.11, 0.62, 0.46, 0.9])
        for p in self.trilha[-1500:]:                       # caminho percorrido (laranja)
            geom(esf, [0.007, 0, 0], p, [0.85, 0.35, 0.19, 0.9])
        geom(esf, [0.035, 0, 0], pos, [0.85, 0.35, 0.19, 0.4])
        if scn.ngeom < scn.maxgeom:                         # seta no eixo do empuxo (z do corpo)
            zb = self.dr.xmat[self.corpo].reshape(3, 3)[:, 2]
            mujoco.mjv_connector(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_ARROW, 0.012, pos, pos + 0.25 * zb)
            scn.geoms[scn.ngeom].rgba[:] = [0.50, 0.47, 0.87, 1.0]
            scn.geoms[scn.ngeom].label = ""
            scn.ngeom += 1
        img = np.ascontiguousarray(self.r.render())
        qimg = QImage(img.data, img.shape[1], img.shape[0], 3 * img.shape[1], QImage.Format_RGB888)
        self.setPixmap(QPixmap.fromImage(qimg).scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def mousePressEvent(self, e):
        self._arraste = e.position()

    def mouseMoveEvent(self, e):
        if self._arraste is not None:
            d = e.position() - self._arraste
            self.cam.azimuth -= 0.3 * d.x(); self.cam.elevation = float(np.clip(self.cam.elevation - 0.3 * d.y(), -89, 89))
            self._arraste = e.position()

    def mouseReleaseEvent(self, e):
        self._arraste = None

    def wheelEvent(self, e):
        self.cam.distance *= 0.9 if e.angleDelta().y() > 0 else 1.1


# ---------------------------------------------------------------------------------------------
class Sinais(QObject):
    log = Signal(str)
    figura = Signal(object, object)          # Figure, arquivo do documento (ou None)
    modelo = Signal(object, int, object, str)   # MjModel, corpo, pontos da referência, tipo de modelo
    fim = Signal()


class Janela(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Controle de trajetória do Crazyflie — simulador")
        self.resize(1700, 1000)
        self.s = Sinais()
        self.s.log.connect(self._log)
        self.s.figura.connect(self._mostrar_figura)
        self.s.modelo.connect(lambda *a: self.vista.definir(*a))
        self.s.fim.connect(self._fim)
        self.fonte = None                    # função que devolve o qpos a desenhar
        self.ensaios, self.voos = [], {}
        self.cancelar = threading.Event()

        # Esquerda: botões
        botoes = QWidget(); col = QVBoxLayout(botoes)
        self.todos = []

        def grupo(titulo, itens):
            g = QGroupBox(titulo); v = QVBoxLayout(g)
            for rotulo, acao in itens:
                b = QPushButton(rotulo); b.clicked.connect(acao); v.addWidget(b); self.todos.append(b)
            col.addWidget(g)
        grupo("Análises do documento (modelo em Python)",
              [(t, (lambda _=False, n=n: self.analise(n))) for n, (t, *_r) in analises.ANALISES.items()])
        grupo("MuJoCo (corpo rígido completo)",
              [(cfg["titulo"], (lambda _=False, n=n: self.mujoco([n]))) for n, cfg in planta_mujoco.MALHA_FECHADA.items()]
              + [("Degraus nos motores (malha aberta)", lambda: self.mujoco(list(planta_mujoco.MOTORES)))])
        grupo("Firmware emulado (malha externa a 50 Hz)",
              [(f"Modelo × emulado: {n}", (lambda _=False, n=n: self.emulado(n)))
               for n in ["hover", "degrau", "circulo", "oito", "waypoints"]])
        grupo("CrazySim (firmware real)",
              [(cfg["titulo"], (lambda _=False, n=n: self.crazysim([n]))) for n, cfg in crazysim.TESTES.items()]
              + [("As 4 perturbações (figura do documento)", lambda: self.crazysim(crazysim.PERTURBACOES)),
                 ("Instalar / compilar o CrazySim", self.instalar)])
        col.addStretch()
        rolagem = QScrollArea(); rolagem.setWidget(botoes); rolagem.setWidgetResizable(True); rolagem.setMinimumWidth(360)

        # Centro: cena e controles
        self.vista = Vista()
        self.velocidade = QComboBox(); self.velocidade.addItems(["1×", "2×", "5×", "máximo"])
        self.salvar = QCheckBox("Salvar a figura em documentos/trajetoria/figures")
        self.parar = QPushButton("Parar"); self.parar.setEnabled(False); self.parar.clicked.connect(self._parar)
        linha = QHBoxLayout(); linha.addWidget(QLabel("Velocidade (MuJoCo):")); linha.addWidget(self.velocidade)
        linha.addWidget(self.parar); linha.addStretch()
        centro = QWidget(); cv = QVBoxLayout(centro); cv.addWidget(self.vista, 1); cv.addLayout(linha); cv.addWidget(self.salvar)

        # Direita: gráficos
        self.area_fig = QWidget(); self.lay_fig = QVBoxLayout(self.area_fig)
        self.canvas = None
        self._mostrar_figura(Figure(), None)

        topo = QSplitter(); topo.addWidget(rolagem); topo.addWidget(centro); topo.addWidget(self.area_fig)
        topo.setSizes([360, 520, 820])
        self.texto = QPlainTextEdit(); self.texto.setReadOnly(True)
        self.texto.setStyleSheet("font-family: monospace; font-size: 11px;")
        vert = QSplitter(Qt.Vertical); vert.addWidget(topo); vert.addWidget(self.texto); vert.setSizes([700, 250])
        self.setCentralWidget(vert)

        self.timer = QTimer(self); self.timer.timeout.connect(self._quadro); self.timer.start(QUADRO_MS)

    # ------------------------------------------------------------------ utilidades
    def _log(self, texto):
        self.texto.appendPlainText(texto)

    def _mostrar_figura(self, fig, arquivo):
        if self.canvas is not None:
            self.lay_fig.removeWidget(self.canvas); self.lay_fig.removeWidget(self.barra)
            self.canvas.deleteLater(); self.barra.deleteLater()
        fig.set_layout_engine("tight")
        self.canvas = FigureCanvasQTAgg(fig); self.barra = NavigationToolbar2QT(self.canvas, self)
        self.lay_fig.addWidget(self.barra); self.lay_fig.addWidget(self.canvas)
        self.canvas.draw_idle()
        if arquivo and self.salvar.isChecked():
            fig.savefig(FIGURAS / arquivo, dpi=130)
            self._log(f"   figura salva: documentos/trajetoria/figures/{arquivo}")

    def _ocupado(self, sim):
        for b in self.todos:
            b.setEnabled(not sim)
        self.parar.setEnabled(sim)
        if sim:
            self.cancelar.clear()

    def _fim(self):
        self._ocupado(False)

    def _parar(self):
        self.cancelar.set()

    def _em_thread(self, fn):
        """Roda fn numa thread; erros vão para o texto; no fim libera os botões."""
        self._ocupado(True)

        def alvo():
            try:
                fn()
            except Exception as erro:
                self.s.log.emit(f"ERRO: {erro}\n{traceback.format_exc()}")
            finally:
                self.s.fim.emit()
        threading.Thread(target=alvo, daemon=True).start()

    def _quadro(self):
        if self.ensaios:
            self._avancar_mujoco()
        if self.fonte is not None:
            self.vista.desenhar(self.fonte())

    # ------------------------------------------------------------------ análises
    def analise(self, nome):
        titulo, fn, arquivo, tamanho = analises.ANALISES[nome]
        self._log(f"\n== {titulo} ==")

        def tarefa():
            fig = Figure(figsize=tamanho)
            fn(fig, log=self.s.log.emit)
            self.s.figura.emit(fig, arquivo)
        self._em_thread(tarefa)

    def emulado(self, nome):
        self._log(f"\n== Modelo × firmware emulado: {nome} ==")

        def tarefa():
            resultados, x_ref = firmware.comparar(nome, log=self.s.log.emit)
            fig = Figure(figsize=(14, 4))
            firmware.figura_comparacao(fig, nome, resultados, x_ref)
            self.s.figura.emit(fig, f"lqr_{nome}.png" if nome == "oito" else None)
        self._em_thread(tarefa)

    # ------------------------------------------------------------------ MuJoCo
    def mujoco(self, nomes):
        self._ocupado(True)
        self.fila, self.feitos = list(nomes), []
        self._proximo_ensaio()

    def _proximo_ensaio(self):
        nome = self.fila.pop(0)
        self._log(f"\n== MuJoCo: {nome} ==")
        try:
            en = planta_mujoco.Ensaio(nome)
        except Exception as erro:
            self._log(f"ERRO: {erro}"); self.fila = []; self._ocupado(False); return
        self.vista.definir(en.m, en.m.body("cf2").id, en.ref_pts, "menagerie")
        self.fonte = lambda: en.d.qpos
        self.ensaios = [en]

    def _avancar_mujoco(self):
        en = self.ensaios[0]
        fator = {"1×": 1, "2×": 2, "5×": 5}.get(self.velocidade.currentText(), 50)
        en.passo(int(fator * QUADRO_MS / 1000 / planta_mujoco.DT))
        if self.cancelar.is_set():
            self.ensaios, self.fila = [], []
            self._log("   Interrompido."); self._ocupado(False); return
        if not en.terminado:
            return
        self.feitos.append(en); self.ensaios = []
        if self.fila:
            self._proximo_ensaio(); return
        feitos = self.feitos
        if feitos[0].motores:
            fig = Figure(figsize=(14, 3.6))
            planta_mujoco.figura_motores(fig, feitos, log=self._log)
            self.s.figura.emit(fig, "mujoco_degrau_motores.png"); self._ocupado(False)
        else:
            def tarefa():
                fig = Figure(figsize=(13, 3.4))
                planta_mujoco.figura_malha_fechada(fig, feitos[0], log=self.s.log.emit)
                self.s.figura.emit(fig, None)
            self._em_thread(tarefa)

    # ------------------------------------------------------------------ CrazySim
    def instalar(self):
        self._log("\n== Instalando o CrazySim ==")
        self._em_thread(lambda: crazysim.instalar(log=self.s.log.emit))

    def crazysim(self, nomes):
        def tarefa():
            voos = []
            for nome in nomes:
                if self.cancelar.is_set():
                    break
                cfg = crazysim.TESTES[nome]
                self.s.log.emit(f"\n== CrazySim: {cfg['titulo']} ==")
                sim = crazysim.Simulador(massa=cfg.get("massa"), log=self.s.log.emit)
                try:
                    self.s.modelo.emit(sim.m, sim.agente._body_id, trajetoria(cfg["traj"], 0.04, cfg.get("dur", 6))[1], "crazysim")
                    self.fonte = lambda: sim.pose()[0]
                    v = crazysim.voar(nome, sim, log=self.s.log.emit, cancelar=self.cancelar)
                finally:
                    self.fonte = None
                    sim.fechar()
                self.voos[nome] = v; voos.append(v)
                self.s.log.emit(crazysim.resumo(v))
            if not voos:
                return
            if len(voos) > 1 or "pert" in crazysim.TESTES[voos[0]["nome"]] or voos[0]["nome"] == "massa":
                fig = Figure(figsize=(13, 3.0 * len(voos)))
                crazysim.figura_perturbacoes(fig, voos)
                self.s.figura.emit(fig, "crazysim_perturbacoes.png" if nomes == crazysim.PERTURBACOES else None)
            else:
                v = voos[0]
                resultados, x_ref = firmware.comparar(crazysim.TESTES[v["nome"]]["traj"], log=self.s.log.emit,
                                                      voo_crazysim=(v["t"], v["X"], v["x_ref"]))
                fig = Figure(figsize=(14, 4))
                firmware.figura_comparacao(fig, v["nome"], resultados, x_ref)
                self.s.figura.emit(fig, "crazysim_oito.png" if v["nome"] == "oito" else None)
        self._em_thread(tarefa)


    def closeEvent(self, e):
        self.cancelar.set()                  # um voo em andamento pousa e fecha o firmware
        super().closeEvent(e)


def main():
    app = QApplication(sys.argv)
    j = Janela(); j.show()
    sys.exit(app.exec())
