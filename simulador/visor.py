"""Janela MuJoCo da formação: só desenha, não simula.

Cada drone do SimuladorEmProcesso roda a sua física num processo à parte e publica a pose (posição e quatérnio,
7 números) numa memória compartilhada, de dentro do laço da física, a cada PASSOS_VISOR passos (200 Hz). Esta
janela junta todos na mesma cena do CrazySim, com o rastro de cada drone e as estações Lighthouse da sala.
No macOS a janela exige o mjpython, por isso é um programa à parte:

    mjpython -m simulador.visor <memória> <spawn em JSON> [estações .yaml]

Quem abre (pela função abrir) é SimuladorEmProcesso(visor=True). Com VISOR_FPS=1 no ambiente, imprime no fim
quadros/s e poses/s.

Quadro desenha a mesma cena fora da tela e devolve a imagem (o `ver` do estagio a mostra no painel do drone real).
Sem placa de vídeo com OpenGL (o Mac de 2026-12-04 tem uma NVIDIA sem driver: "invalid pixel format"), usa o
renderizador por software da Apple.
"""
import json
import os
import sys
import time
from collections import deque
from multiprocessing import resource_tracker, shared_memory

import numpy as np

CAMPOS = 7                           # x, y, z, qw, qx, qy, qz
PASSOS_VISOR = 5                     # passos de 1 ms entre publicações da pose (200 Hz)
QUADROS = 60.0                       # quadros/s da janela
RASTRO = 150                         # pontos do rastro de cada drone
QUADROS_POR_PONTO = 4                # um ponto do rastro a cada 4 quadros: ~10 s de rastro
CORES = [(0.85, 0.35, 0.19, 1), (0.16, 0.47, 0.84, 1), (0.11, 0.62, 0.46, 1)]


def abrir(nome, spawn, estacoes=None):
    """Abre a janela num processo à parte (no macOS, pelo mjpython do .venv) e devolve o Popen.
    estacoes: arquivo .yaml das estações; sem ele, as do simulador (simulador/lighthouse_sala.yaml)."""
    import subprocess
    from pathlib import Path
    mjpython = Path(sys.executable).parent / "mjpython"
    interprete = str(mjpython) if sys.platform == "darwin" and mjpython.exists() else sys.executable
    return subprocess.Popen([interprete, "-m", "simulador.visor", nome, json.dumps([list(map(float, s)) for s in spawn])]
                            + ([str(estacoes)] if estacoes else []), cwd=Path(__file__).resolve().parent.parent)


def tamanho(n):
    """Bytes da memória: n poses e, no fim, o passo da última publicação (o visor sabe se a física parou)."""
    return 8 * (n * CAMPOS + 1)


def poses(memoria, n):
    return np.ndarray((n * CAMPOS + 1,), dtype=np.float64, buffer=memoria.buf)


def _cena(cena, estacoes, rastros, mujoco, inicio=0, raio=0.004):
    """Refaz os objetos extras (as estações e o rastro de cada drone) a partir de geoms[inicio]."""
    cena.ngeom = inicio

    def novo(tipo, tamanho, pos, rot, cor):
        if cena.ngeom >= cena.maxgeom:
            return None
        g = cena.geoms[cena.ngeom]
        mujoco.mjv_initGeom(g, tipo, tamanho, pos, rot, cor)
        cena.ngeom += 1
        return g

    for bs in estacoes.ids:                                         # estações: caixas pretas no teto
        novo(mujoco.mjtGeom.mjGEOM_BOX, np.full(3, 0.04), estacoes.origens[bs], estacoes.rotacoes[bs].ravel(),
             np.array([0.1, 0.1, 0.1, 1.0]))
    for i, rastro in enumerate(rastros):
        cor = np.array(CORES[i % len(CORES)], float)
        pts = list(rastro)
        for a, b in zip(pts[:-1], pts[1:]):
            g = novo(mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), cor)
            if g is None:
                return
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, raio, a, b)


def _contexto_software():
    """No macOS, troca o contexto OpenGL do mujoco.Renderer pelo renderizador por software da Apple (sem
    aceleração nem multisample, que são o que a placa sem driver recusa)."""
    import ctypes

    import mujoco.cgl as mcgl
    from mujoco.cgl import cgl
    from mujoco.rendering.classic import renderer
    A, P = cgl.CGLPixelFormatAttribute, cgl.CGLOpenGLProfile
    GENERICO_FLOAT = 0x00020400                                     # kCGLRendererGenericFloatID

    class Software(mcgl.GLContext):
        def __init__(self, _largura, _altura):
            valores = (A.CGLPFAOpenGLProfile, P.CGLOGLPVersion_Legacy, A.CGLPFAColorSize, 24, A.CGLPFAAlphaSize, 8,
                       A.CGLPFADepthSize, 24, A.CGLPFAStencilSize, 8, A.CGLPFARendererID, GENERICO_FLOAT, 0)
            self._pix, n = cgl.CGLPixelFormatObj(), cgl.GLint()
            cgl.CGLChoosePixelFormat((ctypes.c_int * len(valores))(*valores), ctypes.byref(self._pix), ctypes.byref(n))
            self._context = cgl.CGLContextObj()
            cgl.CGLCreateContext(self._pix, 0, ctypes.byref(self._context))
    renderer.gl_context.GLContext = Software


class Quadro:
    """A cena do CrazySim (modelo cf2x_L250, estações, rastro) desenhada fora da tela, para um drone só.
    imagem(posicao, quaternio, empuxo, dt) põe o drone na pose, gira as hélices com o empuxo e devolve RGB."""
    GIRO_MAX = 2 * np.pi * 4                                        # rad/s das hélices com empuxo máximo (visível)

    def __init__(self, arquivo_estacoes=None, largura=480, altura=360):
        import mujoco
        from .crazysim import MODELO_CF, _crazysim
        from .lighthouse import Estacoes
        cs = _crazysim()
        self.mujoco = mujoco
        self.m = m = cs._build_spec_multi_safe(os.path.join(cs._HERE, cs.MODEL_PATHS[MODELO_CF]), [(0.0, 0.0)],
                                               cs.MOTOR_PARAMS[MODELO_CF])
        m.vis.headlight.ambient[:] = 0.45                            # sem sombras a cena fica escura
        self.d = mujoco.MjData(m)
        self.endereco = m.jnt_qposadr[m.body("cf0_drone").jntadr[0]]
        self.helices = [(m.body(f"cf0_prop{i}").id, m.body_quat[m.body(f"cf0_prop{i}").id].copy(),
                         1 if i % 2 == 0 else -1) for i in range(4)]   # motores 0 e 2 anti-horários (CrazySim)
        self.angulo = 0.0
        self.estacoes = Estacoes(arquivo_estacoes) if arquivo_estacoes else Estacoes()
        self.rastro = deque(maxlen=RASTRO)
        try:
            self.r = mujoco.Renderer(m, altura, largura)
        except Exception:
            if sys.platform != "darwin":
                raise
            _contexto_software()
            self.r = mujoco.Renderer(m, altura, largura)
        self.cam = mujoco.MjvCamera()
        self.cam.azimuth, self.cam.elevation, self.cam.distance = -135.0, -25.0, 0.6

    def trocar_estacoes(self, arquivo):
        from .lighthouse import Estacoes
        self.estacoes = Estacoes(arquivo)

    def imagem(self, posicao, quaternio, empuxo=0.0, dt=0.1):
        mj, m, d = self.mujoco, self.m, self.d
        d.qpos[self.endereco:self.endereco + CAMPOS] = np.concatenate([posicao, quaternio])
        self.angulo += self.GIRO_MAX * min(max(empuxo, 0.0) / 65535, 1.0) * dt
        for corpo, q0, sentido in self.helices:
            giro = np.array([np.cos(self.angulo * sentido / 2), 0.0, 0.0, np.sin(self.angulo * sentido / 2)])
            mj.mju_mulQuat(m.body_quat[corpo], q0, giro)
        mj.mj_kinematics(m, d)
        if not self.rastro or np.linalg.norm(self.rastro[-1] - posicao) > 0.005:
            self.rastro.append(np.array(posicao, float))
        self.cam.lookat[:] = posicao
        self.r.update_scene(d, self.cam)
        for flag in (mj.mjtRndFlag.mjRND_SHADOW, mj.mjtRndFlag.mjRND_REFLECTION, mj.mjtRndFlag.mjRND_SKYBOX):
            self.r.scene.flags[flag] = False                         # o que mais pesa no renderizador por software
        _cena(self.r.scene, self.estacoes, [self.rastro], mj, inicio=self.r.scene.ngeom, raio=0.002)
        return self.r.render()

    def fechar(self):
        self.r.close()


def main(nome, spawn, arquivo_estacoes=None):
    import mujoco
    import mujoco.viewer

    from .crazysim import MODELO_CF, _crazysim
    from .lighthouse import Estacoes

    cs = _crazysim()
    n = len(spawn)
    m = cs._build_spec_multi_safe(os.path.join(cs._HERE, cs.MODEL_PATHS[MODELO_CF]), [tuple(s) for s in spawn],
                                  cs.MOTOR_PARAMS[MODELO_CF])
    d = mujoco.MjData(m)
    enderecos = [m.jnt_qposadr[m.body(f"cf{i}_drone").jntadr[0]] for i in range(n)]

    memoria = shared_memory.SharedMemory(name=nome)
    resource_tracker.unregister(memoria._name, "shared_memory")      # quem cria a memória é quem a apaga
    p = poses(memoria, n)
    estacoes = Estacoes(arquivo_estacoes) if arquivo_estacoes else Estacoes()
    rastros = [deque(maxlen=RASTRO) for _ in range(n)]
    medir = bool(os.environ.get("VISOR_FPS"))

    with mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as v:
        with v.lock():
            # sombras, reflexos e céu são o que mais pesa na placa de vídeo; as flags do user_scn valem para a cena
            for flag in (mujoco.mjtRndFlag.mjRND_SHADOW, mujoco.mjtRndFlag.mjRND_REFLECTION,
                         mujoco.mjtRndFlag.mjRND_SKYBOX):
                v.user_scn.flags[flag] = 0
            v.cam.azimuth, v.cam.elevation, v.cam.distance = -135.0, -25.0, 3.5
            v.cam.lookat[:] = [0.0, 0.3, 0.4]
            _cena(v.user_scn, estacoes, rastros, mujoco)
        passo, parado_desde, k, novas, inicio = -1.0, time.time(), 0, 0, time.perf_counter()
        while v.is_running():
            t0 = time.perf_counter()
            agora = p.copy()
            if agora[-1] != passo:
                passo, parado_desde = agora[-1], time.time()
                novas += 1
            elif time.time() - parado_desde > 3.0:                  # a física fechou: fecha também
                break
            ponto = k % QUADROS_POR_PONTO == 0
            with v.lock():
                for i, q in enumerate(enderecos):
                    pose = agora[i * CAMPOS:(i + 1) * CAMPOS]
                    if np.any(pose[3:]):                            # já publicou
                        d.qpos[q:q + CAMPOS] = pose
                        if ponto:
                            rastros[i].append(pose[:3].copy())
                mujoco.mj_kinematics(m, d)                          # só a pose: nada de dinâmica aqui
                if ponto:
                    _cena(v.user_scn, estacoes, rastros, mujoco)
            v.sync()
            k += 1
            time.sleep(max(0.0, 1 / QUADROS - (time.perf_counter() - t0)))
        if medir:
            duracao = time.perf_counter() - inicio
            print(f"visor: {k / duracao:.0f} quadros/s, pose nova em {100 * novas / max(k, 1):.0f} % deles", flush=True)
    memoria.close()


if __name__ == "__main__":
    main(sys.argv[1], json.loads(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else None)
