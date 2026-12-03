"""Visualizador MuJoCo num processo próprio, para o desenho não roubar tempo da física.

O processo da simulação grava qpos e uma linha de texto em memória partilhada; este processo lê,
desenha o rasto de cada drone e mostra o texto. Lançado por SimuladorMulti.abrir_janela().
"""
import sys
import time
from multiprocessing import shared_memory

import mujoco
import mujoco.viewer
import numpy as np

CORES = [(0.17, 0.47, 0.84, 1), (1.0, 0.5, 0.05, 1), (0.17, 0.63, 0.17, 1)]   # A1 azul, A2 laranja, A3 verde
TEXTO_MAX = 1024


def principal(modelo: str, nome_qpos: str, nome_texto: str, corpos: list[int]) -> None:
    m = mujoco.MjModel.from_binary_path(modelo)
    d = mujoco.MjData(m)
    shm_q, shm_t = shared_memory.SharedMemory(nome_qpos), shared_memory.SharedMemory(nome_texto)
    qpos = np.ndarray((m.nq,), np.float64, shm_q.buf)
    rasto = [None] * len(corpos)
    with mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as v:
        with v.lock():
            c = v.cam
            c.type, c.azimuth, c.elevation, c.distance = mujoco.mjtCamera.mjCAMERA_FREE, -90.0, -25.0, 4.5
            c.lookat[:] = [1.0, 0.0, 0.8]
        while v.is_running():
            with v.lock():
                d.qpos[:] = qpos
                mujoco.mj_forward(m, d)
                scn = v.user_scn
                for i, b in enumerate(corpos):
                    p = d.xpos[b].copy()
                    if rasto[i] is not None and np.linalg.norm(p - rasto[i]) >= 0.01:
                        if scn.ngeom >= scn.maxgeom:   # shortcut: o rasto recomeça quando enche; anel se os voos crescerem
                            scn.ngeom = 0
                        g = scn.geoms[scn.ngeom]
                        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9),
                                            np.array(CORES[i % len(CORES)], np.float32))
                        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.006, rasto[i], p)
                        scn.ngeom += 1
                    if rasto[i] is None or np.linalg.norm(p - rasto[i]) >= 0.01:
                        rasto[i] = p
            texto = bytes(shm_t.buf).split(b"\0", 1)[0].decode("utf-8", "replace")
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                         "MEIA (simulação)", texto))
            v.sync()
            time.sleep(1 / 30)
    shm_q.close(); shm_t.close()


if __name__ == "__main__":
    principal(sys.argv[1], sys.argv[2], sys.argv[3], [int(b) for b in sys.argv[4:]])
