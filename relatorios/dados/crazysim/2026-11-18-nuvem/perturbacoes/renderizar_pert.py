"""Vídeo de um teste de perturbação do CrazySim (poses verdadeiras a 60 Hz + CSV do LQR).

Uso: python renderizar_pert.py <rotulo>      (lê work/pert/<rotulo>/{poses.npz, voo.csv})
Laranja: caminho percorrido. Verde: referência. Vermelho: força do empurrão ou direção do vento.
Mostra só o trecho em que o LQR está no comando.
"""
import json
import glob
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
import imageio.v2 as imageio
import mujoco
import numpy as np

SIM = "/home/claude/cs/CrazySim/crazyflie-firmware/tools/crazyflie-simulation/simulator_files/mujoco"
sys.path.insert(0, SIM)
sys.argv_backup, sys.argv = sys.argv, sys.argv[:1]
import crazysim  # noqa: E402  (só para montar o mesmo modelo)
sys.argv = sys.argv_backup

nome = sys.argv[1]
OUT = f"/home/claude/cs/work/pert/{nome}"

# --- dados -------------------------------------------------------------------------------
poses = np.load(f"{OUT}/poses.npz")
t_pert = float(poses["t_pert"])
cfg = None
if os.path.exists(f"{OUT}/gatilho.json"):
    cfg = json.load(open(f"{OUT}/gatilho.json"))
t_sim, qpos = poses["t"], poses["qpos"]
csv = f"{OUT}/voo.csv"
log = np.genfromtxt(csv, delimiter=",", names=True)
t_lqr, p_lqr = log["t"], np.column_stack([log["x"], log["y"], log["z"]])
p_ref = np.column_stack([log["x_ref"], log["y_ref"], log["z_ref"]])

# Alinha o relógio do CSV (começa quando o LQR assume) com o do simulador:
# procura o atraso τ e a origem c que melhor fazem pos_sim(t + τ) = pos_csv(t) + c.
pos_sim = qpos[:, 0:3]
melhor = None
# O simulador pode rodar um pouco mais devagar que o relógio (fator de tempo real < 1),
# então também se procura a escala s em t_sim = τ + s·t.
for s in np.arange(0.70, 1.051, 0.01):
    for tau in np.arange(0, max(t_sim[-1] - s * t_lqr[-1], 0.01), 0.02):
        ps = np.column_stack([np.interp(tau + s * t_lqr, t_sim, pos_sim[:, i]) for i in range(3)])
        n5 = len(p_lqr) // 5  # alinha pelo trecho antes da perturbação
        c = (ps - p_lqr)[:n5].mean(0)
        custo = np.mean(np.sum((ps - p_lqr - c) ** 2, 1)[:n5])
        if melhor is None or custo < melhor[0]:
            melhor = (custo, tau, c, s)
_, tau, origem, escala = melhor
print(f"escala de tempo sim/relógio = {escala:.2f}")
ref_mundo = p_ref + origem
print(f"LQR assume em t_sim = {tau:.2f} s; origem {np.round(origem, 3)}; resíduo {np.sqrt(melhor[0])*1000:.1f} mm")

# --- modelo e câmera -------------------------------------------------------------------------
params = crazysim.MOTOR_PARAMS["cf2x_L250"]
modelo = crazysim._build_spec_multi_safe(os.path.join(SIM, crazysim.MODEL_PATHS["cf2x_L250"]), [(0.0, 0.0)], params)
dados = mujoco.MjData(modelo)
W, H, FPS = 1280, 720, 30
modelo.vis.global_.offwidth, modelo.vis.global_.offheight = W, H
r = mujoco.Renderer(modelo, H, W)
cam = mujoco.MjvCamera()
cam.lookat[:] = [ref_mundo[:, 0].mean(), ref_mundo[:, 1].mean(), 0.95]
extensao = max(np.ptp(ref_mundo[:, 0]), np.ptp(ref_mundo[:, 1]), 0.6)
cam.distance, cam.azimuth, cam.elevation = 0.6 + 0.9 * extensao, 215.0, -22.0


def segmento(cena, a, b, cor, raio):
    if cena.ngeom >= cena.maxgeom:
        return
    g = cena.geoms[cena.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(cor, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, raio, a, b)
    cena.ngeom += 1


ref_pts = ref_mundo[::4]
quadros = []
rastro = []
t_fim = tau + escala * t_lqr[-1]


def seta(cena, base, vetor, cor, raio=0.008):
    if cena.ngeom >= cena.maxgeom or np.linalg.norm(vetor) < 1e-6:
        return
    g = cena.geoms[cena.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), np.array(cor, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, raio, base, base + vetor)
    cena.ngeom += 1


for tq in np.arange(tau - 0.3, t_fim + 0.3, 1 / FPS):
    i = min(np.searchsorted(t_sim, tq), len(t_sim) - 1)
    dados.qpos[:] = qpos[i]
    mujoco.mj_forward(modelo, dados)
    p = dados.qpos[0:3].copy()
    if not rastro or np.linalg.norm(p - rastro[-1]) > 0.01:
        rastro.append(p)
    r.update_scene(dados, cam)
    cena = r.scene
    for a, b in zip(ref_pts[:-1], ref_pts[1:]):
        segmento(cena, a, b, [0.11, 0.62, 0.46, 0.55], 0.004)
    for a, b in zip(rastro[:-1], rastro[1:]):
        segmento(cena, a, b, [1.0, 0.35, 0.05, 1.0], 0.006)
    if cfg and t_pert > 0 and tq >= t_pert:
        vermelho = [0.89, 0.29, 0.28, 1.0]
        if cfg["tipo"] == "empurrao" and tq < t_pert + cfg["dur"]:
            f = np.array(cfg["f"], float)
            seta(cena, p - 2.5 * f / np.linalg.norm(f) * 0.1, 2.5 * f / np.linalg.norm(f) * 0.1 * 0.9, vermelho)
        elif cfg["tipo"] == "vento" and np.linalg.norm(cfg["v"]) > 0:
            v = np.array(cfg["v"], float) / np.linalg.norm(cfg["v"])
            for dz in (-0.06, 0.0, 0.06):
                seta(cena, p - 0.30 * v + [0, 0.12, dz], 0.18 * v, vermelho, 0.004)
    quadros.append(r.render().copy())
r.close()
arq = f"{OUT}/video_{nome}.mp4"
print(f"perturbação em t_sim = {t_pert:.2f} s ({(t_pert - tau) / escala:.2f} s após o LQR assumir)")
imageio.mimwrite(arq, quadros, fps=FPS, quality=7, macro_block_size=8)
print(f"{len(quadros)} quadros → {arq}")
