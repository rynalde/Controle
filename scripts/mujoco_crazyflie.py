"""Testes do controle de trajetória do Crazyflie no MuJoCo 4.

Planta: modelo oficial do MuJoCo Menagerie (modelos/bitcraze_crazyflie_2, licença Apache 2.0),
com corpo rígido completo, arrasto do ar (density/viscosity do modelo) e colisão com o chão.
Ajustes feitos aqui, para bater com o documento (Tabela 1):
  - massa 27 g → 30 g (Crazyflie 2.1 + Lighthouse Deck), inércia escalada na mesma proporção;
  - empuxo máximo 0,35 N → 0,58 N (o README do Menagerie diz que os limites são arbitrários);
  - torques em N·m (gear = 1), limitados a ±0,0094 N·m (rolagem/arfagem) e ±0,004 N·m (guinada),
    estimados de 2·d·F_max/2 com d = 46/√2 mm e da razão torque/empuxo do firmware.

Controlador: o mesmo dos scripts em Python (traj_comum.py): LQR discreto a 500 Hz (= passo do
MuJoCo, 2 ms), referência por planicidade diferencial, u = u_ref − Kd (x − x_ref).
Conversão para o MuJoCo: empuxo F = m·u1; torque τ = J·(u2, u3, u4) + ω × Jω.
Referencial: o do Bitcraze (x frente, y esquerda, z cima), que é também o do MuJoCo; não há conversão.

Rode (na raiz do repositório Controle):
  uv run --python 3.12 --with "mujoco==4.0.1" --with numpy --with scipy --with control --with matplotlib \
      --with imageio --with imageio-ffmpeg python scripts/mujoco_crazyflie.py [teste ...]
  ... python scripts/mujoco_crazyflie.py --viewer circulo      # janela interativa (seu computador)
Testes em malha aberta (degrau na rotação dos motores): motores (= motores_095 … motores_110 e motores_rolagem)
Testes em malha fechada: degrau degrau_grande degrau_grande_sat circulo oito waypoints robustez
"""
import argparse
import os
import time
from pathlib import Path

import numpy as np

import mujoco
import control
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from traj_comum import (G, M, KF, OMEGA_MAX, omega, U1_MAX, circulo, oito, waypoints, referencia, pesos, matrizes,
                        simular, erro_pos)

REPO = Path(__file__).resolve().parent.parent
MODELO = REPO / "modelos" / "bitcraze_crazyflie_2" / "scene.xml"
SAIDA = REPO / "dados" / "mujoco_crazyflie"
DT = 0.002                       # s, passo do MuJoCo = período do controlador (500 Hz)
TAU_XY, TAU_Z = 0.0094, 0.004    # N·m, limites de torque
L_BRACO = 0.046                  # m, centro de massa ao rotor (Tabela 1)
D_BRACO = L_BRACO / np.sqrt(2)   # m, projeção do braço em x e em y (configuração em X)
KAPPA = 0.0069929                # m, razão torque de reação / empuxo (THRUST2TORQUE do firmware)
# Alocação do Crazyflie (numeração da Bitcraze): M1 frente-direita, M2 trás-direita,
# M3 trás-esquerda, M4 frente-esquerda; M2 e M4 giram no sentido horário.
MIXER = np.array([[1, 1, 1, 1],
                  [-D_BRACO, -D_BRACO, D_BRACO, D_BRACO],     # τx = Σ y_i F_i
                  [-D_BRACO, D_BRACO, D_BRACO, -D_BRACO],     # τy = −Σ x_i F_i
                  [-KAPPA, KAPPA, -KAPPA, KAPPA]])            # τz: reação dos rotores
W_HOVER = float(omega(G))        # rad/s, ≈ 1863


# ---------------------------------------------------------------------------------------------
# Modelo e ganho
# ---------------------------------------------------------------------------------------------
def carregar(eficiencia=1.0):
    s = mujoco.MjSpec.from_file(str(MODELO))
    b = s.body("cf2")
    fator = M / b.mass
    b.mass = M
    b.inertia = np.asarray(b.inertia) * fator
    a = s.actuator("body_thrust")
    a.ctrlrange = [0.0, U1_MAX * M]
    a.gear = [0, 0, eficiencia, 0, 0, 0]                 # eficiencia < 1 simula bateria fraca
    for nome, k, tmax in [("x_moment", 3, TAU_XY), ("y_moment", 4, TAU_XY), ("z_moment", 5, TAU_Z)]:
        g = [0.0] * 6; g[k] = 1.0
        act = s.actuator(nome); act.gear = g; act.ctrlrange = [-tmax, tmax]
    s.option.timestep = DT
    s.visual.global_.offwidth = 1280; s.visual.global_.offheight = 720
    m = s.compile()
    J = np.diag(m.body_inertia[m.body("cf2").id])
    return m, J


def ganho_discreto():
    A, B, _ = matrizes(); Q, R = pesos()
    sd = control.c2d(control.ss(A, B, np.eye(12), 0), DT, method="zoh")
    return np.asarray(control.dlqr(sd.A, sd.B, Q * DT, R * DT)[0])


# ---------------------------------------------------------------------------------------------
# Estado e atuação: o MuJoCo usa o mesmo referencial do controlador
# ---------------------------------------------------------------------------------------------
def estado(d):
    """Estado de 12 componentes [p, v, φ θ ψ, φ̇ θ̇ ψ̇] a partir do MuJoCo.
    O MuJoCo dá a orientação em quatérnio e a velocidade angular no corpo (p, q, r);
    os ângulos de Euler (ZYX) e suas derivadas são calculados aqui."""
    w, qx, qy, qz = d.qpos[3:7]
    p, q, r = d.qvel[3:6]
    phi = np.arctan2(2 * (w * qx + qy * qz), 1 - 2 * (qx**2 + qy**2))
    th = np.arcsin(np.clip(2 * (w * qy - qz * qx), -1, 1))
    psi = np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy**2 + qz**2))
    dphi = p + np.sin(phi) * np.tan(th) * q + np.cos(phi) * np.tan(th) * r
    dth = np.cos(phi) * q - np.sin(phi) * r
    dpsi = (np.sin(phi) * q + np.cos(phi) * r) / np.cos(th)
    return np.array([*d.qpos[0:3], *d.qvel[0:3], phi, th, psi, dphi, dth, dpsi])


def aplicar(d, u, J):
    F = M * np.clip(u[0], 0.0, U1_MAX)
    om = d.qvel[3:6]
    tau = J @ u[1:4] + np.cross(om, J @ om)
    d.ctrl[:] = [F, *tau]                           # o MuJoCo limita pelo ctrlrange


def posicionar(d, x):
    d.qpos[:] = 0; d.qvel[:] = 0
    d.qpos[0:3] = x[0:3]
    d.qpos[3] = 1.0


# ---------------------------------------------------------------------------------------------
# Testes
# ---------------------------------------------------------------------------------------------
def ponto(x, y, h, T):
    t = np.arange(0, T, 1e-3)
    return t, np.tile([x, y, h], (len(t), 1)).astype(float)


TESTES = {
    "degrau":           dict(titulo="Degrau de 20 cm em x, y e altura", ref=lambda: ponto(0.2, 0.2, 1.2, 5), x0=(0, 0, 1.0)),
    "degrau_grande":    dict(titulo="Degrau de 3 m em x, sem saturação", ref=lambda: ponto(3.0, 0, 1.0, 6), x0=(0, 0, 1.0)),
    "degrau_grande_sat": dict(titulo="Degrau de 3 m em x, erro saturado em 0,5 m", ref=lambda: ponto(3.0, 0, 1.0, 8),
                             x0=(0, 0, 1.0), e_max=0.5),
    "circulo":          dict(titulo="Círculo (r = 0,5 m, período 4 s)", ref=circulo),
    "oito":             dict(titulo="Oito (a = 0,6 m, período 6 s)", ref=oito),
    "waypoints":        dict(titulo="Waypoints (polinômios de 7ª ordem)", ref=waypoints),
    "robustez":         dict(titulo="Círculo com empuxo 10% menor", ref=circulo, eficiencia=0.9),
}


def rodar(nome, video=True, viewer=False):
    cfg = TESTES[nome]
    m, J = carregar(cfg.get("eficiencia", 1.0))
    d = mujoco.MjData(m)
    K = ganho_discreto()
    t1, p = cfg["ref"]()
    nivel = 3 if "x0" not in cfg else 1                # ponto fixo: só posição; trajetória: planicidade
    Xr1, Ur1 = referencia(t1, p, nivel)
    passo = int(round(DT / (t1[1] - t1[0])))
    Xr, Ur, t = Xr1[::passo], Ur1[::passo], t1[::passo]
    x0 = Xr[0].copy()
    if "x0" in cfg:
        x0 = np.zeros(12); x0[:3] = cfg["x0"]
    posicionar(d, x0); mujoco.mj_forward(m, d)
    e_max = cfg.get("e_max")

    X = np.zeros((len(t), 12)); U = np.zeros((len(t), 4))
    quadros, cam = [], None
    if video:
        r = mujoco.Renderer(m, 432, 576)
        cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        pts = np.vstack([Xr[:, :3], x0[None, :3]])
        lo, hi = pts.min(0), pts.max(0)
        centro = (lo + hi) / 2
        cam.lookat[:] = [centro[0], centro[1], centro[2] - 0.2]
        span = max(hi[0] - lo[0], hi[1] - lo[1], 0.5)
        plana = (hi[1] - lo[1]) > 0.3                  # trajetória no plano xy → vista de cima
        cam.distance = (1.0 + 0.9 * span) if plana else (0.6 + 0.75 * span)
        cam.azimuth = 120 if plana else 90
        cam.elevation = -55 if plana else -12
        trilha = []
    handle = mujoco.viewer.launch_passive(m, d) if viewer else None
    t_ini = time.time()
    for k in range(len(t)):
        x = estado(d)
        e = x - Xr[k]
        if e_max is not None and np.linalg.norm(e[:3]) > e_max:
            e[:3] *= e_max / np.linalg.norm(e[:3])
        u = Ur[k] - K @ e
        aplicar(d, u, J)
        X[k] = x; U[k] = u
        mujoco.mj_step(m, d)
        if video and k % int(1 / (30 * DT)) == 0:
            trilha.append(d.qpos[0:3].copy())
            r.update_scene(d, camera=cam)
            _desenhar(r.scene, Xr[::40, :3], trilha, d)
            q1 = r.render()
            r.update_scene(d, camera="track")
            q2 = r.render()
            quadros.append(np.hstack([q1, q2]))
        if handle is not None:
            with handle.lock():
                handle.user_scn.ngeom = 0
                _desenhar(handle.user_scn, Xr[::40, :3], [])
            handle.sync()
            espera = t[k] - (time.time() - t_ini)
            if espera > 0:
                time.sleep(espera)
            if not handle.is_running():
                break
    if handle is not None:
        handle.close()
    if video:
        r.close()                                      # libera o contexto OpenGL antes do próximo teste
    return dict(nome=nome, cfg=cfg, t=t, X=X, U=U, Xr=Xr, Ur=Ur, quadros=quadros, K=K, t1=t1, p=p, nivel=nivel)


def _desenhar(scn, pontos_ref, trilha, d=None):
    """Referência (verde), caminho percorrido (laranja) e, na vista geral, um marcador no drone
    com uma seta na direção do empuxo (mostra a inclinação)."""
    def geom(tipo, tam, pos, mat, cor):
        if scn.ngeom >= scn.maxgeom:
            return
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], tipo, np.asarray(tam, float), np.asarray(pos, float),
                            np.asarray(mat, float).flatten(), np.array(cor, np.float32))
        scn.ngeom += 1
    esf = mujoco.mjtGeom.mjGEOM_SPHERE
    for x, y, z in pontos_ref:
        geom(esf, [0.018 if len(pontos_ref) < 3 or np.ptp(np.asarray(pontos_ref)[:, :2]) < 1e-6 else 0.012, 0, 0], [x, y, z], np.eye(3), [0.11, 0.62, 0.46, 0.9])
    for pt in trilha:                                  # já em coordenadas do MuJoCo
        geom(esf, [0.009, 0, 0], pt, np.eye(3), [0.85, 0.35, 0.19, 0.9])
    if d is not None:
        pos = d.xpos[1].copy(); R = d.xmat[1].reshape(3, 3)
        geom(esf, [0.035, 0, 0], pos, np.eye(3), [0.85, 0.35, 0.19, 0.45])
        zb = R[:, 2]                                   # eixo do empuxo (z do corpo)
        if scn.ngeom < scn.maxgeom:
            mujoco.mjv_connector(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_ARROW, 0.012,
                                 pos, pos + 0.25 * zb)
            scn.geoms[scn.ngeom].rgba[:] = [0.50, 0.47, 0.87, 1.0]
            scn.ngeom += 1



# ---------------------------------------------------------------------------------------------
# Degrau na rotação dos motores (malha aberta, sem controlador)
# ---------------------------------------------------------------------------------------------
def forcas_motores(w):
    """Rotações ω1..ω4 [rad/s] → empuxo total e torques no corpo: F_i = k_F ω_i² e [F, τ] = MIXER·F_i."""
    u = MIXER @ (KF * np.asarray(w, float) ** 2)
    return u[0], u[1:]


DEGRAUS_MOTOR = {
    "motores_095": dict(titulo="Degrau coletivo: ω = 0,95·ω_hover", s=0.95, chao=True),
    "motores_100": dict(titulo="Degrau coletivo: ω = ω_hover", s=1.00, chao=True),
    "motores_105": dict(titulo="Degrau coletivo: ω = 1,05·ω_hover", s=1.05, chao=True),
    "motores_110": dict(titulo="Degrau coletivo: ω = 1,10·ω_hover", s=1.10, chao=True),
    "motores_rolagem": dict(titulo="Degrau diferencial: esquerda (M3, M4) +0,5%, direita (M1, M2) −0,5%", s=1.00,
                            chao=False, delta=(-0.005, -0.005, +0.005, +0.005)),
}
T_ANTES, T_DEPOIS = 0.5, 2.0       # s antes do degrau (motores parados ou em hover) e depois dele


def rodar_motores(nome, video=True):
    cfg = DEGRAUS_MOTOR[nome]
    m, _ = carregar()
    d = mujoco.MjData(m)
    d.qpos[:] = 0; d.qpos[3] = 1.0
    if cfg["chao"]:
        d.qpos[2] = 0.05                               # pousado; assenta antes do degrau
    else:
        d.qpos[2] = 1.0                                # parado no ar a 1 m
    mujoco.mj_forward(m, d)
    n = int((T_ANTES + T_DEPOIS) / DT)
    t = np.arange(n) * DT
    W = np.zeros((n, 4)); X = np.zeros((n, 12)); Z = np.zeros(n)
    quadros = []
    if video:
        r = mujoco.Renderer(m, 432, 576)
        cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0, 0, 0.6 if cfg["chao"] else 0.9]; cam.distance = 2.2; cam.azimuth = 90; cam.elevation = -8
        trilha = []
    delta = np.array(cfg.get("delta", (0, 0, 0, 0)))
    for k in range(n):
        antes = t[k] < T_ANTES
        if cfg["chao"]:
            w = np.zeros(4) if antes else np.full(4, cfg["s"] * W_HOVER)
        else:
            w = W_HOVER * (np.ones(4) + (0 if antes else 1) * delta)
        F, tau = forcas_motores(w)
        d.ctrl[:] = [F, *tau]
        W[k] = w; X[k] = estado(d); Z[k] = d.qpos[2]
        mujoco.mj_step(m, d)
        if video and k % int(1 / (30 * DT)) == 0:
            trilha.append(d.qpos[0:3].copy())
            r.update_scene(d, camera=cam); _desenhar(r.scene, [], trilha, d)
            q1 = r.render()
            r.update_scene(d, camera="track"); q2 = r.render()
            quadros.append(np.hstack([q1, q2]))
    if video:
        r.close()
    return dict(nome=nome, cfg=cfg, t=t, W=W, X=X, Z=Z, quadros=quadros)


def relatar_motores(lista):
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.6))
    linhas = []
    cores = {"motores_095": "#888780", "motores_100": "#378ADD", "motores_105": "#1D9E75", "motores_110": "#D85A30"}
    for res in lista:
        t, Z, X, W, cfg = res["t"], res["Z"], res["X"], res["W"], res["cfg"]
        tt = t - T_ANTES
        if cfg["chao"]:
            a_teo = max(0.0, G * (cfg["s"] ** 2 - 1))
            z0 = Z[np.argmin(np.abs(tt))]
            sub_mj = Z[-1] - z0
            sub_teo = 0.5 * a_teo * T_DEPOIS ** 2
            linhas.append(f"{res['nome']:16} ω = {cfg['s']:.2f}·ω_hover = {cfg['s']*W_HOVER:6.0f} rad/s | "
                          f"a teórica {a_teo:5.2f} m/s² | subida em {T_DEPOIS:.0f} s: teoria {sub_teo:5.2f} m, MuJoCo {sub_mj:5.2f} m")
            ax[0].plot(tt, W[:, 0], color=cores[res["nome"]], lw=1.6, label=f"{cfg['s']:.2f}·ω_h")
            ax[1].plot(tt, Z - z0, color=cores[res["nome"]], lw=2, label=f"MuJoCo {cfg['s']:.2f}·ω_h")
            if a_teo > 0:
                ax[1].plot(tt[tt >= 0], 0.5 * a_teo * tt[tt >= 0] ** 2, "k:", lw=1)
        else:
            phi = np.degrees(np.unwrap(X[:, 6])); y = X[:, 1]; h = Z - Z[0]
            F, tau = forcas_motores(W[-1])
            Jxx = carregar()[1][0, 0]
            acc_teo = tau[0] / Jxx
            k1 = np.argmin(np.abs(tt - 0.5))
            linhas.append(f"{res['nome']:16} τ_rolagem = {tau[0]*1e3:.3f} mN·m → φ̈ teórica {acc_teo:5.2f} rad/s² | "
                          f"após 0,5 s: φ teoria {np.degrees(0.5*acc_teo*0.25):5.1f}°, MuJoCo {phi[k1]:5.1f}° | "
                          f"após {T_DEPOIS:.0f} s: φ {phi[-1]:6.1f}°, y {y[-1]:5.2f} m, altura {h[-1]:+5.2f} m")
            ax[2].plot(tt, phi, color="#7F77DD", lw=2, label="φ (rolagem) [°]")
            ax[2].plot(tt, y * 100, color="#D85A30", lw=2, label="y [cm]")
            ax[2].plot(tt, h * 100, color="#1D9E75", lw=2, label="variação de altura [cm]")
            ax[2].plot(tt[tt >= 0], np.degrees(0.5 * acc_teo * tt[tt >= 0] ** 2), "k:", lw=1, label="φ teórico")
    ax[0].set_title("Degrau na rotação (os 4 motores)", fontsize=10); ax[0].set_ylabel("ω [rad/s]")
    ax[0].axhline(W_HOVER, color="gray", ls=":", lw=1)
    ax[1].set_title("Altura (pontilhado: ½·g(s²−1)·t²)", fontsize=10); ax[1].set_ylabel("subida [m]")
    ax[2].set_title("Degrau diferencial: esquerda +0,5%, direita −0,5%", fontsize=10); ax[2].set_ylim(-200, 300)
    for a in ax:
        a.set_xlabel("t desde o degrau [s]"); a.grid(alpha=.3); a.legend(fontsize=7)
    fig.suptitle("MuJoCo 4 — degrau na rotação dos motores, em malha aberta")
    fig.tight_layout(); SAIDA.mkdir(parents=True, exist_ok=True)
    fig.savefig(SAIDA / "degrau_motores.png", dpi=110); plt.close(fig)
    for res in lista:
        if res["quadros"]:
            import imageio.v2 as imageio
            imageio.mimsave(SAIDA / f"{res['nome']}.mp4", res["quadros"], fps=30, quality=7, macro_block_size=8)
    print("\n".join(linhas))
    return linhas


# ---------------------------------------------------------------------------------------------
def relatar(res):
    t, X, Xr = res["t"], res["X"], res["Xr"]
    e = erro_pos(X, Xr)
    ang = np.degrees(np.max(np.abs(X[:, 6:8])))
    altura_min = np.min(X[:, 2])
    caiu = altura_min < 0.03
    # mesmo teste no simulador Python (sem arrasto), para comparação
    cfg = res["cfg"]
    Xp, _ = simular(res["t1"], *referencia(res["t1"], res["p"], res["nivel"]), res["K"], f_ctrl=500,
                    x0=None if "x0" not in cfg else np.r_[cfg["x0"], np.zeros(9)],
                    eficiencia=cfg.get("eficiencia", 1.0)) if "e_max" not in cfg else (None, None)
    linha = (f"{res['nome']:18} erro RMS {np.sqrt(np.mean(e**2))*100:7.2f} cm | erro final {e[-1]*100:7.2f} cm | "
             f"inclinação máx {ang:6.1f}° | altura mín {altura_min:5.2f} m{'  (BATEU NO CHÃO)' if caiu else ''}")
    if Xp is not None:
        ep = erro_pos(Xp[::2], res["Xr"])
        linha += f" | Python (sem arrasto): RMS {np.sqrt(np.nanmean(ep**2))*100:6.2f} cm"
    print(linha)

    fig, ax = plt.subplots(1, 3, figsize=(13, 3.4))
    ax[0].plot(Xr[:, 0], Xr[:, 1], "k--", lw=1, label="referência")
    ax[0].plot(X[:, 0], X[:, 1], color="#D85A30", lw=1.6, label="MuJoCo")
    ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].set_aspect("equal", "datalim"); ax[0].legend(fontsize=8)
    ax[1].plot(t, e * 100, color="#D85A30"); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("erro de posição [cm]")
    ax[2].plot(t, np.degrees(X[:, 6]), label="φ"); ax[2].plot(t, np.degrees(X[:, 7]), label="θ")
    ax[2].axhline(20, color="red", ls="--", lw=.8); ax[2].axhline(-20, color="red", ls="--", lw=.8)
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("ângulo [graus]"); ax[2].legend(fontsize=8)
    for a in ax:
        a.grid(alpha=.3)
    fig.suptitle(f"MuJoCo 4 — {res['cfg']['titulo']}")
    fig.tight_layout(); SAIDA.mkdir(parents=True, exist_ok=True)
    fig.savefig(SAIDA / f"{res['nome']}.png", dpi=110); plt.close(fig)
    if res["quadros"]:
        import imageio.v2 as imageio
        imageio.mimsave(SAIDA / f"{res['nome']}.mp4", res["quadros"], fps=30, quality=7, macro_block_size=8)
    return linha


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("testes", nargs="*", default=["motores"] + list(TESTES))
    ap.add_argument("--viewer", action="store_true", help="abre a janela interativa do MuJoCo")
    ap.add_argument("--sem-video", action="store_true")
    ap.add_argument("--so-video", action="store_true", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.viewer:
        import mujoco.viewer
    else:
        os.environ.setdefault("MUJOCO_GL", "egl")
    print(f"MuJoCo {mujoco.__version__}, modelo {MODELO.relative_to(REPO)}")
    video = not (a.sem_video or a.viewer)
    pedidos = [n for t in a.testes for n in (list(DEGRAUS_MOTOR) if t == "motores" else [t])]
    if a.so_video:                                     # um único vídeo, chamado em processo separado
        import imageio.v2 as imageio
        n = pedidos[0]
        res = rodar_motores(n) if n in DEGRAUS_MOTOR else rodar(n)
        SAIDA.mkdir(parents=True, exist_ok=True)
        imageio.mimsave(SAIDA / f"{n}.mp4", res["quadros"], fps=30, quality=7, macro_block_size=8)
        raise SystemExit
    if video:                                          # o renderizador do MuJoCo 4 prefere um por processo
        import subprocess, sys
        for n in pedidos:
            subprocess.run([sys.executable, __file__, n, "--so-video"], check=False)
    linhas = []
    mot = [n for n in pedidos if n in DEGRAUS_MOTOR]
    if mot:
        linhas += relatar_motores([rodar_motores(n, video=False) for n in mot])
    linhas += [relatar(rodar(n, video=False, viewer=a.viewer)) for n in pedidos if n in TESTES]
    (SAIDA / "resumo.txt").write_text("\n".join(linhas) + "\n")
