"""Ensaios do controle de trajetória no MuJoCo, com o modelo do Crazyflie do MuJoCo Menagerie.

Ajustes no modelo (modelos/bitcraze_crazyflie_2, Apache 2.0), para bater com o documento:
  - massa 27 g → 30 g, inércia escalada na mesma proporção;
  - empuxo máximo 0,35 N → 0,58 N;
  - torques em N·m, limitados a ±0,0094 N·m (rolagem/arfagem) e ±0,004 N·m (guinada).
Controlador: LQR discreto a 500 Hz (= passo do MuJoCo, 2 ms), u = u_ref − Kd (x − x_ref).
Conversão: empuxo F = m·u1; torque τ = J·(u2, u3, u4) + ω × Jω. O referencial do MuJoCo é o do controle.

Cada ensaio é um objeto Ensaio que avança passo a passo (a interface gráfica desenha entre passos).
"""
from pathlib import Path

import numpy as np
import mujoco

from .modelo import G, M, KF, U1_MAX, omega, circulo, oito, waypoints, ponto, referencia, dlqr, simular, erro_pos

MODELO = Path(__file__).resolve().parent / "modelos" / "bitcraze_crazyflie_2" / "scene.xml"
DT = 0.002                       # s, passo do MuJoCo = período do controlador (500 Hz)
TAU_XY, TAU_Z = 0.0094, 0.004    # N·m, limites de torque
D_BRACO = 0.046 / np.sqrt(2)     # m, projeção do braço em x e em y (configuração em X)
KAPPA = 0.0069929                # m, razão torque de reação / empuxo (THRUST2TORQUE do firmware)
# Alocação do Crazyflie: M1 frente-direita, M2 trás-direita, M3 trás-esquerda, M4 frente-esquerda.
MIXER = np.array([[1, 1, 1, 1],
                  [-D_BRACO, -D_BRACO, D_BRACO, D_BRACO],     # τx = Σ y_i F_i
                  [-D_BRACO, D_BRACO, D_BRACO, -D_BRACO],     # τy = −Σ x_i F_i
                  [-KAPPA, KAPPA, -KAPPA, KAPPA]])            # τz: reação dos rotores
W_HOVER = float(omega(G))        # rad/s, ≈ 1863
T_ANTES, T_DEPOIS = 0.5, 2.0     # s antes e depois do degrau nos motores

# Malha fechada: referência, posição inicial (ponto fixo) e perturbações
MALHA_FECHADA = {
    "degrau":            dict(titulo="Degrau de 20 cm em x, y e altura", ref=lambda: ponto(0.2, 0.2, 1.2, 5), x0=(0, 0, 1.0)),
    "degrau_grande":     dict(titulo="Degrau de 3 m em x, sem saturação", ref=lambda: ponto(3.0, 0, 1.0, 6), x0=(0, 0, 1.0)),
    "degrau_grande_sat": dict(titulo="Degrau de 3 m em x, erro saturado em 0,5 m", ref=lambda: ponto(3.0, 0, 1.0, 8),
                              x0=(0, 0, 1.0), e_max=0.5),
    "circulo":           dict(titulo="Círculo (r = 0,5 m, período 4 s)", ref=circulo),
    "oito":              dict(titulo="Oito (a = 0,6 m, período 6 s)", ref=oito),
    "waypoints":         dict(titulo="Waypoints (polinômios de 7ª ordem)", ref=waypoints),
    "robustez":          dict(titulo="Círculo com empuxo 10% menor", ref=circulo, eficiencia=0.9),
}
# Malha aberta: degrau na rotação dos motores, sem controlador
MOTORES = {
    "motores_095": dict(titulo="Degrau coletivo: ω = 0,95·ω_hover", s=0.95, chao=True),
    "motores_100": dict(titulo="Degrau coletivo: ω = ω_hover", s=1.00, chao=True),
    "motores_105": dict(titulo="Degrau coletivo: ω = 1,05·ω_hover", s=1.05, chao=True),
    "motores_110": dict(titulo="Degrau coletivo: ω = 1,10·ω_hover", s=1.10, chao=True),
    "motores_rolagem": dict(titulo="Degrau diferencial: esquerda +0,5%, direita −0,5%", s=1.00,
                            chao=False, delta=(-0.005, -0.005, +0.005, +0.005)),
}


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
    return m, np.diag(m.body_inertia[m.body("cf2").id])


def estado(d):
    """[p, v, φ θ ψ, φ̇ θ̇ ψ̇] a partir do quatérnio e da velocidade angular no corpo (p, q, r)."""
    w, qx, qy, qz = d.qpos[3:7]
    p, q, r = d.qvel[3:6]
    phi = np.arctan2(2 * (w * qx + qy * qz), 1 - 2 * (qx**2 + qy**2))
    th = np.arcsin(np.clip(2 * (w * qy - qz * qx), -1, 1))
    psi = np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy**2 + qz**2))
    dphi = p + np.sin(phi) * np.tan(th) * q + np.cos(phi) * np.tan(th) * r
    dth = np.cos(phi) * q - np.sin(phi) * r
    dpsi = (np.sin(phi) * q + np.cos(phi) * r) / np.cos(th)
    return np.array([*d.qpos[0:3], *d.qvel[0:3], phi, th, psi, dphi, dth, dpsi])


def forcas_motores(w):
    """ω1..ω4 [rad/s] → empuxo total e torques: F_i = k_F ω_i² e [F, τ] = MIXER·F_i."""
    u = MIXER @ (KF * np.asarray(w, float) ** 2)
    return u[0], u[1:]


class Ensaio:
    """Um ensaio no MuJoCo. Use passo(n) até 'terminado' e depois 'resultado'."""

    def __init__(self, nome):
        self.nome = nome
        self.motores = nome in MOTORES
        self.cfg = (MOTORES if self.motores else MALHA_FECHADA)[nome]
        self.m, self.J = carregar(self.cfg.get("eficiencia", 1.0))
        self.d = mujoco.MjData(self.m)
        self.d.qpos[3] = 1.0
        if self.motores:
            self.d.qpos[2] = 0.05 if self.cfg["chao"] else 1.0       # pousado ou parado a 1 m
            self.n = int((T_ANTES + T_DEPOIS) / DT)
            self.t = np.arange(self.n) * DT
            self.W = np.zeros((self.n, 4)); self.Z = np.zeros(self.n)
            self.ref_pts = np.zeros((0, 3))
        else:
            self.K = dlqr(DT)
            self.t1, self.p = self.cfg["ref"]()
            self.nivel = 1 if "x0" in self.cfg else 3                   # ponto fixo: só posição
            Xr1, Ur1 = referencia(self.t1, self.p, self.nivel)
            passo = int(round(DT / (self.t1[1] - self.t1[0])))
            self.Xr, self.Ur, self.t = Xr1[::passo], Ur1[::passo], self.t1[::passo]
            self.n = len(self.t)
            x0 = self.Xr[0, :3] if "x0" not in self.cfg else self.cfg["x0"]
            self.d.qpos[0:3] = x0
            self.U = np.zeros((self.n, 4))
            self.ref_pts = self.Xr[::40, :3]
        mujoco.mj_forward(self.m, self.d)
        self.X = np.zeros((self.n, 12))
        self.k = 0

    @property
    def terminado(self):
        return self.k >= self.n

    def passo(self, n=1):
        for _ in range(n):
            if self.terminado:
                return
            k, d, cfg = self.k, self.d, self.cfg
            x = estado(d)
            if self.motores:
                antes = self.t[k] < T_ANTES
                if cfg["chao"]:
                    w = np.zeros(4) if antes else np.full(4, cfg["s"] * W_HOVER)
                else:
                    w = W_HOVER * (np.ones(4) + (0 if antes else 1) * np.array(cfg.get("delta", (0, 0, 0, 0))))
                F, tau = forcas_motores(w)
                d.ctrl[:] = [F, *tau]
                self.W[k] = w; self.Z[k] = d.qpos[2]
            else:
                e = x - self.Xr[k]
                if cfg.get("e_max") and np.linalg.norm(e[:3]) > cfg["e_max"]:
                    e[:3] *= cfg["e_max"] / np.linalg.norm(e[:3])
                u = self.Ur[k] - self.K @ e
                om = d.qvel[3:6]
                d.ctrl[:] = [M * np.clip(u[0], 0.0, U1_MAX), *(self.J @ u[1:4] + np.cross(om, self.J @ om))]
                self.U[k] = u
            self.X[k] = x
            mujoco.mj_step(self.m, d)
            self.k += 1

    def rodar(self):
        self.passo(self.n)
        return self


# ---------------------------------------------------------------------------------------------
# Resultados
# ---------------------------------------------------------------------------------------------
def figura_malha_fechada(fig, en, log=print):
    t, X, Xr, cfg = en.t, en.X, en.Xr, en.cfg
    e = erro_pos(X, Xr)
    altura_min = np.min(X[:, 2])
    linha = (f"{en.nome:18} erro RMS {np.sqrt(np.mean(e**2))*100:7.2f} cm | erro final {e[-1]*100:7.2f} cm | "
             f"inclinação máx {np.degrees(np.max(np.abs(X[:, 6:8]))):6.1f}° | altura mín {altura_min:5.2f} m"
             f"{'  (BATEU NO CHÃO)' if altura_min < 0.03 else ''}")
    if "e_max" not in cfg:                               # o mesmo teste no simulador Python, sem arrasto
        Xp, _ = simular(en.t1, *referencia(en.t1, en.p, en.nivel), en.K, f_ctrl=500,
                        x0=None if "x0" not in cfg else np.r_[cfg["x0"], np.zeros(9)],
                        eficiencia=cfg.get("eficiencia", 1.0))
        linha += f" | Python (sem arrasto): RMS {np.sqrt(np.nanmean(erro_pos(Xp[::2], Xr)**2))*100:6.2f} cm"
    log(linha)
    ax = fig.subplots(1, 3)
    ax[0].plot(Xr[:, 0], Xr[:, 1], "k--", lw=1, label="referência")
    ax[0].plot(X[:, 0], X[:, 1], color="#D85A30", lw=1.6, label="MuJoCo")
    ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].set_aspect("equal", "datalim"); ax[0].legend(fontsize=8)
    ax[1].plot(t, e * 100, color="#D85A30"); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("erro de posição [cm]")
    ax[2].plot(t, np.degrees(X[:, 6]), label="φ"); ax[2].plot(t, np.degrees(X[:, 7]), label="θ")
    ax[2].axhline(20, color="red", ls="--", lw=.8); ax[2].axhline(-20, color="red", ls="--", lw=.8)
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("ângulo [graus]"); ax[2].legend(fontsize=8)
    for a in ax:
        a.grid(alpha=.3)
    fig.suptitle(f"MuJoCo — {cfg['titulo']}")
    return linha


def figura_motores(fig, ensaios, log=print):
    """Os cinco degraus nos motores numa figura (mujoco_degrau_motores.png do documento)."""
    ax = fig.subplots(1, 3)
    linhas = []
    cores = {"motores_095": "#888780", "motores_100": "#378ADD", "motores_105": "#1D9E75", "motores_110": "#D85A30"}
    Jxx = carregar()[1][0, 0]
    for en in ensaios:
        t, Z, X, W, cfg = en.t, en.Z, en.X, en.W, en.cfg
        tt = t - T_ANTES
        if cfg["chao"]:
            a_teo = max(0.0, G * (cfg["s"] ** 2 - 1))
            z0 = Z[np.argmin(np.abs(tt))]
            linhas.append(f"{en.nome:16} ω = {cfg['s']:.2f}·ω_hover = {cfg['s']*W_HOVER:6.0f} rad/s | "
                          f"a teórica {a_teo:5.2f} m/s² | subida em {T_DEPOIS:.0f} s: teoria "
                          f"{0.5 * a_teo * T_DEPOIS ** 2:5.2f} m, MuJoCo {Z[-1] - z0:5.2f} m")
            ax[0].plot(tt, W[:, 0], color=cores[en.nome], lw=1.6, label=f"{cfg['s']:.2f}·ω_h")
            ax[1].plot(tt, Z - z0, color=cores[en.nome], lw=2, label=f"MuJoCo {cfg['s']:.2f}·ω_h")
            if a_teo > 0:
                ax[1].plot(tt[tt >= 0], 0.5 * a_teo * tt[tt >= 0] ** 2, "k:", lw=1)
        else:
            phi = np.degrees(np.unwrap(X[:, 6])); y = X[:, 1]; h = Z - Z[0]
            tau = forcas_motores(W[-1])[1]
            acc_teo = tau[0] / Jxx
            k1 = np.argmin(np.abs(tt - 0.5))
            linhas.append(f"{en.nome:16} τ_rolagem = {tau[0]*1e3:.3f} mN·m → φ̈ teórica {acc_teo:5.2f} rad/s² | "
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
    fig.suptitle("MuJoCo — degrau na rotação dos motores, em malha aberta")
    for linha in linhas:
        log(linha)
    return linhas
