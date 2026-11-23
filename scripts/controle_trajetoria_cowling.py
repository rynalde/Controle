"""Controle de trajetória do Crazyflie, fase a fase (modelo de Cowling et al., 2010).

Partes (rode todas ou uma só):
  propulsao   Fases 1/5: lei de empuxo F = kF·ω², ω de hover e rotação exigida por trajetória
  limite_angulo        limite de ±20° do firmware: velocidade máxima no círculo
  analise     Fases 1–3: funções de transferência, polos, controlabilidade e observabilidade
  linear      Fase 5a:   malha fechada linear  ẋ = (A − BK) x  a partir de um desvio inicial
  trajetoria  Fase 5b:   seguimento de círculo, oito e waypoints na planta não linear,
                         com três níveis de referência (posição; + velocidade; planicidade completa)
  robustez    Fase 5c:   empuxo 10% menor e vento: só u_ref × u_ref com realimentação
  sintonia    Fase 5d:   efeito dos pesos Q e R no seguimento do oito
  discreto    Fase 6:    discretização ZOH, dlqr e controlador digital a 500, 100 e 20 Hz

Rode (na raiz do repositório Controle):
  uv run --with numpy --with scipy --with control --with matplotlib \
      python scripts/controle_trajetoria_cowling.py [parte]
"""
import sys

import control
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from traj_comum import (G, M, KF, OMEGA_MAX, ANG_MAX_DEG, omega, SAIDA, NOMES, matrizes, pesos, lqr, circulo, oito, waypoints,
                        referencia, simular, erro_pos)

TRAJ = {"Círculo": circulo, "Oito": oito, "Waypoints": waypoints}
NIVEIS = {1: "só posição", 2: "posição + velocidade", 3: "planicidade completa"}
CORES = {1: "#D85A30", 2: "#BA7517", 3: "#1D9E75"}


def titulo(s):
    print("\n" + s + "\n" + "─" * len(s))


def salvar(fig, nome):
    SAIDA.mkdir(parents=True, exist_ok=True)
    fig.savefig(SAIDA / nome, dpi=130); plt.close(fig)
    print(f"   figura: dados/trajetoria_cowling/{nome}")


# ---------------------------------------------------------------------------------------------
def analise():
    A, B, C = matrizes()
    titulo("Fase 1 — Funções de transferência G(s) = Y(s)/U(s) (saídas x, y, z, ψ; entradas δu1, u2, u3, u4)")
    sis = control.ss(A, B, C, np.zeros((4, 4)))
    saidas = ["x", "y", "z", "ψ"]; entradas = ["δu1", "u2", "u3", "u4"]
    for i, so in enumerate(saidas):
        for j, en in enumerate(entradas):
            tf = control.minreal(control.ss2tf(control.ss(A, B[:, [j]], C[[i], :], 0)), verbose=False)
            num = np.trim_zeros(np.round(np.atleast_1d(tf.num[0][0]), 6), "f")
            if len(num) == 0 or np.allclose(num, 0):
                continue
            ordem = len(np.trim_zeros(np.atleast_1d(tf.den[0][0]), "f")) - 1
            print(f"   {so}/{en}:  G(s) = {num[0]:+.2f} / s^{ordem}")
    titulo("Fase 3 — Polos, controlabilidade e observabilidade")
    lam = np.linalg.eigvals(A)
    print(f"   eig(A) = {np.round(lam.real, 6)}  →  12 polos em s = 0 (instável)")
    print(f"   rank(ctrb(A, B))          = {np.linalg.matrix_rank(control.ctrb(A, B))} / 12")
    print(f"   rank(obsv(A, C)), C 4×12  = {np.linalg.matrix_rank(control.obsv(A, C))} / 12   (mede só x, y, z, ψ)")
    print(f"   rank(obsv(A, I))          = {np.linalg.matrix_rank(control.obsv(A, np.eye(12)))} / 12   (EKF entrega todos os estados)")
    K = lqr()
    print("\n   Ganho LQR K (4×12), pesos de Bryson do documento de modelagem:")
    for i, n in enumerate(["δu1", "u2", "u3", "u4"]):
        print(f"   {n:4}" + "".join(f"{v:8.1f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
    print(f"   polos de A − BK: parte real de {np.min(np.linalg.eigvals(A - B @ K).real):.2f} "
          f"a {np.max(np.linalg.eigvals(A - B @ K).real):.2f}")


# ---------------------------------------------------------------------------------------------
def linear():
    titulo("Fase 5a — Malha fechada linear ẋ = (A − BK) x")
    A, B, _ = matrizes(); K = lqr()
    Acl = A - B @ K
    x0 = np.zeros(12); x0[0] = 0.3; x0[1] = -0.2; x0[2] = 0.2; x0[8] = np.radians(15)
    t = np.arange(0, 4, 1e-3)
    sis = control.ss(Acl, np.zeros((12, 1)), np.eye(12), 0)
    r = control.initial_response(sis, T=t, X0=x0)
    X = np.asarray(r.outputs).T
    for i, n in [(0, "x"), (1, "y"), (2, "z"), (8, "ψ")]:
        fora = np.nonzero(np.abs(X[:, i]) > 0.02 * abs(x0[i]))[0]
        print(f"   {n}: desvio inicial {x0[i]:+.2f} → fica dentro de 2% a partir de {t[fora[-1]+1]:.2f} s")
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
    for i, n in [(0, "x"), (1, "y"), (2, "z")]:
        ax[0].plot(t, X[:, i], lw=2, label=n)
    ax[0].set_ylabel("desvio de posição [m]"); ax[0].set_xlabel("t [s]"); ax[0].legend(); ax[0].grid(alpha=.3)
    for i, n in [(6, "φ"), (7, "θ"), (8, "ψ")]:
        ax[1].plot(t, np.degrees(X[:, i]), lw=2, label=n)
    ax[1].set_ylabel("ângulo [graus]"); ax[1].set_xlabel("t [s]"); ax[1].legend(); ax[1].grid(alpha=.3)
    fig.suptitle("Malha fechada linear: todos os desvios voltam a zero")
    fig.tight_layout(); salvar(fig, "fase5a_linear.png")


# ---------------------------------------------------------------------------------------------
def trajetoria():
    titulo("Fase 5b — Seguimento de trajetória na planta não linear (controle a 1 kHz)")
    K = lqr()
    fig, ax = plt.subplots(2, 3, figsize=(13, 7.5))
    print(f"   {'trajetória':10} {'nível':22} {'erro RMS':>9} {'erro máx':>9} {'ângulo máx':>11}")
    for c, (nome, f) in enumerate(TRAJ.items()):
        t, p = f()
        Xr3, _ = referencia(t, p, 3)
        ax[0, c].plot(p[:, 0], p[:, 1], "k--", lw=1.2, label="referência")
        for nv in (1, 2, 3):
            Xr, Ur = referencia(t, p, nv)
            X, _ = simular(t, Xr, Ur, K)
            e = erro_pos(X, Xr3)
            ang = np.degrees(np.nanmax(np.abs(X[:, 6:8])))
            print(f"   {nome:10} {NIVEIS[nv]:22} {np.sqrt(np.nanmean(e**2))*100:7.2f} cm "
                  f"{np.nanmax(e)*100:7.2f} cm {ang:9.1f}°")
            ax[0, c].plot(X[:, 0], X[:, 1], color=CORES[nv], lw=1.6, label=NIVEIS[nv])
            ax[1, c].plot(t, e * 100, color=CORES[nv], lw=1.6, label=NIVEIS[nv])
        ax[0, c].set_title(nome); ax[0, c].set_aspect("equal", "datalim")
        ax[0, c].set_xlabel("x [m]"); ax[0, c].set_ylabel("y [m]")
        ax[1, c].set_xlabel("t [s]"); ax[1, c].set_ylabel("erro de posição [cm]")
        for a in ax[:, c]:
            a.grid(alpha=.3)
    ax[0, 0].legend(fontsize=8); ax[1, 0].legend(fontsize=8)
    fig.suptitle("Seguimento de trajetória: vista de cima (em cima) e erro de posição (embaixo)")
    fig.tight_layout(); salvar(fig, "fase5b_trajetorias.png")


# ---------------------------------------------------------------------------------------------
def sintonia():
    titulo("Fase 5d — Sintonia: pesos Q e R no oito, com empuxo 10% menor e vento de 0,5 m/s² em x")
    t, p = oito()
    Xr, Ur = referencia(t, p, 3)
    casos = {"A: Bryson do documento (pos 10 cm)": pesos(),
             "B: posição mais rígida (pos 2 cm)": pesos(pos=0.02),
             "C: econômico (pos 30 cm, ang 5°)": pesos(pos=0.3, ang_deg=5)}
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
    for (nome, (Q, R)), cor in zip(casos.items(), ["#1D9E75", "#7F77DD", "#BA7517"]):
        K = lqr(Q, R)
        X, U = simular(t, Xr, Ur, K, eficiencia=0.9, vento=(0.5, 0.0, 0.0))
        e = erro_pos(X, Xr)
        print(f"   {nome:36} erro RMS {np.sqrt(np.mean(e**2))*100:5.1f} cm   pico |u2|,|u3| "
              f"{np.max(np.abs(U[:, 1:3])):6.1f} rad/s²   polo mais lento {np.max(np.linalg.eigvals(matrizes()[0] - matrizes()[1] @ K).real):.2f}")
        ax[0].plot(t, e * 100, color=cor, lw=1.6, label=nome)
        ax[1].plot(t, np.abs(U[:, 2]), color=cor, lw=1.2, label=nome)
    ax[0].set_ylabel("erro de posição [cm]"); ax[1].set_ylabel("|u₃| = |θ̈| [rad/s²]")
    for a in ax:
        a.set_xlabel("t [s]"); a.grid(alpha=.3)
    ax[0].legend(fontsize=8)
    fig.suptitle("Sintonia (com bateria fraca e vento): menos erro custa mais esforço")
    fig.tight_layout(); salvar(fig, "fase5d_sintonia.png")


# ---------------------------------------------------------------------------------------------
def discreto():
    titulo("Fase 6 — Discretização (ZOH) e controlador digital (oito, empuxo 10% menor + vento)")
    A, B, _ = matrizes(); Q, R = pesos(); K = lqr(Q, R)
    t, p = oito()
    Xr, Ur = referencia(t, p, 3)
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
    for f, cor in [(500, "#1D9E75"), (50, "#7F77DD"), (10, "#D85A30")]:
        dt = 1 / f
        sd = control.c2d(control.ss(A, B, np.eye(12), 0), dt, method="zoh")
        Ad, Bd = sd.A, sd.B
        Kd, _, _ = control.dlqr(Ad, Bd, Q * dt, R * dt)
        Kd = np.asarray(Kd)
        rho_d = np.max(np.abs(np.linalg.eigvals(Ad - Bd @ Kd)))
        rho_c = np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K)))
        dif = np.max(np.abs(Kd - K)) / np.max(np.abs(K)) * 100
        pert = dict(eficiencia=0.9, vento=(0.5, 0.0, 0.0))
        Xd, _ = simular(t, Xr, Ur, Kd, f_ctrl=f, **pert)
        Xc, _ = simular(t, Xr, Ur, K, f_ctrl=f, **pert)
        ed, ec = erro_pos(Xd, Xr), erro_pos(Xc, Xr)
        rms = lambda e: np.sqrt(np.nanmean(e**2)) * 100 if np.all(np.isfinite(e)) else np.inf
        print(f"   {f:4d} Hz (Δt = {dt*1e3:4.1f} ms): |Kd − K| = {dif:5.1f}% de K;  "
              f"raio espectral dlqr {rho_d:.3f}, K contínuo {rho_c:.3f};  "
              f"erro RMS dlqr {rms(ed):6.2f} cm, K contínuo {rms(ec):6.2f} cm")
        ax[0].plot(t, ed * 100, color=cor, lw=1.5, label=f"{f} Hz")
        ax[1].plot(t, np.minimum(ec * 100, 1e3), color=cor, lw=1.5,
                   label=f"{f} Hz" + (" (instável)" if rho_c > 1 else ""))
    ax[0].set_title("Ganho dlqr (projetado em tempo discreto)", fontsize=10)
    ax[1].set_title("Ganho contínuo K usado no controlador digital", fontsize=10)
    ax[0].set_ylabel("erro de posição [cm]"); ax[0].set_ylim(0, 30)
    for a in ax:
        a.set_xlabel("t [s]"); a.grid(alpha=.3); a.legend(fontsize=8)
    fig.suptitle("Fase 6: seguimento do oito com controlador digital (bateria fraca + vento)")
    fig.tight_layout(); salvar(fig, "fase6_discreto.png")
    Kd500 = np.asarray(control.dlqr(*[m for m in (control.c2d(control.ss(A, B, np.eye(12), 0), 0.002).A,
                                                   control.c2d(control.ss(A, B, np.eye(12), 0), 0.002).B)],
                                    Q * 0.002, R * 0.002)[0])
    np.savez(SAIDA / "Kd_500Hz.npz", Kd=Kd500, K=K, dt=0.002)
    print("   Kd a 500 Hz salvo em dados/trajetoria_cowling/Kd_500Hz.npz")


# ---------------------------------------------------------------------------------------------
def robustez():
    titulo("Fase 5c — Robustez: planta diferente do modelo (círculo, planicidade completa)")
    t, p = circulo()
    Xr, Ur = referencia(t, p, 3)
    K = lqr(); K0 = np.zeros_like(K)
    casos = [("modelo perfeito", {}), ("empuxo 10% menor (bateria fraca)", {"eficiencia": 0.9}),
             ("vento constante de 0,5 m/s² em x", {"vento": (0.5, 0.0, 0.0)})]
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.6), sharey=True)
    for c, (nome, pert) in enumerate(casos):
        for Kx, rot, cor in [(K0, "só u_ref (sem realimentação)", "#D85A30"), (K, "u_ref − K(x − x_ref)", "#1D9E75")]:
            X, _ = simular(t, Xr, Ur, Kx, **pert)
            e = erro_pos(X, Xr)
            fim = e[~np.isnan(e)][-1] if np.any(~np.isnan(e)) else np.inf
            print(f"   {nome:34} {rot:30} erro RMS {np.sqrt(np.nanmean(e**2))*100:8.2f} cm   erro final {fim*100:8.2f} cm")
            ax[c].plot(t, np.minimum(e * 100, 200), color=cor, lw=1.6, label=rot)
        ax[c].set_title(nome, fontsize=10); ax[c].set_xlabel("t [s]"); ax[c].grid(alpha=.3)
    ax[0].set_ylabel("erro de posição [cm]"); ax[0].set_ylim(0, 60); ax[0].legend(fontsize=8)
    fig.suptitle("Por que precisamos de K: sem realimentação, qualquer diferença entre modelo e drone acumula erro")
    fig.tight_layout(); salvar(fig, "fase5c_robustez.png")


# ---------------------------------------------------------------------------------------------
def propulsao():
    titulo("Fase 1/5 — Propulsão: rotação dos motores (rad/s) exigida por cada trajetória")
    w_h = omega(G)
    print(f"   F_i = KF·ω²,  KF = {KF:.2e} N·s²/rad²,  m = {M*1e3:.1f} g")
    print(f"   hover: u1 = g → ω_hover = sqrt(m·g/(4·KF)) = {w_h:.0f} rad/s ({w_h*60/(2*np.pi):.0f} RPM)")
    print(f"   máximo: ω_max = {OMEGA_MAX:.0f} rad/s → F_total = {4*KF*OMEGA_MAX**2:.3f} N → u1_max = {4*KF*OMEGA_MAX**2/M:.2f} m/s²")
    K = lqr()
    fig, ax = plt.subplots(figsize=(10, 3.6))
    for (nome, f), cor in zip(TRAJ.items(), ["#1D9E75", "#7F77DD", "#D85A30"]):
        t, p = f()
        Xr, Ur = referencia(t, p, 3)
        _, U = simular(t, Xr, Ur, K)
        w = omega(U[:, 0])
        print(f"   {nome:10} ω de {w.min():5.0f} a {w.max():5.0f} rad/s   "
              f"(máx. {100*w.max()/OMEGA_MAX:4.1f}% de ω_max; folga de {OMEGA_MAX - w.max():4.0f} rad/s)")
        ax.plot(t, w, color=cor, lw=1.6, label=nome)
    ax.axhline(w_h, color="gray", ls=":", lw=1, label=f"ω_hover = {w_h:.0f} rad/s")
    ax.axhline(OMEGA_MAX, color="red", ls="--", lw=1, label=f"ω_max = {OMEGA_MAX:.0f} rad/s")
    ax.set_ylim(1700, 2700); ax.set_xlabel("t [s]"); ax.set_ylabel("rotação média ω [rad/s]")
    ax.grid(alpha=.3); ax.legend(fontsize=8, ncol=3, loc="upper right")
    fig.suptitle("Rotação média dos motores durante as trajetórias (planicidade completa)")
    fig.tight_layout(); salvar(fig, "fase5_rotacao_motores.png")


# ---------------------------------------------------------------------------------------------
def limite_angulo():
    titulo(f"Limite de inclinação do firmware (±{ANG_MAX_DEG:.0f}°): até que velocidade o círculo é viável?")
    tan_max = np.tan(np.radians(ANG_MAX_DEG))
    a_max = G * tan_max
    r = 0.5
    v_max = np.sqrt(a_max * r); T_min = 2 * np.pi * r / v_max
    print(f"   aceleração horizontal máxima a altura constante: g·tan({ANG_MAX_DEG:.0f}°) = {a_max:.2f} m/s²")
    print(f"   círculo de raio {r} m: v²/r ≤ g·tan(20°) → v ≤ {v_max:.2f} m/s → período ≥ {T_min:.2f} s")
    K = lqr()
    periodos = [6, 5, 4, 3.5, 3, 2.5, 2.2, 2.0, 1.8, 1.6, 1.4]
    ang_teo, ang_ref, ang_sim, vels = [], [], [], []
    for Tp in periodos:
        v = 2 * np.pi * r / Tp
        t, p = circulo(T=4 * Tp + 5, periodo=Tp, raio=r)
        Xr, Ur = referencia(t, p, 3)
        X, _ = simular(t, Xr, Ur, K)
        ang_teo.append(np.degrees(np.arctan(v**2 / (r * G))))
        ang_ref.append(np.degrees(np.max(np.abs(Xr[:, 6:8]))))
        ang_sim.append(np.degrees(np.nanmax(np.abs(X[:, 6:8]))))
        vels.append(v)
        ok = "dentro" if ang_ref[-1] <= ANG_MAX_DEG else "ACIMA do limite"
        print(f"   período {Tp:4.1f} s, v = {v:4.2f} m/s: inclinação teórica {ang_teo[-1]:5.1f}°, "
              f"pedida pela referência {ang_ref[-1]:5.1f}°, simulada {ang_sim[-1]:5.1f}°  → {ok}")
    fig, ax = plt.subplots(figsize=(8, 3.6))
    ax.plot(vels, ang_teo, "k--", lw=1.2, label="teórica: arctan(v²/(r g))")
    ax.plot(vels, ang_ref, "o-", color="#1D9E75", lw=1.8, label="máxima pedida pela referência")
    ax.axhline(ANG_MAX_DEG, color="red", ls="--", lw=1, label=f"limite do firmware ({ANG_MAX_DEG:.0f}°)")
    ax.axvline(v_max, color="gray", ls=":", lw=1)
    ax.text(v_max + 0.02, 3, f"v_max = {v_max:.2f} m/s\n(período {T_min:.2f} s)", fontsize=8, color="gray")
    ax.set_xlabel("velocidade no círculo de raio 0,5 m [m/s]"); ax.set_ylabel("inclinação máxima [graus]")
    ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.suptitle("Inclinação exigida pelo círculo × limite de 20° do firmware")
    fig.tight_layout(); salvar(fig, "fase4_limite_angulo.png")


PARTES = {"analise": analise, "propulsao": propulsao, "limite_angulo": limite_angulo, "linear": linear, "trajetoria": trajetoria, "robustez": robustez, "sintonia": sintonia, "discreto": discreto}

if __name__ == "__main__":
    for nome in (sys.argv[1:] or PARTES):
        PARTES[nome]()
