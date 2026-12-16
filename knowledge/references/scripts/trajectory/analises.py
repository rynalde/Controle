"""Análises do documento, fase a fase. Cada uma desenha numa Figure do matplotlib e escreve o texto
pelo 'log'; o nome do arquivo é o da figura em knowledge/documents/trajectory/figures/.

  analise        Fases 1–3: funções de transferência, polos, controlabilidade, observabilidade, K
  propulsao      Fases 1/5: ω de hover e rotação exigida por trajetória
  limite_angulo  limite de ±20° do firmware: velocidade máxima no círculo
  linear         Fase 5a: malha fechada linear ẋ = (A − BK) x
  trajetoria     Fase 5b: círculo, oito e waypoints, com três níveis de referência
  robustez       Fase 5c: empuxo 10% menor e vento, com e sem realimentação
  sintonia       Fase 5d: efeito dos pesos Q e R no oito
  discreto       Fase 6: ZOH, dlqr e controlador digital a 500, 50 e 10 Hz
"""
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[4]
if str(RAIZ) not in sys.path:
    sys.path.insert(0, str(RAIZ))

import control
import numpy as np

from flight.sim.modelo import (G, M, KF, OMEGA_MAX, ANG_MAX_DEG, omega, matrizes, pesos, lqr, discretizar, circulo, oito,
                     waypoints, referencia, simular, erro_pos)

TRAJ = {"Círculo": circulo, "Oito": oito, "Waypoints": waypoints}
NIVEIS = {1: "só posição", 2: "posição + velocidade", 3: "planicidade completa"}
CORES = {1: "#D85A30", 2: "#BA7517", 3: "#1D9E75"}


def analise(fig, log=print):
    A, B, C = matrizes()
    log("Fase 1 — Funções de transferência G(s) = Y(s)/U(s)")
    for i, so in enumerate(["x", "y", "z", "ψ"]):
        for j, en in enumerate(["δu1", "u2", "u3", "u4"]):
            tf = control.minreal(control.ss2tf(control.ss(A, B[:, [j]], C[[i], :], 0)), verbose=False)
            num = np.trim_zeros(np.round(np.atleast_1d(tf.num[0][0]), 6), "f")
            if len(num) == 0 or np.allclose(num, 0):
                continue
            ordem = len(np.trim_zeros(np.atleast_1d(tf.den[0][0]), "f")) - 1
            log(f"   {so}/{en}:  G(s) = {num[0]:+.2f} / s^{ordem}")
    log("Fase 3 — Polos, controlabilidade e observabilidade")
    log(f"   eig(A) = {np.round(np.linalg.eigvals(A).real, 6)}  →  12 polos em s = 0 (instável)")
    log(f"   rank(ctrb(A, B))          = {np.linalg.matrix_rank(control.ctrb(A, B))} / 12")
    log(f"   rank(obsv(A, C)), C 4×12  = {np.linalg.matrix_rank(control.obsv(A, C))} / 12   (mede só x, y, z, ψ)")
    log(f"   rank(obsv(A, I))          = {np.linalg.matrix_rank(control.obsv(A, np.eye(12)))} / 12")
    K = lqr()
    log("   Ganho LQR K (4×12), pesos de Bryson:")
    for i, n in enumerate(["δu1", "u2", "u3", "u4"]):
        log(f"   {n:4}" + "".join(f"{v:8.1f}" if abs(v) > 1e-6 else f"{'·':>8}" for v in K[i]))
    polos = np.linalg.eigvals(A - B @ K)
    log(f"   polos de A − BK: parte real de {polos.real.min():.2f} a {polos.real.max():.2f}")
    ax = fig.subplots()
    ax.plot(polos.real, polos.imag, "x", color="#1D9E75", ms=9, mew=2, label="A − BK")
    ax.plot([0], [0], "o", color="#D85A30", mfc="none", ms=12, label="A (12 polos em s = 0)")
    ax.axvline(0, color="gray", lw=.8); ax.axhline(0, color="gray", lw=.8)
    ax.set_xlabel("Re(s)"); ax.set_ylabel("Im(s)"); ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.suptitle("Polos em malha aberta e em malha fechada com o LQR")


def linear(fig, log=print):
    log("Fase 5a — Malha fechada linear ẋ = (A − BK) x")
    A, B, _ = matrizes(); K = lqr()
    x0 = np.zeros(12); x0[0] = 0.3; x0[1] = -0.2; x0[2] = 0.2; x0[8] = np.radians(15)
    t = np.arange(0, 4, 1e-3)
    r = control.initial_response(control.ss(A - B @ K, np.zeros((12, 1)), np.eye(12), 0), T=t, X0=x0)
    X = np.asarray(r.outputs).T
    for i, n in [(0, "x"), (1, "y"), (2, "z"), (8, "ψ")]:
        fora = np.nonzero(np.abs(X[:, i]) > 0.02 * abs(x0[i]))[0]
        log(f"   {n}: desvio inicial {x0[i]:+.2f} → fica dentro de 2% a partir de {t[fora[-1]+1]:.2f} s")
    ax = fig.subplots(1, 2)
    for i, n in [(0, "x"), (1, "y"), (2, "z")]:
        ax[0].plot(t, X[:, i], lw=2, label=n)
    for i, n in [(6, "φ"), (7, "θ"), (8, "ψ")]:
        ax[1].plot(t, np.degrees(X[:, i]), lw=2, label=n)
    ax[0].set_ylabel("desvio de posição [m]"); ax[1].set_ylabel("ângulo [graus]")
    for a in ax:
        a.set_xlabel("t [s]"); a.legend(); a.grid(alpha=.3)
    fig.suptitle("Malha fechada linear: todos os desvios voltam a zero")


def trajetoria(fig, log=print):
    log("Fase 5b — Seguimento de trajetória na planta não linear (controle a 1 kHz)")
    K = lqr()
    ax = fig.subplots(2, 3)
    log(f"   {'trajetória':10} {'nível':22} {'erro RMS':>9} {'erro máx':>9} {'ângulo máx':>11}")
    for c, (nome, f) in enumerate(TRAJ.items()):
        t, p = f()
        Xr3, _ = referencia(t, p, 3)
        ax[0, c].plot(p[:, 0], p[:, 1], "k--", lw=1.2, label="referência")
        for nv in (1, 2, 3):
            Xr, Ur = referencia(t, p, nv)
            X, _ = simular(t, Xr, Ur, K)
            e = erro_pos(X, Xr3)
            log(f"   {nome:10} {NIVEIS[nv]:22} {np.sqrt(np.nanmean(e**2))*100:7.2f} cm "
                f"{np.nanmax(e)*100:7.2f} cm {np.degrees(np.nanmax(np.abs(X[:, 6:8]))):9.1f}°")
            ax[0, c].plot(X[:, 0], X[:, 1], color=CORES[nv], lw=1.6, label=NIVEIS[nv])
            ax[1, c].plot(t, e * 100, color=CORES[nv], lw=1.6, label=NIVEIS[nv])
        ax[0, c].set_title(nome); ax[0, c].set_aspect("equal", "datalim")
        ax[0, c].set_xlabel("x [m]"); ax[0, c].set_ylabel("y [m]")
        ax[1, c].set_xlabel("t [s]"); ax[1, c].set_ylabel("erro de posição [cm]")
        for a in ax[:, c]:
            a.grid(alpha=.3)
    ax[0, 0].legend(fontsize=8); ax[1, 0].legend(fontsize=8)
    fig.suptitle("Seguimento de trajetória: vista de cima (em cima) e erro de posição (embaixo)")


def sintonia(fig, log=print):
    log("Fase 5d — Sintonia: pesos Q e R no oito, com empuxo 10% menor e vento de 0,5 m/s² em x")
    A, B, _ = matrizes()
    t, p = oito()
    Xr, Ur = referencia(t, p, 3)
    casos = {"A: Bryson do documento (pos 10 cm)": pesos(),
             "B: posição mais rígida (pos 2 cm)": pesos(pos=0.02),
             "C: econômico (pos 30 cm, ang 5°)": pesos(pos=0.3, ang_deg=5)}
    ax = fig.subplots(1, 2)
    for (nome, (Q, R)), cor in zip(casos.items(), ["#1D9E75", "#7F77DD", "#BA7517"]):
        K = lqr(Q, R)
        X, U = simular(t, Xr, Ur, K, eficiencia=0.9, vento=(0.5, 0.0, 0.0))
        e = erro_pos(X, Xr)
        log(f"   {nome:36} erro RMS {np.sqrt(np.mean(e**2))*100:5.1f} cm   pico |u2|,|u3| "
            f"{np.max(np.abs(U[:, 1:3])):6.1f} rad/s²   polo mais lento {np.max(np.linalg.eigvals(A - B @ K).real):.2f}")
        ax[0].plot(t, e * 100, color=cor, lw=1.6, label=nome)
        ax[1].plot(t, np.abs(U[:, 2]), color=cor, lw=1.2, label=nome)
    ax[0].set_ylabel("erro de posição [cm]"); ax[1].set_ylabel("|u₃| = |θ̈| [rad/s²]")
    for a in ax:
        a.set_xlabel("t [s]"); a.grid(alpha=.3)
    ax[0].legend(fontsize=8)
    fig.suptitle("Sintonia (com bateria fraca e vento): menos erro custa mais esforço")


def discreto(fig, log=print):
    log("Fase 6 — Discretização (ZOH) e controlador digital (oito, empuxo 10% menor + vento)")
    Q, R = pesos(); K = lqr(Q, R)
    t, p = oito()
    Xr, Ur = referencia(t, p, 3)
    pert = dict(eficiencia=0.9, vento=(0.5, 0.0, 0.0))
    rms = lambda e: np.sqrt(np.nanmean(e**2)) * 100 if np.all(np.isfinite(e)) else np.inf
    ax = fig.subplots(1, 2, sharey=True)
    for f, cor in [(500, "#1D9E75"), (50, "#7F77DD"), (10, "#D85A30")]:
        dt = 1 / f
        Ad, Bd = discretizar(dt)
        Kd = np.asarray(control.dlqr(Ad, Bd, Q * dt, R * dt)[0])
        rho_d = np.max(np.abs(np.linalg.eigvals(Ad - Bd @ Kd)))
        rho_c = np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K)))
        dif = np.max(np.abs(Kd - K)) / np.max(np.abs(K)) * 100
        ed = erro_pos(simular(t, Xr, Ur, Kd, f_ctrl=f, **pert)[0], Xr)
        ec = erro_pos(simular(t, Xr, Ur, K, f_ctrl=f, **pert)[0], Xr)
        log(f"   {f:4d} Hz (Δt = {dt*1e3:4.1f} ms): |Kd − K| = {dif:5.1f}% de K;  "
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


def robustez(fig, log=print):
    log("Fase 5c — Robustez: planta diferente do modelo (círculo, planicidade completa)")
    t, p = circulo()
    Xr, Ur = referencia(t, p, 3)
    K = lqr(); K0 = np.zeros_like(K)
    casos = [("modelo perfeito", {}), ("empuxo 10% menor (bateria fraca)", {"eficiencia": 0.9}),
             ("vento constante de 0,5 m/s² em x", {"vento": (0.5, 0.0, 0.0)})]
    ax = fig.subplots(1, 3, sharey=True)
    for c, (nome, pert) in enumerate(casos):
        for Kx, rot, cor in [(K0, "só u_ref (sem realimentação)", "#D85A30"), (K, "u_ref − K(x − x_ref)", "#1D9E75")]:
            e = erro_pos(simular(t, Xr, Ur, Kx, **pert)[0], Xr)
            fim = e[~np.isnan(e)][-1] if np.any(~np.isnan(e)) else np.inf
            log(f"   {nome:34} {rot:30} erro RMS {np.sqrt(np.nanmean(e**2))*100:8.2f} cm   erro final {fim*100:8.2f} cm")
            ax[c].plot(t, np.minimum(e * 100, 200), color=cor, lw=1.6, label=rot)
        ax[c].set_title(nome, fontsize=10); ax[c].set_xlabel("t [s]"); ax[c].grid(alpha=.3)
    ax[0].set_ylabel("erro de posição [cm]"); ax[0].set_ylim(0, 60); ax[0].legend(fontsize=8)
    fig.suptitle("Por que precisamos de K: sem realimentação, qualquer diferença entre modelo e drone acumula erro")


def propulsao(fig, log=print):
    log("Fase 1/5 — Propulsão: rotação dos motores (rad/s) exigida por cada trajetória")
    w_h = omega(G)
    log(f"   F_i = KF·ω²,  KF = {KF:.2e} N·s²/rad²,  m = {M*1e3:.1f} g")
    log(f"   hover: u1 = g → ω_hover = sqrt(m·g/(4·KF)) = {w_h:.0f} rad/s ({w_h*60/(2*np.pi):.0f} RPM)")
    log(f"   máximo: ω_max = {OMEGA_MAX:.0f} rad/s → F_total = {4*KF*OMEGA_MAX**2:.3f} N → u1_max = {4*KF*OMEGA_MAX**2/M:.2f} m/s²")
    K = lqr()
    ax = fig.subplots()
    for (nome, f), cor in zip(TRAJ.items(), ["#1D9E75", "#7F77DD", "#D85A30"]):
        t, p = f()
        Xr, Ur = referencia(t, p, 3)
        w = omega(simular(t, Xr, Ur, K)[1][:, 0])
        log(f"   {nome:10} ω de {w.min():5.0f} a {w.max():5.0f} rad/s   "
            f"(máx. {100*w.max()/OMEGA_MAX:4.1f}% de ω_max; folga de {OMEGA_MAX - w.max():4.0f} rad/s)")
        ax.plot(t, w, color=cor, lw=1.6, label=nome)
    ax.axhline(w_h, color="gray", ls=":", lw=1, label=f"ω_hover = {w_h:.0f} rad/s")
    ax.axhline(OMEGA_MAX, color="red", ls="--", lw=1, label=f"ω_max = {OMEGA_MAX:.0f} rad/s")
    ax.set_ylim(1700, 2700); ax.set_xlabel("t [s]"); ax.set_ylabel("rotação média ω [rad/s]")
    ax.grid(alpha=.3); ax.legend(fontsize=8, ncol=3, loc="upper right")
    fig.suptitle("Rotação média dos motores durante as trajetórias (planicidade completa)")


def limite_angulo(fig, log=print):
    log(f"Limite de inclinação do firmware (±{ANG_MAX_DEG:.0f}°): até que velocidade o círculo é viável?")
    a_max = G * np.tan(np.radians(ANG_MAX_DEG))
    r = 0.5
    v_max = np.sqrt(a_max * r); T_min = 2 * np.pi * r / v_max
    log(f"   aceleração horizontal máxima a altura constante: g·tan({ANG_MAX_DEG:.0f}°) = {a_max:.2f} m/s²")
    log(f"   círculo de raio {r} m: v²/r ≤ g·tan(20°) → v ≤ {v_max:.2f} m/s → período ≥ {T_min:.2f} s")
    K = lqr()
    ang_teo, ang_ref, vels = [], [], []
    for Tp in [6, 5, 4, 3.5, 3, 2.5, 2.2, 2.0, 1.8, 1.6, 1.4]:
        v = 2 * np.pi * r / Tp
        t, p = circulo(T=4 * Tp + 5, periodo=Tp, raio=r)
        Xr, Ur = referencia(t, p, 3)
        X, _ = simular(t, Xr, Ur, K)
        ang_teo.append(np.degrees(np.arctan(v**2 / (r * G))))
        ang_ref.append(np.degrees(np.max(np.abs(Xr[:, 6:8]))))
        vels.append(v)
        log(f"   período {Tp:4.1f} s, v = {v:4.2f} m/s: inclinação teórica {ang_teo[-1]:5.1f}°, "
            f"pedida pela referência {ang_ref[-1]:5.1f}°, simulada {np.degrees(np.nanmax(np.abs(X[:, 6:8]))):5.1f}°  → "
            f"{'dentro' if ang_ref[-1] <= ANG_MAX_DEG else 'ACIMA do limite'}")
    ax = fig.subplots()
    ax.plot(vels, ang_teo, "k--", lw=1.2, label="teórica: arctan(v²/(r g))")
    ax.plot(vels, ang_ref, "o-", color="#1D9E75", lw=1.8, label="máxima pedida pela referência")
    ax.axhline(ANG_MAX_DEG, color="red", ls="--", lw=1, label=f"limite do firmware ({ANG_MAX_DEG:.0f}°)")
    ax.axvline(v_max, color="gray", ls=":", lw=1)
    ax.text(v_max + 0.02, 3, f"v_max = {v_max:.2f} m/s\n(período {T_min:.2f} s)", fontsize=8, color="gray")
    ax.set_xlabel("velocidade no círculo de raio 0,5 m [m/s]"); ax.set_ylabel("inclinação máxima [graus]")
    ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.suptitle("Inclinação exigida pelo círculo × limite de 20° do firmware")


# nome: (título do botão, função, arquivo da figura no documento ou None, tamanho em polegadas)
ANALISES = {
    "analise":       ("Fases 1–3: análise e ganho K", analise, None, (8, 4)),
    "propulsao":     ("Propulsão (rotação dos motores)", propulsao, "fase5_rotacao_motores.png", (10, 3.6)),
    "limite_angulo": ("Limite de 20° no círculo", limite_angulo, "fase4_limite_angulo.png", (8, 3.6)),
    "linear":        ("5a: malha fechada linear", linear, "fase5a_linear.png", (10, 3.4)),
    "trajetoria":    ("5b: trajetórias", trajetoria, "fase5b_trajetorias.png", (13, 7.5)),
    "robustez":      ("5c: robustez", robustez, "fase5c_robustez.png", (13, 3.6)),
    "sintonia":      ("5d: sintonia Q e R", sintonia, "fase5d_sintonia.png", (11, 3.6)),
    "discreto":      ("6: discretização", discreto, "fase6_discreto.png", (11, 3.6)),
}
