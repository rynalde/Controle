"""Figuras e métricas dos testes de perturbação no CrazySim.

Para cada teste lê o CSV do voo (posição estimada pelo Kalman, comandos do LQR) e as poses
verdadeiras do simulador (60 Hz), alinha os dois relógios e desenha a resposta.
"""
import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BASE = "/home/claude/cs/work/pert"


def alinhar(t_lqr, p_lqr, t_sim, pos_sim):
    """t_sim = τ + s·t_lqr e pos_sim = pos_csv + c, por mínimos quadrados em grade."""
    melhor = None
    for s in np.arange(0.80, 1.001, 0.01):
        for tau in np.arange(0, t_sim[-1] - s * t_lqr[-1], 0.02):
            ps = np.column_stack([np.interp(tau + s * t_lqr, t_sim, pos_sim[:, i]) for i in range(3)])
            c = (ps - p_lqr)[: len(p_lqr) // 5].mean(0)  # origem pelo trecho antes da perturbação
            custo = np.mean(np.sum((ps - p_lqr - c) ** 2, 1)[: len(p_lqr) // 5])
            if melhor is None or custo < melhor[0]:
                melhor = (custo, tau, s, c)
    return melhor[1:]


def carregar(rotulo):
    d = np.genfromtxt(f"{BASE}/{rotulo}/voo.csv", delimiter=",", names=True)
    pz = np.load(f"{BASE}/{rotulo}/poses.npz")
    t = d["t"]
    est = np.column_stack([d["x"], d["y"], d["z"]])
    ref = np.column_stack([d["x_ref"], d["y_ref"], d["z_ref"]])
    tau, s, c = alinhar(t, est, pz["t"], pz["qpos"][:, :3])
    ts = tau + s * t
    real = np.column_stack([np.interp(ts, pz["t"], pz["qpos"][:, i]) for i in range(3)]) - c
    t_pert = float(pz["t_pert"])
    tp = (t_pert - tau) / s if t_pert > 0 else None
    return dict(t=t, est=est, ref=ref, real=real, tp=tp, s=s,
                phi=np.degrees(d["phi_cmd"]), theta=np.degrees(d["theta_cmd"]), u1=d["u1_cmd"],
                vx=d["vx"], vy=d["vy"])


def metricas(D, limiar=0.03):
    e = np.linalg.norm(D["real"] - D["ref"], axis=1)
    m = dict(rms=np.sqrt(np.mean(e**2)) * 100, max=e.max() * 100,
             regime=np.mean(e[D["t"] > D["t"][-1] - 2]) * 100)
    if D["tp"] is not None:
        apos = D["t"] >= D["tp"]
        m["t_pico"] = D["t"][np.argmax(e * apos)] - D["tp"]
        fora = np.nonzero((e > limiar) & apos)[0]
        m["t_rec"] = (D["t"][fora[-1]] - D["tp"]) if len(fora) else 0.0
        m["recuperou"] = bool(len(fora) == 0 or D["t"][fora[-1]] < D["t"][-1] - 0.5)
    return {k: (round(float(v), 2) if not isinstance(v, bool) else v) for k, v in m.items()}


TESTES = [
    ("empurrao_y", "Empurrão lateral: 0,06 N em +y por 0,3 s", 1),
    ("empurrao_z", "Empurrão para baixo: 0,15 N por 0,2 s", 2),
    ("vento_x", "Vento constante de 2 m/s em +x (degrau)", 0),
    ("massa_10", "Drone 10 % mais pesado (todo o voo)", 2),
]

if __name__ == "__main__":
    res = {}
    fig, ax = plt.subplots(len(TESTES), 2, figsize=(13, 3.0 * len(TESTES)))
    for k, (r, titulo, eixo) in enumerate(TESTES):
        D = carregar(r)
        res[r] = metricas(D)
        nome = "xyz"[eixo]
        a = ax[k, 0]
        a.plot(D["t"], (D["real"][:, eixo] - D["ref"][:, eixo]) * 100, color="#eb6834", lw=2, label=f"{nome} real − referência")
        a.plot(D["t"], (D["est"][:, eixo] - D["ref"][:, eixo]) * 100, color="#2a78d6", lw=1.2, ls="--", label=f"{nome} estimado (Kalman)")
        a.set_ylabel("desvio [cm]")
        a.set_title(titulo, fontsize=11, loc="left")
        b = ax[k, 1]
        if eixo == 2:
            b.plot(D["t"], D["u1"], color="#6250d6", lw=1.6, label="u1 comandado")
            b.axhline(9.81, color="#888780", lw=1, ls=":")
            b.set_ylabel("u1 [m/s²]")
        else:
            ang = D["theta"] if eixo == 0 else D["phi"]
            b.plot(D["t"], ang, color="#6250d6", lw=1.6, label=("θ" if eixo == 0 else "φ") + " comandado")
            b.set_ylabel("ângulo [°]")
        for c in (a, b):
            if D["tp"] is not None:
                c.axvline(D["tp"], color="#e34948", lw=1, ls=":")
            c.grid(alpha=0.3)
            c.legend(fontsize=8, loc="upper right")
        if k == len(TESTES) - 1:
            a.set_xlabel("t [s]")
            b.set_xlabel("t [s]")
        print(r, res[r], "| escala de tempo", round(D["s"], 2))
    fig.suptitle("Resposta do LQR em cascata a perturbações no CrazySim (linha vermelha: início da perturbação)")
    fig.tight_layout()
    fig.savefig(f"{BASE}/perturbacoes.png", dpi=130)

    D = carregar("turbulencia_oito")
    res["turbulencia_oito"] = metricas(D)
    print("turbulencia_oito", res["turbulencia_oito"])
    json.dump(res, open(f"{BASE}/metricas.json", "w"), indent=1)
