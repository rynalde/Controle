"""Resumo dos voos de tools/sim_uv.sh: métricas com a posição verdadeira e figura das perturbações.

Uso: python tools/analisar_voos.py [pasta]      (padrão: out/sim_uv)
Para cada teste lê o CSV do voo (posição estimada pelo Kalman, comandos do LQR) e as poses
verdadeiras do simulador (60 Hz), alinha os dois relógios e calcula erro e recuperação.
"""
import os
import json
import sys

import numpy as np

try:  # sem matplotlib (como no contêiner) sai só a tabela
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

BASE = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out", "sim_uv")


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

NOMES = {"hover": "Hover", "degrau": "Degrau", "circulo": "Círculo", "oito": "Oito", "waypoints": "Waypoints",
         "empurrao_y": "Empurrão lateral", "empurrao_z": "Empurrão p/ baixo", "vento_x": "Vento 2 m/s",
         "massa_10": "Massa +10 %", "turbulencia_oito": "Oito + turbulência"}

if __name__ == "__main__":
    existe = lambda r: os.path.exists(f"{BASE}/{r}/voo.csv") and os.path.exists(f"{BASE}/{r}/poses.npz")
    res = {}
    print(f"\n{'teste':20} {'erro RMS':>9} {'máximo':>8} {'regime':>8} {'volta <3 cm':>12}")
    for r in NOMES:
        if not existe(r):
            continue
        try:
            m = metricas(carregar(r))
        except Exception as erro:  # um voo abortado não impede o resumo dos outros
            print(f"{NOMES[r]:20} não analisado ({erro})")
            continue
        res[r] = m
        volta = "" if "t_rec" not in m else (f"{m['t_rec']:.1f} s" if m["recuperou"] else "não volta")
        print(f"{NOMES[r]:20} {m['rms']:7.1f} cm {m['max']:6.1f} cm {m['regime']:6.1f} cm {volta:>12}")
    json.dump(res, open(f"{BASE}/metricas.json", "w"), indent=1)
    testes = [x for x in TESTES if existe(x[0])] if plt is not None else []
    if testes:
        fig, ax = plt.subplots(len(testes), 2, figsize=(13, 3.0 * len(testes)), squeeze=False)
        for k, (r, titulo, eixo) in enumerate(testes):
            D = carregar(r)
            nome = "xyz"[eixo]
            a = ax[k, 0]
            a.plot(D["t"], (D["real"][:, eixo] - D["ref"][:, eixo]) * 100, color="#eb6834", lw=2, label=f"{nome} real − referência")
            a.plot(D["t"], (D["est"][:, eixo] - D["ref"][:, eixo]) * 100, color="#2a78d6", lw=1.2, ls="--", label=f"{nome} estimado (Kalman)")
            a.set_ylabel("desvio [cm]"); a.set_title(titulo, fontsize=11, loc="left")
            b = ax[k, 1]
            if eixo == 2:
                b.plot(D["t"], D["u1"], color="#6250d6", lw=1.6, label="u1 comandado"); b.axhline(9.81, color="#888780", lw=1, ls=":")
                b.set_ylabel("u1 [m/s²]")
            else:
                b.plot(D["t"], D["theta"] if eixo == 0 else D["phi"], color="#6250d6", lw=1.6, label=("θ" if eixo == 0 else "φ") + " comandado")
                b.set_ylabel("ângulo [°]")
            for c in (a, b):
                if D["tp"] is not None:
                    c.axvline(D["tp"], color="#e34948", lw=1, ls=":")
                c.grid(alpha=0.3); c.legend(fontsize=8, loc="upper right")
        ax[-1, 0].set_xlabel("t [s]"); ax[-1, 1].set_xlabel("t [s]")
        fig.suptitle("Resposta do LQR em cascata a perturbações no CrazySim (linha vermelha: início da perturbação)")
        fig.tight_layout(); fig.savefig(f"{BASE}/perturbacoes.png", dpi=130)
        print(f"\nFigura das perturbações: {os.path.relpath(BASE)}/perturbacoes.png")
