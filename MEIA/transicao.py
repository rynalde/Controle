"""Fase E (início): da nova atribuição às referências de voo, separado da decisão.

decisão (negociação) → plano (este módulo) → verificações → execução (crazysim_multi).
Uma atribuição viável não garante uma transição segura. O plano só é executado se:
  - a separação mínima prevista entre todos os drones for ≥ D_MIN;
  - para cada drone que se move, a exigência do próprio plano (Q_req da referência, depois do trecho 1)
    couber na sua capacidade conservadora menos delta, e o plano não descer abaixo de Z_MIN.

Plano de quem troca de lugar, a partir do estado MEDIDO (posição e velocidade):
  1. segurar a posição medida até o drone parar: |v|/a_disponível + T_ASSENTAR. Uma referência que
     aceita descer (travagem suave) deixou o A1 degradado cair até 0,23 m no CrazySim; segurar a posição
     faz a malha usar logo o empuxo máximo (0,37 m). info["queda_minima"] é a cota física |v_z|²/(2·a);
  2. volta à altura de voo no mesmo x, y;
  3. sai por uma faixa lateral própria (y = ±FAIXA, ±2·FAIXA, …), anda em x e entra no lugar novo.
Trechos 2 e 3 são de 7.ª ordem (simulador.modelo); a duração de cada trecho cresce até o plano caber.
"""
import numpy as np

from simulador.modelo import G, referencia, waypoints

from .modelo import q_req_referencia

D_MIN = 0.4       # m, separação mínima prevista (decisão de engenharia)
Z_MIN = 0.3       # m, altura mínima de um plano
FAIXA = 0.6       # m, afastamento lateral de cada faixa
T_SEG = 2.5       # s, menor duração de um trecho
T_SEG_MAX = 8.0   # s, maior duração tentada
T_ASSENTAR = 1.0  # s, tempo extra para o drone assentar depois de parar (resposta do motor, integrador)


def faixas(n: int) -> list[float]:
    return [(1 if k % 2 == 0 else -1) * FAIXA * (k // 2 + 1) for k in range(n)]


def segurar(p0, v0, a_lim: float, dt: float) -> np.ndarray:
    """Posições do trecho 1: p0 parado durante |v0|/a_lim + T_ASSENTAR (nada se o drone já está parado)."""
    p0 = np.asarray(p0, float)
    rapidez = float(np.linalg.norm(v0))
    if rapidez < 1e-3:
        return p0[None, :]
    return np.repeat(p0[None, :], int(round((rapidez / a_lim + T_ASSENTAR) / dt)), axis=0)


def _trajeto(a, b, y_faixa, dt, t_seg):
    sobe = [[a[0], a[1], b[2]]] if abs(a[2] - b[2]) > 0.05 else []   # desnível pequeno: corrige-se na faixa
    pts = [a, *sobe, [a[0], a[1] + y_faixa, b[2]], [b[0], b[1] + y_faixa, b[2]], b]
    return waypoints(pts, t_seg, 1.0, dt)[1]


def planear(origem: dict, destino: dict, dt: float, t_seg: float = T_SEG, direto: bool = False,
            vel: dict | None = None, q_lim: dict | None = None, reserva: float = 0.0):
    """Referências (x_ref, u_ref) de todos os drones, com o mesmo tempo t, e o diagnóstico de cada móvel.

    vel: velocidade medida de cada drone (sem ela, parte do repouso). q_lim: capacidade conservadora − delta
    de cada drone (sem ela, não limita). reserva (= delta): para parar, o drone pode usá-la. direto=True liga
    origem e destino em linha reta, só para mostrar que a verificação de separação o recusa.
    Devolve (t, refs, info), info[i] = {q_req, q_lim, z_min, queda_minima, t_seg, exequivel} por drone que se move.
    """
    moveis = [i for i in sorted(origem) if np.linalg.norm(np.subtract(destino[i], origem[i])) > 1e-6]
    perfis, info = {}, {}
    for k, i in enumerate(moveis):
        a, b = np.asarray(origem[i], float), np.asarray(destino[i], float)
        lim = None if q_lim is None else q_lim[i]
        if direto:
            perfis[i] = waypoints([a, a, b, b], t_seg, 1.0, dt)[1]
            info[i] = dict(q_req=q_req_referencia(referencia(np.arange(len(perfis[i])) * dt, perfis[i], 3)[0], dt),
                           q_lim=lim, z_min=float(perfis[i][:, 2].min()), t_seg=t_seg, exequivel=True)
            continue
        v0 = np.zeros(3) if vel is None else np.asarray(vel[i], float)
        a_disp = max((lim or 2 * G) + reserva - G, 0.05)          # m/s², aceleração vertical para cima
        trava = segurar(a, v0, a_disp, dt)
        for ts in np.arange(t_seg, T_SEG_MAX + 1e-9, 0.5):
            p = np.vstack([trava, _trajeto(trava[-1], b, faixas(len(moveis))[k], dt, ts)[1:]])
            X = referencia(np.arange(len(p)) * dt, p, 3)[0]
            q = q_req_referencia(X[len(trava) + 1:], dt)
            if lim is None or q <= lim:
                break
        perfis[i] = p
        info[i] = dict(q_req=q, q_lim=lim, z_min=float(p[:, 2].min()), t_seg=float(ts),
                       queda_minima=float(max(-v0[2], 0.0) ** 2 / (2 * a_disp)),
                       exequivel=(lim is None or q <= lim) and float(p[:, 2].min()) >= Z_MIN)
    L = max([len(p) for p in perfis.values()], default=2)     # ninguém se move: plano parado de 2 amostras
    t = np.arange(L) * dt
    refs = {}
    for i in origem:
        p = perfis.get(i, np.asarray(origem[i], float)[None, :])
        p = np.vstack([p, np.repeat(p[-1:], L - len(p), axis=0)])          # quem acaba antes espera parado
        refs[i] = referencia(t, p, 3)
    return t, refs, info


def separacao_minima(refs: dict[str, tuple[np.ndarray, np.ndarray]]) -> float:
    ids = sorted(refs)
    return min((float(np.min(np.linalg.norm(refs[a][0][:, 0:3] - refs[b][0][:, 0:3], axis=1)))
                for k, a in enumerate(ids) for b in ids[k + 1:]), default=np.inf)


def inclinacao_maxima(refs) -> float:
    """rad, maior φ ou θ de referência (deve ficar abaixo do limite da malha externa)."""
    return max(float(np.max(np.abs(x[:, 6:8]))) for x, _ in refs.values())
