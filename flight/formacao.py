"""Formação por referências de posição sincronizadas para o controlador de cada Crazyflie.

O PC planeja as trilhas, envia os setpoints e supervisiona o voo. O firmware controla posição,
atitude e empuxo. Decolagem e pouso usam o high-level commander.
"""
import csv
import signal
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from itertools import permutations
from datetime import datetime, timezone

import numpy as np

from flight.sim.malha_externa import F_CTRL
from flight.sim.modelo import referencia, suave7, trajetoria, waypoints

from . import config
from .checagens import pre_voo
from .config import C
from .voo import Parar, descida_as_cegas, perda_parcial_lighthouse, pousar

F, E = C.formacao, C.envelope
TRAJETORIAS = ["hover", "circulo", "oito", "waypoints"]
FORMAS_FIXAS = ["triangulo", "v", "linha_x", "linha_y"]
FORMA_PARTIDA = "posicao_inicial"
FORMAS = [FORMA_PARTIDA, *FORMAS_FIXAS]


# ---------------------------------------------------------------------------------------------- geometria
def _rot_z(angulo_deg):
    rad = np.radians(float(angulo_deg))
    c, s = np.cos(rad), np.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def deslocamentos(n, forma="triangulo", espacamento=None, rotacao_deg=0.0,
                  lado_linha=F.lado_linha, lado_triangulo=F.lado_triangulo):
    """Δp_i (n × 3) em torno do centroide para a geometria, espaçamento (m) e rotação (°) escolhidos."""
    if n not in (2, 3):
        raise ValueError("A formação é de 2 ou 3 drones.")
    if forma not in FORMAS_FIXAS:
        raise ValueError(f"Forma fixa desconhecida: {forma!r} ({', '.join(FORMAS_FIXAS)}).")
    esp = float(lado_linha if n == 2 else lado_triangulo) if espacamento is None else float(espacamento)
    if not np.isfinite(esp) or esp <= 0:
        raise ValueError("O espaçamento da formação deve ser um número positivo.")

    if n == 2:
        if forma == "linha_x":
            D = np.array([[esp / 2, 0.0, 0.0], [-esp / 2, 0.0, 0.0]])
        else:
            D = np.array([[0.0, esp / 2, 0.0], [0.0, -esp / 2, 0.0]])
    else:
        if forma == "triangulo":
            r = esp / np.sqrt(3)
            a = np.radians([0.0, 120.0, 240.0])
            D = np.stack([r * np.cos(a), r * np.sin(a), 0 * a], 1)
        elif forma == "v":
            # Cunha em V (abertura 90°): líder à frente (+x), alas a 'esp' do líder, centrada na origem.
            d = esp / np.sqrt(2)
            D = np.array([
                [2.0 / 3.0 * d, 0.0, 0.0],
                [-1.0 / 3.0 * d, d, 0.0],
                [-1.0 / 3.0 * d, -d, 0.0],
            ])
        elif forma == "linha_x":
            D = np.array([[esp, 0.0, 0.0], [0.0, 0.0, 0.0], [-esp, 0.0, 0.0]])
        else:  # linha_y
            D = np.array([[0.0, 0.0, 0.0], [0.0, esp, 0.0], [0.0, -esp, 0.0]])

    if rotacao_deg:
        D = D @ _rot_z(rotacao_deg).T
    return D


def _deslocamentos_partida(P):
    xy = P[:, :2]
    return np.column_stack((xy - xy.mean(axis=0), np.zeros(len(P))))


def geometria_da_partida(P, forma, espacamento=None, rotacao=0.0):
    if forma == FORMA_PARTIDA:
        return _deslocamentos_partida(P)
    return deslocamentos(len(P), forma=forma, espacamento=espacamento, rotacao_deg=rotacao)


def distancia_minima(P):
    return min(np.linalg.norm(P[i] - P[j]) for i in range(len(P)) for j in range(i + 1, len(P)))


def _distancia_minima_trajetoria(posicoes):
    """posicoes: (T, n, 3). Devolve a menor distância entre quaisquer dois drones em qualquer instante."""
    n = posicoes.shape[1]
    menor = np.inf
    par = (0, 1)
    for i in range(n):
        for j in range(i + 1, n):
            d = float(np.linalg.norm(posicoes[:, i] - posicoes[:, j], axis=1).min())
            if d < menor:
                menor, par = d, (i, j)
    return menor, par


def semieixos_area(area):
    """Valida as dimensões livres em metros e devolve as meias larguras em X e Y."""
    if not isinstance(area, (tuple, list)) or len(area) != 2 or any(type(v) not in (float, int) for v in area):
        raise ValueError("A área da formação precisa de duas dimensões em metros (X e Y).")
    if not all(2 * F.folga_borda < v <= F.area_max + 1e-9 for v in area):
        raise ValueError(f"Cada dimensão da formação deve ser maior que {2 * F.folga_borda:.2f} m "
                         f"e de até {F.area_max:.2f} m.")
    return np.asarray(area, dtype=float) / 2


def centro_da_area(P, centro=None):
    partida = P.mean(axis=0)
    if centro is None:
        return partida
    xy = np.asarray(centro, dtype=float)
    if xy.shape != (2,) or not np.isfinite(xy).all():
        raise ValueError("O centro da área precisa de coordenadas X e Y finitas, em metros.")
    return np.r_[xy, partida[2]]


def _validar_altura(altura):
    h = float(F.altura if altura is None else altura)
    if not np.isfinite(h) or not (F.altura_min - 1e-9 <= h <= F.altura_max_ref + 1e-9):
        raise ValueError(f"A altura da formação deve ficar entre {F.altura_min:.2f} m e {F.altura_max_ref:.2f} m.")
    return h


def _validar_escala(escala):
    e = float(1.0 if escala is None else escala)
    if not np.isfinite(e) or not (0.1 - 1e-9 <= e <= 1.0 + 1e-9):
        raise ValueError("A escala da trajetória deve ficar entre 10% e 100%.")
    return e


def _validar_velocidade(velocidade):
    v = float(1.0 if velocidade is None else velocidade)
    if not np.isfinite(v) or not (0.4 - 1e-9 <= v <= 1.6 + 1e-9):
        raise ValueError("A velocidade da trajetória deve ficar entre 0,4× e 1,6×.")
    return v


def _transicao_formacao(D_ini, D_alvo, centroide_xy, altura, dt, t_trans=2.5):
    """Transição suave (suave7) da geometria inicial no solo D_ini para a formação alvo D_alvo.
    Usa a melhor rotação 2D (Kabsch) para girar a formação sem cruzar o centro."""
    diff = np.linalg.norm(D_alvo[:, :2] - D_ini[:, :2], axis=1).max()
    if diff < 1e-6:
        return None
    # Melhor ângulo de rotação 2D entre D_ini e D_alvo
    cross = np.sum(D_ini[:, 0] * D_alvo[:, 1] - D_ini[:, 1] * D_alvo[:, 0])
    dot = np.sum(D_ini[:, 0] * D_alvo[:, 0] + D_ini[:, 1] * D_alvo[:, 1])
    ang = float(np.arctan2(cross, dot))
    # D_alvo desrotacionado para interpolar forma/escala linearmente enquanto gira por ang
    c0, s0 = np.cos(-ang), np.sin(-ang)
    R0 = np.array([[c0, -s0], [s0, c0]])
    D_alvo_alinhado = D_alvo[:, :2] @ R0.T

    n_amostras = max(2, int(round(t_trans / dt)))
    s = suave7(np.linspace(0.0, 1.0, n_amostras, endpoint=False))
    pos = np.zeros((n_amostras, len(D_ini), 3))
    for k, sk in enumerate(s):
        th = sk * ang
        c, sn = np.cos(th), np.sin(th)
        R = np.array([[c, -sn], [sn, c]])
        dk = ((1.0 - sk) * D_ini[:, :2] + sk * D_alvo_alinhado) @ R.T
        pos[k, :, :2] = centroide_xy + dk
        pos[k, :, 2] = altura
    return pos


def _escalar_tempo(t, pos_3d, velocidade, dt):
    """Reamostra pos_3d (T, ...) para uma nova velocidade mantendo passo constante dt."""
    if abs(velocidade - 1.0) < 1e-6 or len(t) < 2:
        return t, pos_3d
    T_novo = t[-1] / velocidade
    t_novo = np.arange(0.0, T_novo + 0.5 * dt, dt)
    t_orig = np.clip(t_novo * velocidade, t[0], t[-1])
    forma_orig = pos_3d.shape[1:]
    flat = pos_3d.reshape(len(t), -1)
    out = np.column_stack([np.interp(t_orig, t, flat[:, c]) for c in range(flat.shape[1])])
    return t_novo, out.reshape((len(t_novo), *forma_orig))


def referencia_do_centroide(nome, centroide, D, semieixos, altura=F.altura, escala=1.0,
                            velocidade=1.0, dt=1 / F_CTRL, centro_area=None):
    """Encaixa o caminho horizontal junto com os deslocamentos dos drones, mantendo a altura."""
    t, caminho = trajetoria(nome, dt)
    t, caminho = _escalar_tempo(t, caminho, velocidade, dt)
    xy = caminho[:, :2] - caminho[0, :2]
    if nome == "hover":
        p = np.column_stack((centroide[:2] + xy, np.full(len(t), altura)))
        X, U = referencia(t, p, 3)
        return t, X, U

    centro_area = centroide if centro_area is None else centro_area
    d_min, d_max = D[:, :2].min(axis=0), D[:, :2].max(axis=0)
    folga = 2 * (semieixos - F.folga_borda) - (d_max - d_min)
    if np.any(folga < -1e-9):
        raise ValueError("A área é pequena demais para esta formação e trajetória com a folga de borda.")

    # Só o caminho do centroide gira; os deslocamentos dos drones e a área ficam nos eixos da sala.
    x, y = xy.T
    orientacoes = (xy, np.column_stack((y, -x)), np.column_stack((-y, x)), -xy)
    melhor_escala, melhor_distancia, melhor_caminho = 0.0, np.inf, xy
    centro_util = centro_area[:2] - (d_min + d_max) / 2
    for candidato in orientacoes:
        minimo, maximo = candidato.min(axis=0), candidato.max(axis=0)
        excursao = maximo - minimo
        fatores = np.divide(folga, excursao, out=np.ones_like(folga), where=excursao > 1e-9)
        escala_max = min(1.0, float(fatores.min()))
        caminho_candidato = centro_util + (escala_max * escala) * (candidato - (minimo + maximo) / 2)
        distancia = np.linalg.norm(caminho_candidato[0] - centroide[:2])
        if (escala_max > melhor_escala + 1e-9
                or (abs(escala_max - melhor_escala) <= 1e-9 and distancia < melhor_distancia - 1e-9)):
            melhor_escala, melhor_distancia, melhor_caminho = escala_max, distancia, caminho_candidato
    if melhor_escala <= 1e-9:
        raise ValueError("A área é pequena demais para esta formação e trajetória com a folga de borda.")
    if melhor_distancia > 1e-6:
        passos = int(np.ceil(max(2.5, (35 / 16) * melhor_distancia / F.velocidade_retorno) / dt))
        avancos = suave7(np.arange(passos) / passos)
        entrada = centroide[:2] + avancos[:, None] * (melhor_caminho[0] - centroide[:2])
        melhor_caminho = np.concatenate((entrada, melhor_caminho))
        t = np.arange(len(melhor_caminho)) * dt
    p = np.column_stack((melhor_caminho, np.full(len(t), altura)))
    X, U = referencia(t, p, 3)
    return t, X, U


def _posicoes_pontos_formacao(pontos_formacao, centroide, D, altura, velocidade=1.0,
                              t_seg=2.5, t_fim=1.5, dt=1 / F_CTRL):
    """Gera as trajetórias 3D (T, n, 3) de todos os drones quando a formação inteira segue
    uma sequência de waypoints [dx, dy, dz, rot_deg] em torno do centroide de decolagem."""
    if not isinstance(pontos_formacao, (list, tuple)) or not len(pontos_formacao):
        raise ValueError("Informe ao menos um waypoint para a trajetória da formação.")
    lista = [[0.0, 0.0, 0.0, 0.0]]
    for pt in pontos_formacao:
        if not isinstance(pt, (list, tuple)) or len(pt) not in (2, 3, 4):
            raise ValueError("Cada waypoint da formação precisa de [dx, dy], [dx, dy, dz] ou [dx, dy, dz, rot].")
        vals = [float(v) for v in pt]
        if not all(np.isfinite(vals)):
            raise ValueError("Os waypoints da formação precisam de valores finitos.")
        dx, dy = vals[0], vals[1]
        dz = vals[2] if len(vals) >= 3 else 0.0
        rot = vals[3] if len(vals) >= 4 else 0.0
        lista.append([dx, dy, dz, rot])
    wp = np.asarray(lista, dtype=float)
    n_seg = len(wp) - 1
    seg_dur = max(0.8, t_seg / velocidade)
    n_passos_seg = max(2, int(round(seg_dur / dt)))
    n_passos_fim = max(1, int(round(t_fim / dt)))
    n_drones = len(D)

    blocos = []
    for k in range(n_seg):
        s = suave7(np.linspace(0.0, 1.0, n_passos_seg, endpoint=False))
        p0, p1 = wp[k, :3], wp[k + 1, :3]
        r0, r1 = wp[k, 3], wp[k + 1, 3]
        bloco = np.zeros((n_passos_seg, n_drones, 3))
        for m, sm in enumerate(s):
            c_xyz = np.array([centroide[0], centroide[1], altura]) + p0 + (p1 - p0) * sm
            ang = r0 + (r1 - r0) * sm
            Dk = D @ _rot_z(ang).T if ang else D
            bloco[m] = c_xyz + Dk
        blocos.append(bloco)
    # parada final
    c_fim = np.array([centroide[0], centroide[1], altura]) + wp[-1, :3]
    D_fim = D @ _rot_z(wp[-1, 3]).T if wp[-1, 3] else D
    blocos.append(np.repeat((c_fim + D_fim)[None, :, :], n_passos_fim, axis=0))

    pos = np.concatenate(blocos, axis=0)
    t = np.arange(len(pos)) * dt
    wps_xyz = (np.array([centroide[0], centroide[1], altura]) + wp[:, :3]).tolist()
    return t, pos, wps_xyz


def pontos_do_caminho(pontos, partida):
    desloc = np.asarray(pontos, dtype=float)
    n = len(partida)
    if desloc.ndim != 3 or desloc.shape[1:] != (n, 2) or not len(desloc) or not np.isfinite(desloc).all():
        raise ValueError("Informe ao menos um ponto com deslocamentos X e Y finitos para cada drone.")
    return np.concatenate((partida[None], partida[None] + desloc))


def _menor_distancia_linear(relativo):
    """Distância mínima entre dois drones ao interpolar cada segmento com a mesma fração."""
    delta = np.diff(relativo, axis=0)
    norma2 = np.einsum("ij,ij->i", delta, delta)
    produto = np.einsum("ij,ij->i", relativo[:-1], delta)
    frac = np.divide(-produto, norma2, out=np.zeros_like(produto), where=norma2 > 0).clip(0, 1)
    return float(np.linalg.norm(relativo[:-1] + frac[:, None] * delta, axis=1).min())


def referencias_editadas(pontos, partida, centroide, semieixos, altura=F.altura, velocidade=1.0, dt=1 / F_CTRL):
    """Pontos sincronizados individuais, em metros a partir da posição de decolagem de cada drone."""
    xy = pontos_do_caminho(pontos, partida)
    if np.any(np.abs(xy - centroide[:2]) > semieixos - F.folga_borda + 1e-9):
        raise ValueError("Há um ponto do caminho editado fora da área com a folga de borda.")
    for i in range(len(partida)):
        for j in range(i):
            menor = _menor_distancia_linear(xy[:, i] - xy[:, j])
            if menor < F.d_seg - 1e-9:
                raise ValueError(f"O caminho aproxima os drones {j + 1} e {i + 1} a {menor:.2f} m "
                                 f"(mínimo {F.d_seg:.2f} m).")
    refs, entradas = [], []
    t_seg = max(0.8, 2.5 / velocidade)
    for pontos_drone in xy.transpose(1, 0, 2):
        t, p = waypoints(np.column_stack((pontos_drone, np.full(len(xy), altura))), t_seg=t_seg, dt=dt)
        X, U = referencia(t, p)
        refs.append(X)
        entradas.append(U)
    return t, np.stack(refs, axis=1), np.stack(entradas, axis=1)


def _planicidade_multidrone(t, pos):
    """Converte posições (T, n, 3) em Xr (T, n, 12) e Ur (T, n, 4) pela planicidade diferencial."""
    refs, entradas = [], []
    for i in range(pos.shape[1]):
        X, U = referencia(t, pos[:, i], 3)
        refs.append(X)
        entradas.append(U)
    return np.stack(refs, axis=1), np.stack(entradas, axis=1)


def _validar_posicoes_trajetoria(pos, centroide, semieixos):
    """Verifica limites de área (com folga), altura e separação mínima em toda a trajetória (T, n, 3)."""
    limites = semieixos - F.folga_borda + 1e-9
    if np.any(np.abs(pos[:, :, :2] - centroide[:2]) > limites):
        raise ValueError("A trajetória ultrapassa a área livre com a folga de borda.")
    if np.any(pos[:, :, 2] < F.altura_min - 1e-9) or np.any(pos[:, :, 2] > F.altura_max_ref + 1e-9):
        raise ValueError(f"A altura da trajetória deve ficar entre {F.altura_min:.2f} m e {F.altura_max_ref:.2f} m.")
    menor, (i, j) = _distancia_minima_trajetoria(pos)
    if menor < F.d_seg - 1e-6:
        raise ValueError(f"A trajetória aproxima os drones {i + 1} e {j + 1} a {menor * 100:.0f} cm "
                         f"(mínimo {F.d_seg * 100:.0f} cm).")
    return menor


def planejar(nome, pontos, P, D, semieixos, altura=F.altura, escala=1.0, velocidade=1.0,
             pontos_formacao=None, dt=1 / F_CTRL, nomes=None, centro_area=None):
    """Planeja as referências por drone a partir das posições no solo, para o voo e a prévia."""
    altura = _validar_altura(altura)
    escala = _validar_escala(escala)
    velocidade = _validar_velocidade(velocidade)
    menor, (i, j) = _distancia_minima_trajetoria(P[None, :, :2])
    if menor < F.d_seg - 1e-6:
        par = f"{nomes[i]} e {nomes[j]}" if nomes is not None else f"Drones {i + 1} e {j + 1}"
        raise ValueError(f"{par} a {menor * 100:.0f} cm no chão. Afaste-os para pelo menos {F.d_seg * 100:.0f} cm.")
    centroide = P.mean(axis=0)
    centro_area = centro_da_area(P, centro_area)
    if np.any(np.abs(P[:, :2] - centro_area[:2]) > semieixos - F.folga_borda + 1e-9):
        raise ValueError("Os drones no chão precisam ficar dentro da área da formação com a folga de borda.")

    if pontos is not None:
        return referencias_editadas(pontos, P[:, :2], centro_area, semieixos, altura=altura,
                                    velocidade=velocidade, dt=dt)

    if distancia_minima(D) < F.d_seg - 1e-6:
        raise ValueError(f"Espaçamento da formação abaixo do mínimo de segurança ({F.d_seg * 100:.0f} cm).")

    D_ini = _deslocamentos_partida(P)
    trans = _transicao_formacao(D_ini, D, centroide[:2], altura, dt)

    if pontos_formacao is not None:
        _, pos_traj, _ = _posicoes_pontos_formacao(pontos_formacao, centroide, D, altura,
                                                   velocidade=velocidade, dt=dt)
        pos = np.concatenate((trans, pos_traj), axis=0) if trans is not None else pos_traj
        _validar_posicoes_trajetoria(pos, centro_area, semieixos)
        t = np.arange(len(pos)) * dt
        Xr, Ur = _planicidade_multidrone(t, pos)
        return t, Xr, Ur

    if nome not in TRAJETORIAS:
        raise ValueError(f"Trajetória desconhecida: {nome!r}.")
    t_traj, X_traj, U_traj = referencia_do_centroide(nome, centroide, D, semieixos, altura=altura,
                                                     escala=escala, velocidade=velocidade, dt=dt, centro_area=centro_area)
    if trans is None:
        Xr = np.repeat(X_traj[:, None, :], len(D), axis=1)
        Xr[:, :, :3] += D
        _validar_posicoes_trajetoria(Xr[:, :, :3], centro_area, semieixos)
        return t_traj, Xr, np.broadcast_to(U_traj[:, None, :], (len(t_traj), len(D), U_traj.shape[1]))

    pos_traj = X_traj[:, None, :3] + D[None, :, :]
    pos = np.concatenate((trans, pos_traj), axis=0)
    _validar_posicoes_trajetoria(pos, centro_area, semieixos)
    t = np.arange(len(pos)) * dt
    Xr, Ur = _planicidade_multidrone(t, pos)
    return t, Xr, Ur


def previa_detalhada(nome, pontos, P, area, forma="triangulo", espacamento=None, rotacao=0.0,
                     altura=F.altura, escala=1.0, velocidade=1.0, pontos_formacao=None, nomes=None, centro_area=None):
    """Calcula a prévia completa da formação: trilhas por drone, centroide, waypoints, duração, distância mínima e erro."""
    res = dict(trilhas=[], centroide=[], waypoints=[], duracao=None, distancia_min=None,
               area_usada=None, centro=None, erro=None)
    try:
        D = geometria_da_partida(P, forma, espacamento, rotacao)
        semieixos = semieixos_area(area)
        centro_area = centro_da_area(P, centro_area)
        res["centro"] = centro_area.tolist()
    except (ValueError, TypeError) as e:
        res["erro"] = str(e)
        return res

    centroide = P.mean(axis=0)
    try:
        t, Xr, _ = planejar(nome, pontos, P, D, semieixos, altura=altura, escala=escala,
                            velocidade=velocidade, pontos_formacao=pontos_formacao, nomes=nomes, centro_area=centro_area[:2])
    except (ValueError, TypeError) as e:
        res["erro"] = str(e)
        # Mesmo com erro de validação, gera o desenho geométrico para o operador ver onde excedeu
        try:
            h = float(F.altura if altura is None else altura)
            vel = float(1.0 if velocidade is None else velocidade)
            if pontos_formacao is not None:
                t_raw, pos, wps = _posicoes_pontos_formacao(pontos_formacao, centroide, D, h, velocidade=vel)
                res["waypoints"] = wps
            elif pontos is not None:
                xy = pontos_do_caminho(pontos, P[:, :2])
                pos = np.concatenate((xy, np.full((*xy.shape[:2], 1), h)), axis=2)
                t_raw = np.arange(len(pos)) * 2.5
            else:
                t_raw, X, _ = referencia_do_centroide(nome, centroide, D, semieixos, altura=h,
                                                       escala=_validar_escala(escala), velocidade=vel, centro_area=centro_area)
                pos = X[:, None, :3] + D[None, :, :]
            dt = 1 / F_CTRL
            if pontos is None:
                trans = _transicao_formacao(_deslocamentos_partida(P), D, centroide[:2], h, dt)
                if trans is not None:
                    pos = np.concatenate((trans, pos), axis=0)
                    t_raw = np.arange(len(pos)) * dt
            passo = max(1, len(pos) // 160)
            amostras = np.union1d(np.arange(0, len(pos), passo), len(pos) - 1)
            res["trilhas"] = pos[amostras].transpose(1, 0, 2).tolist()
            res["centroide"] = pos[amostras].mean(axis=1).tolist()
            res["duracao"] = float(t_raw[-1]) if len(t_raw) else 0.0
            dmin, _ = _distancia_minima_trajetoria(pos)
            dmin_solo, _ = _distancia_minima_trajetoria(P[None, :, :2])
            res["distancia_min"] = float(min(dmin, dmin_solo) * 100.0)
            span = (pos[:, :, :2].max(axis=(0, 1)) - pos[:, :, :2].min(axis=(0, 1))) * 100.0
            res["area_usada"] = [float(span[0]), float(span[1])]
        except Exception:
            pass
        return res

    pos = Xr[:, :, :3]
    passo = max(1, len(pos) // 180)
    amostras = np.union1d(np.arange(0, len(pos), passo), len(pos) - 1)
    res["trilhas"] = pos[amostras].transpose(1, 0, 2).tolist()
    res["centroide"] = pos[amostras].mean(axis=1).tolist()
    res["duracao"] = float(t[-1]) if len(t) else 0.0
    dmin, _ = _distancia_minima_trajetoria(pos)
    res["distancia_min"] = float(dmin * 100.0)
    span = (pos[:, :, :2].max(axis=(0, 1)) - pos[:, :, :2].min(axis=(0, 1))) * 100.0
    res["area_usada"] = [float(span[0]), float(span[1])]
    if pontos_formacao is not None:
        h = _validar_altura(altura)
        _, _, wps = _posicoes_pontos_formacao(pontos_formacao, centroide, D, h, velocidade=_validar_velocidade(velocidade))
        res["waypoints"] = wps
    return res


def previa(nome, pontos, P, area, **kw):
    """Compatibilidade: devolve (trilhas, erro) a partir de previa_detalhada."""
    r = previa_detalhada(nome, pontos, P, area, **kw)
    return r["trilhas"], r["erro"]


def _validar_retorno(pos, centroide, semieixos, limite_entrada=None):
    if not np.isfinite(pos).all():
        raise ValueError("O retorno precisa de posições válidas para todos os drones.")
    if limite_entrada is None:
        _validar_posicoes_trajetoria(pos, centroide, semieixos)
    else:
        if np.any(np.abs(pos[0, :, :2] - centroide[:2]) > limite_entrada):
            raise ValueError("Os drones estão fora do limite de recuperação da área.")
        if np.any(pos[0, :, 2] < F.altura_min) or np.any(pos[0, :, 2] > F.altura_max_ref):
            raise ValueError("A altura atual dos drones está fora do limite de retorno.")
        # Somente o ponto atual pode estar junto à borda. Seu primeiro segmento volta para a área útil.
        _validar_posicoes_trajetoria(pos[1:], centroide, semieixos)
    for i in range(len(pos[0])):
        for j in range(i):
            if _menor_distancia_linear(pos[:, i, :2] - pos[:, j, :2]) < F.d_seg - 1e-6:
                raise ValueError("As rotas de retorno aproximam dois drones no plano horizontal.")


def _caminho_sem_repetidos(pontos):
    saida = [pontos[0]]
    for p in pontos[1:]:
        if np.linalg.norm(p - saida[-1]) > 1e-9:
            saida.append(p)
    return np.asarray(saida)


def _amostrar_linear(trecho, dt):
    passos = np.linalg.norm(np.diff(trecho, axis=0), axis=1)
    s = np.cumsum(np.r_[0.0, passos])
    if s[-1] < 1e-9:
        return None
    # O pico da derivada de suave7 é 35/16.
    duracao = max(1.5, (35 / 16) * s[-1] / F.velocidade_retorno)
    amostras = int(np.ceil(duracao / dt))
    alvo = suave7(np.linspace(0, 1, amostras + 1))[1:] * s[-1]
    return np.column_stack([np.interp(alvo, s, eixo) for eixo in trecho.T])


def _amostrar_trecho_drone(trecho, dt, *, paradas=False):
    """Amostra um trecho (M, 3) de um drone; com paradas, para em cada waypoint para mudar de direção."""
    if paradas and len(trecho) > 2:
        blocos = [_amostrar_linear(trecho[k:k + 2], dt) for k in range(len(trecho) - 1)]
        blocos = [b for b in blocos if b is not None]
        return np.concatenate(blocos, axis=0) if blocos else None
    return _amostrar_linear(trecho, dt)


def _planejar_retorno_sequencial(inicio, partidas, percorrido, centroide, semieixos, dt, limite_entrada):
    """Um drone por vez volta ao seu ponto de partida enquanto os outros seguram a posição.

    A separação é validada no tempo, amostra a amostra, inclusive contra os drones parados.
    """
    n = len(inicio)
    livre = semieixos - F.folga_borda + 1e-9
    if np.any(inicio[:, 2] < F.altura_min - 1e-9) or np.any(inicio[:, 2] > F.altura_max_ref + 1e-9):
        raise ValueError(f"A altura da trajetória deve ficar entre {F.altura_min:.2f} m e {F.altura_max_ref:.2f} m.")
    if limite_entrada is not None:
        limite_estatico = np.broadcast_to(np.asarray(limite_entrada, dtype=float), (n, 2)).copy()
        if np.any(np.abs(inicio[:, :2] - centroide[:2]) > limite_estatico):
            raise ValueError("Os drones estão fora do limite de recuperação da área.")
    else:
        if np.any(np.abs(inicio[:, :2] - centroide[:2]) > livre):
            raise ValueError("A trajetória ultrapassa a área livre com a folga de borda.")
        limite_estatico = np.full((n, 2), livre)

    def validar_fase(estado, i, interpoladas, moveu):
        k = len(interpoladas)
        pos = np.repeat(estado[None], k + 1, axis=0)
        pos[:, i] = np.concatenate((estado[None, i], interpoladas), axis=0)
        if np.any(pos[:, :, 2] < F.altura_min - 1e-9) or np.any(pos[:, :, 2] > F.altura_max_ref + 1e-9):
            raise ValueError(f"A altura da trajetória deve ficar entre {F.altura_min:.2f} m e {F.altura_max_ref:.2f} m.")
        if np.any(np.abs(pos[1:, i, :2] - centroide[:2]) > livre):
            raise ValueError("A trajetória ultrapassa a área livre com a folga de borda.")
        for j in range(n):
            if j == i:
                continue
            limite = livre if moveu[j] else limite_estatico[j]
            if np.any(np.abs(pos[:, j, :2] - centroide[:2]) > limite + 1e-9):
                if moveu[j]:
                    raise ValueError("A trajetória ultrapassa a área livre com a folga de borda.")
                raise ValueError("Os drones estão fora do limite de recuperação da área.")
        menor, _ = _distancia_minima_trajetoria(pos[:, :, :2])
        if menor < F.d_seg - 1e-6:
            raise ValueError("As rotas de retorno aproximam dois drones no plano horizontal.")
        return pos[1:]

    def candidatos(i, estado):
        alvo = partidas[i]
        direto = _caminho_sem_repetidos(np.asarray([estado[i], alvo]))
        caminhos = []
        if len(direto) >= 2:
            caminhos.append((direto, False))
        inverso = np.vstack((estado[i], percorrido[::-1, i, :], alvo))
        inverso = _caminho_sem_repetidos(inverso)
        if len(inverso) >= 2 and not any(inverso.shape == c.shape and np.allclose(inverso, c, atol=1e-9)
                                         for c, _ in caminhos):
            caminhos.append((inverso, False))
        # Desvios de um waypoint: passam pelo lado oposto ao obstáculo antes de chegar ao alvo
        # ou contornam o meio do trajeto. Ficam dentro da área livre e são validados no tempo.
        for j in range(n):
            if j == i:
                continue
            vetor = alvo[:2] - estado[j, :2]
            norma = np.linalg.norm(vetor)
            if norma < 1e-6:
                continue
            direcao = vetor / norma
            for raio in (0.15, 0.25, 0.35):
                wp = np.r_[alvo[:2] + direcao * raio, alvo[2]]
                if np.all(np.abs(wp[:2] - centroide[:2]) <= livre):
                    caminhos.append((np.asarray([estado[i], wp, alvo]), True))
        meio = (estado[i] + alvo) / 2
        deslocamento = alvo[:2] - estado[i, :2]
        norma = np.linalg.norm(deslocamento)
        if norma > 1e-6:
            perpendicular = np.array([-deslocamento[1], deslocamento[0]]) / norma
            for raio in (0.15, 0.25, 0.35):
                for sinal in (-1.0, 1.0):
                    wp = np.r_[meio[:2] + sinal * perpendicular * raio, alvo[2]]
                    if np.all(np.abs(wp[:2] - centroide[:2]) <= livre):
                        caminhos.append((np.asarray([estado[i], wp, alvo]), True))
        return caminhos

    melhor = None
    erro_sequencial = None
    for ordem in permutations(range(n)):
        estado = inicio.copy()
        moveu = [False] * n
        blocos = []
        tempo = 0.0
        falhou = False
        for i in ordem:
            if np.linalg.norm(estado[i] - partidas[i]) < 1e-6:
                estado[i] = partidas[i]
                moveu[i] = True
                continue
            escolhido = None
            ultimo_erro = None
            for caminho, paradas in candidatos(i, estado):
                try:
                    interpoladas = _amostrar_trecho_drone(caminho, dt, paradas=paradas)
                    if interpoladas is None:
                        continue
                    fase = validar_fase(estado, i, interpoladas, moveu)
                except ValueError as e:
                    ultimo_erro = e
                    continue
                escolhido = fase
                break
            if escolhido is None:
                erro_sequencial = ultimo_erro or ValueError("Não foi possível planejar o retorno sequencial.")
                falhou = True
                break
            tempo += len(escolhido) * dt
            if tempo > F.tempo_max_retorno - 4.0:
                erro_sequencial = ValueError("O caminho de volta excede o tempo reservado para o retorno.")
                falhou = True
                break
            blocos.append(escolhido)
            estado[i] = partidas[i]
            moveu[i] = True
        if not falhou and (melhor is None or tempo < melhor[0] - 1e-9):
            melhor = (tempo, blocos)
    if melhor is None:
        raise erro_sequencial or ValueError("Não foi possível planejar um retorno sequencial seguro.")
    pos = np.concatenate((inicio[None], *melhor[1], np.repeat(partidas[None], 2, axis=0)), axis=0)
    t = np.arange(len(pos)) * dt
    refs, entradas = zip(*(referencia(t, drone, nivel=2) for drone in pos.transpose(1, 0, 2)))
    return t, np.stack(refs, axis=1), np.stack(entradas, axis=1)


def planejar_retorno(atual, partidas, percorrido, centroide, semieixos, dt=1 / F_CTRL, limite_entrada=None,
                     *, manter_referencia=False):
    """Valida a saída medida e planeja a volta simultânea (direta ou inversa) ou, se necessário, sequencial."""
    inicio = percorrido[-1] if manter_referencia else atual
    if manter_referencia:
        # Trocar o alvo pela medida no primeiro ciclo introduziria um degrau no PID embarcado.
        _validar_retorno(np.stack((atual, inicio)), centroide, semieixos, limite_entrada)
    try:
        direto = np.stack((inicio, partidas))
        try:
            if manter_referencia:
                _validar_retorno(np.stack((atual, partidas)), centroide, semieixos, limite_entrada)
            _validar_retorno(direto, centroide, semieixos, limite_entrada)
        except ValueError:
            volta = np.concatenate((percorrido[::-1], partidas[None]), axis=0)
            entrada = np.stack((inicio, volta[0]))
            _validar_retorno(entrada, centroide, semieixos, limite_entrada)
            _validar_retorno(volta, centroide, semieixos)
            trechos = (entrada, volta)
        else:
            trechos = (direto,)

        posicoes = [inicio[None]]
        tempo = 0.0
        for trecho in trechos:
            passos = np.linalg.norm(np.diff(trecho, axis=0), axis=2).max(axis=1)
            s = np.cumsum(np.r_[0.0, passos])
            if s[-1] < 1e-9:
                continue
            # O pico da derivada de suave7 é 35/16. Todos avançam na mesma fração de cada segmento.
            duracao = max(1.5, (35 / 16) * s[-1] / F.velocidade_retorno)
            amostras = int(np.ceil(duracao / dt))
            tempo += amostras * dt
            if tempo > F.tempo_max_retorno - 4.0:
                raise ValueError("O caminho de volta excede o tempo reservado para o retorno.")
            alvo = suave7(np.linspace(0, 1, amostras + 1))[1:] * s[-1]
            interpoladas = np.column_stack([np.interp(alvo, s, eixo)
                                            for eixo in trecho.reshape(len(trecho), -1).T])
            posicoes.append(interpoladas.reshape(-1, *atual.shape))
        posicoes.append(np.repeat(partidas[None], 2, axis=0))
        pos = np.concatenate(posicoes)
        t = np.arange(len(pos)) * dt
        refs, entradas = zip(*(referencia(t, drone, nivel=2) for drone in pos.transpose(1, 0, 2)))
        return t, np.stack(refs, axis=1), np.stack(entradas, axis=1)
    except ValueError as erro:
        try:
            return _planejar_retorno_sequencial(inicio, partidas, percorrido, centroide, semieixos,
                                               dt, limite_entrada)
        except ValueError as erro_sequencial:
            raise ValueError(f"{erro} Retorno sequencial: {erro_sequencial}") from erro


# ---------------------------------------------------------------------------------------------- envelope
class _PousoPedido(Parar):
    drone = None


class _BordaDaFormacao(_PousoPedido):
    pass


def _conferir(drones, i, Ep, desde, ctrl_c, pedido="Ctrl+C"):
    """Levanta Parar(drone=i) se o drone i saiu do envelope da formação. Ep = erro de posição (None na decolagem)."""
    d = drones[i]

    def parar(motivo, **kw):
        p = Parar(f"drone {i + 1}: {motivo}", **kw)
        p.drone = i
        return p
    if d.em_emergencia or ctrl_c[0] > 1:
        raise parar("parada de emergência", cortar=True)
    if d.supervisor_travado:
        raise parar(f"supervisor: {d.motivo_supervisor}", cortar=True)
    if ctrl_c[0]:
        raise _PousoPedido(pedido)
    if motivo := d.motivo_telemetria:
        raise parar(motivo)
    if motivo := d.motivo_lighthouse_perdido:
        raise parar(f"Lighthouse: {motivo}", as_cegas=True)
    if motivo := perda_parcial_lighthouse(d, desde[i]):
        raise parar(motivo)
    p = d.posicao
    if p[2] < E.z_impossivel:
        raise parar(f"posição impossível (z = {p[2]:.2f} m)", as_cegas=True)
    if d.inclinacao > np.radians(F.inclinacao_max):
        raise parar(f"inclinação de {np.degrees(d.inclinacao):.0f}°")
    if p[2] > F.altura_max:
        raise parar(f"altura de {p[2]:.2f} m")
    if d.bateria < E.bateria_critica:
        desde[i]["bateria"] = desde[i].get("bateria") or time.time()
        if time.time() - desde[i]["bateria"] > E.bateria_critica_tempo:
            raise parar(f"bateria sob carga em {d.bateria:.2f} V (< {E.bateria_critica} V)")
    else:
        desde[i]["bateria"] = None
    if d.bateria_fraca:
        raise parar(f"bateria em {d.bateria:.2f} V")
    if Ep is not None and np.linalg.norm(Ep[i]) > F.erro_max:
        raise parar(f"erro de posição de {np.linalg.norm(Ep[i]) * 100:.0f} cm")


def _conferir_todos(drones, Ep, desde, ctrl_c, centroide, limite_xy, pedido="Ctrl+C", horizontal=False, P=None):
    for i in range(len(drones)):
        _conferir(drones, i, Ep, desde, ctrl_c, pedido)
    if P is None:
        P = np.array([d.posicao for d in drones])
    pontos = P[:, :2] if horizontal else P
    menor, (i, j) = _distancia_minima_trajetoria(pontos[None])
    if menor < F.distancia_min:
        p = Parar(f"drones {i + 1} e {j + 1} a {menor * 100:.1f} cm um do outro")
        p.drone = None
        raise p
    fora = np.flatnonzero(np.any(np.abs(P[:, :2] - centroide[:2]) > limite_xy, axis=1))
    if len(fora):
        raise _BordaDaFormacao(f"drone {fora[0] + 1} cruzou o limite interno da área")


def _antecipar_retorno_na_borda(pos, vel, centro, limite_xy):
    relativo = pos[:, :2] - centro[:2]
    velocidade = vel[:, :2]
    previsto = relativo + F.antecedencia_borda * velocidade
    risco = np.argwhere((np.abs(previsto) >= limite_xy) & (previsto * velocidade > 0))
    if risco.size:
        i, eixo = risco[0]
        raise _BordaDaFormacao(f"drone {i + 1} se aproxima da borda no eixo {'XY'[eixo]}")


# ---------------------------------------------------------------------------------------------- voo
@dataclass
class Amostra:
    fase: str
    t: float
    pos: np.ndarray
    vel: np.ndarray
    alvo: np.ndarray
    enviado: bool = False


def _enviar_posicoes(drones, yaws, amostra):
    for d, alvo, yaw in zip(drones, amostra.alvo, yaws, strict=True):
        d.comandar_posicao(*alvo, yaw)
        d.manter_vivo()
    amostra.enviado = True


def _voltar_as_partidas(drones, partidas, percorrido, centroide, semieixos, checar, yaws, prog, log, dt,
                        limite_entrada, registro):
    atual = np.array([d.posicao for d in drones])
    checar(None, atual)
    t, Xr, _ = planejar_retorno(atual, partidas, percorrido, centroide, semieixos, dt, limite_entrada,
                                manter_referencia=any(a.enviado for a in registro))
    caminho = Xr[:, :, :3].mean(axis=1)
    passo = max(1, len(t) // 180)
    amostras = np.union1d(np.arange(0, len(t), passo), len(t) - 1)
    prog.update(fase="retorno", t=0.0, duracao=float(t[-1]), caminho=caminho[amostras].tolist())
    log("Retornando aos pontos de decolagem.")
    inicio = time.monotonic()
    estavel_desde = None
    menor_separacao = np.inf
    for k in range(len(t) + int(4.0 / dt)):
        i_ref = min(k, len(t) - 1)
        pos = np.array([d.posicao for d in drones])
        vel = np.array([d.velocidade for d in drones])
        amostra = Amostra("retorno", k * dt, pos, vel, Xr[i_ref, :, :3])
        registro.append(amostra)
        checar(pos - amostra.alvo, pos)
        _enviar_posicoes(drones, yaws, amostra)
        erros_xy = np.linalg.norm(pos[:, :2] - partidas[:, :2], axis=1)
        distancia = distancia_minima(pos[:, :2])
        menor_separacao = min(menor_separacao, distancia)
        prog.update(t=float(t[i_ref]), ref=caminho[i_ref].tolist(), alvos=Xr[i_ref, :, :3].tolist(),
                    erros=erros_xy.tolist(), distancia_min=float(distancia * 100))
        estabilizado = (i_ref == len(t) - 1 and np.all(erros_xy <= F.tolerancia_pouso)
                        and np.all(np.linalg.norm(vel, axis=1) <= 0.08))
        agora = time.monotonic()
        if agora - inicio >= F.tempo_max_retorno:
            break
        if estabilizado:
            estavel_desde = agora if estavel_desde is None else estavel_desde
            if agora - estavel_desde >= 0.4:
                log("Pontos de decolagem alcançados; iniciando a descida vertical.")
                log(f"   menor separação horizontal no retorno: {menor_separacao * 100:.1f} cm")
                return
        else:
            estavel_desde = None
        time.sleep(max(0.0, inicio + (k + 1) * dt - agora))
    raise ValueError("Os drones não estabilizaram sobre todos os pontos de partida no prazo.")


def voar(drones, nome="circulo", *, log=print, pedidos=None, progresso=None, area=None,
         pontos=None, pontos_formacao=None, forma="triangulo", espacamento=None,
         rotacao=0.0, altura=F.altura, escala=1.0, velocidade=1.0,
         nomes=None, encerrando=None, centro_area=None, **kw):
    """Pré-voo, decolagem, setpoints da trajetória, retorno e pouso de todos."""
    if forma not in FORMAS:
        raise SystemExit(f"Forma de formação desconhecida: {forma} ({', '.join(FORMAS)}).")
    if pontos_formacao is not None:
        nome = "personalizada"
    elif pontos is not None:
        nome = "editado"
    elif nome not in TRAJETORIAS:
        raise SystemExit(f"Trajetória desconhecida: {nome} ({', '.join(TRAJETORIAS)}).")

    prog = progresso if progresso is not None else {}
    prog.update(trajetoria=nome, forma=forma, fase="pré-voo", t=0.0, duracao=None,
                caminho=None, ref=None, alvos=None, erros=None, distancia_min=None)
    n = len(drones)
    try:
        semieixos = semieixos_area(F.area if area is None else area)
        altura_voo = _validar_altura(altura)
    except ValueError as e:
        raise SystemExit(str(e)) from e

    for k, d in enumerate(drones, 1):
        if pedidos is not None and pedidos[0]:
            raise SystemExit("Pouso pedido durante o pré-voo. Nada foi ligado.")
        log(f"\n== Pré-voo do drone {k} ({d.uri}) ==")
        if pre_voo(d, testar_helices=not d.simulado, reaproveitar_helices=n == 3, log=log, **kw):
            raise SystemExit(f"Pré-voo do drone {k} reprovado. Nada foi ligado.")
    if pedidos is not None and pedidos[0]:
        raise SystemExit("Pouso pedido durante o pré-voo. Nada foi ligado.")
    origens = np.array([d.posicao for d in drones])
    limite_xy = semieixos - F.raio_drone
    try:
        centro_area = centro_da_area(origens, centro_area)
        D = geometria_da_partida(origens, forma, espacamento, rotacao)
        t, Xr, _ = planejar(nome, pontos, origens, D, semieixos, altura=altura_voo, escala=escala,
                             velocidade=velocidade, pontos_formacao=pontos_formacao, nomes=nomes,
                             centro_area=centro_area[:2])
    except (ValueError, TypeError) as e:
        raise SystemExit(str(e)) from e
    prog.update(centro_area=centro_area.tolist(), area=(2 * semieixos).tolist())
    centroide_ref = Xr[:, :, :3].mean(axis=1)
    dt = 1 / F_CTRL
    yaws = [d.atitude[2] for d in drones]
    ctrl_c, desde, parada, registro = pedidos if pedidos is not None else [0], [{} for _ in drones], None, []

    def ao_ctrl_c(_s, _q):
        ctrl_c[0] += 1
        if ctrl_c[0] == 1:
            log("\n   Ctrl+C: pousando todos. (De novo = corta os motores.)")
        else:
            for d in drones:
                d.parada_de_emergencia()
    pedido = "Ctrl+C" if pedidos is None else "pouso pedido"
    if pedidos is None:                       # signal só na thread principal; a ponte usa os pedidos
        signal.signal(signal.SIGINT, ao_ctrl_c)

    armados = set()
    iniciou_decolagem = False
    estabilizou_decolagem = False
    try:
        # ---- A. decolagem simultânea pelo firmware e hover
        _conferir_todos(drones, None, desde, ctrl_c, centro_area, limite_xy, pedido)
        for i, d in enumerate(drones):
            d.manter_vivo()
            if not d.armar():
                p = Parar(f"drone {i + 1}: firmware recusou armar ({d.motivo_supervisor})", cortar=True)
                p.drone = i
                raise p
            armados.add(i)
        time.sleep(0.2)
        _conferir_todos(drones, None, desde, ctrl_c, centro_area, limite_xy, pedido)
        prog["fase"] = "decolagem"
        log(f"\n== Decolando {n} drones até {altura_voo:.2f} m ==  (Ctrl+C pousa todos; duas vezes corta)")
        with ThreadPoolExecutor(max_workers=n) as executor:
            iniciou_decolagem = True
            partidas = [executor.submit(d.decolar, altura_voo, C.voo.tempo_decolagem, psi)
                        for d, psi in zip(drones, yaws)]
            for i, futura in enumerate(partidas):
                try:
                    futura.result()
                except Exception as e:
                    p = Parar(f"drone {i + 1}: falha no envio da decolagem ({e})")
                    p.drone = i
                    raise p from e
        fim = time.time() + C.voo.tempo_decolagem + 2.0
        while time.time() < fim:
            _conferir_todos(drones, None, desde, ctrl_c, centro_area, limite_xy, pedido)
            for d in drones:
                d.manter_vivo()
            time.sleep(0.05)
        estabilizou_decolagem = True

        # ---- B. trajetória sincronizada. O primeiro setpoint já assume a prioridade do commander.
        passo_cam = max(1, len(centroide_ref) // 180)
        prog.update(fase="trajetória", duracao=float(t[-1]), caminho=centroide_ref[::passo_cam].tolist())
        log(f"\n== Formação '{forma}' de {n} drones, trajetória '{nome}' ({t[-1]:.1f} s), posição pelo firmware ==")
        inicio = time.monotonic()
        for k in range(len(t)):
            P = np.array([d.posicao for d in drones])
            V = np.array([d.velocidade for d in drones])
            amostra = Amostra("trajetória", t[k], P, V, Xr[k, :, :3])
            registro.append(amostra)
            erro = P - amostra.alvo
            _conferir_todos(drones, erro, desde, ctrl_c, centro_area, limite_xy, pedido, P=P)
            _antecipar_retorno_na_borda(P, V, centro_area, limite_xy)
            _enviar_posicoes(drones, yaws, amostra)
            prog.update(t=float(t[k]), ref=centroide_ref[k].tolist(), alvos=amostra.alvo.tolist(),
                        erros=np.linalg.norm(erro, axis=1).tolist(),
                        distancia_min=float(distancia_minima(P) * 100.0))
            time.sleep(max(0.0, inicio + (k + 1) * dt - time.monotonic()))
    except Parar as p:
        log(f"   >>> interrompido: {p}")
        parada = p
    except Exception as e:
        parada = Parar(f"falha no controle da formação: {e}")
        log(f"   >>> interrompido: {parada}")

    voltou = False
    if estabilizou_decolagem and (parada is None or isinstance(parada, _PousoPedido)):
        limites_retorno = np.broadcast_to(limite_xy, (n, 2)).copy()
        if isinstance(parada, _BordaDaFormacao):
            posicoes = np.array([d.posicao for d in drones])
            afastamento = np.abs(posicoes[:, :2] - centro_area[:2])
            limites_retorno = np.minimum(semieixos, np.maximum(limite_xy, afastamento + F.margem_frenagem_retorno))
            log("Proteção de borda: tentando voltar aos pontos de decolagem antes de descer.")

        def checar_retorno(erro, posicoes):
            if encerrando is not None and encerrando():
                raise Parar("encerramento do painel")
            reentrou = np.abs(posicoes[:, :2] - centro_area[:2]) <= limite_xy - F.margem_frenagem_retorno
            np.copyto(limites_retorno, np.broadcast_to(limite_xy, (n, 2)), where=reentrou)
            _conferir_todos(drones, erro, desde, [2 if ctrl_c[0] > 1 else 0], centro_area,
                            limites_retorno, horizontal=True, P=posicoes)

        partidas = origens.copy()
        partidas[:, 2] = altura_voo
        try:
            percorrido = Xr[:max(1, sum(a.enviado for a in registro)), :, :3]
            _voltar_as_partidas(drones, partidas, percorrido, centro_area, semieixos,
                                checar_retorno, yaws, prog, log, dt, limites_retorno, registro)
            voltou = True
        except Parar as p:
            parada = p
            log(f"   >>> retorno interrompido: {p}. Pousando.")
        except Exception as e:
            log(f"   >>> retorno indisponível: {e} Pousando.")

    # ---- C. pouso de todos, cada um na sua thread (descida às cegas só no drone que perdeu a posição)
    prog.update(fase="pouso", alvos=None)
    try:
        def terminar(i, d):
            if d.em_emergencia:
                return
            if not iniciou_decolagem:
                if i in armados:
                    d.armar(False)
                return
            rotulo = nomes[i] if nomes is not None else f"drone {i + 1}"
            log_drone = lambda msg="": log(f"{rotulo}: {msg}") if msg else None
            alvo = parada is not None and getattr(parada, "drone", None) in (i, None)
            if parada and parada.cortar and alvo:
                d.parada_de_emergencia()
            elif parada and parada.as_cegas and alvo:
                descida_as_cegas(d, log=log_drone)
            else:
                pousar(d, yaws[i], log_drone)
            d.armar(False)
            if voltou and not d.lighthouse_perdido and not d.motivo_telemetria:
                erro = np.linalg.norm(d.posicao[:2] - origens[i, :2])
                log(f"   {rotulo}: pouso a {erro * 100:.1f} cm do ponto de decolagem.")
        threads = [threading.Thread(target=terminar, args=(i, d)) for i, d in enumerate(drones)]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        log("Motores desligados.")
    finally:
        prog["fase"] = "fim"
        if pedidos is None:
            signal.signal(signal.SIGINT, signal.default_int_handler)
    return registro, D


# ---------------------------------------------------------------------------------------------- registro
def salvar(registro, n, nome, forma="triangulo", log=print):
    cab = ["fase", "t", "enviado"]
    for i in range(1, n + 1):
        cab += [f"{c}{i}" for c in ("x", "y", "z", "x_ref", "y_ref", "z_ref", "vx", "vy", "vz")]
    config.REGISTROS.mkdir(parents=True, exist_ok=True)
    quando = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    arquivo = config.REGISTROS / f"formacao_{n}drones_{forma}_{nome}_firmware_{quando}.csv"
    with open(arquivo, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cab)
        for a in registro:
            valores = np.column_stack((a.pos, a.alvo, a.vel)).ravel()
            w.writerow([a.fase, a.t, int(a.enviado), *valores])
    log(f"Registro: {arquivo}")
    return arquivo


def metricas(registro, D):
    """Seção 6, item 4: erro RMS de cada drone, erro geométrico da formação e distância mínima (cm)."""
    n = len(D)
    P = np.stack([a.pos for a in registro])
    R = np.stack([a.alvo for a in registro])
    rms = np.sqrt(np.mean(np.sum((P - R) ** 2, axis=2), axis=0)) * 100
    pares = [(i, j) for i in range(n) for j in range(i + 1, n)]
    geo = np.array([np.linalg.norm((P[:, i] - P[:, j]) - (R[:, i] - R[:, j]), axis=1) for i, j in pares])
    # Mesma distância que a supervisão usa em cada fase, inclusive no ciclo de interrupção.
    dist = np.array([distancia_minima(a.pos[:, :2] if a.fase == "retorno" else a.pos) for a in registro])
    return dict(rms=rms, formacao_rms=np.sqrt(np.mean(geo ** 2)) * 100, formacao_max=geo.max() * 100,
                distancia_min=dist.min() * 100)


def resumo(m):
    return ("   erro RMS de rastreamento: " + ", ".join(f"drone {i + 1} {v:.1f} cm" for i, v in enumerate(m["rms"]))
            + f"\n   erro da formação: RMS {m['formacao_rms']:.1f} cm, máximo {m['formacao_max']:.1f} cm"
            + f"\n   menor distância entre drones: {m['distancia_min']:.0f} cm")
