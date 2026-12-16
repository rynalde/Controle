# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial", "matplotlib", "numpy"]
# ///
"""Lê a telemetria do levitador pneumático pela serial, plota e mede o erro.

Formato emitido por firmware/levitator_pid/src/main.cpp (9600 baud, ~50 Hz):

    Tempo;Referencia;Altura;PWM          <- cabeçalho, uma vez no setup()
    12.345;20.00;19.87;143               <- uma linha por iteração do loop()

Gráficos:
    1. Altura medida e referência [cm] x tempo [s]
    2. Erro e = ref - altura [cm] x tempo [s], com a faixa de tolerância ±tol
    3. Esforço de controle (PWM, 0-255) x tempo [s]

Métricas do erro (ver calcular_metricas):
    - ensaio inteiro: erro médio, RMS, desvio-padrão, |e| máximo, IAE, ISE,
      fração do tempo dentro de ±tol;
    - por degrau de referência (trecho com ref constante): sobressinal,
      tempo de pico, tempo de acomodação na faixa ±tol, IAE/ISE/ITAE e o erro
      em regime (média, RMS, desvio, |e| máx.) nos últimos --regime segundos.

Rodar (da raiz do repositório):
    uv run knowledge/levitator/plot_levitador_serial.py                     # porta detectada sozinha
    uv run knowledge/levitator/plot_levitador_serial.py --porta /dev/ttyACM0
    uv run knowledge/levitator/plot_levitador_serial.py --arquivo levitador_20261110_153000.csv
    uv run knowledge/levitator/plot_levitador_serial.py --tol 0.5 --regime 10   # critérios das métricas

Durante a aquisição, o que for digitado no terminal é enviado ao Arduino,
ex.: "SET REF=25" ou "SET KP=4 KI=3 KD=1.2" (o firmware aceita minúsculas).

Ao fechar a janela ficam gravados, com a mesma base de nome:
    levitador_<data>_<hora>.csv          dados brutos
    levitador_<data>_<hora>.png          gráfico do ensaio inteiro
    levitador_<data>_<hora>_metricas.txt métricas do erro
Feche o Serial Monitor do PlatformIO/Arduino IDE antes: a porta só abre uma vez.
"""
from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation

# Constantes do firmware (main.cpp), só para os limites do eixo
TUBO_CM = 50.0
BOLA_CM = 7.0
ALTURA_MAX = TUBO_CM - BOLA_CM

# Uma amostra válida: 4 números separados por ';'. A busca (não match) aceita
# prefixos, como o carimbo de hora do filtro `time` do `pio device monitor`.
_NUM = r"(-?\d+(?:\.\d+)?)"
LINHA_RE = re.compile(rf"{_NUM};{_NUM};{_NUM};{_NUM}\s*$")
CABECALHO = "Tempo;Referencia;Altura;PWM"


def parse_linha(linha: str) -> tuple[float, float, float, int] | None:
    m = LINHA_RE.search(linha.strip())
    if not m:
        return None
    t, ref, h, pwm = m.groups()
    return float(t), float(ref), float(h), int(float(pwm))


# ----------------------------------------------------------------------------
# Métricas do erro
# ----------------------------------------------------------------------------
@dataclass
class Criterios:
    tol: float = 1.0       # faixa de acomodação ±tol [cm]
    regime: float = 5.0    # últimos N s de cada degrau contam como regime [s]
    suav: float = 0.5      # janela da média móvel usada só na acomodação [s]


def _integral(y: np.ndarray, x: np.ndarray) -> float:
    """Regra do trapézio (mesma ideia da integral Tustin do firmware)."""
    if len(x) < 2:
        return 0.0
    return float(np.sum((y[1:] + y[:-1]) * np.diff(x)) / 2.0)


def _media_movel(y: np.ndarray, n: int) -> np.ndarray:
    """Média móvel CENTRADA de n amostras (offline, então não atrasa o sinal).
    Nas bordas usa só as amostras que existem."""
    if n <= 1 or len(y) < 2:
        return y
    k = np.ones(n)
    return np.convolve(y, k, mode="same") / np.convolve(np.ones_like(y), k, mode="same")


def metricas_gerais(t, ref, h, crit: Criterios) -> dict:
    e = ref - h
    return {
        "duracao_s": float(t[-1] - t[0]),
        "n": len(t),
        "Ts_ms": float(np.mean(np.diff(t)) * 1000) if len(t) > 1 else float("nan"),
        "erro_medio": float(np.mean(e)),
        "erro_rms": float(np.sqrt(np.mean(e ** 2))),
        "erro_desvio": float(np.std(e)),
        "erro_max_abs": float(np.max(np.abs(e))),
        "IAE": _integral(np.abs(e), t),
        "ISE": _integral(e ** 2, t),
        "dentro_tol_pct": float(np.mean(np.abs(e) <= crit.tol) * 100),
    }


def metricas_degraus(t, ref, h, crit: Criterios) -> list[dict]:
    """Uma entrada por trecho de ref constante (cada mudança de ref = um degrau)."""
    cortes = np.flatnonzero(np.diff(ref) != 0) + 1
    inicios = np.concatenate([[0], cortes])
    fins = np.concatenate([cortes, [len(t)]])
    Ts = np.mean(np.diff(t)) if len(t) > 1 else 0.02
    n_suav = max(1, int(round(crit.suav / Ts)))

    out = []
    for i0, i1 in zip(inicios, fins):
        if i1 - i0 < 3:
            continue
        tt = t[i0:i1] - t[i0]
        r = ref[i0]
        hh = h[i0:i1]
        e = r - hh
        # altura no instante do degrau: média das amostras logo antes (ruído)
        y0 = float(np.mean(h[max(0, i0 - n_suav):i0])) if i0 > 0 else h[i0]
        delta = r - y0

        # Sinais suavizados: sem isso, um pico isolado de ruído do ultrassônico
        # infla o sobressinal e adia a acomodação.
        h_suav = _media_movel(hh, n_suav)
        e_suav = np.abs(r - h_suav)

        # Sobressinal: quanto a altura passou da referência, no sentido do degrau
        if abs(delta) > crit.tol:
            k_pico = int(np.argmax(h_suav) if delta > 0 else np.argmin(h_suav))
            passou = (h_suav[k_pico] - r) if delta > 0 else (r - h_suav[k_pico])
            Mp = max(0.0, passou) / abs(delta) * 100
            tp = float(tt[k_pico]) if passou > 0 else float("nan")
        else:
            Mp, tp = float("nan"), float("nan")

        # Acomodação: |e| suavizado entra em ±tol e não sai mais
        fora = np.flatnonzero(e_suav > crit.tol)
        if len(fora) == 0:
            ts = 0.0
        elif fora[-1] + 1 < len(tt):
            ts = float(tt[fora[-1] + 1])
        else:
            ts = float("nan")  # não acomodou dentro do trecho

        # Regime: últimos crit.regime s (ou a 2ª metade, se o trecho for curto)
        t_reg = tt[-1] - crit.regime if tt[-1] > 2 * crit.regime else tt[-1] / 2
        er = e[tt >= t_reg]

        out.append({
            "t_inicio": float(t[i0]),
            "duracao": float(tt[-1]),
            "ref": float(r),
            "degrau": float(delta),
            "Mp_pct": Mp,
            "tp": tp,
            "ts": ts,
            "IAE": _integral(np.abs(e), tt),
            "ISE": _integral(e ** 2, tt),
            "ITAE": _integral(tt * np.abs(e), tt),
            "ess_medio": float(np.mean(er)),
            "ess_rms": float(np.sqrt(np.mean(er ** 2))),
            "ess_desvio": float(np.std(er)),
            "ess_max_abs": float(np.max(np.abs(er))),
        })
    return out


def texto_metricas(t, ref, h, crit: Criterios, origem: str) -> str:
    g = metricas_gerais(t, ref, h, crit)
    linhas = [
        f"Métricas do erro e = ref - altura  ({origem})",
        f"Critérios: faixa ±{crit.tol:g} cm; regime = últimos {crit.regime:g} s de cada degrau; "
        f"sobressinal e acomodação sobre média móvel centrada de {crit.suav:g} s",
        "",
        f"Ensaio inteiro: {g['n']} amostras, {g['duracao_s']:.2f} s, Ts médio {g['Ts_ms']:.1f} ms",
        f"  erro médio   {g['erro_medio']:+.3f} cm",
        f"  erro RMS     {g['erro_rms']:.3f} cm",
        f"  desvio-padr. {g['erro_desvio']:.3f} cm",
        f"  |e| máximo   {g['erro_max_abs']:.3f} cm",
        f"  IAE          {g['IAE']:.3f} cm·s",
        f"  ISE          {g['ISE']:.3f} cm²·s",
        f"  dentro ±tol  {g['dentro_tol_pct']:.1f} % do tempo",
        "",
        "Por degrau de referência:",
    ]
    f = lambda v, fmt: "   -  " if np.isnan(v) else format(v, fmt)  # noqa: E731
    cab = (f"{'início':>7} {'ref':>6} {'degrau':>7} {'Mp%':>6} {'tp':>6} {'ts':>6} "
           f"{'IAE':>8} {'ITAE':>9} {'ess_méd':>8} {'ess_RMS':>8} {'ess_desv':>8} {'ess_máx':>8}")
    linhas += [cab, "-" * len(cab)]
    for d in metricas_degraus(t, ref, h, crit):
        ts = "não" if np.isnan(d["ts"]) else f"{d['ts']:.2f}"
        linhas.append(
            f"{d['t_inicio']:7.2f} {d['ref']:6.2f} {d['degrau']:+7.2f} {f(d['Mp_pct'], '6.1f')} "
            f"{f(d['tp'], '6.2f')} {ts:>6} {d['IAE']:8.2f} {d['ITAE']:9.2f} "
            f"{d['ess_medio']:+8.3f} {d['ess_rms']:8.3f} {d['ess_desvio']:8.3f} {d['ess_max_abs']:8.3f}"
        )
    linhas += ["", "Unidades: tempos em s, erros em cm, IAE em cm·s, ITAE em cm·s²; "
               "ts = 'não' se não acomodou no trecho."]
    return "\n".join(linhas)


# ----------------------------------------------------------------------------
# Buffer compartilhado
# ----------------------------------------------------------------------------
class Dados:
    """Buffer compartilhado entre a thread da serial e a animação."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.t: list[float] = []
        self.ref: list[float] = []
        self.h: list[float] = []
        self.pwm: list[int] = []
        self.offset = 0.0  # soma o tempo de corridas anteriores se o Arduino resetar

    def adicionar(self, t: float, ref: float, h: float, pwm: int) -> float:
        with self.lock:
            # millis() recomeça do zero se o Arduino resetar: mantém o eixo contínuo
            if self.t and t + self.offset < self.t[-1] - 0.5:
                self.offset = self.t[-1]
                print(f"\n[aviso] Arduino reiniciou; tempo continua a partir de {self.offset:.2f} s")
            tc = t + self.offset
            self.t.append(tc)
            self.ref.append(ref)
            self.h.append(h)
            self.pwm.append(pwm)
            return tc

    def copia(self):
        with self.lock:
            return (np.array(self.t), np.array(self.ref), np.array(self.h), np.array(self.pwm))


# ----------------------------------------------------------------------------
# Serial
# ----------------------------------------------------------------------------
def detectar_porta() -> str:
    from serial.tools import list_ports

    portas = list(list_ports.comports())
    # Arduino Uno original = ttyACM*; clones com CH340 = ttyUSB*; Windows = COMx
    preferidas = [p for p in portas if re.search(r"ACM|USB|COM|usbmodem|usbserial", p.device)]
    candidatas = preferidas or portas
    if not candidatas:
        sys.exit("Nenhuma porta serial encontrada. Conecte o Arduino ou use --porta.")
    if len(candidatas) > 1:
        print("Portas encontradas: " + ", ".join(p.device for p in candidatas))
    print(f"Usando {candidatas[0].device} ({candidatas[0].description})")
    return candidatas[0].device


def ler_serial(ser, dados: Dados, csv_f, parar: threading.Event) -> None:
    while not parar.is_set():
        try:
            bruto = ser.readline()
        except Exception as e:  # cabo desconectado, etc.
            print(f"\n[erro] serial: {e}")
            parar.set()
            break
        if not bruto:
            continue
        linha = bruto.decode("ascii", errors="ignore").strip()
        amostra = parse_linha(linha)
        if amostra is None:
            # cabeçalho, ">> PARAMETROS ATUALIZADOS" ou lixo da partida
            if linha and linha != CABECALHO:
                print(f"[arduino] {linha}")
            continue
        tc = dados.adicionar(*amostra)
        _, ref, h, pwm = amostra
        csv_f.write(f"{tc:.3f};{ref:.2f};{h:.2f};{pwm}\n")
        csv_f.flush()


def ler_teclado(ser, parar: threading.Event) -> None:
    """Repassa ao Arduino cada linha digitada (comandos SET do firmware)."""
    while not parar.is_set():
        try:
            cmd = input()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd.strip():
            ser.write((cmd.strip() + "\n").encode("ascii", errors="ignore"))
            print(f"[enviado] {cmd.strip()}")


# ----------------------------------------------------------------------------
# Gráficos
# ----------------------------------------------------------------------------
class Figura:
    def __init__(self, crit: Criterios):
        self.crit = crit
        self.fig, (self.ax_h, self.ax_e, self.ax_u) = plt.subplots(
            3, 1, sharex=True, figsize=(11, 9), gridspec_kw={"height_ratios": [3, 2, 2]})
        ax_h, ax_e, ax_u = self.ax_h, self.ax_e, self.ax_u

        (self.l_ref,) = ax_h.plot([], [], color="#d62728", lw=1.5, ls="--",
                                  drawstyle="steps-post", label="Referência")
        (self.l_h,) = ax_h.plot([], [], color="#1f77b4", lw=1.5, label="Altura medida")
        ax_h.set_ylabel("Altura da base\nda bola [cm]")
        ax_h.set_ylim(-1, ALTURA_MAX + 2)
        ax_h.axhline(ALTURA_MAX, color="gray", lw=0.8, ls=":")
        ax_h.grid(True, alpha=0.3)
        ax_h.legend(loc="upper left")

        ax_e.axhspan(-crit.tol, crit.tol, color="#2ca02c", alpha=0.12, label=f"±{crit.tol:g} cm")
        ax_e.axhline(0, color="gray", lw=0.8)
        (self.l_e,) = ax_e.plot([], [], color="#9467bd", lw=1.0, label="e = ref − altura")
        ax_e.set_ylabel("Erro [cm]")
        ax_e.grid(True, alpha=0.3)
        ax_e.legend(loc="upper right")
        self.caixa = ax_e.text(0.01, 0.97, "", transform=ax_e.transAxes, va="top", ha="left",
                               fontsize=8.5, family="monospace",
                               bbox=dict(boxstyle="round", fc="white", alpha=0.85, lw=0.5))

        (self.l_u,) = ax_u.plot([], [], color="#2ca02c", lw=1.2, label="PWM")
        ax_u.set_ylabel("PWM [0-255]")
        ax_u.set_xlabel("Tempo [s]")
        ax_u.set_ylim(-5, 260)
        ax_u.grid(True, alpha=0.3)

        self.fig.suptitle("Levitador pneumático: PID discreto")
        self.fig.tight_layout()
        self.fig.subplots_adjust(top=0.91)  # espaço para suptitle + linha de status

    def preencher(self, t, ref, h, pwm, janela: float | None):
        e = ref - h
        self.l_ref.set_data(t, ref)
        self.l_h.set_data(t, h)
        self.l_e.set_data(t, e)
        self.l_u.set_data(t, pwm)
        if len(t) == 0:
            return
        t_fim = max(t[-1], 1.0)
        t_ini = max(0.0, t_fim - janela) if janela else t[0]
        self.ax_u.set_xlim(t_ini, t_fim + 0.02 * (t_fim - t_ini))

        # Escala do erro: o que está visível, nunca menor que 2x a faixa
        vis = e[t >= t_ini]
        lim = max(2 * self.crit.tol, float(np.max(np.abs(vis))) * 1.1 if len(vis) else 0)
        self.ax_e.set_ylim(-lim, lim)

        # Métricas da janela visível (ao vivo) ou do ensaio inteiro (estático)
        sel = t >= t_ini
        if np.count_nonzero(sel) > 1:
            g = metricas_gerais(t[sel], ref[sel], h[sel], self.crit)
            rot = f"últimos {janela:g} s" if janela else "ensaio inteiro"
            self.caixa.set_text(
                f"{rot}\n"
                f"média {g['erro_medio']:+.2f} cm   RMS {g['erro_rms']:.2f} cm   "
                f"|e|máx {g['erro_max_abs']:.2f} cm\n"
                f"IAE {g['IAE']:.1f} cm·s   dentro ±{self.crit.tol:g}: {g['dentro_tol_pct']:.0f} %")

        self.ax_h.set_title(
            f"t = {t[-1]:.1f} s   ref = {ref[-1]:.2f} cm   altura = {h[-1]:.2f} cm   "
            f"erro = {e[-1]:+.2f} cm   PWM = {pwm[-1]}", fontsize=10)


def plot_estatico(t, ref, h, pwm, crit: Criterios, titulo: str):
    f = Figura(crit)
    f.preencher(t, ref, h, pwm, janela=None)
    f.fig.suptitle(titulo)
    return f.fig


def salvar_metricas(t, ref, h, crit: Criterios, base: Path, origem: str) -> None:
    txt = texto_metricas(t, ref, h, crit, origem)
    print("\n" + txt)
    caminho = base.with_name(base.stem + "_metricas.txt")
    caminho.write_text(txt + "\n", encoding="utf-8")
    print(f"\nMétricas salvas em {caminho}")


# ----------------------------------------------------------------------------
# Modos
# ----------------------------------------------------------------------------
def modo_arquivo(caminho: Path, crit: Criterios) -> None:
    amostras = [a for a in map(parse_linha, caminho.read_text(errors="ignore").splitlines()) if a]
    if len(amostras) < 2:
        sys.exit(f"Menos de 2 linhas no formato Tempo;Referencia;Altura;PWM em {caminho}")
    t, ref, h, pwm = (np.array(c) for c in zip(*amostras))
    fig = plot_estatico(t, ref, h, pwm, crit, f"Levitador pneumático: {caminho.name}")
    png = caminho.with_suffix(".png")
    fig.savefig(png, dpi=150)
    print(f"Gráfico salvo em {png}")
    salvar_metricas(t, ref, h, crit, caminho.with_suffix(""), caminho.name)
    plt.show()


def modo_serial(args, crit: Criterios) -> None:
    try:
        import serial
    except ImportError:
        sys.exit("Falta o pyserial. Rode com: uv run knowledge/levitator/plot_levitador_serial.py")

    porta = args.porta or detectar_porta()
    base = Path(args.saida) if args.saida else Path(datetime.now().strftime("levitador_%Y%m%d_%H%M%S"))
    csv_path, png_path = base.with_suffix(".csv"), base.with_suffix(".png")

    ser = serial.Serial(porta, args.baud, timeout=0.5)
    time.sleep(2.0)  # abrir a porta reseta o Uno (DTR); espera o bootloader
    ser.reset_input_buffer()

    dados = Dados()
    parar = threading.Event()
    csv_f = open(csv_path, "w", encoding="utf-8")
    csv_f.write(CABECALHO + "\n")

    threading.Thread(target=ler_serial, args=(ser, dados, csv_f, parar), daemon=True).start()
    threading.Thread(target=ler_teclado, args=(ser, parar), daemon=True).start()
    print(f"Gravando em {csv_path}. Digite comandos (ex.: SET REF=25) e Enter. Feche a janela para sair.")

    fig = Figura(crit)

    def atualizar(_):
        fig.preencher(*dados.copia(), janela=args.janela)
        return fig.l_ref, fig.l_h, fig.l_e, fig.l_u

    anim = FuncAnimation(fig.fig, atualizar, interval=100, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        parar.set()
        ser.close()
        csv_f.close()

    t, ref, h, pwm = dados.copia()
    if len(t) < 2:
        print("Nenhuma amostra recebida. Confira a porta, o baud (9600) e se o firmware está gravado.")
        return
    estatica = plot_estatico(t, ref, h, pwm, crit, f"Levitador pneumático: {csv_path.name}")
    estatica.savefig(png_path, dpi=150)
    plt.close(estatica)
    print(f"{len(t)} amostras salvas em {csv_path}; gráfico completo em {png_path}")
    salvar_metricas(t, ref, h, crit, base, csv_path.name)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--porta", help="porta serial (ex.: /dev/ttyACM0, COM3); padrão: detectar")
    ap.add_argument("--baud", type=int, default=9600, help="baud rate (padrão 9600, igual ao firmware)")
    ap.add_argument("--janela", type=float, default=30.0,
                    help="segundos visíveis no gráfico ao vivo (0 = tudo; padrão 30)")
    ap.add_argument("--saida", help="caminho base dos arquivos gravados (padrão: levitador_<data>_<hora>)")
    ap.add_argument("--arquivo", type=Path, help="plotar um CSV/log já gravado em vez de ler a serial")
    ap.add_argument("--tol", type=float, default=1.0,
                    help="faixa de acomodação ±tol em cm (padrão 1.0)")
    ap.add_argument("--regime", type=float, default=5.0,
                    help="últimos N s de cada degrau usados como regime (padrão 5)")
    args = ap.parse_args()
    crit = Criterios(tol=args.tol, regime=args.regime)

    if args.arquivo:
        modo_arquivo(args.arquivo, crit)
    else:
        modo_serial(args, crit)


if __name__ == "__main__":
    main()
