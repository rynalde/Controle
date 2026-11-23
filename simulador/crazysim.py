"""O LQR voando no firmware real do Crazyflie, no CrazySim (firmware compilado para PC + MuJoCo).

O CrazySim é usado como biblioteca, sem patches: o crazysim.py dele monta o modelo e conversa
com o firmware; o laço de física é o nosso (Simulador._laco), que também aplica as perturbações
(empurrão ou vento) e guarda a pose verdadeira do drone, e a interface gráfica desenha a cena.

Na primeira vez, instalar() baixa o CrazySim no commit fixado e compila o firmware de simulação
(cf2) em ~/.cache/crazysim-uv (uns 5 minutos; precisa de git, gcc e make). É firmware SITL:
nunca grave num Crazyflie real. O voo só aceita endereços udp:// (o simulador).
"""
import atexit
import csv
import importlib.util
import os
import subprocess
import threading
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import mujoco

from .modelo import ALTURA, SAIDA, trajetoria, referencia
from .firmware import F_CTRL, MalhaExterna, atitude_do_firmware, setpoint_para_firmware
from .modelo import dlqr

CACHE = Path(os.environ.get("CRAZYSIM_DIR", Path.home() / ".cache" / "crazysim-uv"))
COMMIT = "3ec8b55da4bff887da542a9f314da825460e65be"
FW = CACHE / "CrazySim" / "crazyflie-firmware"
SIMDIR = FW / "tools" / "crazyflie-simulation" / "simulator_files" / "mujoco"
CF2 = FW / "sitl_make" / "build" / "cf2"
MODELO_CF = "cf2x_L250"
PORTA = 19950                        # firmware; o cflib fala na porta 19850
URI = "udp://127.0.0.1:19850"
DT = 0.001                           # s, passo da física

# Testes: trajetória, duração do hover, perturbação (aplicada 'atraso' s depois que o LQR assume)
TESTES = {
    "hover":       dict(titulo="Hover", traj="hover"),
    "degrau":      dict(titulo="Degrau", traj="degrau"),
    "circulo":     dict(titulo="Círculo", traj="circulo"),
    "oito":        dict(titulo="Oito", traj="oito"),
    "waypoints":   dict(titulo="Waypoints", traj="waypoints"),
    "empurrao_y":  dict(titulo="Empurrão lateral: 0,06 N em +y por 0,3 s", traj="hover", dur=10, eixo=1,
                        pert={"tipo": "empurrao", "f": [0, 0.06, 0], "dur": 0.3}, atraso=2),
    "empurrao_z":  dict(titulo="Empurrão para baixo: 0,15 N por 0,2 s", traj="hover", dur=10, eixo=2,
                        pert={"tipo": "empurrao", "f": [0, 0, -0.15], "dur": 0.2}, atraso=2),
    "vento":       dict(titulo="Vento constante de 2 m/s em +x (degrau)", traj="hover", dur=12, eixo=0,
                        pert={"tipo": "vento", "v": [2, 0, 0]}, atraso=2),
    "massa":       dict(titulo="Drone 10 % mais pesado (todo o voo)", traj="hover", dur=10, eixo=2, massa=0.0351),
    "turbulencia": dict(titulo="Oito com turbulência moderada (Dryden)", traj="oito",
                        pert={"tipo": "vento", "v": [0, 0, 0], "turbulencia": "moderate"}, atraso=0),
}
PERTURBACOES = ["empurrao_y", "empurrao_z", "vento", "massa"]   # a figura do documento


def instalado():
    return (SIMDIR / "crazysim.py").exists() and CF2.exists()


def instalar(log=print):
    """Baixa o CrazySim (só os submódulos que a compilação SITL usa) e compila o cf2."""
    def rodar(*cmd, cwd=None, **kw):
        log("$ " + " ".join(map(str, cmd)))
        subprocess.run(list(map(str, cmd)), cwd=cwd, check=True, **kw)
    if not (SIMDIR / "crazysim.py").exists():
        repo = CACHE / "CrazySim"
        subprocess.run(["rm", "-rf", str(repo)]); repo.mkdir(parents=True)
        rodar("git", "init", "-q", cwd=repo)
        rodar("git", "remote", "add", "origin", "https://github.com/gtfactslab/CrazySim.git", cwd=repo)
        rodar("git", "fetch", "-q", "--depth", "1", "origin", COMMIT, cwd=repo)
        rodar("git", "checkout", "-q", "FETCH_HEAD", cwd=repo)
        rodar("git", "submodule", "update", "--init", "--depth", "1", "crazyflie-firmware", cwd=repo)
        rodar("git", "submodule", "update", "--init", "--depth", "1", "vendor/FreeRTOS", "vendor/libdw1000",
              "tools/crazyflie-simulation", cwd=FW)
        rodar("git", "-C", "tools/crazyflie-simulation", "submodule", "update", "--init", "--depth", "1",
              "simulator_files/mujoco/drone-models", cwd=FW)
    if not CF2.exists():
        build = FW / "sitl_make" / "build"
        build.mkdir(parents=True, exist_ok=True)
        # O GCC 14 ou mais novo trata como erro o que o firmware SITL tem como aviso.
        avisos = ("-Wno-error=implicit-function-declaration -Wno-error=int-conversion "
                  "-Wno-error=incompatible-pointer-types")
        rodar("cmake", f"-DCMAKE_C_FLAGS={avisos}", "..", cwd=build, stdout=subprocess.DEVNULL)
        rodar("make", f"-j{os.cpu_count()}", "cf2", cwd=build, stdout=subprocess.DEVNULL)
    log("CrazySim pronto.")


_cs = None


def _crazysim():
    """O crazysim.py do CrazySim, importado como módulo."""
    global _cs
    if _cs is None:
        spec = importlib.util.spec_from_file_location("crazysim_upstream", SIMDIR / "crazysim.py")
        _cs = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_cs)
        _cs._PARAMS_ORIGINAIS = dict(_cs.MOTOR_PARAMS)
    return _cs


class Simulador:
    """Firmware cf2 + física do CrazySim em tempo real, numa thread. Com perturbações e pose verdadeira."""

    def __init__(self, massa=None, log=print):
        if not instalado():
            raise RuntimeError("CrazySim não instalado: use o botão 'Instalar CrazySim' (ou instalar()).")
        if subprocess.run(["pgrep", "-x", "cf2"], capture_output=True).returncode == 0:
            raise RuntimeError("Já existe um firmware cf2 rodando (outro simulador aberto?). Feche-o antes.")
        cs = _crazysim()
        self.log = log
        pasta = CF2.parent / "0"; pasta.mkdir(exist_ok=True)
        self.fw = subprocess.Popen([str(CF2), str(PORTA)], cwd=pasta,
                                   stdout=open(pasta / "out.log", "w"), stderr=open(pasta / "error.log", "w"))
        atexit.register(self.fw.kill)           # não deixa o firmware órfão se o programa fechar no meio
        time.sleep(1.0)
        cs.MOTOR_PARAMS[MODELO_CF] = cs._PARAMS_ORIGINAIS[MODELO_CF]
        if massa is not None:
            cs.MOTOR_PARAMS[MODELO_CF] = replace(cs.MOTOR_PARAMS[MODELO_CF], mass=massa)
        self.sim = cs.CrazySimMuJoCo(model_path=os.path.join(cs._HERE, cs.MODEL_PATHS[MODELO_CF]), host="127.0.0.1",
                                     base_port=PORTA, spawn_positions=[(0.0, 0.0)], timestep=DT, model_type=MODELO_CF,
                                     noise_model=cs.SensorNoiseModel(dt=DT), ground_effect=True)
        self.m, self.d = self.sim.model, self.sim.data
        self.agente = self.sim.agents[0]
        self.lock = threading.Lock()
        self.conectado = threading.Event()
        self.rodando = True
        self._pedido = None                      # perturbação pedida, aplicada no próximo passo
        self._pert, self.t_pert = None, None
        self.thread = threading.Thread(target=self._laco, daemon=True)
        self.thread.start()

    def _laco(self):
        try:
            self.agente.handshake()
        except OSError:
            return                               # fechado antes de o firmware conectar
        self.agente.start_threads()
        self.conectado.set()
        mujoco.mj_forward(self.m, self.d)        # o efeito solo precisa de xmat já no 1º passo
        a, d = self.agente, self.d
        while self.rodando:
            t0 = time.perf_counter()
            with self.lock:
                self._perturbacao()
                a.update_motors(); a.apply_aero_effects(); a.update_led_materials()
                mujoco.mj_step(self.m, d)
                a.send_sensor_data()
            espera = DT - (time.perf_counter() - t0)
            if espera > 0:
                time.sleep(espera)

    def _perturbacao(self):
        if self._pedido is not None:
            self._pert, self._pedido, self.t_pert = self._pedido, None, self.d.time
            if self._pert["tipo"] == "vento":
                v = np.array(self._pert["v"], float)
                self.agente._wind_model = _crazysim().WindModel(
                    speed=float(np.linalg.norm(v[:2])), direction_deg=float(np.degrees(np.arctan2(v[1], v[0]))),
                    turbulence=self._pert.get("turbulencia", "none"), dt=DT)
        if self._pert is not None and self._pert["tipo"] == "empurrao":
            ativo = self.d.time - self.t_pert < self._pert["dur"]
            self.d.xfrc_applied[self.agente._body_id, :3] = self._pert["f"] if ativo else 0.0

    def perturbar(self, cfg):
        self._pedido = dict(cfg)
        self.log(f"   >>> perturbação aplicada: {cfg}")

    def pose(self):
        """(qpos, posição do corpo) copiados sob a trava, para desenhar e para o registro."""
        with self.lock:
            return self.d.qpos.copy(), self.d.xpos[self.agente._body_id].copy()

    def fechar(self):
        self.rodando = False
        self.thread.join(timeout=2)
        self.agente.stop()
        self.fw.terminate()
        try:
            self.fw.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.fw.kill()


def voar(nome, sim, log=print, cancelar=None):
    """Decola com o high-level commander, segue a trajetória com a malha externa a 50 Hz e pousa.
    Devolve o registro: tempo, posição estimada (Kalman) e verdadeira, referência e comandos."""
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig

    cfg = TESTES[nome]
    dt = 1 / F_CTRL
    t, p = trajetoria(cfg["traj"], dt, cfg.get("dur", 6.0))
    x_ref, u_ref = referencia(t, p, 1 if cfg["traj"] == "degrau" else 3)
    externa = MalhaExterna(dlqr(dt), dt)
    if not sim.conectado.wait(15):
        raise RuntimeError("O firmware não conectou ao simulador em 15 s.")

    cflib.crtp.init_drivers()
    (SAIDA / "cflib_cache").mkdir(parents=True, exist_ok=True)
    log(f"Conectando a {URI} ...")
    cf = None
    for tentativa in range(5):          # logo depois de ligar, o firmware às vezes não responde: tenta de novo
        cf = Crazyflie(rw_cache=str(SAIDA / "cflib_cache"))
        pronto = threading.Event()
        cf.connected.add_callback(lambda _uri: pronto.set())
        cf.open_link(URI)
        if pronto.wait(10):
            break
        log(f"   o firmware não respondeu (tentativa {tentativa + 1} de 5); tentando de novo ...")
        cf.close_link(); cf = None
    if cf is None:
        raise RuntimeError("O firmware não respondeu ao cflib.")
    try:
        cf.param.set_value("stabilizer.estimator", "2")      # Kalman
        cf.param.set_value("stabilizer.controller", "1")     # PID (usamos as malhas de atitude e taxa)
        cf.param.set_value("commander.enHighLevel", "1")
        estado, chegou = {}, threading.Event()
        logs = []
        for nome_bloco, variaveis in [("pos_vel", ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
                                                   "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"]),
                                      ("atitude", ["stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw"])]:
            lc = LogConfig(name=nome_bloco, period_in_ms=10)
            for v in variaveis:
                lc.add_variable(v, "float")
            cf.log.add_config(lc)
            lc.data_received_cb.add_callback(lambda _ts, dados, _log: (estado.update(dados), chegou.set()))
            lc.start(); logs.append(lc)
        if not chegou.wait(10.0):
            raise RuntimeError("O simulador não mandou dados em 10 s.")
        time.sleep(1.0)

        def medir():
            e = estado
            pos = np.array([e["stateEstimate.x"], e["stateEstimate.y"], e["stateEstimate.z"]])
            vel = np.array([e["stateEstimate.vx"], e["stateEstimate.vy"], e["stateEstimate.vz"]])
            return pos, vel, atitude_do_firmware(e["stateEstimate.roll"], e["stateEstimate.pitch"], e["stateEstimate.yaw"])

        hl = cf.high_level_commander
        reg, tp = [], None
        try:
            cf.commander.send_setpoint(0, 0, 0, 0)            # destrava o setpoint roll/pitch/empuxo
            cf.commander.send_notify_setpoint_stop()
            cf.supervisor.send_arming_request(True)
            time.sleep(1.0)
            log(f"Decolando para {ALTURA} m (high-level commander) ...")
            hl.takeoff(ALTURA, 4.0)
            time.sleep(6.0)
            origem = medir()[0] - [0.0, 0.0, ALTURA]          # a trajetória é relativa a este ponto
            origem_real = sim.pose()[1] - [0.0, 0.0, ALTURA]
            log(f"Em hover. Passando o comando para o LQR ({F_CTRL:.0f} Hz) ...")
            inicio = time.time()
            for k in range(len(t)):
                if cancelar is not None and cancelar.is_set():
                    log("   Interrompido."); break
                if "pert" in cfg and tp is None and t[k] >= cfg["atraso"]:
                    sim.perturbar(cfg["pert"]); tp = t[k]
                pos, vel, (phi_m, theta_m, psi_m) = medir()
                pos = pos - origem
                real = sim.pose()[1] - origem_real
                erro = np.linalg.norm(pos - x_ref[k, 0:3])
                if erro > 1.0 or max(abs(phi_m), abs(theta_m)) > np.radians(40) or pos[2] < 0.15:
                    log(f"   ABORTADO em t = {t[k]:.2f} s: erro {erro:.2f} m, inclinação "
                        f"{np.degrees(max(abs(phi_m), abs(theta_m))):.0f}°, altura {pos[2]:.2f} m.")
                    break
                phi, theta, u1 = externa.comando(pos.copy(), vel.copy(), psi_m, x_ref[k], u_ref[k])
                cf.commander.send_setpoint(*setpoint_para_firmware(phi, theta, u1))
                reg.append([t[k], *pos, *vel, phi_m, theta_m, psi_m, phi, theta, u1, *x_ref[k, 0:3], *real])
                time.sleep(max(0.0, inicio + (k + 1) * dt - time.time()))
        finally:
            log("Devolvendo o comando ao high-level commander e pousando ...")
            cf.commander.send_notify_setpoint_stop()
            hl.land(0.0, 3.0)
            time.sleep(3.5)
            hl.stop()
            for lc in logs:
                lc.stop()
    finally:
        cf.close_link()

    reg = np.array(reg)
    cab = ["t", "x", "y", "z", "vx", "vy", "vz", "phi", "theta", "psi", "phi_cmd", "theta_cmd", "u1_cmd",
           "x_ref", "y_ref", "z_ref", "x_real", "y_real", "z_real"]
    (SAIDA / "crazysim").mkdir(parents=True, exist_ok=True)
    arquivo = SAIDA / "crazysim" / f"{nome}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with open(arquivo, "w", newline="") as f:
        csv.writer(f).writerows([cab, *reg])
    log(f"Registro do voo: {arquivo}")
    X = np.zeros((len(reg), 12)); X[:, 0:9] = reg[:, 1:10]
    return dict(nome=nome, t=reg[:, 0], X=X, est=reg[:, 1:4], ref=reg[:, 13:16], real=reg[:, 16:19],
                cmd=reg[:, 10:13], tp=tp, x_ref=x_ref[:len(reg)])


def metricas(v, limiar=0.03):
    """Erro com a posição verdadeira; depois da perturbação, o tempo até voltar a menos de 3 cm."""
    e = np.linalg.norm(v["real"] - v["ref"], axis=1)
    m = dict(rms=np.sqrt(np.mean(e**2)) * 100, max=e.max() * 100, regime=np.mean(e[v["t"] > v["t"][-1] - 2]) * 100)
    if v["tp"] is not None:
        apos = v["t"] >= v["tp"]
        fora = np.nonzero((e > limiar) & apos)[0]
        m["t_rec"] = (v["t"][fora[-1]] - v["tp"]) if len(fora) else 0.0
        m["recuperou"] = bool(len(fora) == 0 or v["t"][fora[-1]] < v["t"][-1] - 0.5)
    return m


def resumo(v):
    m = metricas(v)
    volta = "" if "t_rec" not in m else (f" | volta a < 3 cm em {m['t_rec']:.1f} s" if m["recuperou"] else " | não volta")
    return f"   {TESTES[v['nome']]['titulo']}: erro RMS {m['rms']:.1f} cm | máximo {m['max']:.1f} cm | regime {m['regime']:.1f} cm{volta}"


def figura_perturbacoes(fig, voos):
    """Desvio verdadeiro e estimado no eixo perturbado, e o comando correspondente (uma linha por teste)."""
    ax = fig.subplots(len(voos), 2, squeeze=False)
    for k, v in enumerate(voos):
        cfg = TESTES[v["nome"]]
        eixo = cfg.get("eixo", 0); n = "xyz"[eixo]
        a, b = ax[k]
        a.plot(v["t"], (v["real"][:, eixo] - v["ref"][:, eixo]) * 100, color="#eb6834", lw=2, label=f"{n} real − referência")
        a.plot(v["t"], (v["est"][:, eixo] - v["ref"][:, eixo]) * 100, color="#2a78d6", lw=1.2, ls="--",
               label=f"{n} estimado (Kalman)")
        a.set_ylabel("desvio [cm]"); a.set_title(cfg["titulo"], fontsize=11, loc="left")
        if eixo == 2:
            b.plot(v["t"], v["cmd"][:, 2], color="#6250d6", lw=1.6, label="u1 comandado")
            b.axhline(9.81, color="#888780", lw=1, ls=":"); b.set_ylabel("u1 [m/s²]")
        else:
            b.plot(v["t"], np.degrees(v["cmd"][:, 1 if eixo == 0 else 0]), color="#6250d6", lw=1.6,
                   label=("θ" if eixo == 0 else "φ") + " comandado")
            b.set_ylabel("ângulo [°]")
        for c in (a, b):
            if v["tp"] is not None:
                c.axvline(v["tp"], color="#e34948", lw=1, ls=":")
            c.grid(alpha=0.3); c.legend(fontsize=8, loc="upper right")
    ax[-1, 0].set_xlabel("t [s]"); ax[-1, 1].set_xlabel("t [s]")
    fig.suptitle("Resposta do LQR em cascata a perturbações no CrazySim (linha vermelha: início da perturbação)")
