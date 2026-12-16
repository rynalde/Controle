"""Voos no CrazySim puro (firmware real do Crazyflie compilado para PC + MuJoCo), só com o controle do firmware.

As avaliações usam o CrazySim puro: o sitl_singleagent.sh do upstream, sem alteração, sobe o
firmware e a física com o visualizador dele, com todo o realismo ligado (ruído de sensores e efeito
solo). Nenhum controlador nosso: o PC só manda pontos da trajetória pelo cflib
(send_position_setpoint) e o controlador de posição PID do firmware voa. Vento, turbulência e massa
são opções do próprio script; as métricas usam a posição estimada pelo Kalman, como no voo real.

A classe Simulador (laço de física nosso, N drones, pose verdadeira) fica como alternativa ao SimuladorEmProcesso.

Na primeira vez, instalar() baixa o CrazySim no commit fixado e compila o firmware de simulação
(cf2) em ~/.cache/crazysim-uv (uns 5 minutos; precisa de git, gcc e make). É firmware SITL:
nunca grave num Crazyflie real. O voo só aceita endereços udp:// (o simulador).
"""
import atexit
import csv
import importlib.util
import json
import multiprocessing
import queue
import os
import signal
import subprocess
import sys
import threading
import time
import types
from dataclasses import replace
from pathlib import Path

import numpy as np
import mujoco

from .lighthouse import PERIODO as PERIODO_LH, Estacoes, SocketSemPose
from .modelo import ALTURA, SAIDA, trajetoria
from .malha_externa import F_CTRL, atitude_do_firmware

CACHE = Path(os.environ.get("CRAZYSIM_DIR", Path.home() / ".cache" / "crazysim-uv"))
COMMIT = "3ec8b55da4bff887da542a9f314da825460e65be"
FW = CACHE / "CrazySim" / "crazyflie-firmware"
SIMDIR = FW / "tools" / "crazyflie-simulation" / "simulator_files" / "mujoco"
CF2 = FW / "sitl_make" / "build" / "cf2"
MODELO_CF = "cf2x_L250"
PORTA = 19950                        # firmware; o cflib fala na porta 19850
URI_BASE = 19850                     # cflib do drone i: udp://127.0.0.1:19850+i
DT = 0.001                           # s, passo da física

LANCADOR = SIMDIR / "launch" / "sitl_singleagent.sh"
OPCOES = ["--sensor-noise", "--ground-effect"]   # realismo, em todos os voos

# Testes: trajetória, duração do hover, opções extras do sitl_singleagent.sh, eixo da figura de perturbações
TESTES = {
    "hover":       dict(titulo="Hover", traj="hover"),
    "degrau":      dict(titulo="Degrau", traj="degrau"),
    "circulo":     dict(titulo="Círculo", traj="circulo"),
    "oito":        dict(titulo="Oito", traj="oito"),
    "waypoints":   dict(titulo="Waypoints", traj="waypoints"),
    "vento":       dict(titulo="Vento constante de 2 m/s em +x", traj="hover", dur=10, eixo=0,
                        opcoes=["--wind-speed", "2", "--wind-direction", "0"]),
    "massa":       dict(titulo="Drone 10 % mais pesado", traj="hover", dur=10, eixo=2, opcoes=["-M", "0.0351"]),
    "turbulencia": dict(titulo="Oito com turbulência moderada (Dryden)", traj="oito", opcoes=["--turbulence", "moderate"]),
}
PERTURBACOES = ["vento", "massa", "turbulencia"]   # a figura do documento


MACOS = sys.platform == "darwin"
PATCHES_MACOS = Path(__file__).parent / "macos"
FREERTOS_MACOS = "dbf70559b27d39c1fdb68dfb9a32140b6a6777a0"   # FreeRTOS-Kernel V11.1.0


def _adaptar_macos(rodar):
    """O firmware SITL do CrazySim só compila e roda no Linux. No macOS:
    FreeRTOS V11.1.0, cuja porta POSIX suporta macOS (a 10.4.1 trava as tarefas), e os patches de
    flight/sim/macos/: seções do linker no formato Mach-O, wake time em TickType_t (64 bits), envio
    para 127.0.0.1 em vez de 0.0.0.0, pilha fixa de pthread, o visualizador via mjpython e, com janela,
    a física numa thread própria com ritmo por prazo (o set_texts do mjpython travava a física em ~0,14x)."""
    rtos = FW / "vendor" / "FreeRTOS"
    rodar("git", "fetch", "-q", "--depth", "1", "https://github.com/FreeRTOS/FreeRTOS-Kernel.git",
          FREERTOS_MACOS, cwd=rtos)
    rodar("git", "checkout", "-q", "FETCH_HEAD", cwd=rtos)
    rodar("git", "apply", PATCHES_MACOS / "freertos.patch", cwd=rtos)
    rodar("git", "apply", PATCHES_MACOS / "firmware.patch", cwd=FW)
    rodar("git", "apply", PATCHES_MACOS / "simulacao.patch", cwd=FW / "tools" / "crazyflie-simulation")


# Deck Lighthouse no firmware SITL, alimentado pelos ângulos de flight/sim/lighthouse.py; a geometria vai para a
# "flash" (eeprom.bin na pasta do drone). Inclui a correção de lighthouse_geometry.c (matriz 1×3 no lugar de 3×1,
# que a CMSIS do drone real não confere e o SITL confere).
PATCH_LIGHTHOUSE = Path(__file__).parent / "lighthouse.patch"


def _com_lighthouse():
    return subprocess.run(["git", "apply", "--reverse", "--check", str(PATCH_LIGHTHOUSE)], cwd=FW,
                          capture_output=True).returncode == 0


def instalado():
    return (SIMDIR / "crazysim.py").exists() and CF2.exists() and _com_lighthouse()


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
        if MACOS:
            _adaptar_macos(rodar)
    if not _com_lighthouse():                   # instalação nova ou anterior ao Lighthouse: aplica e recompila
        rodar("git", "apply", PATCH_LIGHTHOUSE, cwd=FW)
        CF2.unlink(missing_ok=True)
    if not CF2.exists():
        build = FW / "sitl_make" / "build"
        build.mkdir(parents=True, exist_ok=True)
        # O GCC 14 ou mais novo trata como erro o que o firmware SITL tem como aviso.
        avisos = ("-Wno-error=implicit-function-declaration -Wno-error=int-conversion "
                  "-Wno-error=incompatible-pointer-types")
        # O CMakeLists exige o pkg-config sem usá-lo; o macOS não o traz.
        extra = ["-DPKG_CONFIG_EXECUTABLE=/usr/bin/true"] if MACOS else []
        rodar("cmake", f"-DCMAKE_C_FLAGS={avisos}", *extra, "..", cwd=build, stdout=subprocess.DEVNULL)
        rodar("make", f"-j{os.cpu_count()}", "cf2", cwd=build, stdout=subprocess.DEVNULL)
    log("CrazySim pronto.")


_cs = None


def _clip(a, a_min, a_max, *resto, **kw):
    """np.clip com o mesmo resultado, mas min/max quando a é um escalar. O CrazySim chama np.clip 10 vezes por
    passo em escalares (rotação de cada motor, cada eixo da IMU), a ~17 µs cada: ~170 µs do passo de 1 ms."""
    if not resto and not kw and isinstance(a, (float, int, np.floating, np.integer)):
        return min(max(a, a_min), a_max)
    return np.clip(a, a_min, a_max, *resto, **kw)


def _crazysim():
    """O crazysim.py do CrazySim, importado como módulo, com o np.clip rápido para escalares (_clip)."""
    global _cs
    if _cs is None:
        spec = importlib.util.spec_from_file_location("crazysim_upstream", SIMDIR / "crazysim.py")
        _cs = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_cs)
        rapido = types.ModuleType("numpy_clip_rapido")
        rapido.__getattr__ = lambda nome: getattr(np, nome)
        rapido.clip = _clip
        _cs.np = rapido
        _cs._PARAMS_ORIGINAIS = dict(_cs.MOTOR_PARAMS)
    return _cs


class Simulador:
    """Firmwares cf2 + física do CrazySim em tempo real, numa thread, com a pose verdadeira.

    Um drone por posição de 'spawn'; o drone i usa o firmware na porta PORTA + i e o cflib em
    udp://127.0.0.1:19850+i (como o sitl_multiagent_square.sh do upstream). eficiencia[i] multiplica
    a força de cada rotor do drone i (perda física de empuxo).

    lighthouse: um lighthouse.Estacoes (ou True, a sala de lighthouse_sala.yaml). O firmware recebe os
    ângulos das estações no lugar da pose verdadeira. A "flash" de cada drone (eeprom.bin, com o mapa do
    Lighthouse) fica entre execuções, como no drone real; apagar_flash=True começa com ela vazia.
    """

    def __init__(self, spawn=((0.0, 0.0),), massa=None, log=print, lighthouse=None, apagar_flash=False, primeiro=0,
                 checar_cf2=True, vento=None):
        """primeiro: número do primeiro drone (portas e pasta da flash), para vários simuladores lado a lado;
        aí quem os cria confere antes que não há outro firmware rodando (checar_cf2=False).
        vento: argumentos do WindModel do CrazySim (speed, direction_deg, gust_intensity, turbulence); ele age
        pelo arrasto, que usa a velocidade em relação ao ar."""
        if not instalado():
            raise RuntimeError("CrazySim não instalado: use o botão 'Instalar CrazySim' (ou instalar()).")
        if checar_cf2:
            _nenhum_cf2_rodando()
        cs = _crazysim()
        self.log, self.fws = log, []
        for i in range(primeiro, primeiro + len(spawn)):
            pasta = CF2.parent / str(i); pasta.mkdir(exist_ok=True)
            if apagar_flash:
                (pasta / "eeprom.bin").unlink(missing_ok=True)
            fw = subprocess.Popen([str(CF2), str(PORTA + i)], cwd=pasta,
                                  stdout=open(pasta / "out.log", "w"), stderr=open(pasta / "error.log", "w"))
            atexit.register(fw.kill)            # não deixa o firmware órfão se o programa fechar no meio
            self.fws.append(fw)
        time.sleep(1.0)
        cs.MOTOR_PARAMS[MODELO_CF] = cs._PARAMS_ORIGINAIS[MODELO_CF]
        if massa is not None:
            cs.MOTOR_PARAMS[MODELO_CF] = replace(cs.MOTOR_PARAMS[MODELO_CF], mass=massa)
        self.multi = len(spawn) > 1
        self.sim = cs.CrazySimMuJoCo(model_path=os.path.join(cs._HERE, cs.MODEL_PATHS[MODELO_CF]), host="127.0.0.1",
                                     base_port=PORTA + primeiro, spawn_positions=list(spawn), timestep=DT,
                                     model_type=MODELO_CF,
                                     noise_model=cs.SensorNoiseModel(dt=DT), ground_effect=True, downwash=self.multi,
                                     wind_model=cs.WindModel(dt=DT, **vento) if vento else None)
        self.m, self.d, self.agentes = self.sim.model, self.sim.data, self.sim.agents
        self.agente = self.agentes[0]
        self._qpos0 = self.d.qpos.copy()         # drones parados no chão, para colocar()
        if lighthouse is True:
            lighthouse = Estacoes()
        self.lighthouse = lighthouse
        if lighthouse is not None:
            for a in self.agentes:
                a._sock = SocketSemPose(a._sock)
        self.eficiencia = [1.0] * len(spawn)
        self.leds = True                         # cor dos LEDs no modelo, só para quem desenha a cena
        self.atraso_max = 0.0                    # s, maior atraso de um passo em relação ao tempo real
        self.lock = threading.Lock()
        self.conectado = threading.Event()
        self.rodando = True
        self.thread = threading.Thread(target=self._laco, daemon=True)
        self.thread.start()

    def _laco(self):
        def handshake(a):
            try:
                a.handshake()
            except OSError:
                pass                             # fechado antes de o firmware conectar
        hs = [threading.Thread(target=handshake, args=(a,)) for a in self.agentes]
        for h in hs:
            h.start()
        for h in hs:
            h.join()
        if not self.rodando:
            return
        mujoco.mj_forward(self.m, self.d)        # o efeito solo precisa de xmat já no 1º passo
        for a in self.agentes:
            a.start_threads()
        self.conectado.set()
        inicio, k = time.perf_counter(), 0
        while self.rodando:
            with self.lock:
                for a, e in zip(self.agentes, self.eficiencia):
                    a.update_motors()
                    if e != 1.0:
                        for f in a._act_force:
                            self.d.ctrl[f] *= e
                    a.apply_aero_effects()
                    if self.leds:
                        a.update_led_materials()
                if self.multi:
                    self.sim._apply_downwash()
                mujoco.mj_step(self.m, self.d)
                for a in self.agentes:
                    a.send_sensor_data()
                if self.lighthouse is not None:
                    self._lighthouse(k)
            k += 1
            self._apos_passo(k)
            espera = inicio + k * DT - time.perf_counter()
            if espera > 0:
                time.sleep(espera)
            else:
                self.atraso_max = max(self.atraso_max, -espera)

    def _lighthouse(self, k):
        """A cada volta de cada estação (as estações defasadas), os ângulos dela para cada drone."""
        passos = round(PERIODO_LH / DT)
        for j, bs in enumerate(self.lighthouse.ids):
            if (k + j * passos // len(self.lighthouse.ids)) % passos:
                continue
            for a in self.agentes:
                if a._firmware_addr:
                    R = self.d.xmat[a._body_id].reshape(3, 3)
                    for pacote in self.lighthouse.pacotes(bs, self.d.xpos[a._body_id], R):
                        a._sock._sock.sendto(pacote, a._firmware_addr)

    def colocar(self, x, y, yaw=0.0, i=0):
        """Põe o drone i parado no chão em (x, y), com a guinada dada (rad): as mãos de quem calibra."""
        with self.lock:
            corpo = self.m.body(f"cf{i}_drone")
            q, v = self.m.jnt_qposadr[corpo.jntadr[0]], self.m.jnt_dofadr[corpo.jntadr[0]]
            self.d.qpos[q:q + 3] = [x, y, self._qpos0[q + 2]]
            self.d.qpos[q + 3:q + 7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
            self.d.qvel[v:v + 6] = 0.0
            mujoco.mj_forward(self.m, self.d)

    def _apos_passo(self, k):
        """Gancho chamado depois de cada passo da física, fora da trava (o MEIA usa para a janela)."""

    def pose(self):
        """(qpos, posição do corpo do drone 0) copiados sob a trava, para desenhar e para o registro."""
        with self.lock:
            return self.d.qpos.copy(), self.d.xpos[self.agente._body_id].copy()

    def poses(self):
        """Posição verdadeira de cada drone, uma linha por drone."""
        with self.lock:
            return np.array([self.d.xpos[a._body_id] for a in self.agentes])

    def fechar(self):
        self.rodando = False
        self.thread.join(timeout=2)
        for a in self.agentes:
            a.stop()
        for fw in self.fws:
            fw.terminate()
            try:
                fw.wait(timeout=3)
            except subprocess.TimeoutExpired:
                fw.kill()


def _nenhum_cf2_rodando():
    if subprocess.run(["pgrep", "-x", "cf2"], capture_output=True).returncode == 0:
        raise RuntimeError("Já existe um firmware cf2 rodando (outro simulador aberto?). Feche-o antes.")


def _simulador_no_processo(kw, pronto, parar, atraso, memoria=None, i=0, n=1, pedidos=None, feito=None):
    """Roda um Simulador até 'parar'. Com 'memoria' (nome de uma SharedMemory), publica a pose do drone para o
    visor (flight/sim/visor.py) de dentro do laço da física, a cada PASSOS_VISOR passos. 'pedidos' traz (x, y, ψ)
    de SimuladorEmProcesso.colocar; 'feito' avisa que o drone já está lá."""
    from multiprocessing import shared_memory
    from . import visor
    sim = Simulador(**kw)
    sim.leds = False
    shm = shared_memory.SharedMemory(name=memoria) if memoria else None
    if shm is not None:
        p = visor.poses(shm, n)
        q = sim.m.jnt_qposadr[sim.m.body("cf0_drone").jntadr[0]]

        def publicar(k):
            if k % visor.PASSOS_VISOR == 0:          # na thread da física, logo depois do passo: sem trava
                p[i * visor.CAMPOS:(i + 1) * visor.CAMPOS] = sim.d.qpos[q:q + visor.CAMPOS]
                p[-1] = k
        sim._apos_passo = publicar
    try:
        if sim.conectado.wait(30):
            pronto.set()
            while not parar.wait(0.05):
                atraso.value = sim.atraso_max
                while pedidos is not None:
                    try:
                        x, y, yaw = pedidos.get_nowait()
                    except queue.Empty:
                        break
                    sim.colocar(x, y, yaw)
                    feito.set()
    finally:
        sim.fechar()
        if shm is not None:
            shm.close()


class SimuladorEmProcesso:
    """Um Simulador sem janela por drone, cada um no seu processo, para a formação ficar em tempo real.

    Num processo só, cada drone custa ~0,6 ms do passo de 1 ms (quase tudo dentro do CrazySim), e as threads
    do cflib e do controle disputam o GIL com a física: com 2 ou 3 drones ela fica abaixo do tempo real, e o
    firmware, que roda no relógio de parede, perde o controle. Separados, os drones não se enxergam na física:
    sem downwash e sem colisão entre eles (o envelope da formação pousa todos bem antes de se tocarem).
    O drone i usa as mesmas portas e a mesma pasta de flash que teria no Simulador com N drones.
    Não dá acesso à pose ao programa; com visor=True, abre uma janela que mostra todos os drones juntos
    (flight/sim/visor.py, pela pose verdadeira de cada processo)."""

    def __init__(self, spawn=((0.0, 0.0),), espera=30.0, visor=False, por_drone=None, **kw):
        """kw vai para o Simulador de cada drone; por_drone[i] (dict) acrescenta o que só o drone i tem (massa)."""
        from . import visor as _visor
        _nenhum_cf2_rodando()
        ctx = multiprocessing.get_context("spawn")
        self._parar = ctx.Event()
        self._prontos, self._atrasos, self.procs = [], [], []
        self._pedidos, self._feitos = [], []
        self.memoria, self.janela = None, None
        if visor:
            from multiprocessing import shared_memory
            self.memoria = shared_memory.SharedMemory(create=True, size=_visor.tamanho(len(spawn)))
            _visor.poses(self.memoria, len(spawn))[:] = 0.0
        nome = self.memoria.name if self.memoria else None
        for i, s in enumerate(spawn):
            pronto, atraso, pedidos, feito = ctx.Event(), ctx.Value("d", 0.0), ctx.Queue(), ctx.Event()
            p = ctx.Process(target=_simulador_no_processo,
                            args=(dict(kw, **(por_drone[i] if por_drone else {}), spawn=[s], primeiro=i,
                                       checar_cf2=False), pronto, self._parar, atraso,
                                  nome, i, len(spawn), pedidos, feito))
            self._pedidos.append(pedidos); self._feitos.append(feito)
            p.start()
            self._prontos.append(pronto); self._atrasos.append(atraso); self.procs.append(p)
        atexit.register(self.fechar)
        fim = time.time() + espera
        while not all(p.is_set() for p in self._prontos):
            if any(not p.is_alive() for p in self.procs) or time.time() > fim:
                self.fechar()
                raise RuntimeError("O CrazySim não subiu (veja o erro do processo acima)" if time.time() <= fim
                                   else f"O CrazySim não conectou os firmwares em {espera:.0f} s.")
            time.sleep(0.1)
        if self.memoria is not None:
            self.janela = _visor.abrir(nome, spawn)       # no macOS, pelo mjpython (o do .venv)

    def colocar(self, x, y, yaw=0.0, i=0):
        """Põe o drone i parado no chão em (x, y), com a guinada dada (rad), no processo dele; volta quando ele
        já está lá. Como Simulador.colocar: as mãos de quem calibra (geometria e conferência no CrazySim)."""
        self._feitos[i].clear()
        self._pedidos[i].put((float(x), float(y), float(yaw)))
        if not self._feitos[i].wait(5.0):
            raise RuntimeError(f"o processo do drone {i} não pôs o drone em ({x:.2f}, {y:.2f}) em 5 s")

    @property
    def atraso_max(self):
        """s; o maior atraso da física de algum drone em relação ao tempo real."""
        return max(a.value for a in self._atrasos)

    def fechar(self):
        self._parar.set()
        for p in self.procs:
            p.join(timeout=10)
            if p.is_alive():
                p.terminate()
        if self.memoria is not None:                 # o visor percebe a física parada e fecha sozinho
            if self.janela is not None:
                try:
                    self.janela.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.janela.terminate()
            self.memoria.close()
            self.memoria.unlink()
            self.memoria = None


class CrazySim:
    """O sitl_singleagent.sh do upstream, sem alteração: firmware cf2 + física MuJoCo + visualizador."""

    def __init__(self, opcoes=(), log=print):
        if not instalado():
            raise RuntimeError("CrazySim não instalado: use o botão 'Instalar CrazySim' (ou instalar()).")
        (SAIDA / "crazysim").mkdir(parents=True, exist_ok=True)
        self.saida = open(SAIDA / "crazysim" / "sitl.log", "w")
        # o script chama 'python3': o do .venv, que tem o mujoco
        env = dict(os.environ, PATH=f"{Path(sys.executable).parent}{os.pathsep}{os.environ['PATH']}")
        cmd = ["bash", str(LANCADOR), "-m", MODELO_CF, *OPCOES, *opcoes]
        log("$ " + " ".join(cmd[1:]))
        self.proc = subprocess.Popen(cmd, cwd=FW, env=env, stdout=self.saida, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        atexit.register(self.fechar)

    def fechar(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGTERM)          # o trap do script derruba o cf2
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
        self.saida.close()


class Ligacao:
    """O drone i do simulador via cflib: estado estimado (Kalman) e envio de setpoints."""

    def __init__(self, i=0, log=print):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.log import LogConfig
        cflib.crtp.init_drivers()
        self.uri = f"udp://127.0.0.1:{URI_BASE + i}"
        (SAIDA / "cflib_cache").mkdir(parents=True, exist_ok=True)
        log(f"Conectando a {self.uri} ...")
        cf = None
        for tentativa in range(5):          # logo depois de ligar, o firmware às vezes não responde: tenta de novo
            cf = Crazyflie(rw_cache=str(SAIDA / "cflib_cache"))
            pronto = threading.Event()
            cf.connected.add_callback(lambda _u: pronto.set())
            cf.open_link(self.uri)
            if pronto.wait(10):
                break
            log(f"   {self.uri}: sem resposta (tentativa {tentativa + 1} de 5)")
            cf.close_link(); cf = None
        if cf is None:
            raise RuntimeError(f"{self.uri}: o firmware não respondeu ao cflib.")
        self.cf = cf
        cf.param.set_value("stabilizer.estimator", "2")      # Kalman
        cf.param.set_value("stabilizer.controller", "1")     # PID do firmware
        cf.param.set_value("commander.enHighLevel", "1")
        self.estado, self.chegou, self.logs = {}, threading.Event(), []
        for nome, vs in [("pos_vel", ["stateEstimate." + c for c in ("x", "y", "z", "vx", "vy", "vz")]),
                         ("atitude", ["stateEstimate." + c for c in ("roll", "pitch", "yaw")])]:
            lc = LogConfig(name=nome, period_in_ms=10)
            for v in vs:
                lc.add_variable(v, "float")
            cf.log.add_config(lc)
            lc.data_received_cb.add_callback(lambda _ts, dados, _l: (self.estado.update(dados), self.chegou.set()))
            lc.start(); self.logs.append(lc)
        if not self.chegou.wait(10):
            self.fechar()
            raise RuntimeError(f"{self.uri}: sem telemetria em 10 s.")

    def medir(self):
        e = self.estado
        pos = np.array([e["stateEstimate.x"], e["stateEstimate.y"], e["stateEstimate.z"]])
        vel = np.array([e["stateEstimate.vx"], e["stateEstimate.vy"], e["stateEstimate.vz"]])
        return pos, vel, atitude_do_firmware(e["stateEstimate.roll"], e["stateEstimate.pitch"], e["stateEstimate.yaw"])

    def fechar(self):
        for lc in self.logs:
            lc.stop()
        self.cf.close_link()


def voar(nome, log=print, cancelar=None):
    """Sobe o CrazySim puro, decola com o high-level commander, manda a trajetória a 50 Hz como pontos
    de posição ao controlador do firmware, pousa e fecha o simulador. Devolve o registro: tempo,
    posição estimada (Kalman) e referência."""
    cfg = TESTES[nome]
    dt = 1 / F_CTRL
    t, p = trajetoria(cfg["traj"], dt, cfg.get("dur", 6.0))
    sim = CrazySim(cfg.get("opcoes", ()), log)
    try:
        reg = _voar(sim, t, p, dt, log, cancelar)
    finally:
        sim.fechar()

    reg = np.array(reg)
    cab = ["t", "x", "y", "z", "vx", "vy", "vz", "phi", "theta", "psi", "x_ref", "y_ref", "z_ref"]
    arquivo = SAIDA / "crazysim" / f"{nome}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with open(arquivo, "w", newline="") as f:
        csv.writer(f).writerows([cab, *reg])
    log(f"Registro do voo: {arquivo}")
    X = np.zeros((len(reg), 12)); X[:, 0:9] = reg[:, 1:10]
    x_ref = np.zeros((len(reg), 12)); x_ref[:, 0:3] = reg[:, 10:13]
    return dict(nome=nome, t=reg[:, 0], X=X, est=reg[:, 1:4], ref=reg[:, 10:13], x_ref=x_ref)


def _voar(sim, t, p, dt, log, cancelar):
    lig = Ligacao(0, log)
    cf, medir = lig.cf, lig.medir
    hl = cf.high_level_commander
    reg = []
    try:
        time.sleep(1.0)
        cf.supervisor.send_arming_request(True)
        time.sleep(1.0)
        log(f"Decolando para {ALTURA} m (high-level commander) ...")
        hl.takeoff(ALTURA, 4.0)
        time.sleep(6.0)
        origem = medir()[0] - [0.0, 0.0, ALTURA]          # a trajetória é relativa a este ponto
        log(f"Em hover. Seguindo a trajetória (pontos de posição a {F_CTRL:.0f} Hz, PID do firmware) ...")
        inicio = time.time()
        for k in range(len(t)):
            if cancelar is not None and cancelar.is_set():
                log("   Interrompido."); break
            if sim.proc.poll() is not None:
                raise RuntimeError("O CrazySim fechou no meio do voo (veja out/crazysim/sitl.log).")
            pos, vel, atitude = medir()
            cf.commander.send_position_setpoint(*(origem + p[k]), 0.0)
            reg.append([t[k], *(pos - origem), *vel, *atitude, *p[k]])
            time.sleep(max(0.0, inicio + (k + 1) * dt - time.time()))
    finally:
        log("Pousando (high-level commander) ...")
        cf.commander.send_notify_setpoint_stop()
        hl.land(0.0, 3.0)
        time.sleep(3.5)
        hl.stop()
        lig.fechar()
    return reg


def metricas(v):
    """Erro da posição estimada (Kalman) em relação à referência, como no voo real."""
    e = np.linalg.norm(v["est"] - v["ref"], axis=1)
    return dict(rms=np.sqrt(np.mean(e**2)) * 100, max=e.max() * 100, regime=np.mean(e[v["t"] > v["t"][-1] - 2]) * 100)


def resumo(v):
    m = metricas(v)
    return f"   {TESTES[v['nome']]['titulo']}: erro RMS {m['rms']:.1f} cm | máximo {m['max']:.1f} cm | regime {m['regime']:.1f} cm"


def figura_perturbacoes(fig, voos):
    """Desvio estimado no eixo perturbado (uma linha por teste)."""
    ax = fig.subplots(len(voos), 1, squeeze=False)[:, 0]
    for a, v in zip(ax, voos):
        cfg = TESTES[v["nome"]]
        eixo = cfg.get("eixo", 0); n = "xyz"[eixo]
        a.plot(v["t"], (v["est"][:, eixo] - v["ref"][:, eixo]) * 100, color="#2a78d6", lw=1.6,
               label=f"{n} estimado (Kalman) − referência")
        a.set_ylabel("desvio [cm]"); a.set_title(cfg["titulo"], fontsize=11, loc="left")
        a.grid(alpha=0.3); a.legend(fontsize=8, loc="upper right")
    ax[-1].set_xlabel("t [s]")
    fig.suptitle("Controlador do firmware sob perturbações no CrazySim (opções do sitl_singleagent.sh)")
