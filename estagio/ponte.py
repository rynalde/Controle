"""Ponte entre o painel (estagio/painel, Rust) e os Crazyflies: um processo sem janela, dono de até 3 drones.

    uv run python -m estagio ponte [--sim]

Conversa por linhas JSON, como em estagio/painel/PROTOCOLO.md: comandos no stdin, eventos no stdout. O stdout
é só do protocolo; tudo o mais (cflib, print, o firmware do CrazySim) vai para o stderr.

Nada de voo novo aqui: o pré-voo é o de checagens.py, o voo é voo.hover (com o envelope), o mapa é o de mapa.py.
Cada drone tem no máximo uma tarefa em segundo plano por vez (conexão, pré-voo, hélices, voo...); um comando para
um drone ocupado é recusado com um aviso, menos pousar e cortar, que valem sempre. Se o stdin fecha (o painel
caiu), em "sair" ou num SIGTERM, quem voa pousa, os drones e o simulador fecham e sai {"ev": "fim"}.
"""
import json
import math
import os
import signal
import sys
import threading
import time
import traceback

import numpy as np

from . import checagens, config, mapa, voo
from .config import C

TELEMETRIA_HZ = 20
ESPERA_POUSO = 15.0           # s esperando os voos terminarem ao sair


class Saida:
    """O stdout do protocolo: uma linha JSON por evento, de um lugar só, sob uma trava."""

    def __init__(self, fd):
        self._arquivo = os.fdopen(fd, "w", buffering=1, encoding="utf8")
        self._trava = threading.Lock()
        self.fechada = False

    def __call__(self, evento):
        linha = json.dumps(evento, ensure_ascii=False, allow_nan=False)
        with self._trava:
            if self.fechada:
                return
            try:
                self._arquivo.write(linha + "\n")
            except (BrokenPipeError, OSError, ValueError):
                self.fechada = True             # o painel fechou o pipe; o stdin também vai fechar


def _num(v):
    """float JSON (NaN e infinito viram null)."""
    if v is None:
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def _lista(v):
    return [_num(x) for x in v]


def nivel_de(texto):
    """O nível de uma linha de log das funções do estagio (que escrevem para o terminal)."""
    t = texto.strip()
    if t.startswith("!!!") or any(m in t for m in ("REPROV", "NÃO", "FALHOU", "PROBLEMA", "↳")):
        return "erro"
    if ">>> interrompido" in t or "CONEXÃO PERDIDA" in t:
        return "aviso"
    return "info"


class Vaga:
    """Um drone da configuração e o que a ponte faz com ele."""

    def __init__(self, nome, uri):
        self.nome, self.uri = nome, uri
        self.drone = None             # Drone conectado, ou None
        self.tarefa = None            # nome da tarefa em segundo plano
        self.thread = None
        self.pedidos = None           # [n] do voo.hover enquanto voa (1 pousa, 2 corta)
        self.alvo = None              # [x, y, z] do voo.hover enquanto voa
        self.origem = None            # (x, y) da decolagem do voo atual
        self.perda_avisada = False

    @property
    def conectado(self):
        return self.drone is not None and not self.drone.conexao_perdida

    @property
    def ocupado(self):
        return self.thread is not None and self.thread.is_alive()

    @property
    def voando(self):
        return self.pedidos is not None


class Ponte:
    def __init__(self, saida, sim, ideal=False):
        self.saida, self.sim, self.simulador, self.ideal = saida, sim, None, ideal
        self.formacao = None                      # {"vagas", "progresso", "pedidos"} enquanto a formação voa
        self.inicio = time.time()
        self.encerrar = threading.Event()
        self.sinal = None                         # SIGTERM/SIGINT recebido
        self._parar_telemetria, self._thread_telemetria = threading.Event(), None
        self._trava = threading.Lock()            # tarefas: quem começa o quê
        self._trava_conexao = threading.Lock()    # uma conexão de cada vez (cflib, um rádio)
        if sim:
            from simulador.crazysim import URI_BASE
            self.vagas = {f"cf{i + 1}": Vaga(f"cf{i + 1}", f"udp://127.0.0.1:{URI_BASE + i}") for i in range(3)}
        else:
            self.vagas = {n: Vaga(n, u) for n, u in config.DRONES.items()}

    # ------------------------------------------------------------------ enlace (só drones reais)
    def enlaces(self, anunciar=True):
        """Cada drone desconectado vai pelo cabo USB se for ele que está no cabo, senão pelo Crazyradio
        (estagio.enlace). Chamar com _trava_conexao: a leitura do cabo abre uma conexão curta."""
        if self.sim:
            return
        from . import enlace
        no_cabo = next((v.nome for v in self.vagas.values() if v.conectado and v.uri == enlace.USB), None)
        uris = enlace.escolher(config.DRONES, no_cabo, log=lambda t: self.log(t, nivel="aviso"))
        for v in self.vagas.values():
            if v.conectado or uris[v.nome] == v.uri:
                continue
            v.uri = uris[v.nome]
            if anunciar:
                self.saida({"ev": "enlace", "drone": v.nome, "uri": v.uri})
                self.log("pelo cabo USB" if v.uri == enlace.USB else "pelo Crazyradio (saiu do cabo)", v.nome)

    def _sem_enlace(self, v):
        """Mensagem se o drone vai pelo rádio e não há Crazyradio; None se pode tentar."""
        from . import enlace
        if self.sim or v.uri == enlace.USB or enlace.radio_presente():
            return None
        return "sem Crazyradio e o drone não está no cabo USB: conecte um dos dois"

    # ------------------------------------------------------------------ eventos
    def log(self, texto, drone=None, nivel=None):
        for linha in str(texto).splitlines():
            if linha.strip():
                self.saida({"ev": "log", "drone": drone, "nivel": nivel or nivel_de(linha), "texto": linha.rstrip()})

    def log_de(self, nome):
        """O log= das funções do estagio, marcado com o drone."""
        return lambda texto="": self.log(texto, nome)

    def pronto(self):
        from .formacao import TRAJETORIAS
        self.saida({"ev": "pronto", "modo": "sim" if self.sim else "real", "trajetorias": TRAJETORIAS,
                    "drones": [{"nome": v.nome, "uri": v.uri} for v in self.vagas.values()],
                    "limites": {"altura": C.voo.altura, "altura_min": voo.ALTURA_MIN, "altura_max": voo.ALTURA_MAX,
                                "desvio_max": voo.DESVIO_ALVO_MAX, "bateria_min": C.pre_voo.bateria_min,
                                "bateria_critica": C.envelope.bateria_critica}})

    def estacoes(self):
        if not config.MAPA_SALA.exists():
            self.log(f"não há mapa da sala ({config.MAPA_SALA}): rode 'python -m estagio geometria'", nivel="aviso")
            geos = {}
        else:
            geos, _ = mapa.ler_arquivo()
        self.saida({"ev": "estacoes", "estacoes": [
            {"id": int(bs), "origem": _lista(g.origin), "rot": [_lista(linha) for linha in g.rotation_matrix]}
            for bs, g in sorted(geos.items())]})

    def estado_de(self, v):
        e = {"nome": v.nome, "conectado": v.conectado, "tarefa": v.tarefa if v.ocupado else None,
             "voando": v.voando, "alvo": _lista(v.alvo) if v.voando and v.alvo and len(v.alvo) == 3 else None}
        f = self.formacao
        if f is not None and v in f["vagas"]:              # na formação, o alvo é o vértice da trajetória
            alvos = f["progresso"].get("alvos")
            e["alvo"] = _lista(alvos[f["vagas"].index(v)]) if alvos else None
        campos = ["pos", "vel", "att", "vbat", "pm", "estacoes", "taxas", "lh_status", "supervisor", "empuxo",
                  "motores", "radio_ok"]
        d = v.drone
        if not v.conectado:
            return {**e, **dict.fromkeys(campos)}
        try:
            return {**e, "pos": _lista(d.posicao), "vel": _lista(d.velocidade), "att": _lista(d.atitude),
                    "vbat": _num(d.bateria), "pm": int(d.dados["pm.state"]), "estacoes": d.estacoes_mascara,
                    "taxas": _lista(d.taxas_estacoes), "lh_status": d.lighthouse_status,
                    "supervisor": d.supervisor_info, "empuxo": _num(d.empuxo), "motores": _lista(d.motores_pwm),
                    "radio_ok": not d.radio_mudo}
        except (KeyError, TypeError, ValueError):      # registros ainda chegando
            return {**e, **dict.fromkeys(campos)}

    def telemetria(self):
        periodo = 1.0 / TELEMETRIA_HZ
        proximo = time.time()
        atraso_avisado, n = 0.0, 0
        while not self._parar_telemetria.is_set():
            n += 1
            sim = getattr(self, "simulador", None)
            if sim is not None and n % TELEMETRIA_HZ == 0:  # 1 vez/s: a física do CrazySim ficou atrás do tempo real?
                atraso = sim.atraso_max
                if atraso > 0.05 and atraso > 2 * atraso_avisado:
                    atraso_avisado = atraso
                    self.log(f"a física do CrazySim atrasou {atraso * 1000:.0f} ms do tempo real: o firmware perde o "
                             "controle e o envelope pode parar o voo; o voo simulado não vale", nivel="aviso")
            for v in self.vagas.values():
                if v.drone is not None and v.drone.conexao_perdida and not v.perda_avisada:
                    v.perda_avisada = True
                    self.log("CONEXÃO PERDIDA: 'conectar' para reconectar", v.nome, "erro")
            self.saida({"ev": "estado", "t": round(time.time() - self.inicio, 3),
                        "drones": [self.estado_de(v) for v in self.vagas.values()],
                        "formacao": self.estado_formacao()})
            proximo += periodo
            espera = proximo - time.time()
            if espera < -periodo:                         # atrasou muito: não tenta recuperar
                proximo, espera = time.time(), 0.0
            self._parar_telemetria.wait(max(espera, 0.0))

    # ------------------------------------------------------------------ tarefas
    def tarefa(self, v, nome, funcao):
        """Roda funcao() numa thread, uma por drone. False se o drone já está ocupado (e avisa)."""
        with self._trava:
            if self.encerrar.is_set():
                self.log(f"{nome}: a ponte está encerrando", v.nome, "aviso")
                return False
            if v.ocupado:
                self.log(f"{nome} recusado: ocupado com {v.tarefa}", v.nome, "aviso")
                return False

            def rodar():
                try:
                    funcao()
                except SystemExit as e:
                    self.log(str(e), v.nome, "erro")
                except Exception as e:
                    traceback.print_exc()
                    self.log(f"erro em {nome}: {e}", v.nome, "erro")
                finally:
                    v.pedidos = v.alvo = None
            v.tarefa = nome
            v.thread = threading.Thread(target=rodar, name=f"{v.nome}-{nome}", daemon=True)
            v.thread.start()
            return True

    def _conectar(self, v):
        from .drone import Drone
        with self._trava_conexao:
            if v.drone is not None:                        # reconexão: fecha a ligação antiga
                antigo, v.drone = v.drone, None
                try:
                    antigo.fechar()
                except Exception:
                    pass
            self.enlaces()
            if (falta := self._sem_enlace(v)) is not None:
                self.log(falta, v.nome, "erro")
                return
            d = Drone(v.uri, log=self.log_de(v.nome))
            d.sim = self.simulador
        v.drone, v.perda_avisada = d, False
        self.log("conectado", v.nome)
        problemas = mapa.diferencas(d)
        if problemas and self.sim and config.MAPA_SALA.exists():
            self.log("o mapa do drone simulado não é o da sala: gravando o mapa da sala", v.nome)
            mapa.copiar_mapa_da_sala(d, log=self.log_de(v.nome))
            problemas = mapa.diferencas(d)
        for p in problemas:
            self.log(f"mapa: {p}", v.nome, "aviso")

    def _baterias(self):
        from .ver import ler_bateria
        with self._trava_conexao:
            self.enlaces()
        for v in self.vagas.values():
            if self.encerrar.is_set():
                return
            if not v.conectado and (falta := self._sem_enlace(v)) is not None:
                self.log(f"bateria: {falta}", v.nome, "aviso")
                vbat = None
            elif v.conectado:
                vbat = _num(v.drone.dados.get("pm.vbat"))
            else:
                with self._trava:
                    if v.ocupado:
                        self.log("bateria: ocupado, não lida", v.nome, "aviso")
                        continue
                    v.tarefa, v.thread = "bateria", threading.current_thread()
                try:
                    with self._trava_conexao:
                        vbat = _num(ler_bateria(v.uri))
                finally:
                    v.thread = None
                if vbat is None:
                    self.log("bateria: não respondeu", v.nome, "aviso")
            self.saida({"ev": "bateria", "drone": v.nome, "vbat": vbat})

    # ------------------------------------------------------------------ comandos
    def comando(self, c):
        cmd = c.get("cmd")
        if cmd == "sair":
            self.encerrar.set()
            return
        if cmd == "baterias":
            threading.Thread(target=self._baterias, name="baterias", daemon=True).start()
            return
        if cmd == "formacao":
            return self.voar_formacao(c)
        if cmd in ("pousar_todos", "cortar_todos"):
            for v in self.vagas.values():
                if cmd == "pousar_todos" and v.voando:
                    self.pousar(v)
                elif cmd == "cortar_todos" and (v.voando or v.conectado):
                    self.cortar(v)
            return
        v = self.vagas.get(c.get("drone"))
        if v is None:
            self.log(f"comando {cmd!r} para drone desconhecido {c.get('drone')!r}", nivel="aviso")
            return
        if cmd == "pousar":
            return self.pousar(v)
        if cmd == "cortar":
            return self.cortar(v)
        if cmd == "mover":
            if self.formacao is not None and v in self.formacao["vagas"]:
                self.log("mover: em formação, o alvo é o da trajetória", v.nome, "aviso")
                return
            return self.mover(v, c)
        if cmd == "conectar":
            if v.conectado:
                self.log("já conectado", v.nome)
                return
            self.tarefa(v, "conexão", lambda: self._conectar(v))
            return
        if cmd == "desconectar":
            return self.desconectar(v)
        if cmd not in ("prevoo", "helices", "decolar"):
            self.log(f"comando desconhecido: {cmd!r}", v.nome, "aviso")
            return
        if not v.conectado:
            self.log(f"{cmd}: não conectado", v.nome, "aviso")
            return
        kw = dict(exigir_conferencia=not c.get("sem_conferencia", False), exigir_carga=not c.get("sem_bateria", False))
        log = self.log_de(v.nome)
        if cmd == "prevoo":
            def prevoo():
                problemas = checagens.pre_voo(v.drone, testar_helices=False, log=log, **kw)
                if problemas:
                    self.log("NÃO voe até resolver os problemas acima.", v.nome, "erro")
                else:
                    self.log("Tudo certo para voar.", v.nome)
            self.tarefa(v, "pré-voo", prevoo)
        elif cmd == "helices":
            def helices():
                log("girando os motores um a um (mãos longe) ...")
                detalhe, problemas = checagens.helices(v.drone)
                self.log(f"hélices: {detalhe or 'não se aplica'}", v.nome, "erro" if problemas else "info")
                for p in problemas:
                    self.log(f"   ↳ {p}", v.nome, "erro")
            self.tarefa(v, "hélices", helices)
        else:
            altura = float(c.get("altura", C.voo.altura))

            def voar():
                v.pedidos, v.alvo, v.origem = [0], [], None
                voo.hover(v.drone, altura, None, testar_helices=bool(c.get("testar_helices", False)), log=log,
                          pedidos=v.pedidos, alvo=v.alvo, **kw)
            self.tarefa(v, "voo", voar)

    def pousar(self, v):
        if not v.voando:
            self.log("pousar: não está voando", v.nome)
            return
        v.pedidos[0] = max(v.pedidos[0], 1)
        self.log("POUSAR pedido", v.nome)

    def cortar(self, v):
        pedidos = v.pedidos
        if self.formacao is not None and v in self.formacao["vagas"] and pedidos is not None:
            pedidos[0] = max(pedidos[0], 1)               # formação: corta este, os outros pousam
        elif pedidos is not None:
            pedidos[0] = 2
        if v.drone is None:
            self.log("cortar: não conectado", v.nome, "aviso")
            return
        try:
            v.drone.parada_de_emergencia()
        except Exception as e:
            self.log(f"cortar: {e}", v.nome, "erro")

    # ------------------------------------------------------------------ formação
    def estado_formacao(self):
        f = self.formacao
        if f is None:
            return None
        p = f["progresso"]
        if p.get("caminho") and not f.get("caminho_enviado"):     # uma vez por voo: o caminho todo do centroide
            f["caminho_enviado"] = True
            self.saida({"ev": "referencia", "caminho": [_lista(q) for q in p["caminho"]]})
        return {"trajetoria": p.get("trajetoria"), "integral": f["integral"], "fase": p.get("fase"),
                "drones": [v.nome for v in f["vagas"]], "t": _num(p.get("t")), "duracao": _num(p.get("duracao")),
                "ref": _lista(p["ref"]) if p.get("ref") else None,
                "erros": _lista(p["erros"]) if p.get("erros") else None}

    def voar_formacao(self, c):
        """Os drones conectados (2 ou 3, na ordem da configuração) voam a formação de estagio.formacao.voar: um
        pedido de pouso de qualquer um pousa todos; cortar um corta só ele e pousa os outros."""
        from . import formacao
        nome = c.get("trajetoria", "circulo")
        if nome not in formacao.TRAJETORIAS:
            self.log(f"formação: trajetória desconhecida {nome!r} ({', '.join(formacao.TRAJETORIAS)})", nivel="aviso")
            return
        integral = bool(c.get("integral", True))
        kw = dict(exigir_conferencia=not c.get("sem_conferencia", False), exigir_carga=not c.get("sem_bateria", False))
        with self._trava:
            if self.formacao is not None:
                self.log("formação: já voando", nivel="aviso")
                return
            vagas = [v for v in self.vagas.values() if v.conectado]
            ocupadas = [v.nome for v in vagas if v.ocupado]
            if ocupadas or len(vagas) not in (2, 3):
                self.log("formação: precisa de 2 ou 3 drones conectados e livres"
                         + (f" (ocupados: {', '.join(ocupadas)})" if ocupadas else f" ({len(vagas)} conectados)"),
                         nivel="aviso")
                return
            pedidos, progresso = [0], {"trajetoria": nome, "fase": "pré-voo"}
            self.formacao = {"vagas": vagas, "progresso": progresso, "pedidos": pedidos, "integral": integral}
            for v in vagas:
                v.pedidos, v.alvo, v.origem = pedidos, None, None

            def rodar():
                drones = [v.drone for v in vagas]
                registro = None
                try:
                    registro, D = formacao.voar(drones, nome, integral, log=self.log, pedidos=pedidos,
                                                progresso=progresso, **kw)
                except SystemExit as e:
                    self.log(str(e), nivel="erro")
                except Exception as e:
                    traceback.print_exc()
                    self.log(f"erro na formação: {e}", nivel="erro")
                finally:
                    for v in vagas:
                        v.pedidos = v.alvo = None
                    self.formacao = None
                if registro:
                    self._resultado_formacao(registro, D, nome, integral, [v.nome for v in vagas])

            t = threading.Thread(target=rodar, name="formacao", daemon=True)
            for v in vagas:
                v.tarefa, v.thread = "formação", t
            t.start()
        self.log(f"formação '{nome}' de {len(vagas)} drones ({'LQI' if integral else 'LQR'}): "
                 + ", ".join(v.nome for v in vagas))

    def _resultado_formacao(self, registro, D, nome, integral, nomes):
        from . import formacao
        arquivo = formacao.salvar(registro, len(D), nome, integral, log=self.log)
        m = formacao.metricas(registro, D)
        self.log(formacao.resumo(m))
        atraso = self.simulador.atraso_max if self.simulador is not None else None
        if atraso is not None and atraso >= 0.05:
            self.log(f"a física do CrazySim atrasou até {atraso * 1000:.0f} ms: o voo simulado não vale", nivel="aviso")
        self.saida({"ev": "formacao", "trajetoria": nome, "integral": integral, "drones": nomes,
                    "rms": _lista(m["rms"]), "formacao_rms": _num(m["formacao_rms"]),
                    "formacao_max": _num(m["formacao_max"]), "distancia_min": _num(m["distancia_min"]),
                    "amostras": len(registro), "atraso_ms": _num(atraso * 1000) if atraso is not None else None,
                    "arquivo": str(arquivo)})

    def mover(self, v, c):
        alvo = v.alvo
        if not v.voando or not alvo or len(alvo) != 3:
            self.log("mover: não está pairando", v.nome, "aviso")
            return
        if v.origem is None:
            v.origem = list(alvo[:2])         # o primeiro alvo do hover é o ponto de decolagem; só o mover o troca
        try:
            passo = np.array([float(c.get(k, 0.0)) for k in ("dx", "dy", "dz")])
        except (TypeError, ValueError):
            self.log("mover: dx, dy, dz têm de ser números", v.nome, "aviso")
            return
        novo, limitou = voo.limitar_alvo(np.array(alvo) + passo, v.origem)
        alvo[:] = [float(x) for x in novo]
        if limitou:
            self.log(f"mover: alvo limitado ao envelope ({voo.DESVIO_ALVO_MAX:.2f} m da decolagem, altura "
                     f"{voo.ALTURA_MIN}–{voo.ALTURA_MAX:.1f} m): ({novo[0]:+.2f}, {novo[1]:+.2f}, {novo[2]:.2f})",
                     v.nome, "aviso")

    def desconectar(self, v):
        if v.drone is None:
            self.log("desconectar: não conectado", v.nome)
            return
        if v.ocupado:
            self.log(f"desconectar recusado: ocupado com {v.tarefa}", v.nome, "aviso")
            return

        def fechar():
            with self._trava_conexao:
                d, v.drone = v.drone, None
                d.fechar()
            self.log("desconectado", v.nome)
        self.tarefa(v, "desconexão", fechar)

    # ------------------------------------------------------------------ laço
    def ler_stdin(self):
        for linha in sys.stdin:
            linha = linha.strip()
            if not linha:
                continue
            try:
                c = json.loads(linha)
                if not isinstance(c, dict):
                    raise ValueError("não é um objeto")
            except ValueError as e:
                self.log(f"comando ilegível ({e}): {linha[:200]}", nivel="aviso")
                continue
            try:
                self.comando(c)
            except Exception as e:
                traceback.print_exc()
                self.log(f"erro no comando {c.get('cmd')!r}: {e}", c.get("drone"), "erro")
            if self.encerrar.is_set():
                return
        self.log("stdin fechado: encerrando", nivel="aviso")
        self.encerrar.set()

    def fechar(self):
        """Pousa quem voa, espera as tarefas (no máximo ESPERA_POUSO s) e fecha os drones."""
        voando = [v for v in self.vagas.values() if v.voando]
        for v in voando:
            self.pousar(v)
        fim = time.time() + ESPERA_POUSO
        for v in sorted(self.vagas.values(), key=lambda v: not v.voando):    # os voos primeiro
            if v.thread is not None and v.thread is not threading.current_thread():
                v.thread.join(timeout=max(0.0, fim - time.time()))
                if v.thread.is_alive():
                    self.log(f"{v.tarefa} não terminou em {ESPERA_POUSO:.0f} s", v.nome, "erro")
                    if v.voando:
                        self.cortar(v)
        self._parar_telemetria.set()
        if self._thread_telemetria is not None:
            self._thread_telemetria.join(timeout=2)
        self.saida({"ev": "estado", "t": round(time.time() - self.inicio, 3),        # o último, já em solo
                    "drones": [self.estado_de(v) for v in self.vagas.values()]})
        for v in self.vagas.values():
            if v.drone is not None:
                try:
                    v.drone.fechar()
                except Exception:
                    pass
                v.drone = None

    def rodar(self, crazysim=None):
        """crazysim: o gerenciador de contexto de estagio.__main__ (só com --sim)."""
        if not self.sim:
            from . import enlace
            with self._trava_conexao:
                self.enlaces(anunciar=False)               # o pronto já sai com o enlace de cada drone
            radio = enlace.radio_presente()
            cabo = [v.nome for v in self.vagas.values() if v.uri == enlace.USB]
            self.log("enlace: " + (f"{cabo[0]} pelo cabo USB; " if cabo else "nenhum drone no cabo USB; ")
                     + ("os outros pelo Crazyradio" if radio else "sem Crazyradio"),
                     nivel=None if radio or cabo else "aviso")
        self.pronto()
        self.estacoes()
        if self.sim:
            for v in self.vagas.values():                  # ocupados até o simulador subir
                v.tarefa, v.thread = "conexão", threading.current_thread()
        threading.Thread(target=self.ler_stdin, name="stdin", daemon=True).start()
        self._thread_telemetria = threading.Thread(target=self.telemetria, name="telemetria", daemon=True)
        self._thread_telemetria.start()
        if not self.sim:
            self._esperar()
            return self.fechar()
        from . import formacao
        spawn = [tuple(d[:2]) for d in formacao.deslocamentos(len(self.vagas))]
        self.log("iniciando o CrazySim com 3 drones ...")
        from types import SimpleNamespace
        from .__main__ import realismo
        vento, por_drone = realismo(SimpleNamespace(ideal=self.ideal, vento=None, turbulencia=None, n=len(spawn)))
        try:
            with crazysim(False, spawn, vento=vento, por_drone=por_drone) as (uris, self.simulador):
                self._liberar()
                for v, uri in zip(self.vagas.values(), uris):
                    assert v.uri == uri, (v.uri, uri)
                    self.tarefa(v, "conexão", lambda v=v: self._conectar(v))
                self._esperar()
                self.fechar()                              # os drones fecham antes do simulador
        finally:
            self._liberar()

    def _liberar(self):
        for v in self.vagas.values():
            if v.thread is threading.current_thread():
                v.thread = None

    def _esperar(self):
        while not self.encerrar.wait(0.2):
            pass
        if self.sinal:
            self.log(f"{self.sinal}: encerrando", nivel="aviso")
        threading.Thread(target=self._prazo_final, name="prazo", daemon=True).start()

    def _prazo_final(self):
        """O encerramento tem prazo: se um drone ou o simulador travar ao fechar (ex.: o CrazySim morreu antes), sai
        assim mesmo, em vez de ficar órfão segurando as portas do simulador."""
        time.sleep(ESPERA_POUSO + 15)
        try:
            print("ponte: o encerramento passou do prazo; saindo à força", file=sys.stderr, flush=True)
        except Exception:
            pass
        self.saida({"ev": "fim"})
        os._exit(1)


def _simulador_pronto():
    """Modo --sim: out/voo_sim/mapa_sala.yaml existe; se não, nasce da geometria verdadeira das estações simuladas."""
    from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
    from simulador.crazysim import instalado
    from simulador.lighthouse import SALA
    if not instalado():
        raise SystemExit("CrazySim não instalado: uv run python -c \"from simulador.crazysim import instalar; instalar()\"")
    config.usar_simulador()
    if not config.MAPA_SALA.exists():
        geos, _, _ = LighthouseConfigFileManager.read(str(SALA))
        config.MAPA_SALA.parent.mkdir(parents=True, exist_ok=True)
        LighthouseConfigFileManager.write(str(config.MAPA_SALA), geos, {})
        print(f"Mapa da sala do simulador criado de {SALA} (a geometria verdadeira das estações): {config.MAPA_SALA}",
              file=sys.stderr)


def main(sim=False, ideal=False):
    fd = os.dup(1)                      # o stdout do protocolo
    os.dup2(2, 1)                       # o resto (cflib, print, firmware do CrazySim) vai para o stderr
    sys.stdout = os.fdopen(1, "w", buffering=1, encoding="utf8", closefd=False)
    saida = Saida(fd)
    ponte = None
    try:
        if sim:
            _simulador_pronto()
        ponte = Ponte(saida, sim, ideal)
        def ao_sinal(numero, _quadro):              # sem log aqui: a trava da saída pode estar com esta thread
            ponte.sinal = signal.Signals(numero).name
            ponte.encerrar.set()
        for s in (signal.SIGTERM, signal.SIGINT):
            signal.signal(s, ao_sinal)
        from .__main__ import crazysim
        ponte.rodar(crazysim)
    except (SystemExit, Exception) as e:
        traceback.print_exc()
        saida({"ev": "log", "drone": None, "nivel": "erro", "texto": f"ponte: {e}"})
        if ponte is not None:
            ponte.encerrar.set()
            try:
                ponte.fechar()
            except Exception:
                traceback.print_exc()
    finally:
        saida({"ev": "fim"})
