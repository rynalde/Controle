"""Ponte entre o painel (flight/panel, Rust) e os Crazyflies: um processo sem janela, dono de até 3 drones.

    uv run python -m flight ponte [--sim]

Conversa por linhas JSON, como em flight/panel/PROTOCOLO.md: comandos no stdin, eventos no stdout. O stdout
é só do protocolo; tudo o mais (cflib, print, o firmware do CrazySim) vai para o stderr.

Nada de voo novo aqui: o pré-voo é o de checagens.py, o voo é voo.hover (com o envelope), o mapa é o de mapa.py.
Cada drone tem no máximo uma tarefa em segundo plano por vez (conexão, pré-voo, hélices, voo...); um comando para
um drone ocupado é recusado com um aviso, menos pousar e cortar, que valem sempre. Se o stdin fecha (o painel
caiu), em "sair" ou num SIGTERM, quem voa pousa, os drones e o simulador fecham e sai {"ev": "fim"}.
"""
import json
import math
import os
import re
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


def _sanitizar_json(valor):
    """Converte NaN/Inf para None e tipos NumPy para nativos antes de json.dumps(allow_nan=False)."""
    if valor is None or isinstance(valor, (bool, int, str)):
        return valor
    if isinstance(valor, float):
        return valor if math.isfinite(valor) else None
    if isinstance(valor, np.bool_):
        return bool(valor)
    if isinstance(valor, np.integer):
        return int(valor)
    if isinstance(valor, np.floating):
        v = float(valor)
        return v if math.isfinite(v) else None
    if isinstance(valor, np.ndarray):
        return [_sanitizar_json(x) for x in valor.tolist()]
    if isinstance(valor, dict):
        return {str(k): _sanitizar_json(v) for k, v in valor.items()}
    if isinstance(valor, (list, tuple)):
        return [_sanitizar_json(x) for x in valor]
    return valor


class Saida:
    """O stdout do protocolo: uma linha JSON por evento, de um lugar só, sob uma trava."""

    def __init__(self, fd):
        self._arquivo = os.fdopen(fd, "w", buffering=1, encoding="utf8")
        self._trava = threading.Lock()
        self.fechada = False
        self._registro = None         # cópia dos eventos (menos o estado de 20 Hz) num arquivo, para ler depois
        self.caminho_registro = None

    def registrar_em(self, caminho):
        caminho.parent.mkdir(parents=True, exist_ok=True)
        self._registro = open(caminho, "a", buffering=1, encoding="utf8")
        self.caminho_registro = caminho

    def anotar(self, texto):
        """Uma linha só no arquivo da sessão (não vai ao painel)."""
        with self._trava:
            if self._registro is not None:
                try:
                    self._registro.write(time.strftime("%H:%M:%S ") + texto + "\n")
                except (OSError, ValueError):
                    self._registro = None

    def __call__(self, evento):
        linha = json.dumps(_sanitizar_json(evento), ensure_ascii=False, allow_nan=False)
        with self._trava:
            if self.fechada:
                return
            if self._registro is not None and evento.get("ev") not in ("estado", "previaformacao"):
                try:
                    self._registro.write(time.strftime("%H:%M:%S ") + linha + "\n")
                except (OSError, ValueError):
                    self._registro = None
            try:
                self._arquivo.write(linha + "\n")
            except (BrokenPipeError, OSError, ValueError):
                self.fechada = True             # o painel fechou o pipe; o stdin também vai fechar


ATRASO_MAX_MS = 50.0      # registro mais velho que isto (acima do caminho livre) é fila no enlace
REGISTROS_MIN = 0.9       # fração mínima dos pacotes de registro esperados
LATENCIA_MAX_MS = 50.0    # ping p95 (ida e volta, medido pelo cflib)
RITMO_MIN = 0.97          # relógio dos registros por segundo do PC (1,00 com o enlace em dia)


def _resumo_enlace(e):
    def f(v, fmt):
        return "?" if v is None else format(v, fmt)
    registros = None if e["registros"] is None else e["registros"] * 100
    texto = (f"ping {f(e['latencia_ms'], '.0f')} ms, atraso {f(e['atraso_ms'], '.0f')} ms, "
             f"registros {f(registros, '.0f')}%, ritmo {f(e['ritmo'], '.3f')}")
    if e["congestao"] is not None:                     # só no rádio
        texto += f", congestão {e['congestao'] * 100:.0f}%, qualidade {f(e['qualidade'], '.0f')}%"
    return texto


_BOTOES = {"geometria": "Geometria", "conferir": "Conferir com trena"}


def no_painel(texto):
    """As dicas da linha de comando (rode 'python -m flight conferir') viram o botão do painel que faz o mesmo."""
    texto = re.sub(r"rode '(?:python -m flight )?(geometria|conferir)'",
                   lambda m: f"use “{_BOTOES[m.group(1)]}” em Mapa da sala", texto)
    return re.sub(r"'python -m flight (geometria|conferir)'",
                  lambda m: f"“{_BOTOES[m.group(1)]}” em Mapa da sala", texto)


def _num(v):
    """float JSON (NaN e infinito viram null)."""
    if v is None:
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def _lista(v):
    return [_num(x) for x in v]


def _vetor(v, tamanho=None):
    """Vetor fixo de floats finitos ([f64; N] no Rust); devolve None se houver NaN/Inf ou tamanho errado."""
    if v is None:
        return None
    res = [_num(x) for x in v]
    if tamanho is not None and len(res) != tamanho:
        return None
    return None if any(x is None for x in res) else res


def nivel_de(texto):
    """O nível de uma linha de log das funções do pacote flight (que escrevem para o terminal)."""
    t = texto.strip()
    if t.startswith("!!!") or any(m in t for m in ("REPROV", "NÃO", "FALHOU", "PROBLEMA", "↳")):
        return "erro"
    if t.startswith("aviso:") or ">>> interrompido" in t or "CONEXÃO PERDIDA" in t:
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
        self.ultimo_diagnostico = None
        self.enlace_avisado = 0.0     # instante do último aviso de enlace carregado
        self.enlace_problemas = set()  # os tipos de problema do enlace no último aviso
        self.serial = None            # serial USB do drone, quando ele vai pelo cabo
        self.mapa = None              # problemas do mapa do drone frente ao mapa_sala.yaml ([] = igual)
        self.pergunta = None          # {"id", "texto", "opcoes", "numero"}: o passo da geometria/conferência
        self.resposta = None
        self.respondida = threading.Event()
        self.cancelado = False        # o painel pediu para cancelar o procedimento do mapa
        self.n_pergunta = 0
        self.religar = False          # a ligação pelo cabo caiu com o cabo: reconecta quando ele voltar

    @property
    def conectado(self):
        return self.drone is not None and not self.drone.conexao_perdida

    @property
    def ocupado(self):
        return self.thread is not None and self.thread.is_alive()

    @property
    def voando(self):
        return self.pedidos is not None


class _SimDoDrone:
    """O CrazySim visto por um drone: mapa.py chama drone.sim.colocar(x, y, ψ) sem dizer qual drone (no CrazySim
    de um drone só é o 0); aqui vai o índice dele. O resto passa direto."""

    def __init__(self, sim, i):
        self._sim, self._i = sim, i

    def colocar(self, x, y, yaw=0.0):
        self._sim.colocar(x, y, yaw, i=self._i)

    def __getattr__(self, nome):
        return getattr(self._sim, nome)


def pergunta_do_terminal(texto):
    """O que mapa.py perguntaria no terminal (input) → (texto, opções, numero) para o painel mostrar como passo."""
    t = " ".join(texto.split())
    numero = "Altura de uma caixa" in t
    if numero:
        return "Altura de uma caixa em cm, para conferir o z (opcional)", [{"valor": "", "rotulo": "Pular"}], True
    if "[s/N]" in t:
        opcoes = [{"valor": "s", "rotulo": "Gravar", "primario": True}, {"valor": "n", "rotulo": "Não gravar"}]
    elif "'f' termina" in t:
        opcoes = [{"valor": "", "rotulo": "Medir", "primario": True}, {"valor": "f", "rotulo": "Terminar"}]
    else:
        opcoes = [{"valor": "", "rotulo": "Medir", "primario": True}]
    t = re.sub(r"\s*\[s/N\]", "", t)
    t = re.sub(r"[:.]?\s*(Tire a mão e )?Enter.*$", "", t).strip()
    if re.fullmatch(r"ponto \d+ no chão", t):
        t = f"[3/4] Plano do chão, {t}: fora do eixo X (ex.: em +y e em −y, longe da origem)"
    elif re.fullmatch(r"ponto \d+ no espaço", t):
        t = f"[4/4] Opcional, {t}: drone parado acima do chão (caixa, suporte), em lugares variados"
    return t, opcoes, False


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
        self._trava_radio = threading.Lock()      # erros de rádio observados depois do pouso
        self._erros_radio = []                    # (quando, texto) das conexões que falharam
        self._em_voo = False
        self._drones_voo = {}                     # nome → uri dos drones que estavam voando (para o pós-pouso)
        self._pos_pouso = None                    # {"desde", "drones": {nome: uri}} depois de pousar
        self._reinicio_radio = False
        self._proxima_checagem_radio = 0.0
        self._radio_estava_presente = None
        self._radio_presente = None if sim else False
        self._radios = []
        self._radios_diag = None
        self._cabos_ativo = False
        self._ultimos_erros_telemetria = {}
        if sim:
            from flight.sim.crazysim import URI_BASE
            self.vagas = {f"cf{i + 1}": Vaga(f"cf{i + 1}", f"udp://127.0.0.1:{URI_BASE + i}") for i in range(3)}
        else:
            self.vagas = {n: Vaga(n, u) for n, u in config.DRONES.items()}

    # ------------------------------------------------------------------ enlace (só drones reais)
    def enlaces(self, anunciar=True):
        """Cada drone vai pelo seu cabo USB se estiver num, senão pelo Crazyradio (flight.enlace). Chamar com
        _trava_conexao: um drone que aparece num cabo pela primeira vez é lido por uma conexão curta.
        Um drone cuja ligação pelo cabo caiu (cabo tirado) volta a conectar sozinho quando o cabo volta."""
        if self.sim:
            return
        from . import enlace
        abertos = {v.serial for v in self.vagas.values() if v.conectado and v.serial}
        escolha = enlace.escolher(config.DRONES, abertos, log=lambda t: self.log(t, nivel="aviso"))
        for v in self.vagas.values():
            if v.ocupado and v.thread is not threading.current_thread():
                continue                                   # outra tarefa cuida dele
            uri, serial = escolha[v.nome]
            if v.conectado:
                # aberto: o N do usb:// pode mudar quando outro cabo sai ou entra; a ligação aberta segue
                if v.serial and serial == v.serial and uri != v.uri:
                    v.uri = uri
                    if anunciar:
                        self.saida({"ev": "enlace", "drone": v.nome, "uri": v.uri})
                continue
            if v.drone is not None and enlace.no_cabo(v.uri) and serial is None:
                v.religar = True                           # caiu porque o cabo saiu: religa quando voltar
            if (uri, serial) != (v.uri, v.serial):
                v.uri, v.serial = uri, serial
                if anunciar:
                    self.saida({"ev": "enlace", "drone": v.nome, "uri": v.uri})
                    self.log(f"no cabo USB ({v.uri})" if serial else "fora do cabo: pelo Crazyradio", v.nome)
            if serial and v.religar and not v.ocupado:
                v.religar = False
                self.log("de volta ao cabo: reconectando", v.nome)
                self.tarefa(v, "conexão", lambda v=v: self._conectar(v))

    def _atualizar_status_radio(self, diag=None):
        """Atualiza o cache de presença/seriais dos Crazyradios (chamar fora da thread de telemetria)."""
        if self.sim:
            self._radio_presente = None
            self._radios = []
            self._radios_diag = None
            return None, [], None
        from . import enlace
        diag = enlace.diagnostico_radios() if diag is None else diag
        radios = list(diag.get("disponiveis", []))
        self._radios = radios
        self._radio_presente = bool(radios)
        self._radios_diag = diag
        return self._radio_presente, radios, diag

    def vigiar_cabos(self):
        """Drones reais: olha os cabos USB e o status dos Crazyradios uma vez por segundo; quando um cabo entra ou
        sai (ou uma ligação cai), refaz o enlace de cada drone sem bloquear a thread de telemetria."""
        from . import enlace
        visto, ultima = None, 0.0
        while not self.encerrar.wait(1.0):
            if not any(v.voando for v in self.vagas.values()):
                try:
                    self._atualizar_status_radio()
                except Exception as e:
                    traceback.print_exc()
                    self._registrar_erro_telemetria(f"status do rádio: {e}")
            seriais = frozenset(s for _u, s in enlace.cabos())
            agora = (seriais, frozenset(v.nome for v in self.vagas.values() if v.conectado))
            # um drone no cabo que ainda não foi identificado (ex.: outro programa com o cabo aberto): de novo depois
            pendente = any(s and s not in enlace._radio_por_serial for s in seriais)
            if agora == visto and not (pendente and time.time() - ultima > enlace.ESPERA_FALHA):
                continue
            if not self._trava_conexao.acquire(timeout=0.1):
                continue                                   # alguém conectando: tenta no próximo segundo
            try:
                ultima = time.time()
                self.enlaces()
                visto = agora
            except Exception as e:
                traceback.print_exc()
                self.log(f"enlace: {e}", nivel="aviso")
                visto = agora
            finally:
                self._trava_conexao.release()

    def _sem_enlace(self, v):
        """Mensagem se o drone vai pelo rádio e o Crazyradio falta ou falhou; None se pode tentar."""
        from . import enlace
        if self.sim or enlace.no_cabo(v.uri):
            return None
        devid = enlace.radio_devid(v.uri)
        diag = enlace.diagnostico_radios()
        self._atualizar_status_radio(diag)
        return enlace.descrever_falha_radio(devid, diag)

    # ------------------------------------------------------------------ eventos
    def log(self, texto, drone=None, nivel=None):
        for linha in str(texto).splitlines():
            if linha.strip():
                self.saida({"ev": "log", "drone": drone, "nivel": nivel or nivel_de(linha),
                            "texto": no_painel(linha.rstrip())})

    def log_de(self, nome):
        """O log= das funções do pacote flight, marcado com o drone."""
        return lambda texto="": self.log(texto, nome)

    def pronto(self):
        from .formacao import F, FORMAS, TRAJETORIAS
        self.saida({"ev": "pronto", "modo": "sim" if self.sim else "real", "trajetorias": TRAJETORIAS,
                    "drones": [{"nome": v.nome, "uri": v.uri} for v in self.vagas.values()],
                    "radio_presente": self._radio_presente, "radios": list(self._radios),
                    "limites_formacao": {
                        "area": F.area, "area_min": 2 * F.folga_borda, "area_max": F.area_max,
                        "folga_borda": F.folga_borda, "altura": F.altura,
                        "altura_min": F.altura_min, "altura_max": F.altura_max_ref,
                        "espacamento": F.lado_triangulo,
                        "espacamento_min": F.espacamento_min, "espacamento_max": F.espacamento_max,
                        "d_seg": F.d_seg, "distancia_min": F.distancia_min,
                        "formas": FORMAS, "controle": "posicao_firmware",
                    },
                    "limites": {"altura": C.voo.altura, "altura_min": voo.ALTURA_MIN, "altura_max": voo.ALTURA_MAX,
                                "desvio_max": voo.DESVIO_ALVO_MAX, "bateria_min": C.pre_voo.bateria_min,
                                "bateria_critica": C.envelope.bateria_critica}})

    def estacoes(self):
        if not config.MAPA_SALA.exists():
            self.log(f"não há mapa da sala ({config.MAPA_SALA}): use “Geometria” em Mapa da sala", nivel="aviso")
            geos = {}
        else:
            geos, _ = mapa.ler_arquivo()
        self.saida({"ev": "estacoes", "estacoes": [
            {"id": int(bs), "origem": _lista(g.origin), "rot": [_lista(linha) for linha in g.rotation_matrix]}
            for bs, g in sorted(geos.items())]})

    def estado_de(self, v):
        d = v.drone
        conectado = d is not None and not d.conexao_perdida
        e = {"nome": v.nome, "conectado": conectado, "tarefa": v.tarefa if v.ocupado else None,
             "voando": v.voando, "alvo": _vetor(v.alvo, 3) if v.voando and v.alvo else None,
             "mapa": v.mapa if conectado else None, "pergunta": v.pergunta}
        f = self.formacao
        if f is not None and v in f["vagas"]:              # na formação, o alvo é o vértice da trajetória
            alvos = f["progresso"].get("alvos")
            e["alvo"] = _vetor(alvos[f["vagas"].index(v)], 3) if alvos else None
        campos = ["pos", "vel", "att", "vbat", "pm", "estacoes", "taxas", "lh_status", "supervisor", "empuxo",
                  "motores", "radio_ok", "enlace"]
        if not conectado:
            return {**e, **dict.fromkeys(campos)}
        try:
            enlace_atual = dict(d.enlace) if getattr(d, "enlace", None) else {}
            return {**e, "pos": _vetor(d.posicao, 3), "vel": _vetor(d.velocidade, 3), "att": _vetor(d.atitude, 3),
                    "vbat": _num(d.bateria), "pm": int(d.dados["pm.state"]), "estacoes": d.estacoes_mascara,
                    "taxas": _vetor(d.taxas_estacoes, 2), "lh_status": d.lighthouse_status,
                    "supervisor": d.supervisor_info, "empuxo": _num(d.empuxo), "motores": _lista(d.motores_pwm),
                    "radio_ok": not d.radio_mudo,
                    "enlace": {k: _num(x) for k, x in enlace_atual.items()}}
        except (KeyError, TypeError, ValueError):      # registros ainda chegando
            return {**e, **dict.fromkeys(campos)}

    def _nota_erro_radio(self, texto):
        """Guarda uma falha de conexão para a verificação pós-pouso decidir se o rádio caiu."""
        with self._trava_radio:
            self._erros_radio.append((time.time(), str(texto)))
            if len(self._erros_radio) > 100:
                del self._erros_radio[:50]

    def _iniciar_pos_pouso(self):
        """Depois de um voo pousar, passa a vigiar o rádio que servia os drones (só nos drones reais)."""
        if self.sim:
            return
        from . import enlace
        # inclusos os que voaram e já perderam o rádio no pouso: a URI ainda é a do rádio que os servia
        radios = {v.nome: v.uri for v in self.vagas.values()
                  if not enlace.no_cabo(v.uri)
                  and (v.nome in self._drones_voo or v.conectado)}
        self._drones_voo.clear()
        if not radios:
            self._pos_pouso = None
            return
        self._pos_pouso = {"desde": time.time(), "drones": radios}
        self._proxima_checagem_radio = 0.0
        self._radio_estava_presente = None
        self.saida.anotar("pós-pouso: monitorando o rádio de " + ", ".join(sorted(radios)))

    def verificar_radio_pos_pouso(self):
        """Detecta o Crazyradio caindo depois do pouso: registra o incidente e pede o reinício da ponte."""
        if self.sim or self._reinicio_radio or self.encerrar.is_set():
            return
        voando = any(v.voando for v in self.vagas.values())
        ocupado_voo = any(v.ocupado and v.tarefa in ("voo", "formação") for v in self.vagas.values())
        if voando:
            self._em_voo = True
            for v in self.vagas.values():
                if v.voando:
                    self._drones_voo[v.nome] = v.uri
            self._pos_pouso = None
            return
        if self._em_voo and not ocupado_voo:
            self._em_voo = False
            self._iniciar_pos_pouso()
        pp = self._pos_pouso
        if pp is None:
            return
        desde = pp["desde"]
        with self._trava_radio:
            erros = [texto for quando, texto in self._erros_radio if quando > desde]
        for texto in erros:
            baixo = texto.lower()
            if ("couldn't load link driver" in baixo or "input/output error" in baixo
                    or "errno 5" in baixo or "sem crazyradio" in baixo
                    or "falha na comunicação com o crazyradio" in baixo):
                return self._disparar_reinicio_radio(
                    f"erro de rádio depois do pouso: {texto.splitlines()[0]}")
        from . import enlace, radio
        falhas = radio.falhas_desde(desde)
        if falhas:
            _quando, devid, erro = falhas[-1]
            return self._disparar_reinicio_radio(
                f"Crazyradio {devid} falhou depois do pouso: {str(erro).splitlines()[0]}")
        agora = time.monotonic()
        if agora >= self._proxima_checagem_radio:
            self._proxima_checagem_radio = agora + 1.0
            if self._cabos_ativo:
                presente = bool(self._radio_presente)
                diag = self._radios_diag
            else:
                presente = enlace.radio_presente()
                diag = self._radios_diag
            if self._radio_estava_presente is True and not presente:
                return self._disparar_reinicio_radio("o Crazyradio sumiu do USB depois do pouso")
            self._radio_estava_presente = presente
            if diag and diag.get("falhos"):
                devids_monitorados = {enlace.radio_devid(u) for u in pp["drones"].values()}
                devids_monitorados.discard(None)
                for item in diag["falhos"]:
                    if not devids_monitorados or item["id"] in devids_monitorados:
                        return self._disparar_reinicio_radio(
                            f"Crazyradio {item['id']} falhou no USB depois do pouso: {item['erro']}")
        nomes = sorted(pp["drones"])
        perdas = []
        for nome in nomes:
            d = self.vagas[nome].drone
            perdas.append(d is not None and bool(getattr(d, "conexao_perdida", False)))
        if all(perdas):
            return self._disparar_reinicio_radio(
                "todas as ligações de rádio caíram depois do pouso: " + ", ".join(nomes))

    def _disparar_reinicio_radio(self, motivo):
        """Registra o incidente em out/voo_real/incidentes_radio.log e pede ao painel para reiniciar a ponte."""
        self._reinicio_radio = True
        pp = self._pos_pouso or {}
        uris = pp.get("drones", {})
        drones = sorted(uris)
        self._pos_pouso = None
        caminho = config.REGISTROS / "incidentes_radio.log"
        sessao = getattr(self.saida, "caminho_registro", None)
        linha = (f"{time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())} {motivo} | drones: "
                 + ", ".join(f"{n} ({u})" for n, u in sorted(uris.items()))
                 + (f" | sessão: {sessao}" if sessao else ""))
        try:
            caminho.parent.mkdir(parents=True, exist_ok=True)
            with open(caminho, "a", encoding="utf8") as f:
                f.write(linha + "\n")
                f.flush()
                os.fsync(f.fileno())
            registrado = f"registrado em {caminho}"
        except OSError as e:
            registrado = f"não deu para registrar em {caminho}: {e}"
        try:
            self.saida.anotar(f"INCIDENTE rádio pós-pouso: {motivo} | {registrado}")
        except AttributeError:
            pass
        self.log(f"rádio caiu depois do pouso: {motivo}; {registrado}; reiniciando a ponte automaticamente",
                 nivel="erro")
        self.saida({"ev": "reiniciar", "motivo": motivo, "arquivo": str(caminho), "drones": drones})
        self._parar_telemetria.set()
        self.encerrar.set()

    def registrar_diagnostico(self, v):
        """Só mudanças observadas a 20 Hz, inclusive durante o pouso. Sem novas consultas ao rádio."""
        d = v.drone
        if d is None or d.conexao_perdida or "supervisor.info" not in d.dados:
            v.ultimo_diagnostico = None
            return
        lh = d.leitura_lh
        agora = time.monotonic()
        mascara = lh.mascara if lh else None
        supervisor = d.supervisor_info
        falha = d.motivo_telemetria
        estado = (mascara, d.lighthouse_status, d.lighthouse_com_sync, supervisor, bool(falha),
                  d.lighthouse_perdido)
        if estado == v.ultimo_diagnostico:
            return
        v.ultimo_diagnostico = estado
        detalhe = (f"bsActive=0x{mascara:04x} t_drone={lh.t_ms} ms zero={lh.sem_estacao_ms} ms "
                   f"parcial={lh.sem_minimo_ms} ms idade_lh={(agora - lh.recebido)*1000:.0f} ms"
                   if lh else "sem bsActive")
        self.saida.anotar(
            f"diagnóstico {v.nome} t={time.time() - self.inicio:.3f} s {detalhe} "
            f"idade_pose={(agora - d.instante_pose)*1000:.0f} ms status={d.lighthouse_status} "
            f"comSync={int(d.lighthouse_com_sync)} supervisor=0x{supervisor:04x}"
            + (f" ({falha})" if falha else ""))

    def _registrar_erro_telemetria(self, contexto, exc=None):
        """Registra erro da thread de telemetria no stderr e no log da sessão sem matar a thread."""
        chave = f"{contexto}: {type(exc).__name__}: {exc}" if exc is not None else str(contexto)
        agora = time.monotonic()
        if agora - self._ultimos_erros_telemetria.get(chave, -1e9) < 5.0:
            return
        if len(self._ultimos_erros_telemetria) > 50:
            self._ultimos_erros_telemetria.clear()
        self._ultimos_erros_telemetria[chave] = agora
        try:
            if exc is not None:
                traceback.print_exception(type(exc), exc, exc.__traceback__, file=sys.stderr)
            else:
                print(f"ponte (telemetria): {chave}", file=sys.stderr, flush=True)
        except Exception:
            pass
        try:
            self.saida.anotar(f"ERRO telemetria ({chave})")
        except Exception:
            pass

    def _emitir_estado(self):
        """Constrói e emite um evento `estado` protegido contra exceções para manter a telemetria viva."""
        try:
            evento = {
                "ev": "estado",
                "t": round(time.time() - self.inicio, 3),
                "drones": [self.estado_de(v) for v in self.vagas.values()],
                "formacao": self.estado_formacao(),
                "radio_presente": self._radio_presente,
                "radios": list(self._radios),
            }
            self.saida(evento)
        except Exception as e:
            self._registrar_erro_telemetria("emissão de estado", e)

    def telemetria(self):
        periodo = 1.0 / TELEMETRIA_HZ
        proximo = time.time()
        atraso_avisado, n = 0.0, 0
        while not self._parar_telemetria.is_set():
            n += 1
            try:
                sim = getattr(self, "simulador", None)
                if sim is not None and n % TELEMETRIA_HZ == 0:  # 1 vez/s: a física do CrazySim ficou atrás do tempo real?
                    atraso = sim.atraso_max
                    if atraso > 0.05 and atraso > 2 * atraso_avisado:
                        atraso_avisado = atraso
                        self.log(f"a física do CrazySim atrasou {atraso * 1000:.0f} ms do tempo real: o firmware perde o "
                                 "controle e o envelope pode parar o voo; o voo simulado não vale", nivel="aviso")
                if n % TELEMETRIA_HZ == 0:
                    self.vigiar_enlace(n // TELEMETRIA_HZ)
                for v in self.vagas.values():
                    self.registrar_diagnostico(v)
                    d = v.drone
                    if d is not None and d.conexao_perdida and not v.perda_avisada:
                        v.perda_avisada = True
                        self.log("CONEXÃO PERDIDA: 'conectar' para reconectar", v.nome, "erro")
                self.verificar_radio_pos_pouso()
            except Exception as e:
                self._registrar_erro_telemetria("ciclo de telemetria", e)
            self._emitir_estado()
            proximo += periodo
            espera = proximo - time.time()
            if espera < -periodo:                         # atrasou muito: não tenta recuperar
                proximo, espera = time.time(), 0.0
            self._parar_telemetria.wait(max(espera, 0.0))

    def vigiar_enlace(self, segundo):
        """1 vez/s: mede o enlace de cada drone; avisa quando os registros chegam atrasados ou faltando (de novo só
        com outro problema ou após 60 s) e anota um resumo no arquivo da sessão a cada 10 s."""
        resumo = []
        for v in self.vagas.values():
            d = v.drone
            if d is None or d.conexao_perdida:
                continue
            try:
                e = d.medir_enlace()
            except Exception:
                continue
            problemas = {}
            if e["atraso_ms"] is not None and e["atraso_ms"] > ATRASO_MAX_MS:
                problemas["atraso"] = f"registros chegam {e['atraso_ms']:.0f} ms atrasados"
            if e["registros"] is not None and e["registros"] < REGISTROS_MIN:
                problemas["perda"] = f"só {e['registros'] * 100:.0f}% dos registros chegam"
            if e["latencia_ms"] is not None and e["latencia_ms"] > LATENCIA_MAX_MS:
                problemas["ping"] = f"ping p95 {e['latencia_ms']:.0f} ms"
            if e["ritmo"] is not None and e["ritmo"] < RITMO_MIN:
                problemas["ritmo"] = (f"os registros andam a {e['ritmo'] * 100:.0f}% do tempo real ("
                                      + ("o firmware do CrazySim está abaixo do tempo real" if self.sim
                                         else "a fila no enlace cresce") + ")")
            novos = set(problemas) - v.enlace_problemas      # um problema novo avisa já; o mesmo, a cada 60 s
            if problemas and (novos or time.time() - v.enlace_avisado > 60.0):
                v.enlace_avisado, v.enlace_problemas = time.time(), set(problemas)
                self.log(f"enlace carregado ({v.uri}): {'; '.join(problemas.values())}", v.nome, "aviso")
            resumo.append(f"{v.nome} {_resumo_enlace(e)}")
        if resumo and segundo % 10 == 0:
            self.saida.anotar("enlace: " + " | ".join(resumo))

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
        from . import enlace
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
                self._nota_erro_radio(falta)
                return
            try:
                d = Drone(v.uri, log=self.log_de(v.nome))
            except SystemExit as e:
                self._nota_erro_radio(str(e))
                if not self.sim and not enlace.no_cabo(v.uri) and (presos := enlace.sem_identificar()):
                    self.log(f"há um Crazyflie no cabo ({', '.join(presos)}) que não respondeu à identificação; se "
                             f"for o {v.nome}, tire o cabo e reinicie o drone: o firmware pode ter ficado mandando "
                             "as respostas pelo USB, e então o rádio fica mudo", v.nome, "aviso")
                raise
            except Exception as e:
                self._nota_erro_radio(f"erro em conexão: {e}")
                raise
            d.sim = None if self.simulador is None else _SimDoDrone(self.simulador, list(self.vagas).index(v.nome))
        v.drone, v.perda_avisada, v.religar = d, False, False
        self.log("conectado", v.nome)
        problemas = mapa.diferencas(d)
        if problemas and self.sim and config.MAPA_SALA.exists():
            self.log("o mapa do drone simulado não é o da sala: gravando o mapa da sala", v.nome)
            mapa.copiar_mapa_da_sala(d, log=self.log_de(v.nome))
            problemas = mapa.diferencas(d)
        v.mapa = problemas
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

    # ------------------------------------------------------------------ mapa da sala
    def estado_mapa(self):
        """O mapa da sala e o aceite dele (geometria ou trena; mapa.conferencia_pendente), para a janela do mapa."""
        quando = metodo = None
        try:
            r = json.loads(mapa._conferencia().read_text())
            if r.get("aprovado") and r.get("mapa_sha256") == mapa.hash_mapa():
                quando, metodo = r.get("quando"), r.get("metodo", "trena")
        except (OSError, ValueError, KeyError):
            pass
        existe = config.MAPA_SALA.exists()
        pendente = mapa.conferencia_pendente() if existe else "não há mapa da sala: faça a geometria"
        if pendente:                                       # no painel, o comando é o botão da janela do mapa
            pendente = no_painel(pendente)
        self.saida({"ev": "mapa", "existe": existe, "pendente": pendente, "conferido_em": quando, "metodo": metodo,
                    "validade_h": C.conferencia.validade_h, "eixo_x": C.geometria.eixo_x,
                    "distancia": C.conferencia.distancia})

    def _perguntar_de(self, v):
        """O perguntar= de mapa.py: cada pergunta vira o passo atual do drone (estado.pergunta) e espera o painel
        responder ('responder') ou cancelar ('cancelar'). Cancelar ou fechar o painel interrompe sem gravar."""
        def perguntar(texto):
            if v.cancelado:
                raise SystemExit("cancelado no painel; nada foi gravado")
            t, opcoes, numero = pergunta_do_terminal(texto)
            v.n_pergunta += 1
            v.resposta = None
            v.respondida.clear()
            v.pergunta = {"id": v.n_pergunta, "texto": t, "opcoes": opcoes, "numero": numero}
            try:
                while not v.respondida.wait(0.2):
                    if self.encerrar.is_set():
                        raise SystemExit("o painel fechou: procedimento interrompido, nada foi gravado")
                if v.cancelado:
                    raise SystemExit("cancelado no painel; nada foi gravado")
                return v.resposta or ""
            finally:
                v.pergunta = None
        return perguntar

    def responder(self, v, c):
        p = v.pergunta
        if p is None or c.get("id") != p["id"]:
            self.log("resposta para um passo que já passou", v.nome, "aviso")
            return
        v.resposta = str(c.get("valor") or "")
        v.respondida.set()

    def cancelar(self, v):
        if not v.ocupado or v.tarefa not in ("geometria", "conferência", "cópia do mapa"):
            self.log("cancelar: nenhum procedimento do mapa em andamento", v.nome, "aviso")
            return
        self.log("cancelando no próximo passo (uma medida em curso termina antes)", v.nome, "aviso")
        v.cancelado = True
        v.respondida.set()

    def procedimento_mapa(self, v, c):
        """geometria (várias amostras ou simples), conferência com trena e cópia do mapa da sala, os mesmos de
        flight.mapa, com os passos respondidos no painel."""
        cmd = c["cmd"]
        if not v.conectado:
            self.log(f"{cmd}: conecte o drone primeiro", v.nome, "aviso")
            return
        if v.voando:
            self.log(f"{cmd}: o drone está voando", v.nome, "aviso")
            return
        log, perguntar = self.log_de(v.nome), self._perguntar_de(v)
        if cmd == "geometria":
            simples = bool(c.get("simples"))
            eixo_x = float(c.get("eixo_x") or C.geometria.eixo_x)

            def rodar():
                if simples:
                    mapa.geometria_simples(v.drone, perguntar, log)
                else:
                    mapa.nova_geometria(v.drone, perguntar, log, eixo_x=eixo_x)
                self._mapa_mudou()
            nome = "geometria"
        elif cmd == "conferir":
            def rodar():
                problemas = mapa.conferir(v.drone, perguntar, log)
                if problemas:
                    self.log("conferência REPROVADA: refaça a geometria ou confira de novo", v.nome, "erro")
                else:
                    self.log(f"conferência aprovada: o mapa da sala vale para voar por {C.conferencia.validade_h} h",
                             v.nome)
                self.estado_mapa()
            nome = "conferência"
        else:
            def rodar():
                mapa.copiar_mapa_da_sala(v.drone, log=log)
                v.mapa = mapa.diferencas(v.drone)
            nome = "cópia do mapa"
        v.cancelado = False
        self.tarefa(v, nome, rodar)

    def _mapa_mudou(self):
        """O mapa da sala trocou: as estações do mapa 3D, a conferência (pendente de novo) e o mapa de cada drone
        conectado e parado (os outros drones precisam receber o mapa novo: 'copiar_mapa')."""
        self.estacoes()
        self.estado_mapa()
        for v in self.vagas.values():
            if v.conectado and not v.voando and (not v.ocupado or v.thread is threading.current_thread()):
                try:
                    v.mapa = mapa.diferencas(v.drone)
                except Exception as e:
                    self.log(f"mapa: não deu para ler ({e})", v.nome, "aviso")

    # ------------------------------------------------------------------ comandos
    def opcoes_pre_voo(self, c):
        puladas = c.get("pular_checagens", [])
        if not isinstance(puladas, list) or any(
            not isinstance(opcao, str) or opcao not in checagens.OPCOES.values() for opcao in puladas
        ):
            self.log("Pré-voo: lista de verificações inválida.", nivel="aviso")
            return None
        return dict(exigir_conferencia=not c.get("sem_conferencia", False),
                    exigir_carga=not c.get("sem_bateria", False), pular_checagens=frozenset(puladas))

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
        if cmd == "previa_formacao":
            return self.previa_formacao(c)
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
        if cmd in ("geometria", "conferir", "copiar_mapa"):
            return self.procedimento_mapa(v, c)
        if cmd == "responder":
            return self.responder(v, c)
        if cmd == "cancelar":
            return self.cancelar(v)
        if cmd not in ("prevoo", "helices", "decolar"):
            self.log(f"comando desconhecido: {cmd!r}", v.nome, "aviso")
            return
        if not v.conectado:
            self.log(f"{cmd}: não conectado", v.nome, "aviso")
            return
        kw = self.opcoes_pre_voo(c)
        if kw is None:
            return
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
        caminho = p.get("caminho")
        if caminho and caminho is not f.get("caminho_enviado"):
            f["caminho_enviado"] = caminho
            pontos = [pt for q in caminho if (pt := _vetor(q, 3)) is not None]
            if pontos:
                self.saida({"ev": "referencia", "caminho": pontos})
        return {"trajetoria": p.get("trajetoria"), "controle": "posicao_firmware", "forma": p.get("forma"),
                "fase": p.get("fase"),
                "drones": [v.nome for v in f["vagas"]], "t": _num(p.get("t")), "duracao": _num(p.get("duracao")),
                "ref": _vetor(p.get("ref"), 3),
                "centro_area": _vetor(p.get("centro_area"), 3), "area": _vetor(p.get("area"), 2),
                "erros": _lista(p["erros"]) if p.get("erros") else None,
                "distancia_min": _num(p.get("distancia_min"))}

    def previa_formacao(self, c):
        """Calcula a rota sem reservar drones nem iniciar o pré-voo."""
        from . import formacao
        nomes = c.get("drones", [])
        resposta = {"ev": "previaformacao", "id": c.get("id"), "drones": [],
                    "nominal": True, "centro": None, "partida": None, "trilhas": [], "centroide": [],
                    "waypoints": [], "duracao": None, "distancia_min": None, "area_usada": None, "erro": None}
        if (not isinstance(nomes, list) or len(nomes) not in (2, 3)
                or any(not isinstance(n, str) or n not in self.vagas for n in nomes)
                or len(set(nomes)) != len(nomes)):
            resposta["erro"] = "A prévia precisa de dois ou três drones da configuração."
            self.saida(resposta)
            return
        vagas = [self.vagas[n] for n in nomes]
        forma = c.get("forma", "triangulo")
        espacamento = c.get("espacamento")
        rotacao = float(c.get("rotacao", 0.0))
        try:
            if forma == formacao.FORMA_PARTIDA:
                P = formacao.deslocamentos(len(vagas))
            else:
                P = formacao.deslocamentos(len(vagas), forma=forma, espacamento=espacamento, rotacao_deg=rotacao)
        except ValueError:
            P = formacao.deslocamentos(len(vagas))
        drones = [v.drone for v in vagas]
        if all(d is not None and not d.conexao_perdida and not v.voando for v, d in zip(vagas, drones)):
            try:
                medidas = np.array([d.posicao for d in drones])
            except KeyError:
                pass
            else:
                if np.isfinite(medidas).all():
                    P = medidas
                    resposta["nominal"] = False
        partida = P.mean(axis=0).tolist()
        resposta.update(drones=nomes, centro=partida, partida=partida)
        try:
            det = formacao.previa_detalhada(
                c.get("trajetoria", "circulo"),
                c.get("pontos"),
                P,
                c.get("area", formacao.F.area),
                forma=forma,
                espacamento=espacamento,
                rotacao=rotacao,
                altura=c.get("altura", formacao.F.altura),
                escala=c.get("escala", 1.0),
                velocidade=c.get("velocidade", 1.0),
                pontos_formacao=c.get("pontos_formacao"),
                nomes=nomes,
                centro_area=c.get("centro_area"),
            )
            resposta.update(det)
        except (ValueError, TypeError) as e:
            resposta["erro"] = str(e)
        self.saida(resposta)

    def voar_formacao(self, c):
        """Os drones conectados (2 ou 3, na ordem da configuração) voam a formação de flight.formacao.voar: um
        pedido de pouso de qualquer um pousa todos; cortar um corta só ele e pousa os outros."""
        from . import formacao
        pontos = c.get("pontos")
        pontos_formacao = c.get("pontos_formacao")
        forma = c.get("forma", "triangulo")
        espacamento = c.get("espacamento")
        rotacao = float(c.get("rotacao", 0.0))
        altura = float(c.get("altura", formacao.F.altura))
        escala = float(c.get("escala", 1.0))
        velocidade = float(c.get("velocidade", 1.0))
        if pontos_formacao is not None:
            nome = "personalizada"
        elif pontos is not None:
            nome = "editado"
        else:
            nome = c.get("trajetoria", "circulo")
            if nome not in formacao.TRAJETORIAS:
                self.log(f"formação: trajetória desconhecida {nome!r} ({', '.join(formacao.TRAJETORIAS)})", nivel="aviso")
                return
        if any(k in c for k in ("lei", "gamma", "lider", "vs_k_fb", "integral")):
            self.log("formação: este painel usa a malha antiga. Atualize o painel para controle pelo firmware.", nivel="aviso")
            return
        if forma not in formacao.FORMAS:
            self.log(f"formação: forma desconhecida {forma!r} ({', '.join(formacao.FORMAS)})", nivel="aviso")
            return
        kw = self.opcoes_pre_voo(c)
        if kw is None:
            return
        with self._trava:
            if self.encerrar.is_set():
                return
            if self.formacao is not None:
                self.log("formação: já voando", nivel="aviso")
                return
            vagas = [v for v in self.vagas.values() if v.conectado]
            ocupadas = [v.nome for v in vagas if v.ocupado or v.voando]
            if ocupadas or len(vagas) not in (2, 3):
                self.log("formação: precisa de 2 ou 3 drones conectados e livres"
                         + (f" (ocupados: {', '.join(ocupadas)})" if ocupadas else f" ({len(vagas)} conectados)"),
                         nivel="aviso")
                return
            nomes = c.get("drones")
            if nomes is not None and nomes != [v.nome for v in vagas]:
                self.log("formação: os drones selecionados precisam estar conectados e livres", nivel="aviso")
                return
            nomes = [v.nome for v in vagas]
            pedidos, progresso = [0], {"trajetoria": nome, "controle": "posicao_firmware", "forma": forma, "fase": "pré-voo"}
            self.formacao = {"vagas": vagas, "progresso": progresso, "pedidos": pedidos}
            for v in vagas:
                v.pedidos, v.alvo, v.origem = pedidos, None, None

            def rodar():
                drones = [v.drone for v in vagas]
                registro = None
                try:
                    registro, D = formacao.voar(
                        drones, nome, log=self.log, pedidos=pedidos,
                        progresso=progresso, area=c.get("area"), pontos=pontos,
                        pontos_formacao=pontos_formacao, forma=forma,
                        espacamento=espacamento, rotacao=rotacao, altura=altura,
                        escala=escala, velocidade=velocidade,
                        nomes=nomes, encerrando=self.encerrar.is_set,
                        centro_area=c.get("centro_area"), **kw,
                    )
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
                    self._resultado_formacao(registro, D, nome, forma, nomes)

            t = threading.Thread(target=rodar, name="formacao", daemon=True)
            for v in vagas:
                v.tarefa, v.thread = "formação", t
            t.start()
        self.log(f"formação '{forma}' (posição pelo firmware), trajetória '{nome}', "
                 f"{len(vagas)} drones: " + ", ".join(nomes))

    def _resultado_formacao(self, registro, D, nome, forma, nomes):
        from . import formacao
        arquivo = formacao.salvar(registro, len(D), nome, forma=forma, log=self.log)
        m = formacao.metricas(registro, D)
        self.log(formacao.resumo(m))
        atraso = self.simulador.atraso_max if self.simulador is not None else None
        if atraso is not None and atraso >= 0.05:
            self.log(f"a física do CrazySim atrasou até {atraso * 1000:.0f} ms: o voo simulado não vale", nivel="aviso")
        self.saida({"ev": "formacao", "trajetoria": nome, "controle": "posicao_firmware", "forma": forma,
                    "drones": nomes,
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
                d, v.drone, v.religar = v.drone, None, False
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
        self._emitir_estado()                                  # o último, já em solo
        for v in self.vagas.values():
            if v.drone is not None:
                try:
                    v.drone.fechar()
                except Exception:
                    pass
                v.drone = None

    def rodar(self, crazysim=None):
        """crazysim: o gerenciador de contexto de flight.__main__ (só com --sim)."""
        if not self.sim:
            from . import enlace, radio
            radio.instalar()
            with self._trava_conexao:
                self.enlaces(anunciar=False)               # o pronto já sai com o enlace de cada drone
            tem_radio, radios, diag = self._atualizar_status_radio()
            cabo = [f"{v.nome} ({v.uri})" for v in self.vagas.values() if enlace.no_cabo(v.uri)]
            parte_radio = (f"os outros pelo Crazyradio ({len(radios)} dongle(s): {', '.join(radios)})"
                           if tem_radio else "sem Crazyradio")
            self.log("enlace: " + (f"{', '.join(cabo)} pelo cabo USB; " if cabo else "nenhum drone no cabo USB; ")
                     + parte_radio,
                     nivel=None if tem_radio or cabo else "aviso")
            for item in (diag or {}).get("falhos", []):
                self.log(f"Crazyradio {item['id']} falhou no USB ({item['erro']}): reconecte o dongle {item['id']}",
                         nivel="aviso")
        self.pronto()
        self.estacoes()
        self.estado_mapa()
        if self.sim:
            for v in self.vagas.values():                  # ocupados até o simulador subir
                v.tarefa, v.thread = "conexão", threading.current_thread()
        threading.Thread(target=self.ler_stdin, name="stdin", daemon=True).start()
        self._thread_telemetria = threading.Thread(target=self.telemetria, name="telemetria", daemon=True)
        self._thread_telemetria.start()
        if not self.sim:
            self._cabos_ativo = True
            threading.Thread(target=self.vigiar_cabos, name="cabos", daemon=True).start()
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
    from flight.sim.crazysim import instalado
    from flight.sim.lighthouse import SALA
    if not instalado():
        raise SystemExit("CrazySim não instalado: uv run python -c \"from flight.sim.crazysim import instalar; instalar()\"")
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
        # o registro da sessão: out/voo_real/ponte/ (ou voo_sim), um arquivo por abertura do painel
        saida.registrar_em(config.REGISTROS / "ponte" / time.strftime("ponte_%Y%m%dT%H%M%SZ.log", time.gmtime()))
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
