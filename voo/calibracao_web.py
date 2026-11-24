"""Calibração do Lighthouse pelo celular: um servidor na rede local, junto ao rádio, e uma página mobile.

    uv run python -m voo web                 abre o servidor; o terminal mostra o endereço e um QR code

O celular e o computador do rádio precisam estar na mesma rede. O endereço leva um código de acesso
(gerado a cada execução); sem ele, o servidor recusa. Nada aqui liga motores: só lê o drone, grava a
geometria das estações e faz a conferência com trena (a mesma de 'python -m voo conferir-mapa').
"""
import json
import os
import secrets
import shutil
import socket
import subprocess
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np

from . import config, geometria, mapa

PAGINA = Path(__file__).resolve().parent / "web" / "index.html"
RAIZ = Path(__file__).resolve().parent.parent
TEMPO_AMOSTRA = 5.0   # s, como o exemplo da Bitcraze (record_angles_average)


class Ocupado(Exception):
    pass


class Sessao:
    """O estado do servidor: um drone conectado, o assistente de geometria e o de conferência."""

    def __init__(self):
        self.trava = threading.Lock()      # uma ação de rádio por vez
        self.drone = None
        self.nome = None
        self.ocupado = None                # texto da ação em curso
        self.mensagens = deque(maxlen=40)
        self.geometria = None
        self.conferencia = None

    # ------------------------------------------------------------------ utilidades
    def log(self, texto, tipo="info"):
        texto = str(texto).replace(f"{RAIZ}/", "")          # caminhos curtos na tela do celular
        texto = _para_web(texto.replace(" Confira-o com 'conferir-mapa'.", ""))
        self.mensagens.appendleft(dict(t=time.time(), texto=texto, tipo=tipo))

    def _acao(self, descricao, funcao, *args):
        if not self.trava.acquire(blocking=False):
            raise Ocupado(f"aguarde: {self.ocupado}")
        self.ocupado = descricao
        try:
            return funcao(*args)
        finally:
            self.ocupado = None
            self.trava.release()

    def _exigir_drone(self):
        if self.drone is None:
            raise ValueError("conecte um drone primeiro")
        return self.drone

    # ------------------------------------------------------------------ conexão
    def conectar(self, nome):
        if nome not in config.DRONES:
            raise ValueError(f"drone desconhecido: {nome}")

        def _conectar():
            self._desconectar()
            try:
                self.drone = mapa_drone(nome, self.log)
            except SystemExit as e:          # Drone() usa SystemExit para "não respondeu"
                raise RuntimeError(str(e)) from None
            self.nome = nome
            self.drone.cf.disconnected.add_callback(lambda _uri: self._caiu())
            self.log(f"{nome} conectado. Espere ~20 s com as estações à vista antes de calibrar.", "ok")
        return self._acao(f"conectando ao {nome}", _conectar)

    def _caiu(self):
        if self.drone is not None:
            self.log(f"conexão com {self.nome} caiu", "erro")
        self.drone, self.nome = None, None

    def _desconectar(self):
        self._parar_geometria()
        self.conferencia = None
        if self.drone is not None:
            drone, self.drone, self.nome = self.drone, None, None
            try:
                drone.fechar()
            except Exception:
                pass

    def desconectar(self):
        self._acao("desconectando", self._desconectar)
        self.log("desconectado")

    # ------------------------------------------------------------------ geometria (uma amostra, na origem)
    def nova_geometria(self):
        """Drone parado na origem, nariz para +x: mede e mostra as estações. Nada é gravado ainda."""
        self._exigir_drone()

        def _medir():
            poses = geometria.estimar(self._gravar_amostra()[0])
            self.geometria = dict(poses=poses)
            self.log("estações " + "; ".join(f"{bs + 1} em {np.round(p.translation, 2).tolist()} m"
                                             for bs, p in poses.items()) + ". Confira e grave.", "ok")
        self._acao("medindo na origem: não toque no drone", _medir)

    def _parar_geometria(self):
        self.geometria = None

    def _gravar_amostra(self):
        """Média dos ângulos das estações com o drone parado (record_angles_average da Bitcraze)."""
        from cflib.localization.lighthouse_cf_pose_sample import LhCfPoseSample
        from cflib.localization.lighthouse_sweep_angle_reader import LighthouseSweepAngleAverageReader
        drone = self._exigir_drone()
        pronto, medias = threading.Event(), {}
        leitor = LighthouseSweepAngleAverageReader(drone.cf, lambda m: (medias.update(m), pronto.set()))
        leitor.start_angle_collection()
        if not pronto.wait(TEMPO_AMOSTRA):
            leitor.stop_angle_collection()
            drone.cf.platform.send_user_notification(False)
            raise RuntimeError("as estações não foram vistas a tempo; mantenha o drone parado e tente de novo")
        if len(medias) < config.ESTACOES_MIN:
            drone.cf.platform.send_user_notification(False)
            raise RuntimeError(f"só {len(medias)} estação(ões) vista(s); são precisas {config.ESTACOES_MIN}")
        drone.cf.platform.send_user_notification(True)
        return LhCfPoseSample({bs: v[1] for bs, v in medias.items()}), sorted(medias)

    def gravar_geometria(self):
        from cflib.crazyflie.mem import LighthouseBsGeometry
        if self.geometria is None:
            raise ValueError("meça na origem primeiro")
        geos = {}
        for bs, pose in self.geometria["poses"].items():
            geo = LighthouseBsGeometry()
            geo.origin, geo.rotation_matrix, geo.valid = pose.translation.tolist(), pose.rot_matrix.tolist(), True
            geos[bs] = geo

        def _gravar():
            mapa.gravar_geometria(self._exigir_drone(), geos, self.log)
            self._parar_geometria()
            self.log("geometria gravada no drone e no mapa da sala. Agora faça a conferência.", "ok")
        self._acao("gravando a geometria no drone", _gravar)

    def cancelar_geometria(self):
        self._parar_geometria()
        self.log("geometria descartada")

    # ------------------------------------------------------------------ conferência com trena
    def nova_conferencia(self, caixa_cm, distancia_cm=None):
        drone = self._exigir_drone()
        distancia = _distancia(distancia_cm)
        caixa = float(caixa_cm) / 100 if caixa_cm not in (None, "") else None
        if caixa is not None and not 0.02 <= caixa <= 1.5:
            raise ValueError("altura da caixa fora de 2–150 cm")

        def _iniciar():
            problemas = mapa.comparar_com_sala(drone, self.log)
            if not drone.reiniciar_estimador():
                problemas.append("o Kalman não convergiu")
            self.conferencia = dict(caixa=caixa, distancia=distancia, pontos_previstos=mapa._pontos(caixa, distancia), pontos=[],
                                    problemas=problemas, fim=False)
            self.log("conferência iniciada: estimador reiniciado na origem")
        self._acao("comparando o mapa e reiniciando o estimador", _iniciar)

    def medir_ponto(self):
        c = self.conferencia
        if c is None or c["fim"]:
            raise ValueError("comece uma conferência")
        drone = self._exigir_drone()

        def _medir():
            i = len(c["pontos"])
            onde, esperado = c["pontos_previstos"][i]
            ponto, problema = mapa.avaliar_ponto(drone, i + 1, onde, esperado, self.log)
            c["pontos"].append(ponto)
            if problema:
                c["problemas"].append(problema)
            self.log(f"ponto {i + 1}: erro {ponto['erro_m'] * 100:.1f} cm — {'ok' if ponto['ok'] else 'FALHOU'}",
                     "ok" if ponto["ok"] else "erro")
            if len(c["pontos"]) == len(c["pontos_previstos"]):
                c["fim"] = True
                mapa.gravar_conferencia(drone, c["caixa"], c["problemas"], c["pontos"], c["distancia"])
                self.log("mapa APROVADO" if not c["problemas"] else "mapa REPROVADO",
                         "ok" if not c["problemas"] else "erro")
        self._acao("medindo: não toque no drone", _medir)

    def cancelar_conferencia(self):
        self.conferencia = None
        self.log("conferência cancelada")

    # ------------------------------------------------------------------ leitura para a página
    def estado(self):
        d = self.drone
        drone = None
        if d is not None and len(d.dados):
            e = d.estado()
            bits = int(d.dados.get("lighthouse.bsActive", 0))
            drone = dict(nome=self.nome, uri=d.uri, bateria=round(d.bateria, 2), usb=d.no_usb,
                         posicao=[round(float(v), 3) for v in e.posicao], psi=round(float(np.degrees(e.psi)), 1),
                         estacoes=[bool(bits & (1 << i)) for i in range(2)],
                         taxas=[round(float(t)) for t in d.taxas_estacoes], mudo=d.radio_mudo)
        return dict(drone=drone, drones=list(config.DRONES), ocupado=self.ocupado, mensagens=list(self.mensagens),
                    geometria=self._estado_geometria(), conferencia=self._estado_conferencia(),
                    sala=self._estado_sala(), limites=dict(taxa_min=config.TAXA_MIN_ESTACAO, distancia_cm=config.DISTANCIA_EIXO_X * 100,
                                                           tolerancia_cm=config.TOLERANCIA_PONTO * 100))

    def _estado_geometria(self):
        g = self.geometria
        return None if g is None else dict(estacoes=[dict(id=bs + 1, origem=[round(float(v), 3) for v in p.translation])
                                                     for bs, p in g["poses"].items()])

    def _estado_conferencia(self):
        c = self.conferencia
        if c is None:
            return None
        previstos = [dict(onde=o, esperado=e.tolist()) for o, e in c["pontos_previstos"]]
        return dict(caixa_cm=None if c["caixa"] is None else round(c["caixa"] * 100, 1), previstos=previstos,
                    pontos=c["pontos"], problemas=c["problemas"], fim=c["fim"])

    def _estado_sala(self):
        from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
        estacoes, modificado = [], None
        if config.MAPA_SALA.exists():
            geos, _, _ = LighthouseConfigFileManager.read(str(config.MAPA_SALA))
            estacoes = [dict(id=bs + 1, origem=[round(float(v), 3) for v in g.origin],
                             direcao=[round(float(v), 4) for v in np.array(g.rotation_matrix)[:, 0]])   # eixo óptico
                        for bs, g in sorted(geos.items())]
            modificado = config.MAPA_SALA.stat().st_mtime
        ultima = mapa.ultima_conferencia()
        resumo = None
        if ultima:
            resumo = dict(quando=ultima["quando"], drone=ultima["drone"], aprovado=ultima["aprovado"],
                          mapa_atual=ultima.get("mapa_sha256") == mapa._hash_mapa(),
                          problemas=ultima["problemas"],
                          pontos=[dict(onde=p["onde"], erro_cm=round(p["erro_m"] * 100, 1), ok=p["ok"])
                                  for p in ultima["pontos"]])
        return dict(estacoes=estacoes, modificado=modificado, conferencia=resumo,
                    pendencia=("o mapa mudou desde a última conferência: faça a conferência (aba Conferência)"
                               if resumo and not resumo["mapa_atual"] else _para_web(mapa.conferencia_valida())))


def _para_web(texto):
    """Os avisos de mapa.py falam do terminal; na página, a conferência é feita na aba Conferência."""
    if not texto:
        return texto
    for comando in ("rode 'python -m voo conferir-mapa'", "rode 'conferir-mapa'"):
        texto = texto.replace(comando, "faça a conferência (aba Conferência)")
    return texto


def _distancia(cm):
    """Distância do ponto em +x, em m, a partir do valor em cm da página (vazio = padrão de config)."""
    d = config.DISTANCIA_EIXO_X if cm in (None, "") else float(str(cm).replace(",", ".")) / 100
    if not config.DISTANCIA_EIXO_MIN <= d <= config.DISTANCIA_EIXO_MAX:
        raise ValueError(f"distância em +x fora de {config.DISTANCIA_EIXO_MIN * 100:.0f}–"
                         f"{config.DISTANCIA_EIXO_MAX * 100:.0f} cm")
    return d


def mapa_drone(nome, log):
    from .drone import Drone
    return Drone(nome, log=log)


# ---------------------------------------------------------------------------------------------- HTTP
def _servidor(sessao, codigo):
    rotas = {
        "/api/conectar": lambda c: sessao.conectar(c.get("drone")),
        "/api/desconectar": lambda c: sessao.desconectar(),
        "/api/geometria/nova": lambda c: sessao.nova_geometria(),
        "/api/geometria/gravar": lambda c: sessao.gravar_geometria(),
        "/api/geometria/cancelar": lambda c: sessao.cancelar_geometria(),
        "/api/conferencia/nova": lambda c: sessao.nova_conferencia(c.get("caixa_cm"), c.get("distancia_cm")),
        "/api/conferencia/medir": lambda c: sessao.medir_ponto(),
        "/api/conferencia/cancelar": lambda c: sessao.cancelar_conferencia(),
    }

    class Manipulador(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def _autorizado(self):
            url = urlparse(self.path)
            return (self.headers.get("X-Codigo") or parse_qs(url.query).get("c", [""])[0]) == codigo

        def _responder(self, status, corpo, tipo="application/json; charset=utf-8"):
            dados = corpo if isinstance(corpo, bytes) else json.dumps(corpo, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", tipo)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(dados)))
            self.end_headers()
            self.wfile.write(dados)

        def do_GET(self):
            if not self._autorizado():
                return self._responder(HTTPStatus.FORBIDDEN, "Código de acesso ausente ou errado. Use o endereço "
                                       "que o terminal mostrou.".encode(), "text/plain; charset=utf-8")
            caminho = urlparse(self.path).path
            if caminho == "/":
                return self._responder(HTTPStatus.OK, PAGINA.read_bytes(), "text/html; charset=utf-8")
            if caminho == "/api/estado":
                return self._responder(HTTPStatus.OK, sessao.estado())
            self._responder(HTTPStatus.NOT_FOUND, dict(erro="não encontrado"))

        def do_POST(self):
            if not self._autorizado():
                return self._responder(HTTPStatus.FORBIDDEN, dict(erro="código de acesso errado"))
            rota = rotas.get(urlparse(self.path).path)
            if rota is None:
                return self._responder(HTTPStatus.NOT_FOUND, dict(erro="não encontrado"))
            tamanho = int(self.headers.get("Content-Length") or 0)
            try:
                corpo = json.loads(self.rfile.read(tamanho) or b"{}")
                rota(corpo)
                self._responder(HTTPStatus.OK, dict(ok=True))
            except Ocupado as e:
                self._responder(HTTPStatus.CONFLICT, dict(erro=str(e)))
            except (ValueError, RuntimeError) as e:
                sessao.log(e, "erro")
                self._responder(HTTPStatus.BAD_REQUEST, dict(erro=str(e)))
            except Exception as e:  # noqa: BLE001  (o servidor não pode cair no meio da calibração)
                sessao.log(f"erro inesperado: {e!r}", "erro")
                self._responder(HTTPStatus.INTERNAL_SERVER_ERROR, dict(erro=repr(e)))

    return Manipulador


def _ip_local():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))    # UDP sem enviar nada: só escolhe a interface da rede local
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def _qr(texto):
    if shutil.which("qrencode"):
        subprocess.run(["qrencode", "-t", "ANSIUTF8", "-m", "1", texto], check=False)


def _abrir_tunel(porta):
    """Túnel da Cloudflare (gerenciado no painel dela): https://TUNEL_HOST -> localhost:TUNEL_PORTA."""
    if porta != config.TUNEL_PORTA:
        raise SystemExit(f"O túnel aponta para a porta {config.TUNEL_PORTA}; rode sem --porta.")
    if not shutil.which("cloudflared"):
        raise SystemExit("cloudflared não encontrado (instale com 'mise use -g cloudflared').")
    if not config.TUNEL_TOKEN.exists():
        raise SystemExit(f"Falta o token do túnel em {config.TUNEL_TOKEN}.")
    registro = config.PASTA_REGISTROS / "cloudflared.log"
    config.PASTA_REGISTROS.mkdir(parents=True, exist_ok=True)
    return subprocess.Popen(["cloudflared", "tunnel", "--no-autoupdate", "--logfile", str(registro), "run",
                             "--token-file", str(config.TUNEL_TOKEN)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def servir(porta=8765, drone=None, tunel=False):
    sessao = Sessao()
    # Pela internet, o código é a única barreira: mais longo. VOO_WEB_CODIGO fixa o código só para testes.
    codigo = os.environ.get("VOO_WEB_CODIGO") or secrets.token_urlsafe(16 if tunel else 6)
    servidor = ThreadingHTTPServer(("0.0.0.0", porta), _servidor(sessao, codigo))
    processo_tunel = _abrir_tunel(porta) if tunel else None
    local = f"http://{_ip_local()}:{porta}/?c={codigo}"
    print("Calibração do Lighthouse pelo celular (motores nunca são ligados por aqui).")
    if tunel:
        publico = f"https://{config.TUNEL_HOST}/?c={codigo}"
        print(f"Pela internet (túnel da Cloudflare, sobe em alguns segundos):\n\n   {publico}\n")
        _qr(publico)
        print(f"Na mesma rede: {local}")
    else:
        print(f"Abra no celular, na mesma rede:\n\n   {local}\n")
        _qr(local)
    print("Ctrl+C encerra.")
    if drone:
        try:
            sessao.conectar(drone)
        except Exception as e:  # noqa: BLE001
            sessao.log(e, "erro")
    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        sessao._desconectar()
        servidor.server_close()
        if processo_tunel:
            processo_tunel.terminate()
            try:
                processo_tunel.wait(5)
            except subprocess.TimeoutExpired:
                processo_tunel.kill()
