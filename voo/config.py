"""Limites e tempos do voo real."""
from pathlib import Path

PASTA_REGISTROS = Path(__file__).resolve().parent.parent / "out" / "voo_real"
MAPA_SALA = Path(__file__).resolve().parent / "mapa_sala.yaml"   # geometria das estações (formato do cfclient)

# Túnel da Cloudflare do app de calibração (python -m voo web --tunel). O token fica fora do repositório.
TUNEL_HOST = "drone.rynalde.com"
TUNEL_PORTA = 8765
TUNEL_TOKEN = Path.home() / ".cloudflared" / "drone.token"

# Drones do laboratório, com os nomes de CrazySim/config/crazyflie_hw.yaml
DRONES = {"cf1": "radio://0/80/2M/E7E7E7E702", "cf2": "radio://0/80/2M/E7E7E7E703",
          "cf3": "radio://0/80/2M/E7E7E7E701"}
DRONE_PADRAO = "cf3"

# Missão
ALTURA_HOVER = 0.5            # m
TEMPO_DECOLAGEM = 5.0         # s (0,1 m/s)
TEMPO_POUSO = 3.0             # s
TEMPO_ESTABILIZAR = 3.0       # s em hover antes de o LQR assumir
TEMPO_LQR = 10.0              # s
TEMPO_HOVER_SO_FIRMWARE = 5.0 # s
FREQUENCIA_CONTROLE = 50.0    # Hz
PWM_HOVER_PADRAO = 42000      # até medir o hover

# Comando
INCLINACAO_MAX_COMANDO = 8.0       # graus
EMPUXO_MIN, EMPUXO_MAX = 0.8, 1.2  # × empuxo de hover

# Envelope de voo
INCLINACAO_MAX_MEDIDA = 12.0  # graus
DESVIO_HORIZONTAL_MAX = 0.25  # m
ALTURA_MIN, ALTURA_MAX = 0.25, 0.80  # m
BATERIA_MIN_VOO = 3.3         # V
RADIO_SILENCIO_MAX = 0.3      # s
EMPUXO_SEM_SUBIR = 55000      # PWM; acima disso por 0,5 s ainda no chão = hélice ou motor com defeito

# Lighthouse
ESTACOES_MIN = 2
LIGHTHOUSE_PERDIDO_APOS = 0.2 # s
SALTO_MAX = 0.15              # m entre amostras de 10 ms
LIGHTHOUSE_TESTE = 2.5        # s observando as estações em solo
LIGHTHOUSE_FALHA_MAX = 0.5    # s, maior falha aceita em solo
POSICAO_ESPALHAMENTO_MAX = 0.02  # m, ruído da posição em repouso
TAXA_MIN_ESTACAO = 100.0      # medições/s que o estimador usa de cada estação (lighthouse.estBsNRt)
CALIBRACOES_FALSAS = {1234, 9876}
DISTANCIA_EIXO_X = 0.5       # m; ponto em +x (e em +y) da geometria e da conferência. A 1 m o drone perde uma estação
DISTANCIA_EIXO_MIN, DISTANCIA_EIXO_MAX = 0.2, 1.5  # m
ALTURA_MIN_ESTACAO = 1.5      # m; as estações estão no teto: solução com estação abaixo disso está espelhada
ESPERA_AFASTAR = 1.5          # s depois do Enter, para a pessoa sair de perto do drone
ESPERA_ESTACOES_MAX = 15.0    # s esperando o drone ver todas as estações antes de medir um ponto
TOLERANCIA_PONTO = 0.03       # m, erro aceito em cada ponto medido com trena
VALIDADE_CONFERENCIA_H = 12   # h; depois disso, conferir o mapa de novo  # uids que o botão de escrita do gawane.py grava

# Pré-voo
BATERIA_MIN_SOLO = 3.8        # V
ALTURA_NO_CHAO_MAX = 0.05     # m
INCLINACAO_NO_CHAO_MAX = 5.0  # graus
GUINADA_NO_CHAO_MAX = 15.0    # graus; o nariz aponta para +x da geometria
DISTANCIA_ORIGEM_MAX = 1.5    # m
KALMAN_ESPERA_MAX = 10.0      # s
KALMAN_VARIACAO_MAX = 0.001

# Descida às cegas
DESCIDA_VELOCIDADE = -0.3     # m/s
DESCIDA_GANHO = 4.0           # (m/s²)/(m/s)
DESCIDA_EMPUXO_MIN, DESCIDA_EMPUXO_MAX = 0.85, 1.0  # × empuxo de hover
DESCIDA_TEMPO_MAX = 4.0       # s
