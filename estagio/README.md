# Estágio: voo do Crazyflie pelo rádio, com Lighthouse

Plano de estágio: decolar até 0,5 m, pairar e pousar. O mesmo código voa o drone real (`radio://`) e o
CrazySim (`--sim`). O controlador não é copiado: `controle.py` usa a malha externa de `simulador/`.
No CrazySim, as checagens de Lighthouse e de saúde do firmware aparecem como `[  --  ]` (não se aplicam):
o firmware SITL não tem o deck nem os testes de hélices.

## Organização

| Caminho | Responsabilidade |
|---|---|
| `config/drones.toml` | Os drones (`cf1` E702, `cf2` E703, `cf3` E701, o padrão) e suas URIs. |
| `config/limites.toml` | Todos os limites e tempos: missão, comando do LQR, envelope, Lighthouse, conferência, pré-voo, descida. Mude aqui. |
| `config/web.toml` | Porta do servidor do celular e o túnel da Cloudflare. |
| `config/mapa_sala.yaml` | Geometria das estações da sala. |
| `config/__init__.py` | Lê os arquivos acima; caminhos (`out/voo_real/`). |
| `drone.py` | Conexão (rádio ou UDP), registros a 100 Hz, detecção do que o firmware tem, comandos básicos. |
| `lighthouse/` | `mapa.py` (mapa do drone × da sala, salvar), `geometria.py` (geometria por uma amostra), `conferencia.py` (pontos medidos com trena). |
| `checagens/` | Pré-voo (`pre_voo.py`), teste de hélices (`motores.py`), teste de sinais à mão (`sinais.py`). Cada checagem é uma função; `checagens/__init__.py` as roda e imprime o relatório. |
| `seguranca/` | `envelope.py` (vigia do voo, Ctrl+C), `pouso.py` (pouso normal e descida sem Lighthouse). |
| `controle.py` | LQR com limite de inclinação e de empuxo. |
| `missoes/hover.py` | A missão: pré-voo, decolar, LQR (ou só o firmware), pousar. |
| `registro.py` | CSV em `out/voo_real/`. |
| `simulacao.py` | Liga o CrazySim de `simulador/crazysim.py` e devolve a URI do drone simulado. |
| `web/` | Calibração pelo celular: `servidor.py` (HTTP) e `index.html`. |
| `__main__.py` | A linha de comando. |

## Comandos

| Comando | O que faz | Motores |
|---|---|---|
| `conferir-mapa` | Confere o mapa do Lighthouse em pontos medidos com trena. | desligados |
| `verificar` | Pré-voo e teste de sinais à mão. | desligados |
| `salvar-mapa` | A geometria gravada no drone vira o `mapa_sala.yaml`. | desligados |
| `web [--tunel]` | Calibração pelo celular (geometria, conferência, mapa 3D). | desligados |
| `hover [--so-firmware]` | Pré-voo, teste de hélices, decolagem, hover, pouso. | ligados |

Opções: `--drone cf1|cf2|cf3` ou `--uri radio://...`, `--altura` (m), `--tempo` (s em hover),
`--sem-teste-motores`, `--distancia` (cm, no `conferir-mapa`), `--porta`.

## No CrazySim (sem drone)

```bash
uv run python -m estagio verificar --sim
```

```bash
uv run python -m estagio hover --sim --so-firmware
```

```bash
uv run python -m estagio hover --sim
```

`--sem-janela` roda sem o visualizador do MuJoCo. O CrazySim precisa estar instalado
(`simulador.crazysim.instalar()` ou o botão da GUI de `simulador/`). `conferir-mapa`, `salvar-mapa` e `web`
precisam do Lighthouse e recusam `--sim`.

## Orientação

Referencial do Crazyflie: x para a frente (nariz), y para a esquerda, z para cima.
φ > 0 abaixa o lado direito; θ > 0 abaixa o nariz (o log do firmware traz o pitch com o sinal trocado, e
`drone.py` corrige). O +x da sala é o que o mapa do Lighthouse define. Por isso o drone decola com o nariz
para +x: guinada perto de 0. Guinada perto de 180° significa drone virado ou mapa espelhado.

## Antes de cada sessão no drone real

1. Ligue as duas estações base e espere uns 20 s com o drone à vista delas. Desconecte o USB.
2. Marque no chão, com trena: a origem, 50 cm em +x e 50 cm em +y (`conferencia.distancia_eixo` em
   `config/limites.toml`; a 1 m o drone perde uma estação). Tenha à mão uma caixa de altura conhecida.
3. Confira o mapa do Lighthouse, ponto a ponto:

   ```bash
   uv run python -m estagio conferir-mapa
   ```

   O programa pede o drone parado, nariz para +x, em cada ponto: origem, +x, +y, em cima da caixa e de
   volta à origem. Cada ponto tem de bater com a trena a menos de 3 cm, sem variar mais de 2 cm, com as duas
   estações vistas. O resultado fica em `out/voo_real/ultima_conferencia_mapa.json`; `verificar` e `hover`
   recusam sem conferência aprovada nas últimas 12 h, ou se o `mapa_sala.yaml` mudou depois dela.

   Se reprovar: refaça a geometria (aba Geometria do `web`, ou o cfclient), grave-a como mapa da sala
   (`salvar-mapa`) e confira de novo.
4. Com o drone na origem, nariz para +x:

   ```bash
   uv run python -m estagio verificar
   ```

   Confere deck, configuração, USB e bateria, o mapa do drone (igual ao da sala, sem calibração falsa), a
   conferência, Kalman, as estações por 2,5 s e a pose no chão. Depois pede que você mova o drone com a mão
   e confere o sinal de cada eixo e do comando do LQR. Se algo falhar, não voe.
5. Voe primeiro só com o firmware, depois com o LQR:

   ```bash
   uv run python -m estagio hover --so-firmware
   ```

   ```bash
   uv run python -m estagio hover
   ```

### Pelo celular

```bash
uv run python -m estagio web
```

O terminal mostra um endereço com código de acesso e o QR code dele; abra no celular, na mesma rede.
Abas: **Drone** (conectar, posição, medições/s de cada estação), **Geometria** (uma amostra com o drone
parado na origem; gravada no drone e no `mapa_sala.yaml` só após confirmação, e o mapa antigo vai para
`out/voo_real/`), **Conferência** (os mesmos pontos do `conferir-mapa`) e **Mapa** (vista 3D). Nada ali liga
os motores. Fora da rede do laboratório, `--tunel` publica em `https://drone.rynalde.com` (túnel da
Cloudflare para `localhost:8765`; o `cloudflared` lê o token de `~/.cloudflared/drone.token`, fora do
repositório). Pela internet, o código de acesso é a única barreira: não o compartilhe.

## Como o voo para

| Situação | O que acontece |
|---|---|
| Ctrl+C, inclinação > 12°, desvio > 25 cm, altura fora de 0,25–0,80 m, uma estação perdida, bateria fraca | Pouso normal pelo firmware, em 3 s. |
| Nenhuma estação vista por 0,2 s, salto na posição ou z < −15 cm | Não corrige posição. Fica nivelado, desce a ~0,3 m/s e corta os motores. |
| Motores acima de 55000 PWM por 0,5 s e o drone não sai do chão | Corta os motores. |
| Ctrl+C duas vezes | Corta os motores na hora. Reinicie o drone depois. |
| Este programa trava | O watchdog do supervisor corta os motores em 1 s. |
| Rádio cai | O firmware nivela em 0,5 s e corta os motores em 2 s. |

O LQR nunca pede mais de 8° de inclinação, e o empuxo fica entre 0,8× e 1,2× o de hover, medido no próprio
voo antes de o LQR assumir. Ao armar, o programa manda um setpoint de empuxo 0: sem ele o firmware ignora o
empuxo do LQR (`crtp_commander_rpyt.c`) e o drone cai.
