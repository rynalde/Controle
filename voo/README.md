# Voo do Crazyflie real

Código para voar o controlador de `simulador/` no drone real, com Lighthouse.
O controlador não é copiado: `controlador.py` usa a mesma malha externa testada no CrazySim.

| Arquivo | O que faz |
|---|---|
| `config.py` | Todos os limites e tempos. Mude aqui. |
| `drone.py` | Conexão pelo rádio, registros a 100 Hz, comandos básicos. |
| `mapa.py` | Mapa do Lighthouse: compara com o da sala, confere em pontos medidos, salva. |
| `checagens.py` | Pré-voo e teste de sinais à mão, com os motores desligados. |
| `controlador.py` | LQR com limite de inclinação e de empuxo. |
| `seguranca.py` | Envelope de voo, Ctrl+C, pouso e descida sem Lighthouse. |
| `hover.py` | A missão: decolar até 0,5 m, LQR, pousar. |
| `registro.py` | CSV em `out/voo_real/`. |
| `calibracao_web.py`, `web/` | Calibração pelo celular: geometria nova e conferência (`python -m voo web`). |
| `mapa_sala.yaml` | Geometria das estações da sala (cópia de `CrazySim/config/lighthouse.yaml`). |

## Drones

`--drone cf1` (E702), `cf2` (E703) ou `cf3` (E701, o padrão), com os nomes de
`CrazySim/config/crazyflie_hw.yaml`. Também aceita um `radio://...`.

## Orientação

Referencial do Crazyflie: x para a frente (nariz), y para a esquerda, z para cima.
φ > 0 abaixa o lado direito; θ > 0 abaixa o nariz (o log do firmware traz o pitch com o sinal trocado,
e `drone.py` corrige). O +x da sala é o que o mapa do Lighthouse define. Por isso o drone decola com o
nariz para +x: guinada perto de 0. Guinada perto de 180° significa drone virado ou mapa espelhado.

## Antes de cada sessão de voo

1. Ligue as duas estações base e espere uns 20 s com o drone à vista delas. Desconecte o USB.
2. Marque no chão, com trena: a origem, 50 cm em +x e 50 cm em +y (`DISTANCIA_EIXO_X` em `config.py`; a 1 m o drone perde uma estação). Tenha à mão uma caixa de altura conhecida.
3. Confira o mapa do Lighthouse, ponto a ponto (motores desligados):

```bash
uv run python -m voo conferir-mapa
```

O programa pede para pôr o drone parado, com o nariz para +x, em cada ponto: origem, 50 cm em +x,
50 cm em +y, em cima da caixa e de volta à origem. Em cada um ele mede a posição por 2 s, que tem de bater
com a trena a menos de 3 cm, sem variar mais de 2 cm, com as duas estações vistas e guinada perto de 0.
O resultado fica em `out/voo_real/ultima_conferencia_mapa.json`. O `verificar` e o `hover` recusam se
não houver conferência aprovada nas últimas 12 h, ou se o `mapa_sala.yaml` mudou depois dela.

Se reprovar: refaça a geometria (cfclient, "Start set up", ou `CrazySim/tools/lh_geometry.py --solve`),
grave-a como mapa da sala e confira de novo:

```bash
uv run python -m voo salvar-mapa
```

### Pelo celular

Fora da rede do laboratório, use o túnel da Cloudflare (`https://drone.rynalde.com`):

```bash
uv run python -m voo web --tunel
```

O túnel `drone` é gerenciado no painel da Cloudflare e aponta para `localhost:8765`; o `cloudflared`
(instalado com `mise use -g cloudflared`) lê o token de `~/.cloudflared/drone.token`, fora do repositório.
Pela internet, o código de acesso do endereço é a única barreira: não o compartilhe.

Os passos 3 e a geometria nova também podem ser feitos pelo celular, andando pela sala com o drone na mão:

```bash
uv run python -m voo web
```

O terminal mostra um endereço com código de acesso e o QR code dele; abra no celular, na mesma rede do
computador do rádio. A página tem quatro abas: **Drone** (conectar, posição, medições/s de cada estação),
**Geometria** (uma amostra só: drone parado na origem, nariz para +x, e um toque. Cada estação é resolvida
pelos 4 sensores do deck, como o antigo "Estimate Geometry Simple" da Bitcraze; das duas soluções espelhadas
fica a que deixa a estação em pé. A geometria é gravada no drone e vira o `mapa_sala.yaml` só depois da
confirmação, e o mapa antigo vai para `out/voo_real/`. A escala vem do tamanho do deck, não da trena: a
conferência é que diz se o mapa serve),
**Conferência** (os mesmos pontos com trena do `conferir-mapa`, com o mesmo registro) e **Mapa** (vista 3D das
estações, com o eixo óptico de cada uma, e do drone ao vivo, com a guinada e um raio cheio para cada estação
vista; o mapa da sala, a última conferência e o registro da sessão). Nada ali liga os motores. Código em
`calibracao_web.py` e `web/index.html`.

4. Com o drone na origem, nariz para +x, rode (motores desligados):

```bash
uv run python -m voo verificar
```

O programa confere USB, bateria, o mapa do drone (igual ao da sala, sem a calibração falsa que o
`gawane.py` grava), a conferência do mapa, as duas estações por 2,5 s, ruído da posição, Kalman, nível,
altura no chão e guinada. Depois pede que você mova o drone com a mão (subir, nariz para baixo, direita
para baixo, frente, esquerda) e confere o sinal de cada eixo e do comando do LQR. Se algo falhar, não voe.

## Voar

Antes de decolar, o `hover` também gira os motores um a um no chão (teste de hélices e de bateria do
firmware). Primeiro só com o firmware, depois com o LQR:

```bash
uv run python -m voo hover --so-firmware
```

```bash
uv run python -m voo hover
```

## Como o voo para

| Situação | O que acontece |
|---|---|
| Ctrl+C, inclinação > 12°, desvio > 25 cm, altura fora de 0,25–0,80 m, uma estação perdida, bateria fraca | Pouso normal pelo firmware, em 3 s. |
| Nenhuma estação vista por 0,2 s, salto na posição ou z < −15 cm | Não corrige posição. Fica nivelado, desce a ~0,3 m/s e corta os motores. |
| Motores acima de 55000 PWM por 0,5 s e o drone não sai do chão | Corta os motores. |
| Ctrl+C duas vezes | Corta os motores na hora. Reinicie o drone depois. |
| Este programa trava | O watchdog do supervisor corta os motores em 1 s. |
| Rádio cai | O firmware nivela em 0,5 s e corta os motores em 2 s. |

O LQR nunca pede mais de 8° de inclinação, e o empuxo fica entre 0,8× e 1,2× o de hover,
que é medido no próprio voo antes de o LQR assumir.
