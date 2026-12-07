# Estágio: voo do Crazyflie pelo rádio, com Lighthouse

Base para testar o drone com segurança: geometria das estações pelo procedimento da Bitcraze, conferência
do mapa com trena, pré-voo e hover pelo firmware. O mesmo código roda no CrazySim (`--sim`), com as estações
Lighthouse simuladas.

| Arquivo | O que faz |
|---|---|
| `config.toml` | Drones (URIs), limites e tempos. Mude aqui. |
| `mapa_sala.yaml` | A geometria das estações que o drone tem de ter. Só `geometria` a troca. |
| `drone.py` | Conexão, registros, comandos básicos. |
| `mapa.py` | Geometria nova, gravação no drone, conferência com trena, as travas contra mapa errado. |
| `checagens.py` | Pré-voo. |
| `voo.py` | Hover pelo firmware, envelope de voo, pouso. |
| `formacao.py` | Formação de 2 ou 3 drones (DLQI + consenso), por enquanto só no CrazySim. |
| `ponte.py` | `python -m estagio ponte [--sim]`: os drones (até 3) para o painel `painel/`, JSON pelo stdin/stdout (`painel/PROTOCOLO.md`). |
| `__main__.py` | Linha de comando. |
| `painel/` | Painel em Rust/GPUI dos 3 drones (substitui a janela matplotlib do `ver.py`). Ver abaixo. |

Registros (amostras da geometria, conferências, mapas antigos) vão para `out/voo_real/`.

## Como o programa evita um mapa errado

1. **Drone = sala.** Antes de conferir ou voar, o mapa gravado no drone tem de ser igual ao `mapa_sala.yaml`,
   ter as duas estações completas e nenhuma calibração falsa (as que o `gawane.py` grava).
2. **Gravação conferida.** `geometria` grava no drone, lê de volta e compara. Só então o `mapa_sala.yaml` é
   trocado (o antigo vai para `out/voo_real/`).
3. **Trena.** O mapa da sala atual tem de ter passado no `conferir` nas últimas 12 h. Qualquer troca do mapa
   exige conferir de novo.

## Sessão no drone real

Ligue as estações, espere uns 20 s com o drone à vista delas e desconecte o USB.

### Geometria nova (só se o `conferir` reprovar ou as estações mudarem)

```bash
uv run python -m estagio geometria
```

É o procedimento da aba Lighthouse do cfclient, com o estimador da própria cflib:

1. **Origem:** drone parado no chão, no ponto que será (0, 0, 0).
2. **Eixo X:** drone no chão a 1 m da origem, no sentido que será +x (é a escala do mapa; `--eixo-x` muda
   a distância).
3. **Plano do chão:** um ou mais pontos no chão fora do eixo X (por exemplo em +y e em −y).
4. **Espaço (opcional):** pontos acima do chão, em lugares variados. Melhoram a solução.

Em cada amostra o drone fica parado, com as duas estações à vista; o nariz pode apontar para qualquer lado.
O programa mostra a posição das estações e o erro; recusa se o estimador não convergir ou o erro passar de
`geometria.erro_max`. Só grava depois de você confirmar.

### Geometria simples (sem trena, uma amostra)

```bash
uv run python -m estagio geometria --simples
```

O jeito do `gawane.py` e do antigo "Estimate Geometry Simple" da Bitcraze: o drone na origem define a sala.

1. Ligue as duas estações e espere o LED verde fixo.
2. Ponha o drone no chão, plano, no ponto que será a origem.
3. Vire o nariz do drone para o lado que será o +x da sala.
4. Confira que ele vê as duas estações, sem nada no caminho nem superfície brilhante perto.
5. Afaste-se e aperte Enter. O programa mostra as estações e só grava se você confirmar.

Diferente do `gawane.py`, não grava calibração falsa: fica a que o drone recebeu das estações. É menos precisa que a
de várias amostras (em 2026-12-04, as estações saíram 10 a 14 cm e até 4° dela). Sem espaço para 1 m, a de várias
amostras também aceita uma folha A4: `--eixo-x 0.297` (o lado maior). `--amostras <arquivo>` estima de novo a partir
de uma sessão salva em `out/voo_real/`, sem medir.

### Conferência com trena

```bash
uv run python -m estagio conferir
```

Drone com o nariz para +x na origem, a 50 cm em +x, a 50 cm em +y e, opcional, sobre uma caixa. Cada ponto
tem de bater com a trena a menos de 3 cm.

### Pré-voo e voo

```bash
uv run python -m estagio verificar
```

```bash
uv run python -m estagio voar
```

`voar` refaz o pré-voo, gira os motores um a um (teste de hélices do firmware), decola até 0,5 m, paira 5 s
e pousa, tudo pelo firmware. Opções: `--drone cf1|cf2|cf3`, `--altura`, `--tempo`, `--sem-teste-helices`.

## Como o voo para

| Situação | O que acontece |
|---|---|
| Ctrl+C, inclinação > 12°, desvio > 25 cm, altura > 0,80 m, uma estação perdida por 0,5 s, bateria fraca (aviso do firmware: < 3,2 V por 5 s), rádio mudo | Pouso pelo firmware. |
| Nenhuma estação por 0,2 s, salto na posição, z < −15 cm | Desce nivelado a ~0,3 m/s, sem corrigir posição, e corta. |
| Motores acima de 55000 PWM por 0,5 s sem sair do chão | Corta os motores. |
| Ctrl+C duas vezes | Corta os motores na hora. |
| O programa trava | O watchdog do supervisor corta em 1 s. |

## No CrazySim

```bash
uv run python -m estagio geometria --sim --apagar-flash
```

```bash
uv run python -m estagio conferir --sim
```

```bash
uv run python -m estagio voar --sim
```

O simulador faz duas estações Lighthouse V2 (as de `simulador/lighthouse_sala.yaml`, cópia do mapa do
laboratório) e manda ao firmware os ângulos de varredura dos 4 sensores do deck. O firmware segue o caminho do
drone real: calibração, mapa na "flash" (que fica guardado entre execuções; `--apagar-flash` começa sem mapa),
Kalman só com as estações (a pose verdadeira do CrazySim é bloqueada). Nos passos de `geometria` e `conferir`, o
simulador põe o drone em cada ponto e responde por você.

O mapa e os registros do simulador ficam em `out/voo_sim/`: o `mapa_sala.yaml` do laboratório nunca é trocado
pelo simulador. Para testar as travas, mude o simulador por código (`Simulador.lighthouse`): `origens[0]` mexe uma
estação depois da geometria (o `conferir` reprova); `tapadas = {1}` tapa a estação 2 em voo (pouso) e
`tapadas = {0, 1}` tapa as duas (descida às cegas). O teste de hélices não existe no simulador ("não se aplica").
Sem visualizador: a janela do CrazySim não tem o Lighthouse.

## Formação de 2 ou 3 drones (só no CrazySim, por enquanto)

```bash
uv run python -m estagio formacao --sim --n 3 --trajetoria circulo --visor
```

`--visor` abre uma janela MuJoCo (`simulador/visor.py`, pelo `mjpython` no macOS) com os drones na pose
verdadeira, o rastro de cada um e as duas estações Lighthouse; ela fecha sozinha quando a simulação acaba.

Realismo (`[realismo]` do `config.toml`): além do ruído de sensores, do efeito solo, do arrasto e do atraso dos
motores do CrazySim, rajadas de 0,3 m/s e turbulência leve independentes em cada drone, e massas diferentes
(+5 % no drone 2, −5 % no 3). Sem isso os drones erram todos igual e o consenso não tem o que corrigir.
`--vento 1.0` e `--turbulencia moderate` mudam só este voo; `--ideal` desliga tudo isso.

Plano técnico, seções 3, 4 e 6. Os drones nascem nos vértices da formação (linha de 0,6 m em y para 2, triângulo
de lado 0,7 m para 3) e recebem o mapa da sala já conferido (`copiar_mapa_da_sala`). Depois:

1. pré-voo de cada drone; decolagem simultânea pelo high-level commander até `formacao.altura`;
2. o centroide segue a trajetória (`hover`, `circulo`, `oito`, `waypoints`, de `simulador/modelo.py`); a 50 Hz,
   o erro composto da Eq. (6) (rastreamento + consenso γ + repulsão abaixo de `d_seg`) entra na malha externa
   (`simulador.malha_externa.MalhaExterna`, com integrador horizontal; `--sem-integral` desliga) e vai ao
   firmware como roll, pitch e empuxo;
3. qualquer drone fora do envelope (`[formacao]` do `config.toml`: erro composto, distância entre drones,
   inclinação, altura, mais os do hover) pousa todos; quem perdeu o Lighthouse desce às cegas.

O registro vai para `out/voo_sim/formacao_*.csv`; no fim saem o erro RMS de cada drone, o erro da geometria e a
menor distância entre drones.

Cada drone tem a sua física num processo à parte (`simulador.crazysim.SimuladorEmProcesso`): numa só, com 2 ou 3
drones, ela fica abaixo do tempo real e o firmware perde o controle. O preço: sem downwash e sem colisão entre os
drones na simulação. O programa avisa se a física atrasou (o voo simulado não vale).

Os pesos da altura são mais suaves que os do documento: com os motores do CrazySim (τ = 0,145 s) os do documento
deixam ~3° de margem de fase e o drone oscila. Os do plano também: com o consenso, o erro diferencial tem ganho
1 + γ(n − 1), e os do documento oscilaram a ~1 Hz.

## Painel dos 3 drones (GPUI)

```bash
cargo run --release --manifest-path estagio/painel/Cargo.toml -- --sim
```

Sem `--sim`, os drones reais do `config.toml` (cada um é conectado no cartão), cada um pelo enlace que houver: o
drone que estiver no cabo USB vai pelo cabo (o painel mostra "Cabo USB"; serve para ver bateria e carga, não para
voar), os outros pelo Crazyradio (`enlace.py`); `--demo` roda sem Python, com drones
fictícios. O painel abre a ponte (`python -m estagio ponte`), que é dona dos drones: o pré-voo, o envelope e o pouso
são os mesmos do `voar`. Os três drones ficam visíveis ao mesmo tempo, cada um num cartão com bateria (marcas no
mínimo em solo e no crítico), posição, atitude, estações Lighthouse vistas e taxas, supervisor e a miniatura do
modelo na atitude estimada. Cada cartão tem Conectar, Pré-voo, Hélices, Decolar (altura entre 0,2 e 0,7 m),
o jog ±X/±Y/±Z de 5 ou 10 cm em voo (limitado a 20 cm do ponto de decolagem), Pousar e Cortar. Na barra de cima:
Ler baterias, Pousar todos (Espaço) e CORTAR TODOS. "Sem conferência" e "Sem bateria" afrouxam o pré-voo e ficam
em âmbar enquanto ligados.

Com 2 ou 3 drones conectados, a faixa abaixo do mapa voa a formação (DLQI + consenso, de `formacao.py`): escolhe a
trajetória (pairar, círculo, oito, waypoints), LQI ou LQR e "Voar formação". Durante o voo ela mostra a fase, o
tempo e o erro de cada drone, os cartões ficam em "Formação" (sem jog) e o mapa desenha o caminho da referência, a
referência atual e o polígono da formação; no fim, o erro RMS de cada drone e o da geometria.

O mapa 3D desenha a sala com as estações do `mapa_sala.yaml` (campo de visão de 150° × 110°), os drones com o modelo
do Crazyflie 2 do MuJoCo Menagerie (`simulador/modelos/bitcraze_crazyflie_2`), o rastro, o alvo e as linhas de
visada de cada estação (cheia quando o drone a vê). Arrastar gira, botão direito ou Shift desloca, a roda aproxima.

Fechar a janela manda a ponte pousar quem voa e fechar (até 15 s); se a ponte cair, uma faixa vermelha avisa.
Se o painel cair, a ponte pousa sozinha (stdin fechado). `--sim --roteiro --relaxado` decola os 3 drones, mexe e
pousa pelos mesmos caminhos dos botões (teste da interface contra o CrazySim); `--sim --relaxado --formacao circulo`
conecta os 3 e voa a formação; `--ideal` tira vento, turbulência e variação de massa do CrazySim;
`--foto <png> --foto-em <s>` fotografa a janela e fecha (`<s>` negativo: fração da trajetória de formação).

A biblioteca Rust da Bitcraze (`crazyflie-lib`, 0.9) foi avaliada: ela só fala `radio://` e `usb://` (o CrazySim
usa `udp://`) e não tem o envelope de voo deste programa; por isso o painel conversa com a ponte em Python.

