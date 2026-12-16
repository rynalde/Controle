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
| `formacao.py` | Formação de 2 ou 3 drones por setpoints de posição. A CLI usa o CrazySim. O painel também opera por rádio. |
| `ponte.py` | `python -m flight ponte [--sim]`: os drones (até 3) para o painel `panel/`, JSON pelo stdin/stdout (`panel/PROTOCOLO.md`). |
| `__main__.py` | Linha de comando. |
| `panel/` | Painel em Rust/GPUI dos 3 drones (substitui a janela matplotlib do `ver.py`). Ver abaixo. |

Registros (amostras da geometria, conferências, mapas antigos) vão para `out/voo_real/`.

## Como o programa evita um mapa errado

1. **Drone = sala.** Antes de conferir ou voar, o mapa gravado no drone tem de ser igual ao `mapa_sala.yaml`,
   ter as duas estações completas e nenhuma calibração falsa (as que o `gawane.py` grava).
2. **Gravação conferida.** `geometria` grava no drone, lê de volta e compara. Só então o `mapa_sala.yaml` é
   trocado (o antigo vai para `out/voo_real/`).
3. **Mapa aceito.** O mapa da sala atual tem de ter saído de uma `geometria` gravada aqui (simples ou da Bitcraze)
   nas últimas 12 h, como no `gawane.py` e na Bitcraze, ou ter passado no `conferir`. A conferência com trena é
   opcional: mede o erro do mapa longe da origem.

## Sessão no drone real

Ligue as estações, espere uns 20 s com o drone à vista delas e desconecte o USB.

### Geometria nova (só se o `conferir` reprovar ou as estações mudarem)

```bash
uv run python -m flight geometria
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
uv run python -m flight geometria --simples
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

### Conferência com trena (opcional)

```bash
uv run python -m flight conferir
```

Drone com o nariz para +x na origem, a 50 cm em +x, a 50 cm em +y e, opcional, sobre uma caixa. Cada ponto
tem de bater com a trena a menos de 3 cm.

### Pré-voo e voo

```bash
uv run python -m flight verificar
```

```bash
uv run python -m flight voar
```

`voar` refaz o pré-voo, gira os motores um a um (teste de hélices do firmware), decola até 0,5 m, paira 5 s
e pousa, tudo pelo firmware. Opções: `--drone cf1|cf2|cf3`, `--altura`, `--tempo`, `--sem-teste-helices`.
O teste de hélices exige um ciclo concluído e um comando PWM registrado para cada motor. Confira o giro no
solo. A vibração fora da faixa aparece como aviso, pois a superfície de apoio influencia a leitura.

## Como o voo para

| Situação | O que acontece |
|---|---|
| Ctrl+C, inclinação > 12°, desvio > 25 cm, altura > 0,80 m, perda parcial por 2,0 s ou leituras com `bsActive` zero por 0,8 s sem falha do deck, bateria fraca (aviso do firmware: < 3,2 V por 5 s), rádio mudo | Pouso pelo firmware (sem trocar de controlador se o Lighthouse oscilar durante a descida). |
| Salto na posição, deck sem sincronismo UART ou z < −15 cm | Desce nivelado a ~0,3 m/s, sem corrigir posição, e corta. |
| Inclinação > 35° durante o pouso ou descida às cegas, ou motores acima de 55000 PWM por 0,5 s sem sair do chão | Corta os motores. |
| Ctrl+C duas vezes | Corta os motores na hora. |
| O programa trava | O watchdog do supervisor corta em 1 s. |

No método de ângulos de varredura do Lighthouse V2, uma estação ainda pode alimentar o estimador.
O firmware atualiza `bsActive` em janelas de 200 ms. A ponte solicita o bloco a cada 50 ms.
Os limites abaixo são escolhas do projeto para o hover e a formação.

| Condição | Como o programa decide |
|---|---|
| Menos de duas estações | Exige leituras sucessivas abaixo do mínimo que cubram pelo menos 2000 ms (2,0 s) no relógio do drone, contados da primeira leitura abaixo de duas estações; pede pouso pelo firmware. Recuperar as duas reinicia a contagem. |
| Nenhuma estação ativa | Exige leituras sucessivas de `bsActive=0` que cubram pelo menos 800 ms (0,8 s) no relógio do drone, contados do primeiro zero. Qualquer bit ativo zera essa duração. Quando perda parcial e perda total ocorrem juntas, a perda total prevalece. |
| Telemetria atrasada | Após 0,3 s sem dados, sem pose nova ou sem o bloco Lighthouse, pede pouso pelo firmware e indica qual fluxo faltou. Uma leitura antiga isolada não confirma perda de estações. |
| Estimador saltou ou o deck informou perda de sincronismo UART | A supervisão aciona a contingência sem esperar o prazo de ausência de estações. |

A formação usa descida por velocidade no drone com perda total confirmada. O hover individual usa o
pouso normal se o deck segue sincronizado e a pose não saltou. O watchdog de 1,5 s do firmware atual
monitora silêncio na UART do deck, inclusive quadros de sincronismo.

[Visão geral da Bitcraze](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/lighthouse/system_overview/)
· [Código do firmware](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/modules/src/lighthouse/lighthouse_core.c)

## No CrazySim

```bash
uv run python -m flight geometria --sim --apagar-flash
```

```bash
uv run python -m flight conferir --sim
```

```bash
uv run python -m flight voar --sim
```

O simulador faz duas estações Lighthouse V2 (as de `flight/sim/lighthouse_sala.yaml`, cópia do mapa do
laboratório) e manda ao firmware os ângulos de varredura dos 4 sensores do deck. O firmware segue o caminho do
drone real: calibração, mapa na "flash" (que fica guardado entre execuções; `--apagar-flash` começa sem mapa),
Kalman só com as estações (a pose verdadeira do CrazySim é bloqueada). Nos passos de `geometria` e `conferir`, o
simulador põe o drone em cada ponto e responde por você.

O mapa e os registros do simulador ficam em `out/voo_sim/`: o `mapa_sala.yaml` do laboratório nunca é trocado
pelo simulador. Para testar as travas, mude o simulador por código (`Simulador.lighthouse`): `origens[0]` mexe uma
estação depois da geometria (o `conferir` reprova); `tapadas = {1}` tapa a estação 2 em voo (pouso) e
`tapadas = {0, 1}` tapa as duas (descida às cegas). O teste de hélices não existe no simulador ("não se aplica").
Sem visualizador: a janela do CrazySim não tem o Lighthouse.

## Formação de 2 ou 3 drones (CrazySim e painel)

```bash
uv run python -m flight formacao --sim --n 3 --forma triangulo --trajetoria circulo --area 1.5 --visor
```

Opções de linha de comando: `--forma triangulo|v|linha_x|linha_y`,
`--espacamento <m>`, `--rotacao <graus>`, `--altura <m>`, `--area <m>`, `--escala <0.1..1.0>`, `--velocidade <0.4..1.6>`. `--visor` abre uma janela MuJoCo
(`flight/sim/visor.py`, pelo `mjpython` no macOS) com os drones na pose verdadeira, o rastro de cada um e as duas
estações Lighthouse; ela fecha sozinha quando a simulação acaba.

Realismo (`[realismo]` do `config.toml`): além do ruído de sensores, do efeito solo, do arrasto e do atraso dos
motores do CrazySim, rajadas de 0,3 m/s e turbulência leve independentes em cada drone, e massas diferentes
(+5 % no drone 2, −5 % no 3).
`--vento 1.0` e `--turbulencia moderate` mudam só este voo; `--ideal` desliga tudo isso.

Plano técnico ([`knowledge/documents/formation/`](../knowledge/documents/formation/)), seções 3, 4 e 6 (e item 4 do plano de estágio). Os drones nascem nos vértices da formação e recebem
o mapa da sala já conferido (`copiar_mapa_da_sala`). Depois:

1. pré-voo de cada drone; decolagem simultânea pelo high-level commander até a altura configurada;
2. se a geometria escolhida diferir da disposição no solo, uma transição suave (2,5 s) reconfigura a formação sem
   cruzar os drones; em seguida, a formação percorre a trajetória (`hover`, `circulo`, `oito`, `waypoints` ou
   `personalizada` com waypoints `[ΔX, ΔY, ΔZ, ΔRot°]` do centroide). A 50 Hz, o PC envia a cada drone o ponto XYZ da própria
   trilha em metros e a guinada de decolagem em graus por
   [send_position_setpoint](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/commander/).
   O PID embarcado controla posição, atitude e empuxo. O envio precisa ser contínuo durante o trajeto e o retorno.
   Antes de pousar, a ponte devolve a prioridade ao high-level commander por `send_notify_setpoint_stop`.
3. a aproximação da borda ou um cruzamento do limite interno solicita retorno à partida. As proteções de
   separação, bateria, inclinação, rádio e Lighthouse continuam durante o retorno;
4. no fim normal ou ao pedir **Pousar todos** durante a trajetória, os drones voltam aos pontos de decolagem.
   O planejador verifica a separação horizontal de 35 cm ao longo de todo o retorno e refaz o trecho de ida
   em ordem inversa se o atalho cruzar as rotas. A descida vertical começa quando todos se estabilizam sobre
   os pontos de partida, com erro horizontal de até 4 cm. Se o retorno não puder ser feito com segurança,
   a formação usa o pouso de contingência. Fechar o painel também aciona esse pouso diretamente.

No painel Rust, a aba dedicada **Formação** (seletor `Operação | Formação` na barra superior) concentra toda a edição
e pré-visualização:

- **Execução multidrone:** selecione **3 drones juntos** para exigir os três conectados e livres. Depois do pré-voo
  de todos, o painel inicia uma única formação e a ponte envia os comandos individuais de decolagem em paralelo.
  O pré-voo reaproveita o teste de hélices aprovado de cada drone na conexão atual. Em **Operação → Hélices**
  é possível executar ou repetir esse teste manualmente. A bateria sob carga é checada a cada pré-voo de formação.
- **Geometria da formação:** por padrão, **Posição inicial** mantém os deslocamentos medidos no solo e inicia cada
  rota sobre o ponto de decolagem do próprio drone. A prévia indica o par quando a separação no solo é menor que
  35 cm. Para mudar a disposição em voo, selecione `Triângulo`, `Em V`, `Linha X` ou `Linha Y` e ajuste
  o espaçamento (35 a 90 cm) e a rotação em Z. A altura de voo é ajustável entre 30 e 70 cm.
- **Controle de posição.** O computador planeja e supervisiona. As posições medidas alimentam a supervisão e o
  planejamento da volta. Os setpoints seguem os pontos planejados, sem correção de consenso ou repulsão no PC.
  A separação mínima no plano é de 35 cm para as referências. Abaixo de 25 cm medidos, todos recebem pedido de
  pouso (distância 3D na ida, horizontal na volta). Se a posição ficar indisponível e a supervisão pedir descida
  às cegas, a formação usa um setpoint de velocidade vertical no firmware, com prazo e limites de inclinação.
- **Trajetória e dimensões:** predefinidas (`Hover`, `Círculo`, `Oito`, `Waypoints`) com área livre X × Y até 2,5 m,
  escala da trajetória (10% a 100%) e velocidade. As rotas predefinidas giram em múltiplos de 90° para aproveitar
  a folga e são centralizadas na área, com uma transição a partir dos pontos de decolagem. O `Hover` fica sobre
  a partida. Em **Manobra**, as dimensões e o centro X/Y da área são ajustáveis nas coordenadas da sala.
  Em uma mesa redonda, configure um retângulo que caiba por inteiro no tampo. A trajetória **Personalizada**
  usa o editor de waypoints sincronizados da
  formação inteira (`ΔX`, `ΔY`, `ΔZ` e rotação `Δψ`) e modelos prontos (`Ida e volta`, `Quadrado`, `Giro 90°`).
- **Pré-visualização 3D animada:** mostra a área livre, a folga de borda, o caminho do centroide, as trilhas de cada
  drone, os marcadores de waypoints e os drones-fantasma com o polígono da formação em movimento (`Pré-visualizar` /
  `Pausar`, linha do tempo `0%–100%`, duração, distância mínima prevista e alertas de validação).

O CSV `formacao_*_firmware_*.csv` fica em `out/voo_sim/` ou `out/voo_real/`. Registra trajetória e retorno,
com tempo nominal em segundos desde o início da fase, posição, referência e velocidade estimada de cada drone.
`enviado=1` indica que o PC enviou todos os setpoints do ciclo. Uma interrupção pode deixar o último ciclo
com `enviado=0`. As métricas incluem as duas fases e a amostra que motivou a interrupção.

A ponte anota no arquivo de sessão as mudanças de `bsActive`, estado e sincronismo do Lighthouse,
supervisor e falha de telemetria observadas a 20 Hz, inclusive no pouso. As linhas de diagnóstico
incluem o tempo do drone, os intervalos observados com zero e menos de duas estações e a idade da pose e do bloco Lighthouse
no PC. Usam os mesmos pacotes recebidos durante a operação. O painel mostra separadamente os bits
de travamento, tombamento e acidente. Esses bits não identificam a causa do bloqueio.

Cada drone tem a sua física num processo à parte (`flight.sim.crazysim.SimuladorEmProcesso`): numa só, com 2 ou 3
drones, ela fica abaixo do tempo real e o firmware perde o controle. O preço: sem downwash e sem colisão entre os
drones na simulação. O programa avisa se a física atrasou (o voo simulado não vale).

## Painel dos 3 drones (GPUI)

```bash
cargo run --release --manifest-path flight/panel/Cargo.toml -- --sim
```

Sem `--sim`, os drones reais do `config.toml` (cada um é conectado no cartão), cada um pelo enlace que houver: quem
estiver num cabo USB vai pelo cabo, os três se for o caso, e a troca é na hora (tirar e pôr o cabo de um drone
conectado o reconecta sozinho) (o painel mostra "Cabo USB"; serve para ver bateria e carga, não para
voar), os outros pelo Crazyradio (`enlace.py`). O número em `radio://N/...` escolhe o dongle USB: no `config.toml`
o cf1 e o cf3 usam o dongle 0 e o cf2 o dongle 1, então é preciso ter os dois Crazyradios ligados (senão o cf2 não
conecta); com um só dongle, volte o cf2 para `radio://0/...`. `--demo` roda sem Python, com drones
fictícios. O painel abre a ponte (`python -m flight ponte`), que é dona dos drones: o pré-voo, o envelope e o pouso
são os mesmos do `voar`. Os três drones ficam visíveis ao mesmo tempo, cada um num cartão com bateria (marcas no
mínimo em solo e no crítico), posição, atitude, estações Lighthouse vistas e taxas, supervisor e a miniatura do
modelo na atitude estimada. Cada cartão tem Conectar, Pré-voo, Hélices, Decolar (altura entre 0,2 e 0,7 m),
o jog ±X/±Y/±Z de 5 ou 10 cm em voo (limitado a 20 cm do ponto de decolagem), Pousar e Cortar. Na barra de cima:
Ler baterias, Pousar todos (Espaço) e CORTAR TODOS. "Sem conferência" e "Sem bateria" afrouxam o pré-voo e ficam
em âmbar enquanto ligados.

Com 2 ou 3 drones conectados, a faixa abaixo do mapa na aba **Operação** mostra o resumo da formação ativa com o
atalho **Editar formação** e o botão **Voar formação**; a aba dedicada **Formação** (seletor na barra superior, ou
`--aba formacao`) reúne todos os controles de geometria, trajetória/waypoints, área livre e a pré-visualização 3D animada. Durante o voo ela mostra a
fase, o tempo, o erro de cada drone e a menor distância instantânea, os cartões ficam em "Formação" (sem jog) e o
mapa desenha o caminho da referência, a referência atual e o polígono da formação; no fim, o erro RMS de cada drone,
o erro da geometria e a menor distância.

**Mapa da sala** (barra de cima; âmbar quando falta conferir com trena) abre a geometria e a conferência no
painel, com os mesmos procedimentos de `geometria`, `geometria --simples` e `conferir`: o passo atual aparece
grande, com Medir/Terminar/Gravar (ou a altura da caixa, digitada), e Cancelar não grava nada. Um drone com outro
mapa ganha "Mapa ≠ sala" no cartão; escolhido na janela, "Copiar o mapa da sala" grava o mapa nele e lê de volta.
Funciona pelo cabo USB também (no cabo o drone mede; só não voa).

O mapa 3D desenha a sala com as estações do `mapa_sala.yaml` (campo de visão de 150° × 110°), os drones com o modelo
do Crazyflie 2 do MuJoCo Menagerie (`flight/sim/models/bitcraze_crazyflie_2`), o rastro, o alvo e as linhas de
visada de cada estação (cheia quando o drone a vê). Arrastar gira, botão direito ou Shift desloca, a roda aproxima.

Depois que um voo real pousa, a ponte monitora o rádio que servia os drones: se o Crazyradio falhar (erro de
USB/I/O ou dongle some) ou todas as ligações de rádio caírem, o worker tenta um reset USB best-effort só naquele
dongle antes de liberar o handle, a ponte grava o incidente em `out/voo_real/incidentes_radio.log` (com hora, motivo,
drones/URIs e a sessão), anota no registro do painel e reinicia a ponte automaticamente. A presença dos dongles
(`radio_presente` e `radios`) é inspecionada por dispositivo — uma falha no dongle 0 não esconde o dongle 1 — e
enviada no protocolo para o painel aguardar o rádio voltar antes de reconectar. Durante o voo não reinicia.

Fechar a janela manda a ponte pousar quem voa e fechar (até 15 s); se a ponte cair, uma faixa vermelha avisa.
Se o painel cair, a ponte pousa sozinha (stdin fechado). `--sim --roteiro --relaxado` decola os 3 drones, mexe e
pousa pelos mesmos caminhos dos botões (teste da interface contra o CrazySim); `--sim --relaxado --formacao circulo`
conecta os 3 e voa a formação; `--mapa abrir|geometria|simples|conferir` abre a janela do mapa no primeiro drone
conectado e começa o procedimento; `--ideal` tira vento, turbulência e variação de massa do CrazySim;
`--foto <png> --foto-em <s>` fotografa a janela e fecha (`<s>` negativo: fração da trajetória de formação).

A biblioteca Rust da Bitcraze (`crazyflie-lib`, 0.9) foi avaliada: ela só fala `radio://` e `usb://` (o CrazySim
usa `udp://`) e não tem o envelope de voo deste programa; por isso o painel conversa com a ponte em Python.

