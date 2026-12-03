# MEIA: negociação multiagente sensível à capacidade

Base da dissertação do MEIA (ISEP). O pedido original está em [PROMPT.md](PROMPT.md). Primeira iteração, feita em 2026-11-25: o diagnóstico e a Fase B (negociação abstrata, sem física).

## Como rodar (verificado em 2026-11-25, Python 3.12, a partir da raiz do repositório)

```bash
uv run python -m unittest discover -s MEIA/tests -t .
uv run python -m MEIA
```

O segundo comando grava `MEIA/results/fase_b.json` (parâmetros, versão git, P(t) e eventos de cada corrida) e `MEIA/results/fase_b.png`.

## 1. Diagnóstico do repositório

Factos verificados nos ficheiros:

| Item | Onde | Estado |
|---|---|---|
| CrazySim | `simulador/crazysim.py` | Usado como biblioteca, sem patches, no commit `3ec8b55` fixado, instalado em `~/.cache/crazysim-uv`. Firmware SITL `cf2` compilado para PC; física MuJoCo, modelo `cf2x_L250`. |
| Firmware ↔ física | `simulador/crazysim.py` (`Simulador`) | Um processo `cf2` por drone (porta 19950); o laço de física `_laco` é nosso, a 1 kHz, e aplica as perturbações. |
| Comando e telemetria | `simulador/crazysim.py` (`voar`) | cflib em `udp://127.0.0.1:19850`. `LogConfig` para telemetria, high-level commander para decolar e pousar, setpoint roll/pitch/yawrate/thrust da malha externa a 50 Hz. |
| Multi-drone | `CrazySimMuJoCo(spawn_positions=[...])` do upstream | Suportado pelo upstream (o README dele diz que a porta incrementa por drone: 19850, 19851, …). O nosso `Simulador` só cria **um** drone (`spawn_positions=[(0.0, 0.0)]`) e recusa abrir se já houver um `cf2` a correr. |
| LQR / trajetória | `simulador/modelo.py` (`dlqr`, `trajetoria`, `referencia`), `simulador/malha_externa.py` (`MalhaExterna`) | Implementado e validado no documento de trajetória (hover, degrau, círculo, oito, waypoints). |
| Perturbações | `simulador/crazysim.py` (`TESTES`) | Empurrão, vento constante, turbulência Dryden e massa +10 % (troca `MotorParams.mass`). Não há injeção de perda de eficiência do empuxo; o caminho natural é trocar parâmetros de `MotorParams`, como já se faz com a massa. |
| Formação, planicidade diferencial | — | Não existem no código. |
| Voo real | `estagio/` | Existe. **O MEIA não o usa**: aqui só simulação. |

Conclusão da Fase A: hover, trajetórias, pouso e telemetria de um drone já estão validados pelo `simulador/` (documento de trajetória). Não voltei a correr o CrazySim nesta iteração.

Q̂ do modelo (`q_hat_modelo()`, a partir de `simulador/malha_externa.py`): PWM_hover = 42726, Q̂ = g·60000/42726 = **13,78 m/s²**. Vem do mapa PWM → empuxo linear do modelo, não de uma medição, e não está validado.

## 2. O que foi feito (Fase B)

| Ficheiro | Conteúdo |
|---|---|
| `modelo.py` | `Funcao`, `Capacidade` (real/oracle, estimada, conservadora), `Pesos`, Q̂, Q_req de trajetória, margem, admissibilidade, J_ij. |
| `negociacao.py` | `Agente` com estado local (id, capacidade, posição, função atual, lances, y, z, caixa de mensagens, estado). CBAA com rondas leilão/consenso, troca de mensagens por grafo de vizinhos, perda de mensagens com semente, desempate determinístico. Pontuações `pontuacao_cbaa` (sem capacidade) e `pontuacao_ca` (CA-CBAA). |
| `metodos.py` | Interface comum dos 5 métodos: rígida, heurística, Húngaro (mesmo J_ij e a mesma admissibilidade), CBAA, CA-CBAA. |
| `experimento.py` | Gatilho de renegociação com e sem histerese, P(t), R, cenários, gravação dos resultados, figura. |
| `tests/test_negociacao.py` | 23 testes: cenário do PROMPT, conflito, empate, ausência de solução viável, perda de comunicação (total e parcial), histerese. |

### Decisões de engenharia (não são resultados)

- **Lance do CA-CBAA:** `(−nº de funções admissíveis, 1/(1+J_ij), −ordem)`. Só se licitam funções com M_ij ≥ δ. O primeiro termo dá prioridade a quem tem menos opções. Sem ele, o leilão guloso falha no cenário do PROMPT: o A3 fica com F3 (a maior margem) e o A1 degradado fica sem função. É uma hipótese; não há garantia de que encontre sempre uma atribuição completa quando ela existe.
- **Fim da negociação:** o estado local de todos fica parado durante N rondas seguidas (N = nº de agentes). Quem verifica é o observador, para medir; não entra na decisão.
- **Estado seguro sem consenso:** ninguém troca de função, e quem ficou inadmissível sai da missão (pouso).
- **Histerese:** dispara se a margem mínima < 0,5 m/s², rearma quando passa de 0,8, com intervalo mínimo de 1 s. A inviabilidade (margem < δ) passa por cima. Só se avalia quando as capacidades mudaram desde a última negociação.
- **Critério de cumprimento (fixado antes):** a função está cumprida se tem um drone atribuído com capacidade **real** ≥ Q_req. As transições são instantâneas, porque ainda não há dinâmica.

## 3. Resultados obtidos (`uv run python -m MEIA`, commit `bcf5acb` + alterações locais)

Teste sintético de lógica, com os valores do PROMPT (A1 = 13,5, A2 = 11,8, A3 = 13,5; F1 = 12, F2 = 11, F3 = 9,81 m/s²; δ = 0,3). A capacidade do A1 cai em t = 5 s, T = 20 s, e o estimador é o oracle. **Não são dados de voo.**

| Cenário (A1 depois de 5 s) | rígida | heurística | Húngaro | CBAA | CA-CBAA |
|---|---|---|---|---|---|
| leve (13,0) | R = 1,00 | 1,00 | 1,00 | 1,00 | 1,00, sem renegociar |
| significativa (10,5) | 0,75 | 1,00 | 1,00 | 0,75 | **1,00**: A1→F3, A2→F2, A3→F1, 30 mensagens |
| crítica (9,0) | 0,75 | 0,75 | 0,75 | 0,75 | 0,75: estado `incompleta`, A1 sai |

O que os números mostram:

1. Os três comportamentos esperados aparecem: na leve não se renegocia; na significativa há troca de funções; na crítica não há atribuição completa e a missão é reduzida a 2 funções.
2. O CA-CBAA chega à mesma atribuição que o Húngaro centralizado na significativa. Neste cenário, a heurística simples também resolve: **o CA-CBAA não ganha da heurística nem do Húngaro**. A única vantagem medida é contra a rígida e o CBAA convencional.
3. Na crítica, todos os métodos têm o mesmo R. A diferença é de segurança e não aparece em R: a rígida e o CBAA mantêm o A1 numa função impossível (margem mínima −3,0 m/s²), enquanto o CA-CBAA, a heurística e o Húngaro tiram-no.
4. Ablação da histerese (leve): sem histerese, a heurística renegoceia e troca as **três** funções sem necessidade, porque ignora a atribuição atual. Os outros renegoceiam uma vez sem trocar (o CBAA e o CA-CBAA gastam 24 mensagens nisso).

## 4. Limitações

- Três agentes e um único degrau de degradação. Não há latência, só perda de mensagens, e esta só foi testada com perda total e com 30 %.
- R é igual entre métodos em vários cenários porque as transições são instantâneas; tempo de recuperação e erro RMS só fazem sentido na Fase C.
- Não está provado que o CA-CBAA converge para uma atribuição completa sempre que ela existe; é preciso procurar contraexemplos com mais agentes.
- Pesos α, β, γ e os limiares de histerese foram escolhidos à mão.

## 5. Pontos de integração com o CrazySim (Fase C)

1. **Vários drones:** um `Simulador` com `spawn_positions` de 3 drones, um `cf2` por porta (19950 + i) e um URI cflib por drone (19850 + i). É preciso estender `simulador/crazysim.py` sem partir o caso de um drone.
2. **Agente ↔ drone:** cada `Agente` lê a telemetria do seu drone (posição, PWM de hover) e manda a referência da função atribuída à `MalhaExterna` já existente.
3. **Degradação física (Fase D):** trocar `MotorParams` do drone (eficiência do empuxo), como `massa` já faz. É distinto da degradação virtual, que é só mudar `Capacidade.estimada`.
4. **Estimador:** Q̂ = g·PWM_lim/PWM_hover a partir do PWM de hover logado, para substituir o oracle.

## 6. Fase C: 3 drones no CrazySim (2026-11-25)

```bash
uv run python -m MEIA.crazysim_multi hover
```
```bash
uv run python -m MEIA.crazysim_multi degradacao
```

Os comandos precisam do CrazySim instalado (veja `simulador/`) e de que não haja outro `cf2` a correr. Cada um grava o CSV do voo em `out/meia/` e o resumo e a figura em `MEIA/results/fase_c_<cenário>.{json,png}`.

| Ficheiro | O que faz |
|---|---|
| `crazysim_multi.py` | Sobe um `cf2` por drone (portas 19950 a 19952) e uma física MuJoCo partilhada com efeito solo e downwash; liga cada drone pelo cflib (`udp://127.0.0.1:19850+i`); corre a missão. Reaproveita `simulador/crazysim.py` e `simulador/malha_externa.py` sem os alterar. |
| `transicao.py` | Transforma a nova atribuição em referências de voo e verifica a separação prevista. É uma etapa separada da decisão. |
| `tests/test_transicao.py` | 4 testes: a troca por faixas respeita a separação, a linha reta é recusada, cada drone chega ao destino e a inclinação fica abaixo do limite. |

A cadeia em cada passo da malha (50 Hz) é: capacidade comunicada → `Gatilho` (com histerese) → CA-CBAA → `planear` → separação prevista ≥ `D_MIN` (0,4 m)? → executar. Se a separação não chega ou não há consenso, nada se executa e todos mantêm o lugar atual (estado seguro). No plano, quem troca de lugar sai por uma faixa lateral própria (y = ±0,6 m), anda em x nessa faixa e volta ao lugar novo; cada trecho é de 7.ª ordem e dura 2,5 s.

Critério de cumprimento (fixado antes): a função está cumprida se o drone atribuído a ela está a menos de 10 cm do lugar, medido pela pose verdadeira.

### Resultados (simulação, uma execução de cada)

Estes números são da primeira versão do plano de transição. A versão da secção 9 ainda não foi voada neste cenário.

| Medida | hover | degradacao |
|---|---|---|
| Atribuição | A1→F1, A2→F2, A3→F3 | inicial igual; em t = 5,00 s passa a A1→F3, A2→F2, A3→F1 |
| Negociação em voo | — | `inviabilidade`, completa, 5 rondas, 30 mensagens, 0,12 ms de cálculo |
| Separação prevista / medida | — / 1,00 m | 0,60 m / 0,59 m |
| R (hover 10 s; degradacao 20 s) | 1,00 | 0,78 |
| Tempo de recuperação (P volta a 1) | — | 6,76 s |
| Erro RMS (A1, A2, A3) | 2,3 / 2,7 / 2,4 cm | 4,1 / 2,2 / 3,8 cm |
| Erro máximo | 7,7 cm | 10,9 cm (A3, na transição) |
| Q̂ medido em hover | 13,79 / 13,79 / 13,80 m/s² | 13,79 / 13,79 / 13,81 m/s² |

Cenário `degradacao`: usa as capacidades e exigências **sintéticas** da Fase B (A1 = 13,5, A2 = 11,8, A3 = 13,5; F1 = 12, F2 = 11, F3 = 9,81 m/s²). Em t = 5 s, a capacidade **comunicada** do A1 cai para 10,5 m/s². É degradação **virtual** (tipo 1 do PROMPT): o drone simulado continua com o mesmo empuxo.

O que os números mostram:

1. A cadeia toda funciona em voo: deteção no próprio passo (t = 5,00 s), consenso, plano verificado e troca A1↔A3 sem colisão, com 0,59 m de distância mínima.
2. **Com degradação só virtual, realocar piora R** (0,78 contra 1,00 da formação rígida, que mantém todos parados). O drone não perdeu empuxo, e a transição deixa duas funções por cumprir durante 6,8 s. A vantagem da realocação só pode aparecer com degradação física (Fase D), em que o drone degradado deixa de conseguir cumprir a função.
3. O Q̂ do voo concorda com o do modelo (13,78) porque vem do mesmo mapa PWM → empuxo linear que o firmware usa. Isso ainda não valida o estimador.

Limites desta etapa:

- Uma execução de cada cenário, sem repetições nem sementes da física.
- A separação é verificada sobre as **referências**; a distância medida (0,59 m) confirmou-a só neste voo.
- A duração da transição (8,5 s) está repetida em `_guardar`, para excluir a transição do cálculo do Q̂.
- O laço de física em Python atrasou até 37 ms num passo na primeira execução (4 ms na de degradação). O fator de tempo real médio não foi medido.

## 7. Ver a simulação

Qualquer cenário aceita `--ver`, que abre o visualizador do MuJoCo:

```bash
uv run python -m MEIA.crazysim_multi fisica --ver
```

- Mostra o rasto de cada drone (A1 azul, A2 laranja, A3 verde) e, no canto, t, P(t), a função, a capacidade comunicada e o empuxo de cada drone.
- A janela abre depois de os 3 drones estarem ligados e ainda no chão. A câmara é livre (rato).
- A janela corre noutro processo (`janela.py`) e lê as posições por memória partilhada. Com o desenho na mesma thread ou no mesmo processo, a física atrasava até 1,3 s e o controlo piorava. No processo separado, o atraso máximo foi de 12 ms, e o resultado do voo foi igual ao do voo sem janela.

## 8. Fase D: perda física de empuxo (2026-11-25)

```bash
uv run python -m MEIA.crazysim_multi fisica
```
```bash
uv run python -m MEIA.crazysim_multi fisica rigida
```

- **Degradação física (tipo 3 do PROMPT):** a partir de t = 5 s, a força de cada rotor do A1 é multiplicada por 0,80. A multiplicação é feita depois do modelo de motor do upstream: à mesma rotação corresponde menos força, e o mapa PWM → rotação fica igual. O ficheiro do CrazySim não é alterado.
- **Capacidade dada aos agentes:** o oracle, 0,80 × Q̂ do modelo = 11,02 m/s². O estimador ainda não entra na decisão.
- **Funções físicas:** cada uma é um sobe-desce vertical de ±0,3 m em volta do lugar, com período de 2,0 s (F1) e 2,6 s (F2); F3 é hover. As exigências são calculadas da referência (`exigencia`): F1 = 13,21, F2 = 11,62, F3 = 9,81 m/s².
- Com 11,02 m/s², o A1 só é admissível em F3. Os drones intactos (13,78) podem fazer tudo.

### Resultados (simulação, uma execução de cada)

| Medida | CA-CBAA (primeira versão da transição; a final está na secção 9) | rígida |
|---|---|---|
| Renegociação | t = 5,00 s, `inviabilidade` → A1→F3, A2→F2, A3→F1, 5 rondas, 30 mensagens | — |
| Separação prevista / medida | 0,64 m / 0,61 m | — / 1,00 m |
| Desfecho | missão completa (20 s) | **A1 afunda e o voo aborta** em t = 6,3 s (altura 0,25 m) |
| R (sobre os 20 s previstos) | **0,72** | **0,30** |
| Tempo de recuperação | 8,5 s (a duração da transição) | não recupera |
| Saturação do PWM do A1 | 15 % do tempo | 33 % do tempo voado |
| Q̂ do A1 medido depois da degradação | 11,02 m/s² (oracle 11,02) | — (abortou antes da janela de medida) |

O que os números mostram:

1. Com perda física de empuxo, realocar faz diferença: a formação rígida perde o A1 em menos de 2 s, e o CA-CBAA mantém a missão inteira, depois de 8,5 s de transição.
2. **Achado de segurança:** na primeira versão, durante a transição, o A1 degradado caiu até z = 0,37 m, perto do limite de abort de 0,15 m. A transição começava quando o A1 estava a descer depressa na oscilação de F1, e o plano não era verificado contra a capacidade de quem se move. A correção está na secção 9.
3. **O estimador funciona em hover:** Q̂ = g·60000/PWM médio, fora das transições, deu 11,02 m/s² para o A1 degradado, igual ao oracle. Antes da degradação, porém, deu 14,8 m/s² para o A1 em F1, quando o certo é 13,78. Com o PWM a saturar na oscilação, a média fica baixa. O estimador só serve com o drone em hover ou a oscilar sem saturar.
4. A rígida abortou em instantes diferentes nas duas execuções (8,2 s e 6,3 s). Os números de uma única execução variam; ainda não há repetições.

Limites:

- Uma ou duas execuções por caso, sem sementes da física. O ruído dos sensores do CrazySim é aleatório.
- No abort, todos pousam e a missão acaba; depois disso, P = 0 até ao fim previsto, para nada sair do denominador.
- O oracle passa a capacidade nova aos agentes no mesmo passo da degradação. Um estimador real vai demorar a detetá-la.

## 9. Transição do drone degradado (correção, 2026-11-25)

O que mudou em `transicao.py`:

- **Estado medido:** quem se move parte da posição e da velocidade medidas, não da referência.
- **Trecho 1, segurar:** o drone segura a posição medida durante |v|/a_disp + 1 s, em que a_disp = capacidade − g (a reserva δ pode ser usada para parar). Depois disso vêm a faixa lateral e o lugar novo.
- **Verificação nova:** o plano só é executado se, para cada drone que se move, o Q_req do plano (depois do trecho 1) for ≤ capacidade − δ e o plano não descer abaixo de 0,3 m. `info["queda_minima"]` regista a cota física |v_z|²/(2·a_disp).
- 4 testes novos (30 no total).

Tentativas, todas no CrazySim com o cenário `fisica`:

| Trecho 1 | z mínimo do A1 | Erro máximo do A1 depois de parar | R | Recuperação |
|---|---|---|---|---|
| original (referência salta para o ponto, sem verificação) | 0,37 m | 63 cm (5 a 13,5 s, 30 % saturado) | 0,72 | 8,5 s |
| travagem suave a 90 % da aceleração disponível sem δ | 0,25 m | 16 cm | 0,59 | 12,2 s |
| travagem a 90 %, com a reserva δ | 0,23 m | 27 cm | 0,60 | 11,9 s |
| travagem a 100 % | 0,28 m | 29 cm | 0,61 | 11,8 s |
| **segurar a posição medida (final)** | **0,35 m** | **9,8 cm (8 a 20 s, 1 % saturado)** | **0,66** | **10,3 s** |

O que isto mostra:

1. **A queda não se evita com planeamento.** Quando o empuxo cai, o A1 está a descer a cerca de 0,94 m/s e só tem 1,2 m/s² para travar; o motor ainda demora a responder. A cota sem esse atraso é de 0,43 m (`queda_minima`), e com ele a queda medida foi de 0,63 m. Qualquer referência que aceite descer deixa o drone cair mais, porque a malha só usa o empuxo máximo quando a referência fica acima dele.
2. **O que a correção melhora:** depois de parar, o A1 faz a troca sem saturar (erro ≤ 9,8 cm, contra 63 cm), e o plano é recusado se não couber na capacidade de quem se move.
3. **Custo:** a transição fica 1,8 s mais longa, e R desce de 0,72 para 0,66. A rígida continua a perder o drone (R = 0,30).
4. Proteção que falta: evitar a queda exige margem **antes** da falha. Por exemplo, a admissibilidade de uma função pode incluir a altura que o drone perderia se ficasse degradado no pior instante (`queda_minima` + atraso do motor).

Limites: uma execução de cada linha da tabela. Se o plano for recusado, o estado seguro mantém o drone degradado na sua função, o que para ele é pior. O estado seguro devia ser segurar a posição e largar a função.

## 10. Estimador de capacidade (2026-11-25)

```bash
uv run python -m MEIA.crazysim_multi fisica --estimador
```

`estimacao.py`: cada agente estima a própria capacidade a partir da sua telemetria (PWM comandado, v_z e atitude medidas), sobre uma janela de 3 s:

  Q̂ = PWM_lim · (g + Δv_z/T) / média(PWM · cosφ · cosθ)

- O termo Δv_z/T corrige a aceleração média, por isso a estimativa não exige hover. A estimativa antiga (só a média do PWM) dava 14,8 para o A1 intacto em F1; esta dá 13,72.
- A estimativa publicada aos outros agentes só muda quando todas as janelas dos últimos 0,6 s se afastam mais de 0,3 m/s² do valor publicado. O novo valor é a mediana dessas janelas.
- A capacidade conservadora é a publicada menos 0,1 m/s².
- Os estimadores correm em todas as missões. Só decidem com `--estimador`; nos outros voos servem para comparar com o oracle.
- 5 testes novos (36 no total): sem viés em oscilação, correção da inclinação, queda curta ignorada, falha persistente publicada em menos de 2 s.

### Escolha da janela (offline, nos 6 voos `fisica` gravados)

| Janela | Desvio-padrão (hover / oscilação) | Maior queda falsa abaixo de 13,51 (A1 intacto em F1) | Falha real confirmada (0,5 s) |
|---|---|---|---|
| 1 s | 0,04 a 0,19 / 0,27 a 0,85 | 1,00 s | 0,50 a 0,56 s |
| 2 s | 0,01 a 0,05 / 0,05 a 0,19 | 0,46 s | 0,58 a 0,66 s |
| 3 s (escolhida) | — | 0,40 s | 0,54 a 0,56 s |

Com o drone intacto, a margem de F1 (13,78 − 13,21 = 0,57) é da mesma ordem do ruído da estimativa. Sem a confirmação de persistência, haveria alarmes falsos.

### Voo com o estimador a decidir (execução limpa, atraso da física 3 ms)

| Instante | O que aconteceu |
|---|---|
| 5,00 s | o empuxo do A1 cai para 80 % (oracle 11,02) |
| 5,66 s | o A1 publica **13,05**. A falha foi detetada em 0,66 s, mas o valor é otimista: a janela de 3 s ainda tem amostras de antes da falha |
| 5,68 s | `inviabilidade` → **A1→F2**, A2→F1, A3→F3. Com 13,05, o A1 parece capaz de F2 (11,62), mas na realidade não é |
| 6,22 / 7,12 s | o A1 publica 12,55 e depois 11,86 |
| 7,14 s | `inviabilidade` **durante a transição** → replaneamento a partir do estado medido: A1→F3, A2→F2, A3→F1 (3 drones a mover-se, separação prevista 0,48 m) |
| 9,02 s | o A1 publica 11,01 (oracle 11,02) |

| Medida | Oracle | Estimador | Rígida |
|---|---|---|---|
| R | 0,66 | **0,34** | 0,30 |
| Deteção da falha | imediata | 0,66 s | — |
| Realocações | 1 | 2 (a primeira errada) | 0 |
| Distância mínima | 0,62 m | 0,48 m | 1,00 m |
| Q̂ final do A1 | — | 11,01 (erro 0,01) | — |
| Missão completa no fim | sim (10,3 s) | não, aos 20 s ainda em transição | não (abortou) |

O que isto mostra:

1. **O estimador converge bem** (11,01 contra 11,02) e deteta em 0,66 s, mas **o primeiro valor publicado é otimista**. Negociar com esse valor manda o drone degradado para uma função que ele não consegue fazer. A segunda transição custa quase tudo o que a realocação ganhava: R = 0,34 contra 0,30 da rígida.
2. **Mudança necessária na missão:** antes, o gatilho ficava bloqueado durante uma transição, e na primeira tentativa a correção só veio aos 17,8 s. Agora a inviabilidade pode interromper a transição e replanear a partir do estado medido.
3. **Falso positivo com soluços de tempo real:** numa execução com um atraso de 111 ms da física, o A1 e o A2 saturaram por volta de t = 3 s. O estimador do A2, que não tinha falha, publicou 12,87. O estimador não distingue perda de capacidade de uma perturbação que satura o motor. Nessa execução, o A1 caiu até 0,15 m e o voo abortou (R = 0,24).

Corrigido nesta etapa: um plano sem drones a mover (renegociação por `margem baixa` que mantém tudo) fazia `planear` falhar; e o arranque passou a repetir até 3 vezes quando o cflib não chega a um firmware, uma falha intermitente sem nada nos logs.

### Segurar e esperar a janela (`--esperar`)

```bash
uv run python -m MEIA.crazysim_multi fisica --estimador --esperar
```

- Quando um agente publica uma queda maior que a banda, larga a função e segura o centro do seu lugar.
- Durante 3 s (uma janela inteira de dados de depois da queda), os outros agentes continuam a ver o valor antigo.
- Ao fim dos 3 s, ele comunica a janela, e só então se negoceia.

| Medida | Oracle | Estimador, reação imediata | **Estimador, segurar e esperar** | Rígida |
|---|---|---|---|---|
| R | 0,66 | 0,34 | **0,63** | 0,30 |
| Q̂ usado na decisão | 11,02 (exato) | 13,05 (otimista) | 10,93 | — |
| Realocações | 1 | 2 (a 1.ª errada) | **1, certa** (aos 8,66 s) | 0 |
| A1 → | F3 | F2, depois F3 | F3 | F1 (aborta) |
| z mínimo do A1 | 0,35 m | 0,28 m | 0,31 m | 0,25 m e abort |
| Distância mínima | 0,62 m | 0,48 m | 0,62 m | 1,00 m |

O que isto mostra:

1. **Esperar 3 s por uma estimativa limpa é melhor que reagir já com uma estimativa otimista:** R vai de 0,34 para 0,63, perto do oracle (0,66), que sabe a capacidade no próprio instante da falha.
2. **O ponto onde segurar importa.** Na primeira versão, o drone segurou a posição medida na deteção, quando já estava a cair. Ficou baixo (0,30 m), teve de subir antes da transição e deu R = 0,57. Segurar no centro do lugar faz a malha travar a queda com o empuxo máximo, e a transição começa à altura certa.
3. A queda do A1 (≈ 0,3 m de altura mínima) é a mesma em todas as versões: vem da física (secção 9), não da decisão.
4. `t_recuperacao_s` aparece vazio: por esse critério, a missão só conta como recuperada se P = 1 do fim da transição até ao último segundo, e o A3 em F1 (margem de 0,57 m/s²) às vezes passa dos 10 cm.

Limites: uma execução de cada versão, a última com a janela aberta (atraso da física 29 ms). A espera de 3 s está ligada à janela do estimador e não foi otimizada.

## 11. Plano incremental

1. ~~Fase C: 3 drones no CrazySim, um agente por drone.~~ Feito: hover e renegociação em voo com degradação virtual.
2. ~~Fase D com oracle: degradação física e comparação com a rígida.~~ Feito (uma execução de cada).
3. ~~Transição verificada contra a capacidade de quem se move.~~ Feito. Falta: o estado seguro de um drone degradado deve ser segurar a posição e largar a função, e não manter a função; e margem de altura na admissibilidade.
4. ~~Estimador por telemetria no lugar do oracle, com segurar e esperar.~~ Feito (uma execução de cada). Falta: separar a saturação por perturbação da perda de eficiência (falso positivo com atrasos da física); otimizar a espera; o critério de recuperação.
5. Repetições (≥ 10 por caso) para ter variância; cenários de latência e de oscilação da estimativa; depois 6 a 20 agentes.
