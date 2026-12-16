# Protocolo painel ↔ ponte

O painel (Rust, GPUI) abre `uv run python -m estagio ponte [--sim] [--ideal]` na raiz do repositório e conversa por linhas
JSON: comandos no stdin da ponte, eventos no stdout. O stderr da ponte é só texto (cflib, avisos) e o painel o
mostra no registro. A ponte é dona dos drones: o pré-voo, o envelope e o pouso são os de `estagio/voo.py`.

Unidades SI; ângulos em rad. `att = [φ, θ, ψ]`, θ > 0 nariz para baixo (como `Drone.atitude`); a rotação do corpo
para o mundo é Rz(ψ) Ry(θ) Rx(φ).

Se o stdin fecha (o painel caiu), a ponte pousa quem estiver voando e encerra.

## Eventos (ponte → painel)

```json
{"ev": "pronto", "modo": "sim", "trajetorias": ["hover", "circulo", "oito", "waypoints"], "drones": [{"nome": "cf1", "uri": "udp://127.0.0.1:19850"}],
 "radio_presente": null, "radios": [],
 "limites_formacao": {"area": [1.5, 1.5], "area_min": 0.30, "area_max": 2.5, "folga_borda": 0.15,
                      "altura": 0.50, "altura_min": 0.30, "altura_max": 0.70,
                      "espacamento": 0.50, "espacamento_min": 0.35, "espacamento_max": 0.90,
                      "d_seg": 0.35, "distancia_min": 0.25, "controle": "posicao_firmware",
                      "formas": ["posicao_inicial", "triangulo", "v", "linha_x", "linha_y"]},
 "limites": {"altura": 0.5, "altura_min": 0.2, "altura_max": 0.7, "desvio_max": 0.2,
             "bateria_min": 3.8, "bateria_critica": 3.15}}
{"ev": "estacoes", "estacoes": [{"id": 0, "origem": [0.68, 0.72, 2.63], "rot": [[1,0,0],[0,1,0],[0,0,1]]}]}
{"ev": "estado", "t": 12.3, "radio_presente": true, "radios": ["000000001234"], "drones": [{"nome": "cf1", "conectado": true, "tarefa": null, "voando": false,
  "pos": [0,0,0], "vel": [0,0,0], "att": [0,0,0], "alvo": null, "vbat": 4.05, "pm": 0,
  "estacoes": 3, "taxas": [120, 118], "lh_status": 2, "supervisor": 9, "empuxo": 0,
  "motores": [0,0,0,0], "radio_ok": true}],
 "formacao": {"trajetoria": "circulo", "controle": "posicao_firmware", "forma": "triangulo",
              "fase": "trajetória", "drones": ["cf1", "cf2", "cf3"],
              "t": 7.8, "duracao": 13.0, "ref": [0.1, 0.4, 0.5], "erros": [0.12, 0.15, 0.11], "distancia_min": 49.5}}
{"ev": "referencia", "caminho": [[0.0, 0.0, 0.5], [0.05, 0.01, 0.5]]}
{"ev": "formacao", "trajetoria": "circulo", "controle": "posicao_firmware", "forma": "triangulo", "drones": ["cf1", "cf2", "cf3"],
 "rms": [17.5, 17.8, 17.8], "formacao_rms": 6.7, "formacao_max": 14.6, "distancia_min": 64.0,
 "amostras": 1500, "atraso_ms": 3.8, "arquivo": "out/voo_sim/formacao_3drones_triangulo_circulo_firmware_....csv"}
{"ev": "bateria", "drone": "cf2", "vbat": 3.92}
{"ev": "enlace", "drone": "cf1", "uri": "usb://0"}
{"ev": "mapa", "existe": true, "pendente": "o mapa tem 39 h (vale 12 h): refaça a geometria (ou confira com trena)",
 "conferido_em": "2026-12-06T01:55:04+00:00", "metodo": "geometria simples", "validade_h": 12, "eixo_x": 1.0,
 "distancia": 0.5}
{"ev": "reiniciar", "motivo": "Crazyradio 1 falhou depois do pouso: Input/Output Error",
 "arquivo": "out/voo_real/incidentes_radio.log", "drones": ["cf1", "cf2", "cf3"]}
{"ev": "log", "drone": "cf1", "nivel": "info", "texto": "Tudo certo para voar."}
{"ev": "fim"}
```

- `estado` sai a 20 Hz com todos os drones da configuração; um drone desconectado vem com `conectado: false` e
  os campos de telemetria `null`. Em `pronto` e `estado`, os campos opcionais `radio_presente` (`true`/`false` em
  drones reais, `null` em `--sim`) e `radios` (lista de seriais de Crazyradio detectados) informam a presença do
  dongle USB ao painel.
- `tarefa`: o que a ponte está fazendo com o drone (`"pré-voo"`, `"voo"`, `"conexão"`, ...) ou `null`.
- `estacoes`: máscara de bits das estações que o drone vê (bit 0 = estação 1).
- `alvo`: `[x, y, z]` do setpoint em voo, ou `null`.
- `pm`: `pm.state` do firmware (0 bateria, 1 carregando, 2 carregado, 3 bateria fraca).
- `nivel`: `info`, `aviso` ou `erro`.
- Drones reais: o enlace é automático (`estagio/enlace.py`). Cada drone que está num cabo USB (identificado pelo
  endereço de rádio da EEPROM) vai pelo seu `usb://N`, os outros pelo Crazyradio; vários podem estar em cabos.
  O `pronto` já sai com a URI escolhida; `enlace` avisa quando um drone muda de enlace. A ponte olha os cabos uma vez por
  segundo (pelo serial USB, que não muda de porta para porta): um drone que entra ou sai do cabo muda na hora, e um
  drone cuja ligação pelo cabo caiu porque o cabo saiu reconecta sozinho quando o cabo volta. No cabo o drone carrega (`pm` 1 ou 2) e o pré-voo recusa voar.
- `estado.formacao`: `null` fora da formação. `fase`: `pré-voo`, `decolagem`, `trajetória`, `retorno`, `pouso`, `fim`;
  `ref` é a referência do centroide; `erros`, o erro de posição de cada drone na trajetória e o erro horizontal
  até o ponto de partida no retorno (m), na ordem de `drones`.
  Após validar a rota, `centro_area` e `area` enviam o centro XYZ e as dimensões X × Y, em metros.
- `reiniciar`: só em drones reais, depois que um voo pousa. Se o Crazyradio falhar (erro de USB/I/O, dongle
  some do USB) ou todas as ligações de rádio dos drones monitorados caírem, a ponte registra o incidente em
  `out/voo_real/incidentes_radio.log` (e no arquivo da sessão), emite `reiniciar` com `motivo`, `arquivo` e os
  `drones` que estavam pelo rádio, e encerra com `fim`. O painel aplica cooldown (30 s) e limite na janela deslizante
  (máx. 3 reinícios automáticos em 10 min, zerado em reconexão/reinício manual); quando autoriza, reabre a ponte e só
  reconecta os drones se houver Crazyradio presente (`radio_presente != false`), exibindo aviso e aguardando com
  backoff escalonado (2 s → 30 s) quando o dongle estiver ausente. Durante o voo não dispara.
- `referencia`: envia o caminho amostrado do centroide para o mapa no início da trajetória e no início do retorno.
- `previaformacao`: responde a `previa_formacao` com `id`, `centro` da área, `partida` do centroide, `drones`, `trilhas` XYZ por drone (m),
  `centroide` (caminho do centroide), `waypoints` (marcas dos pontos da formação), `duracao` (s), `distancia_min` (cm),
  `area_usada` (`[dx, dy]` cm), `nominal` e `erro` (motivo da reprovação, quando houver).
- `formacao`: o resultado no fim do voo (`estagio.formacao.metricas`): erro RMS de rastreamento de cada drone, erro
  da geometria (RMS e máximo) e menor distância entre drones, em cm. Inclui a trajetória (distância 3D)
  e o retorno (distância horizontal), inclusive o ciclo que interrompeu cada fase. O campo `atraso_ms` é o maior atraso da física do
  CrazySim (`null` com drones reais). Acima de 50 ms o voo simulado não vale.

## Comandos (painel → ponte)

```json
{"cmd": "conectar", "drone": "cf1"}
{"cmd": "desconectar", "drone": "cf1"}
{"cmd": "baterias"}
{"cmd": "prevoo", "drone": "cf1", "sem_conferencia": false, "sem_bateria": false}
{"cmd": "helices", "drone": "cf1"}
{"cmd": "decolar", "drone": "cf1", "altura": 0.5, "sem_conferencia": false, "sem_bateria": false}
{"cmd": "mover", "drone": "cf1", "dx": 0.1, "dy": 0.0, "dz": 0.0}
{"cmd": "pousar", "drone": "cf1"}
{"cmd": "cortar", "drone": "cf1"}
{"cmd": "geometria", "drone": "cf1", "simples": false, "eixo_x": 1.0}
{"cmd": "conferir", "drone": "cf1"}
{"cmd": "copiar_mapa", "drone": "cf2"}
{"cmd": "responder", "drone": "cf1", "id": 3, "valor": ""}
{"cmd": "cancelar", "drone": "cf1"}
{"cmd": "formacao", "trajetoria": "circulo", "forma": "triangulo", "espacamento": 0.5,
 "rotacao": 0.0, "altura": 0.5, "escala": 1.0, "velocidade": 1.0,
 "sem_conferencia": false, "sem_bateria": false, "area": [1.5, 1.5]}
{"cmd": "previa_formacao", "id": 1, "trajetoria": "circulo", "forma": "v", "espacamento": 0.55, "rotacao": 15.0,
 "altura": 0.5, "escala": 0.8, "velocidade": 1.0, "area": [1.5, 1.5], "drones": ["cf1", "cf2", "cf3"]}
{"cmd": "formacao", "trajetoria": "personalizada", "forma": "v", "espacamento": 0.5,
 "rotacao": 0.0, "altura": 0.5, "escala": 1.0, "velocidade": 1.0,
 "sem_conferencia": false, "sem_bateria": false, "area": [1.8, 1.8],
 "drones": ["cf1", "cf2", "cf3"], "pontos_formacao": [[0.25, 0.0, 0.0, 30.0], [0.0, 0.0, 0.0, 0.0]]}
{"cmd": "pousar_todos"}
{"cmd": "cortar_todos"}
{"cmd": "sair"}
```

- `prevoo`, `decolar` e `formacao` aceitam `pular_checagens`, uma lista opcional com
  `bateria`, `mapa`, `conferencia`, `helices`, `carga`, `kalman`, `estacoes`, `pose`, `supervisor`.
  O CrazySim ignora diagnósticos de solo e prepara o estimador. Armar, telemetria de posição e proteções em voo
  continuam obrigatórios. No voo individual real, `testar_helices: true` habilita os testes com motores
  selecionados no menu. O comando `prevoo` é executado com motores parados.
- `decolar`: pré-voo, decolagem e hover pelo firmware até `pousar` (o envelope de `voo.hover` vale o tempo todo).
- `mover`: desloca o alvo do hover; a ponte limita o alvo ao envelope (`desvio_max` do ponto de decolagem,
  altura entre `altura_min` e `altura_max`) e avisa no registro quando limitou.
- `geometria`, `conferir`, `copiar_mapa`: os procedimentos de `estagio/mapa.py` (geometria da Bitcraze com
  `eixo_x`, ou `simples`; conferência com trena; cópia do `mapa_sala.yaml` para o drone, com leitura de volta).
  Cada pergunta que eles fariam no terminal vira `estado.drones[].pergunta`
  (`{"id", "texto", "opcoes": [{"valor", "rotulo", "primario"}], "numero"}`), e o painel responde com `responder`
  (o `id` do passo; `valor` como no terminal: `""` mede, `"f"` termina, `"s"` grava, a altura da caixa em cm).
  `cancelar` interrompe no próximo passo, sem gravar nada. No CrazySim o simulador põe o drone em cada ponto e
  não há perguntas. `estado.drones[].mapa` lista o que difere do mapa da sala (`[]` = igual); `mapa` sai no
  início e quando o mapa da sala ou a conferência mudam.
- `formacao`: os drones conectados e livres (2 ou 3, na ordem da configuração) voam `estagio.formacao.voar`
  com setpoints de posição e guinada para o firmware, na ida e no retorno. Comandos antigos com ajustes
  de malha externa são recusados. A trajetória usa a geometria
  `forma` (`posicao_inicial`, `triangulo`, `v`, `linha_x`, `linha_y`), `espacamento`, `rotacao` e `altura`.
  Em `posicao_inicial`, os deslocamentos horizontais vêm do solo medido. Durante o voo a `tarefa`
  deles é `"formação"` e `mover` é recusado; `pousar` de qualquer um pousa todos; `cortar` corta só aquele e pousa os
  outros. `area` dá as dimensões X/Y em metros. `centro_area`, quando informado, dá o centro X/Y nas coordenadas
  da sala, em metros. Sem ele, vale o centroide de decolagem. `escala` ajusta o
  tamanho das trajetórias predefinidas (0,1 a 1,0); `velocidade` ajusta a rapidez (0,4 a 1,6). Se `pontos_formacao`
  estiver presente, cada item `[dx, dy, dz, rot_deg]` move o centroide e gira a formação inteira de forma sincronizada.
  Quando `drones` é informado, a ponte exige que a lista coincida com os drones conectados e livres.
- `previa_formacao`: calcula a rota e aplica a mesma validação geométrica do voo, sem armar ou reservar drones.
  Aceita os mesmos campos de trajetória, área e pontos. O painel usa o `id` para ignorar respostas de edições antigas.
- Um comando para um drone ocupado com outra tarefa é recusado com um `log` de nível `aviso`, exceto `pousar` e
  `cortar`, que valem sempre.
