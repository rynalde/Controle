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
 "limites": {"altura": 0.5, "altura_min": 0.2, "altura_max": 0.7, "desvio_max": 0.2,
             "bateria_min": 3.8, "bateria_critica": 3.15}}
{"ev": "estacoes", "estacoes": [{"id": 0, "origem": [0.68, 0.72, 2.63], "rot": [[1,0,0],[0,1,0],[0,0,1]]}]}
{"ev": "estado", "t": 12.3, "drones": [{"nome": "cf1", "conectado": true, "tarefa": null, "voando": false,
  "pos": [0,0,0], "vel": [0,0,0], "att": [0,0,0], "alvo": null, "vbat": 4.05, "pm": 0,
  "estacoes": 3, "taxas": [120, 118], "lh_status": 2, "supervisor": 9, "empuxo": 0,
  "motores": [0,0,0,0], "radio_ok": true}],
 "formacao": {"trajetoria": "circulo", "integral": true, "fase": "trajetória", "drones": ["cf1", "cf2", "cf3"],
              "t": 7.8, "duracao": 13.0, "ref": [0.1, 0.4, 0.5], "erros": [0.12, 0.15, 0.11]}}
{"ev": "referencia", "caminho": [[0.0, 0.0, 0.5], [0.05, 0.01, 0.5]]}
{"ev": "formacao", "trajetoria": "circulo", "integral": true, "drones": ["cf1", "cf2", "cf3"],
 "rms": [17.5, 17.8, 17.8], "formacao_rms": 6.7, "formacao_max": 14.6, "distancia_min": 64.0,
 "amostras": 1500, "atraso_ms": 3.8, "arquivo": "out/voo_sim/formacao_3drones_circulo_lqi_....csv"}
{"ev": "bateria", "drone": "cf2", "vbat": 3.92}
{"ev": "enlace", "drone": "cf1", "uri": "usb://0"}
{"ev": "log", "drone": "cf1", "nivel": "info", "texto": "Tudo certo para voar."}
{"ev": "fim"}
```

- `estado` sai a 20 Hz com todos os drones da configuração; um drone desconectado vem com `conectado: false` e
  os campos de telemetria `null`.
- `tarefa`: o que a ponte está fazendo com o drone (`"pré-voo"`, `"voo"`, `"conexão"`, ...) ou `null`.
- `estacoes`: máscara de bits das estações que o drone vê (bit 0 = estação 1).
- `alvo`: `[x, y, z]` do setpoint em voo, ou `null`.
- `pm`: `pm.state` do firmware (0 bateria, 1 carregando, 2 carregado, 3 bateria fraca).
- `nivel`: `info`, `aviso` ou `erro`.
- Drones reais: o enlace é automático (`estagio/enlace.py`). O drone que está no cabo USB (identificado pelo
  endereço de rádio da EEPROM) vai por `usb://0`, os outros pelo Crazyradio; o cflib fala com um só pelo cabo.
  O `pronto` já sai com a URI escolhida; `enlace` avisa quando um drone desconectado muda de enlace (a ponte olha de
  novo a cada `conectar` e `baterias`). No cabo o drone carrega (`pm` 1 ou 2) e o pré-voo recusa voar.
- `estado.formacao`: `null` fora da formação. `fase`: `pré-voo`, `decolagem`, `trajetória`, `pouso`, `fim`;
  `ref` é a referência do centroide; `erros`, o erro composto de cada drone (m), na ordem de `drones`.
- `referencia`: sai uma vez por voo de formação, com o caminho todo do centroide (a cada 5 amostras), para o mapa.
- `formacao`: o resultado no fim do voo (`estagio.formacao.metricas`): erro RMS de rastreamento de cada drone, erro
  da geometria (RMS e máximo) e menor distância entre drones, em cm; `atraso_ms` é o maior atraso da física do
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
{"cmd": "formacao", "trajetoria": "circulo", "integral": true, "sem_conferencia": false, "sem_bateria": false}
{"cmd": "pousar_todos"}
{"cmd": "cortar_todos"}
{"cmd": "sair"}
```

- `decolar`: pré-voo, decolagem e hover pelo firmware até `pousar` (o envelope de `voo.hover` vale o tempo todo).
- `mover`: desloca o alvo do hover; a ponte limita o alvo ao envelope (`desvio_max` do ponto de decolagem,
  altura entre `altura_min` e `altura_max`) e avisa no registro quando limitou.
- `formacao`: os drones conectados e livres (2 ou 3, na ordem da configuração) voam `estagio.formacao.voar`
  (DLQI com `integral: true`, DLQR sem). Durante o voo a `tarefa` deles é `"formação"` e `mover` é recusado;
  `pousar` de qualquer um pousa todos; `cortar` corta só aquele e pousa os outros.
- Um comando para um drone ocupado com outra tarefa é recusado com um `log` de nível `aviso`, exceto `pousar` e
  `cortar`, que valem sempre.
