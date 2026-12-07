# Protocolo painel ↔ ponte

O painel (Rust, GPUI) abre `uv run python -m estagio ponte [--sim]` na raiz do repositório e conversa por linhas
JSON: comandos no stdin da ponte, eventos no stdout. O stderr da ponte é só texto (cflib, avisos) e o painel o
mostra no registro. A ponte é dona dos drones: o pré-voo, o envelope e o pouso são os de `estagio/voo.py`.

Unidades SI; ângulos em rad. `att = [φ, θ, ψ]`, θ > 0 nariz para baixo (como `Drone.atitude`); a rotação do corpo
para o mundo é Rz(ψ) Ry(θ) Rx(φ).

Se o stdin fecha (o painel caiu), a ponte pousa quem estiver voando e encerra.

## Eventos (ponte → painel)

```json
{"ev": "pronto", "modo": "sim", "drones": [{"nome": "cf1", "uri": "udp://127.0.0.1:19850"}],
 "limites": {"altura": 0.5, "altura_min": 0.2, "altura_max": 0.7, "desvio_max": 0.2,
             "bateria_min": 3.8, "bateria_critica": 3.15}}
{"ev": "estacoes", "estacoes": [{"id": 0, "origem": [0.68, 0.72, 2.63], "rot": [[1,0,0],[0,1,0],[0,0,1]]}]}
{"ev": "estado", "t": 12.3, "drones": [{"nome": "cf1", "conectado": true, "tarefa": null, "voando": false,
  "pos": [0,0,0], "vel": [0,0,0], "att": [0,0,0], "alvo": null, "vbat": 4.05, "pm": 0,
  "estacoes": 3, "taxas": [120, 118], "lh_status": 2, "supervisor": 9, "empuxo": 0,
  "motores": [0,0,0,0], "radio_ok": true}]}
{"ev": "bateria", "drone": "cf2", "vbat": 3.92}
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
{"cmd": "pousar_todos"}
{"cmd": "cortar_todos"}
{"cmd": "sair"}
```

- `decolar`: pré-voo, decolagem e hover pelo firmware até `pousar` (o envelope de `voo.hover` vale o tempo todo).
- `mover`: desloca o alvo do hover; a ponte limita o alvo ao envelope (`desvio_max` do ponto de decolagem,
  altura entre `altura_min` e `altura_max`) e avisa no registro quando limitou.
- Um comando para um drone ocupado com outra tarefa é recusado com um `log` de nível `aviso`, exceto `pousar` e
  `cortar`, que valem sempre.
