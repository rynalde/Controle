# Estágio: voo do Crazyflie pelo rádio, com Lighthouse

Base para testar o drone com segurança: geometria das estações pelo procedimento da Bitcraze, conferência
do mapa com trena, pré-voo e hover pelo firmware. O mesmo código roda no CrazySim (`--sim`), sem Lighthouse.

| Arquivo | O que faz |
|---|---|
| `config.toml` | Drones (URIs), limites e tempos. Mude aqui. |
| `mapa_sala.yaml` | A geometria das estações que o drone tem de ter. Só `geometria` a troca. |
| `drone.py` | Conexão, registros, comandos básicos. |
| `mapa.py` | Geometria nova, gravação no drone, conferência com trena, as travas contra mapa errado. |
| `checagens.py` | Pré-voo. |
| `voo.py` | Hover pelo firmware, envelope de voo, pouso. |
| `__main__.py` | Linha de comando. |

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
| Ctrl+C, inclinação > 12°, desvio > 25 cm, altura > 0,80 m, uma estação perdida, bateria fraca, rádio mudo | Pouso pelo firmware. |
| Nenhuma estação por 0,2 s, salto na posição, z < −15 cm | Desce nivelado a ~0,3 m/s, sem corrigir posição, e corta. |
| Motores acima de 55000 PWM por 0,5 s sem sair do chão | Corta os motores. |
| Ctrl+C duas vezes | Corta os motores na hora. |
| O programa trava | O watchdog do supervisor corta em 1 s. |

## No CrazySim

```bash
uv run python -m estagio voar --sim
```

`verificar --sim` também funciona; `--sem-janela` roda sem o visualizador. As checagens de Lighthouse e de
hélices aparecem como "não se aplica".
