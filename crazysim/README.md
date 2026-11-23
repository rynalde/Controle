# CrazySim: o LQR de trajetória voando no firmware real

Simulador do Crazyflie ([CrazySim](https://github.com/gtfactslab/CrazySim): firmware real compilado para PC + MuJoCo) em Docker, com o controlador do documento `documentos/trajetoria`.

## Uso

```
cd crazysim
make build                              # uma vez (imagem Docker com o CrazySim compilado)
make voar                               # 5 trajetórias + 5 perturbações, com a janela 3D
make voar TESTES=perturbacoes           # ou: trajetorias, ou testes avulsos: TESTES="oito vento"
```

Se a janela 3D não abrir: `xhost +si:localuser:$USER` no computador (pacote `xorg-xhost` no Arch, `x11-xserver-utils` no Ubuntu). Em placa NVIDIA, `infra/host/setup.sh` instala o NVIDIA Container Toolkit e liga `compose.nvidia.yaml` no `.env`.

Sem Docker: `bash tools/sim_uv.sh todos` monta tudo com `uv` em `~/.cache/crazysim-uv` na primeira vez (uns 5 minutos).

Resultados em `out/sim_uv/<teste>/` (log, CSV do voo, poses verdadeiras) e uma tabela de erros no fim.

## Arquivos

| Caminho | O que é |
|---|---|
| `src/lqr_trajetoria.py` | Projeto inteiro em um arquivo: modelo, linearização, LQR, trajetórias, firmware emulado e o voo no CrazySim (`--sim`). |
| `tools/sim_uv.sh` | Roda os testes no CrazySim (dentro ou fora do Docker) e faz o resumo. |
| `tools/crazysim_com_perturbacao.py` | `crazysim.py` do CrazySim com dois acréscimos: aplica empurrão ou vento e grava as poses a 60 Hz. A física é a mesma. |
| `tools/analisar_voos.py` | Tabela de erros com a posição verdadeira e a figura das perturbações. |
| `infra/`, `compose*.yaml`, `.env.example` | Imagem Docker (ROS 2 Humble + CrazySim fixado). Versões em `VERSIONS.md`. |
| `out/` | Resultados dos voos desta etapa (`voos_lqr_2026-11-18`, `perturbacoes_2026-11-18`, `local_uv`, `sim_uv`). |

O firmware SITL serve só ao simulador. Nunca grave num Crazyflie real. O script de voo aceita apenas endereços `udp://`.
