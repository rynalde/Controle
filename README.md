# Controle do Crazyflie 2.1 por espaço de estados (LCP/UFMA)

O repositório gira em torno do documento LaTeX `documentos/trajetoria` (controle de trajetória do micro-VANT Crazyflie 2.X): modelo de Cowling et al. (2010), LQR, seguimento de trajetória, discretização e validação no MuJoCo e no CrazySim (firmware real). Só fica aqui o código que esse documento usa, além do caderno e dos relatórios.

| Pasta | O que é |
|---|---|
| `documentos/trajetoria` | O documento, com o PDF compilado e as figuras. |
| `simulador/` | Todo o código do documento, em módulos, com uma interface gráfica. |
| `caderno/`, `relatorios/`, `PLANO_Q2_*.md`, `TODO_caderno.md`, `prompts/` | Caderno de estudos, relatórios diários e planejamento (ver `AGENTS.md`). |

## Simulador

```
uv run python -m simulador                 # interface gráfica
uv run python -m simulador figuras         # refaz as figuras do documento que não dependem do CrazySim
uv run python -m simulador mujoco          # ensaios do MuJoCo, só o resumo em texto
uv run python -m simulador crazysim oito   # voos no CrazySim sem a interface
```

A interface tem os botões dos testes à esquerda, a cena do MuJoCo no centro (arraste gira, a roda aproxima), os gráficos à direita e o texto de saída embaixo. Com "Salvar a figura" marcado, a figura vai direto para `documentos/trajetoria/figures/`.

| Módulo | O que faz |
|---|---|
| `modelo.py` | Parâmetros, modelo não linear, matrizes A e B, LQR e dlqr, trajetórias, planicidade diferencial e o simulador em Python. |
| `analises.py` | As fases 1 a 6 do documento, cada uma com a sua figura. |
| `planta_mujoco.py` | Ensaios no MuJoCo com o Crazyflie do Menagerie (`modelos/`), em malha aberta e fechada. |
| `firmware.py` | Malha externa, conversões de unidade, firmware emulado e a comparação modelo × emulado × CrazySim. |
| `crazysim.py` | Instala e compila o CrazySim, roda a física dele no nosso laço (perturbações e pose verdadeira, sem patches) e voa pelo cflib. |
| `app.py` | A interface gráfica. |

O CrazySim é instalado pelo botão "Instalar / compilar o CrazySim" (ou no primeiro voo pela linha de comando) em `~/.cache/crazysim-uv`, uns 5 minutos; precisa de git, gcc e make. O firmware SITL serve só ao simulador: nunca grave num Crazyflie real. Os registros dos voos ficam em `out/` (fora do git).

## Documento

```
cd documentos/trajetoria && latexmk -xelatex -outdir=/tmp/build_trajetoria main.tex
```

## Histórico

Os arquivos anteriores à reorganização de 23/11/2026 (scripts do levitador e dos itens 1 e 2, dados de bancada, relatórios originais do CrazySim) estão no ramo `backup-antes-da-limpeza-2026-11-23`; os relatórios diários apontam para lá. Os scripts soltos (`scripts/`, `crazysim/`), o documento de modelagem e o Docker do CrazySim estão no commit `1482a06` do `master`.
