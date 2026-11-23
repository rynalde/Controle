# Controle do Crazyflie 2.1 por espaço de estados (LCP/UFMA)

Modelo de Cowling et al. (2010), LQR, seguimento de trajetória e validação no MuJoCo e no CrazySim (firmware real).

| Pasta | O que é |
|---|---|
| `documentos/modelagem` | Documento LaTeX 1: modelo não linear, linearização no hover, LQR (referencial NED). |
| `documentos/trajetoria` | Documento LaTeX 2: controle de trajetória, discretização, MuJoCo, firmware e CrazySim (referencial do Bitcraze). |
| `scripts/` | Os números e figuras dos documentos. |
| `dados/` | Saídas dos scripts (figuras, ganhos, vídeos do MuJoCo). |
| `modelos/bitcraze_crazyflie_2` | Modelo MuJoCo do Crazyflie (Menagerie, ajustado para 30 g). |
| `crazysim/` | Voo no simulador com o firmware real; veja `crazysim/README.md`. |
| `prompts/` | Especificação das próximas extensões (LQI, mixer) para um agente de código. |
| `caderno/`, `relatorios/`, `PLANO_Q2_*.md`, `TODO_caderno.md` | Caderno de estudos, relatórios diários e planejamento (ver `AGENTS.md`). |

## Scripts

```
uv run --with numpy --with scipy --with sympy --with matplotlib python scripts/modelagem_cowling.py          # documento 1
uv run --with numpy --with scipy --with control --with matplotlib python scripts/controle_trajetoria_cowling.py   # documento 2
uv run --python 3.12 --with "mujoco==4.0.1" --with numpy --with scipy --with control --with matplotlib \
       --with imageio --with imageio-ffmpeg python scripts/mujoco_crazyflie.py                              # MuJoCo
```

`traj_comum.py` é o módulo comum dos dois últimos.

## Documentos

```
cd documentos/trajetoria && latexmk -xelatex -outdir=/tmp/build_trajetoria main.tex
```

O PDF compilado de cada documento fica na própria pasta.
