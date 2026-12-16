---
type: Documento
title: Controle de Trajetória do Micro-VANT Crazyflie 2.X — do Modelo ao Controlador Digital
description: Documento de trajetória em seis fases, do modelo físico do Crazyflie 2.X ao LQR discreto implementado como cascata sobre o firmware, com referências por planicidade diferencial.
tags: [crazyflie, trajetoria, lqr, discretizacao, documento]
status: draft
date: 2026-12-16
last_updated: 2026-12-16T18:05:32Z
generated: { by: opencode/deepseek-v4.1-flash-free, at: 2026-12-16T18:05:32Z }
sources:
  - id: documento-trajetoria
    resource: trajectory/
    title: Documento de trajetória (`trajectory/main.tex`, `trajectory/sections/`, `trajectory/figures/`, `trajectory/slides/`)
---

# Objetivo

Apresentar, em seis fases, o projeto de um controlador de seguimento de trajetória para o micro-VANT Crazyflie 2.X no referencial do Bitcraze ($x$ para a frente, $y$ para a esquerda, $z$ para cima).[^documento-trajetoria] O modelo em espaço de estados tem 12 estados, é linearizado em torno do voo pairado e combinado com um LQR mais ação antecipativa por planicidade diferencial; as referências incluem círculo, oito e trajetória por waypoints com polinômios de 7ª ordem compatíveis com o firmware.[^documento-trajetoria] O controlador é discretizado por ZOH, projetado por LQR discreto e reescrito como cascata avaliada em emulação das malhas do firmware e no CrazySim.[^documento-trajetoria]

# Seções

- Introdução: as seis fases e os três scripts de origem (`traj_comum.py`, `controle_trajetoria_cowling.py`, `mujoco_crazyflie.py`), além de `lqr_trajetoria.py` para o CrazySim.[^documento-trajetoria]
- Fase 1 — Modelagem Física e Matemática: entradas e saídas, referencial, propulsão e empuxo, equações diferenciais e funções de transferência.[^documento-trajetoria]
- Fase 2 — Representação em Espaço de Estados: variáveis de estado, sistema de 1ª ordem e não linearidades, e Fase 2.5 com a linearização.[^documento-trajetoria]
- Fase 3 — Análise de Malha Aberta e Propriedades.[^documento-trajetoria]
- Fase 4 — Projeto do Controlador de Seguimento: ganho LQR, da regulação ao seguimento, referências por planicidade diferencial, trajetórias de referência, limite de inclinação e três níveis de referência.[^documento-trajetoria]
- Fase 5 — Simulação e Validação: malha fechada linear, seguimento na planta não linear, rotação dos motores, robustez e sintonia dos pesos, mais a subseção de validação no MuJoCo 4.[^documento-trajetoria]
- Fase 6 — Discretização e Implementação Digital: modelo discreto e LQR discreto, efeito da taxa de amostragem, implementação embarcada e implementação sobre o firmware (LQR em cascata).[^documento-trajetoria]
- Próximos Passos: ação integral, antecipação de taxa, medição de parâmetros, trajetórias de mínimo snap, método direto de Cowling, controlador embarcado e extensão à formação.[^documento-trajetoria]

O diretório contém as figuras geradas e a apresentação em `trajectory/slides/`.[^documento-trajetoria]

# Geração do PDF

A partir de `knowledge/documents/trajectory/`, o PDF é gerado com `latexmk -pdf -outdir=/tmp/trajectory main.tex` (o `latexmkrc` local configura XeLaTeX e mantém a saída fora do repositório).[^documento-trajetoria]

[^documento-trajetoria]: Documento de trajetória (`trajectory/main.tex`, `trajectory/sections/`, `trajectory/figures/`, `trajectory/slides/`)
