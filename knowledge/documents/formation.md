---
type: Documento
title: Controle de trajetória e formação multiagente para o Crazyflie 2.X
description: Relatório técnico de estágio sobre controle cooperativo de formação de dois ou três Crazyflie 2.X, com DLQR em cascata, plano de referência por planicidade diferencial e verificação formal em Lean 4.
tags: [crazyflie, formacao, dlqr, lean4, documento]
status: draft
date: 2026-12-16
last_updated: 2026-12-16T18:05:32Z
generated: { by: opencode/deepseek-v4.1-flash-free, at: 2026-12-16T18:05:32Z }
sources:
  - id: documento-formacao
    resource: formation/
    title: Relatório técnico de formação (`formation/main.tex`, `formation/lean/`, `formation/README.md`)
---

# Objetivo

Documentar o controle cooperativo de dois ou três microveículos aéreos Crazyflie 2.X com posicionamento Lighthouse, deslocando o centroide de uma formação virtual atrás de uma referência, limitando os comandos enviados ao firmware e avaliando a separação entre as aeronaves.[^documento-formacao] A arquitetura combina referência por planicidade diferencial com DLQR em cascata com ação integral e acoplamento relativo entre agentes; a validação descrita é em SITL no CrazySim.[^documento-formacao]

# Seções

- Introdução: escopo e ligação com o modelo de trajetória e os módulos `flight/sim/modelo.py`, `flight/sim/malha_externa.py` e `flight/formacao.py`.[^documento-formacao]
- Arquitetura de controle: subsistemas em cascata (EKF/Lighthouse no firmware, referência e formação a 50 Hz, malha externa a 50 Hz, atitude e alocação a 500 Hz).[^documento-formacao]
- Modelagem e referência: dinâmica e linearização; trajetórias e planicidade diferencial.[^documento-formacao]
- Síntese do DLQR e ação integral: regulador discreto e extração de comandos da cascata.[^documento-formacao]
- Controle cooperativo de formação.[^documento-formacao]
- Verificação formal em Lean 4: convergência condicional, geometria nominal e cota de separação, diagnóstico numérico do regulador ideal.[^documento-formacao]
- Protocolo de avaliação no CrazySim: dois ensaios de formação circular perturbada.[^documento-formacao]
- Considerações finais.[^documento-formacao]

# Geração do PDF

A partir de `knowledge/documents/formation/`, o PDF é gerado com `latexmk -pdf -outdir=/tmp/formation main.tex` (o `latexmkrc` local e as instruções do README usam XeLaTeX/Tectonic e mantêm a saída fora do repositório).[^documento-formacao]

[^documento-formacao]: Relatório técnico de formação (`formation/main.tex`, `formation/lean/`, `formation/README.md`)
