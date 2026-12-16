---
type: Documento
title: Relatório Técnico de Teoria de Controle
description: Relatório consolidado em 23/11/2026 com modelagem, análise estrutural, controle ótimo discreto, validação não linear e ensaios de bancada do Crazyflie 2.1 e do levitador pneumático.
tags: [crazyflie, levitador, lqr, dlqr, dlqt, documento]
status: draft
date: 2026-12-16
last_updated: 2026-12-16T18:05:39Z
generated: { by: opencode/deepseek-v4.1-flash-free, at: 2026-12-16T18:05:39Z }
sources:
  - id: documento-controle
    resource: control-theory/
    title: Relatório técnico de teoria de controle (`control-theory/main.tex`, `control-theory/refs.bib`)
---

# Objetivo

Reunir o desenvolvimento teórico e os dados quantitativos de Teoria de Controle produzidos até 23/11/2026 para o Crazyflie 2.1 (planta MIMO de 12 estados e modelo reduzido de 8 estados) e para a bancada SISO do levitador pneumático (3ª ordem com integrador).[^documento-controle] O relatório cobre modelos não lineares, linearização no equilíbrio, análise estrutural em malha aberta, síntese de controladores em espaço de estados (LQR contínuo, DLQR por ZOH, planicidade diferencial, arquitetura em cascata, DLQT de horizonte finito e alocação de polos), validação em corpo rígido MuJoCo 4, cascata emulada, CrazySim com EKF, rejeição de perturbações e ensaios da bancada.[^documento-controle]

# Seções

- Modelagem Dinâmica e Linearização — Crazyflie 2.1 (12 estados): sistema não linear e referencial, parâmetros adotados, equilíbrio de hover e linearização.[^documento-controle]
- Análise Estrutural em Malha Aberta e Restrições de Atuação: funções de transferência, polos, controlabilidade e observabilidade, verificação no corpo rígido MuJoCo 4 e fronteira de viabilidade sob saturação de inclinação.[^documento-controle]
- Síntese de Controladores — LQR, Planicidade, Discretização e Cascata: LQR contínuo (regra de Bryson), seguimento por planicidade diferencial, robustez paramétrica e compromisso erro × esforço $(Q,R)$, discretização ZOH com DLQR e arquitetura em cascata.[^documento-controle]
- Validação em Plantas de Fidelidade Crescente e Perturbações: corpo rígido completo, degradação progressiva projeto → cascata emulada → CrazySim e rejeição de perturbações no CrazySim com pose verdadeira.[^documento-controle]
- Modelo Reduzido de 8 Estados e DLQT de Horizonte Finito: linearização e validação, comparação entre DLQR com entrada nominal, DLQT e proporcional.[^documento-controle]
- Bancada SISO de Estudo — Levitador Pneumático: modelagem em variáveis de desvio e dados experimentais medidos na bancada (linha de base PID discreto).[^documento-controle]
- Formulação Teórica de Controle Cooperativo de Formação.[^documento-controle]
- Síntese das Lacunas Evidenciadas pelos Dados.[^documento-controle]

# Geração do PDF

A partir de `knowledge/documents/control-theory/`, o PDF é gerado com `latexmk -pdf -outdir=/tmp/control-theory main.tex` (o `latexmkrc` local configura XeLaTeX e mantém a saída fora do repositório).[^documento-controle]

[^documento-controle]: Relatório técnico de teoria de controle (`control-theory/main.tex`, `control-theory/refs.bib`)
