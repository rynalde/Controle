---
type: Instruções
title: "Relatório técnico de estágio"
description: Como compilar o relatório técnico de formação e rodar os exemplos em Lean e Python
---

# Relatório técnico de estágio

A versão editável está em [main.tex](main.tex). O relatório se baseia no plano técnico de formação apresentado pelo autor e usa a estrutura da ABNT NBR 10719:2015.

## Compilar o PDF

A partir da raiz do repositório, com Tectonic instalado:

    mkdir -p /tmp/controle-formacao-pdf
    cd knowledge/documents/formation
    tectonic --outdir /tmp/controle-formacao-pdf main.tex

Com TeX Live, a alternativa no mesmo diretório é:

    latexmk -xelatex -outdir=/tmp/controle-formacao-pdf main.tex

## Verificar em Lean 4

A partir da raiz do repositório, com Elan instalado:

    cd knowledge/documents/formation/lean
    lake update
    lake exe cache get Mathlib.Analysis.Normed.Group.Basic Mathlib.Analysis.SpecificLimits.Basic Mathlib.Analysis.SpecialFunctions.Trigonometric.Basic Mathlib.Tactic.Abel Mathlib.Tactic.Linarith Mathlib.Tactic.NormNum Mathlib.Tactic.Ring
    lake --wfail build
    lake env lean -DwarningAsError=true CrazyflieFormacao.lean

A versão do Lean está em [lean-toolchain](lean/lean-toolchain). A revisão da Mathlib está em [lakefile.toml](lean/lakefile.toml). O comando direto imprime as dependências axiomáticas dos teoremas. A estabilidade da cascata depende de um certificado de contração para sua dinâmica. A separação depende da cota de rastreamento de cada aeronave nos instantes avaliados.

## Recomputar os ganhos e o diagnóstico numérico

A partir da raiz, o trecho abaixo reutiliza os parâmetros e o regulador usados no projeto.

    uv run python - <<'PY'
    import numpy as np

    from flight.config import C
    from flight.formacao import ganho
    from flight.sim.malha_externa import F_CTRL, MalhaExterna
    from flight.sim.modelo import discretizar, dlqr

    dt = 1 / F_CTRL
    A, B = discretizar(dt)
    K_formacao = ganho(dt)
    F = C.formacao
    malha_externa = MalhaExterna(K_formacao, dt, F.ki_xy, F.integrador_xy_max, F.ki_z)
    print('Kd da formação:', K_formacao)
    for nome in ('kx', 'kvx', 'ky', 'kvy', 'kz', 'kvz', 'ki_xy', 'ki_z'):
        print(nome, getattr(malha_externa, nome))
    for caso, K in [('padrão', dlqr(dt)), ('formação', K_formacao)]:
        malha = A - B @ K
        print(caso, 'raio espectral:', max(abs(np.linalg.eigvals(malha))),
              'norma euclidiana induzida:', np.linalg.norm(malha, 2))
    PY

## Conferir os dois ensaios circulares

A partir da raiz, o trecho lê dois registros locais em `out/voo_sim/`. Cada arquivo contém posições estimadas pelo EKF, referências e comandos na fase de rastreamento. Os horários no nome são UTC.

    uv run python - <<'PY'
    from pathlib import Path

    import numpy as np

    from flight.formacao import deslocamentos, metricas

    pasta = Path('out/voo_sim')
    for hora in ('194740', '194834'):
        arquivo = pasta / f'formacao_3drones_circulo_lqi_20261203T{hora}Z.csv'
        linhas = np.loadtxt(arquivo, delimiter=',', skiprows=1)
        erros = np.stack([
            linhas[:, 1 + 12*i:4 + 12*i] - linhas[:, 4 + 12*i:7 + 12*i]
            for i in range(3)
        ], axis=1)
        print(arquivo.name, metricas(linhas, deslocamentos(3)))
        print('Maior erro individual (cm):', np.linalg.norm(erros, axis=2).max() * 100)
    PY
