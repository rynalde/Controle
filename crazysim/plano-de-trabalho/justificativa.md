---
type: Rationale
title: Justificativa e contextualização
description: Por que o Lighthouse Positioning System viabiliza controle de formação de micro-drones no LCP/UFMA.
tags: [estagio, justificativa, lighthouse, controle-de-formacao]
status: stable
generated: { by: claude-code/claude-opus-5-5, at: 2026-11-05T16:40:20-03:00 }
sources:
  - id: plano-assinado
    resource: file:///home/rynalde/Downloads/Plano_de_Trabalho_Estagio_Rynalde_Lighthouse_LCP_UFMA_assinado_assinado.pdf
    title: Plano de Trabalho de Estágio Supervisionado (versão assinada)
    author: human:rynalde
    last_modified: 2026-11-02T19:18:00-03:00
---

# Justificativa e contextualização

O controle cooperativo de formações na micro-robótica aérea impõe severos requisitos quanto à
precisão e estabilidade do sistema de posicionamento absoluto em ambientes fechados (indoor). O
Lighthouse Positioning System da Bitcraze (baseado na tecnologia de varredura por infravermelho
de estações base HTC Vive / SteamVR combinada com os Lighthouse positioning decks integrados
nos Crazyflies) destaca-se por prover estimativas espaciais com acurácia submilimétrica
diretamente a bordo de cada agente a taxas elevadas, eliminando a dependência de sistemas
externos de captura de movimento de altíssimo custo.[^plano-assinado]

No Laboratório de Controle de Processos (LCP) da Universidade Federal do Maranhão (UFMA),
sob supervisão do Prof. Dr. João Viana da Fonseca Neto, o discente utilizará a infraestrutura
completa de micro-drones Crazyflie equipados com o sistema Lighthouse. Isso viabilizará o
fechamento de malhas de controle de atitude e posição com fidelidade extrema, permitindo que os
algoritmos de controle de formação cooperativa operem sobre medidas de estado de alta
integridade.

A realização deste estágio supervisionado formaliza uma sólida integração interinstitucional entre a
Coordenação de Engenharia de Computação do IFMA Campus Santa Inês e o LCP/UFMA,
aplicando na prática disciplinas como:

* Teoria de Controle Multivariável
* Processamento Digital de Sinais (Filtro de Kalman Estendido - EKF embarcado)
* Redes de Comunicação Sem Fio em Tempo Real
* Robótica Autônoma Multiagente

Os objetivos decorrentes estão em [Objetivos](/objetivos.md).

[^plano-assinado]: Plano de Trabalho de Estágio Supervisionado (versão assinada)
