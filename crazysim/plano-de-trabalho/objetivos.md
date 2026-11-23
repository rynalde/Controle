---
type: Objectives
title: Objetivos
description: Objetivo geral e os oito objetivos específicos do estágio.
tags: [estagio, objetivos, crazyflie, lighthouse, crazyswarm, controle-de-formacao]
status: stable
generated: { by: claude-code/claude-opus-5-5, at: 2026-11-05T16:40:20-03:00 }
sources:
  - id: plano-assinado
    resource: file:///home/rynalde/Downloads/Plano_de_Trabalho_Estagio_Rynalde_Lighthouse_LCP_UFMA_assinado_assinado.pdf
    title: Plano de Trabalho de Estágio Supervisionado (versão assinada)
    author: human:rynalde
    last_modified: 2026-11-02T19:18:00-03:00
---

# Objetivo geral

Modelar, simular e validar experimentalmente estratégias de controle de formação
cooperativa para sistemas multiagentes utilizando micro-drones Crazyflie guiados pelo Lighthouse
Positioning System (LPS) da Bitcraze no Laboratório de Controle de Processos (LCP) da UFMA.[^plano-assinado]

# Objetivos específicos

Durante o período de 22/10 a 18/12, serão executados os seguintes objetivos específicos:

1. Estudar a arquitetura de hardware e firmware do Crazyflie 2.X, o funcionamento do Lighthouse
   Positioning Deck e a integração com o estimador de estado (Extended Kalman Filter - EKF)
   embarcado no microcontrolador STM32;
2. Instalar, calibrar geometricamente e referenciar as Estações Base (Lighthouse Base Stations V1/V2)
   no espaço físico de voo do LCP/UFMA, gerando a matriz de transformação do sistema de
   coordenadas do laboratório compartilhada entre os drones;
3. Configurar o ambiente de desenvolvimento de software em Python (cflib), ferramenta de telemetria
   cfclient e framework de controle distribuído Crazyswarm integrado ao ROS / ROS 2;
4. Projetar e implementar leis de controle de formação multiagente (topologias líder-seguidor, controle
   baseado em consenso e estruturas geométricas virtuais) com funções de prevenção de colisões;
5. Parametrizar a comunicação via Crazyradio PA em 2,4 GHz para transmissão síncrona de
   trajetórias, telemetria e troca de informações de estado entre os drones em voo;
6. Realizar ensaios experimentais de validação do Lighthouse Positioning System, aferindo ruído
   posicional, acurácia estática/dinâmica e estabilidade de voo em regime pairado e manobras
   coordenadas;
7. Executar ensaios práticos de formação com múltiplos Crazyflies em voo indoor no LCP/UFMA,
   mensurando quantitativamente o erro de formação e os tempos de convergência da geometria
   espacial;
8. Processar logs telemétricos via Python/MATLAB e redigir o Relatório Final de Estágio
   Supervisionado para submissão e homologação junto à Coordenação do Curso.

Como esses objetivos se distribuem no tempo: [Metodologia](/metodologia.md) e [Cronograma](/cronograma.md).

[^plano-assinado]: Plano de Trabalho de Estágio Supervisionado (versão assinada)
