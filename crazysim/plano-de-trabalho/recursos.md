---
type: Resources
title: Recursos e infraestrutura
description: Laboratório, hardware, software e itens de segurança operacional.
tags: [estagio, recursos, hardware, software, seguranca]
status: stable
generated: { by: claude-code/claude-opus-5-5, at: 2026-11-05T16:40:20-03:00 }
sources:
  - id: plano-assinado
    resource: file:///home/rynalde/Downloads/Plano_de_Trabalho_Estagio_Rynalde_Lighthouse_LCP_UFMA_assinado_assinado.pdf
    title: Plano de Trabalho de Estágio Supervisionado (versão assinada)
    author: human:rynalde
    last_modified: 2026-11-02T19:18:00-03:00
---

# Infraestrutura laboratorial

Área de ensaios instrumentada do Laboratório de Controle de
Processos (LCP / UFMA – Campus São Luís), estações de trabalho de alto desempenho para
processamento, controle e simulação.[^plano-assinado]

# Hardware e sistema de rastreamento

* Estações base Lighthouse (HTC Vive / SteamVR Base Stations)
* Micro-quadricópteros Crazyflie 2.X (Bitcraze)
* Lighthouse positioning decks com receptores infravermelhos e decodificação via FPGA/STM32
* Dongles Crazyradio PA (2,4 GHz)
* Baterias LiPo e carregadores múltiplos (Multi-charger Bitcraze)

# Software e firmware

* Sistema Operacional Ubuntu Linux
* Biblioteca Python Bitcraze (cflib)
* cfclient com módulo de geometria Lighthouse
* Crazyswarm / ROS (Robot Operating System)
* Python (NumPy, SciPy, Matplotlib) para tratamento telemétrico

# Segurança operacional

* Área de voo delimitada com barreiras visuais de segurança
* Proteções de hélice (propeller guards)
* Bolsas ignífugas para baterias (LiPo safe bags)
* Botão de parada de emergência via software/rádio (emergency kill-switch)

[^plano-assinado]: Plano de Trabalho de Estágio Supervisionado (versão assinada)
