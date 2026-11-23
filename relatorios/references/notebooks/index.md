# Pneumatic levitator notebook

* [00 Cover](../../../caderno/content/levitador/00-capa.html) - title page of the levitator notebook
* [01 Roadmap of the phases](../../../caderno/content/levitador/01-roteiro.html) - what each phase asks for
* [02 The system on one page](../../../caderno/content/levitador/02-sistema.html) - the plant and its parts
* [03 What control is](../../../caderno/content/levitador/03-controle.html) - open loop, closed loop and feedback
* [04 Phase 1: fan motor](../../../caderno/content/levitador/04-motor.html) - DC motor model, first-order actuator
* [05 Phase 1: forces on the ball](../../../caderno/content/levitador/05-forcas.html) - weight, drag and the nonlinear process equation
* [06 Phase 1: equilibrium and linearization](../../../caderno/content/levitador/06-linearizacao.html) - hover point, deviation variables, Jacobian
* [07 Phase 1: transfer functions](../../../caderno/content/levitador/07-transferencia.html) - actuator, process and plant G(s)
* [08 Phase 1: state space](../../../caderno/content/levitador/08-estados.html) - physical and controllable canonical forms, controllability, observability
* [09 Phase 2: step and impulse responses](../../../caderno/content/levitador/09-degrau.html) - open-loop time responses
* [10 Phase 2: poles, zeros and root locus](../../../caderno/content/levitador/10-lgr.html) - pole-zero map and root locus
* [11 Phase 2: Bode and margins](../../../caderno/content/levitador/11-bode.html) - frequency response, gain and phase margins

# Formation control notebook

* [00 Cover](../../../caderno/content/formacao/00-capa.html) - title page of the formation notebook
* [01 Map of the system](../../../caderno/content/formacao/01-s1.html) - overview of the formation-control stack
* [01a State space step by step: mass and spring](../../../caderno/content/formacao/02-s1a.html) - worked mass-spring example
* [02 The quadcopter in state space](../../../caderno/content/formacao/03-s2.html) - Crazyflie dynamics as a state-space model
* [02a O modelo não linear do drone, passo a passo](../../../caderno/content/formacao/03a-s2a.html) - sheet item 2 step by step after Cowling et al. (2010): axes, states, nonlinear translation, the firmware as a ready-made block, step response and the limits of the linear model
* [03 The model we use](../../../caderno/content/formacao/04-s3.html) - a point that obeys a velocity command
* [03a Do modelo ao computador: controlabilidade, ZOH e o passo T_s](../../../caderno/content/formacao/04a-s3a.html) - controllability, observability, ZOH discretization and sample-time criteria for the firmware-stabilised drone, with a ZOH vs Euler widget
* [03b Modelo em espaço de estados e controlador de trajetória do quadricóptero](../../../caderno/content/formacao/04b-s3b.html) - article-style section for sheet items 1 to 3: complete nonlinear modelling of the plant seen by the trajectory controller (8 states, input is the velocity command accepted by the firmware: hypotheses, Cowling translation, firmware attitude and thrust loops, list of nonlinearities, validation against the full model and validity range), hover linearization, ZOH at 20 Hz, fifth-degree polynomial trajectory with differential flatness, DLQR and finite-horizon DLQT tracking, checked on the 8-state model and on the full item 2 model with example weights
* [04 Describing a formation](../../../caderno/content/formacao/05-s4.html) - how a formation is specified
* [05 Law 1: virtual geometric structure](../../../caderno/content/formacao/06-s5.html) - virtual-structure formation law
* [06 Law 2: leader-follower](../../../caderno/content/formacao/07-s6.html) - leader-follower formation law
* [07 Law 3: consensus and graph theory](../../../caderno/content/formacao/08-s7.html) - consensus-based formation law
* [08 Poles and stability](../../../caderno/content/formacao/09-s8.html) - stability of the discrete formation loop
* [09 Formation in motion: feedforward](../../../caderno/content/formacao/10-s9.html) - tracking a moving formation
* [10 Collision avoidance](../../../caderno/content/formacao/11-s10.html) - keeping drones apart
* [11 Laboratory](../../../caderno/content/formacao/12-lab.html) - interactive simulation
* [12 What we will practise](../../../caderno/content/formacao/13-s12.html) - practice plan
* [13 References](../../../caderno/content/formacao/14-refs.html) - bibliography of the notebook

# Narration scripts

* [Formation 01a](../../../caderno/content/narracao/formacao-01a.md) - narration for the mass-spring lesson
* [Formation 08](../../../caderno/content/narracao/formacao-08.md) - narration for the poles and stability lesson

_Created: 2026-11-09 · Last updated: 2026-11-23T14:59:31Z_
