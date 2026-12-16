---
type: Plano
title: "Pendências do caderno"
description: Backlog do caderno pelos itens da folha do professor (levantamento de 09/11/2026)
---

# Pendências do caderno

Levantamento de 09/11/2026, organizado pelos itens da folha do professor (prazo 20/11/2026).
Marque `[x]` quando a seção estiver escrita **e** revisada por você.

## Item 1 · Controle no espaço de estados

O levitador (`/levitador`) é a bancada de ensaio; a aplicação final é no drone.

### Base já escrita, falta revisar
- [ ] **05 · Forças na bola:** peso, arrasto, 2ª lei de Newton, até $\ddot z = g[((V_w-\dot z)/V_{eq})^2-1]$. Hipóteses: esfera isolada, $V_w$ independente de $z$, $V_w>\dot z$.
- [ ] **06 · Equilíbrio e linearização:** $V_{eq}$, $v_a^*=V_{eq}/K$, $z^*$ livre, Jacobiana em **variáveis de desvio**.
- [ ] **07 · Funções de transferência:** processo $\beta/[s(s+\beta)]$, planta, $G(j\omega)$.
- [ ] **08 · Espaço de estados:** forma física e canônica controlável, similaridade $T$, controlabilidade e observabilidade.
- [ ] **09 a 11 · Análise em malha aberta:** degrau e impulso, lugar das raízes, Bode.

### A escrever no levitador
- [ ] **17 · Alocação de polos por estados:** Ackermann, $N$, integrador, saturação.
- [ ] **18 · Discretização:** ZOH × Euler, critério de $T_s$.
- [ ] **19 · DLQR:** Riccati por programação dinâmica.
- [ ] **20 · DLQT:** três formulações.
- [ ] **21 · DLQT on-line:** mecanismos candidatos; falta escolher o mecanismo.
- [ ] **01 · Roteiro:** acrescentar um bloco com os itens da folha.
- [ ] **00 · Capa:** atualizar "Fases 1 a 3" para o novo escopo.

### A escrever no drone (`/formacao`)
- [ ] **Nova seção · Controle por estados no drone:** arquitetura em cascata (malha externa → setpoints do firmware).
- [ ] Alocação de polos e DLQR/DLQT na altitude, depois no longitudinal.

## Itens 2 e 3 · Modelos não linear e linear do drone

Seção **02 · Quadricóptero em espaço de estados** do caderno de Formação.

- [ ] Rotação ZYX explícita, $R e_3$ e $\dot\eta = W(\eta)\,\omega$.
- [ ] Modelo do rotor ($f_i=k_f\Omega_i^2$) e mixer $\Gamma$ em X.
- [ ] Tabela de parâmetros com fonte e status (massa com deck, inércia, $k_f$, $k_m$, PWM→empuxo).
- [ ] Hover formal ($T^*=mg$, $f_i^*=mg/4$) e Jacobiana como método.
- [ ] Nota ENU × NED (Cowling). As equações atuais já estão certas em ENU.
- [ ] Controlabilidade e observabilidade por subsistema.
- [ ] Registrar a versão do firmware em que as taxas (100 Hz, 500 Hz, 1 kHz) foram conferidas.
- [ ] **08 · Polos e estabilidade:** só usa Euler ($z=1+\Delta t\,s$); falta ZOH ($z=e^{sT_s}$) e a comparação.
- [ ] **12 · O que vamos praticar:** atualizar a Etapa 2 com os itens da folha.
- [ ] **13 · Referências:** Förster (2015), Lewis–Vrabie–Syrmos, Kiumarsi et al. (2014), Mahony et al. (2012), Khalil.

## Item 4 · Cursos

- [ ] Controle Digital, Sistemas Não Lineares e PDA-CM (PDA = Programação Dinâmica Aproximada). Caderno `/fundamentos` ou caixas `.key` nas seções.

## Dúvidas para o professor

- [ ] Significado de "CM" em PDA-CM.
- [ ] Mecanismo do DLQT on-line.
- [ ] Confirmar que a folha é a base da Etapa 2 do plano de estágio assinado.

## Fora do escopo da folha

Retirados deste levantamento em 09/11/2026: refazer a seção 04 (motor), seções 12 a 16 do levitador (malha fechada com $K_p$ e PID), widgets do levitador e a seção 10 de colisões do caderno de Formação.
