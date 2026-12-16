---
type: Plano
title: "Plano de Estudos e Desenvolvimento Técnico — Quinzena 2"
description: Plano da quinzena: levitador como bancada e controle por espaço de estados do Crazyflie
---

# Plano de Estudos e Desenvolvimento Técnico — Quinzena 2

**Projeto integrado:** Levitador Pneumático + Crazyflie 2.1
**Período:** 09/11/2026 (seg) a 20/11/2026 (sex)
**Estagiário:** Rynalde (IFMA/Santa Inês). **Supervisor:** Prof. Dr. João Viana da Fonseca Neto (LCP/UFMA)
**Status:** rascunho (`draft`). Os valores numéricos de verificação foram recalculados em Python (NumPy/SciPy) a partir dos parâmetros das Fases 2 e 3. O script está em [`verificacao_levitador.py`](../levitator/verificacao_levitador.py).

> **Antes de tudo: três avisos de calendário e escopo**
>
> 1. **20/11/2026 é feriado nacional** (Dia da Consciência Negra, Lei 14.759/2023), e cai numa sexta-feira. Na prática o período tem **9 dias úteis (≈ 54 h)**, não 10. O cronograma fecha as entregas em **19/11** e deixa o dia 20 como reserva. Confirme com o professor a data da reunião de acompanhamento.
> 2. **O plano assinado e as anotações do professor divergem.** No plano assinado, a Etapa 2 (06/11–20/11) é "Síntese dos Algoritmos de Formação e Transmissão por Rádio" (atividades 2, 3 e 4 do cronograma: EKF/Crazyswarm, controle de formação, Crazyradio). As anotações manuscritas pedem espaço de estados, DLQT, modelagem não linear e linear do drone e cursos. Proposta de conciliação, a validar na primeira conversa com o professor: o modelo linearizado do drone e os controladores por estados **são a base** da "síntese dos algoritmos". Controle de formação por consenso usa exatamente o modelo de agente (cadeia de integradores) que vai sair da Frente 3. Registre a decisão no relatório diário (`CrazySim/relatory/`), indicando a Etapa 2.
> 3. **O "Plano de Trabalho" não veio entre os anexos.** Usei a transcrição fiel em `CrazySim/plano-de-trabalho/` (fonte `plano-assinado`). Também não usei nenhum parâmetro físico do Crazyflie que não esteja documentado. Onde falta um dado, isso está marcado como **[DADO A OBTER]**.

---

## Sumário

- [PARTE I — Diagnóstico documental](#parte-i--diagnóstico-documental)
- [PARTE II — Mapa de conhecimentos](#parte-ii--mapa-de-conhecimentos)
- [PARTE III — Plano de estudos detalhado](#parte-iii--plano-de-estudos-detalhado)
- [PARTE IV — Plano matemático](#parte-iv--plano-matemático)
- [PARTE V — Cronograma diário](#parte-v--cronograma-diário)
- [PARTE VI — Plano de implementação](#parte-vi--plano-de-implementação)
- [PARTE VII — Checklist de entrega](#parte-vii--checklist-de-entrega)
- [PARTE VIII — Continuidade](#parte-viii--continuidade)
- [Anexo A — Lista de dúvidas para o Prof. João Viana](#anexo-a--lista-de-dúvidas-para-o-prof-joão-viana)
- [Anexo B — Referências](#anexo-b--referências)

---

# PARTE I — Diagnóstico documental

## I.1 Fontes analisadas

| # | Fonte | Conteúdo | Natureza |
|---|---|---|---|
| F1 | Fase 1 — Levitador (solução, 2025.1) | Descrição da planta, modelagem do motor CC e do processo, linearização, FT $G(s)=\beta K/[s(s+\beta)(\tau s+1)]$, espaço de estados físico | Solução de avaliação de disciplina (resultado existente) |
| F2 | Fase 2 — Levitador | Repete a modelagem; parâmetros numéricos; $G(s)=4{,}842/[s(s+4{,}842)(s+1)]$; degrau/impulso, polos e zeros, LGR, Bode em MA e em MF com $K_p=1$ | Resultado existente |
| F3 | Fase 3 — Levitador | Especificações (Tabela 1); PID por Ziegler-Nichols 2, por LGR e por alocação de polos (com compensador $D_c$) | Resultado existente |
| F4 | Plano de Trabalho assinado (transcrição em `CrazySim/plano-de-trabalho/`) | Objetivos, 4 etapas, cronograma | Documento oficial |
| F5 | Foto das anotações do Prof. João Viana | 4 frentes: (1) espaço de estados, com alocação de polos, DLQT, DLQT on-line e aplicação ao levitador e ao drone; (2) modelagem não linear do drone; (3) modelo linear do drone para o projeto DLQT; (4) cursos: Controle Digital, Sistemas Não Lineares, PDA-CM | Diretriz do supervisor |
| F6 | Cowling et al. (2010), *J. Intell. Robot. Syst.* 60:285–316 | Modelo simplificado de quadrotor com 12 estados, linearização em hover e LQR para seguir trajetória | Referência científica (anexada) |
| F7 | Repositórios `CrazySim` e `Pneumatico` | SITL CrazySim, 3 × Crazyflie 2.1 com Lighthouse (`config/crazyflie_hw.yaml`), base de conhecimento do levitador | Contexto do laboratório |

## I.2 O que já existe (e foi conferido)

Recalculei os números das Fases 2 e 3:

| Item | Valor no documento | Recalculado | Situação |
|---|---|---|---|
| $\alpha = C_a\rho A/2$ | — | $1{,}7916\times10^{-3}$ kg/m | ok |
| $m = (mg)/g$ | $mg = 0{,}0294$ N | $m \approx 3{,}0$ g | ok (com $g = 9{,}81$) |
| $V_{eq}=\sqrt{mg/\alpha}$ | 4,051 m/s | 4,0510 m/s | ✔ |
| $\beta = 2g/V_{eq}$ | 4,842 s⁻¹ | 4,8433 s⁻¹ | ✔ |
| Polos de MA | $0,\,-1,\,-4{,}842$ | idem | ✔ |
| Margem de ganho em MA | 15,3 dB | $20\log_{10}5{,}842 = 15{,}33$ dB | ✔ (coerente com $K_u$) |
| $K_u$ (Routh), $P_u$ | 5,842; 2,85 s | $5{,}842$; $2\pi/\sqrt{4{,}842}=2{,}855$ s | ✔ |
| PID ZN | $K_p=3{,}505,\ K_i=2{,}46,\ K_d=1{,}248$ | idem | ✔ |
| PID por LGR | $K_p=2{,}84,\ K_i=1{,}42,\ K_d=1{,}704$ | idem (com $T_i=2$, $T_d=0{,}6$) | ✔ |
| PID + $D_c$ por alocação | $b=9{,}658,\ K_d=4{,}7988,\ K_p=29{,}582,\ K_i=30{,}98$ | raízes do polinômio de MF: $-6,\,-5,\,-2{,}5,\,-2$ | ✔ |
| Espaço de estados F1 (eq. 36) | $x=[z\ \dot z\ v_w]^T$ | controlável e observável (posto 3); FT recuperada $=4{,}843/(s^3+5{,}843s^2+4{,}843s)$ | ✔ (veja a ressalva C4) |

Desempenho **reportado** (ainda não reproduzido por você) contra a Tabela 1 da F3:

| Controlador | $M_p$ | $t_r$ | $t_s$ | BW | Atende? |
|---|---|---|---|---|---|
| $K_p=1$ (F2) | 25,7 % | 1,53 s | 8,81 s | 1,33 rad/s | não |
| PID ZN | 61,9 % | 0,588 s | 10,2 s | 2,84 rad/s | não ($M_p$, $t_s$) |
| PID LGR | 32,7 % | 0,629 s | 5,7 s | — | não ($M_p$, $t_s$) |
| PID + $D_c$, alocação | 5 % | 0,695 s | 2,97 s | 3,5 rad/s | **sim** |

## I.3 O que precisa ser corrigido ou verificado

**Correções de modelagem (afetam a validade física):**

- **C1. Equação (3), em todas as Fases, está corrompida.** O texto mostra "$v_a(t)\,t$". De (1) e (2), a forma correta é
  $\dfrac{K_t}{R_a}v_a = J_m\ddot\theta_m + \left(b+\dfrac{K_eK_t}{R_a}\right)\dot\theta_m$.
- **C2. A F1 identifica a velocidade do ar com a velocidade do eixo ($V_w=\dot\theta_m$).** Isso é dimensionalmente inconsistente: m/s contra rad/s. Ou existe implicitamente uma relação $V_w = k_w\dot\theta_m$ (lei do ventilador), com $k_w$ absorvido em $K$, ou o modelo do atuador precisa de outra forma. Consequência: $K$ tem unidade m/(s·V), e **o valor $K=1$ não tem base física declarada**.
- **C3. $\tau=1$ s e $K=1$ são valores assumidos, não identificados.** A FT numérica depende de $\beta$ (que vem de $C_a,\rho,A,m$) e desses dois placeholders. **[DADO A OBTER]**: identificar $K$ e $\tau$ experimentalmente, por exemplo com um degrau de tensão na ventoinha e medição da velocidade do ar (anemômetro) ou, indiretamente, pela resposta da bola.
- **C4. A equação de estado (35) da F1, $\ddot z=\beta v_w-\beta\dot z-2g$, é afim, não linear.** O termo $-2g=-\beta V_{eq}$ aparece porque $v_w$ está em valor absoluto. A matriz (36) só vale em **variáveis de desvio** $\delta z,\ \delta\dot z,\ \delta v_w = v_w-V_{eq},\ \delta v_a=v_a-v_{a,eq}$, com $v_{a,eq}=V_{eq}/K$. A F1 não declara isso. É a correção mais importante antes de implementar qualquer controlador por estados: a lei $u=-Kx$ calcula $\delta v_a$, e a tensão aplicada é $v_a=v_{a,eq}+\delta v_a$.
- **C5. A notação da linearização confunde $x$ com $x_0$.** O texto define "$x_0=(V_w-\dot z)/V_{eq}$" e depois "$x_0=1$". O correto é: variável $x=(V_w-\dot z)/V_{eq}$, ponto $x_0=1$. O resultado (21) está certo. Refaça a dedução pela Jacobiana (Parte IV.A.2).
- **C6. O modelo não depende da altura $z$.** O arrasto usa a área da bola e ignora a folga entre a bola e o tubo. Por isso há um integrador puro: qualquer altura é ponto de equilíbrio. Em bancadas reais, o fluxo varia com $z$ (perdas, jato que se dispersa). Isso é uma **hipótese a validar experimentalmente**, não um fato.

**Inconsistências entre documentos:**

- **C7. Sensor.** As Fases dizem "sensor ultrassônico" e "microcontrolador". A base de conhecimento `Pneumatico/knowledge/` descreve um sensor *Time-of-Flight* no topo do tubo e placas ESP8266. É preciso confirmar qual bancada será usada, porque isso muda o ruído, a taxa de amostragem e, portanto, $T_s$.
- **C8. Geometria.** $A=0{,}0025$ m² implica um diâmetro de bola de $\approx 5{,}64$ cm, e $m\approx3{,}0$ g. Uma bola de pingue-pongue oficial tem 4,0 cm ($A\approx1{,}26\times10^{-3}$ m²) e 2,7 g. **[DADO A OBTER]**: medir a bola real e o diâmetro interno do tubo.
- **C9. F2 e F3 escrevem "$m$ o peso do objeto".** $m$ é massa; $mg$ é o peso.

**Inconsistências internas da F3:**

- **C10. Erros tipográficos.** Há duas equações com o número (54). A comparação de polinômios cita a "Eq. (53)" quando deveria citar a (54). Na (58) aparece "$5{,}8422\,b$" no lugar de "$5{,}842\,b$", e na (59) aparece "$4{,}842\,b\,s$". Os valores finais estão corretos.
- **C11. O compensador $D_c(s)=s/(s+b)$ cancela o integrador do PID.** $C(s)D_c(s)=\dfrac{K_ds^2+K_ps+K_i}{s}\cdot\dfrac{s}{s+b}=\dfrac{K_ds^2+K_ps+K_i}{s+b}$, então **não sobra ação integral no controlador**. O erro nulo ao degrau de referência vem só do integrador da planta (tipo 1). Uma **perturbação constante na entrada da planta** (erro em $v_{a,eq}$, queda de tensão, bola diferente) produz erro de regime. Isso precisa ser discutido ao comparar com a realimentação de estados com integrador.
- **C12. Zeros de malha fechada.** O numerador $4{,}842(4{,}7988s^2+29{,}582s+30{,}98)$ tem zeros em $s\approx-1{,}34$ e $s\approx-4{,}83$. O zero em $-1{,}34$ fica mais lento que os polos dominantes e explica os 5 % de sobressinal com todos os polos reais. Uma realimentação de estados $u=-Kx+Nr$ **não introduz zeros**, e por isso se comporta de forma diferente com os mesmos polos.
- **C13. Especificações fracas na Tabela 1.** "Margem de ganho > 0 dB" e "margem de fase < 180°" não restringem nada de útil. Proponha, para validar com o professor: MG ≥ 6 dB, MF ≥ 45°, e um limite de esforço $|\delta v_a|\le$ **[DADO A OBTER: faixa de tensão do driver]**.

## I.4 O que está incompleto

- Nenhuma Fase traz **discretização**, **período de amostragem** ou **implementação digital**.
- O espaço de estados existe (F1), mas **sem análise** de controlabilidade, observabilidade ou forma canônica, e **sem projeto por realimentação de estados**.
- Não há **validação do modelo linear contra o não linear** (simulação lado a lado), nem **dados experimentais**: todas as respostas são simuladas.
- **Crazyflie:** não há modelagem própria. A F6 (Cowling) usa um quadrotor de 0,44 kg e 60 cm, em NED, com entradas $u_2..u_4=\ddot\phi,\ddot\theta,\ddot\psi$. Isso esconde a matriz de inércia e **não pode ser usado diretamente para o Crazyflie** (29 g, ENU no firmware Bitcraze, entradas reais em PWM).

## I.5 O que ainda precisa ser desenvolvido (novo)

1. Espaço de estados do levitador em variáveis de desvio, forma canônica controlável e transformação de similaridade.
2. Alocação de polos por estados (contínua e discreta), com $N$ e com integrador.
3. Modelo discreto (ZOH) do levitador e critério para escolher $T_s$.
4. DLQR, DLQT (após confirmar a definição) e uma investigação documentada do DLQT on-line.
5. Modelo não linear Newton–Euler do Crazyflie, ponto de hover, Jacobianas, decomposição em subsistemas e discretização.
6. Projeto de controle para o drone em arquitetura **cascata** com o firmware.
7. Siglas pendentes: **DLQT** (hipótese mais provável: *Discrete Linear Quadratic Tracking*, rastreador linear quadrático discreto; alternativa: grafia de DLQR) e **PDA-CM** (sem hipótese segura). As duas ficam **não confirmadas** até falar com o professor.

---

# PARTE II — Mapa de conhecimentos

## II.1 Pré-requisitos matemáticos (revisão rápida, sem dedicar dias inteiros)

| Tópico | Para quê | Onde aparece |
|---|---|---|
| Álgebra linear: autovalores, posto, inversa, similaridade, exponencial de matriz | Estabilidade, controlabilidade, mudança de base, ZOH ($e^{AT_s}$) | Todo o projeto |
| EDOs lineares e solução $x(t)=e^{At}x_0+\int e^{A(t-\sigma)}Bu\,d\sigma$ | Base da discretização exata | Levitador e drone |
| Cálculo multivariável: gradiente, Jacobiana, série de Taylor | Linearização | Levitador e drone |
| Transformadas de Laplace e Z | Ligação FT ↔ espaço de estados, contínuo ↔ discreto | Controle Digital |
| Otimização quadrática, formas quadráticas, matrizes definidas positivas | Custo LQ, Riccati, Lyapunov | DLQR/DLQT |
| Rotações: $SO(3)$, ângulos de Euler, quatérnios, produto vetorial | Cinemática do drone | Frente 2 |

## II.2 Dependências (ordem lógica)

```
Álgebra linear ─┬─> Espaço de estados (contínuo) ─┬─> Ctrb/Obsv ─> Alocação de polos ─┐
                │                                 └─> Lyapunov (contínuo/discreto) ───┤
Taylor/Jacobiana ─> Linearização ─────────────────────────────────────────────────────┤
Laplace/Z ─> Amostragem/ZOH ─> Espaço de estados discreto ─> Alocação discreta ───────┤
                                                       └─> DLQR (Riccati) ─> DLQT ─> DLQT on-line
Rotações ─> Cinemática ─> Newton–Euler ─> Modelo NL do drone ─> Hover ─> Jacobianas ─> Subsistemas ─> (mesmas ferramentas acima)
```

## II.3 Relação entre disciplinas e projetos

| Curso indicado | Conteúdo-chave | Uso no levitador | Uso no Crazyflie |
|---|---|---|---|
| Controle Digital | ZOH, $T_s$, transformada Z, espaço de estados discreto, estabilidade no círculo unitário | Implementação no microcontrolador; DLQT | Malhas a 100–500 Hz no firmware; setpoints via rádio |
| Sistemas Não Lineares | Equilíbrio, Jacobiana, Lyapunov, região de validade | Validade da linearização em torno de $V_{eq}$ | Hover, pequenos ângulos, acoplamentos |
| PDA-CM (sigla não confirmada) | **Não presumir a ementa.** Por relevância, verificar se cobre: aquisição, ruído, filtragem, estimação | Ruído do sensor de altura; estimar $\dot z$ | EKF embarcado, telemetria |

## II.4 Dependências entre os projetos

O levitador é uma planta **SISO de 3ª ordem** com integrador, cuja matemática você já conhece pelas Fases. Ele serve de **bancada de validação** das ferramentas: se o DLQT funciona e é verificável no levitador, a mesma função Python (`dlqt(Ad, Bd, C, Q, R, ...)`) vai para o drone. O drone acrescenta dimensão multivariável, cinemática de rotação, acoplamento e a arquitetura do firmware. A tabela de correspondência completa está em IV.G.

---

# PARTE III — Plano de estudos detalhado

Profundidade: **(F)** fundamental, para dominar e conseguir deduzir no quadro; **(O)** operacional, para saber usar e interpretar; **(C)** contextual, para saber que existe.

## III.1 Espaço de estados contínuo (dias 1–3)

| Assunto | Prof. | Por que | Exercício concreto | Referência |
|---|---|---|---|---|
| Escolha de estados, matrizes A, B, C, D | F | Base de tudo | Escrever o levitador com $x=[\delta z,\delta\dot z,\delta v_w]$ e, à mão, a forma canônica controlável de $G(s)$ | Ogata, *Eng. de Controle Moderno*, cap. 2 e 9; Chen, cap. 4 |
| Realização e similaridade $\bar x=Tx$ | F | Mostrar que F1-(36) e a forma canônica descrevem a mesma FT | Calcular $T = \mathcal C_{fis}\mathcal C_{can}^{-1}$ e conferir $\bar A=TAT^{-1}$ | Chen, cap. 4–6 |
| Controlabilidade e observabilidade | F | Condição de existência da alocação de polos e do observador | $\mathcal C=[B\ AB\ A^2B]$: mostrar que $\det\mathcal C=-K^3\beta^2/\tau^3\neq0$ (com $K=\tau=1$: $-23{,}46$) | Ogata, cap. 9; Chen, cap. 6 |
| Realimentação de estados e Ackermann | F | Frente 1 | Ganho para polos $\{-2,-2{,}5,-6\}$ (resposta: $K=[6{,}194\ \ 0{,}950\ \ 4{,}657]$, $N=6{,}194$) | Ogata, cap. 10 |
| Ação integral (servo tipo 1) | F | Rejeitar perturbação constante (ressalva C11) | Aumentar com $\dot x_I = r - y$ e alocar $\{-2,-2{,}5,-5,-6\}$ (resposta: $K_I=-30{,}97$, que coincide numericamente com o $K_i=30{,}98$ da F3) | Ogata, cap. 10; Franklin–Powell, cap. 7 |
| Observador de Luenberger | O | O estado $v_w$ não é medido; $\dot z$ vem de sensor ruidoso | Projetar um observador de ordem plena 3–5× mais rápido que a malha | Ogata, cap. 10 |

## III.2 Controle digital (dias 1, 4 e 5, e leitura diária)

| Assunto | Prof. | Exercício | Referência |
|---|---|---|---|
| Amostragem, aliasing, ZOH | F | Por que $T_s$ depende da banda da malha fechada e do sensor | Franklin–Powell–Workman, *Digital Control*, cap. 3–4; Åström–Wittenmark, cap. 2 |
| Discretização exata: $A_d=e^{AT_s}$, $B_d=\int_0^{T_s}e^{A\sigma}d\sigma\,B$ | F | Deduzir à mão para o integrador duplo; conferir no Python (ex.: levitador com $T_s=0{,}02$ s, parte IV.A.5) | idem |
| Euler direto ($A_d\approx I+AT_s$) | O | Comparar com o ZOH e medir o erro em função de $T_s$ | idem |
| Mapeamento $z=e^{sT_s}$ e estabilidade discreta | F | Polos contínuos desejados → polos discretos | Ogata, *Discrete-Time Control Systems*, cap. 4 |
| Transformada Z e FT discreta | O | `c2d` de $G(s)$ e comparação com $C(zI-A_d)^{-1}B_d$ | idem |
| Atraso de cômputo e de rádio | C→O | Por que o atraso importa no drone controlado via Crazyradio | Åström–Wittenmark, cap. 2 e 9 |

## III.3 Controle ótimo LQ (dias 4 e 5)

| Assunto | Prof. | Exercício | Referência |
|---|---|---|---|
| DLQR de horizonte finito: equação de Riccati a diferenças, por programação dinâmica | F | Deduzir à mão pelo princípio de Bellman com $V_k=x^TP_kx$ | Lewis–Vrabie–Syrmos, *Optimal Control* (3ª ed.), cap. 2 |
| DLQR de horizonte infinito: DARE e estabilidade | F | Resolver a DARE (`scipy.linalg.solve_discrete_are`) e verificar o resíduo e $\lvert\lambda(A_d-B_dK)\rvert<1$ | idem; Anderson–Moore |
| Escolha de Q e R (regra de Bryson) | O | Sintonizar $Q,R$ para cumprir a Tabela 1 | Franklin–Powell–Emami-Naeini, cap. 7 |
| **LQT discreto** (rastreamento): horizonte finito com sinal *feedforward* $v_k$ | F | Implementar as recursões da Tabela 4.4-1 de Lewis–Vrabie–Syrmos (conferir no livro) | Lewis–Vrabie–Syrmos, cap. 4 |
| LQT de horizonte infinito com sistema aumentado e fator de desconto | F | Formulação de Kiumarsi et al. (2014) | Kiumarsi, Lewis et al., *Automatica* 50(4), 2014 |
| LQI / servo LQ com integrador | F | Alternativa prática para eliminar erro de regime | Franklin–Powell–Workman, cap. 9 |
| ADP / Q-learning para LQ (base do "on-line") | O | Implementar *policy iteration* no levitador, com o modelo usado só para gerar dados | Lewis & Vrabie, *IEEE CSM* 2009; Kiumarsi 2014 |

**Ação recomendada:** procure no Lattes ou no Google Scholar do Prof. João Viana da Fonseca Neto os trabalhos dele sobre DLQR, programação dinâmica heurística e mínimos quadrados recursivos. A expressão "DLQT on-line" provavelmente segue a linha desses trabalhos. Ler pelo menos um antes da reunião é o modo mais rápido de confirmar a formulação pretendida, sem precisar adivinhar.

## III.4 Sistemas não lineares (dias 2, 6 e 7)

| Assunto | Prof. | Exercício | Referência |
|---|---|---|---|
| Pontos de equilíbrio e Jacobiana | F | Levitador: $f(x^*,u^*)=0$ ⇒ $V_{eq}$; drone: hover | Khalil, *Nonlinear Systems*, cap. 1–2 |
| Método indireto de Lyapunov (linearização) | F | Mostrar que o levitador linearizado tem um autovalor em 0 e que a linearização **não decide** a estabilidade do NL nesse caso | Khalil, cap. 4; Slotine–Li, cap. 3 |
| Método direto de Lyapunov; equação $A^TP+PA=-Q$ e versão discreta | O | Ligar a DARE à função de Lyapunov do sistema em malha fechada | Khalil, cap. 4 |
| Região de validade da linearização | O | Simular o NL contra o linear com degraus de 5, 20 e 50 % de $V_{eq}$ e quantificar o erro | — |
| Sistemas acoplados e linearização por realimentação | C | Saber que existe (Mellinger/Lee no firmware) | Slotine–Li, cap. 6 |

## III.5 Dinâmica de corpo rígido e quadricópteros (dias 6–8)

| Assunto | Prof. | Exercício | Referência |
|---|---|---|---|
| Referenciais inercial $\{W\}$ e do corpo $\{B\}$, ENU × NED | F | Converter as equações (8)–(10) de Cowling (NED) para ENU e explicar cada troca de sinal | Mahony, Kumar & Corke, *IEEE RAM* 2012; Beard & McLain, cap. 2 |
| Matriz de rotação ZYX, ângulos de Euler, singularidade em $\theta=\pm90°$ | F | Deduzir $R=R_z(\psi)R_y(\theta)R_x(\phi)$ e $R e_3$ | idem |
| Quatérnios | O | Converter quatérnio ↔ Euler (o EKF do Crazyflie usa quatérnio) | Sola, *Quaternion kinematics for the error-state KF* (arXiv 1711.02508) |
| Relação $\dot\eta = W(\eta)\,\omega$ | F | Deduzir $W(\eta)$ | Beard & McLain |
| Equações de Newton–Euler | F | Deduzir $m\dot v = -mg e_3 + R e_3 T$ e $J\dot\omega = \tau-\omega\times J\omega$ | Mahony et al. 2012 |
| Modelo de rotor $f_i=k_f\Omega_i^2$, $\tau_i=k_m\Omega_i^2$ e alocação (mixer) | F | Montar a matriz $\Gamma$ do Crazyflie em configuração X | Förster (2015), tese ETH sobre identificação do Crazyflie 2.0 |
| Arquitetura do firmware Crazyflie (estimador, controlador, distribuição de potência) | O | Documentar as malhas, as taxas e os pontos de entrada de setpoint (IV.F.1) | Documentação Bitcraze `crazyflie-firmware` |

---

# PARTE IV — Plano matemático

## IV.A Levitador pneumático

### IV.A.1 Modelo não linear (revisado)

**Atuador (motor CC, indutância desprezada):**

$$R_a i_a = v_a - K_e\dot\theta_m,\qquad J_m\ddot\theta_m = K_t i_a - b\dot\theta_m$$

| Símbolo | Significado | Unidade |
|---|---|---|
| $v_a$ | tensão de armadura (entrada) | V |
| $i_a$, $R_a$ | corrente e resistência de armadura | A, Ω |
| $K_e$, $K_t$ | constantes de FCEM e de torque | V·s/rad, N·m/A |
| $J_m$, $b$ | inércia do rotor + hélice; atrito viscoso | kg·m², N·m·s/rad |

Eliminando $i_a$: $\tau\,\ddot\theta_m + \dot\theta_m = K_m v_a$, com $\tau = J_mR_a/(bR_a+K_tK_e)$ [s] e $K_m = K_t/(bR_a+K_tK_e)$ [rad/(s·V)].

**Hipótese a explicitar (C2):** $V_w = k_w\dot\theta_m$ [m/s], o que dá
$$\tau\dot V_w + V_w = K v_a,\qquad K = k_wK_m\ \ [\text{m/(s·V)}].$$

**Processo (bola), pela 2ª lei de Newton**, eixo $z$ para cima:
$$m\ddot z = \tfrac12 C_a\rho A (V_w-\dot z)^2 - mg\ \ \Rightarrow\ \ \ddot z = g\left[\left(\frac{V_w-\dot z}{V_{eq}}\right)^2-1\right]$$
com $V_{eq} = \sqrt{mg/\alpha}$ e $\alpha=C_a\rho A/2$. As hipóteses são: escoamento quase estacionário, $C_a$ constante, arrasto de esfera isolada (sem efeito da parede), $V_w$ uniforme e independente de $z$, e $V_w>\dot z$ (o termo quadrático pressupõe escoamento relativo para cima; se $\dot z>V_w$, o correto seria $\text{sgn}(V_w-\dot z)(V_w-\dot z)^2$).

### IV.A.2 Equilíbrio e linearização (pela Jacobiana, em desvios)

Estados não lineares $\xi=[z,\ \dot z,\ V_w]^T$ e entrada $v_a$:
$$f(\xi,v_a)=\begin{bmatrix}\dot z\\ g\big[((V_w-\dot z)/V_{eq})^2-1\big]\\ (-V_w + K v_a)/\tau\end{bmatrix}$$

Equilíbrio, $f=0$: $\dot z^*=0$, $V_w^*=V_{eq}$, $v_a^* = V_{eq}/K$, e **$z^*$ arbitrário** (integrador).

Jacobianas no equilíbrio, usando $\partial f_2/\partial V_w = 2g(V_w-\dot z)/V_{eq}^2 \to 2g/V_{eq}=\beta$ e $\partial f_2/\partial\dot z = -\beta$:
$$A=\begin{bmatrix}0&1&0\\0&-\beta&\beta\\0&0&-1/\tau\end{bmatrix},\quad B=\begin{bmatrix}0\\0\\K/\tau\end{bmatrix},\quad C=[1\ 0\ 0],\quad D=0$$
com $x=\xi-\xi^*$ e $u=v_a-v_a^*$. Isso coincide com a F1-(36), **desde que interpretada em desvios** (C4).

### IV.A.3 Forma canônica controlável

$G(s)=\dfrac{b_0}{s^3+a_2s^2+a_1s+a_0}$, com $a_2=\beta+1/\tau$, $a_1=\beta/\tau$, $a_0=0$ e $b_0=\beta K/\tau$:
$$A_c=\begin{bmatrix}0&1&0\\0&0&1\\-a_0&-a_1&-a_2\end{bmatrix},\ B_c=\begin{bmatrix}0\\0\\1\end{bmatrix},\ C_c=[b_0\ 0\ 0]$$
Numericamente ($\tau=K=1$): $a_2=5{,}842$, $a_1=4{,}842$, $b_0=4{,}842$.
**Interpretação:** os estados canônicos são $y/b_0$ e suas derivadas. Eles não têm significado físico direto. Os estados de F1-(36) têm: posição, velocidade e velocidade do ar. Para implementar, prefira a realização física, porque o projeto de observador e o significado de Q no LQR ficam claros.

### IV.A.4 Alocação de polos por estados

- **Lei:** $u=-Kx+Nr$. Malha fechada: $\dot x=(A-BK)x+BNr$.
- **Equação característica:** $\det(sI-A+BK)=\alpha_c(s)$.
- **Ackermann:** $K=[0\ 0\ 1]\,\mathcal C^{-1}\alpha_c(A)$.
- **Pré-compensação:** $N = -\big[C(A-BK)^{-1}B\big]^{-1}$. É sensível a erro de modelo e **não rejeita perturbações**.
- **Com integrador:** $\dot x_I = r-y$, $u=-Kx-K_Ix_I$, e o sistema aumentado $\begin{bmatrix}A&0\\-C&0\end{bmatrix}$ é controlável (posto 4, verificado).
- **Valores de verificação** ($\tau=K=1$):
  - Polos $\{-2,-2{,}5,-6\}$: $K=[6{,}194\ \ 0{,}950\ \ 4{,}657]$, $N=6{,}194$.
  - Com integrador, polos $\{-2,-2{,}5,-5,-6\}$ (o mesmo conjunto da F3): $K=[39{,}23\ \ 6{,}790\ \ 9{,}657]$, $K_I=-30{,}97$.
- **Comparação obrigatória com a F3:** são formulações diferentes. A F3 aloca polos de **malha fechada entrada–saída** com um controlador dinâmico de ordem 2 (PID + $D_c$, que na prática é $(K_ds^2+K_ps+K_i)/(s+b)$) e usa só a medição de $z$. A realimentação de estados usa os 3 estados (ou um observador), não cria zeros e, com integrador, rejeita perturbação constante. Mesmo com polos iguais, as respostas diferem por causa dos zeros (C12). Mostre as duas curvas no mesmo gráfico.
- **Saturação:** limite a $u$ pela faixa do driver **[DADO A OBTER]** e reporte o pico de $|u|$. Polos rápidos ⇒ ganhos altos ⇒ saturação. Com integrador, implemente *anti-windup* (integração condicional).

### IV.A.5 Discretização

- $A_d=e^{AT_s}$, $B_d=\int_0^{T_s}e^{A\sigma}d\sigma\,B$. Na prática, o par sai de uma única exponencial da matriz aumentada $\exp\!\Big(\begin{bmatrix}A&B\\0&0\end{bmatrix}T_s\Big)$.
- **Critério para $T_s$, sem escolha arbitrária:** (i) $\omega_s \ge 20$ a $30\times\omega_{BW}$ da malha fechada desejada. Com BW ≈ 2–3,5 rad/s, isso dá $T_s \lesssim 0{,}06$–$0{,}1$ s. (ii) $T_s$ maior ou igual ao período real do sensor **[DADO A OBTER: taxa do sensor ultrassônico ou ToF, C7]**. (iii) Tempo de cômputo no microcontrolador muito menor que $T_s$. Candidatos a testar: 10, 20 e 50 ms.
- **Verificação ($T_s=0{,}02$ s, ZOH):**
  $A_d=\begin{bmatrix}1&0{,}019062&0{,}000932\\0&0{,}907678&0{,}091391\\0&0&0{,}980199\end{bmatrix}$,
  $B_d=\begin{bmatrix}6{,}27\times10^{-6}\\9{,}3185\times10^{-4}\\0{,}019801\end{bmatrix}$,
  autovalores $\{1;\ 0{,}9077;\ 0{,}9802\}=e^{\lambda_iT_s}$.
  Euler: $A_d^{E}=I+AT_s$ zera o elemento (1,3) e erra o (2,2) (0,9031 contra 0,9077). Use isso como exercício de comparação.

### IV.A.6 DLQR e DLQT

**DLQR (base):** minimizar $J=\sum_{k=0}^\infty x_k^TQx_k+u_k^TRu_k$, com $Q\succeq0$, $R\succ0$ e $(A_d,Q^{1/2})$ detectável. Solução:
$$P = Q + A_d^TPA_d - A_d^TPB_d(R+B_d^TPB_d)^{-1}B_d^TPA_d,\qquad K=(R+B_d^TPB_d)^{-1}B_d^TPA_d,\quad u_k=-Kx_k.$$

**DLQT (hipótese: rastreador LQ discreto). Três formulações para estudar e confirmar com o professor:**

1. **LQT de horizonte finito** (Lewis–Vrabie–Syrmos, cap. 4; conferir a notação no livro). Custo:
   $J=\tfrac12(Cx_N-r_N)^TS(Cx_N-r_N)+\tfrac12\sum_{k=0}^{N-1}\big[(Cx_k-r_k)^TQ(Cx_k-r_k)+u_k^TRu_k\big]$.
   Recursões para trás:
   $S_N=C^TSC$, $v_N=C^TSr_N$;
   $K_k=(B_d^TS_{k+1}B_d+R)^{-1}B_d^TS_{k+1}A_d$;
   $S_k=A_d^TS_{k+1}(A_d-B_dK_k)+C^TQC$;
   $v_k=(A_d-B_dK_k)^Tv_{k+1}+C^TQr_k$.
   Controle: $u_k=-K_kx_k+(B_d^TS_{k+1}B_d+R)^{-1}B_d^Tv_{k+1}$.
   Exige conhecer **toda a referência futura**, o que serve para trajetórias pré-planejadas (como as do drone).
2. **LQT de horizonte infinito com gerador de referência** (Kiumarsi et al., 2014): $r_{k+1}=Fr_k$ (degrau: $F=I$), estado aumentado $X_k=[x_k;r_k]$, $T=\mathrm{diag}(A_d,F)$, $B_1=[B_d;0]$, $Q_1=[C\ -I]^TQ[C\ -I]$, custo descontado $\sum\gamma^{i-k}(X^TQ_1X+u^TRu)$ com $0<\gamma<1$ (necessário quando $F$ tem autovalores no círculo unitário). Riccati: $P=Q_1+\gamma T^TPT-\gamma^2T^TPB_1(R+\gamma B_1^TPB_1)^{-1}B_1^TPT$. Ganho: $K=\gamma(R+\gamma B_1^TPB_1)^{-1}B_1^TPT$. Essa é a formulação natural para a versão **on-line** (item IV.A.7).
3. **Servo LQ com integrador discreto (LQI):** $x_{I,k+1}=x_{I,k}+T_s(r_k-y_k)$ e DLQR sobre o sistema aumentado. Valor de verificação: com $T_s=0{,}02$, $Q=\mathrm{diag}(100,1,0{,}1,50)$ e $R=1$, obtém-se $K=[13{,}98\ \ 2{,}470\ \ 3{,}999\ \ -6{,}788]$ e $\max|\lambda_{MF}|=0{,}986<1$. Isso só demonstra que o código funciona; **não é uma sintonia final**.

**Erro de regime.** Com a formulação 1 e referência constante, o erro tende a zero só se o modelo for exato. A formulação 2 com $\gamma<1$ deixa erro residual que diminui quando $\gamma\to1$. A formulação 3 garante erro nulo para referência e perturbação constantes. Documente essa diferença nos três casos simulados.

**Validação:** resíduo da DARE $<10^{-9}$; $|\lambda(A_d-B_dK)|<1$; custo $J$ simulado igual a $x_0^TPx_0$ (no regulador); métricas da Tabela 1; varredura de $Q/R$ (curva de esforço × desempenho).

### IV.A.7 DLQT on-line: investigação

O que **não** é DLQT on-line: recalcular um ganho offline em intervalos arbitrários.

Candidatos, em ordem de probabilidade de corresponder à intenção do professor (**a confirmar**):

| Mecanismo | Ideia | Exige modelo? | Custo computacional |
|---|---|---|---|
| (a) ADP / Q-learning, *policy iteration* | Estima $H$ em $Q(X,u)=[X;u]^TH[X;u]$ por mínimos quadrados (ou RLS) a partir de dados medidos e melhora a política $u=-H_{uu}^{-1}H_{uX}X$ | Não (*model-free*) | RLS de dimensão $(n+p)(n+p+1)/2$ por amostra |
| (b) Riccati recursivo com modelo identificado por RLS (LQ auto-ajustável) | Identifica $A_d, B_d$ on-line (RLS) e itera uma vez a equação de Riccati por amostra | Sim (estimado) | RLS mais uma iteração de Riccati |
| (c) Horizonte retrocedente | Resolve o LQT de horizonte finito a cada amostra com referência futura conhecida | Sim | Recursão de $N$ passos por amostra |

**Requisitos:** excitação persistente (ruído de sondagem em $u$ durante o aprendizado), política inicial estabilizante (no levitador, o ganho por alocação de polos), convergência do RLS (fator de esquecimento) e salvaguardas (saturação e retorno à política inicial).
**Implementação inicial (desejável até 20/11):** algoritmo (a) no levitador **simulado**, comparando o $H$ aprendido com o $H$ teórico calculado pela DARE. É um critério de verificação objetivo.

## IV.B Crazyflie 2.1: modelo não linear

### IV.B.1 Convenções

- $\{W\}$ inercial **ENU** ($z$ para cima), que é o referencial do firmware Bitcraze e do Crazyswarm2. Cowling (2010) usa NED: ao reaproveitar as equações dele, **inverta os sinais** de $z$ e da gravidade e revise os sinais de $\theta$.
- $\{B\}$ fixo no corpo, com origem no CG, $x_B$ para a frente e $z_B$ para cima.
- Rotação ZYX: $R=R_z(\psi)R_y(\theta)R_x(\phi)$, levando vetores de $\{B\}$ para $\{W\}$.
- Numeração e sentido de rotação dos motores, e o sinal do torque de guinada: **[DADO A OBTER na documentação Bitcraze]**. Não presuma; o sinal do mixer depende disso.

### IV.B.2 Estados, entradas e parâmetros

- **Estado (12):** $x=[\,p^T\ v^T\ \eta^T\ \omega^T]^T$, com $p=[x,y,z]$ (m), $v=\dot p$ (m/s), $\eta=[\phi,\theta,\psi]$ (rad) e $\omega=[p_b,q_b,r_b]$ (rad/s, no corpo).
- **Entradas:** forças dos rotores $f_i$ (N), $i=1..4$, ou, de forma equivalente, $u=[T,\tau_x,\tau_y,\tau_z]$.

| Parâmetro | Símbolo | Fonte |
|---|---|---|
| Massa | $m$ | Datasheet CF2.1: 29 g de decolagem, **sem** o Lighthouse deck. **[DADO A OBTER: pesar o conjunto real com o deck e a bateria na balança do LCP]** |
| Inércia | $J=\mathrm{diag}(J_{xx},J_{yy},J_{zz})$ | **[DADO A OBTER]**: Förster (2015) para o CF2.0 ou o modelo `cf2x_L250` de `utiasDSL/drone-models` (já na imagem do CrazySim). Confirmar a aplicabilidade ao CF2.1 com deck |
| Braço | $l$ | Distância do CG ao eixo do motor **[medir; datasheet: 92×92 mm de envergadura]** |
| Coef. de empuxo e de torque | $k_f$, $k_m$ (ou $k_\tau=k_m/k_f$) | **[DADO A OBTER]**: Förster (2015) ou ensaio em balança de empuxo |
| Mapa PWM → empuxo | $f_i=h(\mathrm{PWM}_i, V_{bat})$ | **[DADO A OBTER]**: Förster (2015); depende da tensão da bateria |
| Constante de tempo do motor | $\tau_m$ | **[DADO A OBTER]**: identificação |
| Arrasto translacional | $D=\mathrm{diag}(d_x,d_y,d_z)$ | Opcional; desprezível em hover |

### IV.B.3 Equações (Newton–Euler)

$$\dot p = v$$
$$m\dot v = -mg\,e_3 + R(\eta)\,e_3\,T\ \ (-\,D v)$$
$$\dot\eta = W(\eta)\,\omega,\qquad W(\eta)=\begin{bmatrix}1&\sin\phi\tan\theta&\cos\phi\tan\theta\\0&\cos\phi&-\sin\phi\\0&\sin\phi/\cos\theta&\cos\phi/\cos\theta\end{bmatrix}$$
$$J\dot\omega = \tau - \omega\times J\omega\ \ (\text{efeito giroscópico dos rotores desprezado})$$
$$\begin{bmatrix}T\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}=\Gamma\begin{bmatrix}f_1\\f_2\\f_3\\f_4\end{bmatrix},\quad \Gamma=\begin{bmatrix}1&1&1&1\\ \pm l/\sqrt2&\cdots&&\\ \pm l/\sqrt2&\cdots&&\\ \pm k_\tau&\cdots&&\end{bmatrix}\ \ (\text{configuração X; sinais conforme IV.B.1})$$

Com $R e_3=[\cos\phi\sin\theta\cos\psi+\sin\phi\sin\psi,\ \cos\phi\sin\theta\sin\psi-\sin\phi\cos\psi,\ \cos\phi\cos\theta]^T$.

**Hipóteses:** corpo rígido, CG no centro geométrico, $J$ diagonal, empuxo ao longo de $z_B$, sem efeito solo (atenção: perto do chão o efeito solo é forte em micro-drones), sem *flapping*, motores com dinâmica de primeira ordem $\dot f_i=(f_{i,cmd}-f_i)/\tau_m$ (opcional, mas aumenta a ordem para 16).

**Validade:** $|\theta|<90°$ (singularidade de Euler). Para manobras amplas, use quatérnios; o EKF do firmware já usa.

## IV.C Equilíbrio de hover

- **Translacional:** $v=0$, $\dot v=0$ ⇒ $R e_3T = mg\,e_3$ ⇒ $\phi^*=\theta^*=0$ e $T^*=mg$.
- **Rotacional:** $\omega^*=0$, $\tau^*=0$. $\psi^*$ é arbitrário (adote $\psi^*=0$).
- **Motores:** $f_i^*=mg/4$ (se o CG estiver centrado) e $\Omega_i^*=\sqrt{mg/(4k_f)}$; o PWM de hover sai de $h^{-1}$.
- **Estados de equilíbrio:** $p^*$ qualquer, $v^*=0$, $\eta^*=(0,0,\psi^*)$, $\omega^*=0$. **Entradas:** $u^*=[mg,0,0,0]$.

## IV.D Linearização (Jacobianas em hover, $\psi^*=0$)

$A=\partial f/\partial x|_*$, $B=\partial f/\partial u|_*$. Como $\omega\times J\omega$ é quadrático em $\omega$, a Jacobiana desse termo se anula em $\omega^*=0$, e $W(\eta^*)=I$. Resultado:

$$\delta\ddot x = g\,\delta\theta,\quad \delta\ddot y=-g\,\delta\phi,\quad \delta\ddot z=\delta T/m,\quad \delta\dot\phi=\delta p_b,\ \delta\dot\theta=\delta q_b,\ \delta\dot\psi=\delta r_b,\quad \delta\dot p_b=\delta\tau_x/J_{xx},\ \delta\dot q_b=\delta\tau_y/J_{yy},\ \delta\dot r_b=\delta\tau_z/J_{zz}$$

**Exercício de sinais:** compare com Cowling-(20) em NED, onde $\ddot x=-u_1\theta$ e $\ddot y = u_1\phi$, com $u_1=g$ normalizado. Explique as diferenças.

**Decomposição em 4 subsistemas desacoplados** (válida só perto do hover):

| Subsistema | Estados | Entrada | FT | Ordem |
|---|---|---|---|---|
| Altitude | $\delta z,\delta\dot z$ | $\delta T$ | $1/(ms^2)$ | 2 |
| Guinada | $\delta\psi,\delta r_b$ | $\delta\tau_z$ | $1/(J_{zz}s^2)$ | 2 |
| Longitudinal | $\delta x,\delta\dot x,\delta\theta,\delta q_b$ | $\delta\tau_y$ | $g/(J_{yy}s^4)$ | 4 |
| Lateral | $\delta y,\delta\dot y,\delta\phi,\delta p_b$ | $\delta\tau_x$ | $-g/(J_{xx}s^4)$ | 4 |

- Todos os autovalores ficam em $s=0$, com blocos de Jordan: o sistema é instável em malha aberta.
- Cada cadeia de integradores é controlável. Com medição de posição (Lighthouse) e de velocidade angular (giroscópio), o sistema é observável. Verifique por posto, e também com a saída só de posição.
- **Decisão MIMO × subsistemas:** projete por subsistemas (transparente e didático; mesmo formato de matriz do levitador) e **verifique** no modelo completo 12×12 que $K=\mathrm{blkdiag}(K_i)$ dá o mesmo resultado que o DLQR completo com $Q,R$ bloco-diagonais. Nesse caso, os dois devem coincidir. Os acoplamentos reaparecem no modelo **não linear**: teste com ângulos de 10°, 20° e 30°.

## IV.E Discretização do drone

- Integrador duplo, ZOH: $A_d=\begin{bmatrix}1&T_s\\0&1\end{bmatrix}$, $B_d=\frac1m\begin{bmatrix}T_s^2/2\\T_s\end{bmatrix}$. Deduza à mão e confira no código.
- **Critérios para $T_s$, que dependem de qual malha você controla:**
  - Malha interna (atitude/taxa) no firmware: **[confirmar no código da versão em uso]**; nas versões recentes do `crazyflie-firmware`, o laço do estabilizador roda a 1 kHz, atitude/taxa a 500 Hz e posição a 100 Hz.
  - Malha externa sua, via cflib ou Crazyswarm2 pelo rádio: $T_s$ fica limitado pela taxa de envio de setpoints e pela latência do Crazyradio. **[DADO A OBTER: medir a latência ida e volta e o jitter no LCP]**. A banda da malha externa precisa ficar bem abaixo da banda da malha interna (separação de escalas de tempo, fator 5–10).

## IV.F Controle do drone

### IV.F.1 Arquitetura do firmware (para documentar antes de projetar)

Estimador (complementar ou **EKF**, com Lighthouse) → controlador (opções no firmware: PID em cascata, que é o padrão, Mellinger, INDI, Brescianini, Lee; **confirmar a lista na versão instalada**) → distribuição de potência (mixer) → PWM. Pontos de entrada de comando pelo cflib/Crazyswarm2: `send_setpoint(roll, pitch, yawrate, thrust)`, setpoints de velocidade, de posição e *full-state* (`cmd_full_state`). **Verificar a convenção de sinais** de cada um, porque há inversões históricas de sinal de pitch em algumas APIs. O firmware também permite um **controlador out-of-tree** (aplicação embarcada); isso é uma opção para as Quinzenas 3 e 4, não para agora.

### IV.F.2 Duas arquiteturas candidatas

| | (A) Cascata (recomendada até 20/11) | (B) Substituição completa |
|---|---|---|
| O que você projeta | Malha externa: posição → ângulos e empuxo (ou velocidade) | Todos os 12 estados → torques e empuxo |
| Modelo usado | Subsistemas de posição, com a malha interna fechada aproximada por $1/(\tau_a s+1)$ identificada no CrazySim e depois no drone real | Modelo linear completo |
| Risco | Baixo: as malhas internas testadas permanecem | Alto: exige firmware próprio |
| Transferência do levitador | Direta: estruturas de 3ª/4ª ordem com integrador | Indireta |

**Estados internos × referências:** estabilizar atitude é regular $\phi,\theta,\psi,\omega$ em torno de zero (problema de regulação, o DLQR). Seguir posição ou trajetória é fazer $p\to r(t)$ (problema de rastreamento, o DLQT). Em hover, $\theta$ e $\phi$ funcionam como "entradas virtuais" de $\ddot x$ e $\ddot y$.

### IV.F.3 Sequência de projeto

1. Altitude: alocação de polos e DLQR com integrador (para compensar o erro de $m$ e de $k_f$).
2. Longitudinal/lateral na arquitetura (A).
3. DLQT de horizonte finito para uma trajetória conhecida (círculo ou degrau suavizado) no modelo não linear.
4. Testes de robustez: perturbação de força (vento), ruído de posição (use o ruído **medido** do Lighthouse, Quinzena 3) e saturação de empuxo (empuxo máximo **[DADO A OBTER]**).

## IV.G Correspondência Levitador → Crazyflie

| Ferramenta | Levitador | Crazyflie | Transfere direto? | Adaptação |
|---|---|---|---|---|
| Modelo NL | 1 EDO de 2ª ordem + atuador de 1ª ordem; não linearidade quadrática | 12 EDOs; não linearidades trigonométricas e bilineares | Método sim | Rotações, MIMO |
| Equilíbrio | $V_{eq}$; $z^*$ livre | $T^*=mg$; $p^*$ e $\psi^*$ livres | Sim | — |
| Linearização | Jacobiana escalar | Jacobiana 12×12 (SymPy) | Sim | Pequenos ângulos |
| Espaço de estados | 3×3 | 12×12 → 4 blocos | Sim | Escolha de saídas |
| Ctrb/Obsv | posto 3 | posto por bloco e global | Sim | Saídas reais: Lighthouse + IMU |
| Discretização | ZOH, $T_s$ ≈ 10–50 ms | ZOH; duas escalas de tempo | Sim | Atraso de rádio |
| Alocação de polos | SISO, Ackermann | Por bloco; MIMO via `place` | Parcial | Ackermann só para SISO |
| DLQR/DLQT | SISO | MIMO, $Q,R$ por bloco | Sim | Ponderação entre eixos |
| DLQT on-line | Bancada segura para aprender | Arriscado em voo real | Ainda não | Só em simulação até haver garantias |
| Rastreamento | Degrau de altura | Trajetória 3D | Sim | Referência futura conhecida |
| Estabilidade | Polos e Lyapunov | Polos no linear; simulação no NL | Parcial | Região de validade |

---

# PARTE V — Cronograma diário

Base: 6 h/dia em 3 blocos de 2 h. Seus relatórios mostram início às 14:00; ajuste os horários, mas mantenha os blocos. **B1** é teoria, **B2** é matemática no papel, **B3** é código e documentação. Quarenta minutos do B1 vão para os cursos (Controle Digital, Sistemas Não Lineares, PDA-CM) conforme o tema do dia.

| Data | B1 — Teoria (2 h) | B2 — Matemática (2 h) | B3 — Código e doc. (2 h) | Resultado esperado | Critério de conclusão |
|---|---|---|---|---|---|
| **Seg 09/11** | Leitura deste diagnóstico (Parte I); Controle Digital: amostragem e ZOH | Refazer C1–C5 à mão (motor, equilíbrio, Jacobiana em desvios) | Ambiente (`uv` + numpy, scipy, python-control, sympy, matplotlib, jupyter) e estrutura do repositório; **enviar ao professor as dúvidas 1–4 do Anexo A** | Repositório criado; dúvidas enviadas | `pytest` roda; e-mail ou mensagem enviada |
| **Ter 10/11** | Espaço de estados: realizações, similaridade, ctrb/obsv (Ogata, cap. 9) | Forma canônica controlável; $T$ de similaridade; $\det\mathcal C$ simbólico | `modelagem_levitador.py` (NL × linear) e `espaco_estados_levitador.py` | Gráfico NL × linear para degraus de 5/20/50 % | FT da realização = $G(s)$ da F2 (teste); erro NL × linear quantificado |
| **Qua 11/11** | Alocação de polos, Ackermann, $N$, integrador (Ogata, cap. 10); Sist. Não Lineares: Lyapunov indireto | Deduzir $K$ por Ackermann à mão para $\{-2,-2{,}5,-6\}$ | `controle_alocacao_polos.py`: sem e com integrador, saturação; comparação com o PID+$D_c$ da F3 | Tabela de métricas × Tabela 1 | $K$ igual ao valor de IV.A.4; $\lambda(A-BK)$ conferidos; perturbação de entrada mostra a diferença C11 |
| **Qui 12/11** | Controle Digital: ZOH exato × Euler, plano Z; DLQR por programação dinâmica (Lewis, cap. 2) | Dedução da Riccati a diferenças; $A_d,B_d$ do integrador duplo à mão | `discretizacao_levitador.py`; alocação discreta; DLQR | $A_d,B_d$ para 10/20/50 ms; DLQR estável | $A_d$ igual a IV.A.5; resíduo da DARE $<10^{-9}$ |
| **Sex 13/11** | LQT (Lewis, cap. 4); Kiumarsi 2014 (seções 2–3) | Recursões do LQT de horizonte finito; sistema aumentado com $\gamma$ | `controle_dlqt.py`: formulações 1, 2 e 3; **relatório parcial da semana** | DLQT rastreando degrau e senoide | Erro de regime documentado nos 3 casos; relatório diário escrito |
| **Seg 16/11** | Rotações ZYX, Euler, quatérnios, ENU × NED; firmware Bitcraze (estimador, controladores, taxas) | Dedução de Newton–Euler; $W(\eta)$; $R e_3$; mixer $\Gamma$ | Documento da arquitetura do firmware (com as taxas confirmadas no código); tabela de parâmetros com fontes | Modelagem NL escrita (LaTeX ou Markdown) | Cada equação com variáveis, unidades e hipóteses |
| **Ter 17/11** | Sist. Não Lineares: equilíbrio e validade da linearização; Förster 2015 (parâmetros) | Hover; Jacobianas à mão para o bloco longitudinal | `modelagem_crazyflie.py` (NL simbólico + numérico) e `linearizacao_crazyflie.py` (SymPy + teste por diferenças finitas) | $A,B$ 12×12; 4 subsistemas; ctrb/obsv | $f(x^*,u^*)=0$; Jacobiana simbólica = numérica; postos verificados |
| **Qua 18/11** | Arquitetura em cascata; PDA-CM conforme a ementa recebida (estimação e filtragem) | Discretização dos blocos; escolha de $Q,R$ (Bryson) | `controle_crazyflie.py`: altitude e longitudinal (alocação + DLQR/DLQT) no modelo NL; *(desejável)* Q-learning no levitador | Simulações de hover, degrau e trajetória | Malha fechada estável no NL até ±20°; métricas calculadas |
| **Qui 19/11** | Revisão geral: ensaiar a explicação no quadro (Riccati, Ackermann, linearização) | Revisão das deduções e da lista de dúvidas | `comparacao_controladores.py`; **relatório técnico da Q2**; slides (10–12); `README` do repositório | Pacote de entrega completo | Checklist da Parte VII marcado |
| **Sex 20/11** | **Feriado nacional.** Reserva ou reunião, se o professor confirmar | — | — | — | — |

**Horas por frente (≈ 54 h):** levitador ≈ 22 h; drone (modelo e controle) ≈ 18 h; cursos ≈ 6 h (distribuídas no B1); documentação e relatórios ≈ 6 h; reunião e dúvidas ≈ 2 h.

**Prioridades:**
- **Obrigatório até 20/11:** entregáveis 1, 2, 3, 4, 5 (formulação 3 implementada; 1 e 2 formuladas), 6, 7, 8, 10, 12, 13 e 14 da lista abaixo.
- **Desejável:** entregável 9 completo (depende dos parâmetros), 11 com simulação NL, DLQT on-line por Q-learning no levitador, observador de Luenberger.
- **Pode continuar nas Q3/Q4:** identificação experimental de $K,\tau$ e dos parâmetros do drone; testes no CrazySim e em voo real; controlador out-of-tree; DLQT on-line no drone.

---

# PARTE VI — Plano de implementação

## VI.1 Ambiente

- Python ≥ 3.11 com `uv`: `numpy`, `scipy`, `control` (python-control), `sympy`, `matplotlib`, `jupyter`, `pytest`.
- MATLAB/Simulink: opcional, como verificação cruzada (`c2d`, `dlqr`, `place`), se a UFMA tiver licença disponível.

**Estrutura sugerida** (este diretório, `Controle/`):

```
Controle/
├── pyproject.toml
├── src/controle/
│   ├── modelagem_levitador.py        ├── controle_dlqt.py
│   ├── espaco_estados_levitador.py   ├── modelagem_crazyflie.py
│   ├── discretizacao_levitador.py    ├── linearizacao_crazyflie.py
│   ├── controle_alocacao_polos.py    ├── controle_crazyflie.py
│   └── comparacao_controladores.py   └── parametros.py   # TODOS os parâmetros, com fonte e status
├── notebooks/   (um por frente; só chamam src/)
├── tests/
├── figs/
└── docs/        (modelagem, relatório Q2, dúvidas)
```

Regra de rastreabilidade: cada parâmetro em `parametros.py` tem `valor`, `unidade`, `fonte` e `status ∈ {documentado, assumido, identificado}`. Por exemplo, $\tau=1$ e $K=1$ do levitador entram como **assumido**.

## VI.2 Especificação dos módulos

| Módulo | Objetivo | Entradas | Saídas | Equações | Testes | Gráficos |
|---|---|---|---|---|---|---|
| `modelagem_levitador.py` | Modelo NL e equilíbrio | parâmetros físicos; $v_a(t)$ | $\xi(t)$; $V_{eq}$, $v_a^*$ | IV.A.1–2 | $f(\xi^*,v_a^*)=0$; $V_{eq}=4{,}051$ | NL × linear para degraus de 5/20/50 % |
| `espaco_estados_levitador.py` | A, B, C, D físico e canônico; ctrb/obsv; $T$ | $\beta,K,\tau$ | matrizes, postos, $T$ | IV.A.2–3 | `ss2tf` = $G(s)$ da F2; $TAT^{-1}=A_c$ | Mapa de polos |
| `discretizacao_levitador.py` | ZOH × Euler | $A,B,T_s$ | $A_d,B_d$ | IV.A.5 | $A_d = $ `expm(A*Ts)`; $\lambda_d=e^{\lambda T_s}$ | Resposta contínua × discreta; erro × $T_s$ |
| `controle_alocacao_polos.py` | $K$, $N$, integrador, anti-windup | $A,B,C$, polos | $K,N,K_I$ | IV.A.4 | $\lambda(A-BK)$ = polos desejados ($10^{-8}$) | Degrau; perturbação; $u(t)$ com saturação; comparação com a F3 |
| `controle_dlqt.py` | DLQR, LQT finito, LQT com $\gamma$, LQI; (desejável) Q-learning | $A_d,B_d,C,Q,R,r_k,\gamma$ | ganhos, $P$, trajetórias | IV.A.6–7 | resíduo da DARE; $J_{sim}=x_0^TPx_0$; $H$ aprendido → $H$ teórico | Rastreamento; $J$ × iteração; varredura $Q/R$ |
| `modelagem_crazyflie.py` | Newton–Euler 12 estados (+ motores opcionais) | parâmetros (símbolos ou valores), $u(t)$ | $x(t)$ | IV.B | hover em equilíbrio; energia sem empuxo (queda livre) | Trajetória 3D; ângulos |
| `linearizacao_crazyflie.py` | Jacobianas simbólicas, hover, blocos | modelo SymPy | $A,B$, subsistemas, postos | IV.C–D | simbólica = diferenças finitas; blocos = completo | Esparsidade de $A,B$ (`spy`) |
| `controle_crazyflie.py` | Cascata: altitude + longitudinal/lateral | blocos discretos, $Q,R$ | ganhos; simulação no NL | IV.F | estabilidade no NL até ±20° | Degrau de posição, trajetória, perturbação |
| `comparacao_controladores.py` | Métricas padronizadas | respostas | tabelas CSV/Markdown | Parte VI.3 | métricas conferidas com `control.step_info` | Gráficos lado a lado |

Todos os scripts usam semente fixa, gravam figuras em `figs/` com nome versionado e geram a tabela de métricas automaticamente. Isso é o que torna o trabalho **reproduzível**.

## VI.3 Métricas

**Levitador** (Tabela 1 da F3, com a ressalva C13): $t_r$, $t_s$ (2 %), $M_p$, $t_p$, erro de regime ao degrau **e à perturbação de entrada**, banda (−3 dB), MG/MF na entrada da planta, $\max|u|$ e $\sum u_k^2$.

**Crazyflie:** RMSE de posição por eixo e 3D; erro máximo; erro de atitude (RMS); $t_s$ e $M_p$ por eixo; erro de rastreamento em trajetória; esforço ($\sum\|u-u^*\|^2$, % de tempo em saturação); rejeição de perturbação (pico e tempo de recuperação); margem de estabilidade (maior ângulo inicial que ainda converge no NL).

---

# PARTE VII — Checklist de entrega

Legenda (preencha em 19/11): ☐ pendente, ◐ parcial, ☑ concluído.

| # | Entregável | Versão mínima aceitável | Versão completa | Evidência |
|---|---|---|---|---|
| 1 | Documento da modelagem do levitador | Dedução revisada com C1–C6 corrigidos | + validação NL × linear e tabela de parâmetros com status | `docs/modelagem_levitador.md` + figura |
| 2 | Espaço de estados do levitador | Física (desvios) + ctrb/obsv | + canônica, $T$, interpretação | módulo + teste `ss2tf` |
| 3 | Modelo discreto | ZOH para um $T_s$ justificado | 3 valores de $T_s$ + Euler + critério | figura contínuo × discreto |
| 4 | Alocação de polos por estados | $K$, $N$, simulação | + integrador, saturação, comparação com a F3 | tabela de métricas |
| 5 | DLQT | Formulação matemática das 3 variantes + LQI implementado | 3 implementadas e comparadas | figuras e tabela |
| 6 | Revisão do DLQT on-line | Texto com os candidatos (a)/(b)/(c) e as pendências | + Q-learning no levitador convergindo para a DARE | doc + figura de convergência |
| 7 | Modelagem NL do Crazyflie | Equações com convenções e hipóteses | + simulação NL | `docs/modelagem_crazyflie.md` |
| 8 | Modelo linearizado em hover | $A,B$ simbólicas e blocos | + verificação numérica | módulo + testes |
| 9 | Modelo discreto do drone | Simbólico em $T_s$ e $m$ | Numérico com parâmetros documentados | — |
| 10 | Ctrb/Obsv | Postos por bloco | + análise com saídas reais | tabela |
| 11 | Proposta de controle do drone | Arquitetura em cascata justificada + projeto para altitude | + longitudinal no NL | figuras |
| 12 | Repositório | Estrutura + módulos do levitador | Todos os módulos + testes + README | `pytest` verde |
| 13 | Relatório da Q2 | Diário em `CrazySim/relatory/` + resumo | Relatório técnico (8–12 p.) | arquivo |
| 14 | Lista de dúvidas | Anexo A atualizado | + respostas recebidas | doc |

---

# PARTE VIII — Continuidade

| Resultado da Q2 | Uso na Q3 (21/11–05/12) | Uso na Q4 (06/12–18/12) |
|---|---|---|
| Modelo linear (cadeia de integradores) | Base do **controle de formação por consenso / líder-seguidor**: cada agente como integrador duplo em $x,y,z$ | Análise de convergência (autovalores do Laplaciano × ganhos) |
| Discretização e $T_s$ | Taxa de envio de setpoints a vários drones via Crazyradio | Interpretação dos logs (frequência, jitter) |
| Malha externa em cascata | Voo individual no CrazySim e depois no drone real (degraus pequenos em hover) | Comparação com o PID padrão do firmware |
| Métricas padronizadas | Ensaios Lighthouse: ruído estático/dinâmico, precisão | Estatística, gráficos 3D, erro de formação |
| Parâmetros identificados | Ajuste de $m$ e da curva PWM–empuxo; identificação da malha de atitude por logs | Validação do modelo contra o voo real |
| DLQT on-line (simulação) | Só em simulação, com salvaguardas | Discussão no Relatório Final como trabalho futuro |

**Próximos passos experimentais:**
1. Pesar o conjunto real.
2. Medir a latência do rádio.
3. Fazer degraus de atitude em hover para identificar $\tau_a$.
4. Medir o ruído de posição Lighthouse com o drone parado.
5. No levitador: degrau de tensão para identificar $K$ e $\tau$, e medir a bola, o tubo e o sensor (C3, C7, C8).

**Aplicação no LCP:** o levitador fica como bancada didática de DLQT e ADP; o Crazyflie, como plataforma de formação. O mesmo código Python (`controle_dlqt.py`) atende aos dois.

---

# Anexo A — Lista de dúvidas para o Prof. João Viana

Envie as dúvidas 1 a 4 na segunda-feira, 09/11:

1. **DLQT:** qual é a expansão exata da sigla? É o rastreador linear quadrático discreto (horizonte finito com *feedforward*, horizonte infinito com sistema aumentado e desconto, ou servo com integrador)?
2. **DLQT on-line:** a formulação pretendida é por programação dinâmica aproximada / Q-learning, por Riccati recursivo com identificação RLS, ou outra? Há algum artigo seu ou do LCP que eu deva seguir?
3. **PDA-CM:** qual é o nome completo e a ementa? Há material do curso?
4. **Prioridade:** o plano assinado prevê, para a Etapa 2, formação + Crazyradio + EKF. Posso tratar a modelagem e o controle por estados como a base da "síntese dos algoritmos" e deslocar a parte experimental de formação para a Q3?
5. Qual bancada do levitador será usada (sensor ultrassônico ou ToF; microcontrolador ou ESP8266)? Existem valores identificados de $K$ e $\tau$ e uma faixa de tensão do driver?
6. A ressalva C11 (o compensador $s/(s+b)$ cancela o integrador do PID na F3) foi intencional?
7. Para o drone, a meta é a malha externa em cascata sobre o firmware ou a substituição do controlador embarcado?
8. Há balança de precisão e/ou bancada de empuxo no LCP para identificar $m$, $k_f$ e a curva PWM–empuxo?
9. Qual é a data da reunião de acompanhamento, já que 20/11 é feriado?

# Anexo B — Referências

**Controle (livros clássicos):**
- Ogata, K. *Engenharia de Controle Moderno*, 5ª ed. Pearson.
- Ogata, K. *Discrete-Time Control Systems*, 2ª ed. Prentice Hall.
- Franklin, G. F.; Powell, J. D.; Workman, M. *Digital Control of Dynamic Systems*, 3ª ed.
- Franklin, G. F.; Powell, J. D.; Emami-Naeini, A. *Feedback Control of Dynamic Systems*.
- Chen, C.-T. *Linear System Theory and Design*, 4ª ed. Oxford.
- Åström, K. J.; Wittenmark, B. *Computer-Controlled Systems*, 3ª ed.; *Adaptive Control*, 2ª ed.

**Controle ótimo e ADP:**
- Lewis, F. L.; Vrabie, D.; Syrmos, V. *Optimal Control*, 3ª ed. Wiley, 2012 (caps. 2 e 4: DLQR e LQT).
- Anderson, B. D. O.; Moore, J. B. *Optimal Control: Linear Quadratic Methods*. Dover.
- Kiumarsi, B.; Lewis, F. L. et al. "Reinforcement Q-learning for optimal tracking control of linear discrete-time systems with unknown dynamics". *Automatica* 50(4), 2014.
- Lewis, F. L.; Vrabie, D. "Reinforcement learning and adaptive dynamic programming for feedback control". *IEEE Circuits and Systems Magazine*, 2009.
- Trabalhos do Prof. João Viana da Fonseca Neto sobre DLQR, programação dinâmica heurística e RLS (consultar Lattes e Google Scholar).

**Sistemas não lineares:**
- Khalil, H. K. *Nonlinear Systems*, 3ª ed.
- Slotine, J.-J.; Li, W. *Applied Nonlinear Control*.

**Quadricópteros e Crazyflie:**
- Mahony, R.; Kumar, V.; Corke, P. "Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor". *IEEE Robotics & Automation Magazine*, 2012.
- Beard, R.; McLain, T. *Small Unmanned Aircraft: Theory and Practice*. Princeton, 2012.
- Förster, J. *System Identification of the Crazyflie 2.0 Nano Quadrocopter*. Tese de mestrado, ETH Zürich, 2015.
- Luis, C.; Le Ny, J. "Design of a Trajectory Tracking Controller for a Nanoquadcopter". arXiv:1608.05786, 2016.
- Cowling, I. D. et al. "Direct Method Based Control System for an Autonomous Quadrotor". *J. Intell. Robot. Syst.* 60:285–316, 2010 (anexado).
- Bitcraze: documentação do `crazyflie-firmware` (estimadores, controladores, distribuição de potência), do `cflib` e o datasheet do Crazyflie 2.1 (Rev. 3).
- Sola, J. "Quaternion kinematics for the error-state Kalman filter". arXiv:1711.02508.
