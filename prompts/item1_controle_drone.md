# Prompt: item 1 da folha, aplicado ao drone

Este arquivo tem duas partes.

- **Parte A** é o roteiro para você, Rynalde. Diz o que estudar antes de cada etapa, onde está o material no caderno e o que conferir no resultado.
- **Parte B** é o prompt que se entrega ao agente. Ele faz o trabalho na mesma ordem da Parte A, então você pode acompanhar etapa por etapa.

Item da folha: **1. Controle no espaço de estados (alocação de polos, DLQT, DLQT on-line), aplicado ao drone.**
Prazo: entregas fecham em 19/11/2026 (20/11 é feriado).

---

## Parte A · Roteiro para você

Para abrir o caderno no navegador: `cd caderno && npm run dev`, depois <http://localhost:3000>. Os links abaixo apontam para o arquivo-fonte de cada seção; entre parênteses vai o endereço no app.

### Etapa 0 · Ponto de partida: o modelo linear em hover

O item 1 depende do modelo linear (item 3). Para não esperar, começamos pelo subsistema de **altitude**, que é um integrador duplo e sai direto da linearização em hover.

Antes de começar, leia:

- [Caderno de Formação 02 · O quadricóptero em espaço de estados](../caderno/content/formacao/03-s2.html) (`/formacao#s2`), em especial a parte "Linearizando, passo a passo".
- [Caderno de Formação 01a · Massa-mola passo a passo](../caderno/content/formacao/02-s1a.html) (`/formacao#s1a`), para a mecânica de montar A, B, C, D.
- Plano, seções IV.C e IV.D: [PLANO_Q2](../PLANO_Q2_Levitador_Crazyflie.md).

Confira no resultado: $\delta\ddot z=\delta T/m$, A e B do integrador duplo, e a tabela dos 4 subsistemas (altitude, guinada, longitudinal, lateral).

### Etapa 1 · Controlabilidade e discretização

Leia:

- [Caderno do Levitador 08 · Espaço de estados](../caderno/content/levitador/08-estados.html) (`/levitador#estados`): controlabilidade e observabilidade, com o mesmo procedimento que vamos repetir no drone.
- [Caderno de Formação 08 · Polos e estabilidade](../caderno/content/formacao/09-s8.html) (`/formacao#s8`), parte "O PC calcula em tempo discreto": o mapa $z=e^{sT_s}$.
- Plano, seção IV.E.

Faça à mão: $A_d$ e $B_d$ do integrador duplo com ZOH. Compare com o que o agente obtiver.

### Etapa 2 · Alocação de polos

Leia:

- [Caderno de Formação 08 · Polos e estabilidade](../caderno/content/formacao/09-s8.html) (`/formacao#s8`): o que a posição de um polo diz sobre a resposta.
- [Caderno do Levitador 10 · Polos, zeros e lugar das raízes](../caderno/content/levitador/10-lgr.html) (`/levitador#lgr`).
- Plano, seção IV.A.4 (a mesma técnica no levitador, com valores de verificação).

Faça à mão: o ganho $K=[k_1\ k_2]$ que coloca os polos da altitude em dois valores escolhidos, igualando $\det(sI-A+BK)$ ao polinômio desejado.

### Etapa 3 · DLQR e DLQT

O caderno ainda **não tem** seção sobre DLQR nem DLQT. Use:

- Plano, seção III.3 (o que estudar e em que livro) e seção IV.A.6 (as três formulações do DLQT, com as recursões).
- Lewis, Vrabie e Syrmos, *Optimal Control*, cap. 2 (DLQR) e cap. 4 (LQT).

Confira no resultado: o resíduo da equação de Riccati, $|\lambda(A_d-B_dK)|<1$, e a diferença de erro de regime entre as três formulações.

### Etapa 4 · DLQT on-line

O mecanismo ainda **não está confirmado** com o professor. Leia o plano, seção IV.A.7, e a seção III.3 (Lewis e Vrabie, 2009; Kiumarsi et al., 2014). O agente só implementa em simulação e só depois que você escolher o candidato.

### Etapa 5 · Ligar ao relatório

Ao fim de cada dia, o que estiver verificado vai para o relatório diário em `relatorios/diario/`. Você lê e marca `stable`; o agente nunca faz isso.

---

## Parte B · Prompt para o agente

Copie o bloco abaixo inteiro.

```text
Tarefa: item 1 da folha do professor ("controle no espaço de estados: alocação de
polos, DLQT, DLQT on-line"), aplicado ao Crazyflie 2.X. Siga AGENTS.md à risca.

Contexto obrigatório (leia antes de escrever):
- AGENTS.md (escopo, regras de números, regras do bundle OKF).
- PLANO_Q2_Levitador_Crazyflie.md, seções III.3, IV.A.4 a IV.A.7, IV.C a IV.G.
- caderno/content/formacao/03-s2.html e 09-s8.html; caderno/content/levitador/08-estados.html.
- O relatório diário mais recente em relatorios/diario/, para saber em que ponto o trabalho está.

Entregáveis:
1. docs/item1_controle_drone.md — documento de estudo e projeto, em português, com uma
   seção por etapa abaixo. Cada etapa traz: equações, o que foi calculado, os números
   (só os que o script recalcula) e o link para a seção do caderno que a fundamenta.
2. scripts/controle_drone_item1.py — recalcula todos os números do documento
   (numpy, scipy, python-control). Indexe-o em relatorios/references/scripts/index.md.

Etapas, nesta ordem. Pare ao fim de cada uma, mostre o resultado e espere eu confirmar
antes de seguir:

E0. Subsistema de altitude a partir de IV.D: x=[δz, δż], u=δT, A, B, C=[1 0].
    Liste também os outros três subsistemas, sem projetar controle para eles ainda.
E1. Controlabilidade (posto) e observabilidade com saída só de posição. Discretização ZOH
    com dedução à mão de A_d, B_d e conferência numérica (expm da matriz aumentada).
    Justifique T_s pelos critérios de IV.E; não escolha T_s sem critério.
E2. Alocação de polos discreta na altitude: K por Ackermann e por place, pré-compensação N,
    e versão com integrador (sistema aumentado). Mostre a resposta ao degrau, u(t) e o pico
    de |u| frente ao empuxo máximo. Verifique λ(A_d−B_dK) contra os polos desejados (1e-8).
E3. DLQR e as três formulações de DLQT de IV.A.6 (horizonte finito; horizonte infinito com
    gerador de referência e desconto γ; LQI). Valide: resíduo da DARE < 1e-9,
    |λ| < 1, custo simulado = x0ᵀPx0 no regulador. Compare o erro de regime das três.
E4. DLQT on-line: NÃO implemente ainda. Escreva só a comparação dos três candidatos de
    IV.A.7 aplicada à altitude do drone e a pergunta a levar ao professor. Implemente
    depois, só em simulação, e só o candidato que eu escolher.
E5. Rascunho do relatório diário do dia, com o checklist de AGENTS.md.

Regras:
- Parâmetros do drone sem medição (massa com o deck, J, k_f, k_τ, empuxo máximo) entram
  como [DADO A OBTER] ou como valor de exemplo rotulado, com a fonte (ex.: 29 g do
  datasheet, sem o Lighthouse deck). Nunca como dado medido.
- Use ENU, como em IV.B.1.
- Nada fora do item 1 da folha: sem PID, sem correções das Fases do levitador, sem formação.
- Ao fim de cada etapa, liste o que eu devo conferir à mão e as seções do caderno
  (com caminho do arquivo e âncora do app, ex.: /formacao#s8) que cobrem o assunto.
  Se o caderno não cobrir o assunto, diga isso em vez de inventar um link.
- Não marque nada como stable nem adicione verified.
```
