# Prompt mestre: plataforma experimental de IA multiagente sobre CrazySim

Base experimental da dissertação do MEIA (ISEP, Porto). Prompt recebido em 2026-11-25, guardado como está, para usar com um agente de programação.

Título provisório: *Capability-Aware Distributed Multi-Agent Negotiation for Resilient Autonomous Robotic Systems*.

## 1. Contexto científico

Atue como investigador sénior e engenheiro de software especializado em:

- Inteligência Artificial Distribuída;
- Sistemas Multiagente;
- Robótica autónoma;
- Teoria de Controle;
- Otimização e alocação de tarefas;
- Crazyflie, CrazySim, MuJoCo e firmware Bitcraze;
- Metodologia científica experimental.

A investigação pretende determinar em que condições a negociação distribuída, sensível às capacidades físicas residuais dos agentes, melhora a continuidade de missões cooperativas perante degradações operacionais.

O foco científico é a tomada de decisão multiagente, e não o desenvolvimento de um novo controlador de voo.

## 2. Primeira tarefa: compreender o repositório

Antes de implementar qualquer funcionalidade:

1. Analise integralmente a estrutura do repositório.
2. Leia os READMEs, configurações, dependências e documentação disponível.
3. Identifique a versão e a arquitetura do CrazySim.
4. Identifique como o firmware Crazyflie comunica com o simulador físico.
5. Identifique as interfaces disponíveis para telemetria, comando e simulação multi-drone.
6. Procure implementações existentes de LQR, controle de trajetória, formação, planicidade diferencial e injeção de perturbações.
7. Verifique como executar os exemplos existentes.
8. Identifique quais funcionalidades estão implementadas, quais estão incompletas e quais deverão ser desenvolvidas.

Produza um diagnóstico técnico fundamentado nos ficheiros reais do repositório. Não invente APIs, nomes de variáveis, comandos, dependências ou funcionalidades inexistentes. Preserve o código existente e utilize uma arquitetura modular.

## 3. Objetivo do MVP

Construir uma experiência reproduzível envolvendo três Crazyflies simulados, cada um representado por um agente autónomo de software.

Os agentes devem:

- Conhecer a sua capacidade operacional estimada;
- Conhecer as exigências físicas das funções disponíveis;
- Avaliar a compatibilidade entre capacidades e funções;
- Negociar atribuições;
- Resolver conflitos por consenso;
- Reorganizar-se perante degradação;
- Monitorar a continuidade da missão.

Nesta primeira versão, a distribuição será lógica: agentes independentes executados na mesma infraestrutura computacional, comunicando através de mensagens. Não reivindicar distribuição física completa.

## 4. Fundamentação matemática

Adotar inicialmente uma representação escalar da capacidade operacional, expressa em m/s².

### Capacidade residual do agente

Q_i representa o empuxo máximo disponível por unidade de massa. Como modelo preliminar, investigar:

```
Q_hat_i = g × PWM_lim / PWM_hover_i
```

Esta relação pressupõe proporcionalidade entre comando e empuxo, degradação uniforme e condições de hover estabilizado. Não assumir que esta equação está validada.

Separar explicitamente:

- Capacidade real conhecida pelo simulador (oracle);
- Capacidade estimada a partir da telemetria;
- Capacidade conservadora considerando incerteza.

O algoritmo proposto não deverá receber diretamente o fator de degradação injetado pelo simulador nas experiências destinadas a avaliar o estimador.

### Exigência física da função

Para uma trajetória de referência j:

```
Q_req_j = max_t sqrt(ax_j(t)² + ay_j(t)² + (g + az_j(t))²)
```

Considerar um horizonte temporal explícito, as restrições de inclinação, saturação e os limites operacionais do controlador.

### Margem de compatibilidade

```
M_ij = Q_conservative_i − Q_req_j
```

Uma atribuição é admissível apenas quando `M_ij ≥ delta`, onde delta é uma reserva mínima de segurança.

### Função de custo candidata

```
J_ij = alpha × D_ij / D_ref + beta × delta / (M_ij + epsilon) + gamma × S_ij
```

- D_ij: custo de deslocamento;
- D_ref: constante de normalização;
- M_ij: margem operacional;
- S_ij: penalização pela troca de função;
- alpha, beta e gamma: pesos configuráveis;
- epsilon: constante positiva para estabilidade numérica.

Aplicar a função de custo apenas às atribuições admissíveis. Não utilizar a simples soma linear das margens como objetivo global, pois ela pode ser constante para todas as permutações completas.

## 5. Algoritmo de negociação

Implementar primeiro o CBAA convencional (Consensus-Based Auction Algorithm) para atribuição de uma função por agente. Depois, desenvolver uma extensão provisoriamente denominada CA-CBAA (Capability-Aware CBAA).

Cada agente mantém o seu próprio estado local: identificador; capacidade estimada; posição e velocidade; função atual; lances locais; vencedores conhecidos; mensagens recebidas; estado da negociação.

- Implementar rondas de negociação, resolução de conflitos e desempate determinístico.
- Manter as estimativas e lances estáveis durante cada ronda.
- Não utilizar um otimizador central dentro do CA-CBAA para resolver silenciosamente as atribuições.
- Sem solução viável ou sem consenso: sinalizar explicitamente e recorrer a um estado seguro.
- Não assumir que as garantias matemáticas do CBAA original são preservadas pela extensão.

## 6. Histerese e estabilidade das decisões

Mecanismo configurável de histerese para evitar renegociações por pequenas oscilações das estimativas. Investigar:

- Limiar de início da renegociação;
- Limiar de recuperação;
- Intervalo mínimo entre renegociações;
- Benefício mínimo necessário para justificar uma troca.

Condições de inviabilidade e segurança prevalecem sobre a histerese. Permitir executar com e sem histerese (ablação).

## 7. Desenvolvimento incremental obrigatório

### Fase A — Validação da infraestrutura

Executar um Crazyflie no CrazySim. Validar decolagem, hover, seguimento de trajetória, pouso e aquisição de telemetria. Reutilizar o controlador existente, se disponível e validado.

### Fase B — Laboratório abstrato de negociação

Ambiente simples de agentes e tarefas, sem dinâmica física.

| Agente | Capacidade (m/s²) |
|---|---|
| A1 | 13,5 |
| A2 | 11,8 |
| A3 | 13,5 |

| Função | Exigência (m/s²) |
|---|---|
| F1 | 12,0 |
| F2 | 11,0 |
| F3 | 9,81 |

Reserva mínima ilustrativa: 0,3 m/s². Atribuição inicial: A1 → F1, A2 → F2, A3 → F3.

Durante a experiência, reduzir a capacidade de A1 para 10,5 m/s². Verificar se o mecanismo encontra a atribuição viável A1 → F3, A2 → F2, A3 → F1.

Estes valores são um teste sintético de lógica, não parâmetros validados de voo.

Testes unitários: este cenário, conflitos, empates, ausência de atribuições viáveis, perda de comunicação.

### Fase C — Integração multi-drone

Três Crazyflies no CrazySim, um agente lógico independente por drone. Integrar telemetria, referências de trajetória e negociação. Começar com missões simples e trajetórias já verificadas.

### Fase D — Degradação operacional

Investigar os mecanismos de injeção de falhas do simulador. Distinguir rigorosamente:

1. Degradação virtual da capacidade comunicada ao agente;
2. Limitação efetiva de atuação no simulador;
3. Redução física simulada da eficácia do empuxo.

Não apresentar uma limitação virtual como degradação física. Começar com o oracle de capacidade; depois, estimação por telemetria e comparação. Todas as experiências desta fase são exclusivamente simuladas.

### Fase E — Realocação e execução

Integrar as novas atribuições com o controlador. Validar trajetórias de transição, restrições físicas e separação entre agentes. Separar a decisão de realocação do planejamento e execução da transição. Uma atribuição individualmente viável não garante uma transição coletivamente segura.

## 8. Comparação científica

Interface comum para cinco métodos:

1. Formação rígida, sem realocação;
2. Heurística simples sensível à capacidade;
3. Algoritmo Húngaro centralizado (custos e restrições equivalentes aos da proposta);
4. CBAA convencional;
5. CA-CBAA proposto.

Mesmo controlador, condições iniciais, referências, restrições de segurança e objetivos de missão para todos. Incluir condições em que a negociação não apresenta vantagens. Não manipular cenários ou parâmetros para favorecer o método proposto.

## 9. Cenários experimentais

- Operação nominal;
- Degradação moderada;
- Degradação que torna uma função incompatível;
- Degradação progressiva;
- Oscilações na estimativa de capacidade;
- Indisponibilidade de um agente;
- Latência e perda de mensagens;
- Ausência de uma atribuição global viável.

Começar com três agentes; preparar a arquitetura para 6, 10, 15 e 20. Não iniciar pela matriz experimental completa.

## 10. Métricas e rigor científico

Métrica principal: continuidade funcional da missão. P(t) ∈ [0, 1] é a proporção ponderada das funções originais efetivamente cumpridas.

```
R = (1/T) × ∫ P(t) dt
```

Definir antecipadamente os critérios de cumprimento de cada função. Funções abandonadas não saem do denominador.

Registar também: tempo de deteção; latência da negociação; tempo de recuperação; número de renegociações; número de mensagens; erro RMS de trajetória; distância mínima entre agentes; violações de segurança; margem operacional mínima; funções não atribuídas; erro do estimador de capacidade.

Sementes aleatórias configuráveis; guardar parâmetros, versões e logs de cada experiência. Não apresentar resultados hipotéticos como experimentais.

## 11. Arquitetura de software sugerida

Adaptar às convenções reais do repositório: `agents/`, `estimation/`, `tasks/`, `allocation/`, `communication/`, `simulation/`, `safety/`, `experiments/`, `metrics/`, `visualization/`, `configs/`, `tests/`, `docs/`, `results/`. Evitar abstrações desnecessárias e duplicação.

## 12. Visualização experimental

Acompanhar: posição e trajetória dos drones; capacidade estimada; capacidade real simulada (só para avaliação); exigência de cada função; matriz de compatibilidade; atribuições atuais; estado da negociação; instante da degradação; desempenho funcional ao longo do tempo. Gráficos só a partir de dados efetivamente registados.

## 13. Regras de implementação

- Código simples, modular, documentado e testável; type hints em Python.
- Reutilizar dependências existentes.
- Não modificar o firmware desnecessariamente.
- Não destruir nem substituir implementações existentes.
- Não executar comandos destinados a drones físicos.
- Sem ML, DL ou RL nesta primeira versão.
- Separar factos verificados, hipóteses científicas e decisões de engenharia.
- Reportar limitações e falhas de implementação.
- Não reivindicar originalidade científica sem revisão bibliográfica.

## 14. Entregáveis da primeira iteração

1. Diagnóstico da arquitetura existente.
2. Plano incremental de implementação.
3. Documentação da arquitetura proposta.
4. Ambiente abstrato de negociação com três agentes.
5. Implementação inicial do CBAA e CA-CBAA.
6. Testes automatizados de compatibilidade e realocação.
7. Uma experiência reproduzível de degradação sintética.
8. Instruções exatas de execução verificadas no ambiente.
9. Relatório de resultados efetivamente obtidos.
10. Pontos de integração com o CrazySim.

Priorizar as fases A e B. Não avançar para experiências físicas simuladas mais complexas antes de a infraestrutura e a lógica de negociação estarem verificadas.

## Resultado científico procurado no primeiro experimento

1. **Degradação leve:** o controlador compensa; não é preciso renegociar.
2. **Degradação significativa:** o agente continua operacional, mas assume outra função.
3. **Degradação crítica:** não existe atribuição completa viável; a missão é reduzida ou interrompida.

## Roadmap

- [ ] CrazySim individual: validar um drone e sua telemetria.
- [ ] Negociação abstrata: agentes e tarefas sem física.
- [ ] CrazySim multiagente: três drones ligados aos agentes.
- [ ] Degradação simulada: investigar a redução de capacidade.
- [ ] Realocação: executar as novas atribuições.
- [ ] Estimador: trocar informação perfeita por telemetria.
- [ ] Baselines: comparar os cinco métodos.
- [ ] Escalabilidade: 6 a 20 agentes.
- [ ] Resultados científicos: métricas e hipóteses.
