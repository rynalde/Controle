# Item 2 da folha: modelo não linear do Crazyflie

Item da folha: **2. Modelagem não linear do drone, para avaliar o projeto de controladores.**

> **Comece pelo caderno.** A explicação passo a passo, com figuras, está na seção **02a · O modelo não linear do drone, passo a passo** ([`caderno/content/formacao/03a-s2a.html`](../caderno/content/formacao/03a-s2a.html), no app em `/formacao#s2a`). Ela usa o modelo reduzido: três equações de Newton e o firmware como bloco pronto. Este documento é o registro técnico do modelo completo, com motores e malha de taxa, que serve para conferir o reduzido.

O modelo junta o drone físico e o controlador do firmware, porque é isso que a malha externa do item 1 comanda: entra a velocidade pedida pelo rádio, sai a posição. O que o firmware faz está em [`firmware_crazyflie.md`](firmware_crazyflie.md).

Todos os números saem de [`scripts/modelo_nao_linear_drone.py`](../scripts/modelo_nao_linear_drone.py):

```bash
uv run --with numpy --with scipy --with sympy python scripts/modelo_nao_linear_drone.py                  # tudo (~40 s)
uv run --with numpy --with scipy --with sympy python scripts/modelo_nao_linear_drone.py espaco_estados   # uma parte
```

| Parte | O que faz |
|---|---|
| `deducao` | deduz as equações com SymPy, passo a passo: rotação, direção do empuxo, Newton, matriz $W$, Euler, matriz $\Gamma$ dos motores e a comparação com Cowling (2010) |
| `linearizacao` | calcula as Jacobianas $A=\partial f/\partial x$ e $B=\partial f/\partial u$ no pairado, simbólicas, para o corpo rígido e para o modelo reduzido |
| `espaco_estados` | monta $A$, $B$, $C$ de cada subsistema, com função de transferência, polos, controlabilidade, observabilidade e discretização ZOH a 20 Hz |
| `param`, `hover` | parâmetros, mixer e equilíbrio |
| `degrau`, `amplitude`, `malha_externa` | ensaios no modelo completo |
| `reduzido` | compara o modelo reduzido do caderno com o completo |

A parte `reduzido` mostra que, no degrau de 0,2 m/s em x, o erro máximo de velocidade do modelo reduzido é 7,1 % do degrau com a atitude só proporcional e 3,5 % com a parte integral; em z, 1,2 %.

---

## 1. Estrutura

```
 v_cmd (mundo) ──ZOH 20 Hz──► [ firmware PID ]──PWM──► [ mixer + motores ]──f_i──► [ corpo rígido ]──► p, v, η, ω
                               100 Hz: velocidade        legacy, cap,             Newton–Euler
                               500 Hz: atitude, taxa     PWM→empuxo linear        12 estados, RK4 1 kHz
                                      ▲                                                  │
                                      └──────── estado (Kalman suposto perfeito) ◄───────┘
                                                giroscópio com filtro de 80 Hz
```

Simulação a 1 kHz, igual ao laço principal do firmware. Cada malha roda na sua taxa pelo mesmo critério do C (`tick % (1000/taxa) == 0`).

### Camada 1: corpo rígido (plano IV.B.3)

$$\dot p=v,\qquad m\dot v=-mg\,e_3+R(\eta)\,e_3\,T,\qquad \dot\eta=W(\eta)\,\omega,\qquad J\dot\omega=\tau-\omega\times J\omega$$

ENU, $R=R_z(\psi)R_y(\theta)R_x(\phi)$, sem arrasto e sem efeito solo. Integração por Runge–Kutta de 4ª ordem com passo de 1 ms.

### Camada 2: mixer e motores

A geometria sai do mixer *force-torque* do firmware: M1 frente-direita, M2 trás-direita, M3 trás-esquerda, M4 frente-esquerda.

$$\begin{bmatrix}T\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}=\underbrace{\begin{bmatrix}1&1&1&1\\-\ell&-\ell&\ell&\ell\\-\ell&\ell&\ell&-\ell\\-k_\tau&k_\tau&-k_\tau&k_\tau\end{bmatrix}}_{\Gamma}\begin{bmatrix}f_1\\f_2\\f_3\\f_4\end{bmatrix},\qquad \ell=\frac{0{,}046}{\sqrt2}=32{,}53\ \text{mm},\quad k_\tau=0{,}00699\ \text{m}$$

O script confere que $\Gamma$ é a inversa exata do mixer *force-torque* do firmware (erro $1{,}4\times10^{-16}$).

O controlador PID usa o mixer *legacy*: $m_1=T-r/2+p/2+y$, $m_2=T-r/2-p/2-y$, $m_3=T+r/2-p/2+y$, $m_4=T+r/2+p/2-y$, com corte no topo de 65535 (reduz os quatro igualmente) e no piso de 0. Depois, a compensação de bateria dá $f_i=\text{PWM}_i/65535\cdot0{,}12$ N, com $f_i=0$ abaixo de 0,0128 N.

Ganho de torque por unidade de comando: roll ou pitch 1000 → $1{,}19\times10^{-4}$ N·m; yaw 1000 → $5{,}12\times10^{-5}$ N·m.

Os motores são instantâneos ($\tau_m=0$). O parâmetro `TAU_MOTOR` permite pôr uma primeira ordem quando $\tau_m$ for medido.

### Camada 3: firmware

Cópia do `controller_pid.c` no modo `velocityWorld`, com os ganhos padrão da CF2 (tabela em `firmware_crazyflie.md`). Detalhes reproduzidos do código:

- PID com derivada da medida, integrador saturado por `iLimit`, saída saturada por `outputLimit`;
- velocidade xy → ângulo em graus, saturado em ±20°; velocidade z → PWM $=36000+1000\cdot\text{PID}$, mínimo 20000;
- atitude e taxa em graus e graus/s; a saída do PID de taxa é saturada em `int16`;
- **convenção de pitch do firmware**: o estimador entrega pitch $=-\theta$ e o PID de taxa usa $-q$ (`kalman_core.c`, `controller_pid.c`). O script segue a mesma convenção, e o drone acelera para o lado certo;
- **filtro do giroscópio**: Butterworth de 2ª ordem, 80 Hz a 1 kHz (`sensors_bmi088_bmp3xx.c`).

O filtro do giroscópio não é detalhe. Sem ele, o termo D da malha de taxa ($K_d=2{,}5$, derivada a cada 2 ms) tem ganho maior que 1 na frequência de Nyquist, e o comando de pitch fica alternando entre +32767 e −32768. Isso apareceu na primeira versão do modelo e sumiu com o filtro.

### Hipóteses

| Hipótese | Efeito esperado |
|---|---|
| Kalman perfeito (estado verdadeiro, sem ruído nem atraso) | o modelo é otimista; o ruído do Lighthouse entra depois (Quinzena 3) |
| Motores instantâneos | atitude um pouco mais rápida que a real |
| Sem arrasto, sem efeito solo, sem *downwash* | não vale perto do chão nem com drones um em cima do outro |
| Parâmetros de catálogo ($m$, $J$, $\ell$, $k_\tau$) | **[DADO A OBTER]**: pesar o drone com deck e bateria |
| Rádio sem atraso, comando a 20 Hz exatos | latência **[DADO A OBTER]** |
| Ganhos padrão da 2026.08 | confirmar lendo os parâmetros no drone |

---

## 2. Conferências

**Equilíbrio.** Com $T=mg$ e o drone nivelado, $\dot x=0$ (máx $|\dot x|=0$).

**Linearização.** A Jacobiana numérica do corpo rígido em hover dá exatamente o Anexo A do item 1: $\delta\dot v_x=9{,}81\,\delta\theta$, $\delta\dot v_y=-9{,}81\,\delta\phi$, $\delta\dot v_z=31{,}55\,\delta T$, $\delta\dot\phi=\delta p$, $\delta\dot\theta=\delta q$, $\delta\dot\psi=\delta r$, $\delta\dot p=60\,350\,\delta\tau_x$, $\delta\dot q=60\,024\,\delta\tau_y$, $\delta\dot r=34\,176\,\delta\tau_z$.

**PWM de hover.** Previsto $mg/(4\cdot1{,}831\times10^{-6})=42\,458$; simulado 42 467 (média de 6 a 8 s).

---

## 3. Resultados

### 3.1 Decolagem em modo velocidade: o drone afunda 43 cm

O `thrustBase` de 36 000 sustenta só 26,9 g. Para um drone de 31,7 g faltam 6458 de PWM, e quem os cobre é o integrador da velocidade z ($K_i=15$). Enquanto ele carrega, o drone desce. Em modo velocidade não há malha de posição para devolvê-lo, e a queda final é

$$\Delta z=\frac{6458}{1000\cdot15}=0{,}4305\ \text{m}$$

A simulação dá 0,4283 m aos 8 s, ainda convergindo para esse valor.

Isso importa no voo real: ao trocar de `go_to` (modo posição) para `velocityWorld`, o firmware **zera os PIDs** (`controllerPidReinitialize`), e o integrador de vz recomeça do zero. É previsão do modelo e precisa ser conferida no CrazySim, que roda o firmware real. Duas saídas possíveis:

- ajustar o parâmetro `posCtlPid.thrustBase` para o PWM de hover do drone (cerca de 42 500), o que deixa o integrador quase sem trabalho;
- deixar a malha externa de z corrigir a altura (ela vê a queda como perturbação).

Os ensaios abaixo começam já em hover equilibrado (integrador de vz carregado), como depois de um hover longo.

### 3.2 Degrau de velocidade: x é de 2ª ordem, z é quase de 1ª ordem

Degrau de 0,2 m/s, ajuste por mínimos quadrados de 3 s de resposta:

| Eixo | Modelo ajustado | Parâmetros | RMS do ajuste | Sobressinal |
|---|---|---|---|---|
| x | 1ª ordem + atraso | $\tau=0{,}132$ s, atraso 0,143 s | 0,056 | — |
| x | **2ª ordem + atraso** | $\omega_n=5{,}45$ rad/s, $\zeta=0{,}530$, atraso 0,017 s | **0,0009** | 14,6 % |
| z | **1ª ordem + atraso** | $\tau=0{,}155$ s, atraso 0,006 s, ganho 1,048 | 0,019 | 7,2 % |

**Eixo x.** A primeira ordem não descreve a resposta. A segunda ordem descreve quase perfeitamente. A previsão linear com as malhas de atitude (taxa ideal, atitude PI 6/3, velocidade PI 25/1) dá um par de polos com $\omega_n=5{,}07$ rad/s e $\zeta=0{,}539$, mais dois polos lentos em $-0{,}49$ e $-0{,}04$ rad/s. Isso confirma a simulação. A previsão do `firmware_crazyflie.md` ($\tau=0{,}234$ s, só com o P da velocidade) estava certa na escala de tempo, mas não na forma.

**Eixo z.** É quase de primeira ordem, com $\tau=0{,}155$ s (previsto 0,173 s só com o P). O sobressinal de 7 % e o ganho acima de 1 vêm do integrador de vz.

Consequência para o item 3 (modelo linear para o DLQT): por eixo horizontal, o modelo que representa o drone estabilizado é

$$G_{xy}(s)=\frac{1}{s}\cdot\frac{\omega_n^2}{s^2+2\zeta\omega_n s+\omega_n^2},\qquad \omega_n\approx5{,}5\ \text{rad/s},\ \zeta\approx0{,}53$$

que é de 3ª ordem, com integrador, como a planta do levitador. Em z, basta $G_z(s)=1/[s(\tau s+1)]$ com $\tau\approx0{,}16$ s. Os valores saem do modelo com parâmetros de catálogo e devem ser confirmados no CrazySim.

### 3.3 Até onde o modelo linear vale

Degrau de velocidade em x com amplitude crescente:

| $v_{cmd}$ (m/s) | $\theta$ máx | $t_{90\%}$ (s) | Sobressinal | $\omega_n$ | $\zeta$ | Queda de z |
|---|---|---|---|---|---|---|
| 0,1 | 1,70° | 0,417 | 14,5 % | 5,46 | 0,531 | 0,2 mm |
| 0,3 | 5,09° | 0,416 | 14,6 % | 5,46 | 0,530 | 1,6 mm |
| 0,5 | 8,48° | 0,416 | 14,7 % | 5,46 | 0,529 | 4,6 mm |
| 0,8 | 13,57° | 0,414 | 14,9 % | 5,47 | 0,526 | 11,7 mm |
| 1,0 | 16,21° | 0,442 | 14,5 % | 5,36 | 0,534 | 17,3 mm |
| 1,5 | 19,39° | 0,547 | 12,2 % | 4,79 | 0,579 | 30,8 mm |

Até 0,8 m/s a resposta é a mesma em escala: o sistema se comporta como linear. A 1,0 m/s começa a saturação do ângulo em 20°, e a 1,5 m/s a resposta fica visivelmente mais lenta. O acoplamento x→z, que o modelo linear não tem, aparece como perda de altura ao inclinar ($T\cos\theta<mg$ até o integrador compensar): cresce com o quadrado do ângulo, de 0,2 mm a 31 mm.

A lei de formação atual limita $|v|\le0{,}3$ m/s, bem dentro da faixa linear.

### 3.4 A malha externa no modelo não linear

Lei proporcional da formação ($k=1$ s⁻¹, $|v|\le0{,}3$ m/s, 20 Hz), degrau de 0,5 m em x, comparada com os dois modelos lineares do item 1:

| Modelo | $t_{90\%}$ (s) | Sobressinal | Erro máximo contra o não linear |
|---|---|---|---|
| Não linear (este modelo) | 2,21 | 0 | — |
| (a) $1/s$ | 2,45 | 0 | 77,5 mm |
| (b) $1/[s(\tau s+1)]$, $\tau=0{,}234$ s | 2,25 | 0 | 19,0 mm |

Com a lei lenta da formação, o modelo (b) já fica a 2 cm do não linear e o (a) a quase 8 cm. Para controladores mais rápidos (alocação de polos e DLQT do item 1), a diferença entre (b) e o modelo de 3ª ordem da seção 3.2 vai pesar mais. É isso que este modelo vai avaliar.

---

## 4. Linearização e espaço de estados (partes `linearizacao` e `espaco_estados`)

As contas estão no script, feitas com SymPy e conferidas contra o simulador. Resumo do que ele imprime.

### 4.1 Drone físico: entrada = empuxo e torques

Jacobianas no pairado ($v=0$, $\phi=\theta=\psi=0$, $\omega=0$, $T=mg$, $\tau=0$). O script confere com diferenças finitas no simulador (erro $1{,}6\times10^{-12}$ em $A$). A matriz $A$ fica bloco-diagonal em quatro subsistemas:

| Subsistema | Estado | Entrada | $G(s)$ | Polos |
|---|---|---|---|---|
| Altitude | $[\delta z,\ \delta v_z]$ | $\delta T$ | $1/(ms^2)$ | $0,\ 0$ |
| Guinada | $[\delta\psi,\ \delta r]$ | $\delta\tau_z$ | $1/(J_zs^2)$ | $0,\ 0$ |
| Longitudinal | $[\delta x,\ \delta v_x,\ \delta\theta,\ \delta q]$ | $\delta\tau_y$ | $g/(J_ys^4)$ | $0$ (quádruplo) |
| Lateral | $[\delta y,\ \delta v_y,\ \delta\phi,\ \delta p]$ | $\delta\tau_x$ | $-g/(J_xs^4)$ | $0$ (quádruplo) |

Todos são controláveis e observáveis pela posição (posto cheio).

### 4.2 Drone estabilizado pelo firmware: entrada = velocidade pedida

É o modelo que o item 1 usa. Constantes: $k_v=25°/(\text{m/s})=0{,}4363$ rad/(m/s), $k_a=6$ s⁻¹, $k_{pz}=0{,}1831$ N/(m/s), $k_{iz}=0{,}1099$ N/m.

**Eixo x (ou y), versão curta.** Estado $[x,\ v_x,\ \theta]$, entrada $v_{x,cmd}$, saída $x$:

$$A=\begin{bmatrix}0&1&0\\0&0&g\\0&-k_ak_v&-k_a\end{bmatrix}=\begin{bmatrix}0&1&0\\0&0&9{,}81\\0&-2{,}618&-6\end{bmatrix},\quad B=\begin{bmatrix}0\\0\\k_ak_v\end{bmatrix}=\begin{bmatrix}0\\0\\2{,}618\end{bmatrix},\quad C=\begin{bmatrix}1&0&0\end{bmatrix}$$

$$G(s)=\frac{g\,k_ak_v}{s\,(s^2+k_as+g\,k_ak_v)}=\frac1s\cdot\frac{\omega_n^2}{s^2+2\zeta\omega_ns+\omega_n^2},\qquad \omega_n=\sqrt{k_ak_vg}=5{,}068\ \text{rad/s},\quad \zeta=\frac{k_a}{2\omega_n}=0{,}592$$

Polos: $0$ e $-3\pm4{,}084j$. Controlável e observável (posto 3/3). Discretizado por ZOH com $T_s=0{,}05$ s:

$$A_d=\begin{bmatrix}1&0{,}0495&0{,}0111\\0&0{,}9710&0{,}4192\\0&-0{,}1119&0{,}7146\end{bmatrix},\qquad B_d=\begin{bmatrix}0{,}0005\\0{,}0290\\0{,}1119\end{bmatrix}$$

com polos discretos $1$ e $0{,}8428\pm0{,}1746j$.

**Eixo x, versão fiel ao firmware.** Com as partes integrais da velocidade e da atitude, o estado é $[x,\ v_x,\ \theta,\ i_{vx},\ i_\theta]$. Polos: $0$, $-0{,}040$, $-0{,}494$ e $-2{,}733\pm4{,}275j$ (o mesmo par da previsão da seção 3.2). Posto 5/5 nos dois testes.

**Eixo z.** Estado $[z,\ v_z,\ i_{vz}]$ em desvios, entrada $v_{z,cmd}$:

$$A=\begin{bmatrix}0&1&0\\0&-k_{pz}/m&k_{iz}/m\\0&-1&0\end{bmatrix}=\begin{bmatrix}0&1&0\\0&-5{,}776&3{,}466\\0&-1&0\end{bmatrix},\quad B=\begin{bmatrix}0\\5{,}776\\1\end{bmatrix},\quad G(s)=\frac{k_{pz}s+k_{iz}}{s\,(ms^2+k_{pz}s+k_{iz})}$$

Polos: $0$, $-0{,}680$ e $-5{,}096$. Posto 3/3.

**Conferência linear × não linear** (degrau de velocidade, 3 s, contra o modelo reduzido não linear):

| Modelo linear | Degrau | Erro máximo |
|---|---|---|
| Eixo x, 5 estados | 0,2 m/s | 0,22 % do degrau |
| Eixo x, 5 estados | 1,0 m/s | 5,16 % (o limite de 20° atua) |
| Eixo z, 3 estados | 0,2 m/s | 0,13 % |

No modelo linear os eixos x e z são desacoplados. No não linear eles se acoplam: $\dot v_z$ tem $\cos\theta$ e $\dot v_x$ tem $T$.

## 5. Próximos passos

1. **Validar no CrazySim**: degrau de velocidade de 0,2 m/s em x e em z com `send_velocity_world_setpoint`, registrando `stateEstimate.vx/vz` a 100 Hz. Comparar $\omega_n$, $\zeta$ e $\tau$ com a seção 3.2, e conferir a queda de 43 cm da seção 3.1.
2. **Item 3**: escrever o modelo linear de 3ª ordem por eixo horizontal e de 2ª ordem em z, discretizar com ZOH a 20 Hz e conferir controlabilidade.
3. **Item 1**: projetar a alocação de polos e o DLQR/DLQT no modelo linear e avaliar neste modelo não linear antes do CrazySim.
4. Pesar o drone com deck e bateria; ler os ganhos do firmware em E702.

## Onde estudar no caderno

| Assunto | Seção | No app |
|---|---|---|
| Malhas em cascata do firmware | Formação 02 · O quadricóptero em espaço de estados (final) | `/formacao#s2` |
| Linearização pela Jacobiana | Levitador 06 · Fase 1 · Equilíbrio e linearização | `/levitador#linearizacao` |
| Planta de 3ª ordem com integrador | Levitador 07 · Fase 1 · Funções de transferência | `/levitador#transferencia` |
