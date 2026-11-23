# Item 1 da folha, aplicado ao drone: controle no espaço de estados

Item da folha: **1. Controle no espaço de estados (alocação de polos, DLQT, DLQT on-line), aplicado ao drone.** O modelo linear é o do item 3.

Todos os números deste documento saem de [`scripts/controle_drone_item1.py`](../scripts/controle_drone_item1.py):

```bash
uv run --with numpy --with scipy --with control --with sympy python scripts/controle_drone_item1.py
```

Convenção: referencial inercial **ENU** ($z$ para cima), como no plano (IV.B.1).

## Arquitetura: o que é nosso e o que é do firmware

O controle de voo fica com o **firmware do Crazyflie**: estimador Kalman (posição pelo Lighthouse) e controlador PID em cascata (taxa, atitude, empuxo, distribuição para os motores). O repositório CrazySim já configura isso (`stabilizer.estimator = 2`, `stabilizer.controller = 1` em `src/drone.py`).

O item 1 projeta a **malha externa**, que comanda o movimento de cada drone e depois o do enxame. A planta é o drone **já estabilizado pelo firmware**:

| | |
|---|---|
| Entrada | velocidade comandada $v_{cmd}$ em cada eixo (m/s). É o que as leis de formação do CrazySim já calculam (`velocity_command` em [`crazysim/formacao-v0/lcp_formation_core/formation.py`](../crazysim/formacao-v0/lcp_formation_core/formation.py)) |
| Saída | posição estimada pelo firmware (`stateEstimate.x/y/z`) |
| Envio | `cmdVelocityWorld` (Crazyswarm2) ou `send_velocity_world_setpoint` (cflib); hoje a missão usa `cmdPosition` com $p+L\,v_{cmd}$ |
| Taxa | 20 Hz (`RATE_HZ` em `mission.py`); a E1 justifica pelo período da pose |

Por isso massa, inércia, $k_f$ e empuxo máximo **não entram** no item 1. Eles ficam no [Anexo A](#anexo-a--física-do-hover-não-usada-no-item-1) só como referência do que o firmware resolve por dentro.

| Etapa | Situação |
|---|---|
| E0 · Modelo por eixo do drone estabilizado | feita, aguardando conferência |
| E1 · Controlabilidade, discretização e $T_s$ | feita, aguardando conferência |
| E2 · Alocação de polos | não iniciada |
| E3 · DLQR e DLQT | não iniciada |
| E4 · DLQT on-line (só comparação) | não iniciada |
| E5 · Relatório diário | não iniciada |

---

## E0 · Modelo por eixo do drone estabilizado pelo firmware

### Dois modelos candidatos

Para cada eixo ($x$, $y$, $z$), com entrada $u=v_{cmd}$ e saída $y=p$:

**(a) Cinemático.** Supõe que o firmware segue a velocidade pedida na hora: $\dot p=v_{cmd}$.

$$x=[p],\quad A=[0],\quad B=[1],\quad C=[1],\quad G_a(s)=\frac1s$$

**(b) Com atraso de primeira ordem.** O firmware leva um tempo $\tau$ para levar a velocidade real ao valor pedido: $\dot v=(v_{cmd}-v)/\tau$.

$$x=\begin{bmatrix}p\\ v\end{bmatrix},\quad A=\begin{bmatrix}0&1\\0&-1/\tau\end{bmatrix},\quad B=\begin{bmatrix}0\\1/\tau\end{bmatrix},\quad C=\begin{bmatrix}1&0\end{bmatrix},\quad G_b(s)=\frac{1}{s(\tau s+1)}$$

Autovalores de (b): $0$ e $-1/\tau$. O polo em zero é o integrador (posição), e o polo em $-1/\tau$ é a malha de velocidade do firmware, que já é estável. Quando $\tau\to0$, $G_b\to1/s$ e o modelo (b) volta a ser o (a). O script confere esse limite.

Comparação com o levitador: (b) tem a mesma estrutura de "integrador vezes primeira ordem" de $G(s)$ do levitador, com uma ordem a menos.

### Três eixos e enxame

Os três eixos são blocos **iguais e desacoplados**: $A_3=I_3\otimes A$, $B_3=I_3\otimes B$ (o script confere que é bloco-diagonal). Para $N$ drones, $A=I_N\otimes A_3$; o acoplamento entre drones aparece só na lei de formação, não na planta.

O acoplamento entre eixos que existe no voo real (inclinar para andar em $x$ mexe em $z$) fica dentro do firmware. Se aparecer nos ensaios, vira erro de modelo, e não estado.

### Parâmetros

| Parâmetro | Valor | Situação |
|---|---|---|
| $\tau$ (atraso da malha de velocidade do firmware) | — | **[DADO A OBTER]**: degrau de velocidade no CrazySim, depois no drone. Pode ser diferente em $z$ e em $x,y$ |
| Ganho estático velocidade pedida → real | 1 (suposto) | **[DADO A OBTER]** no mesmo ensaio |
| $T_s$ (envio de setpoints) | 0,05 s (20 Hz) | valor do código, não critério; a E1 justifica |
| $v_{max}$ | 0,3 m/s | valor do código (`velocity_command`) |

Enquanto $\tau$ não for identificado, as etapas seguintes usam o modelo (a), que só precisa de $T_s$, e deixam (b) pronto para receber $\tau$.

### O que conferir à mão

1. Montar $A$, $B$, $C$ de (b) a partir de $\dot p=v$ e $\dot v=(v_{cmd}-v)/\tau$.
2. Calcular $G_b(s)=C(sI-A)^{-1}B=1/[s(\tau s+1)]$.
3. Mostrar que $G_b\to1/s$ quando $\tau\to0$.
4. Conferir no CrazySim ([`crazysim/src/drone.py`](../crazysim/src/drone.py), [`formation.py`](../crazysim/formacao-v0/lcp_formation_core/formation.py)) que a lei de formação devolve velocidade e que o firmware está com Kalman e PID.

### Onde estudar no caderno

| Assunto | Seção | Arquivo | No app |
|---|---|---|---|
| Malhas em cascata do firmware e taxas de cada uma | Formação 02 · O quadricóptero em espaço de estados (final) | [`caderno/content/formacao/03-s2.html`](../caderno/content/formacao/03-s2.html) | `/formacao#s2` |
| Montar A, B, C, D | Formação 01a · Massa-mola passo a passo | [`caderno/content/formacao/02-s1a.html`](../caderno/content/formacao/02-s1a.html) | `/formacao#s1a` |
| Autovalores e função de transferência a partir de (A, B, C) | Levitador 08 · Espaço de estados (Ideias 3 e 5) | [`caderno/content/levitador/08-estados.html`](../caderno/content/levitador/08-estados.html) | `/levitador#estados` |

O caderno não tem o modelo do drone estabilizado (entrada de velocidade) nem a identificação de $\tau$.

---

## E1 · Controlabilidade, observabilidade e discretização

### Controlabilidade e observabilidade (contínuo)

Modelo (a): $\mathcal C=[1]$ e $\mathcal O=[1]$, posto 1. Controlável e observável.

Modelo (b), com saída **só de posição** ($C=[1\ 0]$):

$$\mathcal C=[B\ \ AB]=\begin{bmatrix}0&1/\tau\\1/\tau&-1/\tau^2\end{bmatrix},\ \det\mathcal C=-\frac1{\tau^2}\neq0;\qquad
\mathcal O=\begin{bmatrix}C\\CA\end{bmatrix}=\begin{bmatrix}1&0\\0&1\end{bmatrix},\ \det\mathcal O=1$$

Posto 2 nos dois, para qualquer $\tau>0$. Medir só a posição basta: a velocidade pode ser estimada (a E2 decide se usa a velocidade estimada pelo firmware ou um observador). Para os três eixos juntos, o script obtém posto 6/6 em $\mathcal C$ e em $\mathcal O$.

### Discretização ZOH, deduzida à mão

Entre duas amostras, o ZOH mantém $u$ constante. Então $A_d=e^{AT_s}$ e $B_d=\int_0^{T_s}e^{A\sigma}d\sigma\,B$.

**(a)** $A=0$: $e^{0}=1$ e $\int_0^{T_s}d\sigma=T_s$, logo

$$p_{k+1}=p_k+T_s\,u_k,\qquad A_d=[1],\ B_d=[T_s]$$

**(b)** $A$ é triangular, então $e^{At}$ sai resolvendo as equações uma por vez. Com $u=0$: $v(t)=e^{-t/\tau}v_0$ e $p(t)=p_0+\tau(1-e^{-t/\tau})v_0$. Isso dá as colunas de $e^{AT_s}$. Integrando $e^{A\sigma}B$ de 0 a $T_s$ sai $B_d$. Com $a=e^{-T_s/\tau}$:

$$A_d=\begin{bmatrix}1&\tau(1-a)\\0&a\end{bmatrix},\qquad B_d=\begin{bmatrix}T_s-\tau(1-a)\\1-a\end{bmatrix}$$

Conferências feitas pelo script:

- autovalores de $A_d$: $1$ e $a=e^{-T_s/\tau}$, ou seja, $e^{\lambda_iT_s}$ com $\lambda=\{0,-1/\tau\}$;
- quando $\tau\to0$: $A_d\to\begin{bmatrix}1&0\\0&0\end{bmatrix}$ e $B_d\to\begin{bmatrix}T_s\\1\end{bmatrix}$, que é o modelo (a) com $v_k=u_{k-1}$;
- $\det\mathcal C_d=-T_s(e^{T_s/\tau}-1)^2e^{-2T_s/\tau}\neq0$ e $\det\mathcal O_d=\tau(1-a)\neq0$: amostrar não tira a controlabilidade nem a observabilidade (os polos são reais, então não há amostragem patológica);
- a fórmula bate com a exponencial da matriz aumentada $\exp\!\Big(\begin{bmatrix}A&B\\0&0\end{bmatrix}T_s\Big)$ com erro máximo de $1{,}1\times10^{-16}$ em 20 combinações de $\tau\in\{0{,}05;\ 0{,}1;\ 0{,}2;\ 0{,}5;\ 1\}$ s e $T_s\in\{0{,}01;\ 0{,}02;\ 0{,}05;\ 0{,}1\}$ s.

Exemplo numérico com $\tau=0{,}2$ s (**valor de exemplo**, não identificado) e $T_s=0{,}05$ s:

$$A_d=\begin{bmatrix}1&0{,}04424\\0&0{,}778801\end{bmatrix},\qquad B_d=\begin{bmatrix}0{,}00576\\0{,}221199\end{bmatrix}$$

Euler ($I+AT_s$) daria $\begin{bmatrix}1&0{,}05\\0&0{,}75\end{bmatrix}$ e $B_d^E=[0\ \ 0{,}25]^T$: erra os elementos (1,2) e (2,2) e zera o efeito direto de $u$ na posição.

### Escolha de $T_s$, por critério

| Critério | O que limita | Valor |
|---|---|---|
| (i) Não amostrar mais rápido do que chega a medição | pose no Crazyswarm2: 20 Hz (`frequency: 20` em `crazysim/config/crazyflie_*.yaml`); log do cflib: 50 Hz (`period_in_ms=20` em `crazysim/src/drone.py`) | $T_s\ge0{,}05$ s (Crazyswarm2) ou $\ge0{,}02$ s (cflib) |
| (ii) Não mandar setpoint mais rápido do que o firmware usa | laço de posição do firmware: 100 Hz (plano, IV.E; **[confirmar na versão em uso]**) | $T_s\ge0{,}01$ s |
| (iii) Amostragem 20 a 30 vezes a banda da malha externa | $\omega_s=2\pi/T_s\ge(20\text{–}30)\,\omega_{BW}$ | $T_s=0{,}05$ s: $\omega_{BW}\le4{,}19$–$6{,}28$ rad/s. $T_s=0{,}02$ s: $\omega_{BW}\le10{,}5$–$15{,}7$ rad/s |
| (iv) Separação de escalas: a malha externa bem mais lenta que a do firmware | $\omega_{BW}\le(1/\tau)/10$ a $(1/\tau)/5$ | depende de $\tau$ **[DADO A OBTER]** |
| (v) Atraso do rádio | atraso de $d$ amostras entra como $d$ estados a mais ($u_{k-d},\dots,u_{k-1}$); o script mostra que o sistema continua controlável (posto 3/3 com $d=1$, 4/4 com $d=2$) | latência ida e volta **[DADO A OBTER: medir no LCP]** |

**Escolha:** $T_s=0{,}05$ s (20 Hz) na rota Crazyswarm2, que é a usada no enxame, porque é o período em que a posição de cada drone chega (critério i). A malha externa precisa então ter banda até cerca de 4 rad/s (critério iii). A lei de formação atual ($k=1$ s⁻¹, polo em $-1$ rad/s, discreto $1-kT_s=0{,}95$) está bem dentro disso. Se for preciso mais banda, a rota cflib permite $T_s=0{,}02$ s, e isso exige aumentar a frequência da pose no Crazyswarm2. O critério (iv) só fecha depois de identificar $\tau$.

### O que conferir à mão

1. $\det\mathcal C=-1/\tau^2$ e $\mathcal O=I$ para o modelo (b).
2. Deduzir $A_d$ e $B_d$ de (a) e de (b) pelo caminho acima e comparar com a saída do script (`... controle_drone_item1.py E1`).
3. Com $\tau=0{,}2$ e $T_s=0{,}05$: $a=e^{-0{,}25}=0{,}7788$, $\tau(1-a)=0{,}04424$, $T_s-\tau(1-a)=0{,}00576$.
4. Os limites de $\omega_{BW}$: $2\pi/(30\times0{,}05)=4{,}19$ rad/s.
5. No CrazySim: as taxas de 20 Hz (pose) e 50 Hz (log) nos arquivos citados.

### Onde estudar no caderno

| Assunto | Seção | Arquivo | No app |
|---|---|---|---|
| Controlabilidade e observabilidade, mesmo procedimento | Levitador 08 · Espaço de estados (Ideias 8 e 9) | [`caderno/content/levitador/08-estados.html`](../caderno/content/levitador/08-estados.html) | `/levitador#estados` |
| **Tudo da E1, passo a passo** (controlabilidade, ZOH, Euler, critérios de $T_s$), com gráfico interativo | Formação 03a · Do modelo ao computador | [`caderno/content/formacao/04a-s3a.html`](../caderno/content/formacao/04a-s3a.html) | `/formacao#s3a` |
| Polos no plano $z$ com $z=1+\Delta t\,s$ (exato para o integrador) | Formação 08 · Polos e estabilidade, "O PC calcula em tempo discreto" | [`caderno/content/formacao/09-s8.html`](../caderno/content/formacao/09-s8.html) | `/formacao#s8` |
| Como um computador avança no tempo (Euler) | Formação 01a · Massa-mola passo a passo | [`caderno/content/formacao/02-s1a.html`](../caderno/content/formacao/02-s1a.html) | `/formacao#s1a` |

A seção 03a cobre a E1 inteira; o atraso do rádio aparece lá só como critério, e a montagem do estado aumentado com atraso está só aqui.

---

## Anexo A · Física do hover (não usada no item 1)

Referência do que o firmware resolve por dentro. Rode `... controle_drone_item1.py anexo_param anexo_hover`. Nenhum valor foi medido no LCP; todos vêm de catálogo ou literatura.

| Parâmetro | Valor | Fonte | Situação |
|---|---|---|---|
| Massa do CF2.1 (com bateria de fábrica) | 29 g | Datasheet Crazyflie 2.1, Rev 3[^ds] | catálogo |
| Massa do Lighthouse deck | 2,7 g | Página do produto[^lh] | catálogo |
| **Massa usada $m$** | **31,7 g** (soma) | idem; o `drone-models` (cf2x_L250) usa 31,9 g[^dm] | catálogo, **[A PESAR no LCP]** |
| Carga máxima recomendada | 15 g (o deck usa 18 %) | Datasheet[^ds] | catálogo |
| Inércia $J$ | $\mathrm{diag}(16{,}57;\ 16{,}66;\ 29{,}26)\times10^{-6}$ kg·m² | IMRCLab, modelo `crazyflie-21`[^ky]; costuma ser atribuída a Förster (2015), atribuição não confirmada | literatura |
| Braço (CG ao eixo do motor) | 46 mm; projeção $l/\sqrt2=32{,}5$ mm | Datasheet (92 mm motor a motor)[^ds]; `drone-models` usa 32,53 mm[^dm] | catálogo |
| $k_\tau$ (torque de guinada / empuxo) | 0,005965 m | Förster (2015), via `crazyflie-simulation` #60[^sim]; `drone-models` usa 0,00735 m | literatura |
| $k_f$ (empuxo / $\Omega^2$) | $2{,}0235\times10^{-8}$ N/(rad/s)² | IMRCLab, `crazyflie-21`[^ky] | literatura |
| Empuxo máximo total | 57,9 g a 93,75 % de PWM = 0,568 N | Bitcraze, *PWM to thrust* (CF2.1, 2021, em fonte de bancada, não bateria)[^pwm] | literatura |

Derivados (script, `anexo_param`): $T^*=mg=0{,}3110$ N, $f_i^*=0{,}0777$ N por motor, $\Omega_i^*\approx1960$ rad/s, $T_{max}/(mg)=1{,}83$. A faixa de $\delta T=T-mg$ é $[-0{,}311;\ +0{,}257]$ N: **para cima sobra menos do que para baixo**.

Cuidados: o empuxo máximo foi medido com fonte, sem a queda de tensão da bateria, então em voo deve ser menor; o drone do LCP pode ser o CF2.1+ (o 2.1 foi descontinuado[^store]) ou ter outros decks.


#### Ponto de partida

Modelo não linear de Newton–Euler do plano (IV.B.3), sem arrasto:

$$\dot p=v,\qquad m\dot v=-mg\,e_3+R(\eta)\,e_3\,T,\qquad \dot\eta=W(\eta)\,\omega,\qquad J\dot\omega=\tau-\omega\times J\omega$$

Estado com 12 componentes, $x=[x,y,z,\ v_x,v_y,v_z,\ \phi,\theta,\psi,\ p_b,q_b,r_b]$, e entrada $u=[T,\tau_x,\tau_y,\tau_z]$.

Equilíbrio de hover (plano, IV.C): $v^*=0$, $\phi^*=\theta^*=0$, $\psi^*=0$, $\omega^*=0$, $T^*=mg$, $\tau^*=0$. O script confirma que $f(x^*,u^*)=0$.

#### Linearização

O script deriva $A=\partial f/\partial x$ e $B=\partial f/\partial u$ com SymPy e avalia no hover. As linhas não nulas são:

$$\delta\dot{p}=\delta v,\quad \delta\dot v_x=g\,\delta\theta,\quad \delta\dot v_y=-g\,\delta\phi,\quad \delta\dot v_z=\frac{\delta T}{m}$$
$$\delta\dot\phi=\delta p_b,\quad \delta\dot\theta=\delta q_b,\quad \delta\dot\psi=\delta r_b,\quad \delta\dot p_b=\frac{\delta\tau_x}{J_{xx}},\quad \delta\dot q_b=\frac{\delta\tau_y}{J_{yy}},\quad \delta\dot r_b=\frac{\delta\tau_z}{J_{zz}}$$

Por que a altitude fica tão simples: a componente vertical de $R e_3$ é $\cos\phi\cos\theta$. A derivada dela em relação a $\phi$ e a $\theta$ é zero no hover (são senos de zero), então só sobra o termo de $T$:

$$m\,\delta\ddot z=\cos\phi^*\cos\theta^*\,\delta T=\delta T\quad\Longrightarrow\quad \boxed{\delta\ddot z=\delta T/m}$$

O termo $\omega\times J\omega$ é quadrático em $\omega$, então a Jacobiana dele se anula em $\omega^*=0$; e $W(0)=I$.

#### Subsistema de altitude

$$x_z=\begin{bmatrix}\delta z\\ \delta\dot z\end{bmatrix},\quad u=\delta T,\quad
A=\begin{bmatrix}0&1\\0&0\end{bmatrix},\quad B=\begin{bmatrix}0\\1/m\end{bmatrix},\quad C=\begin{bmatrix}1&0\end{bmatrix},\quad D=0$$

É um integrador duplo, $G_z(s)=1/(ms^2)$, com os dois autovalores em $s=0$.

Com $m=0{,}0317$ kg (catálogo, não pesado): $B=[0\ \ 31{,}5457]^T$ kg⁻¹ e $T^*=mg=0{,}3110$ N.

Atenção à entrada: $\delta T=T-mg$ é o **desvio** de empuxo. O comando enviado ao drone é $T=mg+\delta T$. Se a massa real for diferente da usada em $mg$, aparece uma força constante não modelada. No item 1 isso é problema do firmware.

#### Os quatro subsistemas físicos

O script permuta os estados e confirma que $A$ e $B$ ficam **bloco-diagonais**: os quatro subsistemas são desacoplados no modelo linear (só perto do hover).

| Subsistema | Estados | Entrada | $G(s)$ (saída = 1º estado) | Ordem | Autovalores |
|---|---|---|---|---|---|
| Altitude | $\delta z,\ \delta\dot z$ | $\delta T$ | $1/(ms^2)$ | 2 | $0$ (dupla) |
| Guinada | $\delta\psi,\ \delta r_b$ | $\delta\tau_z$ | $1/(J_{zz}s^2)$ | 2 | $0$ (dupla) |
| Longitudinal | $\delta x,\ \delta\dot x,\ \delta\theta,\ \delta q_b$ | $\delta\tau_y$ | $g/(J_{yy}s^4)$ | 4 | $0$ (quádrupla) |
| Lateral | $\delta y,\ \delta\dot y,\ \delta\phi,\ \delta p_b$ | $\delta\tau_x$ | $-g/(J_{xx}s^4)$ | 4 | $0$ (quádrupla) |

Com $J$ da tabela: $1/J_{zz}=34\,174$, $g/J_{yy}=5{,}890\times10^{5}$ e $-g/J_{xx}=-5{,}920\times10^{5}$ (unidades SI). 

O sinal negativo no lateral vem do ENU com ZYX: rolar $\phi>0$ inclina o empuxo para $-y$. Em NED (Cowling), os sinais de $\ddot x$ e $\ddot y$ trocam (plano, IV.D, exercício de sinais).

Todos os autovalores estão em $s=0$: o drone é instável em malha aberta, e quem faz o papel da "mola" é o controlador.

---

[^ds]: Bitcraze, *Datasheet Crazyflie 2.1*, Rev 3. <https://www.bitcraze.io/documentation/hardware/crazyflie_2_1/crazyflie_2_1-datasheet.pdf>
[^lh]: Bitcraze, *Lighthouse positioning deck*. <https://www.bitcraze.io/products/lighthouse-positioning-deck/>
[^dm]: utiasDSL, `drone-models`, `drone_models/data/params.toml`, entrada `cf2x_L250`. <https://github.com/utiasDSL/drone-models>
[^ky]: IMRCLab, KIDYCO, *Multirotor*, modelo `crazyflie-21`. <https://imrclab.github.io/kidyco/2nd_order/multirotor.html>
[^sim]: bitcraze/crazyflie-simulation, issue #60 (constantes de empuxo e torque; cita Förster 2015). <https://github.com/bitcraze/crazyflie-simulation/issues/60>
[^pwm]: Bitcraze, *PWM to Thrust*, documentação do crazyflie-firmware. <https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/>
[^store]: Bitcraze Store, *Crazyflie 2.1* (marcado como descontinuado, substituído pelo 2.1+). <https://store.bitcraze.io/collections/kits/products/crazyflie-2-1>
