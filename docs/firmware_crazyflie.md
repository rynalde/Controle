# O que o firmware do Crazyflie faz, que dados ele entrega e como comandá-lo pelo rádio

Item da folha: **2. Modelagem não linear do drone**, para avaliar o projeto dos controladores. Antes de escrever o modelo, é preciso saber o que fica entre o comando que enviamos pelo Crazyradio e os motores, porque isso é parte da planta que a malha externa (item 1) enxerga.

Fontes:

- Código-fonte do `crazyflie-firmware`, tag **2026.08**, plataforma CF2, controlador PID. O [`crazysim/VERSIONS.md`](../crazysim/VERSIONS.md) diz que os drones têm a release 2026.08 ou mais nova. **[confirmar a versão exata em E702 e E703 pelo cfclient]**
- Cache do cflib, copiado do CrazySim para [`crazysim/cache/`](../crazysim/cache/): a lista real de parâmetros e de variáveis de log do drone físico (`67270310.json`, `C931D955.json`) e do firmware SITL (`6CF51204.json`, `E9021A88.json`).
- Logs de voo do CrazySim, em [`crazysim/out/`](../crazysim/out/) (`flight_50_*` = simulador, `flight_01_*` = drone E701).

Os números saem de [`scripts/firmware_crazyflie.py`](../scripts/firmware_crazyflie.py):

```bash
uv run --with numpy python scripts/firmware_crazyflie.py
```

---

## 1. O laço do firmware

Tudo roda no STM32 dentro de um laço de 1 kHz (`RATE_MAIN_LOOP`), com as malhas em taxas divididas (`stabilizer_types.h`):

```
 rádio (CRTP) ──► commander ──► setpoint
                                   │
 sensores (IMU 1 kHz, Lighthouse) ─► estimador Kalman (predição 100 Hz) ──► estado
                                   │
                    ┌──────────────┴──────────────────────────────────────────┐
                    │ controlador PID em cascata                              │
                    │  posição (100 Hz) → velocidade (100 Hz) → atitude (500 Hz)│
                    │  → taxa angular (500 Hz)                                │
                    └──────────────┬──────────────────────────────────────────┘
                                   ▼
                      mixer (power distribution) → compensação de bateria → PWM dos 4 motores
```

| Bloco | Arquivo | Taxa | Entrada → saída |
|---|---|---|---|
| Posição | `position_controller_pid.c` | 100 Hz | erro de posição (m) → velocidade desejada (m/s), limite 1,1 m/s |
| Velocidade xy | idem | 100 Hz | erro de velocidade (m/s) → roll/pitch desejados (graus), limite ±20° |
| Velocidade z | idem | 100 Hz | erro de $v_z$ → empuxo em PWM: $36000 + 1000\,(\text{PID})$, mínimo 20000 |
| Atitude | `attitude_pid_controller.c` | 500 Hz | erro de ângulo (graus) → taxa desejada (graus/s) |
| Taxa | idem | 500 Hz | erro de taxa (giroscópio) → comando de roll/pitch/yaw em unidades de PWM |
| Mixer | `power_distribution_quadrotor.c` | 500 Hz | $m_1=T-r/2+p/2+y$, $m_2=T-r/2-p/2-y$, $m_3=T+r/2-p/2+y$, $m_4=T+r/2+p/2-y$ |
| Compensação de bateria | `motors.c` | — | converte o PWM pedido em tensão de motor que dá o mesmo empuxo com qualquer tensão de bateria |

Ganhos padrão da CF2 (`platform_defaults_cf2.h`), todos alteráveis em voo pelos parâmetros listados na seção 2:

| Malha | $K_p$ | $K_i$ | $K_d$ | Limite do integrador |
|---|---|---|---|---|
| Posição x, y | 2 | 0 | 0 | — |
| Posição z | 2 | 0,5 | 0 | — |
| Velocidade x, y | 25 | 1 | 0 | — |
| Velocidade z | 25 | 15 | 0 | — |
| Atitude roll, pitch | 6 | 3 | 0 | 20 |
| Atitude yaw | 6 | 1 | 0,35 | 360 |
| Taxa roll, pitch | 250 | 500 | 2,5 | 33,3 |
| Taxa yaw | 120 | 16,7 | 0 | 166,7 |

Detalhes do PID (`utils/src/pid.c`) que importam para o modelo:

- o termo D usa a derivada da **medida**, não do erro (sem *derivative kick*);
- integração retangular: `integ += erro·dt`;
- a saída é saturada por `outputLimit`, e o integrador por `iLimit`, sem outro anti-windup;
- quando o tipo de setpoint muda (de posição para velocidade, por exemplo), todos os PIDs são zerados (`controllerPidReinitialize`).

### Empuxo: o PWM é linear no empuxo

A compensação de bateria vem ligada por padrão (`ENABLE_THRUST_BAT_COMPENSATED=y`, hélices 2.1+). Com ela, o PWM pedido por motor vira empuxo assim: $f_i=\dfrac{\text{PWM}_i}{65535}\cdot0{,}12\ \text{N}$. O firmware inverte um polinômio cúbico tensão→empuxo e divide pela tensão da bateria para chegar ao PWM real do motor.

Consequência para o modelo: **o empuxo de cada motor é $f_i=1{,}831\times10^{-6}\,\text{PWM}_i$ N**. Com os quatro motores no mesmo PWM, $T=7{,}324\times10^{-6}\,\text{PWM}$ N, e o empuxo máximo é $0{,}48$ N. Com $m=31{,}7$ g (catálogo, não pesado), a razão empuxo/peso fica em 1,54.

Conferência com o simulador: nos 5 voos do CrazySim (`crazysim/out/flight_50_*.csv`), o `stabilizer.thrust` em hover tem mediana 42716. Pela fórmula acima isso dá 0,3129 N, que é o peso de 31,89 g, exatamente a massa do modelo `cf2x_L250` (31,9 g) usado no MuJoCo. O mapa linear vale no simulador.

Atenção: o `thrustBase = 36000` corresponde a 26,9 g. O resto do peso (cerca de 6500 de PWM com 31,7 g) é coberto pelo **integrador da velocidade z**. Por isso o drone afunda um pouco ao decolar até o integrador carregar.

O empuxo máximo de 0,12 N por motor é o teto escolhido pela Bitcraze para que o empuxo seja o mesmo com a bateria cheia ou descarregada; o Anexo A de `item1_controle_drone.md` cita 0,568 N medido em fonte de bancada, sem esse teto.

---

## 2. Que dados o drone entrega

O cache do cflib do drone físico tem **485 variáveis de log** e **279 parâmetros**. As que servem para modelagem e controle:

### Log (lido pelo rádio)

| Grupo | Variáveis | Para quê |
|---|---|---|
| `stateEstimate` | `x y z vx vy vz ax ay az roll pitch yaw qx qy qz qw` | saída da planta (posição e velocidade estimadas pelo Kalman) |
| `stateEstimateZ` | as mesmas em `int16` (mm, mm/s) + `rateRoll ratePitch rateYaw` | o mesmo estado ocupando metade dos bytes |
| `ctrltarget` | `x y z vx vy vz ax ay az roll pitch yaw` | setpoint que o firmware recebeu |
| `posCtl` | `targetVX/VY/VZ`, `Xp Xi …`, `VXp VXi …` | parcelas P, I, D, FF de cada PID da posição e da velocidade |
| `controller` | `roll pitch yaw` (desejados), `rollRate …`, `cmd_thrust`, `actuatorThrust` | saídas das malhas de atitude e de taxa |
| `stabilizer` | `roll pitch yaw thrust` | atitude medida e empuxo comandado (PWM) |
| `motor` | `m1..m4`, `m1req..m4req` | PWM de cada motor, antes e depois da compensação |
| `pm` | `vbat`, `batteryLevel`, `state` | tensão da bateria |
| `kalman` | `varX varY varZ …` | incerteza do estimador |
| `lighthouse` | `bsActive`, `status`, ângulos | quantas estações estão vendo o drone |
| `gyro`, `acc` | `x y z` | medidas brutas da IMU |
| `radio`, `crtp` | `rssi`, `rxRate`, `txRate` | qualidade do enlace |

Limites do log (`log.c`, `crtp.h`): cada bloco cabe em um pacote de **26 bytes** (6 `float`), até **16 blocos**. Para registrar mais variáveis, abre-se mais de um bloco, ou usa-se a versão `Z` compactada. Hoje o [`crazysim/src/drone.py`](../crazysim/src/drone.py) registra posição, bateria, empuxo e Lighthouse a cada **20 ms (50 Hz)**; nos logs a mediana do intervalo é 20 ms, com picos de 22–24 ms.

### Parâmetros (escritos pelo rádio, em voo)

| Grupo | O que permite |
|---|---|
| `posCtlPid`, `velCtlPid` | ler e trocar os ganhos de posição e de velocidade, `thrustBase`, limites de ângulo e de velocidade |
| `pid_attitude`, `pid_rate` | ganhos das malhas internas |
| `stabilizer.estimator`, `stabilizer.controller` | escolher Kalman e PID (ou Mellinger, INDI, Brescianini, Lee) |
| `quadSysId` | `armLength`, `thrustToTorque`, `pwmToThrustA/B` |
| `kalman`, `lighthouse` | ruído do estimador e estado do Lighthouse |
| `motorPowerSet` | girar cada motor com PWM fixo (ensaio em bancada) |

Os ganhos lidos por parâmetro no drone real são o jeito de confirmar se os valores da tabela da seção 1 são os mesmos da versão instalada. **[A FAZER: ler `posCtlPid.*` e `velCtlPid.*` em E702]**

---

## 3. Dá para controlar os drones pelo Crazyradio? Sim, de três jeitos

O commander recebe setpoints pelo rádio (prioridade CRTP, acima do high-level commander). Os tipos que interessam (`crtp_commander_generic.c`):

| Tipo | Função no cflib | O que o firmware faz |
|---|---|---|
| `velocityWorld` (tipo 8) | `commander.send_velocity_world_setpoint(vx, vy, vz, yawrate)` | **pula a malha de posição**: a velocidade pedida vai direto para os PIDs de velocidade |
| `position` (tipo 7) | `commander.send_position_setpoint(x, y, z, yaw)` | malha de posição do firmware ($K_p=2$) e depois velocidade |
| `fullState` (tipo 6) | `commander.send_full_state_setpoint(...)` | posição + velocidade + aceleração como alimentação direta |
| high-level | `high_level_commander.go_to(...)` | o próprio firmware planeja a trajetória (é o que o `basic_flight.py` usa hoje) |
| `setpoint` RPYT | `commander.send_setpoint(roll, pitch, yawrate, thrust)` | só atitude e empuxo; a posição fica toda por nossa conta |

**Para o item 1, o tipo certo é `velocityWorld`.** Ele entrega exatamente a planta que o `item1_controle_drone.md` supõe: entrada $v_{cmd}$ por eixo, saída $p$ do `stateEstimate`. O firmware só fecha a malha de velocidade (e as internas); a malha de posição passa a ser a nossa.

Cuidados que vêm do código:

- **Cão de guarda** (`supervisor.c`): se nenhum setpoint chegar em **500 ms**, o drone nivela; em **2 s**, corta os motores. A malha externa precisa mandar comando continuamente (20 Hz dá folga de 10 períodos).
- Trocar de `go_to` para `velocityWorld` zera os PIDs do firmware. Para não dar tranco, decolar com o high-level, parar o high-level e só então mandar velocidade (`commander.send_notify_setpoint_stop()` faz a volta).
- Em `velocityWorld`, a velocidade é dada no referencial do mundo e o firmware a gira para o referencial do yaw; com `yawrate = 0` e $\psi\approx0$ os eixos coincidem.
- Vários drones num mesmo Crazyradio: o cflib (`Swarm`) e o Crazyswarm2 já fazem isso; a taxa por drone cai com o número de drones. **[DADO A OBTER: latência e jitter ida e volta no LCP, com 1, 2 e 3 drones]**

---

## 4. O que isso muda no modelo

### Previsão de $\tau$ a partir dos ganhos (inner loops supostos ideais)

**Eixos x e y.** A malha de velocidade pede $\theta_{des}=25\,(v_{cmd}-v)$ em graus. Com a atitude seguida na hora, $\ddot x=g\,\theta$ (rad), logo

$$\dot v=g\cdot25\cdot\frac{\pi}{180}\,(v_{cmd}-v)=4{,}280\,(v_{cmd}-v)\quad\Rightarrow\quad\tau_{xy}\approx0{,}234\ \text{s}$$

O integrador ($K_i=1$) acrescenta um polo lento em $-0{,}040$ rad/s, de amplitude pequena. O ângulo satura em ±20° com erro de velocidade de 0,80 m/s; a aceleração máxima é $g\tan20°=3{,}57$ m/s².

**Eixo z.** $T=7{,}324\times10^{-6}\,(36000+1000\,(25e+15\textstyle\int e))$. Só com o P: $\tau_z\approx0{,}173$ s ($m=31{,}7$ g). Com o integrador, os polos ficam em $-5{,}10$ e $-0{,}68$ rad/s: em z o modelo de primeira ordem é pior, porque o integrador é forte (é ele que segura o peso).

Isso dá ao modelo (b) do item 1, $G(s)=1/[s(\tau s+1)]$, um valor esperado: **$\tau_{xy}\approx0{,}23$ s, $\tau_z\approx0{,}17$ s**, a confirmar por degrau de velocidade no CrazySim. É previsão, não dado.

Ressalva: a malha de atitude ($K_p=6$, $\tau_{att}\approx0{,}17$ s) é só 1,4 vez mais rápida que a de velocidade. A hipótese "atitude ideal" é fraca, e o $\tau$ real de xy deve sair maior, ou a resposta deve ser de segunda ordem. É exatamente isso que o modelo não linear vai mostrar.

### Proposta para o modelo não linear (próximo passo)

Com o que está acima, o modelo não linear do drone fica em três camadas, todas em Python:

1. **Corpo rígido** (Newton–Euler, 12 estados, plano IV.B.3), parâmetros de catálogo do Anexo A.
2. **Mixer + mapa PWM→empuxo linear** da seção 1 ($f_i=\text{PWM}_i/65535\cdot0{,}12$ N, saturado em 0 e 65535).
3. **Cascata PID do firmware** com os ganhos, taxas (100/500 Hz), limites e integradores da seção 1.

Entrada: $v_{cmd}$ (o mesmo `velocityWorld`), a 20 Hz com segurador de ordem zero. Saída: $p$. Isso permite (i) obter $\tau$ por simulação e comparar com a previsão acima, (ii) testar os controladores do item 1 antes do CrazySim, (iii) comparar com o CrazySim, que roda o firmware real sobre o MuJoCo.

---

## Pendências

- Confirmar a versão do firmware em E702 e E703 e ler os ganhos por parâmetro.
- Confirmar se os drones usam hélices 2.1+ (padrão da compensação) ou as antigas; se forem antigas, o firmware precisa ser compilado com `CRAZYFLIE_LEGACY_PROPELLERS`, senão o empuxo real difere do pedido.
- E701 não decolou em 03/11 (`crazysim/out/flight_01_*.csv`): com PWM entre 36000 e 65535 a bateria caiu de 3,94 V para 3,2–3,4 V e $z$ não passou de 0,15 m. Suspeita: bateria fraca. Não usar E701 em ensaio até verificar.
- Medir latência e jitter do rádio.
