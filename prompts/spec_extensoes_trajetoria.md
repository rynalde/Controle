# Especificação: extensões do controle de trajetória (Seções 6.3 e 7)

Destinatário: agente de código trabalhando no repositório `Controle`.
Documento de referência: `crazyflie-trajetoria/` ("Controle de Trajetória do Crazyflie 2.X"), Seções 4–7.
Leia `AGENTS.md` antes de começar e siga as convenções do repositório.

**Revisão (referencial e auditoria).** Esta versão substitui a anterior nos seguintes pontos:
- Referencial: tudo no referencial do Bitcraze; sinais de K, A, B e da planicidade conforme o documento atualizado (φ_ref = arcsin(−ÿ/u₁), θ_ref = atan2(ẍ, g + z̈)).
- Estados de rotação são ângulos de Euler e suas derivadas; taxas do giroscópio (p, q, r) precisam ser convertidas antes de entrar em K.
- u₂, u₃, u₄ são entradas virtuais; só existem como torque dentro de um controlador embarcado. Pelo rádio vale a cascata da Seção 6.4 do documento.
- Unidades e sinais do firmware: ângulos em graus, `stateEstimate.pitch` = −θ, `yawrate` do setpoint com sinal invertido, empuxo em PWM (7,324e-6 N/PWM, massa 31,9 g no CrazySim).
- Parâmetros de propulsão do documento (30 g, k_F, ω_max, 0,58 N) não foram medidos; não use para converter empuxo em PWM.
- Q_d = Q·Δt, R_d = R·Δt é aproximação de 1ª ordem; ‖K_d − K‖ = máx. elemento a elemento / máx|K|.
- Nada desta especificação está validado no CrazySim nem na aeronave real; não marque nada como `verified`/`stable`.

---

## 0. Contexto e regras

### Base existente (não quebrar)

`scripts/traj_comum.py` expõe, e outros scripts importam:

| Nome | O que é |
|---|---|
| `G, M, KF, OMEGA_MAX, U1_MAX, ANG_MAX_DEG, DT_SIM, SAIDA, NOMES` | constantes (g = 9,81; m = 0,030 kg; k_F = 2,12e-8; ω_max = 2618 rad/s; u₁,max ≈ 19,37 m/s²; 20°; 1 ms) |
| `g_nl(x, u, eficiencia=1.0, vento=(0,0,0))` | planta de Cowling no referencial do Bitcraze, **ψ = 0 nas equações de translação** |
| `matrizes()` → `A (12×12), B (12×4), C (4×12)` | modelo linear do hover |
| `pesos(...)` → `Q, R` | regra de Bryson da Seção 4.1 |
| `lqr(Q, R)` → `K (4×12)` | LQR contínuo |
| `circulo(), oito(), waypoints()` | trajetórias (t, p) com p = [x, y, altura] |
| `planicidade(t, p)`, `referencia(t, p, nivel)` | x_ref (12) e u_ref (4); nível 3 = planicidade completa |
| `rk4(x, u, dt, **pert)`, `simular(t, Xr, Ur, K, f_ctrl, x0, saturar, **pert)` | simulador com controlador digital (ZOH) |
| `omega(u1)`, `erro_pos(X, Xr)` | rotação média; norma do erro de posição |

`scripts/controle_trajetoria_cowling.py` tem as partes `propulsao, limite_angulo, analise, linear, trajetoria, robustez, sintonia, discreto`. `scripts/mujoco_crazyflie.py` importa `traj_comum`.

### Regras

1. **Compatibilidade:** não altere assinaturas nem valores padrão das funções acima. Código novo vai em módulos novos (`scripts/lqi.py`, `scripts/mixer.py`) e em partes novas do runner. Parâmetros novos em funções existentes só com padrão que reproduz o comportamento atual.
2. **Regressão:** depois das mudanças, `controle_trajetoria_cowling.py robustez discreto` deve reproduzir exatamente os números atuais (Seção 6 deste arquivo).
3. **Convenções:** referencial do Bitcraze (x frente, y esquerda, z cima; altura h = z; θ > 0 abaixa o nariz e acelera em +x; φ > 0 abaixa a direita e acelera em −y). Nenhuma conversão para NED em lugar nenhum; `traj_comum.py`, o runner e `mujoco_crazyflie.py` já estão nesse referencial (as versões NED antigas ficaram obsoletas); comentários e saídas em português; figuras em `dados/trajetoria_cowling/`; execução com
   `uv run --with numpy --with scipy --with control --with matplotlib python scripts/<script>.py [partes]`.
4. **Números:** todo valor que for para o documento sai de um script do repositório, nunca de estimativa.
5. Não gere arquivos de build LaTeX dentro do projeto.

---

## 1. Módulo 1 — LQI (LQR com ação integral) — `scripts/lqi.py`

**Problema:** sob perturbação constante, o LQR deixa erro estacionário (2,2 cm com empuxo 10% menor; 6,1–6,3 cm com vento de 0,5 m/s² em x).

### 1.1 Modelo aumentado (15 estados)

Integral do erro de posição: ẋ_I = p − p_ref, com C_p = [I₃ 0₃ₓ₉].

```
Ā = [[A,   0₁₂ₓ₃],      B̄ = [[B   ],
     [C_p, 0₃ₓ₃ ]]            [0₃ₓ₄]]
```

Pesos: Q̄ = blkdiag(Q, Q_I), R inalterado; Q_I = q_I·I₃ com q_I = 1/x_I,max², x_I,max = 0,05 m·s ⇒ **q_I = 400**.

### 1.2 Ganhos

- **Contínuo:** `solve_continuous_are(Ā, B̄, Q̄, R)`, K̄ = R⁻¹B̄ᵀP̄ = [K₁₂ K_I] (4×15).
- **Discreto (Δt):** discretize (A, B) por ZOH (`control.c2d`) e monte o integrador discreto x_I,k+1 = x_I,k + Δt·(p_k − p_ref,k):
  ```
  Ā_d = [[A_d,      0],      B̄_d = [[B_d],
         [Δt·C_p,  I₃]]             [0  ]]
  ```
  Resolva `solve_discrete_are(Ā_d, B̄_d, Q̄·Δt, R·Δt)` (mesma escala por Δt do `dlqr` atual) e
  K̄_d = (R·Δt + B̄_dᵀP B̄_d)⁻¹ B̄_dᵀ P Ā_d = [K_d K_I,d].

**Atenção:** o K₁₂ do LQI **não é** o K do LQR. Com q_I = 400, o ganho de posição dobra (K[u₃, x] passa de −195 para −392 a 500 Hz). Isso afeta o Módulo 2.

### 1.3 Lei de controle e anti-windup

```
u_k = u_ref,k − K_d·(x_k − x_ref,k) − K_I,d·x_I,k
```

Anti-windup obrigatório, nas três formas:
1. **Clamping:** cada componente de x_I limitado a ±x_I,clamp (padrão 0,5 m·s).
2. **Integração condicional vertical:** não integre o componente z enquanto u₁ estiver saturado em [0, U1_MAX].
3. **Integração condicional horizontal:** não integre os componentes x e y enquanto o erro horizontal estiver saturado pelo Módulo 2.
   Sem isso, o integrador acumula durante a viagem saturada e o drone passa dos 20° (o protótipo chegou a 32–35°).
4. Com o mixer ativo (Módulo 3): congele os três componentes enquanto qualquer motor estiver saturado.

### 1.4 API sugerida

```python
lqi_continuo(A, B, Q, R, q_I=400.0) -> (Kbar 4×15, P)
lqi_discreto(A, B, Q, R, dt, q_I=400.0) -> (Kbar_d 4×15, rho)   # rho = raio espectral de Ā_d − B̄_d·K̄_d
simular_lqi(t, Xr, Ur, Kbar, f_ctrl=500.0, x0=None, e_max=None, psi_corr=False,
            mixer=False, xi_clamp=0.5, planta=g_nl, **pert) -> (X, U, XI, W)
```

---

## 2. Módulo 2 — saturação do erro e correção de guinada

### 2.1 Limite de 20° nos transitórios

Antes de multiplicar por K, sature o erro horizontal de posição em norma, preservando a direção:

```
e_xy,sat = e_xy · min(1, e_max / ‖e_xy‖)
```

**O e_max depende do ganho e não pode ser fixo.** A inclinação de pico por metro de erro foi medida em:
- LQR: ≈ 37°/m ⇒ e_max = 0,50 m dá 18,8°;
- LQI (q_I = 400): ≈ 70°/m ⇒ e_max = 0,50 m dá 32° (**viola** o limite); e_max = 0,25 m dá 16,0°.

Implemente `calibrar_e_max(K, alvo_graus=18.0)`. A função mede a sensibilidade (pico de |θ| em um degrau de 0,1 m em x, sem saturação, dividido por 0,1) e devolve e_max = alvo / sensibilidade. Use o e_max calibrado para cada ganho.

### 2.2 Guinada ψ ≠ 0

Antes de aplicar K, rotacione para o referencial alinhado à guinada atual os erros horizontais de posição (e_x, e_y) e de velocidade (ė_x, ė_y):

```
[e_x', e_y']ᵀ = R_z(−ψ)·[e_x, e_y]ᵀ ,   R_z(−ψ) = [[cos ψ, sin ψ], [−sin ψ, cos ψ]]
```

A saturação do Módulo 2.1 se aplica depois da rotação. A referência continua com ψ_ref = 0, e a planicidade não muda neste escopo.

**Pré-requisito obrigatório:** `g_nl` usa ψ = 0 na translação e, por isso, não consegue testar essa correção. Crie `g_nl_completo(x, u, eficiencia, vento)` com as equações completas (Eqs. 16–18 do documento de modelagem):

```
ẍ = −u₁(cos φ sin θ cos ψ + sin φ sin ψ)
ÿ = −u₁(cos φ sin θ sin ψ − sin φ cos ψ)
z̈ = g − u₁ cos φ cos θ
```

Mantenha `g_nl` intacta. `simular_lqi` recebe a planta como parâmetro.

---

## 3. Módulo 3 — inércias e alocação de motores (mixer em X) — `scripts/mixer.py`

Substitui a rotação média ω = √(m·u₁/4k_F) pela conversão completa
(u₁, u₂, u₃, u₄) → (F, τ_φ, τ_θ, τ_ψ) → (F₁…F₄) → (ω₁…ω₄).

### 3.1 Constantes

Use as do repositório, para manter a coerência; onde a especificação original divergia, vale a tabela abaixo.

| Constante | Valor | Origem |
|---|---|---|
| m | 0,030 kg | Tabela 1 do documento (`traj_comum.M`) |
| L (braço) | 0,046 m; l = L/√2 ≈ 0,03253 m | Tabela 1; configuração X |
| k_F, ω_max | 2,12e-8 N·s²/rad²; 2618 rad/s | `traj_comum.KF`, `OMEGA_MAX` |
| J | diag(16,57; 16,66; 29,26)·10⁻⁶ kg·m² | `modelo_nao_linear_drone.J` (IMRCLab) |
| γ = k_M/k_F | **0,0069929 m** | `modelo_nao_linear_drone.K_TAU` (THRUST2TORQUE do firmware 2.1+) |

Nota: a especificação original usava γ = 0,00596 m, que é o valor antigo do Crazyflie 2.0. Use 0,0069929 m, que é o valor usado no resto do projeto e no MuJoCo. Defina as constantes em um só lugar e importe-as.

### 3.2 Esforços e alocação

```
F = m·u₁ ,   τ = J·[u₂, u₃, u₄]ᵀ
[F, τ_φ, τ_θ, τ_ψ]ᵀ = M_mix · [F₁, F₂, F₃, F₄]ᵀ
```

A matriz da especificação original

```
M_mix = [[ 1,  1,  1,  1],
         [−l, −l,  l,  l],
         [−l,  l,  l, −l],
         [−γ,  γ, −γ,  γ]]
```

está correta no referencial do Bitcraze com a **numeração do firmware**: M1 dianteiro-direito, M2 traseiro-direito, M3 traseiro-esquerdo, M4 dianteiro-esquerdo; M2 e M4 giram no sentido horário. É a mesma matriz `MIXER` já usada em `mujoco_crazyflie.py` e em `crazysim/src/lqr_trajetoria.py`. Ainda assim:
1. Defina a posição (x, y) e o sentido de giro de cada rotor em uma tabela no código e **derive** M_mix dela (τ_φ = Σ y_i F_i, τ_θ = −Σ x_i F_i, com z para cima; τ_ψ = Σ s_i γ F_i, s_i = +1 para rotor horário), conferindo que o resultado é a matriz acima.
2. Escreva testes unitários de sinal: aumentar só os rotores da esquerda dá τ_φ > 0; aumentar só os de trás dá τ_θ > 0 (nariz desce); aumentar só o par que gira em um sentido dá τ_ψ com o sinal esperado.
3. Documente no cabeçalho qual numeração foi adotada.

### 3.3 Inversão, saturação e realimentação da saturação

```
f = M_mix⁻¹ · [F, τ]ᵀ ;  F_i ← clip(F_i, 0, k_F·ω_max²) ;  ω_i = √(F_i / k_F)
```

Na simulação com mixer ativo, a planta recebe a entrada **efetivamente aplicada**, recalculada a partir dos F_i saturados:
[F, τ]_real = M_mix·f_sat ⇒ u_real = [F/m, J⁻¹τ].

API: `alocar(u) -> (omega (4,), F_sat (4,), u_real (4,), saturou: bool)`.

---

## 4. Módulo 4 — suite de validação

Adicione ao `controle_trajetoria_cowling.py` as partes `lqi`, `saturacao`, `motores` e `validacao`, esta última rodando todos os critérios e imprimindo um checklist [✓]/[✗]. Use o controlador digital a 500 Hz, salvo indicação contrária.

### Critérios de aceite

Os critérios abaixo já foram ajustados ao que o protótipo mostrou ser alcançável. Os valores de referência foram medidos com o protótipo (LQI discreto a 500 Hz, q_I = 400, anti-windup completo) e servem para conferir a implementação (tolerância ±10%).

| # | Teste | Critério | Referência medida |
|---|---|---|---|
| 1a | Círculo e oito, planicidade completa, empuxo 10% menor | erro de posição com o drone **em repouso no fim** (último 0,5 s) < 0,05 cm | 0,002 cm (LQR: 2,25 cm) |
| 1b | Idem, vento de 0,5 m/s² em x | erro em repouso no fim < 0,05 cm; erro máximo **em movimento** ≤ 5% do erro do LQR | fim: 0,015–0,022 cm; em movimento: 0,054–0,094 cm (LQR: 6,3 cm) |
| 2 | Desvio inicial de 1,5 m em x, referência fixa | sem saturação: pico de θ > 20° (LQR 55,7°; LQI 104°); com e_max calibrado: pico < 20° e erro final < 0,05 cm | LQR e_max = 0,50 m → 18,8°; LQI e_max = 0,25 m → 16,0° |
| 3 | Rotações individuais nas 3 trajetórias (mixer ativo) | max_i ω_i(t) < 2618 rad/s; gráfico ω₁…ω₄ | — |
| 4 | LQI discreto | ρ(Ā_d − B̄_d K̄_d) < 1 a 500 Hz e a 50 Hz | 0,9958 e 0,9584 |
| 5 | Guinada | hover com ψ inicial = 30° (planta completa) e degrau de 1 m em x com ψ = 45° fixo: erro final < 0,05 cm, com e sem correção comparados | — |
| 6 | Mixer | testes de sinal da Seção 3.2 passam; no hover, ω_i ≈ 1863 rad/s nos 4 rotores | — |

O critério 1 original ("< 0,05 cm após o transitório") não é atingido **durante o movimento** com vento (o protótipo deu 0,094 cm no círculo), porque o integrador corrige o vento constante, mas com atraso enquanto a trajetória se move. Por isso ele foi separado em "em repouso no fim" e "redução em movimento".

### Saídas

- Figuras em `dados/trajetoria_cowling/`: `lqi_perturbacao.png` (LQR × LQI no círculo e no oito, com bateria e com vento), `saturacao_transitorio.png` (θ(t) no degrau de 1,5 m, com e sem saturação, para LQR e LQI), `rotacoes_motores.png` (ω₁…ω₄ nas três trajetórias, com ω_hover e ω_max), `guinada.png`.
- `dados/trajetoria_cowling/validacao.txt` com o checklist e os números.

---

## 5. Fora do escopo

- Trajetórias com ψ_ref(t) ≠ 0, que exigiriam planicidade com guinada.
- Mínimo snap e o método direto de Cowling.
- Mudanças no `mujoco_crazyflie.py`. Ele pode passar a usar `mixer.alocar` depois, em outra tarefa.
- Edição do documento LaTeX. O agente entrega números e figuras; o texto é atualizado depois.

---

## 6. Regressão (deve continuar igual)

```
uv run ... python scripts/controle_trajetoria_cowling.py robustez discreto
```

- **robustez:** com u_ref − K(x − x_ref), erro RMS de 2,20 cm (empuxo 10% menor) e 6,10 cm (vento).
- **discreto:** a 500 / 50 / 10 Hz, ‖K_d − K‖ = 2,0% / 17,9% / 59,7%; ρ do dlqr = 0,993 / 0,934 / 0,711; o K contínuo fica instável a 10 Hz (ρ = 1,669).

---

## 7. Entrega

1. `scripts/lqi.py`, `scripts/mixer.py` (com os testes de sinal executáveis por `python scripts/mixer.py`), `g_nl_completo` e as partes novas do runner.
2. A saída da parte `validacao` com todos os itens em [✓].
3. Um resumo curto: o que foi implementado, os números obtidos contra os de referência e qualquer desvio desta especificação, com a justificativa.
