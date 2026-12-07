import Mathlib.Analysis.Normed.Group.Basic
import Mathlib.Analysis.SpecificLimits.Basic
import Mathlib.Analysis.SpecialFunctions.Trigonometric.Basic
import Mathlib.Tactic.Abel
import Mathlib.Tactic.Linarith
import Mathlib.Tactic.NormNum
import Mathlib.Tactic.Ring

set_option autoImplicit false

open Filter Finset
open scoped Topology BigOperators

namespace CrazyflieFormacao

/-- Viabilidade centrípeta em altitude constante, com raio positivo. -/
theorem viabilidade_circulo (g limite r v : ℝ) (hr : 0 < r) :
    v ^ 2 / r ≤ g * Real.tan limite ↔ v ^ 2 ≤ r * (g * Real.tan limite) := by
  rw [div_le_iff₀ hr, mul_comm (g * Real.tan limite) r]

def satura (u inferior superior : ℝ) : ℝ :=
  max inferior (min u superior)

theorem satura_limites (u inferior superior : ℝ) (h : inferior ≤ superior) :
    inferior ≤ satura u inferior superior ∧ satura u inferior superior ≤ superior :=
  ⟨le_max_left _ _, max_le h (min_le_right _ _)⟩

theorem comando_atitude_seguro (u limite : ℝ) (h : 0 ≤ limite) :
    -limite ≤ satura u (-limite) limite ∧ satura u (-limite) limite ≤ limite :=
  satura_limites u (-limite) limite (by linarith)

def passoIntegral (z erro dt limite : ℝ) (livre : Bool) : ℝ :=
  if livre then satura (z + erro * dt) (-limite) limite else z

/-- A atualização ou o congelamento do integrador preservam o intervalo. -/
theorem integrador_limitado (z erro dt limite : ℝ) (livre : Bool) (h : 0 ≤ limite)
    (hz : -limite ≤ z ∧ z ≤ limite) :
    -limite ≤ passoIntegral z erro dt limite livre ∧
    passoIntegral z erro dt limite livre ≤ limite := by
  cases livre
  · exact hz
  · exact comando_atitude_seguro (z + erro * dt) limite h

/-- Cota geométrica para uma medida de erro com contração uniforme por passo. -/
theorem cota_contracao (erro : ℕ → ℝ) (q : ℝ) (hq : 0 ≤ q)
    (hpasso : ∀ k, erro (k + 1) ≤ q * erro k) (k : ℕ) :
    erro k ≤ q ^ k * erro 0 := by
  induction k with
  | zero => simp
  | succ k ih =>
    calc
      erro (k + 1) ≤ q * erro k := hpasso k
      _ ≤ q * (q ^ k * erro 0) := mul_le_mul_of_nonneg_left ih hq
      _ = q ^ (k + 1) * erro 0 := by rw [pow_succ]; ring

theorem estabilidade_por_contracao (erro : ℕ → ℝ) (q : ℝ) (hq : 0 ≤ q)
    (hq1 : q < 1) (herr : ∀ k, 0 ≤ erro k)
    (hpasso : ∀ k, erro (k + 1) ≤ q * erro k) :
    Tendsto erro atTop (𝓝 0) := by
  have hlim := (tendsto_pow_atTop_nhds_zero_of_lt_one hq hq1).mul_const (erro 0)
  exact squeeze_zero herr (cota_contracao erro q hq hpasso) (by simpa using hlim)

/-- Instancia a convergência para a órbita de uma dinâmica que contrai a distância ao equilíbrio. -/
theorem estabilidade_dinamica_contrativa {E : Type*} [MetricSpace E]
    (passo : E → E) (equilibrio : E) (estado : ℕ → E) (q : ℝ)
    (hq : 0 ≤ q) (hq1 : q < 1)
    (hdin : ∀ k, estado (k + 1) = passo (estado k))
    (hcontr : ∀ x, dist (passo x) equilibrio ≤ q * dist x equilibrio) :
    Tendsto (fun k => dist (estado k) equilibrio) atTop (𝓝 0) := by
  apply estabilidade_por_contracao _ q hq hq1 (fun _ => dist_nonneg)
  intro k
  rw [hdin k]
  exact hcontr (estado k)

section Formacao

variable {E : Type*} [NormedAddCommGroup E]

theorem dist_deslocamentos (c x y : E) : dist (c + x) (c + y) = dist x y := by
  simp only [dist_eq_norm]
  congr 1
  abel

variable [SMulZeroClass ℝ E]

/-- Definição para cada par. O limiar inferior evita a divisão por distância nula. -/
noncomputable def repulsao (p r : E) (epsilon dSeg ganho : ℝ) : E :=
  if epsilon < dist p r ∧ dist p r < dSeg then
    (-ganho * (dSeg - dist p r) / dist p r) • (p - r)
  else 0

noncomputable def erroComposto {N : ℕ} (p D : Fin N → E) (c : E) (gamma : Fin N → Fin N → ℝ)
    (epsilon dSeg ganho : ℝ) (i : Fin N) : E :=
  p i - (c + D i) + ∑ j ∈ univ.erase i,
    (gamma i j • ((p i - p j) - (D i - D j)) +
      repulsao (p i) (p j) epsilon dSeg ganho)

/-- A formação nominal é um zero do erro composto se a repulsão estiver inativa. -/
theorem erro_nominal_nulo {N : ℕ} (D : Fin N → E) (c : E)
    (gamma : Fin N → Fin N → ℝ) (epsilon dSeg ganho : ℝ)
    (hsep : ∀ i j, i ≠ j → dSeg ≤ dist (D i) (D j)) (i : Fin N) :
    erroComposto (fun j => c + D j) D c gamma epsilon dSeg ganho i = 0 := by
  unfold erroComposto
  simp only [sub_self, zero_add]
  apply sum_eq_zero
  intro j hj
  have hsub : (c + D i) - (c + D j) = D i - D j := by abel
  have hd := hsep i j (Ne.symm (mem_erase.mp hj).1)
  simp [hsub, repulsao, not_lt_of_ge hd]

end Formacao

/-- A separação nominal absorve as cotas individuais dos dois agentes. -/
theorem separacao_par {E : Type*} [MetricSpace E]
    (p q pr qr : E) (dSeg ep eq : ℝ)
    (hp : dist p pr ≤ ep) (hq : dist q qr ≤ eq)
    (href : dSeg + ep + eq ≤ dist pr qr) : dSeg ≤ dist p q := by
  have htri := dist_triangle4 pr p q qr
  rw [dist_comm pr p] at htri
  linarith

theorem separacao_formacao {E : Type*} [NormedAddCommGroup E] {N : ℕ} {Tempo : Type*}
    (p : Tempo → Fin N → E) (c : Tempo → E) (D : Fin N → E) (dSeg eMax : ℝ)
    (hseguimento : ∀ t i, dist (p t i) (c t + D i) ≤ eMax)
    (hsep : ∀ i j, i ≠ j → dSeg + 2 * eMax ≤ dist (D i) (D j))
    (t : Tempo) (i j : Fin N) (hij : i ≠ j) : dSeg ≤ dist (p t i) (p t j) := by
  apply separacao_par (p t i) (p t j) (c t + D i) (c t + D j) dSeg eMax eMax
    (hseguimento t i) (hseguimento t j)
  rw [dist_deslocamentos]
  linarith [hsep i j hij]

/-- O orçamento de separação de 8 cm por agente cabe em ambas as geometrias propostas. -/
theorem margem_geometrias :
    (35 / 100 : ℝ) + 2 * (8 / 100) ≤ 60 / 100 ∧
    (35 / 100 : ℝ) + 2 * (8 / 100) ≤ 70 / 100 := by
  norm_num

#print axioms viabilidade_circulo
#print axioms comando_atitude_seguro
#print axioms integrador_limitado
#print axioms estabilidade_por_contracao
#print axioms estabilidade_dinamica_contrativa
#print axioms erro_nominal_nulo
#print axioms separacao_formacao
#print axioms margem_geometrias

end CrazyflieFormacao
