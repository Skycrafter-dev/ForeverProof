/-
  Speed gains and where they come from.

  The question: when the car, near a given speed, gains speed within one tick, what produced the
  gain? The tick is made of collision substeps, and the engine changes the car's velocity at four
  stages of each substep (recorded in the observation log, `UberObs.substepStage`):

    begin ──car code──▶ stage 1 ──forces──▶ stage 2 ──collisions──▶ stage 3 ──post──▶ end

  * car code: what `ComputeForces` does to the speed before the integration (fake contacts,
    the speed cap, ...);
  * forces: the integration of every force of the substep, the donut pull included;
  * collisions: the collision response;
  * post: the post-collision replacement.

  Everything is stated with squared speeds `E v = |v|²` (exact rational values of the floats), so
  no square root is needed. The pull of a substep has the kernel speed

    K = |magnitude| · dt / m,   magnitude = (t² / r) · e^((r − R)·a − v_r·b)

  (`radiusCorrection`, `radiusCorrection_spec`): the speed it can add over the substep. With `V` a
  bound on the speed it acts on, it can raise `E` by at most `2·V·K + K²`.

  The main theorem (`energy_gain_le`) is the reduction: if every stage of every substep raises
  `E` by at most its budget (the pull excepted, which gets `2·V·K + K²`), then over the tick

    E(end) ≤ E(start) + Σ budgets + Σ_pulls (2·V·K + K²).

  Hence (`gain_needs_pull`) a gain larger than the budgets needs a pull, and (`pulls_explain_gain`)
  the pulls' kernel terms account for all of it but the budgets. Whether the budgets are small is
  a property of the engine, stated in `StageBounds` and proved stage by stage.
-/
import Uberbug.Model

namespace Forever
namespace Uber
open Engine

/-! ### Exact rational vectors -/

/-- A vector with exact rational coordinates. -/
structure Q3 where
  x : ℚ
  y : ℚ
  z : ℚ

namespace Q3
def normSq (v : Q3) : ℚ := v.x * v.x + v.y * v.y + v.z * v.z
end Q3

/-- The exact value of a float vector (`none` if a component is not finite). -/
def Q3.ofVec3? (v : Vec3) : Option Q3 := do
  pure ⟨← v.x.toRat?, ← v.y.toRat?, ← v.z.toRat?⟩

/-- `|v|²`. -/
abbrev E (v : Q3) : ℚ := v.normSq

/-! ### Rational inequalities (core Lean, no Mathlib) -/

theorem mul_self_nonneg' (a : ℚ) : 0 ≤ a * a := by
  rcases (Rat.le_total : (0:ℚ) ≤ a ∨ a ≤ 0) with h | h
  · exact Rat.mul_nonneg h h
  · have : 0 ≤ -a := by grind
    have h2 := Rat.mul_nonneg this this
    grind

theorem normSq_nonneg (v : Q3) : 0 ≤ E v := by
  have := mul_self_nonneg' v.x
  have := mul_self_nonneg' v.y
  have := mul_self_nonneg' v.z
  simp only [E, Q3.normSq]; grind

/-! ### One tick, by substeps -/

/-- A substep's velocities at its five points, and the kernel speeds of its pulls. -/
structure SubstepStages where
  vBegin : Q3
  v1 : Q3
  v2 : Q3
  v3 : Q3
  vEnd : Q3
  dt : ℚ
  /-- the radius corrections of the substep -/
  pulls : List CorrectionObs

/-- The kernel speed of a pull: `|magnitude| · dt / m`. -/
def kernelSpeed (mass dt : ℚ) (k : CorrectionObs) : ℚ :=
  match k.magnitude.toRat? with
  | some m => (if 0 ≤ m then m else -m) * dt / mass
  | none => 0

/-- What the pulls of a substep may add to `E`: `Σ (2·V·K + K²)`. -/
def pullAllowance (V mass : ℚ) (s : SubstepStages) : ℚ :=
  (s.pulls.map fun k => let K := kernelSpeed mass s.dt k; 2 * V * K + K * K).foldl (· + ·) 0

/-- The per-substep budgets of the four stages (functions of the substep, e.g. of its `dt`). -/
structure Budgets where
  car : SubstepStages → ℚ
  forces : SubstepStages → ℚ
  coll : SubstepStages → ℚ
  post : SubstepStages → ℚ

def Budgets.total (b : Budgets) (s : SubstepStages) : ℚ := b.car s + b.forces s + b.coll s + b.post s

/-- **The stage bounds** of one substep: each stage raises `E` by at most its budget; the forces
    stage additionally by what the pulls allow. -/
def StageBounded (b : Budgets) (V mass : ℚ) (s : SubstepStages) : Prop :=
  E s.v1 ≤ E s.vBegin + b.car s ∧
  E s.v2 ≤ E s.v1 + pullAllowance V mass s + b.forces s ∧
  E s.v3 ≤ E s.v2 + b.coll s ∧
  E s.vEnd ≤ E s.v3 + b.post s

/-- The substeps of a tick in order: each begins where the previous one ended. -/
def Chained : List SubstepStages → Prop
  | [] => True
  | [_] => True
  | a :: b :: rest => b.vBegin = a.vEnd ∧ Chained (b :: rest)

def sumBy (f : SubstepStages → ℚ) (ss : List SubstepStages) : ℚ := (ss.map f).foldl (· + ·) 0

theorem foldl_add_init (l : List ℚ) (a : ℚ) : l.foldl (· + ·) a = a + l.foldl (· + ·) 0 := by
  induction l generalizing a with
  | nil => simp only [List.foldl_nil]; grind
  | cons x xs ih =>
    simp only [List.foldl_cons]
    rw [ih (a + x), ih (0 + x)]
    grind

theorem sumBy_cons (f : SubstepStages → ℚ) (s : SubstepStages) (ss : List SubstepStages) :
    sumBy f (s :: ss) = f s + sumBy f ss := by
  simp only [sumBy, List.map_cons, List.foldl_cons]
  rw [foldl_add_init _ (0 + f s)]
  grind

/-- One substep: `E` at its end is at most `E` at its beginning plus its budgets and pulls. -/
theorem substep_energy_le (b : Budgets) (V mass : ℚ) (s : SubstepStages)
    (h : StageBounded b V mass s) :
    E s.vEnd ≤ E s.vBegin + b.total s + pullAllowance V mass s := by
  obtain ⟨h1, h2, h3, h4⟩ := h
  simp only [Budgets.total]
  grind

/-- **The reduction.** Over chained substeps that respect their stage bounds,
    `E(end) ≤ E(start) + Σ budgets + Σ pull allowances`. -/
theorem energy_gain_le (b : Budgets) (V mass : ℚ) :
    ∀ (s : SubstepStages) (ss : List SubstepStages),
      Chained (s :: ss) → (∀ t ∈ s :: ss, StageBounded b V mass t) →
      E ((s :: ss).getLast (by simp)).vEnd ≤
        E s.vBegin + sumBy b.total (s :: ss) + sumBy (pullAllowance V mass) (s :: ss)
  | s, [], _, hb => by
    have := substep_energy_le b V mass s (hb s (by simp))
    simp only [List.getLast_singleton, sumBy, List.map_cons, List.map_nil, List.foldl_cons,
      List.foldl_nil]
    grind
  | s, t :: ts, hc, hb => by
    have hs := substep_energy_le b V mass s (hb s (by simp))
    obtain ⟨hlink, hrest⟩ := hc
    have ih := energy_gain_le b V mass t ts hrest (fun u hu => hb u (by simp_all))
    rw [List.getLast_cons (by simp)]
    rw [sumBy_cons b.total s, sumBy_cons (pullAllowance V mass) s]
    rw [hlink] at ih
    grind

/-- **A gain above the budgets needs a pull**: if `E` grows by more than the budgets, the pulls'
    allowance is positive, so some substep of the tick has a pull. -/
theorem gain_needs_pull (b : Budgets) (V mass : ℚ) (s : SubstepStages) (ss : List SubstepStages)
    (hc : Chained (s :: ss)) (hb : ∀ t ∈ s :: ss, StageBounded b V mass t)
    (hgain : E ((s :: ss).getLast (by simp)).vEnd > E s.vBegin + sumBy b.total (s :: ss)) :
    sumBy (pullAllowance V mass) (s :: ss) > 0 := by
  have := energy_gain_le b V mass s ss hc hb
  grind

/-- **The pulls explain the gain**: their allowance covers all the gain but the budgets. -/
theorem pulls_explain_gain (b : Budgets) (V mass : ℚ) (s : SubstepStages) (ss : List SubstepStages)
    (hc : Chained (s :: ss)) (hb : ∀ t ∈ s :: ss, StageBounded b V mass t) :
    sumBy (pullAllowance V mass) (s :: ss) ≥
      E ((s :: ss).getLast (by simp)).vEnd - E s.vBegin - sumBy b.total (s :: ss) := by
  have := energy_gain_le b V mass s ss hc hb
  grind

theorem sumBy_pos_exists (f : SubstepStages → ℚ) :
    ∀ ss : List SubstepStages, sumBy f ss > 0 → ∃ t ∈ ss, f t > 0
  | [], h => by simp [sumBy] at h
  | t :: ts, h => by
    rw [sumBy_cons] at h
    by_cases ht : f t > 0
    · exact ⟨t, by simp, ht⟩
    · obtain ⟨u, hu, hpos⟩ := sumBy_pos_exists f ts (by grind)
      exact ⟨u, by simp [hu], hpos⟩

theorem pullAllowance_pos_has_pull (V mass : ℚ) (t : SubstepStages)
    (h : pullAllowance V mass t > 0) : t.pulls ≠ [] := by
  intro hnil
  simp [pullAllowance, hnil] at h

/-- The substeps of one tick's log for `corpus`, with exact stage velocities (substeps with a
    non-finite velocity are dropped). -/
def stagesOfLog (corpus : Nat) (log : Array UberObs) : List SubstepStages := Id.run do
  let mut out : Array SubstepStages := #[]
  let mut vb : Option Q3 := none
  let mut st : Array (Option Q3) := #[none, none, none, none]
  let mut dt : ℚ := 0
  let mut pulls : List CorrectionObs := []
  for o in log do
    match o with
    | .substepBegin c d _ v =>
      if c == corpus then
        vb := Q3.ofVec3? v
        dt := (d.toRat?).getD 0
        pulls := []
        st := #[none, none, none, none]
    | .correction k => pulls := pulls ++ [k]
    | .substepStage c k _ v _ _ _ => if c == corpus then st := st.set! k (Q3.ofVec3? v)
    | .substepEnd c _ v =>
      if c == corpus then
        match vb, st[1]!, st[2]!, st[3]!, Q3.ofVec3? v with
        | some b, some a1, some a2, some a3, some e =>
          out := out.push { vBegin := b, v1 := a1, v2 := a2, v3 := a3, vEnd := e, dt, pulls }
        | _, _, _, _, _ => pure ()
    | .donutEntry _ => pure ()
  return out.toList

/-- Decides `StageBounded` (for checking the stage bounds on recorded runs). -/
instance (b : Budgets) (V mass : ℚ) (s : SubstepStages) : Decidable (StageBounded b V mass s) := by
  unfold StageBounded; infer_instance

/-- **The situation and the gain** (squared speeds): starting speed in `[lo, hi]`, neither start
    nor end climbing or falling faster than half the speed (`4·v_y² ≤ |v|²`), the rotation speed at
    most `Ω`, and a gain of at
    least `G` (stated as `E(end) ≥ E(start) + 2·lo·G + G²`, which a gain of `G` from a speed of at
    least `lo` implies). -/
structure GainSituation (lo hi Ω G : ℚ) (vStart ωStart vEnd : Q3) : Prop where
  band_lo : lo * lo ≤ E vStart
  band_hi : E vStart ≤ hi * hi
  climb_start : 4 * (vStart.y * vStart.y) ≤ E vStart
  climb_end : 4 * (vEnd.y * vEnd.y) ≤ E vEnd
  /-- a reasonable rotation speed: `|ω| ≤ Ω` -/
  rotation : E ωStart ≤ Ω * Ω
  gain : E vEnd ≥ E vStart + 2 * lo * G + G * G

/-- **The theorem**: in a gain situation whose gain exceeds the budgets, a substep of the tick has
    a radius correction (the donut pull), and the pulls' kernel terms
    `Σ (2·V·K + K²)`, `K = |(t²/r)·e^((r−R)·a − v_r·b)|·dt/m`, account for the whole gain but the
    budgets. -/
theorem gain_is_pull (b : Budgets) (V mass lo hi Ω G : ℚ) (ωStart : Q3) (s : SubstepStages)
    (ss : List SubstepStages) (hc : Chained (s :: ss)) (hb : ∀ t ∈ s :: ss, StageBounded b V mass t)
    (hsit : GainSituation lo hi Ω G s.vBegin ωStart ((s :: ss).getLast (by simp)).vEnd)
    (hbudget : 2 * lo * G + G * G > sumBy b.total (s :: ss)) :
    (∃ t ∈ s :: ss, t.pulls ≠ []) ∧
    sumBy (pullAllowance V mass) (s :: ss) ≥ 2 * lo * G + G * G - sumBy b.total (s :: ss) := by
  have hg := hsit.gain
  have hpos := gain_needs_pull b V mass s ss hc hb (by grind)
  obtain ⟨t, ht, htpos⟩ := sumBy_pos_exists _ _ hpos
  refine ⟨⟨t, ht, pullAllowance_pos_has_pull V mass t htpos⟩, ?_⟩
  have := pulls_explain_gain b V mass s ss hc hb
  grind

end Uber
end Forever
