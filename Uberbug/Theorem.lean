/-
  The speed-gain theorem on the engine.

  For a set `S` of engine states (for example: the states reachable on a map with the StadiumCar),
  if every substep of every tick from `S` respects the stage bounds (`EngineStageBounds`) and the
  substeps of a tick are chained (`EngineChained`), then every tick from `S` that starts near the
  given speed, with a bounded rotation, not climbing or falling faster than half its speed at
  either end, and gains more than the budgets, contains a donut pull; and the pulls' kernel terms
  (`Kernel.lean`) account for the whole gain but the budgets.

  `EngineStageBounds` and `EngineChained` are properties of the engine, proved stage by stage:
  `StageFacts.lean` (post-collision: budget 0; integration: exactly `(F·1/m)·dt`), and the
  remaining stages (car code, non-pull forces, collision response: the vehicle's
  `ComputeForces` and `AbsorbContact`) are listed in ROADMAP.md. On recorded runs they are checked
  exactly, substep by substep (`vtick --gains`).
-/
import Uberbug.Kernel

namespace Forever
namespace Uber
open Engine Engine.Runtime

/-- The car corpus' substeps in the tick run from `s` on `inp`, with exact velocities. -/
def tickStages (s : SimState) (inp : TickInput) : List SubstepStages :=
  stagesOfLog s.body.corpus (tick s inp).heap.hms.uberLog

/-- **Stage bounds of the engine** on the states `S`. -/
def EngineStageBounds (S : SimState → Prop) (b : Budgets) (V : ℚ) (mass : SimState → ℚ) : Prop :=
  ∀ s, S s → ∀ inp, ∀ t ∈ tickStages s inp, StageBounded b V (mass s) t

/-- **Chained substeps**: within a tick, each substep of the car begins where the previous one
    ended. -/
def EngineChained (S : SimState → Prop) : Prop :=
  ∀ s, S s → ∀ inp, Chained (tickStages s inp)

/-- **The theorem.** On the states `S`, under the engine's stage bounds: a tick that starts in
    the situation (speed in `[lo, hi]`, rotation at most `Ω`, climb at most half the speed at both
    ends) and gains `G` with `2·lo·G + G²` above the tick's budgets contains a pull, and the pulls'
    kernel terms account for all of the gain but the budgets. -/
theorem near_speed_gain_is_pull (S : SimState → Prop) (b : Budgets) (V : ℚ) (mass : SimState → ℚ)
    (hB : EngineStageBounds S b V mass) (hC : EngineChained S)
    (lo hi Ω G : ℚ) (s : SimState) (hs : S s) (inp : TickInput) (ωStart : Q3)
    (t0 : SubstepStages) (ts : List SubstepStages) (hss : tickStages s inp = t0 :: ts)
    (hsit : GainSituation lo hi Ω G t0.vBegin ωStart ((t0 :: ts).getLast (by simp)).vEnd)
    (hbudget : 2 * lo * G + G * G > sumBy b.total (t0 :: ts)) :
    (∃ t ∈ tickStages s inp, t.pulls ≠ []) ∧
    sumBy (pullAllowance V (mass s)) (t0 :: ts) ≥ 2 * lo * G + G * G - sumBy b.total (t0 :: ts) := by
  have hb : ∀ t ∈ t0 :: ts, StageBounded b V (mass s) t := by
    intro t ht; exact hB s hs inp t (hss ▸ ht)
  have hc : Chained (t0 :: ts) := hss ▸ hC s hs inp
  have := gain_is_pull b V (mass s) lo hi Ω G ωStart t0 ts hc hb hsit hbudget
  rw [hss]; exact this

end Uber
end Forever
