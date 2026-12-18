/-
  Port of ForeverValidator `simulation/runtime/replay_finish_time_estimator.cpp`:
  `RefineReplayFinishTime`.

  The C++ uses `double` for the nanosecond timeline and `float` for the substep duration.
  Doubles are `B64` (`Fp fmt64`), floats are `B32`. `std::floor`, `std::ceil` and
  `std::isfinite` are not in the Binary32 port, so they are built from `Fp.trunc` and `Fp.lt`
  (exact for every finite value, which is all that the guards let through).

  The C++ bisection `for (;;)` is unbounded; the Lean `while true` is the same loop (the interval
  `[lower, upper]` shrinks to one nanosecond, which ends it; no fuel is needed for the port).

  Boundary: `probe` is the `ReplayFinishProbe` std::function, a parameter of type `B32 → Bool`.
  `forevervalidator::FinishTimeEstimate` is modelled as three `Nat` fields (all < 2^64).
-/
import Core.Float.Convert
import Core.Float.Literal

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayFinishSubstep`. -/
structure FinishSubstep where
  tickTimeMs : UInt32 := 0
  tickPeriodMs : UInt32 := 0
  substepStartSeconds : B64
  substepDurationSeconds : B32

/-- `forevervalidator::FinishTimeEstimate`. -/
structure FinishTimeEstimate where
  lowerBoundNs : Nat := 0
  upperBoundNs : Nat := 0
  estimatedNs : Nat := 0
  deriving DecidableEq, Repr

/-- `FinishTimeEstimate::IsValid()`. -/
def FinishTimeEstimate.isValid (e : FinishTimeEstimate) : Bool :=
  e.lowerBoundNs < e.upperBoundNs &&
    e.upperBoundNs - e.lowerBoundNs ≤ 1 &&
    e.estimatedNs == e.upperBoundNs

/-- `NanosecondsPerSecond = 1000000000.0` (double). -/
def nanosecondsPerSecond : B64 := dlit "1000000000.0"

/-- `static_cast<double>(uint64)`: the value is rounded to nearest-even, as in the C++ conversion. -/
def u64ToB64 (n : Nat) : B64 := Fp.ofInt fmt64 (n : Int)

/-- `static_cast<float>(double)`. -/
def b64ToB32 (x : B64) : B32 := Fp.toB32 x

/-- `std::floor(double)`, for finite values. -/
def b64Floor (x : B64) : B64 :=
  let t := Fp.trunc x
  if Fp.lt x t then Fp.sub t (dint 1) else t

/-- `std::ceil(double)`, for finite values. -/
def b64Ceil (x : B64) : B64 :=
  let t := Fp.trunc x
  if Fp.lt t x then Fp.add t (dint 1) else t

/-- `static_cast<std::uint64_t>(double)` for a value in range. -/
def b64ToU64 (x : B64) : Nat := (Fp.truncInt x).toNat

/-- `RefineReplayFinishTime(substep, probe)`. The C++ probe mutates the live runtime (each call
    restores the pre-substep clone and runs a partial substep), so the probe here threads a state:
    it gets the state the previous call left and returns the next one. -/
def refineReplayFinishTimeS {σ : Type} (substep : FinishSubstep) (probe : B32 → σ → Bool × σ)
    (s0 : σ) : Option FinishTimeEstimate × σ := Id.run do
  let mut st := s0
  if !(Fp.isFinite substep.substepStartSeconds) ||
      Fp.lt substep.substepStartSeconds (dint 0) ||
      !(Fp.isFinite substep.substepDurationSeconds) ||
      !(Fp.gt substep.substepDurationSeconds (flit "0.0")) then
    return (none, st)
  -- tickStartNs = uint64(tickTimeMs) * 1000000 (exact, fits in uint64).
  let tickStartNs : Nat := substep.tickTimeMs.toNat * 1000000
  let mut lower := Fp.add (u64ToB64 tickStartNs)
    (Fp.mul substep.substepStartSeconds nanosecondsPerSecond)
  let mut upper := Fp.add lower
    (Fp.mul (Fp.toB64 substep.substepDurationSeconds) nanosecondsPerSecond)
  if !(Fp.isFinite lower) || !(Fp.isFinite upper) ||
      Fp.lt lower (dint 0) || !(Fp.lt lower upper) ||
      Fp.gt upper (u64ToB64 (2 ^ 64 - 2)) then
    return (none, st)
  let (ok, st1) := probe substep.substepDurationSeconds st
  st := st1
  if !ok then
    return (none, st)
  let substepStartNs := lower
  -- Bisection over whole nanoseconds strictly inside (lower, upper].
  while true do
    let firstInteriorNs : Nat := b64ToU64 (b64Floor lower) + 1
    let upperCeilingNs : Nat := b64ToU64 (b64Ceil upper)
    if upperCeilingNs == 0 || firstInteriorNs ≥ upperCeilingNs then
      break
    let lastInteriorNs : Nat := upperCeilingNs - 1
    let candidateNs : Nat := firstInteriorNs + (lastInteriorNs - firstInteriorNs) / 2
    let partialSeconds :=
      Fp.div (Fp.sub (u64ToB64 candidateNs) substepStartNs) nanosecondsPerSecond
    if Fp.le partialSeconds (dint 0) then
      lower := u64ToB64 candidateNs
      continue
    let (hit, st2) := probe (b64ToB32 partialSeconds) st
    st := st2
    if hit then
      upper := u64ToB64 candidateNs
    else
      lower := u64ToB64 candidateNs
  let estimate : FinishTimeEstimate :=
    { lowerBoundNs := b64ToU64 (b64Floor lower)
      upperBoundNs := b64ToU64 (b64Ceil upper)
      estimatedNs := b64ToU64 (b64Ceil upper) }
  return (if estimate.isValid then some estimate else none, st)

/-- `RefineReplayFinishTime(substep, probe)` with a pure probe. -/
def refineReplayFinishTime (substep : FinishSubstep) (probe : B32 → Bool) :
    Option FinishTimeEstimate :=
  (refineReplayFinishTimeS substep (fun d (u : Unit) => (probe d, u)) ()).1

end Runtime
end Engine
end Forever
