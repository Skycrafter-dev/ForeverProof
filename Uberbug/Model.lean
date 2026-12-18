/-
  The uberbug model.

  An uberbug is the game's own donut pull acting on a car that a hit has pushed away from the
  donut's centre (see the "Uberbug model" write-up). In the order the engine runs it:

  1. **The donut starts** on a collision substep `k` of the car:
     `CSceneVehicleCar::EnterCircularBurnout` runs (gas, brake and steering held, wheels on the
     ground, nose speed between `donutSpeedLow` and `donutSpeedHigh`) and leaves the burnout phase
     at `CircularDrift`. It places the centre `targetRadius` metres from the body centre, at a
     right angle to the velocity, on the steering side.
  2. **The hit**: the contacts of that same substep `k` push the car (position and velocity),
     away from the centre in an uber.
  3. **The pull** on the car's next substep `k + 1`: `ApplyCircularBurnoutForces` corrects the
     radius with the force `t² / r · e^((r − R) · a − v_r · b)` toward the centre (`t` the
     tangential speed, `r` the distance to the centre, `R` the target radius, `v_r` the speed
     toward the centre, `a = radiusCorrectionScale`, `b = radiusCorrectionSpeedScale`).
  4. **The result**: the car's speed at the end of substep `k + 1`, after the pull and that
     substep's contacts and braking.

  It is an **uber** when the result is greater than the speed at the start of substep `k`: the
  pull more than recovers what the hit, the contacts and the braking took.

  Everything here is defined on the engine's own observation log (`UberObs`, written by the
  engine where the C++ runs each step: `PhysicsStep2`'s substep boundaries,
  `EnterCircularBurnout`, the radius correction of `ApplyCircularBurnoutForces`). Speeds are
  compared exactly (rational values of the floats), so no rounding enters the definition.
-/
import Core.Engine.Runtime.Wiring

namespace Forever
namespace Uber
open Engine Engine.Runtime

/-! ### Exact speeds -/

/-- Exact squared length of a float vector (`none` if a component is not finite). -/
def lengthSq? (v : Vec3) : Option ℚ := do
  let x ← v.x.toRat?
  let y ← v.y.toRat?
  let z ← v.z.toRat?
  pure (x * x + y * y + z * z)

/-- `|a| > |b|`, exactly. False when either is not finite. -/
def faster (a b : Vec3) : Bool :=
  match lengthSq? a, lengthSq? b with
  | some p, some q => decide (q < p)
  | _, _ => false

/-! ### Substeps of a run -/

/-- One collision substep of a corpus: its boundary states and what the car code did in it. -/
structure Substep where
  /-- index of the tick (in the run) the substep belongs to -/
  tick : Nat
  corpus : Nat
  dt : B32
  posBegin : Vec3
  velBegin : Vec3
  posEnd : Vec3
  velEnd : Vec3
  /-- donut entries (`EnterCircularBurnout`) during the substep, in order -/
  entries : Array DonutEntryObs := #[]
  /-- radius corrections (the pull) during the substep, in order -/
  pulls : Array CorrectionObs := #[]
  deriving Inhabited

/-- The substeps of one tick's log, in order. Observations outside a substep (the initial force
    pass of corpora that are not stepped) belong to no substep. -/
def substepsOfTick (tick : Nat) (log : Array UberObs) : Array Substep := Id.run do
  let mut out : Array Substep := #[]
  let mut cur : Option Substep := none
  for o in log do
    match o with
    | .substepBegin c dt p v =>
      cur := some { tick, corpus := c, dt, posBegin := p, velBegin := v, posEnd := p, velEnd := v }
    | .donutEntry e => cur := cur.map fun s => { s with entries := s.entries.push e }
    | .correction k => cur := cur.map fun s => { s with pulls := s.pulls.push k }
    | .substepStage .. => pure ()
    | .substepEnd _ p v =>
      if let some s := cur then out := out.push { s with posEnd := p, velEnd := v }
      cur := none
  return out

/-- The substeps of a run, given each tick's log in order. -/
def substepsOfRun (logs : Array (Array UberObs)) : Array Substep :=
  (logs.mapIdx fun t log => substepsOfTick t log).flatten

/-! ### The uber event -/

/-- A donut start on substep `start` followed by the pull on the same corpus' next substep. -/
structure UberEvent where
  start : Substep
  pull : Substep
  /-- the donut start (`started`: the phase is `CircularDrift` afterwards) -/
  entry : DonutEntryObs
  /-- the pull of the next substep -/
  correction : CorrectionObs
  deriving Inhabited

/-- Speed when the donut starts (start of substep `k`). -/
def UberEvent.speedIn (e : UberEvent) : Vec3 := e.start.velBegin
/-- Speed after the pull (end of substep `k + 1`). -/
def UberEvent.speedOut (e : UberEvent) : Vec3 := e.pull.velEnd
/-- The pull is an uber: the result is faster than the car was when the donut started. -/
def UberEvent.isUber (e : UberEvent) : Bool := faster e.speedOut e.speedIn

/-- Every donut start followed by a pull on the corpus' next substep (whether or not an uber). -/
def donutPulls (ss : Array Substep) : Array UberEvent := Id.run do
  let mut out : Array UberEvent := #[]
  for i in [0:ss.size] do
    let a := ss[i]!
    -- the corpus' next substep
    match (ss.extract (i + 1) ss.size).find? (·.corpus == a.corpus) with
    | none => pure ()
    | some b =>
      -- the last entry of substep k decides the donut that substep k + 1 pulls
      match a.entries.back?, b.pulls[0]? with
      | some e, some k => if e.started then out := out.push { start := a, pull := b, entry := e, correction := k }
      | _, _ => pure ()
  return out

/-- The uber events of a run. -/
def ubers (ss : Array Substep) : Array UberEvent := (donutPulls ss).filter (·.isUber)

/-! ### Runs of the engine -/

/-- The engine run from `s` on `inputs`: the states after each tick. -/
def run (s : SimState) (inputs : List TickInput) : List SimState :=
  match inputs with
  | [] => []
  | i :: is => let s' := tick s i; s' :: run s' is

/-- Each tick's observation log along a run. -/
def runLogs (s : SimState) (inputs : List TickInput) : Array (Array UberObs) :=
  ((run s inputs).map (·.heap.hms.uberLog)).toArray

/-- **`UberAt s inputs t`**: in the run from `s` on `inputs`, the pull of an uber happens during
    tick `t` (the tick's index in `inputs`). -/
def UberAt (s : SimState) (inputs : List TickInput) (t : Nat) : Prop :=
  t ∈ (ubers (substepsOfRun (runLogs s inputs))).toList.map (·.pull.tick)

end Uber
end Forever
