/-
  Port of ForeverValidator `engine/physics/world/physics_step.cpp`: `CHmsZoneDynamic::PhysicsStep2`
  and `PhysicsStep2OptimizedCpu`.

  Both C++ functions have the same control flow; they differ only in the detection call
  (`DetectCollisionsCorpus` vs `DetectCollisionsCorpusOptimizedCpu`). The optimized detection is
  outside this module (the optimized CPU backend), so `physicsStep2Core` takes the detection as a
  parameter. `PhysicsStep2` passes `CollDetect.detectCollisionsCorpus`.

  Boundaries (parameters, named after the C++ callee):
  * `CMwCmdBufferCore::Current()->Timer().GetSchemePeriod()`: the `schemePeriod` input (MwTime).
  * `CHmsCollisionSubstepObserver::BeforeCollisionSubstep/AfterCollisionSubstep`: `observer`.
  * `CHmsCollisionManager::SZone::DetectCollisionsCorpusOptimizedCpu`: the `detect` argument.
-/
import Core.Engine.Collision.Detection

namespace Forever
namespace Engine

namespace CollStep

/-- `CHmsZoneDynamic_PhysicsStep2MaxSubsteps`. -/
def maxSubsteps : Nat := 1000

/-- `secondsFromMwTimeForPhysicsStep2(schemePeriodMwTime)`:
    `static_cast<float>(static_cast<int32_t>(p)) * 0.001f`. -/
def secondsFromMwTime (p : UInt32) : B32 :=
  let n := p.toNat
  let signed : Int := if n ≥ 2 ^ 31 then (n : Int) - 2 ^ 32 else (n : Int)
  fromInt32 signed * flit "0.001"

/-- `ComputeSubstepCount(linearSpeedLength, angularSpeedLength, dt, maxStepDistance)`:
    `trunc((linear + angular) * dt / maxStep) + 1` (uint32 modulo). -/
def computeSubstepCount (linearSpeedLength angularSpeedLength dt maxStepDistance : B32) : Nat :=
  let speedSum := linearSpeedLength + angularSpeedLength
  let scaled := (speedSum * dt) / maxStepDistance
  truncateToUint32Modulo scaled + 1

/-- The shared body of `PhysicsStep2` and `PhysicsStep2OptimizedCpu`. `detect cz buffer corpus`
    is the collision detection for that flavour. -/
def physicsStep2Core (z : Nat) (schemePeriod : UInt32)
    (observer : Option (Bool → Nat → B32 → WM Unit))
    (detect : Nat → Nat → Nat → WM Unit) : WM Unit := do
  let notify (before : Bool) (corpus : Nat) (dt : B32) : WM Unit := do
    -- uberbug-model observation (Lean-only): the substep's boundary state of the corpus
    match (← getCorpus corpus).dyna with
    | some d =>
      let st := d.currentState
      let o : UberObs :=
        if before then .substepBegin corpus dt st.position st.linearSpeed
        else .substepEnd corpus st.position st.linearSpeed
      modify fun w => { w with uberLog := w.uberLog.push o }
    | none => pure ()
    match observer with
    | some f => f before corpus dt
    | none => pure ()
  let stage (k : Nat) (corpus : Nat) : WM Unit := do
    match (← getCorpus corpus).dyna with
    | some d =>
      let st := d.currentState
      let o : UberObs := .substepStage corpus k st.position st.linearSpeed st.angularSpeed st.force st.torque
      modify fun w => { w with uberLog := w.uberLog.push o }
    | none => pure ()
  let dt := secondsFromMwTime schemePeriod
  let zr ← getZone z
  let cz := zr.collision.getD 0
  let zb := zr.collisionBuffer
  let dynamicCorpuses := zr.dynamicCorpuses
  -- First pass: forces and pre-collision integration of the non-excluded dynamic corpora.
  for c in dynamicCorpuses do
    if !(← CHmsCorpus.isExcludedFromInitialForcePass c) then
      CHmsZoneDynamic.computeCorpusForces z c dt
      CHmsCorpus.modifyDyna c fun d => d.doPreCollisionDynamic dt
  CollZone.prepareCollisions cz
  for g in [0:5] do
    if (← CollHeap.getG cz g).disabled then
      continue
    let groupCorpusCount := (← CollHeap.getG cz g).movingCorpuses.size
    for gi in [0:groupCorpusCount] do
      let corpus := (← CollHeap.getG cz g).movingCorpuses[gi]!.corpus
      match (← getCorpus corpus).dyna with
      | none =>
        CollHeap.bufClear zb
        detect cz zb corpus
        CollResponse.computeCollisionResponse zb
        continue
      | some dyna0 =>
        if !dyna0.isDynamicActive then
          continue
        CHmsCorpus.modifyDyna corpus fun d => d.copyStateToTemp
        let some d := (← getCorpus corpus).dyna | continue
        let maxStepDistance := d.dynaParams.maxStepDistance
        let linearSpeed := d.getLinearSpeed
        let angularSpeed := d.getAngularSpeed
        let linearSpeedLength := linearSpeed.physicsStep2LinearSpeedLength
        let angularSpeedLength := angularSpeed.physicsStep2AngularSpeedLength
        let substeps0 := computeSubstepCount linearSpeedLength angularSpeedLength dt maxStepDistance
        let substeps := if substeps0 > maxSubsteps then maxSubsteps else substeps0
        let mut remainingDt := dt
        if substeps > 1 then
          let splitDt := dt / fromUnsignedInteger substeps
          for _ in [0:substeps - 1] do
            notify true corpus splitDt
            CHmsZoneDynamic.computeCorpusForces z corpus splitDt
            stage 1 corpus
            CHmsCorpus.modifyDyna corpus fun x => x.doPreCollisionDynamic splitDt
            stage 2 corpus
            CollHeap.bufClear zb
            detect cz zb corpus
            CollResponse.computeCollisionResponse zb
            stage 3 corpus
            CHmsCorpus.modifyDyna corpus fun x => x.doPostCollisionDynamic
            notify false corpus splitDt
            remainingDt := remainingDt - splitDt
        notify true corpus remainingDt
        CHmsZoneDynamic.computeCorpusForces z corpus remainingDt
        stage 1 corpus
        CHmsCorpus.modifyDyna corpus fun x => x.doPreCollisionDynamic remainingDt
        stage 2 corpus
        CollHeap.bufClear zb
        detect cz zb corpus
        CollResponse.computeCollisionResponse zb
        stage 3 corpus
        CHmsCorpus.modifyDyna corpus fun x => x.doPostCollisionDynamic
        notify false corpus remainingDt
        CHmsCorpus.modifyDyna corpus fun x => x.copyTempToState
  for c in dynamicCorpuses do
    CHmsCorpus.notifyOwnerAfterContacts c

/-- `CHmsZoneDynamic::PhysicsStep2()`. -/
def physicsStep2 (z : Nat) (schemePeriod : UInt32)
    (observer : Option (Bool → Nat → B32 → WM Unit)) : WM Unit :=
  physicsStep2Core z schemePeriod observer fun cz zb corpus => CollDetect.detectCollisionsCorpus cz zb corpus

/-- `CHmsZoneDynamic::PhysicsStep2OptimizedCpu()`, with the optimized detection as a parameter. -/
def physicsStep2OptimizedCpu (z : Nat) (schemePeriod : UInt32)
    (observer : Option (Bool → Nat → B32 → WM Unit))
    (detectOptimizedCpu : Nat → Nat → Nat → WM Unit) : WM Unit :=
  physicsStep2Core z schemePeriod observer detectOptimizedCpu

end CollStep

end Engine
end Forever
