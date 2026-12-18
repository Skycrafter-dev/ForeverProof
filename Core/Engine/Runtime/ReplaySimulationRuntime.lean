/-
  Port of ForeverValidator `simulation/runtime/replay_simulation_runtime.cpp`, Reference path:
  `ReplaySimulationRuntime::Start`, `Step`, `FinishTimeMs`, `ReplayVehicleItemProperties`, and the
  finish-time estimation (`State::BeforeCollisionSubstep`, `State::AfterCollisionSubstep`,
  `EstimateFinishTime`, `ProbeFinishSubstep`).

  Skipped (as stated by the task): `BuildReplayStuntSimulationState` and every stunt call (stunts
  are never enabled: `stuntsEnabled` is kept, always false for our runs), `StepOptimizedCpu*`,
  the semantic hashes, `PrepareOptimizedCpuStaticTransforms` /
  `CertifyOptimizedCpuStaticTransformsForAdvance`, the `ReplaySimulationStepExecution` frames
  (`simulatedFrame`, `writeFrame`, `finishTickMs`: unused by the proof), and the `phase` checks
  (`Detached/Idle/Stepping` only guard misuse).

  State: everything lives in `SimState` (Types.lean); a snapshot (`RuntimeClone`,
  `CTrackManiaRace::RuntimeClone`) is the `SimState` value captured at that point. The physics step
  `state.world.Step()` runs as `Ext.runWorldStep c.hooks (PhysicsWorld.step ...) s`, which installs
  the callback bodies.

  Finish-time estimation. `Step` captures the pre-tick state when the race is not completed. When
  the race becomes completed during the tick, `EstimateFinishTime` replays the tick from the
  pre-tick snapshot with the collision substep observer installed: the observer
  (`finishObserver`, the `CHmsCollisionSubstepObserver` of `State`) runs inside the physics step
  on the object heap (`WM`) and keeps the snapshot of the last substep before the transition in
  `SimState.finish.finishSubstepSnapshot` (through the heap's `ext` slot, `getExt` / `setExt`).
  The bisection `RefineReplayFinishTime` then probes the finishing substep with shorter durations
  (`probeFinishSubstep`), each time starting from that snapshot.
  A capture is a value copy (the `SimState` at that point, or the object heap plus the non-heap
  state for the observer's snapshot); a restore (`restoreClone`) copies back only the members the
  C++ `RuntimeClone`s hold and keeps every other member of the live state, so leftovers of the
  replayed tick and of the last probe stay in the final state exactly as in the C++.

  Boundaries (inputs, `StartInput`): `ReplayPhysicsWorld::ConnectMapScene` (the map scene
  selection of the collision zone), `ReplayEnvironment::Build` / `InstallWater`,
  `ReplayMapScene::IsActive`, `BuildReplayValidationSpawnLocation`, and the vehicle installation
  steps listed in `VehicleStartInput` (ReplayVehicleSimulation.lean).
-/
import Core.Engine.Runtime.ReplayVehicleSimulation
import Core.Engine.Runtime.ReplayEnvironment
import Core.Engine.Runtime.ReplayCheckpointTrigger

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayVehicleItemProperties()`: `EContactInterest_Local` (2), `ECollisionGroup_Dynamic` (3),
    `EDynamicType_Normal` (2). -/
def replayVehicleItemProperties : ItemProps :=
  { contactInterest := 2
    collisionGroup := 3
    dynamicType := 2
    active := true
    shadowTexCastedEnabled := true
    shadowFakeEnabled := true
    lightLensFlareEnabled := true
    shadowTexCastedCount := 1
    shadowCasterGroupMask := 2
    shadowReceiverGroupMask := 0xff6 }

/-- `ReplaySimulationRunResult` (the values `Start` returns). -/
inductive ReplaySimulationRunResult
  | success
  /-- `MapReplaySceneResult(sceneResult)`: the map scene was not ready. -/
  | mapSceneNotReady
  | vehicleCollisionModelFailed
  deriving DecidableEq, Repr, Inhabited

/-- The inputs of `ReplaySimulationRuntime::Start`: the definition's parts and the results of the
    steps of other C++ files. -/
structure StartInput where
  /-- `state.world.ConnectMapScene(...)`: `none` when the result is not `Ready`, else the
      collision-manager zone chosen by `SelectCollisionZone` (`collisionZone_`). -/
  mapScene : Option Nat
  /-- `definition.vehicle.dynaParameters`. -/
  dynaParameters : ReplayDynaParameters
  /-- `state.environment.Build(definition.environment)`: the force-field heap ids and the zone
      damping coefficients. -/
  envFields : Array Nat
  envLinearDamping : B32
  envAngularDamping : B32
  /-- `state.environment.InstallWater(zone, collisionZone, definition.environment.water)`. -/
  installWater : WM Unit
  /-- `mapScene.IsActive()`. -/
  mapSceneActive : Bool
  /-- `BuildReplayValidationSpawnLocation(spawnLocation, validationSeed)`. -/
  validationSpawnLocation : Iso4
  /-- The vehicle part (`ReplayVehicleSimulation::Start`). -/
  vehicle : VehicleStartInput

/-- `ReplaySimulationRuntime::Start(definition, mapScene, spawnLocation, firstTick, validationSeed)`.
    `s` is the constructed runtime (`ReplayVehicleSimulation.construct`, the physics world, the
    body allocated by `ReplayVehicleBody.create`). -/
def start (c : Callees) (input : StartInput) (spawnLocation : Iso4) (firstTick : TickInput)
    (s : SimState) : SimState × ReplaySimulationRunResult := Id.run do
  -- `optimizedCpuVehicleForces.Reset(); finishTime.reset(); captureFinishTransition = false;
  --  finishTransitionFound = false; finishSubstepSnapshot.reset();`
  let mut s : SimState :=
    { s with finishTime := none
             finish := { s.finish with captureFinishTransition := false, finishTransitionFound := false,
                                       finishSubstepSnapshot := none } }
  let some collisionZone := input.mapScene | return (s, .mapSceneNotReady)
  s := { s with envFields := input.envFields, envLinearDamping := input.envLinearDamping,
                envAngularDamping := input.envAngularDamping }
  s := (runHms s (ReplayVehicleBody.initializeAtSpawn s.body input.dynaParameters spawnLocation)).2
  s := (runHms s (ReplayVehicleBody.constructItem s.body replayVehicleItemProperties)).2
  s := (runHms s (ReplayVehicleBody.buildCorpus s.body)).2
  let (body, s1) := runHms s (ReplayVehicleBody.installEmptyCollisionTree s.body)
  s := { s1 with body := body }
  s := (runHms s input.installWater).2
  s := (runHms s (s.pw.addVehicleBody collisionZone s.body.corpus)).2
  let staticSceneReady := input.mapSceneActive
  let (s2, vehicleResult) := ReplayVehicleSimulation.start c input.vehicle firstTick s staticSceneReady
  s := s2
  if vehicleResult != .ready then return (s, .vehicleCollisionModelFailed)
  match ReplayVehicleSimulation.buildDynaParameters s with
  | some parameters => s := (runHms s (ReplayVehicleBody.installDynaParameters s.body parameters)).2
  | none => pure ()
  -- `ConfigureReplayStuntsSimulation(stuntsEnabled, limit)`: no race state changes when disabled.
  s := { s with stuntsEnabled := firstTick.actions.enableStuntsSimulation }
  s := (runHms s (ReplayVehicleBody.setSpawnLocation s.body (some input.validationSpawnLocation))).2
  s := { s with firstStep := true }
  return (s, .success)

/-- `FinishTimeMs()` of the runtime: `vehicle.FinishTimeMs()`. -/
def finishTimeMs (s : SimState) : Option UInt32 := ReplayVehicleSimulation.finishTimeMs s

/-- `FinishTime()`: the finish-time estimate. -/
def finishTime (s : SimState) : Option FinishTimeEstimate := s.finishTime

/-! ### Finish-time estimation -/

/-- The state captured by `State::BeforeCollisionSubstep`: the object heap (without its callback
    slots) and the non-heap state (the `st.heap` field is a placeholder), at the observer call. -/
structure FinishSnapshot where
  hms : HmsWorld
  st : SimState
  deriving Inhabited

deriving instance TypeName for FinishSnapshot

/-- The `CHmsCollisionSubstepObserver` of `ReplaySimulationRuntime::State`:
    `before = true` is `BeforeCollisionSubstep(corpus, dt)`, `false` is `AfterCollisionSubstep`.
    It runs in the physics step; the runtime state is the `ext` slot of the heap. -/
def finishObserver (before : Bool) (corpus : Nat) (dt : B32) : WM Unit := do
  let some e ← getExt | return
  let f := e.finish
  if before then
    -- `if (!captureFinishTransition || finishTransitionFound || &corpus != &body.Corpus()) return;`
    if !f.captureFinishTransition || f.finishTransitionFound || corpus != e.body.corpus then return
    let hms ← get
    let snapshot : FinishSnapshot :=
      { hms := { hms with hooks := none, ext := none },
        st := { e with finish := { f with finishSubstepSnapshot := none } } }
    setExt { e with finish :=
      { f with finishSubstepSnapshot := some (Dynamic.mk snapshot)
               finishSubstepStartSeconds := f.finishElapsedSeconds
               finishBeforeSubstep := e.race.progress.raceCompleted } }
  else
    -- `if (!captureFinishTransition || &corpus != &body.Corpus()) return;`
    if !f.captureFinishTransition || corpus != e.body.corpus then return
    let f1 :=
      if !f.finishTransitionFound && !f.finishBeforeSubstep && e.race.progress.raceCompleted then
        { f with finishTransitionFound := true, finishSubstepDurationSeconds := dt }
      else f
    setExt { e with finish :=
      { f1 with finishElapsedSeconds := Fp.add f1.finishElapsedSeconds (Fp.toB64 dt) } }

/-- `ReplaySimulationRuntime::RestoreRuntimeClone(clone)` together with
    `CTrackManiaRace::RestoreRuntimeClone(raceClone)`, on the live state `cur`. `src` is the state the
    clones were captured from (a capture is a value copy, so the clone is `src` itself); only the
    members the C++ clones hold are copied, every other member keeps its live value in `cur`
    (for example `CHmsCorpus::queriedLocation`, the collision zones, the trees' other fields, the
    tuning curves, the trigger mobils). Clone members, in C++ order:
    * world: the command buffer's simulation time (scheme period, tick time);
    * body: the item solid's physical parameters, the corpus local location, the dyna
      (`CHmsDyna::RuntimeClone` = every member of `HmsDyna`);
    * vehicle: `CSceneVehicle` (mobil flags through `EnableAbsorbContactCallback` /
      `EnablePhysicsUpdates`, events, water, async/network members), the wheels (each keeps its
      bound tree, which is then placed at the restored wheel pose), the car members, the dyna-part
      springs; the wheel-surface flags (and the same tree placement);
    * `firstStep`, `stuntsEnabled`, `finishTime`;
    * race: every member of `RaceState` except `currentTransformCheckpointFreewheelClearEnabled`. -/
def restoreClone (cur src : SimState) : SimState := Id.run do
  let b := cur.body
  let srcHms := src.heap.hms
  -- world
  let mut s : SimState :=
    { cur with pw := { cur.pw with schemePeriod := src.pw.schemePeriod, tickTimeMs := src.pw.tickTimeMs } }
  -- body
  let srcCorpus := srcHms.corpuses[b.corpus]!
  let hms := s.heap.hms
  let hms := { hms with
    solids := hms.solids.set! b.solid srcHms.solids[b.solid]!
    corpuses := hms.corpuses.modify b.corpus fun c =>
      { c with localIso := srcCorpus.localIso, dyna := srcCorpus.dyna } }
  s := { s with heap := { s.heap with hms := hms } }
  -- vehicle: CSceneVehicle::RestoreRuntimeClone (mobil flags first)
  let (_, s1) := runSM s (do
    CSceneMobil.enableAbsorbContactCallback b.vehicleMobil src.car.mobil.absorbContactEnabled
    CSceneMobil.enablePhysicsUpdates b.vehicleMobil src.car.mobil.physicsUpdatesEnabled)
  s := syncCarMobil s1
  let cc := s.car
  let sc := src.car
  let wheels : Array SimulationWheel := (Array.range cc.wheels.size).map fun i =>
    let w := sc.wheels[i]!
    { w with surfaceHandler := { w.surfaceHandler with tree := cc.wheels[i]!.surfaceHandler.tree } }
  let car : CarState :=
    { sc with
      vehicle := { cc.vehicle with
        vehicleEvents := sc.vehicle.vehicleEvents, water := sc.vehicle.water,
        updateAsync := sc.vehicle.updateAsync, networked := sc.vehicle.networked,
        predictionDelayTicks := sc.vehicle.predictionDelayTicks,
        stateSampleWindow := sc.vehicle.stateSampleWindow,
        asyncPeriodSeconds := sc.vehicle.asyncPeriodSeconds }
      mobil := cc.mobil
      vehicleStruct := cc.vehicleStruct
      wheelSurfaceObserver := cc.wheelSurfaceObserver
      wheels := wheels
      dynaParts := (Array.range cc.dynaParts.size).map fun i =>
        { cc.dynaParts[i]! with spring := sc.dynaParts[i]!.spring }
      itemEffects := cc.itemEffects
      uberEvents := cc.uberEvents }
  s := { s with car := car,
                wheelSurfaces := { s.wheelSurfaces with
                  movedByUpdateSurface := src.wheelSurfaces.movedByUpdateSurface } }
  -- each wheel's bound tree at the restored wheel pose (car restore, then wheel surfaces restore)
  s := (runHms s (ReplayVehicleWheelSurfaces.restoreRuntimeClone s.car)).2
  s := { s with firstStep := src.firstStep, stuntsEnabled := src.stuntsEnabled,
                finishTime := src.finishTime,
                race := { src.race with
                  currentTransformCheckpointFreewheelClearEnabled :=
                    cur.race.currentTransformCheckpointFreewheelClearEnabled } }
  return s

/-- The state a finish snapshot was captured from (its `hms` is the live object heap at the
    observer call; the scene-heap part, which a tick does not change, is taken from `live`). -/
def FinishSnapshot.source (snap : FinishSnapshot) (live : SimState) : SimState :=
  { snap.st with heap := { live.heap with hms := snap.hms } }

/-- `restoreExactPreSubstep() && ProbeFinishSubstep(dt, FinishProbeReference)` on the live state:
    restore the pre-substep clones, then (for `dt > 0`) one collision substep of the vehicle
    corpus of duration `dt` (forces, pre-collision dynamics, detection, response, post-collision
    dynamics). Returns whether the race is completed afterwards, and the live state it leaves. -/
def probeFinishSubstep (c : Callees) (snapshot : FinishSnapshot) (dt : B32) (live : SimState) :
    Bool × SimState :=
  let st1 := restoreClone live (snapshot.source live)
  if !(dt.gt f0) then (false, st1)
  else
    let zone := st1.pw.zone
    let corpus := st1.body.corpus
    let probe : WM Unit := do
      let zr ← getZone zone
      let cz := zr.collision.getD 0
      let zb := zr.collisionBuffer
      -- `state.world.InstallSimulationTimeAsCurrent()` (the timer is `st.pw`)
      CollZone.prepareCollisions cz
      CHmsZoneDynamic.computeCorpusForces zone corpus dt
      CHmsCorpus.modifyDyna corpus fun d => d.doPreCollisionDynamic dt
      -- `CHmsCollisionBuffer collisionBuffer;` is a local of the probe: the zone's own buffer is
      -- not touched. The zone buffer slot serves as the local and gets its contents back after.
      let zoneContents ← CollHeap.getBuf zb
      CollHeap.bufClear zb
      CollDetect.detectCollisionsCorpus cz zb corpus
      CollResponse.computeCollisionResponse zb
      CHmsCorpus.modifyDyna corpus fun d => d.doPostCollisionDynamic
      CollHeap.setBuf zb zoneContents
      -- detection left `activeCollisionBuffer` pointing at the probe's local buffer, which is gone
      -- after the probe returns: the zone's active buffer is no existing buffer (`none`)
      CollHeap.modifyZ cz fun x => { x with activeBuffer := none }
    let out := runWorldStep c.hooks probe st1
    (out.race.progress.raceCompleted, out)

/-- The body of `Step` after the pre-tick capture, on a given tick: PrepareStep (unless first step),
    the mobil callback flags, the environment, the simulation time, the respawn loop, the physics
    step (with the collision substep `observer` registered on the zone, if any), `firstStep = false`.
    Stunts are skipped (`ApplyReplayStuntRespawnPenalty`, `UpdateStunts` are no-ops while
    `stuntsEnabled` is false). -/
def stepBody (c : Callees) (s : SimState) (tick : TickInput)
    (observer : Option (Bool → Nat → B32 → WM Unit)) : SimState := Id.run do
  let mut s := s
  -- `if (!state.firstStep) state.vehicle.PrepareStep(tick, state.body);`
  if !s.firstStep then
    s := ReplayVehicleSimulation.prepareStep c tick s
  -- `car.EnableAbsorbContactCallback(1); car.EnablePhysicsUpdates(!suppress);`
  let m := s.body.vehicleMobil
  let (_, s1) := runSM s (do
    CSceneMobil.enableAbsorbContactCallback m true
    CSceneMobil.enablePhysicsUpdates m (!tick.actions.suppressVehicleForceCallbacks))
  s := syncCarMobil s1
  -- `state.world.InstallEnvironment(...)`
  s := (runHms s (s.pw.installEnvironment s.envFields s.envLinearDamping s.envAngularDamping
    (!tick.actions.suppressVehicleForceCallbacks))).2
  -- `state.world.SetSimulationTime(tick)`
  s := { s with pw := s.pw.setSimulationTime tick.periodMs tick.timeMs }
  for _ in [0:tick.actions.respawnAtCheckpointCount.toNat] do
    let (s2, executed) := ReplayVehicleSimulation.respawn c s
    s := s2
    if executed then
      -- `++execution.respawnExecutedCount; race.ApplyReplayStuntRespawnPenalty(tick.timeMs)`
      pure ()
  -- `state.world.Step()`
  s := runWorldStep c.hooks (s.pw.stepObserved observer) s
  -- `execution.finishTickMs = state.vehicle.FinishTimeMs(); state.firstStep = false;`
  return { s with firstStep := false }

/-- The uberbug-model log of `src` on `s`: the finish-time re-step and probes are not part of
    the run, so their observations are dropped (the log is Lean-only). -/
def withUberLogOf (src s : SimState) : SimState :=
  { s with heap := { s.heap with hms := { s.heap.hms with uberLog := src.heap.hms.uberLog } } }

/-- `EstimateFinishTime(tick, FinishProbeReference, preTickRuntime, preTickRace)`: `pre` is the
    state the pre-tick clones were captured from, `final` the state after the tick. As in the C++
    every restore is a clone restore on the live state, so members outside the clones carry over
    from whatever ran last (the replayed tick, then the last probe). -/
def estimateFinishTime (c : Callees) (tick : TickInput) (pre final : SimState) : SimState :=
  -- restore the pre-tick clones, enable the capture, replay the tick with the substep observer
  let a := restoreClone final pre
  let a : SimState :=
    { a with finish := { captureFinishTransition := true, finishTransitionFound := false,
                         finishBeforeSubstep := false, finishElapsedSeconds := dlit "0.0",
                         finishSubstepStartSeconds := dlit "0.0", finishSubstepDurationSeconds := f0,
                         finishSubstepSnapshot := none } }
  let r2 := stepBody c a tick (some finishObserver)
  -- `SetCollisionSubstepObserver(nullptr); captureFinishTransition = false;`
  let f := { r2.finish with captureFinishTransition := false }
  let snapshot? : Option FinishSnapshot := f.finishSubstepSnapshot.bind (·.get? FinishSnapshot)
  -- restore the final clones
  let b := restoreClone { r2 with finish := f } final
  match snapshot? with
  | some snapshot =>
    if f.finishTransitionFound then
      let substep : FinishSubstep :=
        { tickTimeMs := tick.timeMs, tickPeriodMs := tick.periodMs,
          substepStartSeconds := f.finishSubstepStartSeconds,
          substepDurationSeconds := f.finishSubstepDurationSeconds }
      let (estimate, live) := refineReplayFinishTimeS substep (probeFinishSubstep c snapshot) b
      withUberLogOf final { restoreClone live final with finishTime := estimate }
    else withUberLogOf final b
  | none => withUberLogOf final b

/-- `ReplaySimulationRuntime::Step(tick)`, Reference path. -/
def step (c : Callees) (s : SimState) (tick : TickInput) : SimState :=
  -- `state.race.ClearAcceptedCheckpointEvents();`
  -- (Lean-only) the uberbug-model log holds the observations of this tick only
  let s : SimState := { s with heap := { s.heap with hms := { s.heap.hms with uberLog := #[] } } }
  let s0 : SimState := { s with race := CTrackManiaRace.clearAcceptedCheckpointEvents s.race }
  -- `finishPreCaptured = !captureFinishTransition && !race.Progress().raceCompleted && Capture...`
  let finishPreCaptured := !s0.finish.captureFinishTransition && !s0.race.progress.raceCompleted
  let s1 := stepBody c s0 tick none
  if finishPreCaptured && !s0.race.progress.raceCompleted && s1.race.progress.raceCompleted then
    estimateFinishTime c tick s0 s1
  else s1

end Runtime
end Engine
end Forever
