/-
  Port of ForeverValidator `simulation/runtime/replay_vehicle_simulation.cpp`:
  `ReplayVehicleSimulation` (the car, its tuning, the vehicle struct, the wheel surfaces and the
  race binding).

  State: `s.car`, `s.tuning`, `s.vstruct`, `s.materials`, `s.wheelSurfaces`, `s.race` of the
  `SimState`; the car's physics item is `s.body`. Functions take the `SimState` and return it.
  `car_.X()` calls of the car module are `Car.lean` functions on `s.car` (with `c.car` and
  `carEnvOf s`); `CSceneMobil` methods on the car are `SM` actions on `heap.mobils[body.vehicleMobil]`
  (`runSM`), and `s.car.mobil` is re-synchronised with the heap record afterwards.

  Boundaries (Start installation steps that live in other C++ files, inputs of `VehicleStartInput`):
  `InstallReplayVehicleInitialParameters`, `ReplayVehicleTuningInstallation::Install`,
  `InstallReplayVehicleWheels`, `ReplayVehicleMaterials::Install`, `ReplayVehicleTurboSound::Install`.
  `CSceneVehicleTunings` / `SetActiveTuning` / `TuningsSet`: the container holds exactly the
  tuning `s.tuning`; `car.vehicle.tuningContainer := some 0` marks it set.
  `CSceneVehicleStruct` binding: `car.vehicleStruct := some 0`.
  `CSceneVehicleCar::OnEnterScene`'s dyna angular speed limit (returned by `Car.onEnterScene`) is
  applied to the body dyna here.
  `RuntimeClone` functions are value copies (`SimState`), except the tree-location effect of
  `ReplayVehicleWheelSurfaces::RestoreRuntimeClone`, see ReplayVehicleWheelSurfaces.lean.
-/
import Core.Engine.Runtime.ReplayVehicleWheelSurfaces
import Core.Engine.Runtime.TrackManiaRace
import Core.Engine.Runtime.Control
import Core.Engine.Runtime.Callees
import Core.Engine.Vehicle.SceneMobil

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayVehiclePreparationResult`. -/
inductive ReplayVehiclePreparationResult
  | ready
  | collisionModelConstructionFailed
  | collisionTreeUnavailable
  deriving DecidableEq, Repr, Inhabited

/-- The pieces of a `VehicleSimulationDefinition` and the installation steps of other C++ files
    that `ReplayVehicleSimulation::Start` uses. The function fields are those steps, applied to the
    state they act on; they are inputs. -/
structure VehicleStartInput where
  /-- `InstallReplayVehicleInitialParameters(vehicleDefinition.initialParameters, car_)`. -/
  installInitialParameters : CarState → CarState
  /-- `tuningInstallation_.Install(vehicleDefinition.tuning, tuning_, vehicleStruct_)`. -/
  installTuning : CarTuning → SceneVehicleStruct → CarTuning × SceneVehicleStruct
  /-- `InstallReplayVehicleWheels(vehicleDefinition.wheels, car_, vehicleStruct_)`. -/
  installWheels : CarState → SceneVehicleStruct → CarState × SceneVehicleStruct
  /-- `materials_.Install(car_, vehicleDefinition.materials)`. -/
  installMaterials : CarState → SceneVehicleMaterialContainer →
    CarState × SceneVehicleMaterialContainer
  /-- `turboSound_.Install(car_)`. -/
  installTurboSound : CarState → CarState
  /-- `vehicleDefinition.wheels` (read by `BindCollisionShapes`). -/
  wheels : VehicleWheelSetDefinition
  /-- `vehicleDefinition.collisionModel`. -/
  collisionModel : VehicleCollisionModelDefinition

namespace ReplayVehicleSimulation

/-- `ReplayVehicleSimulation(race)`: `tuning_.ResetToDefaults()`,
    `vehicleStruct_.ResetSimulationState()`, `car_.BindWheelSurfaceObserver(wheelSurfaces_)`
    (observer id 0), `race_.BindVehicle(&car_)` (always bound). -/
def construct (s : SimState) : SimState :=
  { s with tuning := CarTuning.resetToDefaults,
           vstruct := s.vstruct.resetSimulationState,
           car := bindWheelSurfaceObserver s.car 0 }

/-- `~ReplayVehicleSimulation()`: `car_.DetachPhysicsItem()`, `race_.BindVehicle(nullptr)`,
    `wheelSurfaces_.Reset(&car_)`, `car_.ClearWheelSurfaceObserver()`. -/
def destruct (s : SimState) : SimState :=
  let (_, s1) := runSM s (CSceneMobil.detachPhysicsItem s.body.vehicleMobil)
  let s2 := syncCarMobil s1
  let (ws, car?) := ReplayVehicleWheelSurfaces.reset (some s2.car)
  { s2 with wheelSurfaces := ws, car := clearWheelSurfaceObserver (car?.getD s2.car) }

/-- `InstallActiveTuning()`: `tuningContainer_.SetActiveTuning(tuning_)`, `car_.TuningsSet(&container)`. -/
def installActiveTuning (s : SimState) : SimState :=
  { s with car := { s.car with vehicle := { s.car.vehicle with tuningContainer := some 0 } } }

/-- `ApplyControls(controls)`: `car_.ApplyControlInput({a, b, steering})`. -/
def applyControls (s : SimState) (controls : VehicleControlState) : SimState :=
  { s with car := applyControlInput s.car (controlInputOfControls controls) }

/-- `ApplyWheelMaterialFromTuning()`. -/
def applyWheelMaterialFromTuning (s : SimState) : SimState :=
  -- `car_.Tunings() != nullptr ? car_.Tunings()->ActiveTuning() : nullptr`
  if s.car.vehicle.tuningContainer.isNone ||
      s.tuning.contactResponse.singleMaterial.toNat ≥ SurfaceMaterialId.count then
    s
  else
    match libraryDefault s.tuning.contactResponse.singleMaterial.toNat with
    | none => s
    | some material =>
      (runHms s (do
        for index in [0:s.car.wheels.size] do
          match (s.car.wheels[index]!).surfaceHandler.tree with
          | none => pure ()
          | some t =>
            match ((← get).trees[t]!).surface with
            | none => pure ()
            | some surface =>
              if surface.materials.size != 1 then continue
              let (_, surface') := surface.setMaterialAt 0 (some material)
              modify fun w => { w with trees := w.trees.modify t fun tr => { tr with surface := some surface' } })).2

/-- `BuildDynaParameters()`: none without wheels. -/
def buildDynaParameters (s : SimState) : Option ReplayDynaParameters := Id.run do
  let wheelCount := s.car.wheels.size
  if wheelCount == 0 then return none
  let wheel0 := s.car.wheels[0]!
  let mut minimum := wheel0.surfaceHandler.restIso.translation
  let mut maximum := minimum
  let mut bottomYSum := minimum.y - wheel0.rollingRadius
  for index in [1:wheelCount] do
    let wheel := s.car.wheels[index]!
    let point := wheel.surfaceHandler.restIso.translation
    if point.x.lt minimum.x then minimum := { minimum with x := point.x }
    if point.y.lt minimum.y then minimum := { minimum with y := point.y }
    if point.z.lt minimum.z then minimum := { minimum with z := point.z }
    if maximum.x.lt point.x then maximum := { maximum with x := point.x }
    if maximum.y.lt point.y then maximum := { maximum with y := point.y }
    if maximum.z.lt point.z then maximum := { maximum with z := point.z }
    bottomYSum := bottomYSum + (point.y - wheel.rollingRadius)
  let wheelBounds := BoxAligned.setMinMax minimum maximum
  let t := s.tuning
  let mass := t.bodyAirResponse.solidPhysicalMass
  let maxStepDistance := t.bodyAirResponse.solidPhysicalResponseCoefB
  let forceScale := t.bodyAirResponse.groundedSolidFeedback1
  let com0 := wheelBounds.center
  let com1 := { com0 with y := (f1 / fromU32 wheelCount.toUInt32) * bottomYSum +
                                 t.bodyAirResponse.solidCenterYOffset }
  let com2 := { com1 with z := wheelBounds.center.z +
                                 t.bodyAirResponse.solidCenterZHalfExtentScale * wheelBounds.halfExtents.z }
  let width := t.bodyAirResponse.solidInertiaBoxSize.x * flit "2.0"
  let height := t.bodyAirResponse.solidInertiaBoxSize.y * flit "2.0"
  let length := flit "2.0" * t.bodyAirResponse.solidInertiaBoxSize.z
  let inertiaScale := (f1 / t.bodyAirResponse.solidInertiaMass) * flit "12.0"
  return some
    { mass := mass
      linearDampingScale := f0
      angularDampingScale := f0
      maxStepDistance := maxStepDistance
      forceScale := forceScale
      localCenterOfMass := com2
      inverseBodyInertia := Mat3.setDiagonal
        (inertiaScale / (height * height + length * length))
        (inertiaScale / (length * length + width * width))
        (inertiaScale / (width * width + height * height)) }

/-- `FinishTimeMs()`: the last prepared event time once the race is completed. -/
def finishTimeMs (s : SimState) : Option UInt32 :=
  if s.race.progress.raceCompleted then some s.race.progress.lastPrepareTimeMs else none

/-- `car_.VehicleReset()` with its solid feedback write (`ResetSolidFeedback`). -/
def carVehicleReset (c : Callees) (s : SimState) : SimState :=
  let (car, solidWrite) := vehicleReset c.car (carEnvOf s) s.car
  let s1 := { s with car := car }
  match solidWrite with
  | none => s1
  | some (feedback, friction) =>
    (runHms s1 (modify fun w => { w with solids := w.solids.modify s.body.solid fun p =>
      { p with vehicleContactFeedbackScale := feedback, linearFluidFriction := friction } })).2

/-- The `establishRaceSpawn` step shared by `ApplyTransitionActions` and `Start`:
    `initialSpawn = body.CaptureCurrentFrame().Location(); car_.EstablishRaceSpawnFrame(initialSpawn);
    race_.SetInitialSpawnLocation(initialSpawn)`. -/
def establishRaceSpawn (s : SimState) : SimState :=
  let (frame, s1) := runHms s (ReplayVehicleBody.captureCurrentFrame s.body)
  let initialSpawn := frame.location
  { s1 with car := establishRaceSpawnFrame s1.car initialSpawn,
            race := CTrackManiaRace.setInitialSpawnLocation s1.race initialSpawn }

/-- The `resetAtRaceStart` step shared by `ApplyTransitionActions` and `Start`. -/
def resetAtRaceStart (c : Callees) (tick : TickInput) (s : SimState) : SimState :=
  let s1 := { s with car := setTurboRouletteTickOrigin s.car tick.timeMs.toUInt64 }
  let s2 := { s1 with car := vehicleBlockSpeedSet s1.car 0 }
  let s3 := carVehicleReset c s2
  (runHms s3 (do
    for index in [0:s3.car.wheels.size] do
      ReplayVehicleWheelSurfaces.updateLocalIsoFromWheel s3.wheelSurfaces s3.car index)).2

/-- `ApplyTransitionActions(tick, body)`. -/
def applyTransitionActions (c : Callees) (tick : TickInput) (s : SimState) : SimState := Id.run do
  let mut s := applyControls s tick.controls
  if tick.actions.establishRaceSpawn then
    s := establishRaceSpawn s
  if tick.actions.enableRaceSimulation then
    s := { s with car := beginRaceSimulation s.car }
  if tick.actions.resetAtRaceStart then
    s := resetAtRaceStart c tick s
  return s

/-- `PrepareStep(tick, body)`:
    `ApplyTransitionActions`, then `body.InstallPhysicalParameters(body.CaptureDynaParameters())`. -/
def prepareStep (c : Callees) (tick : TickInput) (s : SimState) : SimState :=
  let s1 := applyTransitionActions c tick s
  (runHms s1 (do
    let parameters ← ReplayVehicleBody.captureDynaParameters s1.body
    ReplayVehicleBody.installPhysicalParameters s1.body parameters)).2

/-- `Respawn(body)`: false (state unchanged) without a respawn location. -/
def respawn (c : Callees) (s : SimState) : SimState × Bool := Id.run do
  if !(CTrackManiaRace.hasRespawnLocation s.race) then return (s, false)
  let controls := controlInput s.car
  let mut s := carVehicleReset c s
  -- `dyna.CurrentState().Reset(); WriteState().Reset(); TemporaryState().Reset();
  --  dyna.ClearCollisionReplacements();`
  s := (runHms s (ReplayVehicleBody.modifyDyna s.body fun d =>
    HmsDyna.clearCollisionReplacements
      { d with currentState := d.currentState.reset, writeState := d.writeState.reset,
               tempState := d.tempState.reset })).2
  s := { s with car := vehicleBlockSpeed2Set s.car 0 }
  match buildDynaParameters s with
  | some parameters =>
    s := (runHms s (ReplayVehicleBody.installDynaParameters s.body parameters)).2
  | none => pure ()
  s := (runHms s (ReplayVehicleBody.modifyDyna s.body fun d =>
    d.setLocation (CTrackManiaRace.respawnLocation s.race))).2
  s := { s with car := applyControlInput s.car controls }
  return (s, true)

/-- `Start(definition, tick, body, staticSceneReady)`. The result is the new state and the
    preparation result (the state is whatever the steps up to the failure produced). -/
def start (c : Callees) (input : VehicleStartInput) (tick : TickInput) (s : SimState)
    (staticSceneReady : Bool) : SimState × ReplayVehiclePreparationResult := Id.run do
  let mut s := s
  s := { s with car := input.installInitialParameters s.car }
  s := applyControls s tick.controls
  if tick.actions.establishRaceSpawn then
    s := establishRaceSpawn s
  if tick.actions.enableRaceSimulation then
    s := { s with car := beginRaceSimulation s.car }
  let (tuning, vstruct) := input.installTuning s.tuning s.vstruct
  s := { s with tuning := tuning, vstruct := vstruct }
  let (car1, vstruct1) := input.installWheels s.car s.vstruct
  s := { s with car := car1, vstruct := vstruct1 }
  s := installActiveTuning s
  for index in [0:s.car.wheels.size] do
    let ((ws, car), s1) := runHms s (ReplayVehicleWheelSurfaces.beginWheelFromReplayState
      s.wheelSurfaces s.car index)
    s := { s1 with wheelSurfaces := ws, car := car }
    let w := s.car.wheels[index]!
    let w' : SimulationWheel := { w with realTimeState := { w.realTimeState with peerCorpusId := {} } }
    s := { s with car := s.car.setWheel index w' }
  if tick.actions.resetAtRaceStart then
    s := resetAtRaceStart c tick s
  if staticSceneReady then
    let ((ok, model), s1) := runHms s (ReplayVehicleCollisionModel.build input.collisionModel)
    s := s1
    if !ok then return (s, .collisionModelConstructionFailed)
    let ((tree?, _), s2) := runHms s model.releaseTree
    s := s2
    let some tree := tree? | return (s, .collisionTreeUnavailable)
    -- `body.Solid().SetTree(collisionTree.release(), 0)`
    s := (runHms s (solidSetTree s.body.solid tree (ReplayVehicleCollisionModel.isVisible tree) 0)).2
    s := { s with body := { s.body with collisionTree := some tree } }
    let (car2, s3) := runHms s (ReplayVehicleWheelSurfaces.bindCollisionShapes
      s.wheelSurfaces model input.wheels s.car)
    s := { s3 with car := car2 }
  -- `car_.AttachPhysicsItem(body.Item())`
  let (_, s4) := runSM s (CSceneMobil.attachPhysicsItem s.body.vehicleMobil s.body.item)
  s := syncCarMobil s4
  -- `car_.BindVehicleStruct(vehicleStruct_)`
  s := { s with car := { s.car with vehicleStruct := some 0 } }
  let (car3, materials) := input.installMaterials s.car s.materials
  s := { s with car := car3, materials := materials }
  s := { s with car := input.installTurboSound s.car }
  -- `car_.OnEnterScene()`
  let env := carEnvOf s
  let (car4, _) := onEnterScene c.car env s.car
  s := { s with car := car4 }
  if env.hasFirstDyna then
    -- `dyna->SetAngularSpeedLimit(maximum > ScalarEpsilon ? maximum : nullopt)`
    let maximum := s.tuning.contactResponse.pointImpulseAngularSpeedMax
    s := (runHms s (ReplayVehicleBody.modifyDyna s.body fun d =>
      { d with maxAngularSpeed := if maximum.gt VehicleWheels.scalarEpsilon then some maximum else none })).2
  s := applyWheelMaterialFromTuning s
  s := (runHms s (do
    let parameters ← ReplayVehicleBody.captureDynaParameters s.body
    ReplayVehicleBody.installPhysicalParameters s.body parameters)).2
  return (s, .ready)

end ReplayVehicleSimulation

end Runtime
end Engine
end Forever
