/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car.cpp`: vehicle lifecycle, runtime
  clone, state interpolation (`SVehicleCarState`, `SSimulationWheel::SState`), reset invariants,
  and the point-impulse helpers.

  Every C++ member function becomes a function from the car state (and explicit callees and
  environment inputs) to the new car state, or to the result and the new state. Operation order
  is kept token for token.

  Callees of other modules (the base class `CSceneVehicle`, `ComputeForces`, the wheel reset, the
  force accumulators, the sound and the observer) are taken from `CarCallees` (Handling.lean)
  and `CarEnv`. `s_TurboRoulettePeriodMs` is `CarConstants.turboRoulettePeriodMs`. `WheelAt` is
  `wheelAt` (Handling.lean). `BindTurboSound` leaves the car unchanged: the sound output is not
  modelled (CarTypes).
-/
import Core.Engine.Vehicle.Handling

namespace Forever
namespace Engine

open CarDyn

/-! ### SSimulationWheel and its real-time state -/

/-- `SSimulationWheel::SRealTimeState::ResetSimulationState()`: every member takes its default
    (identity matrices), the same as `RealTimeState.wheelDefault`. -/
def realTimeStateResetSimulation (_s : RealTimeState) : RealTimeState := RealTimeState.wheelDefault

/-- `SSimulationWheel::ResetSimulationState()`. -/
def simulationWheelResetSimulation (_w : SimulationWheel) : SimulationWheel :=
  { realTimeState := RealTimeState.wheelDefault }

/-- `SSimulationWheel::ClearContactCarryStamp()`. -/
def clearContactCarryStamp (w : SimulationWheel) : SimulationWheel :=
  { w with realTimeState := { w.realTimeState with contactMaterial := SurfaceMaterialId.concrete } }

/-- `CSceneVehicleCar::SEngine::SEngine()`: the member initializers. -/
def engineConstruct : EngineState := {}

/-- `CSceneVehicleCar::SDynaPart::SDynaPart()`: spring stiffness 120, damping 3, cleared state. -/
def dynaPartConstruct : DynaPart := {}

/-- `CSceneVehicleCar::SSimulationWheel::SSimulationWheel()` and the wheel destructor. -/
def simulationWheelConstruct : SimulationWheel := simulationWheelResetSimulation {}

/-- `CSceneVehicleCar::SDynaPart::Reset()`. -/
def dynaPartReset (p : DynaPart) : DynaPart := { p with spring := p.spring.clearVals }

/-- `CSceneVehicleCar::SEngine::Reset()`. -/
def engineReset (e : EngineState) : EngineState :=
  { e with useLowSpeedGateB := false, engineInputMemory := f0, gearIndex := 1, targetTransmissionInput := f0, lowSpeedFeedbackForce := f0, shiftCooldown := f0, slipRpmScale := f1 }

/-- `SSimulationWheel::SState::Reset()`. The material identity survives the reset by design. -/
def wheelStateReset (s : WheelState) : WheelState :=
  { s with damperAbsorb := f0, wheelSpinAngle := f0, currentVisualSteerAngle := f0, contactPresent := false, slipping := false, worldSurfacePoint := Vec3.zero, localSurfacePoint := Vec3.zero, visualRotation := Mat3.setIdentity, rejectedNormalContact := false, rejectedNormalContactPoint := Vec3.zero }

/-- `OrderWindowedValues(first, second, period)`: wraps the lower of the two values by one period
    when that is the nearer representative. Returns the pair in the order of the arguments. -/
def orderWindowedValues (first second period : B32) : B32 × B32 :=
  let secondIsLower := second.lt first
  let lower := if secondIsLower then second else first
  let upper := if secondIsLower then first else second
  let wrappedLower := lower + period
  let newLower := if (wrappedLower - upper).le (upper - lower) then wrappedLower else lower
  if secondIsLower then (first, newLower) else (newLower, second)

/-- `SSimulationWheel::SState::SetBlend(from, to, blend)`: `*this` is first overwritten with
    `from` and then the blended members are set. -/
def wheelStateSetBlend (src dst : WheelState) (blend : B32) : WheelState :=
  let fromBlend := f1 - blend
  let lerp := fun (a b : B32) => (a * fromBlend) + (b * blend)
  let damper := lerp src.damperAbsorb dst.damperAbsorb
  let (fromSpin, toSpin) := orderWindowedValues src.wheelSpinAngle dst.wheelSpinAngle
    SceneVehicleMath.wheelSpinAnglePeriod
  { src with damperAbsorb := damper, wheelSpinAngle := lerp fromSpin toSpin, currentVisualSteerAngle := lerp src.currentVisualSteerAngle dst.currentVisualSteerAngle, contactPresent := src.contactPresent && dst.contactPresent, slipping := src.slipping && dst.slipping }

/-! ### SVehicleCarState -/

/-- `SVehicleCarState::Reset()`. -/
def vehicleCarStateReset (cb : CarCallees) (s : VehicleCarState) : VehicleCarState :=
  { base := cb.vehicleStateReset s.base, engineInputMemory := f0, bodyContactVerticalAngle := f0, airControlRefreshMemory := false, bodyContactHorizontalAngle := f0, engineControlState := .steady, shiftDirection := .up, hasWheelContact := false, hasBodyContact := false, bodyContactZPositive := false, noGroundFrictionGuard := false }

/-- `SVehicleCarState::Set(rhs)`: `self` is the first argument. -/
def vehicleCarStateSet (cb : CarCallees) (self rhs : VehicleCarState) : VehicleCarState :=
  { base := cb.vehicleStateSet self.base rhs.base, engineInputMemory := rhs.engineInputMemory, airControlRefreshMemory := rhs.airControlRefreshMemory, engineControlState := rhs.engineControlState, shiftDirection := rhs.shiftDirection, hasWheelContact := rhs.hasWheelContact, hasBodyContact := rhs.hasBodyContact, bodyContactVerticalAngle := rhs.bodyContactVerticalAngle, bodyContactZPositive := rhs.bodyContactZPositive, bodyContactHorizontalAngle := rhs.bodyContactHorizontalAngle, noGroundFrictionGuard := rhs.noGroundFrictionGuard }

/-- `SVehicleCarState::SetBlend(from, to, blend)`: `self` is the first argument. -/
def vehicleCarStateSetBlend (cb : CarCallees) (self src dst : VehicleCarState) (blend : B32) :
    VehicleCarState :=
  { base := cb.vehicleStateSetBlend self.base src.base dst.base blend, engineInputMemory := src.engineInputMemory * (f1 - blend) + dst.engineInputMemory * blend, airControlRefreshMemory := dst.airControlRefreshMemory, engineControlState := dst.engineControlState, shiftDirection := dst.shiftDirection, hasWheelContact := dst.hasWheelContact, hasBodyContact := dst.hasBodyContact, bodyContactVerticalAngle := dst.bodyContactVerticalAngle, bodyContactZPositive := dst.bodyContactZPositive, bodyContactHorizontalAngle := dst.bodyContactHorizontalAngle, noGroundFrictionGuard := dst.noGroundFrictionGuard }

/-- `VehicleStateAsyncGet()`: the base part of the current asynchronous state. -/
def vehicleStateAsyncGet (car : CarState) : VehicleState := car.frameHistory.asyncCurrent.base

/-- `VehicleStatePrevAsyncGet()`: the base part of the previous asynchronous state. -/
def vehicleStatePrevAsyncGet (car : CarState) : VehicleState := car.frameHistory.asyncPrevious.base

/-! ### Asynchronous state -/

/-- `CSceneVehicleCar::ComputeAsyncState()`. -/
def computeAsyncState (cb : CarCallees) (car : CarState) : CarState := Id.run do
  let mut c := car
  let fh := c.frameHistory
  c := { c with frameHistory := { fh with asyncPrevious := vehicleCarStateSet cb fh.asyncPrevious fh.asyncCurrent } }
  c := { c with wheels := c.wheels.map (fun w => { w with previousAsyncState := w.asyncState }) }
  let (blend, c1) := cb.vehicleStateComputeBlendVal c
  c := c1
  let fh2 := c.frameHistory
  let newAsync :=
    if blend.le f0 then vehicleCarStateSet cb fh2.asyncCurrent fh2.physicsPrevious
    else if blend.ge f1 then vehicleCarStateSet cb fh2.asyncCurrent fh2.physicsCurrent
    else vehicleCarStateSetBlend cb fh2.asyncCurrent fh2.physicsPrevious fh2.physicsCurrent blend
  c := { c with frameHistory := { fh2 with asyncCurrent := newAsync } }
  for i in [0:c.wheels.size] do
    let w := c.wheels[i]!
    let previousAsyncSpin := w.asyncState.wheelSpinAngle
    let asyncState := wheelStateSetBlend w.previousPhysicsState w.currentPhysicsState blend
    let mut w' := { w with asyncState := asyncState }
    if c.vehicle.networked && c.vehicle.asyncPeriodSeconds.gt f0 && w'.rollingRadius != f0 then
      let advancedSpin := previousAsyncSpin +
        (c.frameHistory.asyncCurrent.base.forwardSpeed / w'.rollingRadius) * c.vehicle.asyncPeriodSeconds
      let mut wrappedSpin := ciFmod advancedSpin SceneVehicleMath.wheelSpinAnglePeriod
      if wrappedSpin.lt f0 then
        wrappedSpin := wrappedSpin + SceneVehicleMath.wheelSpinAnglePeriod
      w' := { w' with asyncState := { w'.asyncState with wheelSpinAngle := wrappedSpin } }
    let local0 := w'.surfaceHandler.currentIso.translation
    let local1 := { local0 with y := local0.y - w'.rollingRadius }
    let world := Vec3.setMultIso4 local1 c.frameHistory.asyncCurrent.base.corpusIso
    let rot := Mat3.rotateY w'.surfaceHandler.currentIso.rotation w'.asyncState.currentVisualSteerAngle
    w' := { w' with asyncState := { w'.asyncState with localSurfacePoint := local1, worldSurfacePoint := world, visualRotation := rot } }
    c := c.setWheel i w'
  return c

/-- `CSceneVehicleCar::VehicleUpdateAsync()`. -/
def vehicleUpdateAsync (cb : CarCallees) (car : CarState) : CarState :=
  let c := if car.vehicle.updateAsync then computeAsyncState cb car else car
  cb.baseVehicleUpdateAsync c

/-! ### Blocking, free-wheeling, condition and control input -/

/-- `VehicleBlockSpeedSet(isBlocked)`. -/
def vehicleBlockSpeedSet (car : CarState) (isBlocked : Int) : CarState :=
  { car with integration := { car.integration with speedBlocked := isBlocked != 0 } }

/-- `VehicleBlockSpeed2Set(isBlocked)`. -/
def vehicleBlockSpeed2Set (car : CarState) (isBlocked : Int) : CarState :=
  { car with integration := { car.integration with speedBlockedSecondary := isBlocked != 0 } }

/-- `VehicleFreeWheelingSet(isFreeWheeling)`. -/
def vehicleFreeWheelingSet (car : CarState) (isFreeWheeling : Int) : CarState :=
  { car with controls := { car.controls with forcedLowSpeedFriction := isFreeWheeling != 0 } }

/-- `ConditionState()`. The turbo boost factor of a roulette turbo comes from the callee. -/
def conditionState (cb : CarCallees) (car : CarState) : ConditionState := Id.run do
  let mut r : ConditionState := {}
  r := { r with localSpeed := car.frameHistory.physicsCurrent.base.localLinearSpeed, freeWheeling := car.controls.forcedLowSpeedFriction, lateralContact := car.contacts.lateralSlowDownContactActive, gear := if car.engine.useLowSpeedGateB then -1 else car.engine.gearIndex, rpm := car.engine.engineInputMemory, turningRate := car.radiusSteering.steerAngle, turboType := (match car.turbo.type with | .inactive => 0 | .direct => 1 | .roulette => 2), turboBoostFactor := if car.turbo.type == .roulette then cb.rouletteCurrentBoostFactor car else car.turbo.impulseScale }
  let count := min car.wheels.size 4
  for i in [0:count] do
    let w := car.wheels[i]!.realTimeState
    let sliding := w.contactPresent && w.slipping
    r := { r with wheelGroundContact := r.wheelGroundContact.set! i w.contactPresent, wheelSliding := r.wheelSliding.set! i sliding, wheelSurface := r.wheelSurface.set! i (if w.contactPresent then w.contactMaterial.toUInt16 else 0xffff), sliding := r.sliding || sliding }
  return r

/-- `BeginRaceSimulation()`. -/
def beginRaceSimulation (car : CarState) : CarState :=
  { car with integration := { updateWheelVisuals := true, integrateWheels := true, integrateEngine := true, zeroHorizontalSpeed := false, speedBlocked := false, speedBlockedSecondary := false } }

/-- `ControlInput()`. -/
def controlInput (car : CarState) : ControlInput :=
  { lowSpeedGateA := car.controls.lowSpeedGateA, lowSpeedGateB := car.controls.lowSpeedGateB, steering := car.controls.steeringControl }

/-- `ApplyControlInput(input)`: the controls and the current physics frame. -/
def applyControlInput (car : CarState) (input : ControlInput) : CarState :=
  let fh := car.frameHistory
  let pc := fh.physicsCurrent
  { car with controls := { car.controls with lowSpeedGateA := input.lowSpeedGateA, lowSpeedGateB := input.lowSpeedGateB, steeringControl := input.steering }, frameHistory := { fh with physicsCurrent := { pc with base := { pc.base with lowSpeedGateA := input.lowSpeedGateA, lowSpeedGateB := input.lowSpeedGateB, steeringControl := input.steering } } } }

/-- `ConfigureSimulationLimits(maximumLinearSpeed, reverseTransitionSpeed)`. -/
def configureSimulationLimits (car : CarState) (maximumLinearSpeed reverseTransitionSpeed : B32) :
    CarState :=
  { car with linearSpeedCap := maximumLinearSpeed, reverseGearSpeedThreshold := reverseTransitionSpeed }

/-- `EstablishRaceSpawnFrame(spawnFrame)`. -/
def establishRaceSpawnFrame (car : CarState) (spawnFrame : Iso4) : CarState :=
  { car with gearedDrive := { car.gearedDrive with frameIso := spawnFrame }, slipMemory := { car.slipMemory with active := false, lastTick := UInt32.ofNat 4294967295, startTick := UInt32.ofNat 4294967295 } }

/-- `ActiveTuningOrNull()`: the active tuning of the tuning container, or `none`. -/
def activeTuningOrNull (env : CarEnv) : Option CarTuning := env.activeTuning

/-! ### Scene entry -/

/-- `OnEnterScene()`. The angular speed limit that the C++ sets on the dyna (`none` = no limit,
    `some v` = limit `v`) is returned with the car; the dyna itself is outside the car. -/
def onEnterScene (cb : CarCallees) (env : CarEnv) (car : CarState) : CarState × Option B32 :=
  let c := cb.updateParamsFromTuning (cb.baseOnEnterScene car)
  if !env.hasFirstDyna then (c, none)
  else match activeTuningOrNull env with
    | none => (c, none)
    | some t =>
      let maximum := t.contactResponse.pointImpulseAngularSpeedMax
      (c, if maximum.gt scalarEpsilon then some maximum else none)

/-! ### Resets -/

/-- `ResetPlayerControls()`. -/
def resetPlayerControls (car : CarState) : CarState :=
  { car with controls := { car.controls with lowSpeedGateA := f0, lowSpeedGateB := f0, steeringControl := f0, currentSteering := f0, specialContactResponseGate := f0, forcedLowSpeedFriction := false }, contacts := { car.contacts with specialContactImpulseCooldownUntil := 0 } }

/-- `ResetFrameHistory()`. -/
def resetFrameHistory (cb : CarCallees) (car : CarState) : CarState :=
  let fh := car.frameHistory
  let noneValue := cb.vehicleEventValue .none
  let splashValue := cb.vehicleEventValue .waterSplash
  let pc0 := vehicleCarStateReset cb fh.physicsCurrent
  let pp0 := vehicleCarStateReset cb fh.physicsPrevious
  let pc := { pc0 with base := { pc0.base with vehicleEvent0Value := noneValue, waterSplashEventCounter := splashValue } }
  let pp := { pp0 with base := { pp0.base with vehicleEvent0Value := noneValue, waterSplashEventCounter := splashValue } }
  { car with frameHistory := { fh with asyncCurrent := vehicleCarStateReset cb fh.asyncCurrent, asyncPrevious := vehicleCarStateReset cb fh.asyncPrevious, physicsPrevious := pp, physicsCurrent := pc } }

/-- `ResetAirControl()`. -/
def resetAirControl (car : CarState) : CarState :=
  { car with airControl := { refreshMemory := false, memoryTick := 0, memoryAngular := Vec3.zero } }

/-- `ResetTurbo()`. -/
def resetTurbo (car : CarState) : CarState :=
  { car with turbo := { car.turbo with progressRatio := f0, type := .inactive, impulseScale := f0 } }

/-- `ResetRadiusSteering()`. -/
def resetRadiusSteering (car : CarState) : CarState :=
  { car with radiusSteering := { steerAngle := f0, phase := .idle, previousSteerSign := f0 } }

/-- `ResetGearedDrive()`. -/
def resetGearedDrive (car : CarState) : CarState :=
  let max32 := UInt32.ofNat 4294967295
  { car with slipMemory := { car.slipMemory with active := false, lastTick := max32, startTick := max32 }, gearedDrive := { car.gearedDrive with wheelSpeedOverrideActive := false, burnoutStartTick := max32, burnoutExitStartTick := max32, frameIso := Iso4.setIdentity, burnoutContactNormal := Vec3.zero, localSpeed := Vec3.zero, burnoutPhase := .inactive, engineState := .steady, inputWindowExceeded := false, wheelDriveSpeedInhibited := false } }

/-- `ResetImpacts()`. -/
def resetImpacts (car : CarState) : CarState :=
  { car with controls := { car.controls with noGroundFrictionGuard := false }, contacts := { car.contacts with bodyContactPresent := false, lateralSlowDownContactActive := false, lateralSlowDownLastTick := UInt32.ofNat 4294967295, frontWheelImpactState := .none, rearWheelImpactState := .none, bodyImpactState := .none, lastWheelContactMaterial := SurfaceMaterialId.concrete, lastBodyContactMaterial := SurfaceMaterialId.concrete, peakRearWheelImpactState := .none, peakFrontWheelImpactState := .none, peakBodyImpactState := .none, frontWheelImpactBucket := f0, peakWheelImpactMaterial := SurfaceMaterialId.concrete, rearWheelImpactBucket := f0, peakBodyImpactMaterial := SurfaceMaterialId.concrete, bodyImpactBucket := f0 }, lastComputeForcesTick := 0 }

/-- `ResetForceAccumulators()`. -/
def resetForceAccumulators (car : CarState) : CarState :=
  { car with forceAccumulators := { force := Vec3.zero, impulse := Vec3.zero }, contacts := { car.contacts with bodyContactPointSum := Vec3.zero, bodyContactNormalSum := Vec3.zero, bodyContactCount := 0, wheelContactCount := 0 }, feedback := { car.feedback with surfaceAccumulator := f0 } }

/-- `ResetDynaParts()`. -/
def resetDynaParts (car : CarState) : CarState :=
  { car with dynaParts := car.dynaParts.map dynaPartReset }

/-- `ResetSolidFeedback()`. The solid is outside the car: the returned pair is the
    `(vehicleContactFeedbackScale, linearFluidFriction)` written to the solid when it exists and
    the tuning is active. -/
def resetSolidFeedback (env : CarEnv) : Option (B32 × B32) :=
  if !env.hasSolid then none
  else match activeTuningOrNull env with
    | none => none
    | some t => some (t.bodyAirResponse.groundedSolidFeedback1, f0)

/-- `VehicleReset()`: returns the car and the solid write of `ResetSolidFeedback`. -/
def vehicleReset (cb : CarCallees) (env : CarEnv) (car : CarState) : CarState × Option (B32 × B32) :=
  let c0 := resetPlayerControls car
  let c1 := cb.baseVehicleReset c0
  let c2 := resetFrameHistory cb c1
  let c3 := resetAirControl (resetTurbo c2)
  let c4 := resetRadiusSteering c3
  let c5 := { c4 with slipMemory := { c4.slipMemory with steeringMemoryTick := UInt32.ofNat 4294967295 } }
  let c6 := resetImpacts (resetGearedDrive c5)
  let c7 := resetForceAccumulators c6
  let c8 := { c7 with wheels := c7.wheels.map cb.wheelReset }
  let c9 := { c8 with engine := engineReset c8.engine }
  let c10 := resetDynaParts c9
  (c10, resetSolidFeedback env)

/-- `CSceneVehicleCar::CSceneVehicleCar()`: the member initializers (`CarState` defaults) and the
    `VehicleReset()` call of the constructor body. -/
def carConstruct (cb : CarCallees) (env : CarEnv) : CarState × Option (B32 × B32) :=
  vehicleReset cb env {}

/-- `~CSceneVehicleCar()`: detaches the physics item. -/
def carDestruct (cb : CarCallees) (car : CarState) : CarState := cb.detachPhysicsItem car

/-! ### Runtime clone -/

/-- `CSceneVehicleCar::CaptureRuntimeClone(clone)`. The wheels are copied with their tree
    unbound. -/
def captureRuntimeClone (cb : CarCallees) (car : CarState) : CarRuntimeClone :=
  { vehicle := cb.captureVehicleRuntimeClone car.vehicle, wheels := car.wheels.map (fun w => { w with surfaceHandler := { w.surfaceHandler with tree := none } }), controls := car.controls, feedback := car.feedback, linearSpeedCap := car.linearSpeedCap, integration := car.integration, frameHistory := car.frameHistory, engine := car.engine, reverseGearSpeedThreshold := car.reverseGearSpeedThreshold, turbo := car.turbo, airControl := car.airControl, contacts := car.contacts, radiusSteering := car.radiusSteering, slipMemory := car.slipMemory, gearedDrive := car.gearedDrive, lastComputeForcesTick := car.lastComputeForcesTick, dynaPartSprings := car.dynaParts.map (·.spring), forceAccumulators := car.forceAccumulators }

/-- `CSceneVehicleCar::CanRestoreRuntimeClone(clone)`. -/
def canRestoreRuntimeClone (clone : CarRuntimeClone) (car : CarState) : Bool :=
  clone.wheels.size == car.wheels.size

/-- `CSceneVehicleCar::RestoreRuntimeClone(clone)`. Each wheel keeps the tree it had. The
    `SetLocation` call on that tree is outside the car and is not modelled. -/
def restoreRuntimeClone (cb : CarCallees) (clone : CarRuntimeClone) (car : CarState) : CarState := Id.run do
  let vehicle := cb.restoreVehicleRuntimeClone car.vehicle clone.vehicle
  let mut wheels := car.wheels
  for i in [0:car.wheels.size] do
    let targetTree := car.wheels[i]!.surfaceHandler.tree
    let cw := clone.wheels[i]!
    wheels := wheels.set! i { cw with surfaceHandler := { cw.surfaceHandler with tree := targetTree } }
  let mut dynaParts := car.dynaParts
  for i in [0:car.dynaParts.size] do
    dynaParts := dynaParts.set! i { dynaParts[i]! with spring := clone.dynaPartSprings[i]! }
  return { car with vehicle := vehicle, wheels := wheels, controls := clone.controls, feedback := clone.feedback, linearSpeedCap := clone.linearSpeedCap, integration := clone.integration, frameHistory := clone.frameHistory, engine := clone.engine, reverseGearSpeedThreshold := clone.reverseGearSpeedThreshold, turbo := clone.turbo, airControl := clone.airControl, contacts := clone.contacts, radiusSteering := clone.radiusSteering, slipMemory := clone.slipMemory, gearedDrive := clone.gearedDrive, lastComputeForcesTick := clone.lastComputeForcesTick, dynaParts := dynaParts, forceAccumulators := clone.forceAccumulators }

/-! ### Simulation hooks, wheel bookkeeping and observers -/

/-- `SetTurboRouletteTickOrigin(tick)`: the tick is narrowed to `u32`. -/
def setTurboRouletteTickOrigin (car : CarState) (tick : UInt64) : CarState :=
  { car with turbo := { car.turbo with rouletteTickOrigin := tick.toUInt32 } }

/-- `HmsComputeForces(dt)`: forwards to `ComputeForces(dt)`. -/
def hmsComputeForces (cb : CarCallees) (car : CarState) (dt : B32) : CarState := cb.computeForces car dt

/-- `HmsAfterContacts()`: forwards to `AfterContacts()`. -/
def hmsAfterContacts (cb : CarCallees) (car : CarState) : CarState := cb.afterContacts car

/-- `SetWheelCount(wheelCount)`: `std::vector::resize`; new wheels are constructed. -/
def setWheelCount (car : CarState) (wheelCount : UInt32) : CarState :=
  let n := wheelCount.toNat
  if n ≤ car.wheels.size then { car with wheels := car.wheels.extract 0 n }
  else { car with wheels := car.wheels ++ Array.replicate (n - car.wheels.size) simulationWheelConstruct }

/-- `BindTurboSound(source, sound)`: the sound output is not modelled; the car is unchanged. -/
def bindTurboSound (car : CarState) : CarState := car

/-- `BindWheelSurfaceObserver(observer)`. -/
def bindWheelSurfaceObserver (car : CarState) (observer : Nat) : CarState :=
  { car with wheelSurfaceObserver := some observer }

/-- `ClearWheelSurfaceObserver()`. -/
def clearWheelSurfaceObserver (car : CarState) : CarState := { car with wheelSurfaceObserver := none }

/-- `WheelSurfaceObserverPreservesDynamics()`. -/
def wheelSurfaceObserverPreservesDynamics (cb : CarCallees) (car : CarState) : Bool :=
  match car.wheelSurfaceObserver with
  | none => true
  | some observer => cb.observerPreservesDynamics observer

/-! ### Point impulse helpers -/

/-- `BuildPointImpulseTorqueSeed(worldComToPoint, worldImpulse)`: the cross product. -/
def buildPointImpulseTorqueSeed (worldComToPoint worldImpulse : Vec3) : Vec3 :=
  ⟨worldComToPoint.y * worldImpulse.z - worldComToPoint.z * worldImpulse.y,
   worldComToPoint.z * worldImpulse.x - worldImpulse.z * worldComToPoint.x,
   worldImpulse.y * worldComToPoint.x - worldComToPoint.y * worldImpulse.x⟩

/-- `BuildWorldComToImpulsePoint(worldPoint, worldCom)`. -/
def buildWorldComToImpulsePoint (worldPoint worldCom : Vec3) : Vec3 :=
  ⟨worldPoint.x - worldCom.x, worldPoint.y - worldCom.y, worldPoint.z - worldCom.z⟩

/-- `ScaleAndAddPointImpulseAngularDelta(state, delta, tuning)`: returns the new angular speed of
    the body state and the scaled delta. -/
def scaleAndAddPointImpulseAngularDelta (angularSpeed delta : Vec3) (t : CarTuning) : Vec3 × Vec3 :=
  let angularScale := t.contactResponse.pointImpulseAngularScale
  let d1 : Vec3 := ⟨angularScale * delta.x, angularScale * delta.y, angularScale * delta.z⟩
  let d2 : Vec3 := { d1 with y := t.contactResponse.pointImpulseAngularYScale * d1.y }
  let speed : Vec3 := ⟨angularSpeed.x + d2.x, angularSpeed.y + d2.y, angularSpeed.z + d2.z⟩
  (speed, d2)

end Engine
end Forever
