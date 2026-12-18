/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_handling.cpp` (geared drive, slip
  memory, burnout and donut dynamics) and of the shared helpers of
  `scene_vehicle_car_internal.h` that these functions use.

  Every C++ member function becomes a function from the car state (and explicit tuning and
  callee inputs) to the new car state (or to the result plus the new state). Early returns and
  branch order are kept; operation order is kept token for token. C++ `double` arithmetic is
  done in binary64 (`toB64`, `Fp.mul fmt64`, ...), followed by `Fp.toB32` (an implicit/static_cast conversion, not `Binary32::FromDouble`) where C++ stores a
  `float`.

  Callees owned by other modules (the wheel force, torque and central-force accumulators, the
  material lookup, the base class `CSceneVehicle` and the solid / dyna of the body) are taken
  through `CarCallees` and explicit arguments (`bodyCenter` is `HmsItem()->Solid()->Physical()
  .Parameters().localCenterOfMass`).
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Math
import Core.Engine.Vehicle.Material
import Core.Engine.Vehicle.Tuning

namespace Forever
namespace Engine

/-! ### scene_vehicle_car_internal.h -/

namespace CarDyn

def vectorEpsilonSquared : B32 := flit "1.0e-10"
def scalarEpsilon : B32 := flit "1.0e-5"
def lowSpeedGateThreshold : B32 := flit "0.1"
def dirtSlideAbsXScale : B32 := flit "20.0"
def dirtSlideFrontRearRatio : B32 := flit "1.5"

/-- `SignNonNegative(value)`: `value < 0 ? -1 : 1` (NaN gives 1). -/
def signNonNegative (value : B32) : B32 :=
  if value.lt f0 then flit "-1.0" else f1

/-- `ClampZeroOne(value)`. -/
def clampZeroOne (value : B32) : B32 :=
  let clamped : B32 := f0
  if !(value.lt f0) && !(value == f0) then
    let clamped := value
    if value == value && f1.lt value then f1 else clamped
  else clamped

/-- `TransformDirection(transform, vector)` (internal.h). -/
def transformDirection (t : Iso4) (v : Vec3) : Vec3 :=
  let e := fun (r c : Axis) => t.rotation.element r c
  ⟨e .X .X * v.x + e .X .Y * v.y + e .X .Z * v.z,
   e .Y .X * v.x + e .Y .Y * v.y + e .Y .Z * v.z,
   e .Z .X * v.x + e .Z .Y * v.y + e .Z .Z * v.z⟩

/-- `TransformPoint(transform, point)` (internal.h). -/
def transformPoint (t : Iso4) (p : Vec3) : Vec3 :=
  let r := transformDirection t p
  ⟨r.x + t.translation.x, r.y + t.translation.y, r.z + t.translation.z⟩

/-- `InverseTransformPoint(transform, point)` (internal.h): `SetInverse` then `SetMult`. -/
def inverseTransformPoint (t : Iso4) (p : Vec3) : Vec3 :=
  Vec3.setMultIso4 p (Iso4.setInverse t)

end CarDyn

open CarDyn

/-- `IsFrontVehicleWheel(axle)`. -/
def isFrontWheel (axle : VehicleWheelAxle) : Bool := axle == .front

/-- The C++ `double` of a `float` (exact). -/
def d64 (x : B32) : B64 := Fp.toB64 x

/-- `Binary32::FromUnsignedInteger`: exact conversion followed by one rounding. -/
def fromUInt (n : UInt32) : B32 := Fp.ofInt fmt32 (n.toNat : Int)

/-! ### Callees of other modules -/

/-- Callees of `CSceneVehicleCar` that live outside the handling and car modules. The generator's
    test uses the same deterministic stand-ins on both sides. Wheels are addressed by index. -/
structure CarCallees where
  /-- `CSceneVehicleCar::AddVehicleCentralForce(force)`. -/
  addVehicleCentralForce : CarState → Vec3 → CarState
  /-- `CSceneVehicleCar::AddVehicleTorque(torque)`. -/
  addVehicleTorque : CarState → Vec3 → CarState
  /-- `CSceneVehicleCar::WheelAddForceToVehicle(*WheelAt(index), force)`. -/
  wheelAddForceToVehicle : CarState → Nat → Vec3 → CarState
  /-- `CSceneVehicleCar::WheelReset(wheel)`. -/
  wheelReset : SimulationWheel → SimulationWheel
  /-- `CSceneVehicle::MaterialRemapAt(materialId)` (value). -/
  materialRemapAt : UInt32 → UInt32
  /-- `MaterialContainer()->MaterialAt(index)`. -/
  materialAt : UInt32 → SceneVehicleMaterial
  /-- `CSceneVehicle::SVehicleState::VehicleStateReset()` on the base state. -/
  vehicleStateReset : VehicleState → VehicleState
  /-- `SVehicleState::VehicleStateSet(rhs)`: `self` is the first argument. -/
  vehicleStateSet : VehicleState → VehicleState → VehicleState
  /-- `SVehicleState::VehicleStateSetBlend(from, to, blend)`: `self` is the first argument. -/
  vehicleStateSetBlend : VehicleState → VehicleState → VehicleState → B32 → VehicleState
  /-- `CSceneVehicle::VehicleStateComputeBlendVal()`. -/
  vehicleStateComputeBlendVal : CarState → B32 × CarState
  /-- `CSceneVehicle::VehicleEventValue(event)`. -/
  vehicleEventValue : VehicleEvent → UInt32
  /-- `CSceneVehicleCar::GetRouletteCurrentBoostFactor()`. -/
  rouletteCurrentBoostFactor : CarState → B32
  /-- `CSceneVehicleCar::ComputeForces(dt)`. -/
  computeForces : CarState → B32 → CarState
  /-- `CSceneVehicleCar::AfterContacts()`. -/
  afterContacts : CarState → CarState
  /-- `CSceneVehicle::VehicleUpdateAsync()` (the base part). -/
  baseVehicleUpdateAsync : CarState → CarState
  /-- `CSceneVehicle::OnEnterScene()` (the base part). -/
  baseOnEnterScene : CarState → CarState
  /-- `CSceneVehicleCar::UpdateParamsFromTuning()`. -/
  updateParamsFromTuning : CarState → CarState
  /-- `CSceneVehicle::VehicleReset()` (the base part). -/
  baseVehicleReset : CarState → CarState
  /-- `CSceneVehicle::CaptureRuntimeClone()`. -/
  captureVehicleRuntimeClone : SceneVehicle → SceneVehicleRuntimeClone
  /-- `CSceneVehicle::RestoreRuntimeClone(clone)`. -/
  restoreVehicleRuntimeClone : SceneVehicle → SceneVehicleRuntimeClone → SceneVehicle
  /-- `CSceneVehicleCarWheelSurfaceObserver::PreservesVehicleDynamics()` of an observer id. -/
  observerPreservesDynamics : Nat → Bool
  /-- `CSceneVehicleCar::~CSceneVehicleCar()` detaches the physics item (outside the module). -/
  detachPhysicsItem : CarState → CarState

/-- Values of the body and the tuning container that the C++ reads from outside the car. -/
structure CarEnv where
  /-- `HmsItem()->Solid()->Physical().Parameters().localCenterOfMass`. -/
  bodyCenter : Vec3
  /-- `ActiveTuningOrNull()`: the active tuning, when the tuning container and its tuning exist. -/
  activeTuning : Option CarTuning
  /-- `HmsItem()->FirstDyna() != nullptr`. -/
  hasFirstDyna : Bool
  /-- `HmsItem()->Solid() != nullptr`. -/
  hasSolid : Bool

/-! ### Small helpers on the car state -/

def withGearedDrive (car : CarState) (f : GearedDriveState → GearedDriveState) : CarState :=
  { car with gearedDrive := f car.gearedDrive }

def withEngine (car : CarState) (f : EngineState → EngineState) : CarState :=
  { car with engine := f car.engine }

def withControls (car : CarState) (f : Controls → Controls) : CarState :=
  { car with controls := f car.controls }

def withContacts (car : CarState) (f : ContactsState → ContactsState) : CarState :=
  { car with contacts := f car.contacts }

def withTurbo (car : CarState) (f : TurboState → TurboState) : CarState :=
  { car with turbo := f car.turbo }

def withSlipMemory (car : CarState) (f : SlipMemoryState → SlipMemoryState) : CarState :=
  { car with slipMemory := f car.slipMemory }

/-- `for (wheelIndex...) WheelAt(wheelIndex).realTimeState.slipping = value`. -/
def setAllWheelsSlipping (car : CarState) (value : Bool) : CarState :=
  { car with wheels := car.wheels.map (fun w => { w with realTimeState := { w.realTimeState with slipping := value } }) }

/-- `Set(slipping)` of one wheel. -/
def setWheelSlipping (car : CarState) (index : Nat) (value : Bool) : CarState :=
  let w := car.wheels[index]!
  car.setWheel index { w with realTimeState := { w.realTimeState with slipping := value } }

/-- `CSceneVehicleCar::WheelAt(index)`. -/
def wheelAt (car : CarState) (index : Nat) : SimulationWheel := car.wheels[index]!

/-! ### Materials and tyres -/

/-- `CSceneVehicleCar::GetWheelMaterial(wheel)`. -/
def getWheelMaterial (cb : CarCallees) (wheel : SimulationWheel) : SceneVehicleMaterial :=
  let remapped := cb.materialRemapAt wheel.realTimeState.contactMaterial.toUInt32
  cb.materialAt remapped

/-- `CSceneVehicleCar::AllWheelsContactMaterial(materialId)`: 1 when every wheel is in contact
    with `materialId`. Returns `Bool` (the C++ `int`). -/
def allWheelsContactMaterial (car : CarState) (materialId : SurfaceMaterialId) : Bool :=
  car.wheels.all (fun w => w.realTimeState.contactPresent &&
    w.realTimeState.contactMaterial == materialId)

/-- `CSceneVehicleCar::CaptureBurnoutReferenceFrame()`: `frameIso` takes the location of corpus 0
    (`corpusLocation`, from `HmsItem()->CorpusAt(0)->GetLocation()`). -/
def captureBurnoutReferenceFrame (car : CarState) (corpusLocation : Iso4) : CarState :=
  withGearedDrive car (fun g => { g with frameIso := corpusLocation })

/-! ### Burnout phases -/

/-- `CSceneVehicleCar::AdvanceBurnoutPhases(tuning, tick)`: returns `stateSlipSeen` and the car. -/
def advanceBurnoutPhases (t : CarTuning) (car : CarState) (tick : UInt32) : Int × CarState := Id.run do
  let mut c := car
  let mut stateSlipSeen : Int := 0
  if c.gearedDrive.burnoutPhase == .timedSpin then
    if tick < c.gearedDrive.burnoutStartTick ||
        tick - c.gearedDrive.burnoutStartTick >= t.gearedDrive.burnout.durationTicks then
      c := withGearedDrive c (fun g => { g with burnoutExitStartTick := tick, burnoutPhase := .exitFade })
    else
      stateSlipSeen := 1
  if c.gearedDrive.burnoutPhase == .exitFade then
    if tick < c.gearedDrive.burnoutExitStartTick ||
        tick - c.gearedDrive.burnoutExitStartTick >= t.gearedDrive.burnout.exitDurationTicks then
      c := withGearedDrive c (fun g => { g with burnoutPhase := .inactive, wheelSpeedOverrideActive := false })
      return (stateSlipSeen, c)
    c := setAllWheelsSlipping c true
  return (stateSlipSeen, c)

/-- `CSceneVehicleCar::CanApplyDirtSlideForces()`. -/
def canApplyDirtSlideForces (car : CarState) : Bool :=
  car.controls.lowSpeedGateB.lt lowSpeedGateThreshold || car.controls.lowSpeedGateB == lowSpeedGateThreshold

/-- `CSceneVehicleCar::DirtSlideForces` (front and rear). -/
structure DirtSlideResult where
  front : Vec3
  rear : Vec3

/-- `CSceneVehicleCar::BuildDirtSlideForces(tuning, linearSpeed, unitSpeed) const`. -/
def buildDirtSlideForces (t : CarTuning) (car : CarState) (linearSpeed unitSpeed : Vec3) :
    DirtSlideResult :=
  let absUnitX := fabsf unitSpeed.x
  let absZ := fabsf linearSpeed.z
  let absXGate := absUnitX * dirtSlideAbsXScale + f1
  let denomBase := absZ + f1
  let denom := denomBase * denomBase
  let sideDenom := t.gearedDrive.dirtSlideGateScale * car.controls.lowSpeedGateA + f1
  let frontX := (t.gearedDrive.dirtSlideSideForceScale * unitSpeed.x) / sideDenom
  let frontZ := (t.gearedDrive.dirtSlideForwardGateScale * car.controls.lowSpeedGateA *
      dirtSlideFrontRearRatio * absUnitX * absXGate * t.gearedDrive.dirtSlideForwardForceScale / denom)
  let rearX := -frontX
  let rearZ := (t.gearedDrive.dirtSlideForwardGateScale *
      car.controls.lowSpeedGateA * absUnitX * absXGate * t.gearedDrive.dirtSlideForwardForceScale / denom)
  { front := ⟨frontX, f0, frontZ⟩, rear := ⟨rearX, f0, rearZ⟩ }

/-- `CSceneVehicleCar::BurnoutPhase(elapsedTicks, durationTicks)` (static). -/
def burnoutPhaseAngle (elapsedTicks durationTicks : UInt32) : B32 :=
  let scaledElapsed := fromUInt elapsedTicks * SceneVehicleMath.pi
  scaledElapsed / fromUInt durationTicks

/-- `CSceneVehicleCar::BurnoutFadeResult(scale, fade)` (static inline). -/
def burnoutFadeResult (scale fade : B32) : B32 :=
  (scale - f1) * fade + f1

/-- `CSceneVehicleCar::BurnoutDriveFade(tuning, tick)`. -/
def burnoutDriveFade (t : CarTuning) (car : CarState) (tick : UInt32) : B32 :=
  if car.gearedDrive.burnoutPhase == .timedSpin then
    let phase := burnoutPhaseAngle (tick - car.gearedDrive.burnoutStartTick) t.gearedDrive.burnout.durationTicks
    let fade := ciSin phase
    burnoutFadeResult t.gearedDrive.burnout.driveFadeScale fade
  else if car.gearedDrive.burnoutPhase == .exitFade then
    let phase := burnoutPhaseAngle (tick - car.gearedDrive.burnoutExitStartTick)
      t.gearedDrive.burnout.exitDurationTicks
    let fade := ciSin phase
    burnoutFadeResult t.gearedDrive.burnout.exitAccelFadeScale fade
  else f1

/-- `CSceneVehicleCar::BurnoutSideForceFade(tuning, tick)`. -/
def burnoutSideForceFade (t : CarTuning) (car : CarState) (tick : UInt32) : B32 :=
  if car.gearedDrive.burnoutPhase != .timedSpin then f1
  else
    let phase := burnoutPhaseAngle (tick - car.gearedDrive.burnoutStartTick) (t.gearedDrive.burnout.durationTicks * 2)
    let fade := ciCos phase
    burnoutFadeResult t.gearedDrive.burnout.sideForceFadeScale fade

/-- `CSceneVehicleCar::BurnoutExitAcceleration(tuning, tick)`. -/
def burnoutExitAcceleration (t : CarTuning) (car : CarState) (tick : UInt32) : B32 :=
  if car.gearedDrive.burnoutPhase != .exitFade then f0
  else
    let elapsedQuotient := (tick - car.gearedDrive.burnoutExitStartTick) /
      t.gearedDrive.burnout.exitDurationTicks
    let delta := fromUInt elapsedQuotient - f1
    let deltaSq := delta * delta
    deltaSq * t.gearedDrive.burnout.exitBonusAccelScale

/-- `CSceneVehicleCar::UpdateGearDirection(linearSpeed)`. -/
def updateGearDirection (_t : CarTuning) (car : CarState) (linearSpeed : Vec3) : CarState := Id.run do
  let gate := lowSpeedGateThreshold
  if car.gearedDrive.burnoutPhase != .inactive then
    return withEngine car (fun e => { e with useLowSpeedGateB := false })
  let mut useB := car.engine.useLowSpeedGateB
  if car.controls.lowSpeedGateB.gt gate && linearSpeed.z.lt car.reverseGearSpeedThreshold &&
      (fabsf linearSpeed.x).lt (flit "2.0") then
    useB := true
  if car.controls.lowSpeedGateA.gt gate &&
      (linearSpeed.z.gt f0 || (fabsf linearSpeed.x).gt (flit "2.0")) then
    useB := false
  if car.controls.lowSpeedGateA.lt gate && car.controls.lowSpeedGateB.lt gate then
    if linearSpeed.z.gt f0 || (fabsf linearSpeed.z).lt (flit "2.0") then
      useB := false
    else
      useB := true
  if linearSpeed.z.gt f0 && car.turbo.type != .inactive then
    useB := false
  return withEngine car (fun e => { e with useLowSpeedGateB := useB })

/-- `CSceneVehicleCar::BuildBurnoutRadiusSeed(bodyCenter)`. -/
def buildBurnoutRadiusSeed (car : CarState) (bodyCenter : Vec3) : Vec3 :=
  let he := car.vehicle.water.boxLocal.halfExtents
  let c := car.vehicle.water.boxLocal.center
  let zero : B32 := f0
  let zExtra0 := (he.y * zero) + (he.x * zero)
  let zExtra := zExtra0 + he.z
  ⟨c.x - bodyCenter.x, c.y - bodyCenter.y, c.z - bodyCenter.z + zExtra⟩

/-- Sum of the accumulated contact normals of the wheels in contact (car frame), in wheel order. -/
def contactNormalSum (c : CarState) : Vec3 :=
  c.wheels.foldl (fun acc w =>
    if w.realTimeState.contactPresent then SceneVehicleMath.add acc w.realTimeState.accumulatedContactNormal
    else acc) SceneVehicleMath.zero

/-- The end of `EnterCircularBurnout`, from the car `c3` with the world contact normal: the
    normal check (`y < 0.75` ends the donut), the angle check of the tangent, and the placement of
    the centre `targetRadius` metres along the world tangent from the body centre. -/
def enterCircularBurnoutPlace (t : CarTuning) (c3 : CarState) (tangent bodyCenter linearSpeed : Vec3)
    (visualSteerYaw : B32) : CarState :=
  let c4 :=
    if c3.gearedDrive.burnoutContactNormal.y.lt (flit "0.75") then
      withGearedDrive c3 (fun g => { g with burnoutPhase := .inactive, burnoutContactNormal := ⟨f0, f1, f0⟩ })
    else c3
  let forwardAxis : Vec3 := ⟨f0, f0, f1⟩
  let signedAngle := SceneVehicleMath.angle forwardAxis tangent * signNonNegative visualSteerYaw
  let c5 :=
    if signedAngle.gt t.gearedDrive.burnout.angleLimitPositive ||
        signedAngle.lt (-t.gearedDrive.burnout.angleLimitNegative) then
      withGearedDrive c4 (fun g => { g with burnoutPhase := .inactive })
    else
      let tangentWorld := transformDirection c4.gearedDrive.frameIso tangent
      let bodyCenterWorld := transformPoint c4.gearedDrive.frameIso bodyCenter
      let targetRadius := t.m6GetBurnoutRadiusFromSpeed linearSpeed.z + c4.gearedDrive.burnoutBaseRadius
      let center := SceneVehicleMath.add bodyCenterWorld (SceneVehicleMath.scale tangentWorld targetRadius)
      withGearedDrive c4 (fun g => { g with burnoutTargetRadius := targetRadius, burnoutCenter := center })
  withGearedDrive c5 (fun g => { g with wheelSpeedOverrideActive := g.burnoutPhase == .circularDrift })

/-- `CSceneVehicleCar::EnterCircularBurnout(tuning, linearSpeed, visualSteerYaw)`, the C++ body
    (written as a chain of values: `cK` is the car after the K-th assignment of the C++). -/
def enterCircularBurnoutCore (t : CarTuning) (car : CarState) (env : CarEnv) (linearSpeed : Vec3)
    (visualSteerYaw : B32) : CarState :=
  let c0 := withGearedDrive car (fun g => { g with burnoutPhase := .circularDrift, burnoutDirection := signNonNegative visualSteerYaw })
  let normalSum := contactNormalSum c0
  let normalSumLenSq := SceneVehicleMath.lengthSquared normalSum
  let c1 :=
    if vectorEpsilonSquared.lt normalSumLenSq then
      let n := SceneVehicleMath.scale normalSum (f1 / sqrtf normalSumLenSq)
      withGearedDrive c0 (fun g => { g with burnoutContactNormal := n })
    else
      withGearedDrive c0 (fun g => { g with burnoutContactNormal := ⟨f0, f1, f0⟩, burnoutPhase := .inactive })
  let bodyCenter := env.bodyCenter
  let radiusSeed := buildBurnoutRadiusSeed c1 bodyCenter
  let baseRadius := sqrtf (SceneVehicleMath.lengthSquared radiusSeed)
  let c2 := withGearedDrive c1 (fun g => { g with burnoutBaseRadius := baseRadius })
  let tangent0 := SceneVehicleMath.scale
    (SceneVehicleMath.cross c2.gearedDrive.burnoutContactNormal linearSpeed) c2.gearedDrive.burnoutDirection
  let tangent := SceneVehicleMath.normalizeIfLongEnough tangent0 vectorEpsilonSquared
  let worldNormal := transformDirection c2.gearedDrive.frameIso c2.gearedDrive.burnoutContactNormal
  let c3 := withGearedDrive c2 (fun g => { g with burnoutContactNormal := worldNormal })
  enterCircularBurnoutPlace t c3 tangent bodyCenter linearSpeed visualSteerYaw

/-- The donut-start observation of the car `c` that `EnterCircularBurnout` produced. -/
def donutEntryObs (c : CarState) (linearSpeed : Vec3) (visualSteerYaw : B32) : DonutEntryObs :=
  { started := c.gearedDrive.burnoutPhase == .circularDrift, linearSpeed := linearSpeed,
    visualSteerYaw := visualSteerYaw, contactNormal := c.gearedDrive.burnoutContactNormal,
    center := c.gearedDrive.burnoutCenter, targetRadius := c.gearedDrive.burnoutTargetRadius,
    baseRadius := c.gearedDrive.burnoutBaseRadius }

/-- `CSceneVehicleCar::EnterCircularBurnout(tuning, linearSpeed, visualSteerYaw)` with its
    observation recorded (uberbug model). -/
def enterCircularBurnout (t : CarTuning) (car : CarState) (env : CarEnv) (linearSpeed : Vec3)
    (visualSteerYaw : B32) : CarState :=
  let c := enterCircularBurnoutCore t car env linearSpeed visualSteerYaw
  { c with uberEvents := car.uberEvents.push (.donutEntry (donutEntryObs c linearSpeed visualSteerYaw)) }

/-- `CSceneVehicleCar::TryEnterForwardBurnout(tuning, linearSpeed, visualSteerYaw, frameY, tick,
    hasGroundMaterial)`. -/
def tryEnterForwardBurnout (t : CarTuning) (car : CarState) (env : CarEnv) (linearSpeed : Vec3)
    (visualSteerYaw frameY : B32) (tick : UInt32) (hasGroundMaterial : Int) : CarState :=
  if car.controls.forcedLowSpeedFriction || hasGroundMaterial == 0 then car
  else if !(car.controls.lowSpeedGateA.gt lowSpeedGateThreshold &&
            car.controls.lowSpeedGateB.gt lowSpeedGateThreshold) then car
  else
    let c1 :=
      if linearSpeed.z.lt t.gearedDrive.burnout.donutSpeedLow && frameY.gt (flit "0.75") then
        withGearedDrive car (fun g => { g with burnoutPhase := .timedSpin, wheelSpeedOverrideActive := true, burnoutStartTick := tick })
      else car
    if linearSpeed.z.lt t.gearedDrive.burnout.donutSpeedHigh &&
        linearSpeed.z.gt t.gearedDrive.burnout.donutSpeedLow &&
        !((fabsf visualSteerYaw).lt scalarEpsilon) then
      enterCircularBurnout t c1 env linearSpeed visualSteerYaw
    else c1

/-- `CSceneVehicleCar::TryEnterReverseBurnout(tuning, linearSpeed, drive, frameY, tick)`. -/
def tryEnterReverseBurnout (t : CarTuning) (car : CarState) (linearSpeed : Vec3) (drive frameY : B32)
    (tick : UInt32) : CarState :=
  if car.controls.forcedLowSpeedFriction || !(linearSpeed.z.lt f0) ||
      !(car.controls.lowSpeedGateA.gt lowSpeedGateThreshold) then
    car
  else if t.gearedDrive.burnout.reverseForceThreshold.lt
      (-drive * t.feedback.forceDivisor * linearSpeed.z) && frameY.gt (flit "0.75") then
    withGearedDrive car (fun g => { g with burnoutStartTick := tick, burnoutPhase := .timedSpin, wheelSpeedOverrideActive := true })
  else car

/-- The checks at the top of `ApplyCircularBurnoutForces` that end the donut (the pass returns
    with the phase `Inactive`): true when none of them fires. Gas and brake held (both low-speed
    gates), steering held in the donut's direction, no lateral slow-down contact, no body contact,
    ground material, no water, no forced low-speed friction. -/
def circularPullChecksPass (car : CarState) (visualSteerYaw : B32) (hasGroundMaterial : Bool)
    (waterActive : Int) : Bool :=
  !(car.controls.lowSpeedGateA.lt lowSpeedGateThreshold || car.controls.lowSpeedGateB.lt lowSpeedGateThreshold ||
    (fabsf visualSteerYaw).lt scalarEpsilon ||
    !(car.gearedDrive.burnoutDirection == signNonNegative visualSteerYaw) ||
    car.contacts.lateralSlowDownContactActive || car.contacts.bodyContactPresent ||
    !hasGroundMaterial || waterActive != 0 || car.controls.forcedLowSpeedFriction)

/-- The donut's geometry at the pass, car frame: the average wheel contact normal, its drift
    from the normal kept at the start, the distance `radius` to the centre, the unit direction
    toward the centre, the tangent, and the speed along the tangent and toward the centre. -/
structure PullGeometry where
  averageNormal : Vec3
  normalDrift : B32
  radius : B32
  radialDir : Vec3
  tangent : Vec3
  tangentSpeed : B32
  radialSpeed : B32

def pullGeometry (car : CarState) (bodyCenter linearSpeed : Vec3) : PullGeometry :=
  let normalSum := car.wheels.foldl (fun acc w => SceneVehicleMath.add acc w.realTimeState.accumulatedContactNormal)
    SceneVehicleMath.zero
  let averageNormal := SceneVehicleMath.normalizeOr normalSum ⟨f0, f1, f0⟩ vectorEpsilonSquared
  let worldNormal := transformDirection car.gearedDrive.frameIso averageNormal
  let normalDrift := fabsf (SceneVehicleMath.angle worldNormal car.gearedDrive.burnoutContactNormal)
  let localCenter := inverseTransformPoint car.gearedDrive.frameIso car.gearedDrive.burnoutCenter
  let radial := SceneVehicleMath.subtract localCenter bodyCenter
  let radiusSq := radial.y * radial.y + radial.x * radial.x + radial.z * radial.z
  let radius := sqrtf radiusSq
  let radialDir : Vec3 :=
    if vectorEpsilonSquared.lt radiusSq then
      let invRadius := f1 / radius
      ⟨radial.x * invRadius, radial.y * invRadius, radial.z * invRadius⟩
    else radial
  let tangent := SceneVehicleMath.cross averageNormal radialDir
  { averageNormal, normalDrift, radius, radialDir, tangent,
    tangentSpeed := SceneVehicleMath.dot linearSpeed tangent,
    radialSpeed := SceneVehicleMath.dot linearSpeed radialDir }

/-- **The pull**: the radius correction that `ApplyCircularBurnoutForces` applies, when the pass
    reaches it (`none` otherwise). The donut must be active (`CircularDrift`), the checks must pass,
    the contact normal must not have drifted more than `angleLimit`, and the radius must need a
    correction (`radius > baseRadius` or `radius < radiusMin`). Then
    `exponent = (radius − targetRadius) · radiusCorrectionScale − radialSpeed · radiusCorrectionSpeedScale`
    and the force toward the centre is `radialDir · (tangentSpeed² / radius) · e^exponent`
    (`tangentSpeed²` in double precision, rounded to float; `e^x` is the engine's `ciExp`). -/
def radiusCorrection (t : CarTuning) (car : CarState) (bodyCenter linearSpeed : Vec3) (visualSteerYaw : B32)
    (hasGroundMaterial : Bool) (waterActive : Int) : Option CorrectionObs :=
  if car.gearedDrive.burnoutPhase != .circularDrift then none
  else if !circularPullChecksPass car visualSteerYaw hasGroundMaterial waterActive then none
  else
    let g := pullGeometry car bodyCenter linearSpeed
    if g.normalDrift.gt t.gearedDrive.burnout.angleLimit then none
    else if !(g.radius.gt car.gearedDrive.burnoutBaseRadius || g.radius.lt t.gearedDrive.burnout.radiusMin) then none
    else
      let exponent :=
        (g.radius - car.gearedDrive.burnoutTargetRadius) * t.gearedDrive.burnout.radiusCorrectionScale -
          g.radialSpeed * t.gearedDrive.burnout.radiusCorrectionSpeedScale
      let tangentSpeedWide := d64 g.tangentSpeed
      let tangentSpeedSq := Fp.toB32 (@Fp.mul fmt64 tangentSpeedWide tangentSpeedWide)
      let magnitude := (tangentSpeedSq / g.radius) * ciExp exponent
      some { center := car.gearedDrive.burnoutCenter, radius := g.radius,
             targetRadius := car.gearedDrive.burnoutTargetRadius,
             baseRadius := car.gearedDrive.burnoutBaseRadius, radialSpeed := g.radialSpeed,
             tangentSpeed := g.tangentSpeed, exponent := exponent, magnitude := magnitude,
             force := SceneVehicleMath.scale g.radialDir magnitude, linearSpeed := linearSpeed }

/-- `CSceneVehicleCar::ApplyCircularBurnoutForces(tuning, currentForce, linearSpeed,
    angularSpeed, visualSteerYaw, hasGroundMaterial, waterActive)`, the C++ body. `bodyCenter` is
    the body's local centre of mass. The radius correction is `radiusCorrection`. -/
def applyCircularBurnoutForcesCore (cb : CarCallees) (t : CarTuning) (car : CarState) (bodyCenter : Vec3)
    (currentForce linearSpeed angularSpeed : Vec3) (visualSteerYaw : B32) (hasGroundMaterial : Bool)
    (waterActive : Int) : CarState := Id.run do
  if car.gearedDrive.burnoutPhase != .circularDrift then
    return car
  if !circularPullChecksPass car visualSteerYaw hasGroundMaterial waterActive then
    return withGearedDrive car (fun g => { g with burnoutPhase := .inactive })
  let geo := pullGeometry car bodyCenter linearSpeed
  if geo.normalDrift.gt t.gearedDrive.burnout.angleLimit then
    return withGearedDrive car (fun g => { g with burnoutPhase := .inactive })
  let wheelCount := car.wheels.size
  let mut c := car
  let radius := geo.radius
  let radialDir := geo.radialDir
  let tangent := geo.tangent
  let tangentSpeed := geo.tangentSpeed
  if (fabsf tangentSpeed).gt t.gearedDrive.burnout.tangentSpeedMax then
    c := withGearedDrive c (fun g => { g with burnoutPhase := .inactive })
  -- the phase and the checks are those of `car`, so this is `some` exactly when the radius needs
  -- the correction (the C++ `radiusNeedsCorrection`)
  match radiusCorrection t car bodyCenter linearSpeed visualSteerYaw hasGroundMaterial waterActive with
  | none => c := withGearedDrive c (fun g => { g with burnoutPhase := .inactive })
  | some k => c := cb.addVehicleCentralForce c k.force
  for i in [0:wheelCount] do
    c := cb.wheelAddForceToVehicle c i currentForce
    c := setWheelSlipping c i false
  let lateralSpeed := t.m6GetLateralSpeedFromBurnoutRadius radius
  let lateralScale := t.gearedDrive.burnout.lateralCorrectionScale *
    (-(signNonNegative visualSteerYaw) * lateralSpeed - tangentSpeed)
  let lateralForce := SceneVehicleMath.scale tangent lateralScale
  c := cb.addVehicleCentralForce c lateralForce
  let pi64 := d64 SceneVehicleMath.pi
  let forwardAxis : Vec3 := ⟨f0, f0, f1⟩
  let angle := SceneVehicleMath.angle forwardAxis radialDir
  let angleNorm := Fp.toB32 (@Fp.div fmt64 (d64 angle) pi64)
  let signedAngle := @Fp.mul fmt64 (@Fp.mul fmt64 (d64 c.gearedDrive.burnoutDirection) (d64 angleNorm)) pi64
  if !angleNorm.isFinite ||
      signedAngle.lt (d64 t.gearedDrive.burnout.angleLimitNegative).neg ||
      signedAngle.gt (d64 t.gearedDrive.burnout.angleLimitPositive) then
    c := withGearedDrive c (fun g => { g with burnoutPhase := .inactive })
  else
    let angularY := angularSpeed.y
    let angleReturnTorque : B32 :=
      if angleNorm.le f0 then
        if !(angularY.gt f0) then
          let delta := angleNorm + f1
          let deltaSq := delta * delta
          (-t.gearedDrive.burnout.angleReturnQuadratic * angularY * deltaSq)
        else
          -t.gearedDrive.burnout.angularDampingLinear * angularY
      else if !(angularY.lt f0) then
        let delta := angleNorm - f1
        let deltaSq := delta * delta
        (-t.gearedDrive.burnout.angleReturnQuadratic * angularY * deltaSq)
      else
        -t.gearedDrive.burnout.angularDampingLinear * angularY
    let tangentAngularSpeed := tangentSpeed / radius
    let tangentDampingTorque : B32 :=
      if (angleNorm.le f0 && tangentAngularSpeed.gt f0) || (angleNorm.gt f0 && tangentAngularSpeed.lt f0) then
        (-t.gearedDrive.burnout.tangentAngularDamping * tangentAngularSpeed)
      else f0
    let circleTorqueY := (t.gearedDrive.burnout.angleTorqueScale * angleNorm +
      angleReturnTorque + tangentDampingTorque)
    c := cb.addVehicleTorque c ⟨f0, circleTorqueY, f0⟩
  let angleTorque : Vec3 :=
    ⟨f0, f0, t.m6GetDonutRolloverFromSpeed (fabsf linearSpeed.x) * -(signNonNegative linearSpeed.x)⟩
  c := cb.addVehicleTorque c angleTorque
  let burnoutTorque : Vec3 := ⟨t.m6GetBurnoutRolloverFromSpeed linearSpeed.z, f0, f0⟩
  c := cb.addVehicleTorque c burnoutTorque
  return c

/-- `CSceneVehicleCar::ApplyCircularBurnoutForces(...)` with the pull recorded (uberbug model):
    the observation is `radiusCorrection`, the correction the C++ body applies. -/
def applyCircularBurnoutForces (cb : CarCallees) (t : CarTuning) (car : CarState) (bodyCenter : Vec3)
    (currentForce linearSpeed angularSpeed : Vec3) (visualSteerYaw : B32) (hasGroundMaterial : Bool)
    (waterActive : Int) : CarState :=
  let c := applyCircularBurnoutForcesCore cb t car bodyCenter currentForce linearSpeed angularSpeed
    visualSteerYaw hasGroundMaterial waterActive
  let pulled : Array UberObs :=
    match radiusCorrection t car bodyCenter linearSpeed visualSteerYaw hasGroundMaterial waterActive with
    | some k => #[.correction k]
    | none => #[]
  { c with uberEvents := car.uberEvents ++ pulled }

/-- `GearedWheelSideForceResult`. -/
structure GearedSideResult where
  force : B32 := f0
  sideLimit : B32 := f0
  sideRequested : B32 := f0
  slipped : Bool := false

/-- `CSceneVehicleCar::ComputeGearedWheelSideForce(tuning, wheel, materialVals, linearSpeed,
    angularSpeed, steerRamp, dt)`. The wheel is read; the torque goes through the callee. -/
def computeGearedWheelSideForce (cb : CarCallees) (t : CarTuning) (car : CarState)
    (wheel : SimulationWheel) (materialVals : BlendableVals) (linearSpeed angularSpeed : Vec3)
    (steerRamp : B32) : GearedSideResult × CarState := Id.run do
  let signedHalfTrack :=
    (if isFrontWheel wheel.axle then car.gearedDrive.wheelLongitudinalSpan
     else -car.gearedDrive.wheelLongitudinalSpan) * flit "0.5"
  let wheelSideSpeed := linearSpeed.x + angularSpeed.y * signedHalfTrack
  let maxStaticSideForce := t.getMaxSideFrictionFromSpeed linearSpeed.z * materialVals.w
  let requested0 := -t.gearedDrive.lateralForceScale * flit "0.5" * wheelSideSpeed
  let mut result : GearedSideResult := {}
  let mut requestedSideForce := requested0
  if (fabsf requested0).gt maxStaticSideForce then
    let clipped :=
      (f1 - t.gearedDrive.driveSideFrictionSlipBlend) * maxStaticSideForce +
        t.gearedDrive.driveSideFrictionSlipBlend * fabsf requested0
    result := { result with sideLimit := maxStaticSideForce, sideRequested := fabsf requested0 }
    requestedSideForce := signNonNegative requested0 * clipped
    result := { result with slipped := true }
  let mut driveSideTorque := t.gearedDrive.sideForceToDriveTorqueScale * requestedSideForce
  let mut steerAssistTorque : B32 := f0
  if isFrontWheel wheel.axle then
    let steerTorque := t.getSteerDriveTorqueFromSpeed linearSpeed.z
    steerAssistTorque := steerRamp * car.controls.currentSteering * steerTorque
    if car.engine.useLowSpeedGateB then
      steerAssistTorque := -steerAssistTorque
    if wheel.realTimeState.slipping then
      steerAssistTorque := steerAssistTorque * t.gearedDrive.slippingSteerTorqueScale
    driveSideTorque := driveSideTorque - steerAssistTorque
  let torque : Vec3 := ⟨f0, driveSideTorque * signedHalfTrack, f0⟩
  let car' := cb.addVehicleTorque car torque
  return ({ result with force := requestedSideForce }, car')

/-- `CSceneVehicleCarTuning::GearedSteerAssistRamp(linearSpeed) const`. -/
def gearedSteerAssistRamp (t : CarTuning) (linearSpeed : Vec3) : B32 :=
  let speed := sqrtf (linearSpeed.x * linearSpeed.x + linearSpeed.y * linearSpeed.y +
    linearSpeed.z * linearSpeed.z)
  if speed.lt (flit "0.7") then f0
  else if speed.gt t.steering.assistFullSpeed then f1
  else
    let angle80 := (speed / t.steering.assistFullSpeed) * SceneVehicleMath.halfPi
    let angle := angle80
    ciSin angle

/-- `CSceneVehicleCar::UpdateSlipMemory(tick, slipSeen)`. -/
def updateSlipMemory (car : CarState) (tick : UInt32) (slipSeen : Int) : CarState :=
  if slipSeen == 0 then car
  else
    let m := car.slipMemory
    let start := if !m.active then tick else m.startTick
    withSlipMemory car (fun _ => { m with lastTick := tick, startTick := start, elapsedTicks := tick - start })

/-- `CSceneVehicleCar::ComputeSlipAccelerationBlend(tuning, tick, limit, requested)`. -/
def computeSlipAccelerationBlend (t : CarTuning) (car : CarState) (tick : UInt32)
    (accumulatedSideForceLimit accumulatedRequestedSideForce : B32) : B32 :=
  if tick != car.slipMemory.lastTick || !(accumulatedSideForceLimit.gt scalarEpsilon) then f1
  else
    let slip := (accumulatedRequestedSideForce - accumulatedSideForceLimit) /
      accumulatedSideForceLimit / t.gearedDrive.slipRatioScale
    f1 - clampZeroOne slip

/-- `CSceneVehicleCar::ComputeSlippingWheelDriveScale(tuning)`. -/
def computeSlippingWheelDriveScale (t : CarTuning) (car : CarState) : B32 := Id.run do
  let mut penalty : B32 := f1
  for w in car.wheels do
    if w.realTimeState.slipping then
      penalty := penalty * t.gearedDrive.perSlippingWheelAccelScale
  return penalty

/-- `CSceneVehicleCar::MarkAllWheelsSlipping()`. -/
def markAllWheelsSlipping (car : CarState) : CarState := setAllWheelsSlipping car true

/-- `CSceneVehicleCar::ComputeOpposingLongitudinalForce(...)`: the result and the car. -/
def computeOpposingLongitudinalForce (_cb : CarCallees) (t : CarTuning) (car : CarState)
    (materialVals : BlendableVals) (linearSpeed : Vec3) (driveForce frameY : B32) (tick : UInt32)
    (slipFlag : Int) : (B32 × Bool) × CarState := Id.run do
  let mut c := car
  let mut force : B32 := f0
  let mut slipped := false
  if linearSpeed.z.gt f0 then
    let penalty := computeSlippingWheelDriveScale t c
    force := (t.gearedDrive.forwardAccelBase + t.gearedDrive.forwardAccelSpeedCoef * linearSpeed.z) *
      c.controls.lowSpeedGateB * penalty
    let cap := materialVals.z * (if slipFlag != 0 then t.gearedDrive.forwardAccelCapWhenSlipping
                                 else t.gearedDrive.forwardAccelCap)
    if cap.lt force then
      force := cap
      c := markAllWheelsSlipping c
      slipped := true
  else if linearSpeed.z.lt f0 && c.controls.lowSpeedGateA.gt lowSpeedGateThreshold then
    c := tryEnterReverseBurnout t c linearSpeed driveForce frameY tick
    let penalty := computeSlippingWheelDriveScale t c
    force := (t.gearedDrive.forwardAccelBase - t.gearedDrive.forwardAccelSpeedCoef * linearSpeed.z) *
      c.controls.lowSpeedGateA * penalty
    let cap := materialVals.z * (if slipFlag != 0 then t.gearedDrive.forwardAccelCapWhenSlippingReverse
                                 else t.gearedDrive.forwardAccelCapReverse)
    if cap.lt force then
      force := cap
      c := markAllWheelsSlipping c
      slipped := true
  return ((force, slipped), c)

/-- `CSceneVehicleCar::ComputeGearedDriveForce(tuning, materialVals, linearSpeed, tick,
    waterActive, slipAccelMix)`. Pure in the car. -/
def computeGearedDriveForce (t : CarTuning) (car : CarState) (materialVals : BlendableVals)
    (linearSpeed : Vec3) (tick : UInt32) (waterActive : Int) (slipAccelMix : B32) : B32 := Id.run do
  let slippingAccelCurve := t.m5GetSlippingAccelFromSpeed linearSpeed.z
  let gearAccelCurve :=
    if car.engine.useLowSpeedGateB then t.m6GetRearGearAccelFromSpeed linearSpeed.z
    else t.m5GetAccelFromSpeed linearSpeed.z
  let blendedAccelCurve :=
    if car.gearedDrive.engineState == .gearShift then f0
    else (f1 - slipAccelMix) * slippingAccelCurve + gearAccelCurve * slipAccelMix
  let turboDriveOverride := if car.turbo.type != .inactive then gearAccelCurve * car.turbo.impulseScale else f0
  let rearGearMaterialSign : B32 := if car.engine.useLowSpeedGateB then flit "-1.0" else f0
  let steeringSlowdownForce :=
    t.steering.slowDownScale * fabsf car.controls.currentSteering *
      t.m5GetSteerSlowDownFromSpeed linearSpeed.z *
      (if car.engine.useLowSpeedGateB then flit "-1.0" else f1)
  let mut driveForce :=
    burnoutExitAcceleration t car tick +
      burnoutDriveFade t car tick *
        (turboDriveOverride +
          (car.controls.lowSpeedGateA * materialVals.y +
            rearGearMaterialSign * materialVals.y * car.controls.lowSpeedGateB) * blendedAccelCurve) -
      steeringSlowdownForce
  if waterActive != 0 then
    driveForce := driveForce * flit "0.5"
  if car.controls.forcedLowSpeedFriction then
    driveForce := if car.turbo.type != .inactive then gearAccelCurve * car.turbo.impulseScale else f0
  return driveForce

end Engine
end Forever
