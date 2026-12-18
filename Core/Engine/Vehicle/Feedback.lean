/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_feedback.cpp`: contact feedback,
  turbo, water response and the per-tick force pipeline (`CSceneVehicleCar::ComputeForces`).

  Every C++ member becomes a function from the car state (plus explicit tuning and item inputs)
  to the new state. Operation order is kept token for token; C++ `x - y` on binary32 is
  `subF32 x y` (the module's NaN-operand rule), other binary32 operators are the Lean ones.

  Outside state and callees:
  * The physics item (`HmsItem()`, a `CHmsItem`) is the `PhysicsItem` record, threaded with the
    car as a `World`. Its plain accessors (`GetLinearSpeed`, `SetForce`, ...) are field access.
  * `Tunings()->ActiveTuning()` is the `tuning` argument. Functions that call a tuning getter
    which changes a curve (`GetLateralContactSlowDownFromSpeed`, the legacy models) return the
    tuning too.
  * Callees defined in other modules (wheels, scene_vehicle, legacy models, dynamics item
    refresh, collision water zone, the vehicle-struct curves) are the `FeedbackCallees` record.
    The vehicle-struct feedback ramp curves are explicit arguments.
  * `CMwCmdBufferCore::Current()->Timer().GetTickTime()` is the `tick` argument.
  * `CSceneVehicleCarTurboSoundSource` is not modelled (no simulation effect).
  * `GmFunc::AsinSafe` (engine/core/gm_func.cpp) is ported here as `asinSafe`.
  * `CIsqrt` / `CIatan2` / `CIcos` / `CIasin` are `ciSqrt false` / `ciAtan2` / `ciCos` /
    `ciAsin false`; `Binary32::FromUnsignedInteger` is `u32f`.
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Tuning
import Core.Engine.Vehicle.Material
import Core.Engine.Vehicle.Math
import Core.Engine.Vehicle.Wheels

namespace Forever
namespace Engine
namespace VehicleFeedback

open CarConstants

/-! ### Items and callees -/

/-- The `CHmsItem` state the feedback pipeline reads and writes. `corpusLocalLocation` is
    `CorpusAt(0)->LocalLocation()`, `corpusLocation` is `CorpusAt(0)->GetLocation()`. The solid
    fields are `Solid()->Physical().Parameters()` (`vehicleContactFeedbackScale` and
    `linearFluidFriction`). -/
structure PhysicsItem where
  linearSpeed : Vec3 := Vec3.zero
  angularSpeed : Vec3 := Vec3.zero
  force : Vec3 := Vec3.zero
  torque : Vec3 := Vec3.zero
  corpusLocalLocation : Iso4 := zeroIso4
  corpusLocation : Iso4 := zeroIso4
  solidFeedbackScale : B32 := f0
  solidLinearFluidFriction : B32 := f0
  /-- Integration layer (Runtime/Wiring.lean): when `dyna` is `some`, the item is backed by the real
      dynamics body of corpus 0 and the view fields above are refreshed from it after every mutation
      (the callees act on the body, so local/world conversions round exactly as in C++). `solid` is
      `Solid()->Physical().Parameters()`, `collisionTree` the solid's collision tree id, `calls` the
      log of tree effects the wheel code made (`VehicleWheels.ExtCall`). -/
  dyna : Option HmsDyna := none
  solid : PhysicalParams := physicalParamsDefault
  collisionTree : Option Nat := none
  calls : Array VehicleWheels.ExtCall := #[]
  deriving Inhabited

namespace PhysicsItem

/-- Refreshes the view fields from the body. -/
def refresh (i : PhysicsItem) : PhysicsItem :=
  match i.dyna with
  | none => i
  | some d =>
    { i with linearSpeed := d.getLocalLinearSpeed, angularSpeed := d.getLocalAngularSpeed,
             force := d.getLocalForce, torque := d.currentState.torque }

/-- Applies a body mutation and refreshes the views (no-op without a body, as `mapDynas`). -/
def mapDyna (i : PhysicsItem) (f : HmsDyna → HmsDyna) : PhysicsItem :=
  match i.dyna with
  | none => i
  | some d => PhysicsItem.refresh { i with dyna := some (f d) }

/-- `HmsItem()->SetLinearSpeed(speed)`. -/
def setLinearSpeed (i : PhysicsItem) (v : Vec3) : PhysicsItem :=
  match i.dyna with
  | none => { i with linearSpeed := v }
  | some _ => i.mapDyna (·.setLocalLinearSpeed v)

end PhysicsItem

/-- The car and its physics item, threaded together. -/
structure World where
  car : CarState
  item : PhysicsItem
  deriving Inhabited

/-- `CSceneVehicleWaterZone` as used here: `SurfaceHeight()` and `AcceptsRegion(sample, lowerY,
    upperY)` with the sample given as its two components. -/
structure WaterZoneQuery where
  surfaceHeight : B32
  acceptsRegion : B32 → B32 → B32 → B32 → Bool

/-- Callees owned by other modules. Each field is named after the C++ member it stands for. The
    caller supplies implementations that match the other modules' definitions. -/
structure FeedbackCallees where
  /-- `IsGroundContact()`. -/
  isGroundContact : CarState → Bool
  /-- `IsAllWheelGroundContactId(materialId)`. -/
  isAllWheelGroundContactId : CarState → Nat → Bool
  /-- `IsGroundContactId(materialId, outPeerAxis, outPeerCorpusId)`: `some (axis, corpusId)`
      when it returns nonzero. -/
  isGroundContactId : CarState → Nat → Option (Vec3 × UInt32)
  /-- `AddVehicleCentralForce(force)`. -/
  addVehicleCentralForce : World → Vec3 → World
  /-- `AddVehicleTorque(torque)`. -/
  addVehicleTorque : World → Vec3 → World
  /-- `AddVehicleImpulse(impulse)` (the one-argument overload). -/
  addVehicleImpulse : World → Vec3 → World
  /-- `SetVehicleLinearSpeed(speed)`. -/
  setVehicleLinearSpeed : World → Vec3 → World
  /-- `SetVehicleAngularSpeed(speed)`. -/
  setVehicleAngularSpeed : World → Vec3 → World
  /-- `CreateFakeContacts()`. -/
  createFakeContacts : World → World
  /-- `IntegrateVehicle(dt)`; the caller closes over the tuning and the rest rotations. -/
  integrateVehicle : World → B32 → World
  /-- `OtherVehicleForces()` (virtual). -/
  otherVehicleForces : World → World
  /-- `ComputeForcesModel3..6`: the model number, the tuning, the world and the request; returns
      the world, the tuning and the request with its outputs. -/
  computeForcesModel : Nat → CarTuning → World → LegacyForceRequest → World × CarTuning × LegacyForceRequest
  /-- `HmsItem()->RefreshCorpusesFromSolid()`. -/
  refreshCorpusesFromSolid : World → World
  /-- `HmsItem()->GetZone(0)->WaterZone()`; `none` for a null water zone. -/
  waterZone : World → Option WaterZoneQuery
  /-- `WaterSplash(localSpeed)` (scene_vehicle). -/
  waterSplash : CarState → Vec3 → CarState
  /-- `VehicleEventValue(event)` (scene_vehicle). -/
  vehicleEventValue : CarState → VehicleEvent → UInt32
  /-- `MaterialContainer()->MaterialAt(MaterialRemapAt(materialId))`. -/
  materialAt : CarState → SurfaceMaterialId → SceneVehicleMaterial
  /-- `SSurfaceHandler::CurrentPoint()`. -/
  surfaceCurrentPoint : SurfaceHandler → Vec3
  /-- `SSimulationWheel::ClearContactCarryStamp()`. -/
  clearContactCarryStamp : SimulationWheel → SimulationWheel
  /-- `GetRouletteValue01(tickDelta, period)` (static). -/
  rouletteValue01 : UInt64 → UInt64 → B32
  /-- `GetRouletteBoostFactorFromValue01(value)` (static). -/
  rouletteBoostFactorFromValue01 : B32 → B32

/-! ### Scalar helpers -/

/-- `Binary32::FromUnsignedInteger(n)` for a `u32`. -/
def u32f (n : UInt32) : B32 := Fp.ofInt fmt32 (n.toNat : Int)

/-- `CIsqrt(x)`. -/
def cSqrt (x : B32) : B32 := ciSqrt false x

/-- `ClampZeroOne(value)` (scene_vehicle_car_internal.h). -/
def clampZeroOne (value : B32) : B32 := Id.run do
  let mut clamped := f0
  if !(value.lt f0) && !(value == f0) then
    clamped := value
    if value == value && f1.lt value then
      clamped := f1
  return clamped

/-- `ClampSymmetric(value, magnitude)` (scene_vehicle_car_internal.h). -/
def clampSymmetric (value magnitude : B32) : B32 :=
  let minimum := -magnitude
  if !(value == value) then value
  else if !(minimum.lt value) then minimum
  else if !(value.lt magnitude) then magnitude
  else value

/-- `SlopeAdherenceBlend(slope, minimumSlope, maximumSlope)` (scene_vehicle_car_internal.h). The
    angle is computed in binary64 and rounded to binary32 on assignment. -/
def slopeAdherenceBlend (slope minimumSlope maximumSlope : B32) : B32 :=
  if !(minimumSlope.le slope) then f0
  else if !(maximumSlope.ge slope) then f1
  else
    let q : B32 := subF32 slope minimumSlope / subF32 maximumSlope minimumSlope
    let angle : B32 := Fp.toB32 (Fp.toB64 q * Fp.toB64 SceneVehicleMath.pi * dlit "0.5")
    subF32 f1 (ciCos angle)

/-- `GmFunc::AsinSafe(value)` (engine/core/gm_func.cpp). -/
def asinSafe (value : B32) : B32 :=
  let limit := subF32 f1 (flit "1.0e-6")
  if value.lt (-limit) then -SceneVehicleMath.halfPi
  else if limit.lt value then SceneVehicleMath.halfPi
  else ciAsin false value

/-- `FeedbackRampContactId` (scene_vehicle_car_internal.h). -/
def feedbackRampContactId : Nat := 6

/-- `vectorEpsilonSquared` (scene_vehicle_car_internal.h). -/
def vectorEpsilonSquared : B32 := flit "1.0e-10"

/-- `ScalarEpsilon` (scene_vehicle_car_internal.h). -/
def scalarEpsilon : B32 := flit "1.0e-5"

/-- `UnsignedTickDelta(later, earlier)`. -/
def unsignedTickDelta (later earlier : UInt32) : B32 := u32f (later - earlier)

/-- `ImpactState` as its C++ enum value (None 0, Low 1, High 2). -/
def impactRank : ImpactState → Nat
  | .none => 0
  | .low => 1
  | .high => 2

/-- `impact_severity` (file-local static). -/
def impactSeverity (bucket lowThreshold highThreshold : B32) (current : ImpactState) : ImpactState :=
  if !(lowThreshold.lt bucket) then current
  else if highThreshold.lt bucket then
    (if impactRank current < 2 then .high else current)
  else if current == .none then .low
  else current

/-- `TransformDirection(transform, vector)` (scene_vehicle_car_internal.h): the element order is
    the one of that inline helper. -/
def transformDirectionLocal (t : Iso4) (v : Vec3) : Vec3 :=
  let m := t.rotation
  ⟨m.element .X .X * v.x + m.element .X .Y * v.y + m.element .X .Z * v.z,
   m.element .Y .X * v.x + m.element .Y .Y * v.y + m.element .Y .Z * v.z,
   m.element .Z .X * v.x + m.element .Z .Y * v.y + m.element .Z .Z * v.z⟩

/-- `TransformPoint(transform, point)`. -/
def transformPointLocal (t : Iso4) (p : Vec3) : Vec3 :=
  let r := transformDirectionLocal t p
  ⟨r.x + t.translation.x, r.y + t.translation.y, r.z + t.translation.z⟩

/-! ### Car helpers -/

/-- The `frameHistory.physicsCurrent` update. -/
def modCur (c : CarState) (f : VehicleCarState → VehicleCarState) : CarState :=
  { c with frameHistory := { c.frameHistory with physicsCurrent := f c.frameHistory.physicsCurrent } }

/-- Update of `physicsCurrent.base` (the `CSceneVehicle::SVehicleState` part). -/
def modCurBase (c : CarState) (f : VehicleState → VehicleState) : CarState :=
  modCur c (fun v => { v with base := f v.base })

def withContacts (c : CarState) (f : ContactsState → ContactsState) : CarState :=
  { c with contacts := f c.contacts }

def withControls (c : CarState) (f : Controls → Controls) : CarState :=
  { c with controls := f c.controls }

def withFeedback (c : CarState) (f : FeedbackState → FeedbackState) : CarState :=
  { c with feedback := f c.feedback }

def withTurbo (c : CarState) (f : TurboState → TurboState) : CarState :=
  { c with turbo := f c.turbo }

def withAirControl (c : CarState) (f : AirControlState → AirControlState) : CarState :=
  { c with airControl := f c.airControl }

def withGearedDriveS (c : CarState) (f : GearedDriveState → GearedDriveState) : CarState :=
  { c with gearedDrive := f c.gearedDrive }

def withItem (w : World) (f : PhysicsItem → PhysicsItem) : World :=
  { w with item := f w.item }

/-- `SetZeroDynamics()`: the item's speeds, force and torque are zeroed. -/
def setZeroDynamics (w : World) : World :=
  match w.item.dyna with
  | none =>
    withItem w fun i => { i with linearSpeed := Vec3.zero, angularSpeed := Vec3.zero, force := Vec3.zero, torque := Vec3.zero }
  | some _ =>
    withItem w fun i =>
      (((i.mapDyna (·.setLocalLinearSpeed Vec3.zero)).mapDyna (·.setLocalAngularSpeed Vec3.zero)).mapDyna
        (·.setLocalForce Vec3.zero)).mapDyna (·.setLocalTorque Vec3.zero)

/-- `UpdateBodyContactSnapshot()`. -/
def updateBodyContactSnapshot (car : CarState) : CarState := Id.run do
  let mut c := car
  if c.contacts.bodyContactCount == 0 then
    return modCur c fun v => { v with hasBodyContact := false, bodyContactVerticalAngle := f0, bodyContactHorizontalAngle := f0 }
  let normalLenSq := SceneVehicleMath.lengthSquared c.contacts.bodyContactNormalSum
  if normalLenSq.gt vectorEpsilonSquared then
    c := withContacts c fun k => { k with bodyContactNormalSum := SceneVehicleMath.scale k.bodyContactNormalSum (f1 / cSqrt normalLenSq) }
  c := withContacts c fun k => { k with bodyContactNormalSum := SceneVehicleMath.scale k.bodyContactNormalSum (-f1) }
  let invCount := f1 / u32f c.contacts.bodyContactCount
  c := withContacts c fun k => { k with bodyContactPointSum := SceneVehicleMath.scale k.bodyContactPointSum invCount }
  let n := c.contacts.bodyContactNormalSum
  let mut horizontal : Vec3 := ⟨n.x, n.y, f0⟩
  let horizontalLenSq := horizontal.x * horizontal.x + horizontal.y * horizontal.y
  if horizontalLenSq.gt vectorEpsilonSquared then
    horizontal := SceneVehicleMath.scale horizontal (f1 / cSqrt horizontalLenSq)
  let horizontalAngle := (ciAtan2 horizontal.x.abs (-horizontal.y)).abs / SceneVehicleMath.pi
  let mut vertical : Vec3 := ⟨f0, n.y, n.z⟩
  let verticalLenSq := vertical.y * vertical.y + vertical.z * vertical.z
  if verticalLenSq.gt vectorEpsilonSquared then
    vertical := SceneVehicleMath.scale vertical (f1 / cSqrt verticalLenSq)
  let verticalAngle := (ciAtan2 vertical.z.abs (-vertical.y)).abs / SceneVehicleMath.pi
  return modCur c fun v => { v with bodyContactHorizontalAngle := horizontalAngle, bodyContactVerticalAngle := verticalAngle, bodyContactZPositive := f0.lt vertical.z, hasBodyContact := true }

/-- `ResetContactAccumulators()`. -/
def resetContactAccumulators (car : CarState) : CarState :=
  withContacts car fun k => { k with wheelContactCount := 0, bodyContactCount := 0, bodyContactPointSum := Vec3.zero, bodyContactNormalSum := Vec3.zero }

/-- `UpdateWheelSnapshot(wheel)`; the corpus isometry is the physics snapshot's `corpusIso`. -/
def updateWheelSnapshot (cb : FeedbackCallees) (car : CarState) (wheel : SimulationWheel) :
    SimulationWheel := Id.run do
  let mut w := { wheel with previousPhysicsState := wheel.currentPhysicsState }
  let rt := w.realTimeState
  let mut s := w.currentPhysicsState
  s := { s with damperAbsorb := rt.damperAbsorb, wheelSpinAngle := rt.wheelSpinAngle, currentVisualSteerAngle := rt.currentVisualSteerAngle, contactMaterial := rt.contactMaterial, contactPresent := rt.contactPresent, slipping := rt.slipping }
  let local0 := cb.surfaceCurrentPoint w.surfaceHandler
  s := { s with localSurfacePoint := { local0 with y := subF32 local0.y w.rollingRadius } }
  s := { s with worldSurfacePoint := transformPointLocal car.frameHistory.physicsCurrent.base.corpusIso s.localSurfacePoint }
  s := { s with visualRotation := rt.visualRotation, rejectedNormalContact := rt.rejectedNormalContact, rejectedNormalContactPoint := rt.rejectedNormalContactPoint }
  return { w with currentPhysicsState := s }

/-- `UpdateMaterialFeedback()`. -/
def updateMaterialFeedback (cb : FeedbackCallees) (car : CarState) : CarState := Id.run do
  let material := cb.materialAt car car.contacts.lastWheelContactMaterial
  let absForwardSpeed := car.frameHistory.physicsCurrent.base.forwardSpeed.abs
  let mut depth := f0
  if car.airControl.refreshMemory then
    let scaledDepth := material.fakeContactSpeedScale * absForwardSpeed
    depth := material.fakeContactDepthMax
    if !(depth.lt scaledDepth) then
      depth := scaledDepth
  let intensityTarget := material.feedbackScale * depth
  let mut cappedIntensity := flit "0.15"
  if intensityTarget.lt cappedIntensity then
    cappedIntensity := intensityTarget
  let speedTarget := absForwardSpeed / material.feedbackSpeedDivisor
  let cur := car.frameHistory.physicsCurrent
  let feedbackSpeed := smoothValue cur.base.materialFeedbackSpeed speedTarget (flit "0.5")
  let feedbackIntensity := smoothValue cur.base.materialFeedbackIntensity cappedIntensity (flit "0.05")
  let k := car.contacts
  let mut c := car
  c := modCurBase c fun b => { b with materialFeedbackSpeed := feedbackSpeed, materialFeedbackIntensity := feedbackIntensity }
  if impactRank k.bodyImpactState ≥ 2 ||
      (impactRank k.frontWheelImpactState ≥ 2 && k.rearWheelImpactState != .none) then
    let speed := if (flit "2.0").le feedbackSpeed then feedbackSpeed else flit "2.0"
    let intensity := if f1.le feedbackIntensity then feedbackIntensity else f1
    return modCurBase c fun b => { b with materialFeedbackSpeed := speed, materialFeedbackIntensity := intensity }
  if k.bodyImpactState == .none && (k.frontWheelImpactState == .none || k.rearWheelImpactState == .none) then
    return c
  let speed := if (flit "4.0").le feedbackSpeed then feedbackSpeed else flit "4.0"
  let intensity := if (flit "0.66").le feedbackIntensity then feedbackIntensity else flit "0.66"
  return modCurBase c fun b => { b with materialFeedbackSpeed := speed, materialFeedbackIntensity := intensity }

/-- `AfterContacts()`. -/
def afterContacts (cb : FeedbackCallees) (w : World) : CarState := Id.run do
  let mut c := { w.car with frameHistory := { w.car.frameHistory with physicsPrevious := w.car.frameHistory.physicsCurrent } }
  for i in [0:c.wheels.size] do
    c := c.setWheel i { c.wheels[i]! with previousPhysicsState := c.wheels[i]!.currentPhysicsState }
  let linearSpeed := w.item.linearSpeed
  let engineInputMemory := c.engine.engineInputMemory
  let turboActive : UInt32 := if c.turbo.type != .inactive then 1 else 0
  let wheelOverride : UInt32 := if c.gearedDrive.wheelSpeedOverrideActive then 1 else 0
  let corpusIso := w.item.corpusLocalLocation
  let localLinearSpeed := transformDirectionLocal corpusIso linearSpeed
  let event0 := cb.vehicleEventValue c .none
  let splashCounter := cb.vehicleEventValue c .waterSplash
  c := modCur c fun v =>
    { v with engineInputMemory := engineInputMemory, base := { v.base with forwardSpeed := linearSpeed.z, sideSpeed := linearSpeed.x, turboActive := turboActive, turboProgressRatio := c.turbo.progressRatio, corpusIso := corpusIso, vehicleEvent0Value := event0, waterSplashEventCounter := splashCounter, localLinearSpeed := localLinearSpeed, wheelSpeedOverrideActive := wheelOverride, surfaceFeedbackAccumulator := c.feedback.surfaceAccumulator, steeringControl := c.controls.steeringControl, lowSpeedGateB := c.controls.lowSpeedGateB, lowSpeedGateA := c.controls.lowSpeedGateA, feedbackSideSpringValue := c.feedback.sideSpring.value, feedbackForwardSpringValue := c.feedback.forwardSpring.value, feedbackRamp1 := c.feedback.ramp1, feedbackRamp0 := c.feedback.ramp0 } }
  c := modCur c fun v => { v with airControlRefreshMemory := c.airControl.refreshMemory, engineControlState := c.gearedDrive.engineState, shiftDirection := c.gearedDrive.shiftDirection }
  c := updateBodyContactSnapshot c
  c := modCur c fun v => { v with hasWheelContact := c.contacts.wheelContactCount != 0, noGroundFrictionGuard := c.controls.noGroundFrictionGuard }
  c := resetContactAccumulators c
  for i in [0:c.wheels.size] do
    c := c.setWheel i (updateWheelSnapshot cb c c.wheels[i]!)
  return updateMaterialFeedback cb c

/-- `ComputeVehicleGroundMaterialVals(out, hasMaterial)`. -/
def computeVehicleGroundMaterialVals (cb : FeedbackCallees) (car : CarState) :
    BlendableVals × Bool := Id.run do
  let mut out : BlendableVals := {}
  let mut contactCount : UInt32 := 0
  let mut hasMaterial := false
  for wheel in car.wheels do
    if !wheel.realTimeState.contactPresent then
      continue
    let firstWheel := car.wheels[0]!
    let material := cb.materialAt car firstWheel.realTimeState.contactMaterial
    contactCount := contactCount + 1
    out := { x := out.x + material.blendableVals.x, y := out.y + material.blendableVals.y, z := out.z + material.blendableVals.z, w := out.w + material.blendableVals.w }
    hasMaterial := true
  if contactCount != 0 then
    let invCount := f1 / u32f contactCount
    out := { x := out.x * invCount, y := out.y * invCount, z := out.z * invCount, w := out.w * invCount }
  return (out, hasMaterial)

/-- `GetSlopeAdherence(normal, outFirst, outSecond)`. -/
def getSlopeAdherence (tuning : CarTuning) (normal : Vec3) (outFirst outSecond : B32) :
    B32 × B32 :=
  let lenSq := normal.y * normal.y + normal.x * normal.x + normal.z * normal.z
  if !((flit "1.0e-10").lt lenSq) then
    (outFirst, outSecond)
  else
    let len := cSqrt lenSq
    let slope := (fromDouble (Fp.toB64 normal.y / Fp.toB64 len)).abs
    let first := slopeAdherenceBlend slope tuning.bodyAirResponse.slopeAdherence1Min
      tuning.bodyAirResponse.slopeAdherence1Max
    let second := slopeAdherenceBlend slope tuning.bodyAirResponse.slopeAdherence2Min
      tuning.bodyAirResponse.slopeAdherence2Max
    (first, second)

/-- `ApplyFrictionForces(speed)`. The lateral contact slow-down getter may change the tuning
    curve, so the tuning is returned too. -/
def applyFrictionForces (cb : FeedbackCallees) (tuning : CarTuning) (w0 : World) (speed : Vec3)
    (tick : UInt32) : World × CarTuning := Id.run do
  let mut w := w0
  let mut t := tuning
  let slipLike := tuning.handlingModel == .slipResponse || tuning.handlingModel == .gearedDrive
  if slipLike && w.car.controls.noGroundFrictionGuard && !(cb.isGroundContact w.car) then
    return (w, t)
  let gateSpeed := if !w.car.engine.useLowSpeedGateB then w.car.controls.lowSpeedGateA
                   else w.car.controls.lowSpeedGateB
  if gateSpeed.lt (flit "1.0e-5") || w.car.controls.forcedLowSpeedFriction then
    let lenSq := speed.y * speed.y + speed.x * speed.x + speed.z * speed.z
    if (flit "1.0e-10").lt lenSq then
      let speedLen := cSqrt lenSq
      let invLen := f1 / speedLen
      let mut force : Vec3 := ⟨invLen * speed.x, speed.y * invLen, invLen * speed.z⟩
      let frictionScale := -tuning.lowSpeedFrictionMagnitude
      force := ⟨frictionScale * force.x, force.y * frictionScale, frictionScale * force.z⟩
      if !w.car.controls.forcedLowSpeedFriction then
        let dampingScale := -tuning.lowSpeedLinearDamping
        let damping : Vec3 := ⟨speed.x * dampingScale, speed.y * dampingScale,
                               dampingScale * speed.z⟩
        force := ⟨damping.x + force.x, damping.y + force.y, damping.z + force.z⟩
      w := cb.addVehicleCentralForce w force
  if tuning.handlingModel.code < 4 then
    if w.car.contacts.lateralSlowDownContactActive then
      let (slow, t') := CarTuning.getLateralContactSlowDownFromSpeed t speed.z
      t := t'
      let s := -slow
      w := cb.addVehicleCentralForce w ⟨speed.x * s, speed.y * s, s * speed.z⟩
    return (w, t)
  if w.car.contacts.lateralSlowDownContactActive then
    w := { w with car := withContacts w.car fun k => { k with lateralSlowDownLastTick := tick } }
  if w.car.contacts.lateralSlowDownLastTick ≤ tick then
    let elapsed := tick - w.car.contacts.lateralSlowDownLastTick
    if elapsed < tuning.slipResponse.lateralSlowDownTickWindow then
      let speedSq := speed.y * speed.y + speed.x * speed.x + speed.z * speed.z
      let speedLen := cSqrt speedSq
      if (flit "1.0e-5").lt speedLen then
        let invLen := f1 / speedLen
        let unit : Vec3 := ⟨speed.x * invLen, speed.y * invLen, invLen * speed.z⟩
        let s := -(CarTuning.m5GetLateralContactSlowDownFromSpeed t speedLen)
        w := cb.addVehicleCentralForce w ⟨s * unit.x, unit.y * s, s * unit.z⟩
  return (w, t)

/-- `ComputeAirControl(angularSpeed, tick, isGroundContact, resetMemory)`. -/
def computeAirControl (cb : FeedbackCallees) (tuning : CarTuning) (w0 : World) (angularSpeed : Vec3)
    (tick : UInt32) (isGroundContact resetMemory : Bool) : World := Id.run do
  let mut w := w0
  let slipLike := tuning.handlingModel == .slipResponse || tuning.handlingModel == .gearedDrive
  if slipLike && w.car.controls.noGroundFrictionGuard then
    return w
  let mut torque : Vec3 := ⟨-angularSpeed.x, -angularSpeed.y, -angularSpeed.z⟩
  if resetMemory then
    w := { w with car := withAirControl w.car fun a => { a with memoryTick := tick } }
  if resetMemory || w.car.airControl.refreshMemory then
    w := { w with car := withAirControl w.car fun a => { a with memoryAngular := angularSpeed } }
  else if (tick - w.car.airControl.memoryTick) < tuning.bodyAirResponse.airControlMemoryTickWindow then
    let mut target := angularSpeed
    let mut strong := false
    let mut mem := w.car.airControl.memoryAngular
    let steer := w.car.controls.steeringControl
    if ((flit "1.0e-5").lt steer && mem.y.lt f0) || (steer.lt (-(flit "1.0e-5")) && f0.lt mem.y) then
      let absY := angularSpeed.y.abs
      if tuning.bodyAirResponse.airControlYSwitchThreshold.lt absY then
        strong := true
        mem := { mem with y := angularSpeed.y }
    else
      if !((flit "1.0e-5").lt steer) || !(f0.lt mem.y) then
        if steer.lt (-(flit "1.0e-5")) && mem.y.lt f0 then
          strong := true
      else
        strong := true
      mem := { mem with y := angularSpeed.y }
    target := { target with y := mem.y }
    if slipLike then
      let targetX : B32 :=
        if (flit "1.0e-5").lt w.car.controls.lowSpeedGateB && f0.lt mem.x then f0
        else angularSpeed.x
      mem := { mem with x := targetX }
      target := { target with x := mem.x }
    if strong then
      torque := ⟨torque.x * flit "3.0", torque.y * flit "3.0", flit "3.0" * torque.z⟩
    if !isGroundContact then
      let zScale := CarTuning.evaluateCurve tuning.bodyAirResponse.airControlZScaleCurve
        angularSpeed.z.abs
      torque := { torque with z := torque.z * zScale }
    w := { w with car := withAirControl w.car fun a => { a with memoryAngular := mem } }
    w := cb.setVehicleAngularSpeed w target
  if !isGroundContact then
    let torqueXYLenSq := torque.x * torque.x + torque.y * torque.y
    let torqueLenSq := torque.z * torque.z + torqueXYLenSq
    let torqueLen := cSqrt torqueLenSq
    if torqueLen.ge (flit "1.0e-5") then
      let invLen := f1 / torqueLen
      let unit : Vec3 := ⟨invLen * torque.x, invLen * torque.y, invLen * torque.z⟩
      let quadraticTerm0 := tuning.bodyAirResponse.airTorqueQuadraticCoef * torqueLen
      let quadraticTerm := quadraticTerm0 * torqueLen
      let linearTerm := torqueLen * tuning.bodyAirResponse.airTorqueLinearCoef
      let torqueMagnitude := quadraticTerm + linearTerm
      let airTorque : Vec3 := ⟨torqueMagnitude * unit.x, unit.y * torqueMagnitude,
                               torqueMagnitude * unit.z⟩
      w := cb.addVehicleTorque w airTorque
  return w

/-- `ApplyWaterSplashImpulse(tuning, iso, localSpeed, curveInput)`. -/
def applyWaterSplashImpulse (cb : FeedbackCallees) (tuning : CarTuning) (w : World) (iso : Iso4)
    (localSpeed : Vec3) (curveInput : B32) : World :=
  let verticalScale := CarTuning.evaluateCurve tuning.water.splashVerticalImpulseCurve curveInput
  let horizontalScale := CarTuning.evaluateCurve tuning.water.splashHorizontalImpulseCurve curveInput
  let impulse0 : Vec3 := ⟨(-horizontalScale) * localSpeed.x, (-verticalScale) * localSpeed.y,
                          (-horizontalScale) * localSpeed.z⟩
  let impulse := GmMath.transformDirectionTranspose iso.rotation impulse0
  let car := cb.waterSplash w.car localSpeed
  cb.addVehicleImpulse { w with car := car } impulse

/-- `ApplyWaterForces(forceToSubtract)`: returns the world and whether the water branch applied. -/
def applyWaterForces (cb : FeedbackCallees) (tuning : CarTuning) (w : World)
    (forceToSubtract : Vec3) : World × Bool := Id.run do
  let iso := w.item.corpusLocation
  let worldBox := BoxAligned.setMult w.car.vehicle.water.boxLocal iso
  let sample0 := worldBox.center.x
  let sample1 := worldBox.center.z
  let halfY := worldBox.halfExtents.y.abs
  let lowerY := subF32 worldBox.center.y halfY
  let upperY := worldBox.center.y + halfY
  let some zone := cb.waterZone w | return (w, false)
  if !(zone.acceptsRegion sample0 sample1 lowerY upperY) then
    return (w, false)
  let depth := subF32 zone.surfaceHeight lowerY
  if !(depth.gt (flit "0.5")) then
    return (w, false)
  let linearSpeedWorld := w.item.linearSpeed
  let localSpeed := GmMath.transformDirection iso.rotation linearSpeedWorld
  let horizontalSpeedSq := localSpeed.x * localSpeed.x + localSpeed.z * localSpeed.z
  let mut w' := w
  if !w.car.airControl.refreshMemory && depth.lt (flit "0.9") &&
      (subF32 zone.surfaceHeight upperY).lt f0 && localSpeed.y.lt (-(flit "1.0e-5")) then
    let horizontalThreshold := tuning.water.splashHorizontalSpeedThreshold
    if horizontalSpeedSq.gt (horizontalThreshold * horizontalThreshold) then
      let horizontalSpeed := cSqrt horizontalSpeedSq
      let splashCurveInput := (-horizontalSpeed) / localSpeed.y
      if !(splashCurveInput == splashCurveInput) then
        return (w', false)
      if !(splashCurveInput.lt f0) then
        w' := applyWaterSplashImpulse cb tuning w' iso localSpeed splashCurveInput
        return (w', false)
    else
      let totalThreshold := tuning.water.splashTotalSpeedThreshold
      if (SceneVehicleMath.lengthSquared linearSpeedWorld).gt (totalThreshold * totalThreshold) then
        w' := applyWaterSplashImpulse cb tuning w' iso localSpeed f0
        return (w', false)
  let mut waterDrag : Vec3 := Vec3.zero
  let speedLen := cSqrt (SceneVehicleMath.lengthSquared linearSpeedWorld)
  if (flit "1.0e-5").lt speedLen then
    let dragScale := -(CarTuning.getWaterFrictionFromSpeed tuning speedLen)
    waterDrag := SceneVehicleMath.scale linearSpeedWorld dragScale
  let angularSpeed := w'.item.angularSpeed
  let angularLinearScale := -tuning.water.angularLinearDamping
  let torque0 := SceneVehicleMath.scale angularSpeed angularLinearScale
  let angularSpeedLen := cSqrt (SceneVehicleMath.lengthSquared angularSpeed)
  let torque := SceneVehicleMath.add torque0
    (SceneVehicleMath.scale angularSpeed ((-angularSpeedLen) * tuning.water.angularSpeedDamping))
  let buoyancy0 : Vec3 := ⟨f0, -tuning.water.buoyancyForce, f0⟩
  let buoyancy := GmMath.transformDirectionTranspose iso.rotation buoyancy0
  let centralForce := SceneVehicleMath.subtract (SceneVehicleMath.add buoyancy waterDrag)
    forceToSubtract
  w' := cb.addVehicleCentralForce w' centralForce
  w' := cb.addVehicleTorque w' torque
  return (w', true)

/-- `UpdateDynaParamsForGroundContact(tuning, isGroundContact)`. -/
def updateDynaParamsForGroundContact (cb : FeedbackCallees) (tuning : CarTuning) (w : World)
    (isGroundContact : Bool) : World :=
  let feedbackScale := if isGroundContact then tuning.bodyAirResponse.groundedSolidFeedback1
                       else tuning.bodyAirResponse.airborneSolidFeedback1
  let fluidFriction := if isGroundContact then f0
                       else tuning.bodyAirResponse.airborneSolidFeedback0
  let w' := withItem w fun i => { i with solidFeedbackScale := feedbackScale, solidLinearFluidFriction := fluidFriction }
  cb.refreshCorpusesFromSolid w'

/-- `ClampLinearSpeed(linearSpeed)`: returns the clamped speed and the world. -/
def clampLinearSpeed (cb : FeedbackCallees) (w : World) (linearSpeed : Vec3) : Vec3 × World :=
  let cap := w.car.linearSpeedCap
  let capSq := cap * cap
  let speedXY := linearSpeed.y * linearSpeed.y + linearSpeed.x * linearSpeed.x
  let speedSq := linearSpeed.z * linearSpeed.z + speedXY
  if capSq.lt speedSq && capSq.gt vectorEpsilonSquared then
    let speedLen := cSqrt speedSq
    let scaleValue := Fp.toB32 (Fp.toB64 cap / Fp.toB64 speedLen)
    let clamped : Vec3 := ⟨scaleValue * linearSpeed.x, linearSpeed.y * scaleValue,
                           scaleValue * linearSpeed.z⟩
    (clamped, cb.setVehicleLinearSpeed w clamped)
  else
    (linearSpeed, w)

/-- `ComputeVisualSteerYaw(tuning, linearSpeed)`. -/
def computeVisualSteerYaw (tuning : CarTuning) (car : CarState) (linearSpeed : Vec3) : B32 :=
  let absSpeedZ := linearSpeed.z.abs
  let denom := absSpeedZ * tuning.visual.wheelSpeedScale + tuning.visual.wheelSpeedBase
  let asinValue := if !(denom.lt scalarEpsilon) then asinSafe (f1 / denom) else f0
  (-car.controls.currentSteering) * asinValue

/-- `ComputeSelectedHandlingForces`: the model is chosen by the handling model. -/
def computeSelectedHandlingForces (cb : FeedbackCallees) (tuning : CarTuning) (w : World)
    (request : LegacyForceRequest) : World × CarTuning × LegacyForceRequest :=
  let model : Nat :=
    match tuning.handlingModel with
    | .radiusSteering => 4
    | .slipResponse => 5
    | .gearedDrive => 6
    | _ => 3
  cb.computeForcesModel model tuning w request

/-- `ScanWheelSideSpeedKillContacts(hasSideSpeedKillContact)`: returns (hasAnyContact,
    hasSideSpeedKillContact). -/
def scanWheelSideSpeedKillContacts (car : CarState) : Bool × Bool := Id.run do
  let mut hasAny := false
  let mut hasSide := false
  for wheel in car.wheels do
    if wheel.realTimeState.contactPresent then
      hasAny := true
      if wheel.killsLateralSpeedOnContact then
        hasSide := true
  return (hasAny, hasSide)

/-- `UpdateLowSpeedFeedback(tuning, hasAnyContact)`. -/
def updateLowSpeedFeedback (tuning : CarTuning) (car : CarState) (hasAnyContact : Bool) : CarState :=
  if hasAnyContact then
    let gateTerm := (-car.controls.lowSpeedGateB) * car.engine.lowSpeedFeedbackGateScale
    let frictionTerm := tuning.lowSpeedFrictionMagnitude * car.engine.lowSpeedFeedbackFrictionScale
    { car with engine := { car.engine with lowSpeedFeedbackForce := subF32 gateTerm frictionTerm } }
  else
    car

/-- `KillSideSpeedForTaggedContact(tuning, hasSideSpeedKillContact, linearSpeed)`. -/
def killSideSpeedForTaggedContact (cb : FeedbackCallees) (tuning : CarTuning) (w : World)
    (hasSideSpeedKillContact : Bool) (linearSpeed : Vec3) : Vec3 × World :=
  let lateral := tuning.gearedDrive.lateralForceScale
  if hasSideSpeedKillContact && lateral == lateral && f0.gt lateral then
    let speed : Vec3 := { linearSpeed with x := f0 }
    (speed, cb.setVehicleLinearSpeed w speed)
  else
    (linearSpeed, w)

/-- `ApplySpecialContactResponse(tuning, currentForce, tick, isGroundContact)`. -/
def applySpecialContactResponse (cb : FeedbackCallees) (tuning : CarTuning) (w : World)
    (currentForce : Vec3) (tick : UInt32) (isGroundContact : Bool) : World :=
  if !(w.car.controls.specialContactResponseGate.gt scalarEpsilon) then
    w
  else
    match w.car.controls.specialContactResponseMode with
    | .impulseFromForce =>
      if isGroundContact && w.car.contacts.specialContactImpulseCooldownUntil < tick then
        let impulse0 : Vec3 := ⟨-currentForce.x, -currentForce.y, -currentForce.z⟩
        let lenSq := SceneVehicleMath.lengthSquared impulse0
        let impulse1 := if lenSq.gt vectorEpsilonSquared then
          SceneVehicleMath.scale impulse0 (f1 / cSqrt lenSq) else impulse0
        let impulse := SceneVehicleMath.scale impulse1
          tuning.contactResponse.specialContactImpulseMagnitude
        let w' := cb.addVehicleImpulse w impulse
        { w' with car := withContacts w'.car fun k => { k with specialContactImpulseCooldownUntil := tick + 100 } }
      else
        w
    | .solidFeedback =>
      let w' := withItem w fun i => { i with solidFeedbackScale := tuning.contactResponse.specialSolidFeedbackValue }
      cb.refreshCorpusesFromSolid w'
    | .turbo =>
      { w with car := withTurbo w.car fun t => { t with type := .direct, impulseScale := tuning.turbo.impulseScaleA } }
    | .none => w

/-- `UpdateImpactStates(tuning)`. -/
def updateImpactStates (tuning : CarTuning) (car : CarState) : CarState := Id.run do
  let k := car.contacts
  let front := impactSeverity k.frontWheelImpactBucket
    tuning.contactResponse.wheelImpactFeedbackLowThreshold
    tuning.contactResponse.wheelImpactFeedbackHighThreshold k.frontWheelImpactState
  let rear := impactSeverity k.rearWheelImpactBucket
    tuning.contactResponse.wheelImpactFeedbackLowThreshold
    tuning.contactResponse.wheelImpactFeedbackHighThreshold k.rearWheelImpactState
  let body := impactSeverity k.bodyImpactBucket
    tuning.contactResponse.bodyImpactFeedbackLowThreshold
    tuning.contactResponse.bodyImpactFeedbackHighThreshold k.bodyImpactState
  let mut k' := { k with frontWheelImpactState := front, rearWheelImpactState := rear, bodyImpactState := body }
  if impactRank k'.peakRearWheelImpactState < impactRank k'.rearWheelImpactState then
    k' := { k' with peakRearWheelImpactState := k'.rearWheelImpactState, peakWheelImpactMaterial := k'.lastWheelContactMaterial }
  if impactRank k'.peakFrontWheelImpactState < impactRank k'.frontWheelImpactState then
    k' := { k' with peakFrontWheelImpactState := k'.frontWheelImpactState, peakWheelImpactMaterial := k'.lastWheelContactMaterial }
  if impactRank k'.peakBodyImpactState < impactRank k'.bodyImpactState then
    k' := { k' with peakBodyImpactState := k'.bodyImpactState, peakBodyImpactMaterial := k'.lastBodyContactMaterial }
  { car with contacts := k' }

/-- `EnableTurbo(tick, duration, impulseScale, nextTurboType, sourceCorpusIdValue)`. The turbo
    sound source is not modelled. -/
def enableTurbo (cb : FeedbackCallees) (car : CarState) (tick duration : UInt32)
    (impulseScale : B32) (nextTurboType : TurboType) (sourceCorpusIdValue : UInt32) : CarState := Id.run do
  let sourceCorpusId : HmsCorpusId := ⟨sourceCorpusIdValue⟩
  let mut t := car.turbo
  if t.type != nextTurboType then
    t := { t with startTick := tick, sourceCorpusId := {} }
  if nextTurboType == .direct then
    t := { t with impulseScale := impulseScale }
  else if nextTurboType == .roulette && t.sourceCorpusId != sourceCorpusId then
    let phase := cb.rouletteValue01 (tick - t.rouletteTickOrigin).toUInt64 turboRoulettePeriodMs
    t := { t with type2Phase := phase, impulseScale := cb.rouletteBoostFactorFromValue01 phase * impulseScale, sourceCorpusId := sourceCorpusId }
  t := { t with endTick := tick + duration, type := nextTurboType }
  { car with turbo := t }

/-- `ProcessTurboContacts(tuning, tick)`. -/
def processTurboContacts (cb : FeedbackCallees) (tuning : CarTuning) (w : World) (tick : UInt32) :
    World := Id.run do
  let mut w := w
  if let some (axis, cid) := cb.isGroundContactId w.car 7 then
    w := { w with car := enableTurbo cb w.car tick tuning.turbo.durationA (tuning.turbo.impulseScaleA * axis.z) .direct cid }
  if let some (axis, cid) := cb.isGroundContactId w.car 0x1a then
    w := { w with car := enableTurbo cb w.car tick tuning.turbo.durationB (tuning.turbo.impulseScaleB * axis.z) .direct cid }
  if let some (axis, cid) := cb.isGroundContactId w.car 0x1e then
    w := { w with car := enableTurbo cb w.car tick tuning.turbo.durationA (tuning.turbo.impulseScaleA * axis.z) .roulette cid }
  if (cb.isGroundContactId w.car 0x1d).isSome then
    w := { w with car := withControls w.car fun k => { k with forcedLowSpeedFriction := true } }
  return w

/-- `UpdateTurbo(tick)`. -/
def updateTurbo (car : CarState) (tick : UInt32) : CarState :=
  let t0 := car.turbo
  let t1 := if t0.type != .inactive && tick > t0.endTick then { t0 with type := .inactive } else t0
  if t1.type != .inactive then
    let elapsed := unsignedTickDelta tick t1.startTick
    let duration := unsignedTickDelta t1.endTick t1.startTick
    { car with turbo := { t1 with progressRatio := elapsed / duration } }
  else
    { car with turbo := { t1 with progressRatio := f0 } }

/-- `UpdateFeedbackSpringAxis(spring, dt, savedForceAxis, savedImpulseAxis, invertDrive)`. -/
def updateFeedbackSpringAxis (fb : FeedbackState) (spring : Spring) (dt savedForceAxis
    savedImpulseAxis : B32) (invertDrive : Bool) : Spring :=
  let integrated := spring.integrate dt
  let unclampedSpringDrive :=
    if invertDrive then subF32 ((-savedForceAxis) * dt) savedImpulseAxis
    else savedForceAxis * dt + savedImpulseAxis
  let springDrive := clampSymmetric unclampedSpringDrive fb.springDriveLimit
  let springDelta := (springDrive / fb.springDriveLimit) * fb.springVelocityLimit
  let newValue := clampSymmetric integrated.value fb.springValueLimit
  let newVelocity := clampSymmetric (integrated.velocity + springDelta) fb.springVelocityLimit
  { integrated with value := newValue, velocity := newVelocity }

/-- `UpdateFeedbackTail(tuning, dt, linearSpeed, savedForce, savedImpulse, surfaceFeedback)`.
    The ramp curves are the vehicle struct's `FeedbackRamp0Curve()` and `FeedbackRamp1Curve()`. -/
def updateFeedbackTail (cb : FeedbackCallees) (tuning : CarTuning) (w : World) (dt : B32)
    (linearSpeed savedForce savedImpulse : Vec3) (surfaceFeedback : B32)
    (ramp0Curve ramp1Curve : FuncKeysReal) : World := Id.run do
  let forceScale := f1 / tuning.feedback.forceDivisor
  let sf := w.item.force
  let scaled : Vec3 := ⟨forceScale * sf.x, forceScale * sf.y, forceScale * sf.z⟩
  let mut car := withGearedDriveS w.car fun g => { g with scaledCurrentForce := scaled }
  let surfaceCurveValue := CarTuning.evaluateCurve tuning.feedback.surfaceCurve surfaceFeedback
  let feedbackRate := surfaceCurveValue + tuning.feedback.surfaceBaseRate
  let unclampedSurfaceFeedback := feedbackRate * dt + car.feedback.surfaceAccumulator
  car := withFeedback car fun fb => { fb with surfaceAccumulator := clampZeroOne unclampedSurfaceFeedback }
  let sideSpring := updateFeedbackSpringAxis car.feedback car.feedback.sideSpring dt
    savedForce.x savedImpulse.x false
  let forwardSpring := updateFeedbackSpringAxis car.feedback car.feedback.forwardSpring dt
    savedForce.z savedImpulse.z true
  car := withFeedback car fun fb => { fb with sideSpring := sideSpring, forwardSpring := forwardSpring }
  let contactRampDirection : B32 :=
    if cb.isAllWheelGroundContactId car feedbackRampContactId then f1 else -f1
  let curveInput := (linearSpeed.z * SceneVehicleMath.speedKilometersPerHourScale).abs
  let ramp0 := (ramp0Curve.getValue curveInput 0).1
  car := withFeedback car fun fb => { fb with ramp0 := clampZeroOne (fb.ramp0 + ramp0 * dt * contactRampDirection) }
  let ramp1 := (ramp1Curve.getValue curveInput 0).1
  car := withFeedback car fun fb => { fb with ramp1 := clampZeroOne (fb.ramp1 + ramp1 * dt * contactRampDirection) }
  return { w with car := car }

/-- The per-wheel part of `ClearWheelContactScratch()`. -/
def clearWheelContactScratchWheel (cb : FeedbackCallees) (wheel : SimulationWheel) : SimulationWheel :=
  let rt := { wheel.realTimeState with contactPresent := false, contactNormalSampleCount := 0, latestContactPoint := Vec3.zero, accumulatedContactNormal := Vec3.zero }
  let cleared := cb.clearContactCarryStamp { wheel with realTimeState := rt }
  { cleared with realTimeState := { cleared.realTimeState with rejectedNormalContact := false } }

/-- `ClearWheelContactScratch()`. -/
def clearWheelContactScratch (cb : FeedbackCallees) (car : CarState) : CarState :=
  { car with wheels := car.wheels.map (clearWheelContactScratchWheel cb) }

/-- `ResetPerTickContactFeedback()`. -/
def resetPerTickContactFeedback (car : CarState) : CarState :=
  let c := withContacts car fun k => { k with frontWheelImpactBucket := f0, bodyContactPresent := false, rearWheelImpactBucket := f0, bodyImpactBucket := f0, lateralSlowDownContactActive := false }
  withAirControl c fun a => { a with refreshMemory := false }

/-- `SaveAndClearAccumulatedFeedback(savedForce, savedImpulse)`: returns the car with the
    accumulators cleared, then the saved force and impulse. -/
def saveAndClearAccumulatedFeedback (car : CarState) : CarState × Vec3 × Vec3 :=
  let savedImpulse := car.forceAccumulators.impulse
  let savedForce := car.forceAccumulators.force
  ({ car with forceAccumulators := {} }, savedForce, savedImpulse)

/-- `ComputeForces(dt)`. `tick` is the timer's tick time; `ramp0Curve` and `ramp1Curve` are the
    vehicle struct's feedback ramps. Returns the world and the tuning (curve state may change). -/
def computeForces (cb : FeedbackCallees) (tuning0 : CarTuning) (ramp0Curve ramp1Curve : FuncKeysReal)
    (w0 : World) (dt : B32) (tick : UInt32) : World × CarTuning := Id.run do
  let (car0, savedForce, savedImpulse) := saveAndClearAccumulatedFeedback w0.car
  let mut w : World := { w0 with car := car0 }
  if w.car.integration.speedBlocked || w.car.integration.speedBlockedSecondary ||
      w.car.vehicle.water.boxLocal.halfExtents.x.lt f0 then
    return (setZeroDynamics w, tuning0)
  w := cb.createFakeContacts w
  w := cb.integrateVehicle w dt
  let isGroundContact := cb.isGroundContact w.car
  let mut t := tuning0
  w := updateDynaParamsForGroundContact cb t w isGroundContact
  if !w.car.integration.integrateWheels then
    return (w, t)
  let mut linearSpeed := w.item.linearSpeed
  let mut angularSpeed := Vec3.zero
  let mut currentForce := Vec3.zero
  let mut materialVals : BlendableVals := { x := f1, y := f1, z := f1, w := f1 }
  let mut hasGroundMaterial := false
  let mut slopeAdherenceA := f1
  let mut slopeAdherenceB := f1
  let mut visualSteerYaw := f0
  let mut modelSlipFlag : Int := 0
  let mut hasSideSpeedKillContact := false
  let mut hasAnyContact := false
  let mut surfaceFeedback := f0
  if w.car.integration.zeroHorizontalSpeed then
    linearSpeed := { linearSpeed with x := f0, z := f0 }
    w := withItem w fun i => i.setLinearSpeed linearSpeed
  else
    angularSpeed := w.item.angularSpeed
    currentForce := w.item.force
    w := { w with car := { w.car with engine := { w.car.engine with lowSpeedFeedbackForce := f0 } } }
    let (w1, t1) := applyFrictionForces cb t w linearSpeed tick
    w := w1
    t := t1
    let (clamped, w2) := clampLinearSpeed cb w linearSpeed
    linearSpeed := clamped
    w := w2
    let (mv, hasMat) := computeVehicleGroundMaterialVals cb w.car
    materialVals := mv
    hasGroundMaterial := hasMat
    let (sa, sb) := getSlopeAdherence t currentForce slopeAdherenceA slopeAdherenceB
    slopeAdherenceA := sa
    slopeAdherenceB := sb
    visualSteerYaw := computeVisualSteerYaw t w.car linearSpeed
    w := { w with car := withGearedDriveS w.car fun g => { g with localSpeed := linearSpeed } }
    let request : LegacyForceRequest :=
      { dt := dt, currentForce := currentForce, slopeAdherenceA := slopeAdherenceA, slopeAdherenceB := slopeAdherenceB, linearSpeed := linearSpeed, angularSpeed := angularSpeed, visualSteerYaw := visualSteerYaw, hasGroundMaterial := hasGroundMaterial, materialVals := materialVals, outSlipFlag := modelSlipFlag, outSurfaceFeedback := surfaceFeedback }
    let (w3, t3, req) := computeSelectedHandlingForces cb t w request
    w := w3
    t := t3
    materialVals := req.materialVals
    modelSlipFlag := req.outSlipFlag
    surfaceFeedback := req.outSurfaceFeedback
    let (any, side) := scanWheelSideSpeedKillContacts w.car
    hasAnyContact := any
    hasSideSpeedKillContact := side
    w := { w with car := updateLowSpeedFeedback t w.car hasAnyContact }
    let (killed, w4) := killSideSpeedForTaggedContact cb t w hasSideSpeedKillContact linearSpeed
    linearSpeed := killed
    w := w4
    w := computeAirControl cb t w angularSpeed tick isGroundContact hasSideSpeedKillContact
    w := applySpecialContactResponse cb t w currentForce tick isGroundContact
    w := { w with car := updateImpactStates t w.car }
    w := { w with car := { w.car with lastComputeForcesTick := tick } }
    w := processTurboContacts cb t w tick
    w := { w with car := updateTurbo w.car tick }
    w := cb.otherVehicleForces w
  w := updateFeedbackTail cb t w dt linearSpeed savedForce savedImpulse surfaceFeedback
    ramp0Curve ramp1Curve
  w := { w with car := clearWheelContactScratch cb w.car }
  w := { w with car := resetPerTickContactFeedback w.car }
  return (w, t)

end VehicleFeedback
end Engine
end Forever
