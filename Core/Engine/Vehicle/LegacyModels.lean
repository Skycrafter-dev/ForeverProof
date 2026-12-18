/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_legacy_models.cpp`: the legacy
  handling models 3, 4, 5 and 6 (`ComputeForcesModelN`) with their helpers.

  Every C++ member function becomes a function from the car context to the new context. The
  context `LegacyCtx` carries the car state, the active tuning and the force request: the C++
  code writes the request's out-references (`outSlipFlag`, `outSurfaceFeedback`) and the tuning
  (its curve interpolation mode is changed by `GetAccelFromSpeed` and friends), so these are
  threaded through. The caller stores the returned tuning as the active tuning.

  Callees that live in other modules (wheels, handling/burnout, scene vehicle forces, water, hms
  item, tick source) are fields of `LegacyCallees`. Each one takes the car state and its
  arguments and returns the car state after its effect together with its result. They are
  pure, so the test can replay the C++ results (see harness/vlegacy_vectors.cpp).

  Operation order is kept token for token. `x -= e` is `x - e`, `x += e` is `x + e`, C++ unary
  minus is `-x`, and every `float` operation is a `B32` operation. Comparisons use the IEEE
  operators (`.lt .le .gt .ge`, `==`) so NaN behaves as in C++.

  Not modelled: `WheelAt(i)` (a reference into `car.wheels`) is read and written directly, and
  `Tunings()->ActiveTuning()` / `GetVehicleTuning()` are the `tuning` argument.
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Tuning
import Core.Engine.Vehicle.Math
import Core.Engine.Vehicle.Struct
import Core.Engine.Vehicle.Material
import Core.Engine.Binary32Math

namespace Forever
namespace Engine
namespace Legacy

open SceneVehicleMath

/-! ### Constants of `scene_vehicle_car_internal.h` used here -/

def scalarEpsilon : B32 := flit "1.0e-5"
def vectorEpsilonSquared : B32 := flit "1.0e-10"
def lowSpeedGateThreshold : B32 := flit "0.1"
def dirtSlideSpeedGate : B32 := flit "6.0"
def dirtSlideSlowdownScale : B32 := flit "0.1"

/-- `EPlugSurfaceMaterialId_Dirt` (surface_material.h), the `DirtSlideMaterial` constant. -/
def dirtSlideMaterial : Nat := 6

/-- `SceneVehicleCarDynamics::SignNonNegative`: `value < 0 ? -1 : 1`. -/
def signNonNegative (value : B32) : B32 :=
  if value.lt f0 then flit "-1.0" else f1

/-! ### Callees owned by other modules -/

/-- The callees of the legacy models. Every one takes the car state (its pre-state) and its
    arguments; the wheel arguments are wheel indices. Each returns the car state after the
    callee's effect and its result. The `CarTuning` argument is the const tuning of the C++
    member (`const CSceneVehicleCarTuning *`). -/
structure LegacyCallees where
  /-- `WheelGetCount()`. -/
  wheelGetCount : CarState → Nat
  /-- `HmsItem()->Solid()->Physical().Parameters().localCenterOfMass`. -/
  bodyCenterOfMass : CarState → Vec3
  /-- `CMwCmdBufferCore::Current()->Timer().GetTickTime()`. -/
  tickTime : CarState → UInt32
  /-- `GetWheelMaterial(wheel)`: the material's `blendableVals`. -/
  getWheelMaterial : CarState → Nat → BlendableVals
  /-- `WheelAddForceToVehicle(wheel, force)`. -/
  wheelAddForceToVehicle : CarState → Nat → Vec3 → CarState
  /-- `AddVehicleCentralForce(force)`. -/
  addVehicleCentralForce : CarState → Vec3 → CarState
  /-- `AddVehicleTorque(torque)`. -/
  addVehicleTorque : CarState → Vec3 → CarState
  /-- `AddVehicleForce(force, point)`. -/
  addVehicleForce : CarState → Vec3 → Vec3 → CarState
  /-- `ApplyWaterForces(forceToSubtract)`: the water-active flag. -/
  applyWaterForces : CarState → Vec3 → CarState × Int
  /-- `MarkAllWheelsSlipping()`. -/
  markAllWheelsSlipping : CarState → CarState
  /-- `CanApplyDirtSlideForces()`. -/
  canApplyDirtSlideForces : CarState → CarState × Bool
  /-- `BuildDirtSlideForces(tuning, linearSpeed, unitSpeed)`. -/
  buildDirtSlideForces : CarTuning → CarState → Vec3 → Vec3 → CarState × DirtSlideForces
  /-- `ComputeSlipAccelerationBlend(tuning, tick, sideForceLimit, requestedSideForce)`. -/
  computeSlipAccelerationBlend : CarTuning → CarState → UInt32 → B32 → B32 → CarState × B32
  /-- `BurnoutSideForceFade(tuning, tick)`. -/
  burnoutSideForceFade : CarTuning → CarState → UInt32 → CarState × B32
  /-- `TryEnterForwardBurnout(tuning, linearSpeed, visualSteerYaw, frameY, tick, hasGround)`. -/
  tryEnterForwardBurnout : CarTuning → CarState → Vec3 → B32 → B32 → UInt32 → Int → CarState
  /-- `UpdateGearDirection(linearSpeed)`. -/
  updateGearDirection : CarState → Vec3 → CarState
  /-- `AdvanceBurnoutPhases(tuning, tick)`: the slip flag. -/
  advanceBurnoutPhases : CarTuning → CarState → UInt32 → CarState × Int
  /-- `CaptureBurnoutReferenceFrame()`. -/
  captureBurnoutReferenceFrame : CarState → CarState
  /-- `AllWheelsContactMaterial(materialId)`. -/
  allWheelsContactMaterial : CarState → Nat → CarState × Bool
  /-- `ApplyCircularBurnoutForces(tuning, currentForce, linearSpeed, angularSpeed,
      visualSteerYaw, hasGroundMaterial, waterActive)`. -/
  applyCircularBurnoutForces :
    CarTuning → CarState → Vec3 → Vec3 → Vec3 → B32 → Int → Int → CarState
  /-- `ComputeGearedWheelSideForce(tuning, wheel, materialVals, linearSpeed, angularSpeed,
      steerRamp, dt)`. -/
  computeGearedWheelSideForce :
    CarTuning → CarState → Nat → BlendableVals → Vec3 → Vec3 → B32 → B32 →
      CarState × GearedWheelSideForceResult
  /-- `UpdateSlipMemory(tick, slipSeen)`. -/
  updateSlipMemory : CarState → UInt32 → Int → CarState
  /-- `ComputeOpposingLongitudinalForce(tuning, materialVals, linearSpeed, driveForce, frameY,
      tick, slipFlag)`. -/
  computeOpposingLongitudinalForce :
    CarTuning → CarState → BlendableVals → Vec3 → B32 → B32 → UInt32 → Int →
      CarState × OpposingLongitudinalResult
  /-- `ComputeGearedDriveForce(tuning, materialVals, linearSpeed, tick, waterActive,
      slipAccelMix)`. -/
  computeGearedDriveForce :
    CarTuning → CarState → BlendableVals → Vec3 → UInt32 → Int → B32 → CarState × B32
  /-- `CSceneVehicleCarTuning::GearedSteerAssistRamp(linearSpeed)` (const). -/
  gearedSteerAssistRamp : CarTuning → Vec3 → B32

/-! ### Context -/

/-- The state threaded through the legacy models: the car, the active tuning (its curves
    change interpolation mode when evaluated) and the force request (whose out-references are
    written by the models). -/
structure LegacyCtx where
  car : CarState
  tuning : CarTuning
  req : LegacyForceRequest

namespace LegacyCtx

def addCentralForce (cs : LegacyCallees) (c : LegacyCtx) (f : Vec3) : LegacyCtx :=
  { c with car := cs.addVehicleCentralForce c.car f }

def addTorque (cs : LegacyCallees) (c : LegacyCtx) (t : Vec3) : LegacyCtx :=
  { c with car := cs.addVehicleTorque c.car t }

end LegacyCtx

/-- `wheels[i]` (the reference `WheelAt(i)`). -/
def wheelAt (car : CarState) (i : Nat) : SimulationWheel := car.wheels[i]!

/-- Writes back a changed wheel. -/
def updateWheel (car : CarState) (i : Nat) (f : SimulationWheel → SimulationWheel) : CarState :=
  car.setWheel i (f (car.wheels[i]!))

def setWheelSlipping (car : CarState) (i : Nat) (value : Bool) : CarState :=
  updateWheel car i (fun w => { w with realTimeState := { w.realTimeState with slipping := value } })

/-- The low-speed gate B update shared by models 3, 4 and 5 (`useLowSpeedGateB` from the speed
    magnitude and the gate values), skipped while `forcedLowSpeedFriction` is set. -/
def updateLowSpeedGateB (car : CarState) (speedMagnitude : B32) : CarState :=
  if car.controls.forcedLowSpeedFriction then car
  else if !(speedMagnitude.lt car.reverseGearSpeedThreshold) then
    if car.controls.lowSpeedGateA.gt lowSpeedGateThreshold then
      car.withEngine { car.engine with useLowSpeedGateB := false }
    else car
  else if !(lowSpeedGateThreshold.lt car.controls.lowSpeedGateB) then
    car.withEngine { car.engine with useLowSpeedGateB := false }
  else
    car.withEngine { car.engine with useLowSpeedGateB := true }

/-- `a |= slipped` for an `int` flag holding 0 or 1 (C++ `slipSeen |= bool`). -/
def orBit (a : Int) (b : Bool) : Int := if b then (if a % 2 == 0 then a + 1 else a) else a

/-- The C++ `request.outSlipFlag == 0 ? forwardAccelCap : forwardAccelCapWhenSlipping` cap. -/
def slipCap (c : LegacyCtx) : B32 :=
  c.req.materialVals.z *
    (if c.req.outSlipFlag == 0 then c.tuning.gearedDrive.forwardAccelCap
     else c.tuning.gearedDrive.forwardAccelCapWhenSlipping)

/-! ### Model 3 -/

/-- `ApplyModel3ContactForces(request, tuning)`. -/
def applyModel3ContactForces (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  let wheelCount := cs.wheelGetCount c.car
  for wheelIndex in [0:wheelCount] do
    c := { c with car := cs.wheelAddForceToVehicle c.car wheelIndex c.req.currentForce }
    let material := cs.getWheelMaterial c.car wheelIndex
    let wheel := wheelAt c.car wheelIndex
    if !wheel.realTimeState.contactPresent ||
        !(c.tuning.gearedDrive.lateralForceScale.gt f0) ||
        c.tuning.handlingModel != .lateral then
      continue
    let slipGrip : B32 :=
      if wheel.realTimeState.slipping then c.tuning.gearedDrive.slippingSideFrictionScale else f1
    let maxSide : B32 :=
      material.w * c.req.slopeAdherenceA *
        c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z * slipGrip
    let acn := wheel.realTimeState.accumulatedContactNormal
    let mut lateral : Vec3 := ⟨acn.y, -acn.x, f0⟩
    lateral := normalizeOr lateral ⟨f1, f0, f0⟩ vectorEpsilonSquared
    if isFrontVehicleWheel wheel.axle then
      let visualSteerYawCos := ciCos c.req.visualSteerYaw
      let negVisualSteerYawSin := -ciSin c.req.visualSteerYaw
      lateral := ⟨visualSteerYawCos * lateral.x, visualSteerYawCos * lateral.y,
                  negVisualSteerYawSin + visualSteerYawCos * lateral.z⟩
    let mut sideForce : B32 :=
      (-c.tuning.gearedDrive.lateralForceScale) * flit "0.5" *
        dot c.req.linearSpeed lateral
    let sideForceAbs := Fp.abs sideForce
    let mut slipping : Bool := false
    if !(maxSide.lt sideForceAbs) then
      slipping := false
    else
      let capped := signNonNegative sideForce * maxSide
      sideForce := (f1 - c.tuning.gearedDrive.sideFrictionSlipBlend) * capped +
        c.tuning.gearedDrive.sideFrictionSlipBlend * sideForce
      slipping := true
    c := { c with car := setWheelSlipping c.car wheelIndex slipping }
    if slipping then
      c := { c with req := { c.req with outSlipFlag := 1 } }
    let lateralForce := scale lateral sideForce
    c := LegacyCtx.addCentralForce cs c lateralForce
    let rollover : B32 :=
      (-c.tuning.getRolloverLateralFromSpeed c.req.linearSpeed.z) * c.req.slopeAdherenceA *
        c.tuning.getRolloverLateralCoefFromAngle (Fp.abs lateral.y)
    c := LegacyCtx.addTorque cs c ⟨lateralForce.z * rollover, f0, (-rollover) * lateralForce.x⟩
  return c

/-- `ApplyModel3SteeringTorques(request, tuning, speedMagnitude)`. -/
def applyModel3SteeringTorques (cs : LegacyCallees) (c0 : LegacyCtx) (speedMagnitude : B32) :
    LegacyCtx := Id.run do
  let mut c := c0
  let wheelCount := cs.wheelGetCount c.car
  for wheelIndex in [0:wheelCount] do
    let wheel := wheelAt c.car wheelIndex
    let halfTrack : B32 :=
      (if isFrontVehicleWheel wheel.axle then c.car.gearedDrive.wheelLongitudinalSpan
       else -c.car.gearedDrive.wheelLongitudinalSpan) * flit "0.5"
    let mut steerRamp : B32 := f1
    if !(c.tuning.steering.assistFullSpeed.lt speedMagnitude) then
      steerRamp := ciSin ((speedMagnitude / c.tuning.steering.assistFullSpeed) * halfPi)
    let maxSide : B32 :=
      c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z * c.req.materialVals.w
    let wheelSideSpeed : B32 := c.req.linearSpeed.x + c.req.angularSpeed.y * halfTrack
    let mut sideForce : B32 :=
      (-c.tuning.gearedDrive.lateralForceScale) * flit "0.5" * wheelSideSpeed
    if maxSide.lt (Fp.abs sideForce) then
      let blended : B32 :=
        (f1 - c.tuning.gearedDrive.driveSideFrictionSlipBlend) * maxSide +
          c.tuning.gearedDrive.driveSideFrictionSlipBlend * Fp.abs sideForce
      sideForce := signNonNegative sideForce * blended
    let mut sideTorque : B32 := c.tuning.gearedDrive.sideForceToDriveTorqueScale * sideForce
    if isFrontVehicleWheel wheel.axle then
      let reverseSign : B32 := if !c.car.engine.useLowSpeedGateB then f1 else flit "-1.0"
      let slipScale : B32 :=
        if wheel.realTimeState.slipping then c.tuning.gearedDrive.slippingSteerTorqueScale else f1
      let steerTorque := c.tuning.getSteerDriveTorqueFromSpeed c.req.linearSpeed.z
      let steerAssist : B32 :=
        reverseSign * steerRamp * c.car.controls.currentSteering * steerTorque * slipScale
      sideTorque := sideTorque - steerAssist
    c := LegacyCtx.addTorque cs c ⟨f0, sideTorque * halfTrack, f0⟩
  return c

/-- `ApplyModel3DriveForces(request, tuning)`. -/
def applyModel3DriveForces (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  let (accelBase, tuningA) := c.tuning.getAccelFromSpeed c.req.linearSpeed.z
  c := { c with tuning := tuningA }
  let sideLimit : B32 :=
    c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z * c.req.materialVals.w
  let mut sideSlowdownInput : B32 :=
    Fp.abs (c.tuning.gearedDrive.lateralForceScale * flit "0.5" * c.req.linearSpeed.x)
  if sideLimit.lt sideSlowdownInput then
    sideSlowdownInput := sideLimit
  let driveScale : B32 :=
    c.req.materialVals.y * c.car.controls.lowSpeedGateA +
      (if c.car.engine.useLowSpeedGateB then flit "-1.0" else f0) * c.req.materialVals.y *
        c.car.controls.lowSpeedGateB +
      (if c.car.turbo.type != .inactive then c.car.turbo.impulseScale else f0)
  let (steerSlow, tuningS) := c.tuning.getSteerSlowDownFromSpeed c.req.linearSpeed.z
  c := { c with tuning := tuningS }
  let mut driveForce : B32 :=
    (accelBase - c.tuning.steering.slowDownScale * sideSlowdownInput *
        Fp.abs c.car.controls.currentSteering * steerSlow) * driveScale
  if c.car.controls.forcedLowSpeedFriction then
    driveForce := if c.car.turbo.type == .inactive then f0 else accelBase * c.car.turbo.impulseScale
  let mut opposingLongitudinalForce : B32 := f0
  if c.req.linearSpeed.z.gt f0 then
    opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase +
        c.tuning.gearedDrive.forwardAccelSpeedCoef * c.req.linearSpeed.z) *
        c.car.controls.lowSpeedGateB
    let cap := slipCap c
    if cap.lt opposingLongitudinalForce then
      opposingLongitudinalForce := cap
      c := { c with car := cs.markAllWheelsSlipping c.car }
  if c.req.linearSpeed.z.lt f0 && c.car.controls.forcedLowSpeedFriction then
    opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase -
        c.tuning.gearedDrive.forwardAccelSpeedCoef * c.req.linearSpeed.z) *
        c.car.controls.lowSpeedGateA
    let cap := slipCap c
    if cap.lt opposingLongitudinalForce then
      opposingLongitudinalForce := cap
      c := { c with car := cs.markAllWheelsSlipping c.car }
    opposingLongitudinalForce := -opposingLongitudinalForce
  if c.car.controls.forcedLowSpeedFriction && (Fp.abs c.req.linearSpeed.z).lt f1 then
    opposingLongitudinalForce := opposingLongitudinalForce * Fp.abs c.req.linearSpeed.z
  c := { c with req := { c.req with outSurfaceFeedback := opposingLongitudinalForce } }
  let mut netLongitudinal : B32 := driveForce - opposingLongitudinalForce
  if (c.tuning.engineSpeedNorm * c.req.materialVals.x).lt c.req.linearSpeed.z then
    netLongitudinal := -c.tuning.gearedDrive.speedLimitForce
  if c.req.linearSpeed.z.lt (-(c.tuning.gearedDrive.transmission.reverseSpeedNorm *
      c.req.materialVals.x)) then
    netLongitudinal := c.tuning.gearedDrive.speedLimitForce
  let longitudinalForceZ : B32 := netLongitudinal * c.req.slopeAdherenceB
  c := LegacyCtx.addCentralForce cs c ⟨f0, f0, longitudinalForceZ⟩
  c := LegacyCtx.addTorque cs c ⟨-longitudinalForceZ * c.tuning.slipResponse.longitudinalTorqueScale,
    f0, f0⟩
  c := LegacyCtx.addCentralForce cs c
    ⟨f0, f0, ((-c.tuning.gearedDrive.forceZScale) * c.req.currentForce.z) /
      c.tuning.bodyAirResponse.groundedSolidFeedback1⟩
  return c

/-- `ComputeForcesModel3(...)`. The request is `c.req`; the tuning is `c.tuning`. -/
def computeForcesModel3 (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := applyModel3ContactForces cs c0
  if !c.req.hasGroundMaterial || c.tuning.handlingModel != .lateral then
    return c
  let speedMagnitude := ciSqrt false (lengthSquared c.req.linearSpeed)
  c := { c with car := updateLowSpeedGateB c.car speedMagnitude }
  c := applyModel3SteeringTorques cs c speedMagnitude
  c := applyModel3DriveForces cs c
  return c

/-! ### Lateral friction (pure) -/

/-- `GetLateralFriction(linearSpeed, direction, materialVals, slopeAdherenceA, alreadySlipping,
    outForce, outSlipping)`: returns `(outForce, outSlipping)`. -/
def getLateralFriction (tuning : CarTuning) (linearSpeed direction : Vec3)
    (materialVals : BlendableVals) (slopeAdherenceA : B32) (alreadySlipping : Int) :
    B32 × Int :=
  let sideSpeed : B32 :=
    linearSpeed.y * direction.y + direction.x * linearSpeed.x + linearSpeed.z * direction.z
  let absSideSpeed := Fp.abs sideSpeed
  let requestedForce : B32 :=
    tuning.radiusSteering.lateralFrictionLinear * -sideSpeed -
      sideSpeed * absSideSpeed * tuning.radiusSteering.lateralFrictionQuadratic
  let slipScale : B32 :=
    if alreadySlipping != 0 then tuning.radiusSteering.slippingFrictionScale else f1
  let maxFromSpeed := tuning.m4GetMaxFrictionForceFromSpeed absSideSpeed
  let maxForce : B32 := maxFromSpeed * (materialVals.w * slopeAdherenceA) * slipScale
  let absRequestedForce := Fp.abs requestedForce
  if maxForce.ge absRequestedForce then
    (requestedForce, 0)
  else
    let sign : B32 := if requestedForce.lt f0 then flit "-1.0" else f1
    (maxForce * sign, 1)

/-! ### Model 4 -/

/-- `Model4ForceState` of `PrepareModel4GroundForces`. -/
def prepareModel4GroundForces (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model4ForceState) :
    LegacyCtx × Model4ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  st := { st with speedMagnitude := ciSqrt false (lengthSquared c.req.linearSpeed) }
  c := { c with car := updateLowSpeedGateB c.car st.speedMagnitude }
  if c.car.radiusSteering.phase == .directInput &&
      (Fp.abs c.car.controls.currentSteering).lt scalarEpsilon then
    c := { c with car := { c.car with radiusSteering := { c.car.radiusSteering with
      phase := .capturedSlipAngle, steerAngle := ciAtan2 c.req.linearSpeed.x c.req.linearSpeed.z } } }
  if c.car.radiusSteering.phase == .directInput then
    st := { st with steerAngle := -c.car.controls.currentSteering *
      c.tuning.radiusSteering.steerAngleFromInputScale }
  else if c.car.radiusSteering.phase == .capturedSlipAngle then
    st := { st with steerAngle := c.car.radiusSteering.steerAngle }
  st := { st with steerAngleSin := ciSin st.steerAngle, steerAngleCos := ciCos st.steerAngle }
  st := { st with steeredSide := ⟨st.steerAngleCos, f0, -st.steerAngleSin⟩ }
  st := { st with forwardSpeed := c.req.linearSpeed.x * st.steerAngleSin +
      c.req.linearSpeed.z * st.steerAngleCos }
  st := { st with sideSpeedForExit := c.req.linearSpeed.x }
  let localX : Vec3 := ⟨f1, f0, f0⟩
  let (steeredFriction, steeredSlip) := getLateralFriction c.tuning c.req.linearSpeed
    st.steeredSide c.req.materialVals c.req.slopeAdherenceA
    (if st.wasRadiusSteeringActive != 0 then 1 else 0)
  let (xFriction, xSlip) := getLateralFriction c.tuning c.req.linearSpeed localX
    c.req.materialVals c.req.slopeAdherenceA (if st.wasRadiusSteeringActive != 0 then 1 else 0)
  let _ := steeredSlip
  let _ := xSlip
  let steeredForce : Vec3 := scale st.steeredSide (steeredFriction * flit "0.5")
  let xForce : Vec3 := ⟨xFriction * flit "0.5", f0, f0⟩
  c := LegacyCtx.addCentralForce cs c steeredForce
  c := LegacyCtx.addCentralForce cs c xForce
  let dampingTorque : Vec3 := ⟨f0,
    (-c.req.angularSpeed.y) * c.tuning.radiusSteering.angularDampingLinear -
      Fp.abs c.req.angularSpeed.y * c.req.angularSpeed.y *
        c.tuning.radiusSteering.angularDampingQuadratic,
    f0⟩
  c := LegacyCtx.addTorque cs c dampingTorque
  return (c, st)

/-- `ApplyModel4SteeringTorque(tuning, state)`. -/
def applyModel4SteeringTorque (cs : LegacyCallees) (c0 : LegacyCtx) (st : Model4ForceState) :
    LegacyCtx := Id.run do
  let mut c := c0
  let mut steerTorqueY : B32 := f0
  let rs := c.car.radiusSteering
  if rs.phase == .capturedSlipAngle && (Fp.abs rs.steerAngle).gt scalarEpsilon &&
      (Fp.abs c.tuning.radiusSteering.capturedAngleRadiusScale).gt scalarEpsilon then
    let reverseSign : B32 := if !c.car.engine.useLowSpeedGateB then f1 else flit "-1.0"
    let angleSign : B32 := if rs.steerAngle.gt f0 then f1 else flit "-1.0"
    let radius : B32 :=
      c.tuning.m4GetSteerRadiusFromSpeed (Fp.abs st.speedMagnitude) /
        (c.tuning.radiusSteering.capturedAngleRadiusScale * Fp.abs rs.steerAngle)
    if radius.gt scalarEpsilon then
      steerTorqueY :=
        ((-(angleSign * reverseSign)) * st.speedMagnitude *
            c.tuning.radiusSteering.steerTorqueSpeedScale *
            c.tuning.radiusSteering.angularDampingLinear) / radius
  else if (Fp.abs c.car.controls.currentSteering).gt scalarEpsilon then
    let reverseSign : B32 := if !c.car.engine.useLowSpeedGateB then f1 else flit "-1.0"
    let steerSign : B32 := if c.car.controls.currentSteering.gt f0 then f1 else flit "-1.0"
    let activeScale : B32 :=
      if st.wasRadiusSteeringActive != 0 then c.tuning.radiusSteering.inputSteerRadiusScale else f1
    let radius : B32 :=
      c.tuning.m4GetSteerRadiusFromSpeed (Fp.abs st.speedMagnitude) * activeScale
    if radius.gt scalarEpsilon then
      steerTorqueY :=
        ((-(steerSign * reverseSign)) * st.speedMagnitude *
            c.tuning.radiusSteering.steerTorqueSpeedScale *
            c.tuning.radiusSteering.angularDampingLinear *
            Fp.abs c.car.controls.currentSteering) / radius
  if !(steerTorqueY == f0) then
    c := LegacyCtx.addTorque cs c ⟨f0, steerTorqueY, f0⟩
  return c

/-- `ComputeModel4Drive(request, tuning, state)`. -/
def computeModel4Drive (c0 : LegacyCtx) (st0 : Model4ForceState) :
    LegacyCtx × Model4ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  let (accelBase, tuning') := c.tuning.getAccelFromSpeed st.forwardSpeed
  c := { c with tuning := tuning' }
  let reverseDriveSign : B32 := if c.car.engine.useLowSpeedGateB then flit "-1.0" else f0
  let turboDrive : B32 :=
    if c.car.turbo.type != .inactive then c.car.turbo.impulseScale else f0
  st := { st with driveForce := accelBase * (c.req.materialVals.y * c.car.controls.lowSpeedGateA +
      c.req.materialVals.y * reverseDriveSign * c.car.controls.lowSpeedGateB + turboDrive) }
  if c.car.controls.forcedLowSpeedFriction then
    st := { st with driveForce := if c.car.turbo.type == .inactive then f0
      else accelBase * c.car.turbo.impulseScale }
  if st.forwardSpeed.gt f0 then
    st := { st with opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase +
        c.tuning.gearedDrive.forwardAccelSpeedCoef * st.forwardSpeed) *
        c.car.controls.lowSpeedGateB }
    let cap := slipCap c
    if cap.lt st.opposingLongitudinalForce then
      st := { st with opposingLongitudinalForce := cap, slipSeen := 1 }
  if st.forwardSpeed.lt f0 && c.car.controls.forcedLowSpeedFriction then
    st := { st with opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase -
        c.tuning.gearedDrive.forwardAccelSpeedCoef * st.forwardSpeed) *
        c.car.controls.lowSpeedGateA }
    let cap := slipCap c
    if cap.lt st.opposingLongitudinalForce then
      st := { st with opposingLongitudinalForce := cap, slipSeen := 1 }
    st := { st with opposingLongitudinalForce := -st.opposingLongitudinalForce }
  if c.car.controls.forcedLowSpeedFriction && (Fp.abs st.forwardSpeed).lt f1 then
    st := { st with opposingLongitudinalForce :=
      st.opposingLongitudinalForce * Fp.abs st.forwardSpeed }
  return (c, st)

/-- `UpdateModel4RadiusState(request, tuning, state)`. -/
def updateModel4RadiusState (c0 : LegacyCtx) (st0 : Model4ForceState) :
    LegacyCtx × Model4ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  if st.wasRadiusSteeringActive == 0 then
    if st.slipSeen != 0 then
      c := { c with car := { c.car with radiusSteering := { c.car.radiusSteering with
        steerAngle := f0, phase := .directInput,
        previousSteerSign := if c.car.controls.currentSteering.gt f0 then f1 else flit "-1.0" } } }
    return (c, st)
  let rs0 := c.car.radiusSteering
  let mut steerAngle : B32 := rs0.steerAngle +
    c.tuning.radiusSteering.capturedAngleRate * c.car.controls.currentSteering * c.req.dt
  if (Fp.abs steerAngle).gt c.tuning.radiusSteering.steerAngleLimit then
    steerAngle := signNonNegative steerAngle * c.tuning.radiusSteering.steerAngleLimit
  let crossedZero : Bool :=
    (rs0.previousSteerSign.gt f0 && steerAngle.lt f0) ||
      (rs0.previousSteerSign.lt f0 && steerAngle.gt f0)
  if ((Fp.abs st.sideSpeedForExit).lt c.tuning.radiusSteering.captureExitSideSpeedMax &&
      (Fp.abs c.car.controls.currentSteering).lt scalarEpsilon) || crossedZero then
    st := { st with slipSeen := 0 }
    steerAngle := f0
    c := { c with car := { c.car with radiusSteering := { rs0 with steerAngle := steerAngle, phase := .idle } } }
  else
    st := { st with slipSeen := 1 }
    c := { c with car := { c.car with radiusSteering := { rs0 with steerAngle := steerAngle } } }
  return (c, st)

/-- `ApplyModel4LongitudinalForce(request, tuning, state)`. -/
def applyModel4LongitudinalForce (cs : LegacyCallees) (c0 : LegacyCtx) (st : Model4ForceState) :
    LegacyCtx := Id.run do
  let mut c := c0
  c := { c with req := { c.req with outSurfaceFeedback := st.opposingLongitudinalForce } }
  let mut netLongitudinal : B32 := st.driveForce - st.opposingLongitudinalForce
  if c.tuning.engineSpeedNorm * c.req.materialVals.x |>.lt st.forwardSpeed then
    netLongitudinal := -c.tuning.gearedDrive.speedLimitForce
  if st.forwardSpeed.lt (-(c.tuning.gearedDrive.transmission.reverseSpeedNorm *
      c.req.materialVals.x)) then
    netLongitudinal := c.tuning.gearedDrive.speedLimitForce
  let longitudinal : B32 := netLongitudinal * c.req.slopeAdherenceB
  c := LegacyCtx.addCentralForce cs c
    ⟨longitudinal * st.steerAngleSin, f0, longitudinal * st.steerAngleCos⟩
  c := LegacyCtx.addTorque cs c
    ⟨-longitudinal * c.tuning.slipResponse.longitudinalTorqueScale, f0, f0⟩
  return c

/-- `ComputeForcesModel4(...)`. -/
def computeForcesModel4 (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  let wheelCount := cs.wheelGetCount c.car
  for wheelIndex in [0:wheelCount] do
    c := { c with car := cs.wheelAddForceToVehicle c.car wheelIndex c.req.currentForce }
  let mut st : Model4ForceState := {}
  st := { st with wasRadiusSteeringActive :=
    if c.car.radiusSteering.phase != .idle then 1 else 0 }
  if c.req.hasGroundMaterial then
    let (c1, st1) := prepareModel4GroundForces cs c st
    c := c1
    st := st1
    c := applyModel4SteeringTorque cs c st
    let (c2, st2) := computeModel4Drive c st
    c := c2
    st := st2
    let (c3, st3) := updateModel4RadiusState c st
    c := c3
    st := st3
    c := applyModel4LongitudinalForce cs c st
  for wheelIndex in [0:wheelCount] do
    c := { c with car := setWheelSlipping c.car wheelIndex (st.slipSeen != 0) }
  c := { c with car := { c.car with slipMemory := { c.car.slipMemory with active := st.slipSeen != 0 } } }
  return c

/-! ### Model 5 -/

/-- `ApplyModel5ContactForces(request, tuning)`. -/
def applyModel5ContactForces (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  let wheelCount := cs.wheelGetCount c.car
  for wheelIndex in [0:wheelCount] do
    c := { c with car := cs.wheelAddForceToVehicle c.car wheelIndex c.req.currentForce }
    let material := cs.getWheelMaterial c.car wheelIndex
    let wheel := wheelAt c.car wheelIndex
    if !wheel.realTimeState.contactPresent ||
        !(c.tuning.gearedDrive.lateralForceScale.gt f0) then
      continue
    let slipGrip : B32 :=
      if wheel.realTimeState.slipping then c.tuning.gearedDrive.slippingSideFrictionScale else f1
    let maxSide : B32 :=
      material.w * c.req.slopeAdherenceA *
        c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z * slipGrip
    let acn := wheel.realTimeState.accumulatedContactNormal
    let mut lateral : Vec3 := ⟨acn.y, -acn.x, f0⟩
    lateral := normalizeOr lateral ⟨f1, f0, f0⟩ vectorEpsilonSquared
    if isFrontVehicleWheel wheel.axle then
      let visualSteerYawCos := ciCos c.req.visualSteerYaw
      let negVisualSteerYawSin := -ciSin c.req.visualSteerYaw
      lateral := ⟨visualSteerYawCos * lateral.x, visualSteerYawCos * lateral.y,
                  negVisualSteerYawSin + visualSteerYawCos * lateral.z⟩
    let mut sideForce : B32 :=
      (-c.tuning.gearedDrive.lateralForceScale) * flit "0.5" * dot c.req.linearSpeed lateral
    let sideForceAbs := Fp.abs sideForce
    let mut slipping : Bool := false
    if !(maxSide.lt sideForceAbs) then
      slipping := false
    else
      let capped := signNonNegative sideForce * maxSide
      sideForce := (f1 - c.tuning.gearedDrive.sideFrictionSlipBlend) * capped +
        c.tuning.gearedDrive.sideFrictionSlipBlend * sideForce
      slipping := true
    c := { c with car := setWheelSlipping c.car wheelIndex slipping }
    if slipping then
      c := { c with req := { c.req with outSlipFlag := 1 } }
    let lateralForce := scale lateral sideForce
    c := LegacyCtx.addCentralForce cs c lateralForce
    let rollover : B32 :=
      (-c.tuning.getRolloverLateralFromSpeed c.req.linearSpeed.z) * c.req.slopeAdherenceA *
        c.tuning.getRolloverLateralCoefFromAngle (Fp.abs lateral.y)
    c := LegacyCtx.addTorque cs c ⟨lateralForce.z * rollover, f0, (-rollover) * lateralForce.x⟩
  return c

/-- `ApplyModel5SideTorques(request, tuning, state)`. -/
def applyModel5SideTorques (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model5ForceState) :
    LegacyCtx × Model5ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  let speedMagnitude : B32 := ciSqrt false (lengthSquared c.req.linearSpeed)
  c := { c with car := updateLowSpeedGateB c.car speedMagnitude }
  for wheelIndex in [0:4] do
    let wheel := wheelAt c.car wheelIndex
    let halfTrack : B32 :=
      (if isFrontVehicleWheel wheel.axle then c.car.gearedDrive.wheelLongitudinalSpan
       else -c.car.gearedDrive.wheelLongitudinalSpan) * flit "0.5"
    let mut steerRamp : B32 := f1
    if !(c.tuning.steering.assistFullSpeed.lt speedMagnitude) then
      steerRamp := ciSin ((speedMagnitude / c.tuning.steering.assistFullSpeed) * halfPi)
    let maxSide : B32 :=
      c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z * c.req.materialVals.w
    let wheelSideSpeed : B32 := c.req.linearSpeed.x + c.req.angularSpeed.y * halfTrack
    let mut sideForce : B32 :=
      (-c.tuning.gearedDrive.lateralForceScale) * flit "0.5" * wheelSideSpeed
    if (Fp.abs sideForce).gt maxSide then
      st := { st with sideForceLimitTotal := st.sideForceLimitTotal + maxSide }
      st := { st with requestedSideForceTotal := st.requestedSideForceTotal + Fp.abs sideForce }
      let blended : B32 :=
        (f1 - c.tuning.gearedDrive.driveSideFrictionSlipBlend) * maxSide +
          c.tuning.gearedDrive.driveSideFrictionSlipBlend * Fp.abs sideForce
      sideForce := signNonNegative sideForce * blended
      st := { st with slipSeen := 1 }
    let mut sideTorque : B32 := c.tuning.gearedDrive.sideForceToDriveTorqueScale * sideForce
    if isFrontVehicleWheel wheel.axle then
      let reverseSign : B32 := if !c.car.engine.useLowSpeedGateB then f1 else flit "-1.0"
      let slipScale : B32 :=
        if wheel.realTimeState.slipping then c.tuning.gearedDrive.slippingSteerTorqueScale else f1
      let steerTorque := c.tuning.getSteerDriveTorqueFromSpeed c.req.linearSpeed.z
      sideTorque := sideTorque - reverseSign * steerRamp * c.car.controls.currentSteering *
        steerTorque * slipScale
    c := LegacyCtx.addTorque cs c ⟨f0, sideTorque * halfTrack, f0⟩
  return (c, st)

/-- `ComputeModel5DriveForce(request, tuning, state)`. -/
def computeModel5DriveForce (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model5ForceState) :
    LegacyCtx × Model5ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  st := { st with tick := cs.tickTime c.car }
  let tick := st.tick
  if st.slipSeen != 0 then
    let sm := c.car.slipMemory
    let startTick := if !st.wasSlipping then tick else sm.startTick
    let sm1 : SlipMemoryState := { sm with lastTick := tick }
    let sm2 : SlipMemoryState := { sm1 with startTick := startTick }
    let sm3 : SlipMemoryState := { sm2 with elapsedTicks := tick - startTick }
    c := { c with car := { c.car with slipMemory := sm3 } }
  let (car', slipAccelMix) := cs.computeSlipAccelerationBlend c.tuning c.car tick
    st.sideForceLimitTotal st.requestedSideForceTotal
  c := { c with car := car' }
  let accelSlip : B32 := c.tuning.m5GetSlippingAccelFromSpeed c.req.linearSpeed.z
  st := { st with accelBase := c.tuning.m5GetAccelFromSpeed c.req.linearSpeed.z }
  let accel : B32 := (f1 - slipAccelMix) * accelSlip + st.accelBase * slipAccelMix
  if (Fp.abs c.car.controls.steeringControl).gt scalarEpsilon then
    c := { c with car := { c.car with slipMemory := { c.car.slipMemory with
      steeringMemoryTick := tick, steeringMemorySlip := st.slipSeen != 0 } } }
  let mut steeringSlowdownGate : B32 := f0
  let sm0 := c.car.slipMemory
  if sm0.steeringMemoryTick ≤ tick && tick - sm0.steeringMemoryTick <
      c.tuning.slipResponse.steeringMemoryTicks then
    steeringSlowdownGate :=
      if !sm0.steeringMemorySlip || c.tuning.slipResponse.slipSlowdownEnabled == 0 then f1 else f0
  let mut slipElapsedWindow : UInt32 := sm0.elapsedTicks
  if c.tuning.slipResponse.slipSlowdownTicks < slipElapsedWindow then
    slipElapsedWindow := c.tuning.slipResponse.slipSlowdownTicks
  if c.tuning.slipResponse.slipSlowdownEnabled != 0 && sm0.lastTick ≤ tick &&
      tick - sm0.lastTick ≤ slipElapsedWindow then
    steeringSlowdownGate := f0
  let reverseDriveSign : B32 := if c.car.engine.useLowSpeedGateB then flit "-1.0" else f0
  let turboDrive : B32 :=
    if c.car.turbo.type != .inactive then c.car.turbo.impulseScale else f0
  st := { st with driveForce :=
    (c.req.materialVals.y * c.car.controls.lowSpeedGateA +
        c.req.materialVals.y * reverseDriveSign * c.car.controls.lowSpeedGateB) * accel +
      st.accelBase * turboDrive -
      c.tuning.steering.slowDownScale * steeringSlowdownGate *
        c.tuning.m5GetSteerSlowDownFromSpeed c.req.linearSpeed.z }
  if c.car.controls.forcedLowSpeedFriction then
    st := { st with driveForce := if c.car.turbo.type == .inactive then f0
      else st.accelBase * c.car.turbo.impulseScale }
  return (c, st)

/-- `ApplyModel5LongitudinalForce(request, tuning, state)`. -/
def applyModel5LongitudinalForce (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model5ForceState) :
    LegacyCtx × Model5ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  let mut opposingLongitudinalForce : B32 := f0
  if c.req.linearSpeed.z.gt f0 then
    opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase +
        c.tuning.gearedDrive.forwardAccelSpeedCoef * c.req.linearSpeed.z) *
        c.car.controls.lowSpeedGateB
    let cap := slipCap c
    if cap.lt opposingLongitudinalForce then
      opposingLongitudinalForce := cap
      c := { c with car := cs.markAllWheelsSlipping c.car }
      st := { st with slipSeen := 1 }
  if c.req.linearSpeed.z.lt f0 && c.car.controls.forcedLowSpeedFriction then
    opposingLongitudinalForce :=
      (c.tuning.gearedDrive.forwardAccelBase -
        c.tuning.gearedDrive.forwardAccelSpeedCoef * c.req.linearSpeed.z) *
        c.car.controls.lowSpeedGateA
    let cap := slipCap c
    if cap.lt opposingLongitudinalForce then
      opposingLongitudinalForce := cap
      c := { c with car := cs.markAllWheelsSlipping c.car }
      st := { st with slipSeen := 1 }
    opposingLongitudinalForce := -opposingLongitudinalForce
  if c.car.controls.forcedLowSpeedFriction && (Fp.abs c.req.linearSpeed.z).lt f1 then
    opposingLongitudinalForce := opposingLongitudinalForce * Fp.abs c.req.linearSpeed.z
  c := { c with req := { c.req with outSurfaceFeedback := opposingLongitudinalForce } }
  let mut netLongitudinal : B32 := st.driveForce - opposingLongitudinalForce
  if c.tuning.engineSpeedNorm * c.req.materialVals.x |>.lt c.req.linearSpeed.z then
    netLongitudinal := -c.tuning.gearedDrive.speedLimitForce
  if c.req.linearSpeed.z.lt (-(c.tuning.gearedDrive.transmission.reverseSpeedNorm *
      c.req.materialVals.x)) then
    netLongitudinal := c.tuning.gearedDrive.speedLimitForce
  let longitudinalForceZ : B32 := netLongitudinal * c.req.slopeAdherenceB
  c := LegacyCtx.addCentralForce cs c ⟨f0, f0, longitudinalForceZ⟩
  if st.waterActive == 0 then
    let mut limitedLongitudinal : B32 := longitudinalForceZ
    if c.tuning.slipResponse.rolloverTorqueCap.lt (Fp.abs limitedLongitudinal) then
      limitedLongitudinal := signNonNegative limitedLongitudinal *
        c.tuning.slipResponse.rolloverTorqueCap
    c := LegacyCtx.addTorque cs c
      ⟨-limitedLongitudinal * c.tuning.slipResponse.longitudinalTorqueScale, f0, f0⟩
  c := LegacyCtx.addCentralForce cs c
    ⟨f0, f0, ((-c.tuning.gearedDrive.forceZScale) * c.req.currentForce.z) /
      c.tuning.bodyAirResponse.groundedSolidFeedback1⟩
  return (c, st)

/-- `ComputeForcesModel5(...)`. -/
def computeForcesModel5 (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  let mut st : Model5ForceState := {}
  let (car1, waterActive) := cs.applyWaterForces c.car c.req.currentForce
  c := { c with car := car1 }
  st := { st with waterActive := waterActive }
  st := { st with wasSlipping := c.car.slipMemory.active }
  c := { c with car := { c.car with controls := { c.car.controls with
    noGroundFrictionGuard := st.waterActive != 0 } } }
  c := applyModel5ContactForces cs c
  if !c.req.hasGroundMaterial then
    c := { c with car := { c.car with slipMemory := { c.car.slipMemory with active := false } } }
    return c
  let (c1, st1) := applyModel5SideTorques cs c st
  c := c1
  st := st1
  let (c2, st2) := computeModel5DriveForce cs c st
  c := c2
  st := st2
  let (c3, st3) := applyModel5LongitudinalForce cs c st
  c := c3
  st := st3
  c := { c with car := { c.car with slipMemory := { c.car.slipMemory with
    active := st.slipSeen != 0 } } }
  return c

/-! ### Model 6 -/

/-- `HandleModel6CircularBurnout(request, tuning, state)`: returns `(handled, ctx)`. -/
def handleModel6CircularBurnout (cs : LegacyCallees) (c0 : LegacyCtx) (st : Model6ForceState) :
    Bool × LegacyCtx := Id.run do
  let mut c := c0
  if c.car.gearedDrive.burnoutPhase != .circularDrift then
    return (false, c)
  let carB := cs.applyCircularBurnoutForces c.tuning c.car c.req.currentForce c.req.linearSpeed
    c.req.angularSpeed c.req.visualSteerYaw (if c.req.hasGroundMaterial then 1 else 0) st.waterActive
  c := { c with car := carB }
  if c.car.gearedDrive.burnoutPhase != .circularDrift then
    -- C++: `burnoutPhase = TimedSpin;` is written before the tick is read.
    c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
      burnoutPhase := .timedSpin } } }
    let tick := cs.tickTime c.car
    c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
      burnoutStartTick := tick } } }
  c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
    localSpeed := c.req.linearSpeed } } }
  return (true, c)

/-- `ApplyModel6DirtSlide(request, tuning, state)`. -/
def applyModel6DirtSlide (cs : LegacyCallees) (c0 : LegacyCtx) (st : Model6ForceState) :
    LegacyCtx := Id.run do
  let mut c := c0
  if !st.dirtSlideSurface || c.req.linearSpeed.z.le dirtSlideSpeedGate then
    return c
  if c.car.controls.lowSpeedGateB.gt lowSpeedGateThreshold then
    c := LegacyCtx.addCentralForce cs c
      ⟨(-dirtSlideSlowdownScale) * c.req.linearSpeed.x,
       (-dirtSlideSlowdownScale) * c.req.linearSpeed.y,
       (-dirtSlideSlowdownScale) * c.req.linearSpeed.z⟩
  if c.car.controls.forcedLowSpeedFriction || c.car.controls.lowSpeedGateA.le lowSpeedGateThreshold then
    return c
  let (car1, canApply) := cs.canApplyDirtSlideForces c.car
  c := { c with car := car1 }
  if !canApply then
    return c
  let unitSpeed := normalizeOr c.req.linearSpeed ⟨f0, f0, f1⟩ vectorEpsilonSquared
  let (car2, slideForces) := cs.buildDirtSlideForces c.tuning c.car c.req.linearSpeed unitSpeed
  c := { c with car := car2 }
  let frontSlideForce := slideForces.front
  let rearSlideForce := slideForces.rear
  let slideWheelCount := cs.wheelGetCount c.car
  for slideWheelIndex in [0:slideWheelCount] do
    let slideWheel := wheelAt c.car slideWheelIndex
    if !slideWheel.realTimeState.slipping then
      continue
    if slideWheelIndex ≤ 1 then
      c := { c with car := cs.addVehicleForce c.car frontSlideForce slideWheel.forceApplicationPoint }
    let slideWheel2 := wheelAt c.car slideWheelIndex
    if slideWheelIndex == 2 || slideWheelIndex == 3 then
      c := { c with car := cs.addVehicleForce c.car rearSlideForce slideWheel2.forceApplicationPoint }
  return c

/-- `ApplyModel6ContactWheel(request, tuning, state, wheel, bodyCenter)`, for wheel `wheelIndex`. -/
def applyModel6ContactWheel (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model6ForceState)
    (wheelIndex : Nat) (bodyCenter : Vec3) : LegacyCtx × Model6ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  let wheel0 := wheelAt c.car wheelIndex
  if !wheel0.realTimeState.contactPresent || c.tuning.gearedDrive.lateralForceScale.lt f0 then
    return (c, st)
  let material := cs.getWheelMaterial c.car wheelIndex
  let wheel := wheel0
  let contactLever : Vec3 := subtract wheel.realTimeState.latestContactPoint bodyCenter
  let acn := wheel.realTimeState.accumulatedContactNormal
  let mut contactSideAxis : Vec3 := ⟨acn.y, -acn.x, f0⟩
  contactSideAxis := normalizeOr contactSideAxis ⟨f1, f0, f0⟩ vectorEpsilonSquared
  if isFrontVehicleWheel wheel.axle then
    let visualSteerYawCos := ciCos c.req.visualSteerYaw
    let negVisualSteerYawSin := -ciSin c.req.visualSteerYaw
    contactSideAxis := ⟨visualSteerYawCos * contactSideAxis.x,
      visualSteerYawCos * contactSideAxis.y,
      negVisualSteerYawSin + visualSteerYawCos * contactSideAxis.z⟩
  let mut feedbackTorqueForce : Vec3 :=
    scale c.car.gearedDrive.scaledCurrentForce (-c.tuning.feedback.forceDivisor)
  let feedbackTorqueForceLen := ciSqrt false (lengthSquared feedbackTorqueForce)
  if feedbackTorqueForceLen.lt c.tuning.gearedDrive.currentForceTorqueMin then
    feedbackTorqueForce := Vec3.zero
  let mut feedbackTorque : Vec3 := cross contactLever feedbackTorqueForce
  feedbackTorque := scale feedbackTorque (flit "-1.0")
  feedbackTorque := { feedbackTorque with x := feedbackTorque.x * c.tuning.gearedDrive.currentTorqueXScale }
  feedbackTorque := { feedbackTorque with y := f0 }
  feedbackTorque := { feedbackTorque with z := feedbackTorque.z * c.tuning.gearedDrive.currentTorqueZScale }
  c := LegacyCtx.addTorque cs c feedbackTorque
  if c.car.gearedDrive.burnoutPhase == .timedSpin then
    c := LegacyCtx.addTorque cs c
      ⟨c.tuning.m6GetBurnoutRolloverFromSpeed c.req.linearSpeed.z, f0, f0⟩
  let (car1, burnoutSideScale) := cs.burnoutSideForceFade c.tuning c.car st.tick
  c := { c with car := car1 }
  let damperMod : B32 := c.tuning.m6GetModulationFromDamperAbsorbVal wheel.realTimeState.damperAbsorb
  let slipBefore := wheel.realTimeState.slipping
  let slippingSideGrip : B32 :=
    if slipBefore then c.tuning.gearedDrive.slippingSideFrictionScale else f1
  let lowSpeedBSlippingGrip : B32 :=
    if wheel.realTimeState.slipping && c.car.controls.lowSpeedGateB.gt lowSpeedGateThreshold then
      c.tuning.gearedDrive.lowSpeedBSlippingGripScale
    else f1
  let maxStaticSideForceCurve := c.tuning.getMaxSideFrictionFromSpeed c.req.linearSpeed.z
  let maxStaticSideForce : B32 :=
    material.w * c.req.slopeAdherenceA * maxStaticSideForceCurve * slippingSideGrip *
      lowSpeedBSlippingGrip * damperMod
  let contactSideSpeed : B32 := dot c.req.linearSpeed contactSideAxis
  let mut requestedSideForce : B32 :=
    (-c.tuning.gearedDrive.lateralForceScale) * flit "0.5" * contactSideSpeed * burnoutSideScale
  let requestedSideForceAbs := Fp.abs requestedSideForce
  let mut slipping : Bool := false
  if !(maxStaticSideForce.lt requestedSideForceAbs) then
    slipping := false
  else
    let staticSideForceCap := signNonNegative requestedSideForce * maxStaticSideForce
    requestedSideForce := (f1 - c.tuning.gearedDrive.sideFrictionSlipBlend) * staticSideForceCap +
      c.tuning.gearedDrive.sideFrictionSlipBlend * requestedSideForce
    slipping := true
    c := { c with req := { c.req with outSlipFlag := 1 } }
  c := { c with car := setWheelSlipping c.car wheelIndex slipping }
  let contactSideForce : Vec3 := scale contactSideAxis requestedSideForce
  c := applyModel6DirtSlide cs c st
  c := LegacyCtx.addCentralForce cs c contactSideForce
  return (c, st)

/-- `ApplyModel6ContactForces(request, tuning, state)`. -/
def applyModel6ContactForces (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model6ForceState) :
    LegacyCtx × Model6ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  let bodyCenter := cs.bodyCenterOfMass c.car
  let wheelCount := cs.wheelGetCount c.car
  st := { st with wheelCount := wheelCount.toUInt32 }
  for wheelIndex in [0:wheelCount] do
    c := { c with car := cs.wheelAddForceToVehicle c.car wheelIndex c.req.currentForce }
    let (c1, st1) := applyModel6ContactWheel cs c st wheelIndex bodyCenter
    c := c1
    st := st1
  return (c, st)

/-- `ApplyModel6GroundForces(request, tuning, state)`. -/
def applyModel6GroundForces (cs : LegacyCallees) (c0 : LegacyCtx) (st0 : Model6ForceState) :
    LegacyCtx × Model6ForceState := Id.run do
  let mut c := c0
  let mut st := st0
  if !c.car.controls.forcedLowSpeedFriction &&
      c.car.controls.lowSpeedGateB.gt lowSpeedGateThreshold &&
      c.car.controls.lowSpeedGateA.lt lowSpeedGateThreshold &&
      c.car.gearedDrive.burnoutPhase == .timedSpin then
    c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
      burnoutExitStartTick := st.tick, burnoutPhase := .exitFade } } }
  let carT := cs.tryEnterForwardBurnout c.tuning c.car c.req.linearSpeed c.req.visualSteerYaw
    st.frameY st.tick (if c.req.hasGroundMaterial then 1 else 0)
  c := { c with car := carT }
  c := { c with car := cs.updateGearDirection c.car c.req.linearSpeed }
  let rolloverInput : B32 :=
    (c.req.linearSpeed.x * c.req.linearSpeed.x) / (Fp.abs c.req.linearSpeed.z + f1)
  c := LegacyCtx.addTorque cs c
    ⟨f0, f0, (-signNonNegative c.req.linearSpeed.x) *
      c.tuning.m6GetRolloverLateralFromSpeedRatio rolloverInput⟩
  let steerAssistRamp := cs.gearedSteerAssistRamp c.tuning c.req.linearSpeed
  for wheelIndex in [0:st.wheelCount.toNat] do
    let (car1, wheelForce) := cs.computeGearedWheelSideForce c.tuning c.car wheelIndex
      c.req.materialVals c.req.linearSpeed c.req.angularSpeed steerAssistRamp c.req.dt
    c := { c with car := car1 }
    st := { st with sideForceLimitTotal := st.sideForceLimitTotal + wheelForce.sideLimit }
    st := { st with requestedSideForceTotal := st.requestedSideForceTotal + wheelForce.sideRequested }
    st := { st with slipSeen := orBit st.slipSeen wheelForce.slipped }
  c := { c with car := cs.updateSlipMemory c.car st.tick st.slipSeen }
  let (car2, slipAccelMix) := cs.computeSlipAccelerationBlend c.tuning c.car st.tick
    st.sideForceLimitTotal st.requestedSideForceTotal
  c := { c with car := car2 }
  let (car3, driveForce) := cs.computeGearedDriveForce c.tuning c.car c.req.materialVals
    c.req.linearSpeed st.tick st.waterActive slipAccelMix
  c := { c with car := car3 }
  let (car4, opposing) := cs.computeOpposingLongitudinalForce c.tuning c.car c.req.materialVals
    c.req.linearSpeed driveForce st.frameY st.tick c.req.outSlipFlag
  c := { c with car := car4 }
  let opposingLongitudinalForce := opposing.force
  st := { st with slipSeen := orBit st.slipSeen opposing.slipped }
  c := { c with req := { c.req with outSurfaceFeedback := opposingLongitudinalForce } }
  let mut netLongitudinal : B32 :=
    driveForce - signNonNegative c.req.linearSpeed.z * opposingLongitudinalForce
  if c.req.linearSpeed.z.gt (c.tuning.engineSpeedNorm * c.req.materialVals.x) then
    netLongitudinal := if !(netLongitudinal.lt f0) then -c.tuning.gearedDrive.speedLimitForce
      else netLongitudinal - c.tuning.gearedDrive.speedLimitForce
  if c.req.linearSpeed.z.lt ((-c.tuning.gearedDrive.transmission.reverseSpeedNorm) *
      c.req.materialVals.x) then
    netLongitudinal := if !(netLongitudinal.gt f0) then c.tuning.gearedDrive.speedLimitForce
      else netLongitudinal + c.tuning.gearedDrive.speedLimitForce
  c := LegacyCtx.addCentralForce cs c ⟨f0, f0, netLongitudinal * c.req.slopeAdherenceB⟩
  c := LegacyCtx.addCentralForce cs c
    ⟨f0, f0, ((-c.tuning.gearedDrive.forceZScale) * c.req.currentForce.z) /
      c.tuning.bodyAirResponse.groundedSolidFeedback1⟩
  c := { c with car := { c.car with slipMemory := { c.car.slipMemory with
    active := st.slipSeen != 0 } } }
  c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
    localSpeed := c.req.linearSpeed } } }
  return (c, st)

/-- `ComputeForcesModel6(...)`. -/
def computeForcesModel6 (cs : LegacyCallees) (c0 : LegacyCtx) : LegacyCtx := Id.run do
  let mut c := c0
  c := { c with car := cs.captureBurnoutReferenceFrame c.car }
  let mut st : Model6ForceState := {}
  st := { st with frameY := c.car.gearedDrive.frameIso.rotation.basisY.y }
  let (car1, waterActive) := cs.applyWaterForces c.car c.req.currentForce
  c := { c with car := car1 }
  st := { st with waterActive := waterActive }
  c := { c with car := { c.car with controls := { c.car.controls with
    noGroundFrictionGuard := st.waterActive != 0 } } }
  let (car2, allContact) := cs.allWheelsContactMaterial c.car dirtSlideMaterial
  c := { c with car := car2 }
  st := { st with dirtSlideSurface := allContact }
  let (handled, c1) := handleModel6CircularBurnout cs c st
  c := c1
  if handled then
    return c
  st := { st with tick := cs.tickTime c.car }
  let (car3, slipSeen) := cs.advanceBurnoutPhases c.tuning c.car st.tick
  c := { c with car := car3 }
  st := { st with slipSeen := slipSeen }
  let (c2, st2) := applyModel6ContactForces cs c st
  c := c2
  st := st2
  if !c.req.hasGroundMaterial then
    if c.car.gearedDrive.burnoutPhase == .timedSpin then
      c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
        burnoutExitStartTick := st.tick, burnoutPhase := .exitFade } } }
    c := { c with car := { c.car with slipMemory := { c.car.slipMemory with
      active := st.slipSeen != 0 } } }
    c := { c with car := { c.car with gearedDrive := { c.car.gearedDrive with
      localSpeed := c.req.linearSpeed } } }
    return c
  let (c3, _) := applyModel6GroundForces cs c st
  return c3

end Legacy
end Engine
end Forever
