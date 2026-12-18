/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_tuning.cpp`,
  `scene_vehicle_car_tuning.h`, `scene_vehicle_car_tuning_types.h`, `scene_vehicle_tuning.h`
  and the tuning-related enums of `scene_vehicle_car_types.h`.

  Conventions:
  * A `CSceneVehicleTuningCurve` is `TuningCurve := Option FuncKeysReal` (`none` = unbound).
    The C++ holds a reference to a curve owned elsewhere; the port holds the curve by value.
    Reading an unbound curve is undefined behaviour in C++; here it reads as an empty curve.
  * `EvaluateLinearSpeedCurve` calls `SetInterpolation(Constant)` on the shared curve, so the
    getters that use it return the mutated tuning alongside the value.
  * `ResetToDefaults` overwrites every member, so the port is a constant; the defaults are
    written as the final values of the C++ assignment sequence.
  * `std::vector` indexing is unchecked in C++; the port uses `get!`/`set!`, and callers keep
    the indices in range as the C++ requires.
-/
import Core.Engine.Vehicle.FuncKeys
import Core.Engine.Gm.Transform

namespace Forever
namespace Engine

/-- `CSceneVehicleCarWheelForceMode`. -/
inductive WheelForceMode | directSpring | followAbsorb | followAbsorbWithImpulse
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarHandlingModel` (C++ values 0, 1, 3, 4, 5). -/
inductive HandlingModel | standard | lateral | radiusSteering | slipResponse | gearedDrive
  deriving DecidableEq, Repr, Inhabited

def HandlingModel.code : HandlingModel → UInt32
  | .standard => 0
  | .lateral => 1
  | .radiusSteering => 3
  | .slipResponse => 4
  | .gearedDrive => 5

/-- A tuning curve: `none` is unbound. -/
abbrev TuningCurve := Option FuncKeysReal

/-- `EPlugSurfaceMaterialId_Rubber`. -/
def surfaceMaterialRubber : UInt8 := 9

structure VisualSettings where
  wheelSpeedBase : B32 := f0
  wheelSpeedScale : B32 := f0
  wheelSteerAngleFromSpeedCurve : TuningCurve := none
  deriving Inhabited

structure SteeringTuning where
  slewRate : B32 := f0
  assistFullSpeed : B32 := f0
  slowDownScale : B32 := f0
  driveTorqueFromSpeedCurve : TuningCurve := none
  slowDownFromSpeedCurve : TuningCurve := none
  deriving Inhabited

structure SuspensionTuning where
  wheelSpringCoef : B32 := f0
  wheelDamperCoef : B32 := f0
  damperModulationMaxAbsorb : B32 := f0
  damperModulationMinAbsorb : B32 := f0
  wheelRestDamperAbsorb : B32 := f0
  wheelStaticSpringScale : B32 := f0
  wheelAbsorbFollowCoef : B32 := f0
  damperAbsorbModulationCurve : TuningCurve := none
  deriving Inhabited

structure ContactResponseTuning where
  bodyImpactFeedbackHighThreshold : B32 := f0
  bodyImpactFeedbackLowThreshold : B32 := f0
  wheelImpactFeedbackHighThreshold : B32 := f0
  wheelImpactFeedbackLowThreshold : B32 := f0
  bodyContactTangentLimitOther : B32 := f0
  bodyContactTangentLimitMetal : B32 := f0
  bodyContactImpulseMetal : B32 := f0
  bodyContactImpulseOther : B32 := f0
  wheelContactImpulseOther : B32 := f0
  wheelContactImpulseMetal : B32 := f0
  pointImpulseAngularYScale : B32 := f0
  pointImpulseAngularScale : B32 := f0
  pointImpulseAngularSpeedMax : B32 := f0
  pointImpulseLinearSpeedGrowthLimitSq : B32 := f0
  specialContactImpulseMagnitude : B32 := f0
  specialSolidFeedbackValue : B32 := f0
  singleMaterial : UInt8 := 0
  deriving Inhabited

structure BodyAirResponseTuning where
  solidPhysicalMass : B32 := f0
  solidInertiaMass : B32 := f0
  solidInertiaBoxSize : Vec3 := Vec3.zero
  solidCenterZHalfExtentScale : B32 := f0
  solidCenterYOffset : B32 := f0
  solidPhysicalResponseCoefB : B32 := f0
  airborneSolidFeedback0 : B32 := f0
  airTorqueLinearCoef : B32 := f0
  airTorqueQuadraticCoef : B32 := f0
  groundedSolidFeedback1 : B32 := f0
  airborneSolidFeedback1 : B32 := f0
  slopeAdherence1Min : B32 := f0
  slopeAdherence1Max : B32 := f0
  slopeAdherence2Min : B32 := f0
  slopeAdherence2Max : B32 := f0
  airControlMemoryTickWindow : UInt32 := 0
  airControlYSwitchThreshold : B32 := f0
  airControlZScaleCurve : TuningCurve := none
  deriving Inhabited

structure RadiusSteeringTuning where
  steerTorqueSpeedScale : B32 := f0
  angularDampingLinear : B32 := f0
  angularDampingQuadratic : B32 := f0
  lateralFrictionLinear : B32 := f0
  lateralFrictionQuadratic : B32 := f0
  captureExitSideSpeedMax : B32 := f0
  steerRadiusFromSpeedCurve : TuningCurve := none
  inputSteerRadiusScale : B32 := f0
  maxFrictionForceFromSpeedCurve : TuningCurve := none
  slippingFrictionScale : B32 := f0
  capturedAngleRate : B32 := f0
  capturedAngleRadiusScale : B32 := f0
  steerAngleLimit : B32 := f0
  steerAngleFromInputScale : B32 := f0
  deriving Inhabited

structure SlipResponseTuning where
  accelFromSpeedCurve : TuningCurve := none
  slippingAccelFromSpeedCurve : TuningCurve := none
  slippingAccelScale : B32 := f0
  lateralSlowDownTickWindow : UInt32 := 0
  rolloverTorqueCap : B32 := f0
  steeringMemoryTicks : UInt32 := 0
  slipSlowdownEnabled : UInt32 := 0
  slipSlowdownTicks : UInt32 := 0
  longitudinalTorqueScale : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCarTransmissionTuning`; the vectors are indexed by gear. -/
structure TransmissionTuning where
  reverseSpeedNorm : B32 := f0
  rearGearAccelFromSpeedCurve : TuningCurve := none
  gearSpeedRatio : Array B32 := #[]
  upshiftThreshold : Array B32 := #[]
  downshiftThreshold : Array B32 := #[]
  rpmWanted : Array B32 := #[]
  targetInputBias : Array B32 := #[]
  rpmDelta : Array B32 := #[]
  deriving Inhabited

structure BurnoutTuning where
  reverseForceThreshold : B32 := f0
  rolloverLateralFromSpeedRatioCurve : TuningCurve := none
  donutSpeedHigh : B32 := f0
  donutSpeedLow : B32 := f0
  radiusFromSpeedCurve : TuningCurve := none
  lateralSpeedFromRadiusCurve : TuningCurve := none
  lateralCorrectionScale : B32 := f0
  angleTorqueScale : B32 := f0
  angularDampingLinear : B32 := f0
  angleReturnQuadratic : B32 := f0
  tangentAngularDamping : B32 := f0
  radiusCorrectionScale : B32 := f0
  radiusCorrectionSpeedScale : B32 := f0
  radiusMin : B32 := f0
  tangentSpeedMax : B32 := f0
  donutRolloverFromSpeedCurve : TuningCurve := none
  angleLimit : B32 := f0
  angleLimitPositive : B32 := f0
  angleLimitNegative : B32 := f0
  durationTicks : UInt32 := 0
  driveFadeScale : B32 := f0
  sideForceFadeScale : B32 := f0
  rolloverFromSpeedCurve : TuningCurve := none
  exitDurationTicks : UInt32 := 0
  exitAccelFadeScale : B32 := f0
  exitMinSpeed : B32 := f0
  exitSteerGripScale : B32 := f0
  exitBonusAccelScale : B32 := f0
  wheelAngularSpeedOverride : B32 := f0
  exitSideFrictionScale : B32 := f0
  deriving Inhabited

structure EngineInputTuning where
  engineInputMaximum : B32 := f0
  burnoutHoldInputRise : B32 := f0
  airborneInputRise : B32 := f0
  airborneInputFall : B32 := f0
  groundInputBrake : B32 := f0
  groundInputRise : B32 := f0
  transitionInputRise : B32 := f0
  groundInputFall : B32 := f0
  forwardTransitionSpeedHigh : B32 := f0
  forwardTransitionSpeedLow : B32 := f0
  reverseTransitionSpeedHigh : B32 := f0
  reverseTransitionSpeedLow : B32 := f0
  deriving Inhabited

structure GearedDriveTuning where
  forwardAccelBase : B32 := f0
  forwardAccelSpeedCoef : B32 := f0
  forwardAccelCapWhenSlipping : B32 := f0
  forwardAccelCap : B32 := f0
  speedLimitForce : B32 := f0
  forceZScale : B32 := f0
  sideForceToDriveTorqueScale : B32 := f0
  slippingSteerTorqueScale : B32 := f0
  lateralForceScale : B32 := f0
  slippingSideFrictionScale : B32 := f0
  sideFrictionSlipBlend : B32 := f0
  driveSideFrictionSlipBlend : B32 := f0
  slipRatioScale : B32 := f0
  currentForceTorqueMin : B32 := f0
  currentTorqueXScale : B32 := f0
  currentTorqueZScale : B32 := f0
  perSlippingWheelAccelScale : B32 := f0
  lowSpeedBSlippingGripScale : B32 := f0
  forwardAccelCapWhenSlippingReverse : B32 := f0
  forwardAccelCapReverse : B32 := f0
  dirtSlideSideForceScale : B32 := f0
  dirtSlideGateScale : B32 := f0
  dirtSlideForwardForceScale : B32 := f0
  dirtSlideForwardGateScale : B32 := f0
  transmission : TransmissionTuning := {}
  burnout : BurnoutTuning := {}
  input : EngineInputTuning := {}
  deriving Inhabited

structure WaterTuning where
  buoyancyForce : B32 := f0
  splashHorizontalSpeedThreshold : B32 := f0
  splashTotalSpeedThreshold : B32 := f0
  splashVerticalImpulseCurve : TuningCurve := none
  splashHorizontalImpulseCurve : TuningCurve := none
  frictionFromSpeedCurve : TuningCurve := none
  angularLinearDamping : B32 := f0
  angularSpeedDamping : B32 := f0
  deriving Inhabited

structure TurboTuning where
  impulseScaleA : B32 := f0
  impulseScaleB : B32 := f0
  durationA : UInt32 := 0
  durationB : UInt32 := 0
  deriving Inhabited

structure FeedbackTuning where
  surfaceCurve : TuningCurve := none
  surfaceBaseRate : B32 := f0
  forceDivisor : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCarTuning`; the member order is the C++ one. -/
structure CarTuning where
  engineSpeedNorm : B32 := f0
  lowSpeedFrictionMagnitude : B32 := f0
  lowSpeedLinearDamping : B32 := f0
  lateralContactSlowDownFromSpeedCurve : TuningCurve := none
  maxSideFrictionFromSpeedCurve : TuningCurve := none
  rolloverLateralFromSpeedCurve : TuningCurve := none
  rolloverLateralCoefFromAngleCurve : TuningCurve := none
  wheelForceMode : WheelForceMode := .directSpring
  handlingModel : HandlingModel := .standard
  visual : VisualSettings := {}
  steering : SteeringTuning := {}
  suspension : SuspensionTuning := {}
  contactResponse : ContactResponseTuning := {}
  bodyAirResponse : BodyAirResponseTuning := {}
  radiusSteering : RadiusSteeringTuning := {}
  slipResponse : SlipResponseTuning := {}
  gearedDrive : GearedDriveTuning := {}
  water : WaterTuning := {}
  turbo : TurboTuning := {}
  feedback : FeedbackTuning := {}
  deriving Inhabited

namespace SceneVehicleMath

/-- `SceneVehicleMath::Pi`. -/
def pi : B32 := flit "3.1415927"
/-- `SceneVehicleMath::HalfPi = Pi * 0.5f`. -/
def halfPi : B32 := pi * flit "0.5"
/-- `SceneVehicleMath::QuarterPi = Pi * 0.25f`. -/
def quarterPi : B32 := pi * flit "0.25"
/-- `SceneVehicleMath::SpeedKilometersPerHourScale`. -/
def speedKilometersPerHourScale : B32 := flit "3.6"

end SceneVehicleMath

/-- `CSceneVehicleCarTuning::ResetToDefaults`: the final values of its assignment sequence
    (every member not listed is zero, unbound or empty, as in `x = {}`). -/
def CarTuning.resetToDefaults : CarTuning where
  engineSpeedNorm := flit "200.0" / flit "3.6"
  lowSpeedFrictionMagnitude := flit "1.0"
  visual := { wheelSpeedBase := flit "1.0", wheelSpeedScale := flit "0.5" }
  steering := { assistFullSpeed := flit "20.0", slewRate := flit "20.0" }
  gearedDrive := {
    forwardAccelBase := flit "20.0"
    forwardAccelCapWhenSlipping := flit "500.0"
    forwardAccelCap := flit "500.0"
    speedLimitForce := flit "10.0"
    sideForceToDriveTorqueScale := flit "0.01"
    lateralForceScale := flit "-1.0"
    slippingSideFrictionScale := flit "0.6"
    driveSideFrictionSlipBlend := flit "1.0"
    slipRatioScale := flit "1.0"
    currentForceTorqueMin := flit "0.01"
    currentTorqueXScale := flit "0.1"
    currentTorqueZScale := flit "0.1"
    perSlippingWheelAccelScale := flit "0.5"
    lowSpeedBSlippingGripScale := flit "0.2"
    forwardAccelCapWhenSlippingReverse := flit "100.0"
    forwardAccelCapReverse := flit "50.0"
    dirtSlideSideForceScale := flit "0.05"
    dirtSlideGateScale := flit "20.0"
    dirtSlideForwardForceScale := flit "15.0"
    dirtSlideForwardGateScale := flit "1.0"
    transmission := { reverseSpeedNorm := flit "50.0" / flit "3.6" }
    burnout := {
      reverseForceThreshold := flit "200.0"
      donutSpeedHigh := flit "10.0"
      donutSpeedLow := flit "3.0"
      lateralCorrectionScale := flit "1.0"
      angleTorqueScale := flit "6.0"
      angularDampingLinear := flit "2.0"
      angleReturnQuadratic := flit "0.5"
      tangentAngularDamping := flit "0.5"
      radiusCorrectionScale := flit "1.0"
      radiusCorrectionSpeedScale := flit "0.2"
      radiusMin := flit "20.0"
      tangentSpeedMax := flit "10.0"
      angleLimit := flit "0.35"
      angleLimitPositive := flit "1.7453"
      angleLimitNegative := flit "0.785"
      durationTicks := 1000
      driveFadeScale := flit "0.5"
      sideForceFadeScale := flit "0.01"
      exitDurationTicks := 500
      exitAccelFadeScale := flit "4.0"
      exitMinSpeed := flit "5.0"
      exitSteerGripScale := flit "1.0"
      exitBonusAccelScale := flit "10.0"
      wheelAngularSpeedOverride := flit "150.0"
      exitSideFrictionScale := flit "1.0"
    }
    input := {
      engineInputMaximum := flit "0.8"
      burnoutHoldInputRise := flit "5000.0"
      airborneInputRise := flit "5000.0"
      airborneInputFall := flit "2500.0"
      groundInputBrake := flit "5000.0"
      groundInputRise := flit "10000.0"
      transitionInputRise := flit "10000.0"
      groundInputFall := flit "4000.0"
      forwardTransitionSpeedHigh := flit "3.0"
      forwardTransitionSpeedLow := flit "-2.0"
      reverseTransitionSpeedHigh := flit "2.0"
      reverseTransitionSpeedLow := flit "-3.0"
    }
  }
  contactResponse := {
    bodyImpactFeedbackHighThreshold := flit "20.0"
    bodyImpactFeedbackLowThreshold := flit "5.0"
    wheelImpactFeedbackHighThreshold := flit "20.0"
    wheelImpactFeedbackLowThreshold := flit "5.0"
    bodyContactTangentLimitOther := flit "0.8"
    bodyContactTangentLimitMetal := flit "0.4"
    pointImpulseAngularYScale := flit "1.0"
    pointImpulseAngularScale := flit "1.0"
    pointImpulseAngularSpeedMax := flit "100.0"
    pointImpulseLinearSpeedGrowthLimitSq := flit "10000.0"
    specialContactImpulseMagnitude := flit "10.0"
    specialSolidFeedbackValue := flit "0.1"
    singleMaterial := surfaceMaterialRubber
  }
  bodyAirResponse := {
    solidPhysicalMass := flit "800.0"
    solidInertiaMass := flit "1.0"
    solidInertiaBoxSize := ⟨flit "0.5", flit "0.5", flit "0.5"⟩
    airborneSolidFeedback0 := flit "0.1"
    airTorqueLinearCoef := flit "0.5"
    airTorqueQuadraticCoef := flit "1.0"
    groundedSolidFeedback1 := flit "1.0"
    airborneSolidFeedback1 := flit "1.0"
    solidPhysicalResponseCoefB := flit "0.3"
    airControlYSwitchThreshold := SceneVehicleMath.pi
  }
  suspension := { wheelStaticSpringScale := flit "0.2", wheelAbsorbFollowCoef := flit "5.0" }
  radiusSteering := {
    steerTorqueSpeedScale := flit "1.0"
    angularDampingLinear := flit "1.0"
    lateralFrictionLinear := flit "1.0"
    captureExitSideSpeedMax := flit "1.0"
    inputSteerRadiusScale := flit "1.0"
    slippingFrictionScale := flit "1.0"
    capturedAngleRate := flit "0.005"
    capturedAngleRadiusScale := flit "0.3"
    steerAngleLimit := SceneVehicleMath.quarterPi
    steerAngleFromInputScale := SceneVehicleMath.quarterPi
  }
  slipResponse := {
    slippingAccelScale := flit "1.0"
    lateralSlowDownTickWindow := 500
    rolloverTorqueCap := flit "20.0"
    steeringMemoryTicks := 1
  }
  water := {
    buoyancyForce := flit "1.0"
    splashHorizontalSpeedThreshold := flit "200.0" / flit "3.6"
    splashTotalSpeedThreshold := flit "50.0"
    angularLinearDamping := flit "0.1"
    angularSpeedDamping := flit "0.2"
  }
  turbo := { impulseScaleA := flit "3.0", impulseScaleB := flit "3.0", durationA := 1000, durationB := 1000 }
  feedback := { surfaceBaseRate := flit "-0.3", forceDivisor := flit "5.0" }

namespace CarTuning

/-- `EvaluateCurve(curve, x)`: `GetValue(x, out, keyIndex)` with `keyIndex = 0`. -/
def evaluateCurve (curve : TuningCurve) (x : B32) : B32 :=
  match curve with
  | some c => (c.getValue x 0).1
  | none => f0

/-- `EvaluateSpeedCurve(curve, speed)`: the key is `Binary32::FromDouble(double(speed) * 3.6)`. -/
def evaluateSpeedCurve (curve : TuningCurve) (speed : B32) : B32 :=
  evaluateCurve curve (fromDouble (Fp.toB64 speed * Fp.toB64 (flit "3.6")))

/-- `EvaluateLinearSpeedCurve`: sets `Constant` on the (shared) curve, then evaluates.
    Returns the value and the curve with its interpolation changed. -/
def evaluateLinearSpeedCurve (curve : TuningCurve) (speed : B32) : B32 × TuningCurve :=
  let curve' := curve.map (fun c => c.setInterpolation .constant)
  (evaluateSpeedCurve curve' speed, curve')

/-- `GearRatio(gear)`. -/
def gearRatio (t : CarTuning) (gear : Nat) : B32 := t.gearedDrive.transmission.gearSpeedRatio[gear]!
/-- `UpshiftThreshold(gear)`. -/
def upshiftThreshold (t : CarTuning) (gear : Nat) : B32 := t.gearedDrive.transmission.upshiftThreshold[gear]!
/-- `DownshiftThreshold(gear)`. -/
def downshiftThreshold (t : CarTuning) (gear : Nat) : B32 := t.gearedDrive.transmission.downshiftThreshold[gear]!
/-- `TargetInputBias(gear)`. -/
def targetInputBias (t : CarTuning) (gear : Nat) : B32 := t.gearedDrive.transmission.targetInputBias[gear]!

/-- `GetMaxSideFrictionFromSpeed`. -/
def getMaxSideFrictionFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.maxSideFrictionFromSpeedCurve speed

/-- `GetAccelFromSpeed`: linear evaluation of `slipResponse.accelFromSpeedCurve`. -/
def getAccelFromSpeed (t : CarTuning) (speed : B32) : B32 × CarTuning :=
  let (v, curve) := evaluateLinearSpeedCurve t.slipResponse.accelFromSpeedCurve speed
  (v, { t with slipResponse := { t.slipResponse with accelFromSpeedCurve := curve } })

/-- `GetRolloverLateralFromSpeed`. -/
def getRolloverLateralFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.rolloverLateralFromSpeedCurve speed

/-- `GetSteerDriveTorqueFromSpeed`. -/
def getSteerDriveTorqueFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.steering.driveTorqueFromSpeedCurve speed

/-- `GetLateralContactSlowDownFromSpeed`: linear evaluation of `lateralContactSlowDownFromSpeedCurve`. -/
def getLateralContactSlowDownFromSpeed (t : CarTuning) (speed : B32) : B32 × CarTuning :=
  let (v, curve) := evaluateLinearSpeedCurve t.lateralContactSlowDownFromSpeedCurve speed
  (v, { t with lateralContactSlowDownFromSpeedCurve := curve })

/-- `GetSteerSlowDownFromSpeed`: linear evaluation of `steering.slowDownFromSpeedCurve`. -/
def getSteerSlowDownFromSpeed (t : CarTuning) (speed : B32) : B32 × CarTuning :=
  let (v, curve) := evaluateLinearSpeedCurve t.steering.slowDownFromSpeedCurve speed
  (v, { t with steering := { t.steering with slowDownFromSpeedCurve := curve } })

/-- `GetRolloverLateralCoefFromAngle` (plain curve evaluation, no speed scaling). -/
def getRolloverLateralCoefFromAngle (t : CarTuning) (angle : B32) : B32 :=
  evaluateCurve t.rolloverLateralCoefFromAngleCurve angle

/-- `GetWaterFrictionFromSpeed`. -/
def getWaterFrictionFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.water.frictionFromSpeedCurve speed

/-- `M4GetSteerRadiusFromSpeed`. -/
def m4GetSteerRadiusFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.radiusSteering.steerRadiusFromSpeedCurve speed

/-- `M4GetMaxFrictionForceFromSpeed`. -/
def m4GetMaxFrictionForceFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.radiusSteering.maxFrictionForceFromSpeedCurve speed

/-- `M5GetAccelFromSpeed`: plain speed evaluation (reads the curve's current mode). -/
def m5GetAccelFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.slipResponse.accelFromSpeedCurve speed

/-- `M5GetSlippingAccelFromSpeed`: `slippingAccelScale * value` in binary32. -/
def m5GetSlippingAccelFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  let value := evaluateSpeedCurve t.slipResponse.slippingAccelFromSpeedCurve speed
  t.slipResponse.slippingAccelScale * value

/-- `M5GetSteerSlowDownFromSpeed`: plain speed evaluation of `steering.slowDownFromSpeedCurve`. -/
def m5GetSteerSlowDownFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.steering.slowDownFromSpeedCurve speed

/-- `M5GetLateralContactSlowDownFromSpeed`: `GetValue(FromDouble(double(speed)*3.6), nullptr)`. -/
def m5GetLateralContactSlowDownFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateCurve t.lateralContactSlowDownFromSpeedCurve
    (fromDouble (Fp.toB64 speed * Fp.toB64 (flit "3.6")))

/-- `M6GetModulationFromDamperAbsorbVal`. -/
def m6GetModulationFromDamperAbsorbVal (t : CarTuning) (damperAbsorb : B32) : B32 :=
  let normalized : B32 :=
    if t.suspension.damperModulationMinAbsorb.eq t.suspension.damperModulationMaxAbsorb then
      f0
    else
      subF32 damperAbsorb t.suspension.damperModulationMinAbsorb /
        subF32 t.suspension.damperModulationMaxAbsorb t.suspension.damperModulationMinAbsorb
  evaluateCurve t.suspension.damperAbsorbModulationCurve normalized

/-- `M6GetRearGearAccelFromSpeed`. -/
def m6GetRearGearAccelFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.gearedDrive.transmission.rearGearAccelFromSpeedCurve speed

/-- `M6GetBurnoutRadiusFromSpeed`. -/
def m6GetBurnoutRadiusFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.gearedDrive.burnout.radiusFromSpeedCurve speed

/-- `M6GetLateralSpeedFromBurnoutRadius`: `FromDouble(double(value) / 3.6)`. -/
def m6GetLateralSpeedFromBurnoutRadius (t : CarTuning) (radius : B32) : B32 :=
  let value := evaluateCurve t.gearedDrive.burnout.lateralSpeedFromRadiusCurve radius
  fromDouble (Fp.toB64 value / Fp.toB64 (flit "3.6"))

/-- `M6GetBurnoutRolloverFromSpeed`. -/
def m6GetBurnoutRolloverFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.gearedDrive.burnout.rolloverFromSpeedCurve speed

/-- `M6GetDonutRolloverFromSpeed`. -/
def m6GetDonutRolloverFromSpeed (t : CarTuning) (speed : B32) : B32 :=
  evaluateSpeedCurve t.gearedDrive.burnout.donutRolloverFromSpeedCurve speed

/-- `M6GetRolloverLateralFromSpeedRatio` (speed-scaled evaluation, as in C++). -/
def m6GetRolloverLateralFromSpeedRatio (t : CarTuning) (speedRatio : B32) : B32 :=
  evaluateSpeedCurve t.gearedDrive.burnout.rolloverLateralFromSpeedRatioCurve speedRatio

/-- `M6InitRpmDelta`: derives `targetInputBias` and `rpmDelta` from the gear table. Requires at
    least two gears (the C++ writes `targetInputBias[0..1]` unconditionally). -/
def m6InitRpmDelta (t : CarTuning) : CarTuning := Id.run do
  let tr := t.gearedDrive.transmission
  let gearCount := tr.upshiftThreshold.size
  let eim := t.gearedDrive.input.engineInputMaximum
  let mut bias := tr.targetInputBias
  bias := bias.set! 0 f0
  bias := bias.set! 1 f0
  for gearIndex in [2:gearCount] do
    let ratio := tr.gearSpeedRatio[gearIndex]! / tr.gearSpeedRatio[gearIndex - 1]!
    let biasTerm := subF32 tr.rpmWanted[gearIndex]! (tr.upshiftThreshold[gearIndex - 1]! * ratio) * eim
    bias := bias.set! gearIndex (ratio * bias[gearIndex - 1]! + biasTerm)
  let mut rpmDelta := tr.rpmDelta
  let lastIndex := gearCount - 1
  for gearIndex in [1:lastIndex] do
    let value : B32 :=
      if eim.eq f0 then
        f0
      else
        let downshiftTerm :=
          subF32 tr.downshiftThreshold[gearIndex + 1]! (bias[gearIndex + 1]! / eim) *
            tr.gearSpeedRatio[gearIndex]! / tr.gearSpeedRatio[gearIndex + 1]!
        downshiftTerm + bias[gearIndex]! / eim
    rpmDelta := rpmDelta.set! gearIndex value
  return { t with gearedDrive := { t.gearedDrive with
    transmission := { tr with targetInputBias := bias, rpmDelta := rpmDelta } } }

/-- `M6CheckRpmWantedConstistensy`: raises `rpmWanted[i]` to at least `downshiftThreshold[i]`. -/
def m6CheckRpmWantedConstistensy (t : CarTuning) : CarTuning := Id.run do
  let tr := t.gearedDrive.transmission
  let mut rpmWanted := tr.rpmWanted
  for index in [0:tr.downshiftThreshold.size] do
    let threshold := tr.downshiftThreshold[index]!
    if rpmWanted[index]!.lt threshold then
      rpmWanted := rpmWanted.set! index threshold
  return { t with gearedDrive := { t.gearedDrive with
    transmission := { tr with rpmWanted := rpmWanted } } }

/-- `CSceneVehicleTuning::CreateDefaultData`: empty in the C++ base class. -/
def createDefaultData (t : CarTuning) : CarTuning := t

/-- `OnNodLoaded`: `CMwNod::OnNodLoaded` (empty) then `M6InitRpmDelta`. -/
def onNodLoaded (t : CarTuning) : CarTuning := m6InitRpmDelta t

end CarTuning

/-- `CSceneVehicleTunings`: the active tuning. C++ stores a reference; the port stores the value
    the caller hands in. -/
structure VehicleTunings where
  activeTuning : Option CarTuning := none
  deriving Inhabited

namespace VehicleTunings

/-- `SetActiveTuning`. -/
def setActiveTuning (t : CarTuning) : VehicleTunings := { activeTuning := some t }

/-- `ActiveTuning`. -/
def getActiveTuning (ts : VehicleTunings) : Option CarTuning := ts.activeTuning

end VehicleTunings

end Engine
end Forever
