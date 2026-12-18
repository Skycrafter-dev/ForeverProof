/-
  Differential test for the vehicle tuning, powertrain and vehicle-math module: replays
  harness/vehtune_vectors.txt (generated from ForeverValidator's scene_vehicle_car_tuning.cpp,
  scene_vehicle_car_powertrain.cpp, scene_vehicle_math.cpp, scene_vehicle_material.cpp,
  scene_vehicle_struct.cpp and engine/core/func_keys_real.cpp) through the Lean port.

  The word order of every encoder is the one of `pT`, `pCar`, `pSlot`, `pKeys`, `pMaterial`,
  `pStruct`, `pStructWheel` and `pWheel` in harness/vehtune_vectors.cpp; the decoders below read
  the same order. Callees owned by other modules use the same stand-ins on both sides
  (`standIns`).
-/
import Tests.Harness
import Core.Engine.Vehicle.CarPowertrain
import Core.Engine.Vehicle.Material
import Core.Engine.Vehicle.Struct
import Core.Engine.Vehicle.Math
open Forever Engine Harness

namespace VehTuneHarness

def bn (b : Bool) : Nat := if b then 1 else 0
def oU (n : Nat) : List Nat := [n]
def oU64 (n : UInt64) : List Nat := [n.toNat]
def nat32 : R UInt32 := do pure (← word).toUInt32
def nat64 : R UInt64 := do pure (← word).toUInt64

/-! ### Curves -/

/-- `pKeys`: interpolation (0 linear, 1 constant), count, then (x, value) pairs. -/
def rKeys : R FuncKeysReal := do
  let interp ← nat
  let n ← nat
  let mut xs : Array B32 := #[]
  let mut vs : Array B32 := #[]
  for _ in [0:n] do
    xs := xs.push (← f32)
    vs := vs.push (← f32)
  pure { keyPositions := xs, values := vs,
         interpolation := if interp == 1 then .constant else .linear }

def oKeys (c : FuncKeysReal) : List Nat :=
  [if c.interpolation == .constant then 1 else 0, c.keyPositions.size] ++
    (List.range c.keyPositions.size).foldr
      (fun i acc => c.keyPositions[i]!.bits :: c.values[i]!.bits :: acc) []

/-- `pSlot`: bound flag, then the keys. -/
def rSlot : R TuningCurve := do
  let bound ← bool
  if bound then
    let c ← rKeys
    pure (some c)
  else
    pure none

def oSlot : TuningCurve → List Nat
  | none => [0]
  | some c => [1] ++ oKeys c

def rFArr : R (Array B32) := do
  let n ← nat
  let mut a : Array B32 := #[]
  for _ in [0:n] do
    a := a.push (← f32)
  pure a

def oFArr (a : Array B32) : List Nat := [a.size] ++ a.toList.map (·.bits)

/-! ### Tuning (`pT`) -/

def rTuning : R CarTuning := do
  let engineSpeedNorm ← f32
  let lowSpeedFrictionMagnitude ← f32
  let lowSpeedLinearDamping ← f32
  let lateralContactSlowDown ← rSlot
  let maxSideFriction ← rSlot
  let rolloverLateral ← rSlot
  let rolloverCoef ← rSlot
  let wfm ← nat
  let hm ← nat
  let visualBase ← f32
  let visualScale ← f32
  let visualSteer ← rSlot
  let slewRate ← f32
  let assistFull ← f32
  let steerSlowScale ← f32
  let driveTorque ← rSlot
  let steerSlow ← rSlot
  let springCoef ← f32
  let damperCoef ← f32
  let modMax ← f32
  let modMin ← f32
  let restDamper ← f32
  let staticScale ← f32
  let followCoef ← f32
  let modCurve ← rSlot
  let cr1 ← f32
  let cr2 ← f32
  let cr3 ← f32
  let cr4 ← f32
  let cr5 ← f32
  let cr6 ← f32
  let cr7 ← f32
  let cr8 ← f32
  let cr9 ← f32
  let cr10 ← f32
  let cr11 ← f32
  let cr12 ← f32
  let cr13 ← f32
  let cr14 ← f32
  let cr15 ← f32
  let cr16 ← f32
  let material ← nat
  let baMass ← f32
  let baInert ← f32
  let baBox ← vec3
  let baZHalf ← f32
  let baYOff ← f32
  let baPhysCoef ← f32
  let baAir0 ← f32
  let baTorqLin ← f32
  let baTorqQuad ← f32
  let baGround1 ← f32
  let baAir1 ← f32
  let baSlope1Min ← f32
  let baSlope1Max ← f32
  let baSlope2Min ← f32
  let baSlope2Max ← f32
  let baWindow ← nat32
  let baYSwitch ← f32
  let baZScale ← rSlot
  let rsTorque ← f32
  let rsAngLin ← f32
  let rsAngQuad ← f32
  let rsLatLin ← f32
  let rsLatQuad ← f32
  let rsExitSide ← f32
  let rsRadius ← rSlot
  let rsInput ← f32
  let rsMaxFric ← rSlot
  let rsSlipping ← f32
  let rsCapRate ← f32
  let rsCapRad ← f32
  let rsAngLimit ← f32
  let rsAngInput ← f32
  let srAccel ← rSlot
  let srSlipAccel ← rSlot
  let srSlipScale ← f32
  let srLatWindow ← nat32
  let srRollCap ← f32
  let srMemory ← nat32
  let srSlipEnabled ← nat32
  let srSlipTicks ← nat32
  let srLong ← f32
  let gd1 ← f32
  let gd2 ← f32
  let gd3 ← f32
  let gd4 ← f32
  let gd5 ← f32
  let gd6 ← f32
  let gd7 ← f32
  let gd8 ← f32
  let gd9 ← f32
  let gd10 ← f32
  let gd11 ← f32
  let gd12 ← f32
  let gd13 ← f32
  let gd14 ← f32
  let gd15 ← f32
  let gd16 ← f32
  let gd17 ← f32
  let gd18 ← f32
  let gd19 ← f32
  let gd20 ← f32
  let gd21 ← f32
  let gd22 ← f32
  let gd23 ← f32
  let gd24 ← f32
  let trReverse ← f32
  let trRearGear ← rSlot
  let trRatio ← rFArr
  let trUp ← rFArr
  let trDown ← rFArr
  let trRpm ← rFArr
  let trBias ← rFArr
  let trDelta ← rFArr
  let boReverse ← f32
  let boRollRatio ← rSlot
  let boDonutHigh ← f32
  let boDonutLow ← f32
  let boRadiusCurve ← rSlot
  let boLatCurve ← rSlot
  let boLatCorr ← f32
  let boAngleTq ← f32
  let boAngDamp ← f32
  let boAngRet ← f32
  let boTanDamp ← f32
  let boRadCorr ← f32
  let boRadCorrSp ← f32
  let boRadMin ← f32
  let boTanMax ← f32
  let boDonutRoll ← rSlot
  let boAngLim ← f32
  let boAngLimPos ← f32
  let boAngLimNeg ← f32
  let boDur ← nat32
  let boDrive ← f32
  let boSide ← f32
  let boRollCurve ← rSlot
  let boExitDur ← nat32
  let boExitAcc ← f32
  let boExitMin ← f32
  let boExitGrip ← f32
  let boExitBonus ← f32
  let boWheelOv ← f32
  let boExitSide ← f32
  let in1 ← f32
  let in2 ← f32
  let in3 ← f32
  let in4 ← f32
  let in5 ← f32
  let in6 ← f32
  let in7 ← f32
  let in8 ← f32
  let in9 ← f32
  let in10 ← f32
  let in11 ← f32
  let in12 ← f32
  let wBuoy ← f32
  let wSplashH ← f32
  let wSplashT ← f32
  let wVert ← rSlot
  let wHor ← rSlot
  let wFric ← rSlot
  let wAngLin ← f32
  let wAngSpd ← f32
  let tImpA ← f32
  let tImpB ← f32
  let tDurA ← nat32
  let tDurB ← nat32
  let fSurf ← rSlot
  let fBase ← f32
  let fDiv ← f32
  let wheelForce : WheelForceMode :=
    if wfm == 1 then .followAbsorb else if wfm == 2 then .followAbsorbWithImpulse else .directSpring
  let handling : HandlingModel :=
    if hm == 1 then .lateral else if hm == 3 then .radiusSteering
    else if hm == 4 then .slipResponse else if hm == 5 then .gearedDrive else .standard
  pure {
    engineSpeedNorm := engineSpeedNorm
    lowSpeedFrictionMagnitude := lowSpeedFrictionMagnitude
    lowSpeedLinearDamping := lowSpeedLinearDamping
    lateralContactSlowDownFromSpeedCurve := lateralContactSlowDown
    maxSideFrictionFromSpeedCurve := maxSideFriction
    rolloverLateralFromSpeedCurve := rolloverLateral
    rolloverLateralCoefFromAngleCurve := rolloverCoef
    wheelForceMode := wheelForce
    handlingModel := handling
    visual := { wheelSpeedBase := visualBase, wheelSpeedScale := visualScale,
                wheelSteerAngleFromSpeedCurve := visualSteer }
    steering := { slewRate := slewRate, assistFullSpeed := assistFull, slowDownScale := steerSlowScale,
                  driveTorqueFromSpeedCurve := driveTorque, slowDownFromSpeedCurve := steerSlow }
    suspension := { wheelSpringCoef := springCoef, wheelDamperCoef := damperCoef,
                    damperModulationMaxAbsorb := modMax, damperModulationMinAbsorb := modMin,
                    wheelRestDamperAbsorb := restDamper, wheelStaticSpringScale := staticScale,
                    wheelAbsorbFollowCoef := followCoef, damperAbsorbModulationCurve := modCurve }
    contactResponse := { bodyImpactFeedbackHighThreshold := cr1, bodyImpactFeedbackLowThreshold := cr2,
                         wheelImpactFeedbackHighThreshold := cr3, wheelImpactFeedbackLowThreshold := cr4,
                         bodyContactTangentLimitOther := cr5, bodyContactTangentLimitMetal := cr6,
                         bodyContactImpulseMetal := cr7, bodyContactImpulseOther := cr8,
                         wheelContactImpulseOther := cr9, wheelContactImpulseMetal := cr10,
                         pointImpulseAngularYScale := cr11, pointImpulseAngularScale := cr12,
                         pointImpulseAngularSpeedMax := cr13,
                         pointImpulseLinearSpeedGrowthLimitSq := cr14,
                         specialContactImpulseMagnitude := cr15, specialSolidFeedbackValue := cr16,
                         singleMaterial := material.toUInt8 }
    bodyAirResponse := { solidPhysicalMass := baMass, solidInertiaMass := baInert,
                         solidInertiaBoxSize := baBox, solidCenterZHalfExtentScale := baZHalf,
                         solidCenterYOffset := baYOff, solidPhysicalResponseCoefB := baPhysCoef,
                         airborneSolidFeedback0 := baAir0, airTorqueLinearCoef := baTorqLin,
                         airTorqueQuadraticCoef := baTorqQuad, groundedSolidFeedback1 := baGround1,
                         airborneSolidFeedback1 := baAir1, slopeAdherence1Min := baSlope1Min,
                         slopeAdherence1Max := baSlope1Max, slopeAdherence2Min := baSlope2Min,
                         slopeAdherence2Max := baSlope2Max, airControlMemoryTickWindow := baWindow,
                         airControlYSwitchThreshold := baYSwitch, airControlZScaleCurve := baZScale }
    radiusSteering := { steerTorqueSpeedScale := rsTorque, angularDampingLinear := rsAngLin,
                        angularDampingQuadratic := rsAngQuad, lateralFrictionLinear := rsLatLin,
                        lateralFrictionQuadratic := rsLatQuad, captureExitSideSpeedMax := rsExitSide,
                        steerRadiusFromSpeedCurve := rsRadius, inputSteerRadiusScale := rsInput,
                        maxFrictionForceFromSpeedCurve := rsMaxFric, slippingFrictionScale := rsSlipping,
                        capturedAngleRate := rsCapRate, capturedAngleRadiusScale := rsCapRad,
                        steerAngleLimit := rsAngLimit, steerAngleFromInputScale := rsAngInput }
    slipResponse := { accelFromSpeedCurve := srAccel, slippingAccelFromSpeedCurve := srSlipAccel,
                      slippingAccelScale := srSlipScale, lateralSlowDownTickWindow := srLatWindow,
                      rolloverTorqueCap := srRollCap, steeringMemoryTicks := srMemory,
                      slipSlowdownEnabled := srSlipEnabled, slipSlowdownTicks := srSlipTicks,
                      longitudinalTorqueScale := srLong }
    gearedDrive := {
      forwardAccelBase := gd1, forwardAccelSpeedCoef := gd2, forwardAccelCapWhenSlipping := gd3,
      forwardAccelCap := gd4, speedLimitForce := gd5, forceZScale := gd6,
      sideForceToDriveTorqueScale := gd7, slippingSteerTorqueScale := gd8, lateralForceScale := gd9,
      slippingSideFrictionScale := gd10, sideFrictionSlipBlend := gd11,
      driveSideFrictionSlipBlend := gd12, slipRatioScale := gd13, currentForceTorqueMin := gd14,
      currentTorqueXScale := gd15, currentTorqueZScale := gd16, perSlippingWheelAccelScale := gd17,
      lowSpeedBSlippingGripScale := gd18, forwardAccelCapWhenSlippingReverse := gd19,
      forwardAccelCapReverse := gd20, dirtSlideSideForceScale := gd21, dirtSlideGateScale := gd22,
      dirtSlideForwardForceScale := gd23, dirtSlideForwardGateScale := gd24,
      transmission := { reverseSpeedNorm := trReverse, rearGearAccelFromSpeedCurve := trRearGear,
                        gearSpeedRatio := trRatio, upshiftThreshold := trUp,
                        downshiftThreshold := trDown, rpmWanted := trRpm,
                        targetInputBias := trBias, rpmDelta := trDelta },
      burnout := { reverseForceThreshold := boReverse, rolloverLateralFromSpeedRatioCurve := boRollRatio,
                   donutSpeedHigh := boDonutHigh, donutSpeedLow := boDonutLow,
                   radiusFromSpeedCurve := boRadiusCurve, lateralSpeedFromRadiusCurve := boLatCurve,
                   lateralCorrectionScale := boLatCorr, angleTorqueScale := boAngleTq,
                   angularDampingLinear := boAngDamp, angleReturnQuadratic := boAngRet,
                   tangentAngularDamping := boTanDamp, radiusCorrectionScale := boRadCorr,
                   radiusCorrectionSpeedScale := boRadCorrSp, radiusMin := boRadMin,
                   tangentSpeedMax := boTanMax, donutRolloverFromSpeedCurve := boDonutRoll,
                   angleLimit := boAngLim, angleLimitPositive := boAngLimPos,
                   angleLimitNegative := boAngLimNeg, durationTicks := boDur,
                   driveFadeScale := boDrive, sideForceFadeScale := boSide,
                   rolloverFromSpeedCurve := boRollCurve, exitDurationTicks := boExitDur,
                   exitAccelFadeScale := boExitAcc, exitMinSpeed := boExitMin,
                   exitSteerGripScale := boExitGrip, exitBonusAccelScale := boExitBonus,
                   wheelAngularSpeedOverride := boWheelOv, exitSideFrictionScale := boExitSide },
      input := { engineInputMaximum := in1, burnoutHoldInputRise := in2, airborneInputRise := in3,
                 airborneInputFall := in4, groundInputBrake := in5, groundInputRise := in6,
                 transitionInputRise := in7, groundInputFall := in8,
                 forwardTransitionSpeedHigh := in9, forwardTransitionSpeedLow := in10,
                 reverseTransitionSpeedHigh := in11, reverseTransitionSpeedLow := in12 } }
    water := { buoyancyForce := wBuoy, splashHorizontalSpeedThreshold := wSplashH,
               splashTotalSpeedThreshold := wSplashT, splashVerticalImpulseCurve := wVert,
               splashHorizontalImpulseCurve := wHor, frictionFromSpeedCurve := wFric,
               angularLinearDamping := wAngLin, angularSpeedDamping := wAngSpd }
    turbo := { impulseScaleA := tImpA, impulseScaleB := tImpB, durationA := tDurA, durationB := tDurB }
    feedback := { surfaceCurve := fSurf, surfaceBaseRate := fBase, forceDivisor := fDiv } }

/-- `pT`, the same order as `rTuning`. -/
def oTuning (t : CarTuning) : List Nat :=
  let cr := t.contactResponse
  let ba := t.bodyAirResponse
  let rs := t.radiusSteering
  let sr := t.slipResponse
  let gd := t.gearedDrive
  let tr := gd.transmission
  let bo := gd.burnout
  let ei := gd.input
  let wa := t.water
  let codeWfm : Nat := match t.wheelForceMode with
    | .directSpring => 0 | .followAbsorb => 1 | .followAbsorbWithImpulse => 2
  [t.engineSpeedNorm.bits, t.lowSpeedFrictionMagnitude.bits, t.lowSpeedLinearDamping.bits] ++
  oSlot t.lateralContactSlowDownFromSpeedCurve ++ oSlot t.maxSideFrictionFromSpeedCurve ++
  oSlot t.rolloverLateralFromSpeedCurve ++ oSlot t.rolloverLateralCoefFromAngleCurve ++
  [codeWfm, t.handlingModel.code.toNat] ++
  [t.visual.wheelSpeedBase.bits, t.visual.wheelSpeedScale.bits] ++ oSlot t.visual.wheelSteerAngleFromSpeedCurve ++
  [t.steering.slewRate.bits, t.steering.assistFullSpeed.bits, t.steering.slowDownScale.bits] ++
  oSlot t.steering.driveTorqueFromSpeedCurve ++ oSlot t.steering.slowDownFromSpeedCurve ++
  [t.suspension.wheelSpringCoef.bits, t.suspension.wheelDamperCoef.bits,
   t.suspension.damperModulationMaxAbsorb.bits, t.suspension.damperModulationMinAbsorb.bits,
   t.suspension.wheelRestDamperAbsorb.bits, t.suspension.wheelStaticSpringScale.bits,
   t.suspension.wheelAbsorbFollowCoef.bits] ++ oSlot t.suspension.damperAbsorbModulationCurve ++
  [cr.bodyImpactFeedbackHighThreshold.bits, cr.bodyImpactFeedbackLowThreshold.bits,
   cr.wheelImpactFeedbackHighThreshold.bits, cr.wheelImpactFeedbackLowThreshold.bits,
   cr.bodyContactTangentLimitOther.bits, cr.bodyContactTangentLimitMetal.bits,
   cr.bodyContactImpulseMetal.bits, cr.bodyContactImpulseOther.bits,
   cr.wheelContactImpulseOther.bits, cr.wheelContactImpulseMetal.bits,
   cr.pointImpulseAngularYScale.bits, cr.pointImpulseAngularScale.bits,
   cr.pointImpulseAngularSpeedMax.bits, cr.pointImpulseLinearSpeedGrowthLimitSq.bits,
   cr.specialContactImpulseMagnitude.bits, cr.specialSolidFeedbackValue.bits,
   cr.singleMaterial.toNat] ++
  [ba.solidPhysicalMass.bits, ba.solidInertiaMass.bits] ++ oV ba.solidInertiaBoxSize ++
  [ba.solidCenterZHalfExtentScale.bits, ba.solidCenterYOffset.bits,
   ba.solidPhysicalResponseCoefB.bits, ba.airborneSolidFeedback0.bits,
   ba.airTorqueLinearCoef.bits, ba.airTorqueQuadraticCoef.bits, ba.groundedSolidFeedback1.bits,
   ba.airborneSolidFeedback1.bits, ba.slopeAdherence1Min.bits, ba.slopeAdherence1Max.bits,
   ba.slopeAdherence2Min.bits, ba.slopeAdherence2Max.bits, ba.airControlMemoryTickWindow.toNat,
   ba.airControlYSwitchThreshold.bits] ++ oSlot ba.airControlZScaleCurve ++
  [rs.steerTorqueSpeedScale.bits, rs.angularDampingLinear.bits, rs.angularDampingQuadratic.bits,
   rs.lateralFrictionLinear.bits, rs.lateralFrictionQuadratic.bits, rs.captureExitSideSpeedMax.bits] ++
  oSlot rs.steerRadiusFromSpeedCurve ++ [rs.inputSteerRadiusScale.bits] ++
  oSlot rs.maxFrictionForceFromSpeedCurve ++
  [rs.slippingFrictionScale.bits, rs.capturedAngleRate.bits, rs.capturedAngleRadiusScale.bits,
   rs.steerAngleLimit.bits, rs.steerAngleFromInputScale.bits] ++
  oSlot sr.accelFromSpeedCurve ++ oSlot sr.slippingAccelFromSpeedCurve ++
  [sr.slippingAccelScale.bits, sr.lateralSlowDownTickWindow.toNat, sr.rolloverTorqueCap.bits,
   sr.steeringMemoryTicks.toNat, sr.slipSlowdownEnabled.toNat, sr.slipSlowdownTicks.toNat,
   sr.longitudinalTorqueScale.bits] ++
  [gd.forwardAccelBase.bits, gd.forwardAccelSpeedCoef.bits, gd.forwardAccelCapWhenSlipping.bits,
   gd.forwardAccelCap.bits, gd.speedLimitForce.bits, gd.forceZScale.bits,
   gd.sideForceToDriveTorqueScale.bits, gd.slippingSteerTorqueScale.bits, gd.lateralForceScale.bits,
   gd.slippingSideFrictionScale.bits, gd.sideFrictionSlipBlend.bits,
   gd.driveSideFrictionSlipBlend.bits, gd.slipRatioScale.bits, gd.currentForceTorqueMin.bits,
   gd.currentTorqueXScale.bits, gd.currentTorqueZScale.bits, gd.perSlippingWheelAccelScale.bits,
   gd.lowSpeedBSlippingGripScale.bits, gd.forwardAccelCapWhenSlippingReverse.bits,
   gd.forwardAccelCapReverse.bits, gd.dirtSlideSideForceScale.bits, gd.dirtSlideGateScale.bits,
   gd.dirtSlideForwardForceScale.bits, gd.dirtSlideForwardGateScale.bits] ++
  [tr.reverseSpeedNorm.bits] ++ oSlot tr.rearGearAccelFromSpeedCurve ++
  oFArr tr.gearSpeedRatio ++ oFArr tr.upshiftThreshold ++ oFArr tr.downshiftThreshold ++
  oFArr tr.rpmWanted ++ oFArr tr.targetInputBias ++ oFArr tr.rpmDelta ++
  [bo.reverseForceThreshold.bits] ++ oSlot bo.rolloverLateralFromSpeedRatioCurve ++
  [bo.donutSpeedHigh.bits, bo.donutSpeedLow.bits] ++ oSlot bo.radiusFromSpeedCurve ++
  oSlot bo.lateralSpeedFromRadiusCurve ++
  [bo.lateralCorrectionScale.bits, bo.angleTorqueScale.bits, bo.angularDampingLinear.bits,
   bo.angleReturnQuadratic.bits, bo.tangentAngularDamping.bits, bo.radiusCorrectionScale.bits,
   bo.radiusCorrectionSpeedScale.bits, bo.radiusMin.bits, bo.tangentSpeedMax.bits] ++
  oSlot bo.donutRolloverFromSpeedCurve ++
  [bo.angleLimit.bits, bo.angleLimitPositive.bits, bo.angleLimitNegative.bits,
   bo.durationTicks.toNat, bo.driveFadeScale.bits, bo.sideForceFadeScale.bits] ++
  oSlot bo.rolloverFromSpeedCurve ++
  [bo.exitDurationTicks.toNat, bo.exitAccelFadeScale.bits, bo.exitMinSpeed.bits,
   bo.exitSteerGripScale.bits, bo.exitBonusAccelScale.bits, bo.wheelAngularSpeedOverride.bits,
   bo.exitSideFrictionScale.bits] ++
  [ei.engineInputMaximum.bits, ei.burnoutHoldInputRise.bits, ei.airborneInputRise.bits,
   ei.airborneInputFall.bits, ei.groundInputBrake.bits, ei.groundInputRise.bits,
   ei.transitionInputRise.bits, ei.groundInputFall.bits, ei.forwardTransitionSpeedHigh.bits,
   ei.forwardTransitionSpeedLow.bits, ei.reverseTransitionSpeedHigh.bits,
   ei.reverseTransitionSpeedLow.bits] ++
  [wa.buoyancyForce.bits, wa.splashHorizontalSpeedThreshold.bits, wa.splashTotalSpeedThreshold.bits] ++
  oSlot wa.splashVerticalImpulseCurve ++ oSlot wa.splashHorizontalImpulseCurve ++
  oSlot wa.frictionFromSpeedCurve ++ [wa.angularLinearDamping.bits, wa.angularSpeedDamping.bits] ++
  [t.turbo.impulseScaleA.bits, t.turbo.impulseScaleB.bits, t.turbo.durationA.toNat,
   t.turbo.durationB.toNat] ++
  oSlot t.feedback.surfaceCurve ++ [t.feedback.surfaceBaseRate.bits, t.feedback.forceDivisor.bits]

/-! ### Car state (`pCar`, `pWheel`) -/

def engineStateOf : Nat → EngineControlState
  | 1 => .gearShift | 2 => .forwardTransition | 3 => .reverseTransition | 4 => .burnoutHold
  | _ => .steady

def engineStateCode : EngineControlState → Nat
  | .steady => 0 | .gearShift => 1 | .forwardTransition => 2 | .reverseTransition => 3
  | .burnoutHold => 4

def burnoutOf : Nat → BurnoutPhase
  | 1 => .timedSpin | 2 => .circularDrift | 3 => .exitFade | _ => .inactive

def burnoutCode : BurnoutPhase → Nat
  | .inactive => 0 | .timedSpin => 1 | .circularDrift => 2 | .exitFade => 3

def specialOf : Nat → SpecialContactMode
  | 1 => .impulseFromForce | 2 => .solidFeedback | 3 => .turbo | _ => .none

def specialCode : SpecialContactMode → Nat
  | .none => 0 | .impulseFromForce => 1 | .solidFeedback => 2 | .turbo => 3

def rWheelS : R SimulationWheel := do
  let axle ← nat
  let contact ← bool
  let rot ← mat3
  let cur ← f32
  let tgt ← f32
  let spin ← f32
  let ang ← f32
  pure { axle := if axle == 1 then .front else .rear,
         realTimeState := { contactPresent := contact, visualRotation := rot,
                            currentVisualSteerAngle := cur, targetVisualSteerAngle := tgt,
                            wheelSpinAngle := spin, wheelAngularSpeed := ang } }

def oWheelS (w : SimulationWheel) : List Nat :=
  let r := w.realTimeState
  [if w.axle == .front then 1 else 0, bn r.contactPresent] ++ oM r.visualRotation ++
    [r.currentVisualSteerAngle.bits, r.targetVisualSteerAngle.bits, r.wheelSpinAngle.bits,
     r.wheelAngularSpeed.bits]

def rCar : R CarState := do
  let n ← nat
  let mut ws : Array SimulationWheel := #[]
  for _ in [0:n] do
    ws := ws.push (← rWheelS)
  let lowA ← f32
  let lowB ← f32
  let steerCtl ← f32
  let specGate ← f32
  let curSteer ← f32
  let forced ← bool
  let specMode ← nat
  let noGuard ← bool
  let eMax ← f32
  let eGate ← f32
  let eFric ← f32
  let eForce ← f32
  let eMem ← f32
  let eTarget ← f32
  let eSlip ← f32
  let eCool ← f32
  let eUseB ← bool
  let eGear ← nat
  let gState ← nat
  let gBurn ← nat
  let gWindow ← bool
  let gShift ← nat
  let gLocal ← vec3
  let sActive ← bool
  let sLast ← nat32
  let sStart ← nat32
  let sElapsed ← nat32
  let sSteerTick ← nat32
  let sSteerSlip ← bool
  let iVis ← bool
  let iWheels ← bool
  let iEngine ← bool
  let iZero ← bool
  let iBlocked ← bool
  let iBlockedSec ← bool
  pure {
    wheels := ws
    controls := { lowSpeedGateA := lowA, lowSpeedGateB := lowB, steeringControl := steerCtl,
                  specialContactResponseGate := specGate, currentSteering := curSteer,
                  forcedLowSpeedFriction := forced, specialContactResponseMode := specialOf specMode,
                  noGroundFrictionGuard := noGuard }
    engine := { engineInputMax := eMax, lowSpeedFeedbackGateScale := eGate,
                lowSpeedFeedbackFrictionScale := eFric, lowSpeedFeedbackForce := eForce,
                engineInputMemory := eMem, targetTransmissionInput := eTarget,
                slipRpmScale := eSlip, shiftCooldown := eCool, useLowSpeedGateB := eUseB,
                gearIndex := eGear }
    gearedDrive := { engineState := engineStateOf gState, burnoutPhase := burnoutOf gBurn,
                     inputWindowExceeded := gWindow,
                     shiftDirection := if gShift == 1 then .down else .up, localSpeed := gLocal }
    slipMemory := { active := sActive, lastTick := sLast, startTick := sStart,
                    elapsedTicks := sElapsed, steeringMemoryTick := sSteerTick,
                    steeringMemorySlip := sSteerSlip }
    integration := { updateWheelVisuals := iVis, integrateWheels := iWheels,
                     integrateEngine := iEngine, zeroHorizontalSpeed := iZero,
                     speedBlocked := iBlocked, speedBlockedSecondary := iBlockedSec } }

def oCar (c : CarState) : List Nat :=
  [c.wheels.size] ++ c.wheels.toList.foldr (fun w acc => oWheelS w ++ acc) [] ++
  [c.controls.lowSpeedGateA.bits, c.controls.lowSpeedGateB.bits, c.controls.steeringControl.bits,
   c.controls.specialContactResponseGate.bits, c.controls.currentSteering.bits,
   bn c.controls.forcedLowSpeedFriction, specialCode c.controls.specialContactResponseMode,
   bn c.controls.noGroundFrictionGuard] ++
  [c.engine.engineInputMax.bits, c.engine.lowSpeedFeedbackGateScale.bits,
   c.engine.lowSpeedFeedbackFrictionScale.bits, c.engine.lowSpeedFeedbackForce.bits,
   c.engine.engineInputMemory.bits, c.engine.targetTransmissionInput.bits,
   c.engine.slipRpmScale.bits, c.engine.shiftCooldown.bits, bn c.engine.useLowSpeedGateB,
   c.engine.gearIndex.toNat] ++
  [engineStateCode c.gearedDrive.engineState, burnoutCode c.gearedDrive.burnoutPhase,
   bn c.gearedDrive.inputWindowExceeded, if c.gearedDrive.shiftDirection == .down then 1 else 0] ++
  oV c.gearedDrive.localSpeed ++
  [bn c.slipMemory.active, c.slipMemory.lastTick.toNat, c.slipMemory.startTick.toNat,
   c.slipMemory.elapsedTicks.toNat, c.slipMemory.steeringMemoryTick.toNat,
   bn c.slipMemory.steeringMemorySlip] ++
  [bn c.integration.updateWheelVisuals, bn c.integration.integrateWheels,
   bn c.integration.integrateEngine, bn c.integration.zeroHorizontalSpeed,
   bn c.integration.speedBlocked, bn c.integration.speedBlockedSecondary]

/-- Stand-ins for the callees owned by other modules (same definitions as in the generator). -/
def standIns : VehicleCallees where
  wheelUpdateSpeedFromVehicleSpeed := fun w v dt =>
    { w with realTimeState := { w.realTimeState with wheelAngularSpeed := v * flit "0.5" + dt } }
  wheelIntegrate := fun w dt =>
    { w with realTimeState := { w.realTimeState with wheelSpinAngle := w.realTimeState.wheelSpinAngle - dt } }
  realTimeIntegrate := fun rts dt =>
    { rts with wheelSpinAngle := rts.wheelSpinAngle + rts.wheelAngularSpeed * dt,
               currentVisualSteerAngle := rts.targetVisualSteerAngle }
  refreshCollisionTree := fun c => c

/-! ### Material -/

def rMat : R SceneVehicleMaterial := do
  let bx ← f32
  let by_ ← f32
  let bz ← f32
  let bw ← f32
  let bitmap ← nat
  let px ← f32
  let pz ← f32
  let sspeed ← f32
  let sdepth ← f32
  let fsd ← f32
  let fsv ← f32
  let nat ← nat32
  pure { blendableVals := { x := bx, y := by_, z := bz, w := bw },
         fakeContactBitmap := if bitmap == 1 then some 4096 else none,
         fakeContactPeriodX := px, fakeContactPeriodZ := pz, fakeContactSpeedScale := sspeed,
         fakeContactDepthMax := sdepth, feedbackSpeedDivisor := fsd, feedbackScale := fsv,
         materialNaturalId := nat }

def oMat (m : SceneVehicleMaterial) : List Nat :=
  [m.blendableVals.x.bits, m.blendableVals.y.bits, m.blendableVals.z.bits, m.blendableVals.w.bits,
   bn m.fakeContactBitmap.isSome, m.fakeContactPeriodX.bits, m.fakeContactPeriodZ.bits,
   m.fakeContactSpeedScale.bits, m.fakeContactDepthMax.bits, m.feedbackSpeedDivisor.bits,
   m.feedbackScale.bits, m.materialNaturalId.toNat]

def rContainer : R SceneVehicleMaterialContainer := do
  let n ← nat
  let mut ms : Array SceneVehicleMaterial := #[]
  for _ in [0:n] do
    ms := ms.push (← rMat)
  pure { materials := ms }

def oContainer (c : SceneVehicleMaterialContainer) : List Nat :=
  [c.materials.size] ++ c.materials.toList.foldr (fun m acc => oMat m ++ acc) []

/-! ### Struct -/

def rStructWheel : R StructWheel := do
  let sid ← nat
  let kills ← bool
  let axle ← nat
  pure { surfaceId := if sid == 0 then none else some (sid.toUInt32 - 1),
         killsLateralSpeedOnContact := kills,
         axle := if axle == 1 then .front else .rear }

def oStructWheel (w : StructWheel) : List Nat :=
  [match w.surfaceId with | none => 0 | some n => n.toNat + 1, bn w.killsLateralSpeedOnContact,
   if w.axle == .front then 1 else 0]

def rStruct : R SceneVehicleStruct := do
  let n ← nat
  let mut ws : Array StructWheel := #[]
  for _ in [0:n] do
    ws := ws.push (← rStructWheel)
  let r1 ← rSlot
  let r0 ← rSlot
  let d30 ← rSlot
  pure { simulationWheels := ws, feedbackRamp1Curve := r1, feedbackRamp0Curve := r0,
         default30To100Curve := d30 }

def oStruct (s : SceneVehicleStruct) : List Nat :=
  [s.simulationWheels.size] ++ s.simulationWheels.toList.foldr (fun w acc => oStructWheel w ++ acc) [] ++
    oSlot s.feedbackRamp1Curve ++ oSlot s.feedbackRamp0Curve ++ oSlot s.default30To100Curve

/-! ### Cases -/

/-- Case reading a tuning and one float, returning one float. -/
def gs (f : CarTuning → B32 → B32) : Case := do
  let t ← rTuning
  let s ← f32
  pure (oF (f t s))

/-- Case reading a tuning and one float, returning the value and the tuning. -/
def gl (f : CarTuning → B32 → B32 × CarTuning) : Case := do
  let t ← rTuning
  let s ← f32
  let (v, t') := f t s
  pure (oF v ++ oTuning t')

/-- Case reading a tuning, returning the tuning. -/
def tt (f : CarTuning → CarTuning) : Case := do
  let t ← rTuning
  pure (oTuning (f t))

/-- Case reading a car and returning the car. -/
def cc (f : CarState → CarState) : Case := do
  let c ← rCar
  pure (oCar (f c))

def table : String → Option Case
  -- vehicle math
  | "SMOOTH" => some <| do
      let c ← f32
      let t ← f32
      let m ← f32
      pure (oF (smoothValue c t m))
  | "SVZERO" => some (pure (oV SceneVehicleMath.zero))
  | "ACCUM" => some <| do
      let a ← vec3
      let v ← vec3
      pure (oV (SceneVehicleMath.accumulate a v))
  | "LSQ" => some <| do
      let v ← vec3
      pure (oF (SceneVehicleMath.lengthSquared v))
  | "LSQYXZ" => some <| do
      let v ← vec3
      pure (oF (SceneVehicleMath.lengthSquaredYXZ v))
  | "DOT" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oF (SceneVehicleMath.dot a b))
  | "DOTXYZ" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oF (SceneVehicleMath.dotXYZ a b))
  | "DOTYXZ" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oF (SceneVehicleMath.dotYXZ a b))
  | "VSCALE" => some <| do
      let v ← vec3
      let s ← f32
      pure (oV (SceneVehicleMath.scale v s))
  | "VADD" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oV (SceneVehicleMath.add a b))
  | "VSUB" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oV (SceneVehicleMath.subtract a b))
  | "VCROSS" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oV (SceneVehicleMath.cross a b))
  | "NORMOR" => some <| do
      let v ← vec3
      let s ← vec3
      let m ← f32
      pure (oV (SceneVehicleMath.normalizeOr v s m))
  | "NORMLONG" => some <| do
      let v ← vec3
      let m ← f32
      pure (oV (SceneVehicleMath.normalizeIfLongEnough v m))
  | "VANGLE" => some <| do
      let a ← vec3
      let b ← vec3
      pure (oF (SceneVehicleMath.angle a b))
  | "SUBPROD" => some <| do
      let a ← f32
      let b ← f32
      let c ← f32
      let d ← f32
      pure (oF (SceneVehicleMath.subtractProducts a b c d))
  | "RECIP" => some <| do
      let v ← f32
      pure (oF (SceneVehicleMath.reciprocal v))
  | "VERTC" => some <| do
      let v ← vec3
      pure (oF (SceneVehicleMath.verticalComponent v))
  | "ZEROSC" => some <| do
      let v ← f32
      pure (oF (SceneVehicleMath.zeroScaled v))
  | "DIRSPR" => some <| do
      let a ← f32
      let b ← f32
      let c ← f32
      let d ← f32
      pure (oF (SceneVehicleMath.directSpringForce a b c d))
  | "FOLLOWF" => some <| do
      let a ← f32
      let b ← f32
      let c ← f32
      let d ← f32
      let e ← f32
      pure (oF (SceneVehicleMath.followAbsorbForce a b c d e))
  | "FOLLOWT" => some <| do
      let a ← f32
      let b ← f32
      let c ← f32
      let d ← f32
      pure (oF (SceneVehicleMath.followAbsorbTarget a b c d))
  -- func keys (CFuncKeysReal)
  | "FKVAL" | "FKVALP" => some <| do
      let c ← rKeys
      let x ← f32
      let k ← nat64
      let (o, k') := c.getValue x k
      pure (oF o ++ oU64 k')
  | "FKPREV" => some <| do
      let c ← rKeys
      let x ← f32
      let k ← nat64
      pure (oU64 (c.getPreviousKey x k))
  | "FKBOUND" => some <| do
      let c ← rKeys
      let x ← f32
      let k ← nat64
      let fwd ← bool
      let (a, b) := c.getBoundingIndices x k fwd
      pure (oU64 a ++ oU64 b)
  | "FKBLEND" => some <| do
      let c ← rKeys
      let x ← f32
      let k ← nat64
      let bl ← f32
      let fwd ← bool
      let (ok, a, b, bl') := c.computeBlendCoef x k bl fwd
      pure (oB ok ++ oU64 a ++ oU64 b ++ oF bl')
  | "FKREAL" => some <| do
      let c ← rKeys
      let x ← f32
      let k ← nat64
      let nk ← nat64
      let bl ← f32
      let ip ← nat
      let fwd ← bool
      let interp : RealInterp := if ip == 1 then .constant else .linear
      let (o, a, b, bl') := c.getRealAt x k nk bl interp fwd
      pure (oF o ++ oU64 a ++ oU64 b ++ oF bl')
  -- material
  | "MCFG" => some <| do
      let m ← rMat
      let bx ← f32
      let by_ ← f32
      let bz ← f32
      let bw ← f32
      let a ← f32
      let b ← f32
      let c ← f32
      let d ← f32
      let e ← f32
      let f ← f32
      let nat ← nat32
      pure (oMat (m.configure ⟨bx, by_, bz, bw⟩ a b c d e f nat))
  | "MATT" => some <| do
      let m ← rMat
      let p ← nat
      pure (oMat (m.attachFakeContactBitmap (if p == 1 then some 8192 else none)))
  | "MCLR" => some <| do
      let c ← rContainer
      pure (oContainer c.clear)
  | "MADD" => some <| do
      let c ← rContainer
      let (c', idx) := c.addMaterial
      pure (oContainer c' ++ [idx] ++ oMat c'.materials[idx]!)
  | "MCNT" => some <| do
      let c ← rContainer
      pure (oU c.materialCount.toNat)
  | "MAT" => some <| do
      let c ← rContainer
      let i ← nat32
      pure (oMat (c.materialAt i))
  -- struct
  | "SWRESET" => some <| do
      let w ← rStructWheel
      pure (oStructWheel w.reset)
  | "SWCNT" => some <| do
      let s ← rStruct
      let n ← nat32
      pure (oStruct (s.setSimulationWheelCount n.toNat))
  | "SWAT" => some <| do
      let s ← rStruct
      let i ← nat
      pure (oStructWheel (s.simulationWheelAt i))
  | "SRST" => some <| do
      let s ← rStruct
      pure (oStruct s.resetSimulationState)
  | "SBIND" => some <| do
      let s ← rStruct
      let a ← rSlot
      let b ← rSlot
      let c ← rSlot
      let s' := s.bindFeedbackCurves a b c
      pure (oStruct s' ++ oKeys (s'.feedbackRamp1.getD {}) ++ oKeys (s'.feedbackRamp0.getD {}))
  -- tuning
  | "TDEF" | "TRST" => some <| do
      let _ ← rTuning
      pure (oTuning CarTuning.resetToDefaults)
  | "TINIT" => some (tt CarTuning.m6InitRpmDelta)
  | "TCHK" => some (tt CarTuning.m6CheckRpmWantedConstistensy)
  | "TNOD" => some (tt CarTuning.onNodLoaded)
  | "TCDD" => some (tt CarTuning.createDefaultData)
  | "TMAXSIDE" => some (gs CarTuning.getMaxSideFrictionFromSpeed)
  | "TROLL" => some (gs CarTuning.getRolloverLateralFromSpeed)
  | "TSDRIVE" => some (gs CarTuning.getSteerDriveTorqueFromSpeed)
  | "TWATER" => some (gs CarTuning.getWaterFrictionFromSpeed)
  | "TM4STEER" => some (gs CarTuning.m4GetSteerRadiusFromSpeed)
  | "TM4MAXF" => some (gs CarTuning.m4GetMaxFrictionForceFromSpeed)
  | "TM5ACCEL" => some (gs CarTuning.m5GetAccelFromSpeed)
  | "TM5SLIP" => some (gs CarTuning.m5GetSlippingAccelFromSpeed)
  | "TM5SLOW" => some (gs CarTuning.m5GetSteerSlowDownFromSpeed)
  | "TM5LAT" => some (gs CarTuning.m5GetLateralContactSlowDownFromSpeed)
  | "TM6REAR" => some (gs CarTuning.m6GetRearGearAccelFromSpeed)
  | "TM6BRAD" => some (gs CarTuning.m6GetBurnoutRadiusFromSpeed)
  | "TM6BROLL" => some (gs CarTuning.m6GetBurnoutRolloverFromSpeed)
  | "TM6DONUT" => some (gs CarTuning.m6GetDonutRolloverFromSpeed)
  | "TM6RATIO" => some (gs CarTuning.m6GetRolloverLateralFromSpeedRatio)
  | "TLINACC" => some (gl CarTuning.getAccelFromSpeed)
  | "TLINLAT" => some (gl CarTuning.getLateralContactSlowDownFromSpeed)
  | "TLINSLOW" => some (gl CarTuning.getSteerSlowDownFromSpeed)
  | "TROLLCOEF" => some <| do
      let t ← rTuning
      let a ← f32
      pure (oF (CarTuning.getRolloverLateralCoefFromAngle t a))
  | "TMODUL" => some <| do
      let t ← rTuning
      let d ← f32
      pure (oF (CarTuning.m6GetModulationFromDamperAbsorbVal t d))
  | "TLATBR" => some <| do
      let t ← rTuning
      let r ← f32
      pure (oF (CarTuning.m6GetLateralSpeedFromBurnoutRadius t r))
  | "TGEAR" => some <| do
      let t ← rTuning
      let g ← nat
      pure (oF (CarTuning.gearRatio t g) ++ oF (CarTuning.upshiftThreshold t g) ++
        oF (CarTuning.downshiftThreshold t g) ++ oF (CarTuning.targetInputBias t g))
  -- powertrain
  | "PAIR" => some <| do
      let c ← rCar
      pure (oU (bn (areAllWheelsAirborne c)))
  | "PCLAMP" => some (cc clampEngineInput)
  | "PTWS" => some <| do
      let c ← rCar
      pure (oF (transmissionWeightedSpeed c))
  | "PLEG" => some <| do
      let t ← rTuning
      let c ← rCar
      let input ← f32
      let dt ← f32
      let blocked ← bool
      pure (oCar (integrateLegacyEngine t c input dt blocked))
  | "PDIR" => some <| do
      let t ← rTuning
      let c ← rCar
      let dt ← f32
      let active ← bool
      let st ← nat
      pure (oCar (updateDirectionalTransitionInput t c dt active (engineStateOf st)))
  | "PTRANS" => some <| do
      let t ← rTuning
      let c ← rCar
      let active ← bool
      let burnout ← bool
      pure (oCar (updateTransmissionTransitions t c active burnout))
  | "PGEAR" => some <| do
      let t ← rTuning
      let c ← rCar
      let dt ← f32
      let active ← bool
      let blocked ← bool
      pure (oCar (integrateGearedEngine t c dt active blocked))
  | "PENG" => some <| do
      let t ← rTuning
      let c ← rCar
      let input ← f32
      let dt ← f32
      pure (oCar (engineIntegrate c t input dt))
  | "PWVIS" => some <| do
      let t ← rTuning
      let c ← rCar
      let rest ← mat3
      let vfs ← f32
      let dt ← f32
      let vsd ← f32
      pure (oWheelS (updateWheelVisualState c c.wheels[0]! rest t vfs dt vsd standIns))
  | "PSTEER" => some <| do
      let t ← rTuning
      let c ← rCar
      let dt ← f32
      pure (oCar (updateCurrentSteering t c dt))
  | "PINTV" => some <| do
      let t ← rTuning
      let c ← rCar
      let linear ← vec3
      let dt ← f32
      let mut rests : Array Mat3 := #[]
      for _ in [0:c.wheels.size] do
        rests := rests.push (← mat3)
      pure (oCar (integrateVehicle t c linear dt rests standIns))
  | _ => none

end VehTuneHarness

open VehTuneHarness in
def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/vehtune_vectors.txt") table
