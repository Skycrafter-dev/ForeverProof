/-
  Differential test for the contact feedback / turbo / water / force-pipeline module: replays
  harness/vfeedback_vectors.txt (generated from ForeverValidator's scene_vehicle_car_feedback.cpp)
  through the Lean port (Core/Engine/Vehicle/Feedback.lean).

  The word order of every encoder is the one of `pT`, `pCarF`, `pVCS`, `pWheelF`, `pItemF`,
  `pContainerF` and `pKeys` in harness/vfeedback_vectors.cpp; the decoders below read the same
  order. The callees of other modules use the same stand-ins on both sides (`standCallees`).
-/
import Tests.Harness
import Core.Engine.Vehicle.Feedback
import Core.Engine.Vehicle.Material
import Core.Engine.Vehicle.Struct
open Forever Engine Harness
open VehicleFeedback

namespace VFeedbackHarness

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


/-! ### Car and item codecs (the order of `pCarF`, `pVCS`, `pWheelF`, `pItemF` in the generator) -/

def rV3 : R Vec3 := vec3

def rSpringW : R Spring := spring

def rWState : R WheelState := do
  let damper ← f32
  let spin ← f32
  let steer ← f32
  let material ← nat
  let contact ← bool
  let slipping ← bool
  let worldPt ← vec3
  let localPt ← vec3
  let rot ← mat3
  let rejected ← bool
  let rejectedPt ← vec3
  pure { damperAbsorb := damper, wheelSpinAngle := spin, currentVisualSteerAngle := steer,
         contactMaterial := material, contactPresent := contact, slipping := slipping,
         worldSurfacePoint := worldPt, localSurfacePoint := localPt, visualRotation := rot,
         rejectedNormalContact := rejected, rejectedNormalContactPoint := rejectedPt }

def oWState (s : WheelState) : List Nat :=
  [s.damperAbsorb.bits, s.wheelSpinAngle.bits, s.currentVisualSteerAngle.bits, s.contactMaterial,
   bn s.contactPresent, bn s.slipping] ++ oV s.worldSurfacePoint ++ oV s.localSurfacePoint ++
   oM s.visualRotation ++ [bn s.rejectedNormalContact] ++ oV s.rejectedNormalContactPoint

def rWheelF : R SimulationWheel := do
  let axle ← nat
  let killsSide ← bool
  let radius ← f32
  let currentIso ← iso4
  let damper ← f32
  let visRot ← mat3
  let latest ← vec3
  let angSpeed ← f32
  let contact ← bool
  let material ← nat
  let slipping ← bool
  let peerAxis ← vec3
  let peerCorpus ← nat32
  let sampleCount ← nat32
  let accNormal ← vec3
  let spin ← f32
  let cur ← f32
  let tgt ← f32
  let rejected ← bool
  let rejectedPt ← vec3
  let prev ← rWState
  let curState ← rWState
  pure { killsLateralSpeedOnContact := killsSide, axle := if axle == 1 then .front else .rear,
         rollingRadius := radius, surfaceHandler := { currentIso := currentIso },
         realTimeState := { RealTimeState.wheelDefault with damperAbsorb := damper, visualRotation := visRot, latestContactPoint := latest, wheelAngularSpeed := angSpeed, contactPresent := contact, contactMaterial := material, slipping := slipping, peerZAxisInCarLocal := peerAxis, peerCorpusId := ⟨peerCorpus⟩, contactNormalSampleCount := sampleCount, accumulatedContactNormal := accNormal, wheelSpinAngle := spin, currentVisualSteerAngle := cur, targetVisualSteerAngle := tgt, rejectedNormalContact := rejected, rejectedNormalContactPoint := rejectedPt },
         previousPhysicsState := prev, currentPhysicsState := curState }

def oWheelF (w : SimulationWheel) : List Nat :=
  let r := w.realTimeState
  [if w.axle == .front then 1 else 0, bn w.killsLateralSpeedOnContact, w.rollingRadius.bits] ++
    oI w.surfaceHandler.currentIso ++
    [r.damperAbsorb.bits] ++ oM r.visualRotation ++ oV r.latestContactPoint ++
    [r.wheelAngularSpeed.bits, bn r.contactPresent, r.contactMaterial, bn r.slipping] ++
    oV r.peerZAxisInCarLocal ++ [r.peerCorpusId.value.toNat, r.contactNormalSampleCount.toNat] ++
    oV r.accumulatedContactNormal ++
    [r.wheelSpinAngle.bits, r.currentVisualSteerAngle.bits, r.targetVisualSteerAngle.bits,
     bn r.rejectedNormalContact] ++ oV r.rejectedNormalContactPoint ++
    oWState w.previousPhysicsState ++ oWState w.currentPhysicsState

def rVCS : R VehicleCarState := do
  let forwardSpeed ← f32
  let sideSpeed ← f32
  let steering ← f32
  let gateA ← f32
  let gateB ← f32
  let turboActive ← nat32
  let turboRatio ← f32
  let overrideActive ← nat32
  let surfaceAcc ← f32
  let sideSpring ← f32
  let forwardSpring ← f32
  let ramp1 ← f32
  let ramp0 ← f32
  let corpusIso ← iso4
  let event0 ← nat32
  let splashCounter ← nat32
  let localLinear ← vec3
  let matSpeed ← f32
  let matIntensity ← f32
  let engineMem ← f32
  let airRefresh ← bool
  let engineState ← nat
  let shiftDir ← nat
  let hasWheel ← bool
  let hasBody ← bool
  let bodyVert ← f32
  let bodyZPos ← bool
  let bodyHoriz ← f32
  let noGuard ← bool
  pure { base := { forwardSpeed := forwardSpeed, sideSpeed := sideSpeed, steeringControl := steering, lowSpeedGateA := gateA, lowSpeedGateB := gateB, turboActive := turboActive, turboProgressRatio := turboRatio, wheelSpeedOverrideActive := overrideActive, surfaceFeedbackAccumulator := surfaceAcc, feedbackSideSpringValue := sideSpring, feedbackForwardSpringValue := forwardSpring, feedbackRamp1 := ramp1, feedbackRamp0 := ramp0, corpusIso := corpusIso, vehicleEvent0Value := event0, waterSplashEventCounter := splashCounter, localLinearSpeed := localLinear, materialFeedbackSpeed := matSpeed, materialFeedbackIntensity := matIntensity }, engineInputMemory := engineMem, airControlRefreshMemory := airRefresh, engineControlState := engineStateOf engineState, shiftDirection := if shiftDir == 1 then .down else .up, hasWheelContact := hasWheel, hasBodyContact := hasBody, bodyContactVerticalAngle := bodyVert, bodyContactZPositive := bodyZPos, bodyContactHorizontalAngle := bodyHoriz, noGroundFrictionGuard := noGuard }

def oVCS (v : VehicleCarState) : List Nat :=
  let b := v.base
  [b.forwardSpeed.bits, b.sideSpeed.bits, b.steeringControl.bits, b.lowSpeedGateA.bits,
   b.lowSpeedGateB.bits, b.turboActive.toNat, b.turboProgressRatio.bits,
   b.wheelSpeedOverrideActive.toNat, b.surfaceFeedbackAccumulator.bits,
   b.feedbackSideSpringValue.bits, b.feedbackForwardSpringValue.bits, b.feedbackRamp1.bits,
   b.feedbackRamp0.bits] ++ oI b.corpusIso ++
  [b.vehicleEvent0Value.toNat, b.waterSplashEventCounter.toNat] ++ oV b.localLinearSpeed ++
  [b.materialFeedbackSpeed.bits, b.materialFeedbackIntensity.bits, v.engineInputMemory.bits,
   bn v.airControlRefreshMemory, engineStateCode v.engineControlState,
   if v.shiftDirection == .down then 1 else 0, bn v.hasWheelContact, bn v.hasBodyContact,
   v.bodyContactVerticalAngle.bits, bn v.bodyContactZPositive, v.bodyContactHorizontalAngle.bits,
   bn v.noGroundFrictionGuard]

def turboOf : Nat → TurboType
  | 1 => .direct | 2 => .roulette | _ => .inactive

def turboCode : TurboType → Nat
  | .inactive => 0 | .direct => 1 | .roulette => 2

def impactOf : Nat → ImpactState
  | 1 => .low | 2 => .high | _ => .none

def impactCode : ImpactState → Nat
  | .none => 0 | .low => 1 | .high => 2

/-- `pCarF`. -/
def rCarF : R CarState := do
  let n ← nat
  let mut ws : Array SimulationWheel := #[]
  for _ in [0:n] do
    ws := ws.push (← rWheelF)
  let lowA ← f32
  let lowB ← f32
  let steerCtl ← f32
  let specGate ← f32
  let curSteer ← f32
  let forced ← bool
  let specMode ← nat
  let noGuard ← bool
  let fwdSpring ← rSpringW
  let sideSpring ← rSpringW
  let ramp0 ← f32
  let ramp1 ← f32
  let springDrive ← f32
  let springVel ← f32
  let springValue ← f32
  let surfaceAcc ← f32
  let linearCap ← f32
  let iVis ← bool
  let iWheels ← bool
  let iEngine ← bool
  let iZero ← bool
  let iBlocked ← bool
  let iBlockedSec ← bool
  let prevV ← rVCS
  let curV ← rVCS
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
  let reverseThreshold ← f32
  let tRoulette ← nat32
  let tProgress ← f32
  let tImpulse ← f32
  let tStart ← nat32
  let tEnd ← nat32
  let tType ← nat
  let tSource ← nat32
  let tPhase ← f32
  let aRefresh ← bool
  let aTick ← nat32
  let aAngular ← vec3
  let kBody ← nat
  let kLastBody ← nat
  let kLastWheel ← nat
  let kBodyPresent ← bool
  let kLateralActive ← bool
  let kLateralTick ← nat32
  let kCooldown ← nat32
  let kFront ← nat
  let kRear ← nat
  let kPeakRear ← nat
  let kPeakFront ← nat
  let kPeakBody ← nat
  let kPeakWheelMat ← nat
  let kPeakBodyMat ← nat
  let kFrontBucket ← f32
  let kRearBucket ← f32
  let kBodyBucket ← f32
  let kWheelCount ← nat32
  let kBodyCount ← nat32
  let kPointSum ← vec3
  let kNormalSum ← vec3
  let sActive ← bool
  let sLast ← nat32
  let sStart ← nat32
  let sElapsed ← nat32
  let sSteerTick ← nat32
  let sSteerSlip ← bool
  let gEngine ← nat
  let gBurn ← nat
  let gOverride ← bool
  let gScaled ← vec3
  let gLocal ← vec3
  let gWindow ← bool
  let gShift ← nat
  let lastTick ← nat32
  let accForce ← vec3
  let accImpulse ← vec3
  let waterCenter ← vec3
  let waterHalf ← vec3
  let splashPending ← bool
  let splashSpeed ← vec3
  pure {
    wheels := ws
    controls := { lowSpeedGateA := lowA, lowSpeedGateB := lowB, steeringControl := steerCtl,
                  specialContactResponseGate := specGate, currentSteering := curSteer,
                  forcedLowSpeedFriction := forced, specialContactResponseMode := specialOf specMode,
                  noGroundFrictionGuard := noGuard }
    feedback := { forwardSpring := fwdSpring, sideSpring := sideSpring, ramp0 := ramp0,
                  ramp1 := ramp1, springDriveLimit := springDrive,
                  springVelocityLimit := springVel, springValueLimit := springValue,
                  surfaceAccumulator := surfaceAcc }
    linearSpeedCap := linearCap
    integration := { updateWheelVisuals := iVis, integrateWheels := iWheels,
                     integrateEngine := iEngine, zeroHorizontalSpeed := iZero,
                     speedBlocked := iBlocked, speedBlockedSecondary := iBlockedSec }
    frameHistory := { physicsPrevious := prevV, physicsCurrent := curV }
    engine := { engineInputMax := eMax, lowSpeedFeedbackGateScale := eGate,
                lowSpeedFeedbackFrictionScale := eFric, lowSpeedFeedbackForce := eForce,
                engineInputMemory := eMem, targetTransmissionInput := eTarget,
                slipRpmScale := eSlip, shiftCooldown := eCool, useLowSpeedGateB := eUseB,
                gearIndex := eGear }
    reverseGearSpeedThreshold := reverseThreshold
    turbo := { rouletteTickOrigin := tRoulette, progressRatio := tProgress,
               impulseScale := tImpulse, startTick := tStart, endTick := tEnd,
               type := turboOf tType, sourceCorpusId := ⟨tSource⟩, type2Phase := tPhase }
    airControl := { refreshMemory := aRefresh, memoryTick := aTick, memoryAngular := aAngular }
    contacts := { bodyImpactState := impactOf kBody, lastBodyContactMaterial := kLastBody,
                  lastWheelContactMaterial := kLastWheel, bodyContactPresent := kBodyPresent,
                  lateralSlowDownContactActive := kLateralActive,
                  lateralSlowDownLastTick := kLateralTick,
                  specialContactImpulseCooldownUntil := kCooldown,
                  frontWheelImpactState := impactOf kFront, rearWheelImpactState := impactOf kRear,
                  peakRearWheelImpactState := impactOf kPeakRear,
                  peakFrontWheelImpactState := impactOf kPeakFront,
                  peakBodyImpactState := impactOf kPeakBody,
                  peakWheelImpactMaterial := kPeakWheelMat, peakBodyImpactMaterial := kPeakBodyMat,
                  frontWheelImpactBucket := kFrontBucket, rearWheelImpactBucket := kRearBucket,
                  bodyImpactBucket := kBodyBucket, wheelContactCount := kWheelCount,
                  bodyContactCount := kBodyCount, bodyContactPointSum := kPointSum,
                  bodyContactNormalSum := kNormalSum }
    slipMemory := { active := sActive, lastTick := sLast, startTick := sStart,
                    elapsedTicks := sElapsed, steeringMemoryTick := sSteerTick,
                    steeringMemorySlip := sSteerSlip }
    gearedDrive := { engineState := engineStateOf gEngine, burnoutPhase := burnoutOf gBurn,
                     wheelSpeedOverrideActive := gOverride, scaledCurrentForce := gScaled,
                     localSpeed := gLocal, inputWindowExceeded := gWindow,
                     shiftDirection := if gShift == 1 then .down else .up }
    lastComputeForcesTick := lastTick
    forceAccumulators := { force := accForce, impulse := accImpulse }
    vehicle := { water := { boxLocal := { center := waterCenter, halfExtents := waterHalf },
                            splashPending := splashPending, splashLocalSpeed := splashSpeed } } }

def oCarF (c : CarState) : List Nat :=
  [c.wheels.size] ++ c.wheels.toList.foldr (fun w acc => oWheelF w ++ acc) [] ++
  [c.controls.lowSpeedGateA.bits, c.controls.lowSpeedGateB.bits, c.controls.steeringControl.bits,
   c.controls.specialContactResponseGate.bits, c.controls.currentSteering.bits,
   bn c.controls.forcedLowSpeedFriction, specialCode c.controls.specialContactResponseMode,
   bn c.controls.noGroundFrictionGuard] ++
  oS c.feedback.forwardSpring ++ oS c.feedback.sideSpring ++
  [c.feedback.ramp0.bits, c.feedback.ramp1.bits, c.feedback.springDriveLimit.bits,
   c.feedback.springVelocityLimit.bits, c.feedback.springValueLimit.bits,
   c.feedback.surfaceAccumulator.bits] ++
  [c.linearSpeedCap.bits] ++
  [bn c.integration.updateWheelVisuals, bn c.integration.integrateWheels,
   bn c.integration.integrateEngine, bn c.integration.zeroHorizontalSpeed,
   bn c.integration.speedBlocked, bn c.integration.speedBlockedSecondary] ++
  oVCS c.frameHistory.physicsPrevious ++ oVCS c.frameHistory.physicsCurrent ++
  [c.engine.engineInputMax.bits, c.engine.lowSpeedFeedbackGateScale.bits,
   c.engine.lowSpeedFeedbackFrictionScale.bits, c.engine.lowSpeedFeedbackForce.bits,
   c.engine.engineInputMemory.bits, c.engine.targetTransmissionInput.bits,
   c.engine.slipRpmScale.bits, c.engine.shiftCooldown.bits, bn c.engine.useLowSpeedGateB,
   c.engine.gearIndex.toNat, c.reverseGearSpeedThreshold.bits] ++
  [c.turbo.rouletteTickOrigin.toNat, c.turbo.progressRatio.bits, c.turbo.impulseScale.bits,
   c.turbo.startTick.toNat, c.turbo.endTick.toNat, turboCode c.turbo.type,
   c.turbo.sourceCorpusId.value.toNat, c.turbo.type2Phase.bits] ++
  [bn c.airControl.refreshMemory, c.airControl.memoryTick.toNat] ++ oV c.airControl.memoryAngular ++
  [impactCode c.contacts.bodyImpactState, c.contacts.lastBodyContactMaterial,
   c.contacts.lastWheelContactMaterial, bn c.contacts.bodyContactPresent,
   bn c.contacts.lateralSlowDownContactActive, c.contacts.lateralSlowDownLastTick.toNat,
   c.contacts.specialContactImpulseCooldownUntil.toNat, impactCode c.contacts.frontWheelImpactState,
   impactCode c.contacts.rearWheelImpactState, impactCode c.contacts.peakRearWheelImpactState,
   impactCode c.contacts.peakFrontWheelImpactState, impactCode c.contacts.peakBodyImpactState,
   c.contacts.peakWheelImpactMaterial, c.contacts.peakBodyImpactMaterial,
   c.contacts.frontWheelImpactBucket.bits, c.contacts.rearWheelImpactBucket.bits,
   c.contacts.bodyImpactBucket.bits, c.contacts.wheelContactCount.toNat,
   c.contacts.bodyContactCount.toNat] ++
  oV c.contacts.bodyContactPointSum ++ oV c.contacts.bodyContactNormalSum ++
  [bn c.slipMemory.active, c.slipMemory.lastTick.toNat, c.slipMemory.startTick.toNat,
   c.slipMemory.elapsedTicks.toNat, c.slipMemory.steeringMemoryTick.toNat,
   bn c.slipMemory.steeringMemorySlip] ++
  [engineStateCode c.gearedDrive.engineState, burnoutCode c.gearedDrive.burnoutPhase,
   bn c.gearedDrive.wheelSpeedOverrideActive] ++ oV c.gearedDrive.scaledCurrentForce ++
  oV c.gearedDrive.localSpeed ++
  [bn c.gearedDrive.inputWindowExceeded, if c.gearedDrive.shiftDirection == .down then 1 else 0,
   c.lastComputeForcesTick.toNat] ++
  oV c.forceAccumulators.force ++ oV c.forceAccumulators.impulse ++
  oV c.vehicle.water.boxLocal.center ++ oV c.vehicle.water.boxLocal.halfExtents ++
  [bn c.vehicle.water.splashPending] ++ oV c.vehicle.water.splashLocalSpeed

def rItem : R PhysicsItem := do
  let linear ← vec3
  let angular ← vec3
  let force ← vec3
  let torque ← vec3
  let localIso ← iso4
  let iso ← iso4
  let feedbackScale ← f32
  let friction ← f32
  pure { linearSpeed := linear, angularSpeed := angular, force := force, torque := torque,
         corpusLocalLocation := localIso, corpusLocation := iso,
         solidFeedbackScale := feedbackScale, solidLinearFluidFriction := friction }

def oItem (i : PhysicsItem) : List Nat :=
  oV i.linearSpeed ++ oV i.angularSpeed ++ oV i.force ++ oV i.torque ++
  oI i.corpusLocalLocation ++ oI i.corpusLocation ++
  [i.solidFeedbackScale.bits, i.solidLinearFluidFriction.bits]

def rWorld : R World := do
  let c ← rCarF
  let i ← rItem
  pure { car := c, item := i }

def oWorld (w : World) : List Nat := oCarF w.car ++ oItem w.item

/-! ### Stand-ins for the callees (the same definitions as the generator's) -/

/-- `AddVehicleCentralForce` (the item and the accumulators, in the generator's operand order). -/
def addCentralForce (w : World) (f : Vec3) : World :=
  let acc := w.car.forceAccumulators
  let accForce : Vec3 := ⟨acc.force.x + f.x, f.y + acc.force.y, f.z + acc.force.z⟩
  let i := w.item
  let itemForce : Vec3 := ⟨i.force.x + f.x, i.force.y + f.y, i.force.z + f.z⟩
  { car := { w.car with forceAccumulators := { acc with force := accForce } }, item := { i with force := itemForce } }

def addTorque (w : World) (t : Vec3) : World :=
  let i := w.item
  { w with item := { i with torque := ⟨i.torque.x + t.x, i.torque.y + t.y, i.torque.z + t.z⟩ } }

def addImpulse (w : World) (imp : Vec3) : World :=
  let acc := w.car.forceAccumulators
  let accImpulse : Vec3 := ⟨acc.impulse.x + imp.x, imp.y + acc.impulse.y, imp.z + acc.impulse.z⟩
  let i := w.item
  { car := { w.car with forceAccumulators := { acc with impulse := accImpulse } }, item := { i with linearSpeed := ⟨i.linearSpeed.x + imp.x, i.linearSpeed.y + imp.y, i.linearSpeed.z + imp.z⟩ } }

/-- The legacy model stand-ins (`ComputeForcesModel3`, and 4..6 which call it first). -/
def modelStandIn (n : Nat) (t : CarTuning) (w : World) (req : LegacyForceRequest) :
    World × CarTuning × LegacyForceRequest :=
  let mv := { req.materialVals with x := req.materialVals.x + flit "0.25" }
  let slip : Int := if req.hasGroundMaterial then 2 else 1
  let sf := req.dt * flit "2.0" + req.outSurfaceFeedback
  let req' := { req with materialVals := mv, outSlipFlag := slip, outSurfaceFeedback := sf }
  let w1 := addCentralForce w ⟨req.dt, req.visualSteerYaw, flit "3.0"⟩
  match n with
  | 4 => (addCentralForce w1 ⟨f0, f0, flit "4.0"⟩, t, req')
  | 5 => (addCentralForce w1 ⟨f0, flit "5.0", f0⟩, t, req')
  | 6 => (addCentralForce w1 ⟨flit "6.0", f0, f0⟩, t, req')
  | _ => (w1, t, req')

/-- The callee record of the stand-ins. The water zone and the material container are per case. -/
def standCallees (cont : SceneVehicleMaterialContainer) (hasZone : Bool) (surface : B32)
    (accept : Bool) : FeedbackCallees where
  isGroundContact := fun c => c.wheels.any (fun w => w.realTimeState.contactPresent)
  isAllWheelGroundContactId := fun c _ =>
    !c.wheels.isEmpty && c.wheels.all (fun w => w.realTimeState.contactPresent)
  isGroundContactId := fun c id =>
    match c.wheels.find? (fun w => w.realTimeState.contactPresent &&
        w.realTimeState.contactMaterial == id) with
    | some w => some (w.realTimeState.peerZAxisInCarLocal, w.realTimeState.peerCorpusId.value)
    | none => none
  addVehicleCentralForce := addCentralForce
  addVehicleTorque := addTorque
  addVehicleImpulse := addImpulse
  setVehicleLinearSpeed := fun w s => { w with item := { w.item with linearSpeed := s } }
  setVehicleAngularSpeed := fun w s => { w with item := { w.item with angularSpeed := s } }
  createFakeContacts := fun w => w
  integrateVehicle := fun w dt =>
    { w with item := { w.item with force := { w.item.force with y := w.item.force.y + dt } } }
  otherVehicleForces := fun w =>
    { w with item := { w.item with torque := { w.item.torque with z := w.item.torque.z + flit "0.25" } } }
  computeForcesModel := modelStandIn
  refreshCorpusesFromSolid := fun w => w
  waterZone := fun _ =>
    if hasZone then some { surfaceHeight := surface, acceptsRegion := fun _ _ _ _ => accept }
    else none
  waterSplash := fun c ls =>
    { c with vehicle := { c.vehicle with water := { c.vehicle.water with splashPending := true, splashLocalSpeed := ls } } }
  vehicleEventValue := fun _ ev => match ev with
    | .none => 5
    | .waterSplash => 7
  materialAt := fun _ id => cont.materialAt (UInt32.ofNat ((id * 3 + 1) % 8))
  surfaceCurrentPoint := fun s => s.currentIso.translation
  clearContactCarryStamp := fun w => w
  rouletteValue01 := fun tick period =>
    let remainder := UInt32.ofNat ((tick % period).toNat)
    u32f remainder / u32f (UInt32.ofNat period.toNat)
  rouletteBoostFactorFromValue01 := fun v => v + f1

/-! ### Cases (the input and output order of the generator's tests) -/

/-- The feedback ramp curves (`pKeys` without the bound flag). -/
def rRamps : R (FuncKeysReal × FuncKeysReal) := do
  let r1 ← rKeys
  let r0 ← rKeys
  pure (r1, r0)

/-- The tuning, read by `rTuning` (the `pT` encoding). -/
def tuningCase (f : CarTuning → R (List Nat)) : Case := do
  let t ← rTuning
  f t

def carCase (f : CarState → List Nat) : Case := do
  let c ← rCarF
  pure (f c)

def table : String → Option Case
  | "FBBODY" => some <| carCase fun c => oCarF (updateBodyContactSnapshot c)
  | "FBRESET" => some <| carCase fun c => oCarF (resetContactAccumulators c)
  | "FBWHEEL" => some <| do
      let c ← rCarF
      let cb := standCallees {} false f0 false
      pure (oCarF { c with wheels := c.wheels.set! 0 (updateWheelSnapshot cb c (c.wheels[0]!)) })
  | "FBMAT" => some <| do
      let cont ← rContainer
      let c ← rCarF
      pure (oCarF (updateMaterialFeedback (standCallees cont false f0 false) c))
  | "FBAFTER" => some <| do
      let cont ← rContainer
      let w ← rWorld
      pure (oCarF (afterContacts (standCallees cont false f0 false) w))
  | "FBGMAT" => some <| do
      let cont ← rContainer
      let c ← rCarF
      let (m, has) := computeVehicleGroundMaterialVals (standCallees cont false f0 false) c
      pure [m.x.bits, m.y.bits, m.z.bits, m.w.bits, bn has]
  | "FBSLOPE" => some <| do
      let t ← rTuning
      let n ← rV3
      let a ← f32
      let b ← f32
      let (ra, rb) := getSlopeAdherence t n a b
      pure [ra.bits, rb.bits]
  | "FBYAW" => some <| do
      let t ← rTuning
      let c ← rCarF
      let ls ← rV3
      pure [(computeVisualSteerYaw t c ls).bits]
  | "FBDYNA" => some <| do
      let t ← rTuning
      let w ← rWorld
      let ground ← bool
      pure (oItem (updateDynaParamsForGroundContact (standCallees {} false f0 false) t w ground).item)
  | "FBSCAN" => some <| do
      let c ← rCarF
      let (any, side) := scanWheelSideSpeedKillContacts c
      pure [bn any, bn side]
  | "FBLOWSPD" => some <| do
      let t ← rTuning
      let c ← rCarF
      let any ← bool
      pure (oCarF (updateLowSpeedFeedback t c any))
  | "FBKILL" => some <| do
      let t ← rTuning
      let w ← rWorld
      let side ← bool
      let ls ← rV3
      let (ls', w') := killSideSpeedForTaggedContact (standCallees {} false f0 false) t w side ls
      pure (oV ls' ++ oWorld w')
  | "FBSPECIAL" => some <| do
      let t ← rTuning
      let w ← rWorld
      let cf ← rV3
      let tick ← nat32
      let ground ← bool
      pure (oWorld (applySpecialContactResponse (standCallees {} false f0 false) t w cf tick ground))
  | "FBIMPACT" => some <| do
      let t ← rTuning
      let c ← rCarF
      pure (oCarF (updateImpactStates t c))
  | "FBTURBOC" => some <| do
      let t ← rTuning
      let w ← rWorld
      let tick ← nat32
      pure (oWorld (processTurboContacts (standCallees {} false f0 false) t w tick))
  | "FBTURBOU" => some <| do
      let c ← rCarF
      let tick ← nat32
      pure (oCarF (updateTurbo c tick))
  | "FBTURBOE" => some <| do
      let c ← rCarF
      let tick ← nat32
      let duration ← nat32
      let impulse ← f32
      let nextType ← nat
      let source ← nat32
      pure (oCarF (enableTurbo (standCallees {} false f0 false) c tick duration impulse
        (turboOf nextType) source))
  | "FBSPRING" => some <| do
      let c ← rCarF
      let s ← rSpringW
      let dt ← f32
      let sf ← f32
      let si ← f32
      let invert ← bool
      pure (oS (updateFeedbackSpringAxis c.feedback s dt sf si invert))
  | "FBTAIL" => some <| do
      let t ← rTuning
      let (r1, r0) ← rRamps
      let w ← rWorld
      let dt ← f32
      let ls ← rV3
      let sfo ← rV3
      let sio ← rV3
      let surf ← f32
      pure (oWorld (updateFeedbackTail (standCallees {} false f0 false) t w dt ls sfo sio surf r0 r1))
  | "FBCLAMP" => some <| do
      let w ← rWorld
      let ls ← rV3
      let (ls', w') := clampLinearSpeed (standCallees {} false f0 false) w ls
      pure (ls'.x.bits :: ls'.y.bits :: ls'.z.bits :: oItem w'.item)
  | "FBAIR" => some <| do
      let t ← rTuning
      let w ← rWorld
      let ang ← rV3
      let tick ← nat32
      let ground ← bool
      let reset ← bool
      pure (oWorld (computeAirControl (standCallees {} false f0 false) t w ang tick ground reset))
  | "FBSPLASH" => some <| do
      let t ← rTuning
      let w ← rWorld
      let iso ← iso4
      let ls ← rV3
      let ci ← f32
      pure (oWorld (applyWaterSplashImpulse (standCallees {} false f0 false) t w iso ls ci))
  | "FBWATER" => some <| do
      let t ← rTuning
      let w ← rWorld
      let f ← rV3
      let hasZone ← bool
      let surf ← f32
      let accept ← bool
      let (w', ret) := applyWaterForces (standCallees {} hasZone surf accept) t w f
      pure (bn ret :: oWorld w')
  | "FBFRIC" => some <| do
      let t ← rTuning
      let w ← rWorld
      let speed ← rV3
      let tick ← nat32
      let (w', t') := applyFrictionForces (standCallees {} false f0 false) t w speed tick
      pure (oWorld w' ++ oTuning t')
  | "FBZERO" => some <| do
      let w ← rWorld
      pure (oItem (setZeroDynamics w).item)
  | "FBFORCES" => some <| do
      let t ← rTuning
      let (r1, r0) ← rRamps
      let cont ← rContainer
      let w ← rWorld
      let dt ← f32
      let tick ← nat32
      let (w', t') := computeForces (standCallees cont false f0 false) t r0 r1 w dt tick
      pure (oWorld w' ++ oTuning t')
  | _ => none

end VFeedbackHarness

open VFeedbackHarness in
def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/vfeedback_vectors.txt") table
