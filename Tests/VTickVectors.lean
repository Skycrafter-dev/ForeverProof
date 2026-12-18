/-
  Whole-tick differential test: ForeverValidator's Reference runtime (`ReplaySimulationRuntime::Step`) against
  `Forever.Engine.Runtime.tick` on real A10 states. Vectors: harness/vtick_vectors.txt and the static map
  harness/vtick_map.txt, both written by harness/vtick_vectors.cpp (build: harness/build_vtick.sh).

  Usage: vtick harness/vtick_vectors.txt [--roundtrip] [--lines 100,500] [--horizons 1,10]
    (--lines picks start ticks, --horizons the tick counts compared; default: every line, horizons 1,10,100.
     The horizons run as one chain per line, so a full line costs 100 `tick` calls.)
    (the map is vtick_map.txt next to the vectors file)

  Every vectors line is   N | start state | 100 tick inputs | state after 1 | after 10 | after 100
  with the word layouts documented in harness/vtick_vectors.cpp:
    MAP words  version, Sitems Scorpuses Ssolids Strees, the world (`encWorld` of harness/coll_vectors.cpp:
               items, corpuses, zones, fields, solids, solid trees, trees, collision zones, buffers, callback
               kinds), physics-world zone id, vehicle body ids, wheel local trees, environment, scene mobils,
               checkpoint triggers, tuning (`pT`), vehicle struct, vehicle materials.
    DYN words  (a state) scalars, heap tables overlaid on the map (items/corpuses/solids/trees beyond the
               static counts; zones, fields, collision zones without the static octree cells, buffers whole),
               mobil flags, the car (`CSceneVehicleCar::RuntimeClone` + wheel tree ids), tuning, vehicle
               struct curves, race state, wheel-surface flags.
  `--roundtrip` decodes every state and re-encodes it without calling `tick`: the words must be identical
  (this checks the decoder/encoder pair and the layout independently of the engine); the map is re-encoded
  too. Without it the test runs `tick` 1, 10 and 100 times per line and compares word by word.

  The reader never indexes out of range (an exhausted word list sets the `overrun` flag and fails the test).
-/
import Core.Engine.Runtime.Wiring
import Uberbug.Model
import Uberbug.SpeedGain
open Forever Engine

namespace VT

/-! ### Reader over the input words (own copy of Tests/Harness.lean's reader, on an array) -/

structure RS where
  arr : Array Nat
  pos : Nat := 0
  over : Bool := false

abbrev R := StateM RS

def word : R Nat := fun s =>
  match s.arr[s.pos]? with
  | some w => (w, { s with pos := s.pos + 1 })
  | none => (0, { s with over := true })

def f32 : R B32 := do pure ⟨← word⟩
def bool : R Bool := do pure ((← word) != 0)
def vec3 : R Vec3 := do pure ⟨← f32, ← f32, ← f32⟩
def vec4 : R Vec4 := do pure ⟨← f32, ← f32, ← f32, ← f32⟩
def quat : R Quat := do pure ⟨← f32, ← f32, ← f32, ← f32⟩
def mat3 : R Mat3 := do pure ⟨← vec3, ← vec3, ← vec3⟩
def iso4 : R Iso4 := do pure ⟨← mat3, ← vec3⟩
def spring : R Spring := do pure ⟨← f32, ← f32, ← f32, ← f32, ← f32⟩
def nat : R Nat := word

def oF (x : B32) : List Nat := [x.bits]
def oB (b : Bool) : List Nat := [if b then 1 else 0]
def oV (v : Vec3) : List Nat := [v.x.bits, v.y.bits, v.z.bits]
def oV4 (v : Vec4) : List Nat := [v.x.bits, v.y.bits, v.z.bits, v.w.bits]
def oQ (q : Quat) : List Nat := [q.w.bits, q.x.bits, q.y.bits, q.z.bits]
def oM (m : Mat3) : List Nat := oV m.basisX ++ oV m.basisY ++ oV m.basisZ
def oI (t : Iso4) : List Nat := oM t.rotation ++ oV t.translation
def oS (s : Spring) : List Nat := [s.stiffness.bits, s.damping.bits, s.value.bits, s.target.bits, s.velocity.bits]

/-! ===== copied from Tests/VehTuneVectors.lean (curves, tuning) ===== -/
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

/-! ===== copied from Tests/VehTuneVectors.lean (material, struct) ===== -/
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
         fakeContactBitmap := if bitmap == 1 then some 0 else none,
         fakeContactPeriodX := px, fakeContactPeriodZ := pz, fakeContactSpeedScale := sspeed,
         fakeContactDepthMax := sdepth, feedbackSpeedDivisor := fsd, feedbackScale := fsv,
         materialNaturalId := nat }

def oMat (m : SceneVehicleMaterial) : List Nat :=
  [m.blendableVals.x.bits, m.blendableVals.y.bits, m.blendableVals.z.bits, m.blendableVals.w.bits,
   bn m.fakeContactBitmap.isSome, m.fakeContactPeriodX.bits, m.fakeContactPeriodZ.bits,
   m.fakeContactSpeedScale.bits, m.fakeContactDepthMax.bits, m.feedbackSpeedDivisor.bits,
   m.feedbackScale.bits, m.materialNaturalId.toNat]

def rFakeContactBitmap : R FakeContactBitmapData := do
  let available ← bool
  let width ← nat
  let height ← nat
  let mut px := ByteArray.emptyWithCapacity (width * height)
  for _ in [0:width * height] do
    px := px.push (← nat).toUInt8
  pure { available, width, height, pixels := px }

/-- The materials, then the fake-contact texture of each material that has one (in material
    order); a material's `fakeContactBitmap` is the index of its texture. -/
def rContainer : R SceneVehicleMaterialContainer := do
  let n ← nat
  let mut ms : Array SceneVehicleMaterial := #[]
  for _ in [0:n] do
    ms := ms.push (← rMat)
  let mut bitmaps : Array FakeContactBitmapData := #[]
  let mut ms' : Array SceneVehicleMaterial := #[]
  for m in ms do
    if m.fakeContactBitmap.isSome then
      ms' := ms'.push { m with fakeContactBitmap := some bitmaps.size.toUInt64 }
      bitmaps := bitmaps.push (← rFakeContactBitmap)
    else ms' := ms'.push m
  pure { materials := ms', fakeContactBitmaps := bitmaps }

def oContainer (c : SceneVehicleMaterialContainer) : List Nat :=
  [c.materials.size] ++ c.materials.toList.foldr (fun m acc => oMat m ++ acc) [] ++
    (c.fakeContactBitmaps.toList.flatMap fun b =>
      [bn b.available, b.width, b.height] ++ b.pixels.toList.map (·.toNat))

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

/-! ===== copied from Tests/VHandlingVectors.lean (car state, clone) ===== -/
/-! ### Enums (the C++ numbering) -/

def engState : Nat → EngineControlState
  | 1 => .gearShift | 2 => .forwardTransition | 3 => .reverseTransition | 4 => .burnoutHold
  | _ => .steady
def engCode : EngineControlState → Nat
  | .steady => 0 | .gearShift => 1 | .forwardTransition => 2 | .reverseTransition => 3
  | .burnoutHold => 4
def shiftOf : Nat → ShiftDirection | 1 => .down | _ => .up
def shiftCode : ShiftDirection → Nat | .up => 0 | .down => 1
def impactOf : Nat → ImpactState | 1 => .low | 2 => .high | _ => .none
def impactCode : ImpactState → Nat | .none => 0 | .low => 1 | .high => 2
def burnOf : Nat → BurnoutPhase | 1 => .timedSpin | 2 => .circularDrift | 3 => .exitFade | _ => .inactive
def burnCode : BurnoutPhase → Nat
  | .inactive => 0 | .timedSpin => 1 | .circularDrift => 2 | .exitFade => 3
def turboOf : Nat → TurboType | 1 => .direct | 2 => .roulette | _ => .inactive
def turboCode : TurboType → Nat | .inactive => 0 | .direct => 1 | .roulette => 2
def radOf : Nat → RadiusSteeringPhase | 1 => .directInput | 2 => .capturedSlipAngle | _ => .idle
def radCode : RadiusSteeringPhase → Nat | .idle => 0 | .directInput => 1 | .capturedSlipAngle => 2
def specOf : Nat → SpecialContactMode | 1 => .impulseFromForce | 2 => .solidFeedback | 3 => .turbo | _ => .none
def specCode : SpecialContactMode → Nat
  | .none => 0 | .impulseFromForce => 1 | .solidFeedback => 2 | .turbo => 3

/-! ### Decoders (the order of `pCarFull` / `pCloneFull` in harness/vhandling_vectors.cpp) -/

def rWS : R WheelState := do
  let a ← f32
  let b ← f32
  let c ← f32
  let m ← nat
  let cp ← bool
  let sl ← bool
  let wsp ← vec3
  let lsp ← vec3
  let vr ← mat3
  let rnc ← bool
  let rncp ← vec3
  pure { damperAbsorb := a, wheelSpinAngle := b, currentVisualSteerAngle := c, contactMaterial := m,
         contactPresent := cp, slipping := sl, worldSurfacePoint := wsp, localSurfacePoint := lsp,
         visualRotation := vr, rejectedNormalContact := rnc, rejectedNormalContactPoint := rncp }

def rRTS : R RealTimeState := do
  let dA ← f32
  let dV ← f32
  let mY ← f32
  let vr ← mat3
  let cf ← mat3
  let lcp ← vec3
  let was ← f32
  let cpr ← bool
  let cm ← nat
  let sl ← bool
  let pz ← vec3
  let ns ← nat32
  let acn ← vec3
  let spin ← f32
  let cur ← f32
  let tgt ← f32
  let rnc ← bool
  let rncp ← vec3
  pure { damperAbsorb := dA, damperVelocity := dV, maxReplacementY := mY, visualRotation := vr,
         contactFrame := cf, latestContactPoint := lcp, wheelAngularSpeed := was, contactPresent := cpr,
         contactMaterial := cm, slipping := sl, peerZAxisInCarLocal := pz, contactNormalSampleCount := ns,
         accumulatedContactNormal := acn, wheelSpinAngle := spin, currentVisualSteerAngle := cur,
         targetVisualSteerAngle := tgt, rejectedNormalContact := rnc, rejectedNormalContactPoint := rncp }

def rWheel : R SimulationWheel := do
  let kl ← bool
  let axle ← nat
  let rr ← f32
  let cur ← iso4
  let rest ← iso4
  let fap ← vec3
  let rts ← rRTS
  let pp ← rWS
  let cp ← rWS
  let pa ← rWS
  let aS ← rWS
  pure { killsLateralSpeedOnContact := kl, axle := if axle == 1 then .front else .rear,
         rollingRadius := rr, surfaceHandler := { currentIso := cur, restIso := rest },
         forceApplicationPoint := fap, realTimeState := rts, previousPhysicsState := pp,
         currentPhysicsState := cp, previousAsyncState := pa, asyncState := aS }

def rVS : R VehicleState := do
  let fs ← f32
  let ss ← f32
  let sc ← f32
  let la ← f32
  let lb ← f32
  let ta ← nat32
  let tp ← f32
  let wso ← nat32
  let sfa ← f32
  let fss ← f32
  let ffs ← f32
  let r1 ← f32
  let r0 ← f32
  let ci ← iso4
  let vev ← nat32
  let wsc ← nat32
  let llv ← vec3
  let mfs ← f32
  let mfi ← f32
  pure { forwardSpeed := fs, sideSpeed := ss, steeringControl := sc, lowSpeedGateA := la,
         lowSpeedGateB := lb, turboActive := ta, turboProgressRatio := tp, wheelSpeedOverrideActive := wso,
         surfaceFeedbackAccumulator := sfa, feedbackSideSpringValue := fss, feedbackForwardSpringValue := ffs,
         feedbackRamp1 := r1, feedbackRamp0 := r0, corpusIso := ci, vehicleEvent0Value := vev,
         waterSplashEventCounter := wsc, localLinearSpeed := llv, materialFeedbackSpeed := mfs,
         materialFeedbackIntensity := mfi }

def rVSC : R VehicleCarState := do
  let base ← rVS
  let eim ← f32
  let acr ← bool
  let ecs ← nat
  let sd ← nat
  let hwc ← bool
  let hbc ← bool
  let bcva ← f32
  let bczp ← bool
  let bcha ← f32
  let ngfg ← bool
  pure { base := base, engineInputMemory := eim, airControlRefreshMemory := acr,
         engineControlState := engState ecs, shiftDirection := shiftOf sd, hasWheelContact := hwc,
         hasBodyContact := hbc, bodyContactVerticalAngle := bcva, bodyContactZPositive := bczp,
         bodyContactHorizontalAngle := bcha, noGroundFrictionGuard := ngfg }

def rControls : R Controls := do
  let la ← f32
  let lb ← f32
  let sc ← f32
  let sg ← f32
  let cs ← f32
  let ff ← bool
  let sm ← nat
  let ngfg ← bool
  pure { lowSpeedGateA := la, lowSpeedGateB := lb, steeringControl := sc,
         specialContactResponseGate := sg, currentSteering := cs, forcedLowSpeedFriction := ff,
         specialContactResponseMode := specOf sm, noGroundFrictionGuard := ngfg }

def rSpring : R Spring := spring

def rFeedback : R FeedbackState := do
  let fwd ← rSpring
  let sid ← rSpring
  let r0 ← f32
  let r1 ← f32
  let sdl ← f32
  let svl ← f32
  let svv ← f32
  let sa ← f32
  pure { forwardSpring := fwd, sideSpring := sid, ramp0 := r0, ramp1 := r1, springDriveLimit := sdl,
         springVelocityLimit := svl, springValueLimit := svv, surfaceAccumulator := sa }

def rIntegration : R IntegrationFlags := do
  let a ← bool
  let b ← bool
  let c ← bool
  let d ← bool
  let e ← bool
  let f ← bool
  pure { updateWheelVisuals := a, integrateWheels := b, integrateEngine := c, zeroHorizontalSpeed := d,
         speedBlocked := e, speedBlockedSecondary := f }

def rEngine : R EngineState := do
  let emax ← f32
  let lg ← f32
  let lf ← f32
  let lfo ← f32
  let eim ← f32
  let tti ← f32
  let srs ← f32
  let sc ← f32
  let ub ← bool
  let gi ← nat
  pure { engineInputMax := emax, lowSpeedFeedbackGateScale := lg, lowSpeedFeedbackFrictionScale := lf,
         lowSpeedFeedbackForce := lfo, engineInputMemory := eim, targetTransmissionInput := tti,
         slipRpmScale := srs, shiftCooldown := sc, useLowSpeedGateB := ub, gearIndex := Int.ofNat gi }

def rTurbo : R TurboState := do
  let rto ← nat32
  let pr ← f32
  let imp ← f32
  let st ← nat32
  let en ← nat32
  let ty ← nat
  let t2 ← f32
  pure { rouletteTickOrigin := rto, progressRatio := pr, impulseScale := imp, startTick := st,
         endTick := en, type := turboOf ty, type2Phase := t2 }

def rAir : R AirControlState := do
  let rm ← bool
  let mt ← nat32
  let ma ← vec3
  pure { refreshMemory := rm, memoryTick := mt, memoryAngular := ma }

def rContacts : R ContactsState := do
  let bis ← nat
  let lbm ← nat
  let lwm ← nat
  let bcp ← bool
  let lsca ← bool
  let lslt ← nat32
  let scu ← nat32
  let fwi ← nat
  let rwi ← nat
  let prw ← nat
  let pfw ← nat
  let pbi ← nat
  let pwm ← nat
  let pbm ← nat
  let fwb ← f32
  let rwb ← f32
  let bib ← f32
  let wcc ← nat32
  let bcc ← nat32
  let bcps ← vec3
  let bcns ← vec3
  pure { bodyImpactState := impactOf bis, lastBodyContactMaterial := lbm, lastWheelContactMaterial := lwm,
         bodyContactPresent := bcp, lateralSlowDownContactActive := lsca, lateralSlowDownLastTick := lslt,
         specialContactImpulseCooldownUntil := scu, frontWheelImpactState := impactOf fwi,
         rearWheelImpactState := impactOf rwi, peakRearWheelImpactState := impactOf prw,
         peakFrontWheelImpactState := impactOf pfw, peakBodyImpactState := impactOf pbi,
         peakWheelImpactMaterial := pwm, peakBodyImpactMaterial := pbm, frontWheelImpactBucket := fwb,
         rearWheelImpactBucket := rwb, bodyImpactBucket := bib, wheelContactCount := wcc,
         bodyContactCount := bcc, bodyContactPointSum := bcps, bodyContactNormalSum := bcns }

def rRadius : R RadiusSteeringState := do
  let sa ← f32
  let pss ← f32
  let ph ← nat
  pure { steerAngle := sa, previousSteerSign := pss, phase := radOf ph }

def rSlip : R SlipMemoryState := do
  let a ← bool
  let l ← nat32
  let s ← nat32
  let e ← nat32
  let st ← nat32
  let ss ← bool
  pure { active := a, lastTick := l, startTick := s, elapsedTicks := e, steeringMemoryTick := st,
         steeringMemorySlip := ss }

def rGeared : R GearedDriveState := do
  let es ← nat
  let bp ← nat
  let wso ← bool
  let fi ← iso4
  let scf ← vec3
  let bc ← vec3
  let bbr ← f32
  let btr ← f32
  let bst ← nat32
  let bes ← nat32
  let bcn ← vec3
  let bd ← f32
  let ls ← vec3
  let ass ← f32
  let wdsi ← bool
  let iwe ← bool
  let sd ← nat
  let wls ← f32
  pure { engineState := engState es, burnoutPhase := burnOf bp, wheelSpeedOverrideActive := wso,
         frameIso := fi, scaledCurrentForce := scf, burnoutCenter := bc, burnoutBaseRadius := bbr,
         burnoutTargetRadius := btr, burnoutStartTick := bst, burnoutExitStartTick := bes,
         burnoutContactNormal := bcn, burnoutDirection := bd, localSpeed := ls,
         activeSteerSlowDownScale := ass, wheelDriveSpeedInhibited := wdsi, inputWindowExceeded := iwe,
         shiftDirection := shiftOf sd, wheelLongitudinalSpan := wls }

def rAccum : R ForceAccumulators := do
  let f ← vec3
  let i ← vec3
  pure { force := f, impulse := i }

/-- The vehicle fields of the car encoding: `updateAsync`, `networked`, `predictionDelayTicks`,
    `asyncPeriodSeconds`, then the water box, splash flag and splash speed. -/
def rVehicleCore : R (Bool × Bool × UInt32 × B32) := do
  let ua ← bool
  let nw ← bool
  let pd ← nat32
  let aps ← f32
  pure (ua, nw, pd, aps)

def rWaterFull : R WaterState := do
  let c ← vec3
  let h ← vec3
  let sp ← bool
  let sls ← vec3
  pure { boxLocal := { center := c, halfExtents := h }, splashPending := sp, splashLocalSpeed := sls }

/-- `pCarFull`. -/
def rCar : R CarState := do
  let (ua, nw, pd, aps) ← rVehicleCore
  let water ← rWaterFull
  let n ← nat
  let mut ws : Array SimulationWheel := #[]
  for _ in [0:n] do
    ws := ws.push (← rWheel)
  let obs ← nat
  let controls ← rControls
  let feedback ← rFeedback
  let lsc ← f32
  let integration ← rIntegration
  let fp ← rVSC
  let fc ← rVSC
  let fac ← rVSC
  let fap ← rVSC
  let engine ← rEngine
  let rgst ← f32
  let turbo ← rTurbo
  let air ← rAir
  let contacts ← rContacts
  let radius ← rRadius
  let slip ← rSlip
  let geared ← rGeared
  let lcft ← nat32
  let mut dps : Array DynaPart := #[]
  for _ in [0:4] do
    let sp ← rSpring
    dps := dps.push { spring := sp }
  let acc ← rAccum
  pure { vehicle := { updateAsync := ua, networked := nw, predictionDelayTicks := pd,
                      asyncPeriodSeconds := aps, water := water },
         wheels := ws, wheelSurfaceObserver := if obs == 0 then none else some (obs - 1),
         controls := controls, feedback := feedback, linearSpeedCap := lsc, integration := integration,
         frameHistory := { physicsPrevious := fp, physicsCurrent := fc, asyncCurrent := fac, asyncPrevious := fap },
         engine := engine, reverseGearSpeedThreshold := rgst, turbo := turbo, airControl := air,
         contacts := contacts, radiusSteering := radius, slipMemory := slip, gearedDrive := geared,
         lastComputeForcesTick := lcft, dynaParts := dps, forceAccumulators := acc }

/-- `pCloneFull`: the clone carries the four vehicle fields, then the car fields. -/
def rClone : R CarRuntimeClone := do
  let (ua, nw, pd, aps) ← rVehicleCore
  let n ← nat
  let mut ws : Array SimulationWheel := #[]
  for _ in [0:n] do
    ws := ws.push (← rWheel)
  let controls ← rControls
  let feedback ← rFeedback
  let lsc ← f32
  let integration ← rIntegration
  let fp ← rVSC
  let fc ← rVSC
  let fac ← rVSC
  let fap ← rVSC
  let engine ← rEngine
  let rgst ← f32
  let turbo ← rTurbo
  let air ← rAir
  let contacts ← rContacts
  let radius ← rRadius
  let slip ← rSlip
  let geared ← rGeared
  let lcft ← nat32
  let mut sps : Array Spring := #[]
  for _ in [0:4] do
    let sp ← rSpring
    sps := sps.push sp
  let acc ← rAccum
  pure { vehicle := { updateAsync := ua, networked := nw, predictionDelayTicks := pd, asyncPeriodSeconds := aps },
         wheels := ws, controls := controls, feedback := feedback, linearSpeedCap := lsc,
         integration := integration,
         frameHistory := { physicsPrevious := fp, physicsCurrent := fc, asyncCurrent := fac, asyncPrevious := fap },
         engine := engine, reverseGearSpeedThreshold := rgst, turbo := turbo, airControl := air,
         contacts := contacts, radiusSteering := radius, slipMemory := slip, gearedDrive := geared,
         lastComputeForcesTick := lcft, dynaPartSprings := sps, forceAccumulators := acc }

/-! ### Encoders (the same order) -/

def oSpr (s : Spring) : List Nat := oS s
def oWS (s : WheelState) : List Nat :=
  [s.damperAbsorb.bits, s.wheelSpinAngle.bits, s.currentVisualSteerAngle.bits, s.contactMaterial,
   bn s.contactPresent, bn s.slipping] ++ oV s.worldSurfacePoint ++ oV s.localSurfacePoint ++
    oM s.visualRotation ++ [bn s.rejectedNormalContact] ++ oV s.rejectedNormalContactPoint
def oRTS (r : RealTimeState) : List Nat :=
  [r.damperAbsorb.bits, r.damperVelocity.bits, r.maxReplacementY.bits] ++ oM r.visualRotation ++
    oM r.contactFrame ++ oV r.latestContactPoint ++ [r.wheelAngularSpeed.bits, bn r.contactPresent,
    r.contactMaterial, bn r.slipping] ++ oV r.peerZAxisInCarLocal ++ [r.contactNormalSampleCount.toNat] ++
    oV r.accumulatedContactNormal ++ [r.wheelSpinAngle.bits, r.currentVisualSteerAngle.bits,
    r.targetVisualSteerAngle.bits, bn r.rejectedNormalContact] ++ oV r.rejectedNormalContactPoint
def oWheel (w : SimulationWheel) : List Nat :=
  [bn w.killsLateralSpeedOnContact, if w.axle == .front then 1 else 0, w.rollingRadius.bits] ++
    oI w.surfaceHandler.currentIso ++ oI w.surfaceHandler.restIso ++ oV w.forceApplicationPoint ++
    oRTS w.realTimeState ++ oWS w.previousPhysicsState ++ oWS w.currentPhysicsState ++
    oWS w.previousAsyncState ++ oWS w.asyncState
def oVS (s : VehicleState) : List Nat :=
  [s.forwardSpeed.bits, s.sideSpeed.bits, s.steeringControl.bits, s.lowSpeedGateA.bits,
   s.lowSpeedGateB.bits, s.turboActive.toNat, s.turboProgressRatio.bits, s.wheelSpeedOverrideActive.toNat,
   s.surfaceFeedbackAccumulator.bits, s.feedbackSideSpringValue.bits, s.feedbackForwardSpringValue.bits,
   s.feedbackRamp1.bits, s.feedbackRamp0.bits] ++ oI s.corpusIso ++
    [s.vehicleEvent0Value.toNat, s.waterSplashEventCounter.toNat] ++ oV s.localLinearSpeed ++
    [s.materialFeedbackSpeed.bits, s.materialFeedbackIntensity.bits]
def oVSC (s : VehicleCarState) : List Nat :=
  oVS s.base ++ [s.engineInputMemory.bits, bn s.airControlRefreshMemory, engCode s.engineControlState,
    shiftCode s.shiftDirection, bn s.hasWheelContact, bn s.hasBodyContact,
    s.bodyContactVerticalAngle.bits, bn s.bodyContactZPositive, s.bodyContactHorizontalAngle.bits,
    bn s.noGroundFrictionGuard]
def oControls (c : Controls) : List Nat :=
  [c.lowSpeedGateA.bits, c.lowSpeedGateB.bits, c.steeringControl.bits, c.specialContactResponseGate.bits,
   c.currentSteering.bits, bn c.forcedLowSpeedFriction, specCode c.specialContactResponseMode,
   bn c.noGroundFrictionGuard]
def oFeedback (f : FeedbackState) : List Nat :=
  oS f.forwardSpring ++ oS f.sideSpring ++ [f.ramp0.bits, f.ramp1.bits, f.springDriveLimit.bits,
    f.springVelocityLimit.bits, f.springValueLimit.bits, f.surfaceAccumulator.bits]
def oIntegration (i : IntegrationFlags) : List Nat :=
  [bn i.updateWheelVisuals, bn i.integrateWheels, bn i.integrateEngine, bn i.zeroHorizontalSpeed,
   bn i.speedBlocked, bn i.speedBlockedSecondary]
def oEngine (e : EngineState) : List Nat :=
  [e.engineInputMax.bits, e.lowSpeedFeedbackGateScale.bits, e.lowSpeedFeedbackFrictionScale.bits,
   e.lowSpeedFeedbackForce.bits, e.engineInputMemory.bits, e.targetTransmissionInput.bits,
   e.slipRpmScale.bits, e.shiftCooldown.bits, bn e.useLowSpeedGateB, e.gearIndex.toNat]
def oTurbo (t : TurboState) : List Nat :=
  [t.rouletteTickOrigin.toNat, t.progressRatio.bits, t.impulseScale.bits, t.startTick.toNat,
   t.endTick.toNat, turboCode t.type, t.type2Phase.bits]
def oAir (a : AirControlState) : List Nat := [bn a.refreshMemory, a.memoryTick.toNat] ++ oV a.memoryAngular
def oContacts (c : ContactsState) : List Nat :=
  [impactCode c.bodyImpactState, c.lastBodyContactMaterial, c.lastWheelContactMaterial, bn c.bodyContactPresent,
   bn c.lateralSlowDownContactActive, c.lateralSlowDownLastTick.toNat, c.specialContactImpulseCooldownUntil.toNat,
   impactCode c.frontWheelImpactState, impactCode c.rearWheelImpactState,
   impactCode c.peakRearWheelImpactState, impactCode c.peakFrontWheelImpactState,
   impactCode c.peakBodyImpactState, c.peakWheelImpactMaterial, c.peakBodyImpactMaterial,
   c.frontWheelImpactBucket.bits, c.rearWheelImpactBucket.bits, c.bodyImpactBucket.bits,
   c.wheelContactCount.toNat, c.bodyContactCount.toNat] ++ oV c.bodyContactPointSum ++ oV c.bodyContactNormalSum
def oRadius (r : RadiusSteeringState) : List Nat := [r.steerAngle.bits, r.previousSteerSign.bits, radCode r.phase]
def oSlip (s : SlipMemoryState) : List Nat :=
  [bn s.active, s.lastTick.toNat, s.startTick.toNat, s.elapsedTicks.toNat, s.steeringMemoryTick.toNat,
   bn s.steeringMemorySlip]
def oGeared (g : GearedDriveState) : List Nat :=
  [engCode g.engineState, burnCode g.burnoutPhase, bn g.wheelSpeedOverrideActive] ++ oI g.frameIso ++
    oV g.scaledCurrentForce ++ oV g.burnoutCenter ++ [g.burnoutBaseRadius.bits, g.burnoutTargetRadius.bits,
    g.burnoutStartTick.toNat, g.burnoutExitStartTick.toNat] ++ oV g.burnoutContactNormal ++
    [g.burnoutDirection.bits] ++ oV g.localSpeed ++ [g.activeSteerSlowDownScale.bits,
    bn g.wheelDriveSpeedInhibited, bn g.inputWindowExceeded, shiftCode g.shiftDirection,
    g.wheelLongitudinalSpan.bits]
def oAccum (a : ForceAccumulators) : List Nat := oV a.force ++ oV a.impulse

def oCar (c : CarState) : List Nat :=
  [bn c.vehicle.updateAsync, bn c.vehicle.networked, c.vehicle.predictionDelayTicks.toNat,
   c.vehicle.asyncPeriodSeconds.bits] ++ oV c.vehicle.water.boxLocal.center ++
    oV c.vehicle.water.boxLocal.halfExtents ++ [bn c.vehicle.water.splashPending] ++
    oV c.vehicle.water.splashLocalSpeed ++
  [c.wheels.size] ++ (c.wheels.toList.map oWheel).flatten ++
  [(match c.wheelSurfaceObserver with | none => 0 | some i => i + 1)] ++
  oControls c.controls ++ oFeedback c.feedback ++ [c.linearSpeedCap.bits] ++ oIntegration c.integration ++
  oVSC c.frameHistory.physicsPrevious ++ oVSC c.frameHistory.physicsCurrent ++
  oVSC c.frameHistory.asyncCurrent ++ oVSC c.frameHistory.asyncPrevious ++ oEngine c.engine ++
  [c.reverseGearSpeedThreshold.bits] ++ oTurbo c.turbo ++ oAir c.airControl ++ oContacts c.contacts ++
  oRadius c.radiusSteering ++ oSlip c.slipMemory ++ oGeared c.gearedDrive ++
  [c.lastComputeForcesTick.toNat] ++ (c.dynaParts.toList.map (fun p => oS p.spring)).flatten ++
  oAccum c.forceAccumulators

def oClone (k : CarRuntimeClone) : List Nat :=
  [bn k.vehicle.updateAsync, bn k.vehicle.networked, k.vehicle.predictionDelayTicks.toNat,
   k.vehicle.asyncPeriodSeconds.bits, k.wheels.size] ++ (k.wheels.toList.map oWheel).flatten ++
  oControls k.controls ++ oFeedback k.feedback ++ [k.linearSpeedCap.bits] ++ oIntegration k.integration ++
  oVSC k.frameHistory.physicsPrevious ++ oVSC k.frameHistory.physicsCurrent ++
  oVSC k.frameHistory.asyncCurrent ++ oVSC k.frameHistory.asyncPrevious ++ oEngine k.engine ++
  [k.reverseGearSpeedThreshold.bits] ++ oTurbo k.turbo ++ oAir k.airControl ++ oContacts k.contacts ++
  oRadius k.radiusSteering ++ oSlip k.slipMemory ++ oGeared k.gearedDrive ++
  [k.lastComputeForcesTick.toNat] ++ (k.dynaPartSprings.toList.map oS).flatten ++ oAccum k.forceAccumulators

/-! ===== copied from Tests/CollVectors.lean (collision heap) ===== -/

/-- Option pointer: 0 for none, index + 1 otherwise. -/
def oOpt (o : Option Nat) : List Nat :=
  match o with
  | none => [0]
  | some n => [n + 1]

def rOpt : R (Option Nat) := do
  let w ← word
  pure (if w == 0 then none else some (w - 1))

def oDynEnum : EDynamicType → Nat
  | .linearOnly => 0
  | .fullAngularDynamics => 1
  | .frozen => 2

def rDynEnum : R EDynamicType := do
  let w ← word
  pure (if w == 0 then .linearOnly else if w == 1 then .fullAngularDynamics else .frozen)

/-! ### Dynamic body -/

def rStateD : R HmsStateDyna := do
  let rq ← quat
  let r ← mat3
  let p ← vec3
  let ls ← vec3
  let lc ← vec3
  let av ← vec3
  let fo ← vec3
  let tq ← vec3
  let iw ← mat3
  let tv ← bool
  let tls ← vec3
  pure ⟨rq, r, p, ls, lc, av, fo, tq, iw, tv, tls⟩

def oStateD (s : HmsStateDyna) : List Nat :=
  oQ s.rotationQuat ++ oM s.rotation ++ oV s.position ++ oV s.linearSpeed ++
    oV s.linearCorrectionSpeed ++ oV s.angularSpeed ++ oV s.force ++ oV s.torque ++
    oM s.inverseInertiaWorld ++ [bn s.tweakedLinearSpeedValid] ++ oV s.tweakedLinearSpeed

def rParamsD : R HmsDynaParams := do
  let mass ← f32
  let body ← mat3
  let ld ← f32
  let ad ← f32
  let msd ← f32
  let fs ← f32
  let com ← vec3
  pure ⟨mass, body, ld, ad, msd, fs, com⟩

def oParamsD (p : HmsDynaParams) : List Nat :=
  [p.mass.bits] ++ oM p.bodyInertiaLike ++
    [p.linearDampingScale.bits, p.angularDampingScale.bits, p.maxStepDistance.bits,
     p.forceScale.bits] ++ oV p.localCenterOfMass

def rDyna : R HmsDyna := do
  let flag ← word
  let v ← f32
  let mas : Option B32 := if flag != 0 then some v else none
  let params ← rParamsD
  let t ← rStateD
  let wr ← rStateD
  let c ← rStateD
  let n ← nat
  let mut pend : Array Vec3 := #[]
  for _ in [0:n] do
    pend := pend.push (← vec3)
  let act ← bool
  let dyn ← rDynEnum
  pure ⟨mas, params, t, wr, c, pend, act, dyn⟩

def oDyna (d : HmsDyna) : List Nat :=
  (match d.maxAngularSpeed with
    | none => [0, 0]
    | some v => [1, v.bits]) ++
  oParamsD d.dynaParams ++ oStateD d.tempState ++ oStateD d.writeState ++
  oStateD d.currentState ++ [d.pendingCollisionReplacements.size] ++
  d.pendingCollisionReplacements.foldl (fun acc v => acc ++ oV v) [] ++
  [bn d.isDynamicActive, oDynEnum d.dynamicType]

/-! ### Item -/

def rProps : R ItemProps := do
  let ci ← word
  let cg ← word
  let dt ← word
  let active ← bool
  let collisionStatic ← bool
  let kinematicOnly ← bool
  let forcePoint ← bool
  let visionStatic ← bool
  let background ← bool
  let zombie ← bool
  let occluder ← bool
  let stcEnabled ← bool
  let shadowFake ← bool
  let lensFlare ← bool
  let lightEmitter ← bool
  let stc ← word
  let scm ← word
  let srm ← word
  pure { contactInterest := ci.toUInt32, collisionGroup := cg.toUInt32, dynamicType := dt.toUInt32,
         active, collisionStatic, kinematicOnly, forcePointDynamicCollisionResponse := forcePoint,
         visionStatic, background, zombie, occluderForLightMap := occluder,
         shadowTexCastedEnabled := stcEnabled, shadowFakeEnabled := shadowFake,
         lightLensFlareEnabled := lensFlare, lightEmitter, shadowTexCastedCount := stc.toUInt8,
         shadowCasterGroupMask := scm.toUInt32, shadowReceiverGroupMask := srm.toUInt32 }

def oProps (p : ItemProps) : List Nat :=
  [p.contactInterest.toNat, p.collisionGroup.toNat, p.dynamicType.toNat, bn p.active,
   bn p.collisionStatic, bn p.kinematicOnly, bn p.forcePointDynamicCollisionResponse,
   bn p.visionStatic, bn p.background, bn p.zombie, bn p.occluderForLightMap,
   bn p.shadowTexCastedEnabled, bn p.shadowFakeEnabled, bn p.lightLensFlareEnabled,
   bn p.lightEmitter, p.shadowTexCastedCount.toNat, p.shadowCasterGroupMask.toNat,
   p.shadowReceiverGroupMask.toNat]

def rItem : R ItemRec := do
  let props ← rProps
  let solid ← rOpt
  let hp ← bool
  let n ← nat
  let mut cs : Array Nat := #[]
  for _ in [0:n] do
    cs := cs.push (← nat)
  let owner ← rOpt
  let cf ← rOpt
  let af ← rOpt
  let ab ← rOpt
  pure { props, solid, hasPortals := hp, corpuses := cs, sceneMobilOwner := owner,
         computeForces := cf, afterContacts := af, absorbContact := ab }

def oItem (it : ItemRec) : List Nat :=
  oProps it.props ++ oOpt it.solid ++ [bn it.hasPortals] ++ [it.corpuses.size] ++
    it.corpuses.toList ++ oOpt it.sceneMobilOwner ++ oOpt it.computeForces ++
    oOpt it.afterContacts ++ oOpt it.absorbContact


/-! ### Surfaces (layout of Tests/Geom2Vectors.lean) -/

def lmatIn : R LocalMaterial := do pure ⟨UInt16.ofNat (← word)⟩

def boxIn : R BoxAligned := do
  let c ← vec3
  let h ← vec3
  pure ⟨c, h⟩

def triIn : R MeshTriangle := do
  let n ← vec3
  let pd ← f32
  let a ← nat
  let b ← nat
  let c ← nat
  let m ← lmatIn
  pure { normal := n, planeDistance := pd, vertexIndex := #[a, b, c], material := m }

def cellIn : R OctreeCell := do
  let sub ← nat
  let bnd ← boxIn
  let hasTri ← bool
  let ti ← nat
  pure { subtreeEntryCount := sub, bounds := bnd, triangleIndex := if hasTri then some ti else none }

def listOf {α : Type} (r : R α) : R (Array α) := do
  let n ← nat
  let xs ← (List.range n).mapM fun _ => r
  pure xs.toArray

def meshBody : R Mesh := do
  let vs ← listOf vec3
  let ts ← listOf triIn
  let cs ← listOf cellIn
  pure { vertices := vs, triangles := ts, octreeCells := cs }

def polyBody : R Polygon := do
  let cnt ← nat
  let vs ← (List.range 4).mapM fun _ => vec3
  let n ← vec3
  let bs ← bool
  pure { vertices := vs.toArray, vertexCount := cnt, normal := n, backSide := bs }

def surfIn : R GmSurf := do
  let kind ← nat
  let m ← lmatIn
  let shape ← match kind with
    | 0 => SurfShape.sphere <$> f32
    | 1 => SurfShape.ellipsoid <$> vec3
    | 2 => (do let c ← vec3; let h ← vec3; pure (SurfShape.box ⟨c, h⟩))
    | 3 => SurfShape.polygon <$> polyBody
    | _ => SurfShape.mesh <$> meshBody
  pure { material := m, shape := shape }

def optSurfIn : R (Option GmSurf) := do
  let has ← bool
  if has then some <$> surfIn else pure none

def geomIn : R PlugSurfaceGeom := do
  let hd ← bool
  let b ← boxIn
  let s ← optSurfIn
  pure { hasDefaultData := hd, bounds := b, surf := s }

/-- `CPlugSurface`: optional geometry, then the material references (present, id). -/
def plugIn : R PlugSurface := do
  let hg ← bool
  let geom ← if hg then (some <$> geomIn) else pure none
  let n ← nat
  let mats ← (List.range n).mapM fun _ => do
    let p ← bool
    let i ← nat
    pure (if p then some i else none)
  pure { geom := geom, materials := mats.toArray }

def oBox (b : BoxAligned) : List Nat := oV b.center ++ oV b.halfExtents

def oSurf (s : GmSurf) : List Nat :=
  let mat := [s.material.index.toNat]
  match s.shape with
  | .sphere r => [0] ++ mat ++ [r.bits]
  | .ellipsoid r => [1] ++ mat ++ oV r
  | .box b => [2] ++ mat ++ oBox b
  | .polygon p =>
    [3] ++ mat ++ [p.vertexCount] ++ (p.vertices.toList.flatMap oV) ++ oV p.normal ++ [bn p.backSide]
  | .mesh m =>
    [4] ++ mat ++ [m.vertices.size] ++ (m.vertices.toList.flatMap oV) ++
      [m.triangles.size] ++
      (m.triangles.toList.flatMap fun t =>
        oV t.normal ++ [t.planeDistance.bits] ++
          [t.vertexIndex[0]!, t.vertexIndex[1]!, t.vertexIndex[2]!] ++ [t.material.index.toNat]) ++
      [m.octreeCells.size] ++
      (m.octreeCells.toList.flatMap fun c =>
        [c.subtreeEntryCount] ++ oBox c.bounds ++
          (match c.triangleIndex with
           | some i => [1, i]
           | none => [0, 0]))

def oPlug (p : PlugSurface) : List Nat :=
  (match p.geom with
   | some g =>
     [1, bn g.hasDefaultData] ++ oBox g.bounds ++
       (match g.surf with
        | some s => [1] ++ oSurf s
        | none => [0])
   | none => [0]) ++
  [p.materials.size] ++
    (p.materials.toList.flatMap fun m => match m with
      | some i => [1, i]
      | none => [0, 0])

def encEv : Ev → List Nat
  | .zoneAddCorpus z c => [0, z, c]
  | .zoneRemoveCorpus z c => [1, z, c]
  | .zoneChangeCat z c k => [2, z, c, k]
  | .zoneLightEmitter z c e => [3, z, c, e.toNat]
  | .zoneAddField z f => [4, z, f]
  | .zoneRemoveField z f => [5, z, f]
  | .zoneWater z p => [6, z] ++ oV4 p
  | .ownerDestroyed o i => [7, o, i]
  | .detach c => [8, c]
  | .callCompute cb i dt => [9, cb, i, dt.bits]
  | .callAfter cb i => [10, cb, i]
  | .callAbsorb cb i c => [11, cb, i, c]


/-! ### Collision heap: contacts, buffers, groups, zones, trees, the world -/

/-- `SHmsPhysicalCollision` (geometry plus the actors). -/
def rPhys : R PhysCollision := do
  let sep ← vec3
  let nrm ← vec3
  let cp ← vec3
  let la ← word
  let lb ← word
  let ma ← nat
  let mb ← nat
  let sm ← bool
  let en ← vec3
  let a ← rOpt
  let ta ← rOpt
  let b ← rOpt
  let tb ← rOpt
  let gp ← rOpt
  pure { separation := sep, impulseNormal := nrm, contactPoint := cp,
         localMaterialA := ⟨UInt16.ofNat la⟩, localMaterialB := ⟨UInt16.ofNat lb⟩,
         materialA := ma, materialB := mb, sphereMergePrimary := sm, extraNegated := en,
         a := a, treeA := ta, b := b, treeB := tb, groupPair := gp }

def oPhys (c : PhysCollision) : List Nat :=
  oV c.separation ++ oV c.impulseNormal ++ oV c.contactPoint ++
    [c.localMaterialA.index.toNat, c.localMaterialB.index.toNat, c.materialA, c.materialB] ++
    [bn c.sphereMergePrimary] ++ oV c.extraNegated ++
    oOpt c.a ++ oOpt c.treeA ++ oOpt c.b ++ oOpt c.treeB ++ oOpt c.groupPair

def rBuffer : R (Array PhysCollision) := listOf rPhys

def oBuffer (b : Array PhysCollision) : List Nat := [b.size] ++ b.toList.flatMap oPhys

/-- `CPlugTree` as the collision code reads it (`TreeRec`). -/
def rTree : R TreeRec := do
  let ce ← bool
  let ul ← bool
  let bx ← boxIn
  let li ← iso4
  let hasSurf ← bool
  let surf ← if hasSurf then (some <$> plugIn) else pure none
  let kids ← listOf nat
  pure { collisionEnabled := ce, usesLocation := ul, box := bx, localIso := li, surface := surf,
         children := kids }

def oTree (t : TreeRec) : List Nat :=
  [bn t.collisionEnabled, bn t.usesLocation] ++ oBox t.box ++ oI t.localIso ++
    (match t.surface with
     | some s => [1] ++ oPlug s
     | none => [0]) ++
    [t.children.size] ++ t.children.toList

/-- A static octree cell: subtree count, bounds, optional record (location, tree, corpus). -/
def rScell : R (StaticOctree.StaticCell StaticSurfRec) := do
  let sub ← nat
  let bnd ← boxIn
  let has ← bool
  let payload ← if has then do
      let loc ← iso4
      let t ← rOpt
      let c ← rOpt
      pure (some { location := loc, tree := t.getD 0, corpus := c.getD 0 : StaticSurfRec })
    else pure none
  pure { subtreeEntryCount := sub, bounds := bnd, surface := payload }

def oScell (c : StaticOctree.StaticCell StaticSurfRec) : List Nat :=
  [c.subtreeEntryCount] ++ oBox c.bounds ++
    (match c.surface with
     | some r => [1] ++ oI r.location ++ oOpt (some r.tree) ++ oOpt (some r.corpus)
     | none => [0])

def rMoving : R MovingState := do
  let c ← nat
  let s ← f32
  pure { corpus := c, linearSpeedSquared := s }

def rPair : R PairEntry := do
  let s ← nat
  let t ← nat
  let e ← bool
  pure { source := s, target := t, enabled := e }

def rAgainst : R AgainstRec := do
  let tg ← rOpt
  let pi ← rOpt
  let sched ← listOf rPair
  pure { targetGroup := tg, pairIdx := pi, schedule := sched }

def rGroup : R GroupRec := do
  let all ← listOf nat
  let mov ← listOf rMoving
  let ags ← listOf rAgainst
  let cells ← listOf rScell
  let gi ← nat
  let dis ← bool
  pure { allCorpuses := all, movingCorpuses := mov, againstGroups := ags, staticTrees := cells,
         groupIndex := gi, disabled := dis }

def oGroup (g : GroupRec) : List Nat :=
  [g.allCorpuses.size] ++ g.allCorpuses.toList ++
  [g.movingCorpuses.size] ++ (g.movingCorpuses.toList.flatMap fun m => [m.corpus, m.linearSpeedSquared.bits]) ++
  [g.againstGroups.size] ++
    (g.againstGroups.toList.flatMap fun ag =>
      oOpt ag.targetGroup ++ oOpt ag.pairIdx ++ [ag.schedule.size] ++
        (ag.schedule.toList.flatMap fun p => [p.source, p.target, bn p.enabled])) ++
  [g.staticTrees.size] ++ (g.staticTrees.toList.flatMap oScell) ++
  [g.groupIndex, bn g.disabled]

/-- `SHmsSphereBufferContact` owned by the zone: tree, buffer, queued flag. -/
def rOwned : R SphereContactRec := do
  let t ← rOpt
  let b ← nat
  let q ← bool
  pure { tree := t.getD 0, buffer := b, queued := q }

/-- `CHmsCollisionManager::SZone`: five group records, then the active pointers and lists. -/
def rCollZone : R CollZoneRec := do
  let mut groups : Array GroupRec := #[]
  for _ in [0:5] do
    groups := groups.push (← rGroup)
  let agp ← rOpt
  let aca ← rOpt
  let acb ← rOpt
  let abuf ← rOpt
  let ast ← rOpt
  let zid ← nat
  let reg ← listOf nat
  let nro ← nat
  let owned ← listOf rOwned
  let queued ← listOf nat
  let bound ← listOf nat
  let wEn ← bool
  pure { groups := groups, activeGroupPair := agp, activeCorpusA := aca, activeCorpusB := acb,
         activeBuffer := abuf, activeStaticTarget := ast, zoneId := zid, registeredCorpuses := reg,
         nextCorpusRegistrationOrder := nro, ownedSphereContacts := owned,
         sphereBufferContacts := queued, boundDynamicZones := bound,
         water := { enabled := wEn } }

def oCollZone (z : CollZoneRec) : List Nat :=
  z.groups.toList.flatMap oGroup ++
  oOpt z.activeGroupPair ++ oOpt z.activeCorpusA ++ oOpt z.activeCorpusB ++
  oOpt z.activeBuffer ++ oOpt z.activeStaticTarget ++ [z.zoneId] ++
  [z.registeredCorpuses.size] ++ z.registeredCorpuses.toList ++
  [z.nextCorpusRegistrationOrder] ++
  [z.ownedSphereContacts.size] ++
    (z.ownedSphereContacts.toList.flatMap fun o => oOpt (some o.tree) ++ [o.buffer, bn o.queued]) ++
  [z.sphereBufferContacts.size] ++ z.sphereBufferContacts.toList ++
  [z.boundDynamicZones.size] ++ z.boundDynamicZones.toList ++
  [bn z.water.enabled]

/-- `CPlugSolid` physical parameters. -/
def rPhysParams : R PhysicalParams := do
  let m ← f32
  let ii ← mat3
  let lf ← f32
  let ra ← f32
  let rb ← f32
  let vf ← f32
  let com ← vec3
  pure { mass := m, impulseInertia := ii, linearFluidFriction := lf, physicalResponseCoefA := ra,
         physicalResponseCoefB := rb, vehicleContactFeedbackScale := vf, localCenterOfMass := com }

def oPhysParams (p : PhysicalParams) : List Nat :=
  [p.mass.bits] ++ oM p.impulseInertia ++ [p.linearFluidFriction.bits, p.physicalResponseCoefA.bits,
    p.physicalResponseCoefB.bits, p.vehicleContactFeedbackScale.bits] ++ oV p.localCenterOfMass

def rZoneRec : R ZoneRec := do
  let lin ← f32
  let ang ← f32
  let fields ← listOf nat
  let dyn ← listOf nat
  let zomb ← listOf nat
  let buf ← nat
  let cz ← rOpt
  let ncat ← nat
  let mut cats : Array (Array Nat) := #[]
  for _ in [0:ncat] do
    cats := cats.push (← listOf nat)
  let build ← listOf nat
  let light ← listOf nat
  let nplanes ← nat
  let mut planes : Array Vec4 := #[]
  for _ in [0:nplanes] do
    planes := planes.push (← vec4)
  pure { fields := fields, linearDampingCoef := lin, angularDampingCoef := ang, collision := cz,
         collisionBuffer := buf, dynamicCorpuses := dyn, zombieCorpuses := zomb,
         waterPlanes := planes, categories := cats, buildCorpuses := build,
         lightEmitterCorpuses := light }

def oZoneRec (z : ZoneRec) : List Nat :=
  [z.linearDampingCoef.bits, z.angularDampingCoef.bits] ++
  [z.fields.size] ++ z.fields.toList ++
  [z.dynamicCorpuses.size] ++ z.dynamicCorpuses.toList ++
  [z.zombieCorpuses.size] ++ z.zombieCorpuses.toList ++
  [z.collisionBuffer] ++ oOpt z.collision ++
  [z.categories.size] ++ (z.categories.toList.flatMap fun c => [c.size] ++ c.toList) ++
  [z.buildCorpuses.size] ++ z.buildCorpuses.toList ++
  [z.lightEmitterCorpuses.size] ++ z.lightEmitterCorpuses.toList ++
  [z.waterPlanes.size] ++ (z.waterPlanes.toList.flatMap oV4)

def rCorpusRec : R CorpusRec := do
  let li ← iso4
  let item ← rOpt
  let hasDyna ← bool
  let dyna ← if hasDyna then (some <$> rDyna) else pure none
  let zone ← rOpt
  let queried ← iso4
  let cz ← rOpt
  let cg ← rOpt
  let cid ← word
  pure { localIso := li, item := item, dyna := dyna, zone := zone, queriedLocation := queried,
         collisionZone := cz, collisionGroup := cg, collisionId := cid.toUInt32 }

def oCorpusRec (c : CorpusRec) : List Nat :=
  oI c.localIso ++ oOpt c.item ++
    (match c.dyna with
     | none => [0]
     | some d => 1 :: oDyna d) ++
  oOpt c.zone ++ oI c.queriedLocation ++ oOpt c.collisionZone ++ oOpt c.collisionGroup ++
  [c.collisionId.toNat]

def rItemRec : R ItemRec := rItem

/-- A force field: zone (`zone_`, optional), kind (0 base, 1 uniform, 2 ball), payload. -/
def rField : R FieldRec := do
  let zone ← rOpt
  let k ← word
  if k == 1 then
    let hv ← bool
    let v ← vec3
    pure { zone, kind := .uniform hv v }
  else if k == 2 then
    let c ← vec3
    let r ← f32
    let st ← f32
    let bc ← vec3
    let be ← vec3
    pure { zone, kind := .ball c r st ⟨bc, be⟩ }
  else
    pure { zone, kind := .base }

def oField (f : FieldRec) : List Nat :=
  oOpt f.zone ++
    (match f.kind with
      | .base => [0]
      | .uniform hv v => [1, bn hv] ++ oV v
      | .ball c r st b => [2] ++ oV c ++ [r.bits, st.bits] ++ oV b.center ++ oV b.halfExtents)

/-- The whole collision heap, as the generator writes it (trace and observations excluded). -/
def rWorld : R HmsWorld := do
  let items ← listOf rItem
  let corpuses ← listOf rCorpusRec
  let zones ← listOf rZoneRec
  let fields ← listOf rField
  let solids ← listOf rPhysParams
  let stree ← listOf rOpt
  let trees ← listOf rTree
  let cz ← listOf rCollZone
  let bufs ← listOf rBuffer
  let cbk ← listOf nat
  pure { items := items, corpuses := corpuses, zones := zones, fields := fields, solids := solids,
         solidTrees := stree, trees := trees, collZones := cz, buffers := bufs,
         callbacks := cbk }

/-- The marker word of a destroyed object's slot (the generator's `kMarker`). -/
def markerWord : Nat := 0xDEADBEEF

/-- The heap as the generator writes it; `markZone`/`markColl` are the destroyed slots. -/
def oWorldMark (w : HmsWorld) (withTrace : Bool) (markZone markColl : Option Nat := none) : List Nat :=
  [w.items.size] ++ w.items.toList.flatMap oItem ++
  [w.corpuses.size] ++ w.corpuses.toList.flatMap oCorpusRec ++
  [w.zones.size] ++ (w.zones.toList.mapIdx fun k z =>
    if markZone == some k then [markerWord] else oZoneRec z).flatten ++
  [w.fields.size] ++ w.fields.toList.flatMap oField ++
  [w.solids.size] ++ w.solids.toList.flatMap oPhysParams ++
  [w.solidTrees.size] ++ w.solidTrees.toList.flatMap oOpt ++
  [w.trees.size] ++ w.trees.toList.flatMap oTree ++
  [w.collZones.size] ++ (w.collZones.toList.mapIdx fun k z =>
    if markColl == some k then [markerWord] else oCollZone z).flatten ++
  [w.buffers.size] ++ w.buffers.toList.flatMap oBuffer ++
  [w.callbacks.size] ++ w.callbacks.toList ++
  (if withTrace then
    [w.trace.size] ++ w.trace.toList.flatMap encEv ++
    [w.observations.size] ++ w.observations.toList.flatMap id
   else [])

/-- The heap as the generator writes it. `withTrace` adds the trace and the observations. -/
def oWorld (w : HmsWorld) (withTrace : Bool) : List Nat := oWorldMark w withTrace


/-! ===== new code: tick inputs, race, mobils, triggers, the map, the dynamic overlay ===== -/

def u32 (n : Nat) : UInt32 := n.toUInt32

/-! ### Tick inputs (14 words: periodMs timeMs observe, six flags, stuntsTimeLimitMs, respawnAtCheckpointCount,
    gateA gateB steering) -/

def rTickInput : R Runtime.TickInput := do
  let p ← nat
  let t ← nat
  let ob ← bool
  let a ← bool
  let b ← bool
  let c ← bool
  let d ← bool
  let e ← bool
  let f ← bool
  let stl ← nat
  let rcc ← nat
  let ga ← f32
  let gb ← f32
  let st ← f32
  pure { periodMs := u32 p, timeMs := u32 t, observe := ob,
         actions := { establishRaceSpawn := a, suppressVehicleForceCallbacks := b,
                      enableRaceSimulation := c, resetAtRaceStart := d, enableStuntsSimulation := e,
                      finishRace := f, stuntsTimeLimitMs := u32 stl, respawnAtCheckpointCount := u32 rcc },
         controls := { lowSpeedGateA := ga, lowSpeedGateB := gb, steering := st } }

def oTickInput (t : Runtime.TickInput) : List Nat :=
  [t.periodMs.toNat, t.timeMs.toNat, bn t.observe, bn t.actions.establishRaceSpawn,
   bn t.actions.suppressVehicleForceCallbacks, bn t.actions.enableRaceSimulation,
   bn t.actions.resetAtRaceStart, bn t.actions.enableStuntsSimulation, bn t.actions.finishRace,
   t.actions.stuntsTimeLimitMs.toNat, t.actions.respawnAtCheckpointCount.toNat,
   t.controls.lowSpeedGateA.bits, t.controls.lowSpeedGateB.bits, t.controls.steering.bits]

/-! ### Race state -/

def rOptIso : R (Option Iso4) := do
  let has ← bool
  let i ← iso4
  pure (if has then some i else none)

def oOptIso : Option Iso4 → List Nat
  | some i => [1] ++ oI i
  | none => [0] ++ oI zeroIso4

def rProgress : R Runtime.RaceProgress := do
  let a ← nat
  let b ← nat
  let c ← nat
  let d ← nat
  let e ← nat
  let f ← nat
  let g ← nat
  let h ← nat
  let i ← nat
  let j ← nat
  let k ← nat
  let l ← nat
  let m ← nat
  let n ← nat
  let o ← bool
  pure { installedTriggerCount := u32 a, preparedEventCount := u32 b, checkpointCount := u32 c,
         finishCount := u32 d, freewheelClearCount := u32 e, lastBlockRole := u32 f,
         lastPrepareTimeMs := u32 g, lastAcceptedBlockId := u32 h, lastContactBlockId := u32 i,
         currentLapCheckpointCount := u32 j, totalCheckpointEventCount := u32 k,
         completedLapCount := u32 l, requiredLapCount := u32 m, requiredCheckpointCount := u32 n,
         raceCompleted := o }

def oProgress (p : Runtime.RaceProgress) : List Nat :=
  [p.installedTriggerCount.toNat, p.preparedEventCount.toNat, p.checkpointCount.toNat,
   p.finishCount.toNat, p.freewheelClearCount.toNat, p.lastBlockRole.toNat,
   p.lastPrepareTimeMs.toNat, p.lastAcceptedBlockId.toNat, p.lastContactBlockId.toNat,
   p.currentLapCheckpointCount.toNat, p.totalCheckpointEventCount.toNat, p.completedLapCount.toNat,
   p.requiredLapCount.toNat, p.requiredCheckpointCount.toNat, bn p.raceCompleted]

def rRace : R Runtime.RaceState := do
  let prev ← iso4
  let cur ← iso4
  let ev ← bool
  let ns ← nat
  let slots ← (List.range ns).mapM fun _ => do pure (UInt8.ofNat (← word))
  let psl ← rOptIso
  let las ← rOptIso
  let ini ← bool
  let fw ← bool
  let pet ← nat
  let sc ← bool
  let nl ← nat
  let p ← rProgress
  let nev ← nat
  let evs ← (List.range nev).mapM fun _ => do
    let a ← nat
    let b ← nat
    let c ← nat
    let d ← nat
    let e ← bool
    pure ({ checkpointSlot := u32 a, checkpointIndex := u32 b, lap := UInt64.ofNat c,
            eventIndex := UInt64.ofNat d, finish := e } : Runtime.AcceptedCheckpointEvent)
  let cnt ← nat
  pure { playerPreviousSpawn := prev, playerCurrentSpawn := cur, playerEventPrepared := ev,
         checkpointSlotsPassed := slots.toArray, playerSpawnLocation := psl,
         lastAcceptedSpawnLocation := las, currentSpawnLocationInitialized := ini,
         currentTransformCheckpointFreewheelClearEnabled := fw, preparedEventTimeMs := u32 pet,
         replayPlayMode := { isShortcut := sc }, replayNbLaps := u32 nl, progress := p,
         acceptedCheckpointEvents := evs.toArray, acceptedCheckpointEventCount := UInt64.ofNat cnt }

def oRaceParts (r : Runtime.RaceState) : List (String × List Nat) :=
  [("race.player", oI r.playerPreviousSpawn ++ oI r.playerCurrentSpawn ++ [bn r.playerEventPrepared]),
   ("race.checkpointSlotsPassed", [r.checkpointSlotsPassed.size] ++ r.checkpointSlotsPassed.toList.map (·.toNat)),
   ("race.spawnLocations", oOptIso r.playerSpawnLocation ++ oOptIso r.lastAcceptedSpawnLocation),
   ("race.flags", [bn r.currentSpawnLocationInitialized, bn r.currentTransformCheckpointFreewheelClearEnabled,
                   r.preparedEventTimeMs.toNat, bn r.replayPlayMode.isShortcut, r.replayNbLaps.toNat]),
   ("race.progress", oProgress r.progress),
   ("race.acceptedCheckpointEvents",
     [r.acceptedCheckpointEvents.size] ++
       r.acceptedCheckpointEvents.toList.flatMap (fun ev =>
         [ev.checkpointSlot.toNat, ev.checkpointIndex.toNat, ev.lap.toNat, ev.eventIndex.toNat, bn ev.finish]) ++
       [r.acceptedCheckpointEventCount.toNat])]

/-! ### Scene mobils, checkpoint triggers -/

def rMobil : R SceneMobil := do
  let hi ← rOpt
  let at_ ← rOpt
  let tr ← listOf nat
  let rm ← bool
  let rc ← bool
  pure { hmsItem := hi, attachedPhysicsItem := at_, triggerPhysicsItems := tr,
         replayMotionChangesLocations := rm, replayCollisionUsesInitialTransform := rc }

def oMobil (m : SceneMobil) : List Nat :=
  oOpt m.hmsItem ++ oOpt m.attachedPhysicsItem ++ [m.triggerPhysicsItems.size] ++
    m.triggerPhysicsItems.toList ++ [bn m.replayMotionChangesLocations, bn m.replayCollisionUsesInitialTransform]

def rTrigger : R Runtime.CheckpointTrigger := do
  let mobil ← nat
  let role ← nat
  let rc ← bool
  let bid ← nat
  let hs ← bool
  let slot ← nat
  let hsp ← bool
  let iso ← iso4
  pure { mobil := mobil, raceRole := u32 role, respawnUsesCurrentTransform := rc, raceBlockId := u32 bid,
         checkpointSlot := if hs then some (u32 slot) else none,
         spawnIso := if hsp then some iso else none }

def oTrigger (t : Runtime.CheckpointTrigger) : List Nat :=
  [t.mobil, t.raceRole.toNat, bn t.respawnUsesCurrentTransform, t.raceBlockId.toNat] ++
    (match t.checkpointSlot with | some s => [1, s.toNat] | none => [0, 0]) ++
    (match t.spawnIso with | some i => [1] ++ oI i | none => [0] ++ oI zeroIso4)

/-! ### The map -/

structure MapData where
  version : Nat
  sItems : Nat
  sCorpuses : Nat
  sSolids : Nat
  sTrees : Nat
  world : HmsWorld
  zone : Nat
  bodyItem : Nat
  bodyCorpus : Nat
  bodySolid : Nat
  bodyTree : Option Nat
  localTrees : Array (Option Nat)
  envLinear : B32
  envAngular : B32
  envFields : Array Nat
  mobils : Array SceneMobil
  triggers : Array Runtime.CheckpointTrigger
  tuning : CarTuning
  vstruct : SceneVehicleStruct
  materials : SceneVehicleMaterialContainer
  /-- `CSceneVehicle::materialRemap` and the four `SDynaPart::id` (0 invalid, n + 1 numbered). -/
  materialRemap : Array Nat
  dynaIds : Array Nat

def rMap : R MapData := do
  let version ← nat
  let sI ← nat
  let sC ← nat
  let sS ← nat
  let sT ← nat
  let world ← rWorld
  let zone ← nat
  let bi ← nat
  let bc ← nat
  let bs ← nat
  let bt ← rOpt
  let lt ← listOf rOpt
  let lin ← f32
  let ang ← f32
  let ef ← listOf nat
  let mobils ← listOf rMobil
  let trig ← listOf rTrigger
  let tuning ← rTuning
  let vs ← rStruct
  let mats ← rContainer
  let remap ← listOf nat
  let dyn ← (List.range 4).mapM fun _ => nat
  pure { version, sItems := sI, sCorpuses := sC, sSolids := sS, sTrees := sT, world, zone,
         bodyItem := bi, bodyCorpus := bc, bodySolid := bs, bodyTree := bt, localTrees := lt,
         envLinear := lin, envAngular := ang, envFields := ef, mobils, triggers := trig,
         tuning, vstruct := vs, materials := mats, materialRemap := remap, dynaIds := dyn.toArray }

/-- Everything after the world, as the generator writes it. -/
def oMapTail (m : MapData) : List Nat :=
  [m.zone, m.bodyItem, m.bodyCorpus, m.bodySolid] ++ oOpt m.bodyTree ++
    [m.localTrees.size] ++ m.localTrees.toList.flatMap oOpt ++
    [m.envLinear.bits, m.envAngular.bits, m.envFields.size] ++ m.envFields.toList ++
    [m.mobils.size] ++ m.mobils.toList.flatMap oMobil ++
    [m.triggers.size] ++ m.triggers.toList.flatMap oTrigger ++
    oTuning m.tuning ++ oStruct m.vstruct ++ oContainer m.materials ++
    [m.materialRemap.size] ++ m.materialRemap.toList ++ m.dynaIds.toList

def oMapHead (m : MapData) : List Nat := [m.version, m.sItems, m.sCorpuses, m.sSolids, m.sTrees]

/-- The `CPlugSolid` records of the scene heap, from the heap's physical parameters and collision trees. -/
def mkSceneSolids (w : HmsWorld) : Array PlugSolid := Id.run do
  let mut out : Array PlugSolid := #[]
  for i in [0:w.solids.size] do
    match w.solids[i]? with
    | some p => out := out.push { physical := p, collisionTree := (w.solidTrees[i]?).getD none }
    | none => pure ()
  return out

/-- The scene heap around `hms` with the mobil records `mobils` (index = scene object index). -/
def mkSceneHeap (hms : HmsWorld) (mobils : Array SceneMobil) : SceneHeap :=
  { hms := hms, solids := mkSceneSolids hms,
    objects := mobils.map (fun _ => { isMobil := true }),
    mobils := mobils, vehicles := mobils.map (fun _ => {}) }

/-- The state at race tick 0 with the map's static parts (the dynamic parts are overwritten per line). -/
def baseState (m : MapData) : Runtime.SimState :=
  let heap := mkSceneHeap m.world m.mobils
  { heap := heap, pw := { zone := m.zone },
    car := { mobil := (m.mobils[0]?).getD {},
             vehicle := { tuningContainer := some 0, materialContainer := some 0,
                          materialRemap := m.materialRemap.map u32 },
             vehicleStruct := some 0, wheelSurfaceObserver := some 0,
             dynaParts := m.dynaIds.map (fun n => { id := if n == 0 then none else some (u32 (n - 1)) }) },
    tuning := m.tuning, vstruct := m.vstruct, materials := m.materials,
    body := { item := m.bodyItem, corpus := m.bodyCorpus, solid := m.bodySolid, vehicleMobil := 0,
              collisionTree := m.bodyTree },
    wheelSurfaces := { localTrees := m.localTrees.map (·.getD 0) },
    race := {}, triggers := m.triggers,
    envLinearDamping := m.envLinear, envAngularDamping := m.envAngular, envFields := m.envFields }

/-! ### Collision zones without the static octree cells -/

def rGroupDyn : R GroupRec := do
  let all ← listOf nat
  let mov ← listOf rMoving
  let ags ← listOf rAgainst
  let gi ← nat
  let dis ← bool
  pure { allCorpuses := all, movingCorpuses := mov, againstGroups := ags, staticTrees := #[],
         groupIndex := gi, disabled := dis }

def oGroupDyn (g : GroupRec) : List Nat :=
  [g.allCorpuses.size] ++ g.allCorpuses.toList ++
  [g.movingCorpuses.size] ++ (g.movingCorpuses.toList.flatMap fun m => [m.corpus, m.linearSpeedSquared.bits]) ++
  [g.againstGroups.size] ++
    (g.againstGroups.toList.flatMap fun ag =>
      oOpt ag.targetGroup ++ oOpt ag.pairIdx ++ [ag.schedule.size] ++
        (ag.schedule.toList.flatMap fun p => [p.source, p.target, bn p.enabled])) ++
  [g.groupIndex, bn g.disabled]

def rCollZoneDyn : R CollZoneRec := do
  let mut groups : Array GroupRec := #[]
  for _ in [0:5] do
    groups := groups.push (← rGroupDyn)
  let agp ← rOpt
  let aca ← rOpt
  let acb ← rOpt
  let abuf ← rOpt
  let ast ← rOpt
  let zid ← nat
  let reg ← listOf nat
  let nro ← nat
  let owned ← listOf rOwned
  let queued ← listOf nat
  let bound ← listOf nat
  let wEn ← bool
  pure { groups := groups, activeGroupPair := agp, activeCorpusA := aca, activeCorpusB := acb,
         activeBuffer := abuf, activeStaticTarget := ast, zoneId := zid, registeredCorpuses := reg,
         nextCorpusRegistrationOrder := nro, ownedSphereContacts := owned,
         sphereBufferContacts := queued, boundDynamicZones := bound,
         water := { enabled := wEn } }

def oCollZoneDyn (z : CollZoneRec) : List Nat :=
  z.groups.toList.flatMap oGroupDyn ++
  oOpt z.activeGroupPair ++ oOpt z.activeCorpusA ++ oOpt z.activeCorpusB ++
  oOpt z.activeBuffer ++ oOpt z.activeStaticTarget ++ [z.zoneId] ++
  [z.registeredCorpuses.size] ++ z.registeredCorpuses.toList ++
  [z.nextCorpusRegistrationOrder] ++
  [z.ownedSphereContacts.size] ++
    (z.ownedSphereContacts.toList.flatMap fun o => oOpt (some o.tree) ++ [o.buffer, bn o.queued]) ++
  [z.sphereBufferContacts.size] ++ z.sphereBufferContacts.toList ++
  [z.boundDynamicZones.size] ++ z.boundDynamicZones.toList ++
  [bn z.water.enabled]

/-- The static octree cells of the map's collision zone `k`, put back into the zone decoded from a line. -/
def restoreStatic (old : Option CollZoneRec) (z : CollZoneRec) : CollZoneRec := Id.run do
  let mut gs : Array GroupRec := #[]
  for g in [0:z.groups.size] do
    match z.groups[g]? with
    | some gr =>
      let st := ((old.bind fun o => o.groups[g]?).map (·.staticTrees)).getD #[]
      gs := gs.push { gr with staticTrees := st }
    | none => pure ()
  return { z with groups := gs }

/-! ### The car: clone words plus the extras of the generator (wheel trees, vehicle events, water, state
    sample window, peer / source corpus ids) -/

structure CarExtras where
  trees : Array (Option Nat)
  events : Array EventSlot
  water : WaterState
  window : Option StateSampleWindow
  peers : Array Nat
  turboSource : Nat

def rCarExtras (nWheels : Nat) : R CarExtras := do
  let mut trees : Array (Option Nat) := #[]
  for _ in [0:nWheels] do
    trees := trees.push (← rOpt)
  let e0i ← bool
  let e0v ← nat
  let e1i ← bool
  let e1v ← nat
  let wc ← vec3
  let wh ← vec3
  let wsp ← bool
  let wsl ← vec3
  let hasW ← bool
  let wp ← nat
  let wcu ← nat
  let mut peers : Array Nat := #[]
  for _ in [0:nWheels] do
    peers := peers.push (← nat)
  let src ← nat
  pure { trees := trees,
         events := #[{ initialized := e0i, value := u32 e0v }, { initialized := e1i, value := u32 e1v }],
         water := { boxLocal := { center := wc, halfExtents := wh }, splashPending := wsp, splashLocalSpeed := wsl },
         window := if hasW then some { previousTick := u32 wp, currentTick := u32 wcu } else none,
         peers := peers, turboSource := src }

def oCarExtras (c : CarState) : List Nat :=
  c.wheels.toList.flatMap (fun w => oOpt w.surfaceHandler.tree) ++
  (c.vehicle.vehicleEvents.toList.flatMap fun e => [bn e.initialized, e.value.toNat]) ++
  oV c.vehicle.water.boxLocal.center ++ oV c.vehicle.water.boxLocal.halfExtents ++
  [bn c.vehicle.water.splashPending] ++ oV c.vehicle.water.splashLocalSpeed ++
  (match c.vehicle.stateSampleWindow with
   | some w => [1, w.previousTick.toNat, w.currentTick.toNat]
   | none => [0, 0, 0]) ++
  c.wheels.toList.map (fun w => w.realTimeState.peerCorpusId.value.toNat) ++
  [c.turbo.sourceCorpusId.value.toNat]

def carOfClone (base : CarState) (k : CarRuntimeClone) (x : CarExtras) (mobil : SceneMobil) : CarState := Id.run do
  let mut ws : Array SimulationWheel := #[]
  for i in [0:k.wheels.size] do
    match k.wheels[i]? with
    | some w =>
      ws := ws.push { w with
        surfaceHandler := { w.surfaceHandler with tree := (x.trees[i]?).getD none },
        realTimeState := { w.realTimeState with
          peerCorpusId := ⟨u32 ((x.peers[i]?).getD 0)⟩ } }
    | none => pure ()
  let mut dps : Array DynaPart := #[]
  for i in [0:k.dynaPartSprings.size] do
    match k.dynaPartSprings[i]? with
    | some sp => dps := dps.push { ((base.dynaParts[i]?).getD {}) with spring := sp }
    | none => pure ()
  return { base with
           vehicle := { base.vehicle with
                        updateAsync := k.vehicle.updateAsync, networked := k.vehicle.networked,
                        predictionDelayTicks := k.vehicle.predictionDelayTicks,
                        asyncPeriodSeconds := k.vehicle.asyncPeriodSeconds,
                        vehicleEvents := x.events, water := x.water, stateSampleWindow := x.window },
           mobil := mobil,
           wheels := ws, controls := k.controls, feedback := k.feedback,
           linearSpeedCap := k.linearSpeedCap, integration := k.integration,
           frameHistory := k.frameHistory, engine := k.engine,
           reverseGearSpeedThreshold := k.reverseGearSpeedThreshold,
           turbo := { k.turbo with sourceCorpusId := ⟨u32 x.turboSource⟩ },
           airControl := k.airControl, contacts := k.contacts, radiusSteering := k.radiusSteering,
           slipMemory := k.slipMemory, gearedDrive := k.gearedDrive,
           lastComputeForcesTick := k.lastComputeForcesTick,
           dynaParts := dps,
           forceAccumulators := k.forceAccumulators }

/-- The car's `CSceneVehicleCar::RuntimeClone` fields, as the sections of `oClone`. -/
def oCarParts (c : CarState) : List (String × List Nat) :=
  [("car.vehicle", [bn c.vehicle.updateAsync, bn c.vehicle.networked, c.vehicle.predictionDelayTicks.toNat,
                    c.vehicle.asyncPeriodSeconds.bits, c.wheels.size])] ++
  (c.wheels.toList.mapIdx fun i w => (s!"car.wheel[{i}]", oWheel w)) ++
  [("car.controls", oControls c.controls), ("car.feedback", oFeedback c.feedback),
   ("car.linearSpeedCap", [c.linearSpeedCap.bits]), ("car.integration", oIntegration c.integration),
   ("car.frameHistory.physicsPrevious", oVSC c.frameHistory.physicsPrevious),
   ("car.frameHistory.physicsCurrent", oVSC c.frameHistory.physicsCurrent),
   ("car.frameHistory.asyncCurrent", oVSC c.frameHistory.asyncCurrent),
   ("car.frameHistory.asyncPrevious", oVSC c.frameHistory.asyncPrevious),
   ("car.engine", oEngine c.engine), ("car.reverseGearSpeedThreshold", [c.reverseGearSpeedThreshold.bits]),
   ("car.turbo", oTurbo c.turbo), ("car.airControl", oAir c.airControl), ("car.contacts", oContacts c.contacts),
   ("car.radiusSteering", oRadius c.radiusSteering), ("car.slipMemory", oSlip c.slipMemory),
   ("car.gearedDrive", oGeared c.gearedDrive), ("car.lastComputeForcesTick", [c.lastComputeForcesTick.toNat]),
   ("car.dynaPartSprings", (c.dynaParts.toList.map (fun p => oS p.spring)).flatten),
   ("car.forceAccumulators", oAccum c.forceAccumulators),
   ("car.extras", oCarExtras c)]

/-! ### The dynamic overlay -/

/-- Decodes a state (the words of one DYN block) on top of the map. -/
def rDyn (m : MapData) : R Runtime.SimState := do
  let period ← nat
  let tickTime ← nat
  let firstStep ← bool
  let stunts ← bool
  let hasFin ← bool
  let lo ← nat
  let up ← nat
  let est ← nat
  let dItems ← listOf rItem
  let dCorp ← listOf rCorpusRec
  let zones ← listOf rZoneRec
  let fields ← listOf rField
  let dSol ← listOf (do let p ← rPhysParams; let t ← rOpt; pure (p, t))
  let dTrees ← listOf rTree
  let cz ← listOf rCollZoneDyn
  let bufs ← listOf rBuffer
  let nm ← nat
  let mut flags : Array (Bool × Bool) := #[]
  for _ in [0:nm] do
    let a ← bool
    let b ← bool
    flags := flags.push (a, b)
  let k ← rClone
  let ex ← rCarExtras k.wheels.size
  let tuning ← rTuning
  let r1 ← rSlot
  let r0 ← rSlot
  let d30 ← rSlot
  let race ← rRace
  let nws ← nat
  let mut moved : Array Bool := #[]
  for _ in [0:nws] do
    moved := moved.push (← bool)
  let w := m.world
  let czs : Array CollZoneRec := Id.run do
    let mut out : Array CollZoneRec := #[]
    for i in [0:cz.size] do
      match cz[i]? with
      | some z => out := out.push (restoreStatic (w.collZones[i]?) z)
      | none => pure ()
    return out
  let hms : HmsWorld :=
    { w with
      items := w.items.extract 0 m.sItems ++ dItems,
      corpuses := w.corpuses.extract 0 m.sCorpuses ++ dCorp,
      zones := zones, fields := fields,
      solids := w.solids.extract 0 m.sSolids ++ dSol.map (·.1),
      solidTrees := w.solidTrees.extract 0 m.sSolids ++ dSol.map (·.2),
      trees := w.trees.extract 0 m.sTrees ++ dTrees,
      collZones := czs, buffers := bufs }
  let mobils : Array SceneMobil := Id.run do
    let mut out : Array SceneMobil := #[]
    for i in [0:m.mobils.size] do
      match m.mobils[i]? with
      | some mb =>
        let fl := (flags[i]?).getD (false, false)
        out := out.push { mb with absorbContactEnabled := fl.1, physicsUpdatesEnabled := fl.2 }
      | none => pure ()
    return out
  let base := baseState m
  pure { base with
    heap := mkSceneHeap hms mobils,
    pw := { zone := m.zone, schemePeriod := u32 period, tickTimeMs := u32 tickTime },
    car := carOfClone base.car k ex ((mobils[0]?).getD {}),
    tuning := tuning,
    vstruct := { m.vstruct with feedbackRamp1Curve := r1, feedbackRamp0Curve := r0, default30To100Curve := d30 },
    race := race,
    wheelSurfaces := { base.wheelSurfaces with movedByUpdateSurface := moved },
    firstStep := firstStep, stuntsEnabled := stunts,
    finishTime := if hasFin then some { lowerBoundNs := lo, upperBoundNs := up, estimatedNs := est } else none }

/-- The sections of a state, in the order of the generator's DYN layout. -/
def encodeDyn (m : MapData) (s : Runtime.SimState) : Array (String × Array Nat) := Id.run do
  let hms := s.heap.hms
  let mut out : Array (String × List Nat) := #[]
  out := out.push ("scalars", [s.pw.schemePeriod.toNat, s.pw.tickTimeMs.toNat, bn s.firstStep,
                               bn s.stuntsEnabled] ++
    (match s.finishTime with
     | some f => [1, f.lowerBoundNs, f.upperBoundNs, f.estimatedNs]
     | none => [0, 0, 0, 0]))
  let nItems := hms.items.size - m.sItems
  out := out.push ("items.count", [nItems])
  for i in [m.sItems:hms.items.size] do
    match hms.items[i]? with
    | some it => out := out.push (s!"item[{i}]", oItem it)
    | none => pure ()
  out := out.push ("corpuses.count", [hms.corpuses.size - m.sCorpuses])
  for i in [m.sCorpuses:hms.corpuses.size] do
    match hms.corpuses[i]? with
    | some c => out := out.push (s!"corpus[{i}]", oCorpusRec c)
    | none => pure ()
  out := out.push ("zones.count", [hms.zones.size])
  for i in [0:hms.zones.size] do
    match hms.zones[i]? with
    | some z => out := out.push (s!"zone[{i}]", oZoneRec z)
    | none => pure ()
  out := out.push ("fields.count", [hms.fields.size])
  for i in [0:hms.fields.size] do
    match hms.fields[i]? with
    | some f => out := out.push (s!"field[{i}]", oField f)
    | none => pure ()
  out := out.push ("solids.count", [hms.solids.size - m.sSolids])
  for i in [m.sSolids:hms.solids.size] do
    match hms.solids[i]? with
    | some p => out := out.push (s!"solid[{i}]", oPhysParams p ++ oOpt ((hms.solidTrees[i]?).getD none))
    | none => pure ()
  out := out.push ("trees.count", [hms.trees.size - m.sTrees])
  for i in [m.sTrees:hms.trees.size] do
    match hms.trees[i]? with
    | some t => out := out.push (s!"tree[{i}]", oTree t)
    | none => pure ()
  out := out.push ("collzones.count", [hms.collZones.size])
  for i in [0:hms.collZones.size] do
    match hms.collZones[i]? with
    | some z => out := out.push (s!"collzone[{i}]", oCollZoneDyn z)
    | none => pure ()
  out := out.push ("buffers.count", [hms.buffers.size])
  for i in [0:hms.buffers.size] do
    match hms.buffers[i]? with
    | some b => out := out.push (s!"buffer[{i}]", oBuffer b)
    | none => pure ()
  out := out.push ("mobilFlags", [s.heap.mobils.size] ++
    s.heap.mobils.toList.flatMap fun mb => [bn mb.absorbContactEnabled, bn mb.physicsUpdatesEnabled])
  for (nm, ws) in oCarParts s.car do
    out := out.push (nm, ws)
  out := out.push ("tuning", oTuning s.tuning)
  out := out.push ("vstruct.curves", oSlot s.vstruct.feedbackRamp1Curve ++ oSlot s.vstruct.feedbackRamp0Curve ++
    oSlot s.vstruct.default30To100Curve)
  for (nm, ws) in oRaceParts s.race do
    out := out.push (nm, ws)
  out := out.push ("wheelSurfaces", [s.wheelSurfaces.movedByUpdateSurface.size] ++
    s.wheelSurfaces.movedByUpdateSurface.toList.map bn)
  return out.map fun (n, ws) => (n, ws.toArray)

/-! ### Files -/

def isHex (c : UInt8) : Option Nat :=
  if 48 ≤ c.toNat && c.toNat ≤ 57 then some (c.toNat - 48)
  else if 97 ≤ c.toNat && c.toNat ≤ 102 then some (c.toNat - 87)
  else if 65 ≤ c.toNat && c.toNat ≤ 70 then some (c.toNat - 55)
  else none

/-- Splits `b[start:stop]` at `|` and reads every part as hex words. -/
def parseSections (b : ByteArray) (start stop : Nat) : Array (Array Nat) := Id.run do
  let mut secs : Array (Array Nat) := #[]
  let mut cur : Array Nat := #[]
  let mut v : Nat := 0
  let mut inTok := false
  for i in [start:stop] do
    match b[i]? with
    | none => pure ()
    | some c =>
      match isHex c with
      | some d => v := v * 16 + d; inTok := true
      | none =>
        if inTok then
          cur := cur.push v
          v := 0
          inTok := false
        if c == 124 then
          secs := secs.push cur
          cur := #[]
  if inTok then cur := cur.push v
  secs := secs.push cur
  return secs

/-- The `[start, stop)` ranges of the non-empty lines of a file. -/
def lineRanges (b : ByteArray) : Array (Nat × Nat) := Id.run do
  let mut out : Array (Nat × Nat) := #[]
  let mut s := 0
  for i in [0:b.size] do
    if b[i]? == some 10 then
      if i > s then out := out.push (s, i)
      s := i + 1
  if b.size > s then out := out.push (s, b.size)
  return out

def decOfHex (v : Nat) : Nat := ((String.ofList (Nat.toDigits 16 v)).toNat?).getD 0

/-! ### Comparison -/

structure Diff where
  count : Nat
  first : Option String

def hexs (n : Nat) : String := "0x" ++ String.ofList (Nat.toDigits 16 n)

/-- Compares the Lean state's words against the expected words: the number of differing words
    (plus the length difference) and a description of the first one. -/
def compareWords (secs : Array (String × Array Nat)) (exp : Array Nat) : Diff := Id.run do
  let got : Array Nat := secs.foldl (fun acc (_, ws) => acc ++ ws) #[]
  let n := min got.size exp.size
  let mut count := 0
  let mut firstIdx : Option Nat := none
  for i in [0:n] do
    if got[i]? != exp[i]? then
      count := count + 1
      if firstIdx.isNone then firstIdx := some i
  let lenDiff := (if got.size > exp.size then got.size - exp.size else exp.size - got.size)
  count := count + lenDiff
  if count == 0 then return { count := 0, first := none }
  let idx := firstIdx.getD n
  -- locate the section of word `idx` in the Lean layout
  let mut off := 0
  let mut where_ := "past the end of the Lean words"
  for (nm, ws) in secs do
    if idx < off + ws.size then
      where_ := s!"{nm}, word {idx - off} of {ws.size}"
      break
    off := off + ws.size
  let e := (exp[idx]?).map hexs |>.getD "(missing)"
  let g := (got[idx]?).map hexs |>.getD "(missing)"
  let lens := if got.size != exp.size then s!" [word counts: C++ {exp.size}, Lean {got.size}]" else ""
  return { count := count, first := some s!"{where_}; C++ {e}, Lean {g}{lens}" }

/-- Every differing word (at most `limit`), as "section word i: C++ x, Lean y". -/
def listDiffs (secs : Array (String × Array Nat)) (exp : Array Nat) (limit : Nat := 60) : List String := Id.run do
  let mut out : List String := []
  let mut off := 0
  for (nm, ws) in secs do
    for i in [0:ws.size] do
      if ws[i]? != exp[off + i]? && out.length < limit then
        out := out ++ [s!"{nm} word {i}: C++ {(exp[off + i]?).map hexs |>.getD "-"}, Lean {(ws[i]?).map hexs |>.getD "-"}"]
    off := off + ws.size
  return out

/-! ### Uber scan (`--uber`) -/

def ratF (q : ℚ) : Float := Float.ofInt q.num / Float.ofNat q.den
def fF (x : B32) : Float := (x.toRat?).map ratF |>.getD (0.0 / 0.0)
def kmh (v : Vec3) : Float := (Uber.lengthSq? v).map (fun q => (ratF q).sqrt * 3.6) |>.getD (0.0 / 0.0)
def fmt1 (x : Float) : String := toString ((x * 10).round / 10)

/-- Runs the line's ticks one by one and prints every donut start followed by a pull. -/
def uberScan (n : Nat) (s0 : Runtime.SimState) (inputs : Array Runtime.TickInput) (count : Nat)
    (printSubsteps : Bool := false) : IO Nat := do
  let mut st := s0
  let mut logs : Array (Array UberObs) := #[]
  for i in [0:count] do
    match inputs[i]? with
    | some inp =>
      st := Runtime.tick st inp
      logs := logs.push st.heap.hms.uberLog
    | none => pure ()
  let ss := Uber.substepsOfRun logs
  let nEntries := ss.foldl (fun a s => a + s.entries.size) 0
  let nPulls := ss.foldl (fun a s => a + s.pulls.size) 0
  let logged := logs.foldl (fun a l => a + (l.filter fun o => match o with
    | .donutEntry _ => true | .correction _ => true | _ => false).size) 0
  let ev := Uber.donutPulls ss
  IO.println s!"N={n}: {logs.size} ticks, {ss.size} substeps, {nEntries} donut entries ({(ss.foldl (fun a s => a + (s.entries.filter (·.started)).size) 0)} started), {nPulls} pulls, {logged - nEntries - nPulls} outside substeps; {ev.size} start->pull pairs, {(ev.filter (·.isUber)).size} ubers"
  if printSubsteps then
    for sub in ss do
      let p := sub.posEnd
      let marks := (sub.entries.toList.map fun e =>
          s!" entry(started {e.started}, centre {fF e.center.x} {fF e.center.y} {fF e.center.z}, R {fF e.targetRadius})") ++
        (sub.pulls.toList.map fun k =>
          s!" pull(exp {fF k.exponent}, r {fF k.radius}, radial {fF k.radialSpeed}, centre {fF k.center.x} {fF k.center.y} {fF k.center.z})")
      IO.println s!"  substep tick {n + sub.tick} dt {fF sub.dt} begin {fF sub.posBegin.x} {fF sub.posBegin.y} {fF sub.posBegin.z} end {fF p.x} {fF p.y} {fF p.z} speed {kmh sub.velBegin} -> {kmh sub.velEnd}{String.join marks}"
  for e in ev do
    let c := e.correction
    IO.println s!"  tick {n + e.pull.tick}{if e.isUber then " UBER" else ""}: in {fmt1 (kmh e.speedIn)} km/h -> out {fmt1 (kmh e.speedOut)} km/h; nose {fmt1 (fF e.entry.linearSpeed.z * 3.6)} km/h, R {fmt1 (fF c.targetRadius)}, r {fmt1 (fF c.radius)}, radial {fmt1 (fF c.radialSpeed)} m/s, tangent {fmt1 (fF c.tangentSpeed)} m/s, exp {fmt1 (fF c.exponent)}, substeps dt {fF e.start.dt}"
  return (ev.filter (·.isUber)).size

/-! ### Speed-gain scan (`--gains`) -/

structure V3 where
  x : Float
  y : Float
  z : Float
  deriving Inhabited
def V3.of (v : Vec3) : V3 := ⟨fF v.x, fF v.y, fF v.z⟩
def V3.add (a b : V3) : V3 := ⟨a.x + b.x, a.y + b.y, a.z + b.z⟩
def V3.sub (a b : V3) : V3 := ⟨a.x - b.x, a.y - b.y, a.z - b.z⟩
def V3.scale (a : V3) (k : Float) : V3 := ⟨a.x * k, a.y * k, a.z * k⟩
def V3.len (a : V3) : Float := (a.x * a.x + a.y * a.y + a.z * a.z).sqrt
def V3.zero : V3 := ⟨0, 0, 0⟩

/-- Per tick of the car corpus: speeds at the tick's ends and the velocity change split by stage:
    `car` (begin -> after forces: car code that sets the speed, e.g. fake contacts), `forces` (the
    integration of all forces), of which `pull` (the radius corrections' share, F/m·dt toward the
    centre), `coll` (collision response), `post` (post-collision replacement). -/
structure TickGain where
  tick : Nat
  v0 : V3
  v1 : V3
  w0 : Float
  w1 : Float
  car : V3 := V3.zero
  forces : V3 := V3.zero
  pull : V3 := V3.zero
  coll : V3 := V3.zero
  post : V3 := V3.zero
  pulls : Nat := 0
  starts : Nat := 0
  maxExp : Float := 0
  /-- per-stage speed gains summed over the substeps (m/s): car code, forces minus the pull's
      share, collision response, post-collision; `kernel` = Σ magnitude/m·dt of the pulls; and the
      largest single-substep gain of each stage -/
  gCar : Float := 0
  gForcesOther : Float := 0
  gColl : Float := 0
  gPost : Float := 0
  kernel : Float := 0
  mCar : Float := 0
  mForcesOther : Float := 0
  mColl : Float := 0
  mPost : Float := 0

def tickGain (tick corpus : Nat) (mass : Float) (log : Array UberObs) : Option TickGain := Id.run do
  let mut g : Option TickGain := none
  let mut vBegin := V3.zero
  let mut st : Array V3 := #[V3.zero, V3.zero, V3.zero, V3.zero]
  let mut pos1 := V3.zero
  let mut dt := 0.0
  let mut pendingPulls : Array CorrectionObs := #[]
  for o in log do
    match o with
    | .substepBegin c d _ v =>
      if c == corpus then
        vBegin := V3.of v
        dt := fF d
        pendingPulls := #[]
        if g.isNone then g := some { tick, v0 := V3.of v, v1 := V3.of v, w0 := 0, w1 := 0 }
    | .donutEntry e =>
      if e.started then g := g.map fun x => { x with starts := x.starts + 1 }
    | .correction k =>
      pendingPulls := pendingPulls.push k
      g := g.map fun x => { x with pulls := x.pulls + 1, maxExp := max x.maxExp (fF k.exponent) }
    | .substepStage c k p v w _ _ =>
      if c == corpus then
        st := st.set! k (V3.of v)
        if k == 1 then
          pos1 := V3.of p
          let wl := (V3.of w).len
          g := g.map fun x => if x.w0 == 0 then { x with w0 := wl } else x
        if k == 3 then g := g.map fun x => { x with w1 := (V3.of w).len }
    | .substepEnd c _ v =>
      if c == corpus then
        let vEnd := V3.of v
        let pullDv := pendingPulls.foldl (fun acc k =>
          let dir := (V3.of k.center).sub pos1
          let l := dir.len
          if l > 0 then acc.add (dir.scale (fF k.magnitude / mass * dt / l)) else acc) V3.zero
        let sp (v : V3) := v.len
        let gc := sp (st[1]!) - sp vBegin
        let kernelK := pendingPulls.foldl (fun acc k => acc + (fF k.magnitude).abs / mass * dt) 0.0
        let gf := sp (st[2]!) - sp (st[1]!) - kernelK
        let gl := sp (st[3]!) - sp (st[2]!)
        let gp := sp vEnd - sp (st[3]!)
        g := g.map fun x => { x with
          gCar := x.gCar + max gc 0, gForcesOther := x.gForcesOther + max gf 0,
          gColl := x.gColl + max gl 0, gPost := x.gPost + max gp 0, kernel := x.kernel + kernelK,
          mCar := max x.mCar gc, mForcesOther := max x.mForcesOther gf, mColl := max x.mColl gl,
          mPost := max x.mPost gp }
        g := g.map fun x => { x with
          v1 := vEnd,
          car := x.car.add ((st[1]!).sub vBegin),
          forces := x.forces.add ((st[2]!).sub (st[1]!)),
          pull := x.pull.add pullDv,
          coll := x.coll.add ((st[3]!).sub (st[2]!)),
          post := x.post.add (vEnd.sub (st[3]!)) }
  return g

def kmhF (v : V3) : Float := v.len * 3.6

/-- In the band: speed in [lo, hi] km/h and |v_y| ≤ speed / 2. -/
def inBand (lo hi : Float) (v : V3) : Bool :=
  let s := kmhF v
  lo ≤ s && s ≤ hi && v.y.abs ≤ v.len / 2

/-- The budgets checked on recorded runs (m/s, exact rationals): forces from an
    acceleration of `A` = 100 m/s² besides the pulls, collisions 0.1 m/s, car code 0.05 m/s
    (fake contacts, float rounding of the speed's round trip through the car frame),
    post-collision 0; checked on the ticks in the situation (start in the band, climb at most
    half the speed at both ends); the
    pull acts on a speed of at most `V` = 278 m/s (the 1000 km/h cap). -/
def checkV : ℚ := 278
def checkBudgets : Uber.Budgets :=
  let A : ℚ := 100
  let cC : ℚ := 1 / 10
  let cCar : ℚ := 1 / 20
  { car := fun _ => 2 * checkV * cCar + cCar * cCar
    forces := fun t => 2 * checkV * (A * t.dt) + (A * t.dt) * (A * t.dt)
    coll := fun _ => 2 * checkV * cC + cC * cC
    post := fun _ => 0 }

/-- Exact check of the four stage inequalities: number of substeps checked and of violations per
    stage. -/
def checkStages (mass : ℚ) (ss : List Uber.SubstepStages) : Nat × Array Nat := Id.run do
  let b := checkBudgets
  let mut bad : Array Nat := #[0, 0, 0, 0]
  for t in ss do
    if !(decide (Uber.E t.v1 ≤ Uber.E t.vBegin + b.car t)) then bad := bad.modify 0 (· + 1)
    if !(decide (Uber.E t.v2 ≤ Uber.E t.v1 + Uber.pullAllowance checkV mass t + b.forces t)) then
      bad := bad.modify 1 (· + 1)
    if !(decide (Uber.E t.v3 ≤ Uber.E t.v2 + b.coll t)) then bad := bad.modify 2 (· + 1)
    if !(decide (Uber.E t.vEnd ≤ Uber.E t.v3 + b.post t)) then bad := bad.modify 3 (· + 1)
  return (ss.length, bad)

def gainScan (n : Nat) (s0 : Runtime.SimState) (inputs : Array Runtime.TickInput) (count : Nat)
    (lo hi minGain : Float) : IO Unit := do
  let massQ : ℚ := ((s0.heap.hms.solids[s0.body.solid]!).mass.toRat?).getD 1
  let mut checked := 0
  let mut bad : Array Nat := #[0, 0, 0, 0]
  let mass := fF (s0.heap.hms.solids[s0.body.solid]!).mass
  let corpus := s0.body.corpus
  let mut st := s0
  for i in [0:count] do
    match inputs[i]? with
    | none => pure ()
    | some inp =>
      st := Runtime.tick st inp
      match tickGain (n + i) corpus mass st.heap.hms.uberLog with
      | none => pure ()
      | some g =>
        if inBand lo hi g.v0 && g.v1.y.abs ≤ g.v1.len / 2 then
          let (c, bd) := checkStages massQ (Uber.stagesOfLog corpus st.heap.hms.uberLog)
          checked := checked + c
          bad := (bad.zip bd).map fun (x, y) => x + y
          let gain := kmhF g.v1 - kmhF g.v0
          let without (d : V3) : Float := kmhF (g.v1.sub d) - kmhF g.v0
          let other := g.forces.sub g.pull
          IO.println s!"GAIN tick {g.tick} gain {fmt1 gain} v0 {fmt1 (kmhF g.v0)} w0 {fmt1 g.w0} w1 {fmt1 g.w1} vy0 {fmt1 (g.v0.y*3.6)} vy1 {fmt1 (g.v1.y*3.6)} pulls {g.pulls} starts {g.starts} maxExp {fmt1 g.maxExp} | without car {fmt1 (without g.car)} forces {fmt1 (without g.forces)} pull {fmt1 (without g.pull)} otherForces {fmt1 (without other)} coll {fmt1 (without g.coll)} post {fmt1 (without g.post)} | stage gains km/h: car {fmt1 (g.gCar*3.6)} forcesOther {fmt1 (g.gForcesOther*3.6)} coll {fmt1 (g.gColl*3.6)} post {fmt1 (g.gPost*3.6)} kernel {fmt1 (g.kernel*3.6)} | max per substep: car {fmt1 (g.mCar*3.6)} forcesOther {fmt1 (g.mForcesOther*3.6)} coll {fmt1 (g.mColl*3.6)} post {fmt1 (g.mPost*3.6)}"
  IO.println s!"STAGECHECK N={n} substeps {checked} violations car {bad[0]!} forces {bad[1]!} coll {bad[2]!} post {bad[3]!}"

/-! ### Main -/

def horizons : List Nat := [1, 10, 100]

/-- Runs the tick function on the inputs `from_ ... to_ - 1` (ticks `from_ + 1 ... to_` of the line). -/
def runTicks (s : Runtime.SimState) (inputs : Array Runtime.TickInput) (from_ to_ : Nat) : Runtime.SimState := Id.run do
  let mut st := s
  for i in [from_:to_] do
    match inputs[i]? with
    | some inp => st := Runtime.tick st inp
    | none => pure ()
  return st

/-- `--name a,b,c` as a list of numbers. -/
def optNats (args : List String) (name : String) : Option (List Nat) :=
  match args.dropWhile (· != name) with
  | _ :: v :: _ => some ((v.splitOn ",").filterMap String.toNat?)
  | _ => none

def decodeWith {α : Type} (r : R α) (ws : Array Nat) : α × Bool :=
  let (a, s) := r.run { arr := ws }
  (a, s.over || s.pos != ws.size)

def main (args : List String) : IO UInt32 := do
  let roundtrip := args.contains "--roundtrip"
  let lineSel := optNats args "--lines"
  let horSel := (optNats args "--horizons").getD horizons
  let files := (args.filter (fun a => a != "--roundtrip" && a != "--lines" && a != "--horizons" &&
    (a.splitOn ",").all (fun p => p.toNat?.isNone)))
  let path := files.headD "harness/vtick_vectors.txt"
  let dir := (System.FilePath.mk path).parent.getD "."
  let mapPath := dir / "vtick_map.txt"
  let mapBytes ← IO.FS.readBinFile mapPath
  let mapLines := lineRanges mapBytes
  -- the map line is "MAP <words>": skip the tag
  let mapWords : Array Nat := match mapLines[0]? with
    | none => #[]
    | some (a, z) =>
      let tagEnd := (List.range (z - a)).find? (fun i => mapBytes[a + i]? == some 32) |>.getD 0
      ((parseSections mapBytes (a + tagEnd + 1) z)[0]?).getD #[]
  if mapWords.isEmpty then
    IO.eprintln s!"cannot read the map {mapPath}"
    return 1
  let (m, mapBad) := decodeWith rMap mapWords
  IO.println s!"map: {mapWords.size} words; items {m.world.items.size} (static {m.sItems}), corpuses {m.world.corpuses.size} (static {m.sCorpuses}), trees {m.world.trees.size} (static {m.sTrees}), mobils {m.mobils.size}, triggers {m.triggers.size}"
  let mut total := 0
  if mapBad then
    IO.println "map decode: the reader overran or left words unread"
    total := total + 1
  if roundtrip then
    let enc := oMapHead m ++ oWorld m.world false ++ oMapTail m
    let encA := enc.toArray
    let nd := (List.range (min encA.size mapWords.size)).foldl
      (fun c i => if encA[i]? != mapWords[i]? then c + 1 else c) 0
    let diff := nd + (if encA.size > mapWords.size then encA.size - mapWords.size else mapWords.size - encA.size)
    IO.println s!"map roundtrip: {diff} mismatches"
    total := total + diff
  let vb ← IO.FS.readBinFile path
  for (a, z) in lineRanges vb do
    let secs := parseSections vb a z
    if secs.size != 6 then
      IO.println s!"line with {secs.size} sections (expected 6)"
      total := total + 1
      continue
    let n := decOfHex ((((secs[0]?).getD #[])[0]?).getD 0)
    if let some sel := lineSel then
      if !sel.contains n then continue
    let startW := (secs[1]?).getD #[]
    let inW := (secs[2]?).getD #[]
    let (inputs, inBad) := decodeWith (do
      let mut xs : Array Runtime.TickInput := #[]
      for _ in [0:100] do
        xs := xs.push (← rTickInput)
      pure xs) inW
    let (s0, bad0) := decodeWith (rDyn m) startW
    if args.contains "--gains" then
      let avail := ((List.range 3).filter fun hi => !((secs[3 + hi]?).getD #[]).isEmpty).map
        (fun hi => horizons[hi]!) |>.foldl max 0
      let band := (optNats args "--band").getD [250, 290]
      gainScan n s0 inputs avail (band[0]!).toFloat (band[1]!).toFloat 0
      continue
    if args.contains "--uber" then
      let avail := ((List.range 3).filter fun hi => !((secs[3 + hi]?).getD #[]).isEmpty).map
        (fun hi => horizons[hi]!) |>.foldl max 0
      let _ ← uberScan n s0 inputs avail (args.contains "--substeps")
      continue
    if inBad || bad0 then
      IO.println s!"N={n}: decode overran or left words unread (inputs {inBad}, start state {bad0})"
      total := total + 1
    if roundtrip then
      let inEnc := inputs.toList.flatMap oTickInput
      let d0 := compareWords (encodeDyn m s0) startW
      let di := (if inEnc.toArray == inW then 0 else 1)
      let mut line := s!"N={n} roundtrip: start {d0.count} mismatches, inputs {di}"
      total := total + d0.count + di
      let mut firsts : List String := (d0.first.map (fun f => s!"start: {f}")).toList
      for (h, hi) in (horizons.zipIdx) do
        let w := (secs[3 + hi]?).getD #[]
        let (s, bad) := decodeWith (rDyn m) w
        let d := compareWords (encodeDyn m s) w
        line := line ++ s!", +{h} {d.count + (if bad then 1 else 0)}"
        total := total + d.count + (if bad then 1 else 0)
        if let some f := d.first then firsts := firsts ++ [s!"+{h}: {f}"]
      IO.println line
      if let some f := firsts.head? then IO.println s!"  first differing field: {f}"
    else
      let mut line := s!"N={n}:"
      let mut firsts : List String := []
      let mut st := s0
      let mut done := 0
      for (h, hi) in horizons.zipIdx do
        let w := (secs[3 + hi]?).getD #[]
        if horSel.contains h && w.isEmpty then
          line := line ++ s!" +{h} past the end of the run;"
        else if horSel.contains h then
          st := runTicks st inputs done h
          done := h
          let d := compareWords (encodeDyn m st) w
          if args.contains "--all" && d.count > 0 then
            for l in listDiffs (encodeDyn m st) w do IO.println s!"    +{h}: {l}"
          line := line ++ s!" +{h} ticks: {d.count} mismatches;"
          total := total + d.count
          if let some f := d.first then firsts := firsts ++ [s!"+{h}: {f}"]
      IO.println line
      if let some f := firsts.head? then IO.println s!"  first differing field: {f}"
  IO.println (if total == 0 then "OK: 0 mismatches" else s!"FAIL: {total} mismatches")
  return (if total == 0 then 0 else 1)

end VT

def main (args : List String) : IO UInt32 := VT.main args
