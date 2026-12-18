/-
  Default values of the vehicle types (CarTypes.lean, SceneTypes.lean) in the same line format as
  harness/vehtypes_defaults.cpp: `dumpDefaults` lists (name, value) pairs, floats as binary32
  bits, bools/ints/enums as Nats. The names follow the C++ harness exactly.
  Run through harness/vehtypes_defaults_dump.lean and diffed against the C++ output.
-/
import Core.Engine.Vehicle.CarTypes

namespace Forever
namespace Engine
namespace DefaultsDump

abbrev Out := List (String × Nat)

def fl (n : String) (x : B32) : Out := [(n, x.bits)]
def bl (n : String) (b : Bool) : Out := [(n, if b then 1 else 0)]
def nt (n : String) (v : Nat) : Out := [(n, v)]
def vec (p : String) (v : Vec3) : Out :=
  fl (p ++ ".x") v.x ++ fl (p ++ ".y") v.y ++ fl (p ++ ".z") v.z
def mat (p : String) (m : Mat3) : Out :=
  vec (p ++ ".basisX") m.basisX ++ vec (p ++ ".basisY") m.basisY ++ vec (p ++ ".basisZ") m.basisZ
def iso (p : String) (i : Iso4) : Out :=
  mat (p ++ ".rotation") i.rotation ++ vec (p ++ ".translation") i.translation
def spr (p : String) (s : Spring) : Out :=
  fl (p ++ ".stiffness") s.stiffness ++ fl (p ++ ".damping") s.damping ++
  fl (p ++ ".value") s.value ++ fl (p ++ ".target") s.target ++ fl (p ++ ".velocity") s.velocity

def ecs : EngineControlState → Nat
  | .steady => 0 | .gearShift => 1 | .forwardTransition => 2 | .reverseTransition => 3
  | .burnoutHold => 4
def shd : ShiftDirection → Nat | .up => 0 | .down => 1
def rsp : RadiusSteeringPhase → Nat
  | .idle => 0 | .directInput => 1 | .capturedSlipAngle => 2
def imp : ImpactState → Nat | .none => 0 | .low => 1 | .high => 2
def bph : BurnoutPhase → Nat
  | .inactive => 0 | .timedSpin => 1 | .circularDrift => 2 | .exitFade => 3
def scm : SpecialContactMode → Nat
  | .none => 0 | .impulseFromForce => 1 | .solidFeedback => 2 | .turbo => 3
def tt : TurboType → Nat | .inactive => 0 | .direct => 1 | .roulette => 2
def wax : VehicleWheelAxle → Nat | .rear => 0 | .front => 1

def ctl (p : String) (c : Controls) : Out :=
  fl (p ++ ".lowSpeedGateA") c.lowSpeedGateA ++ fl (p ++ ".lowSpeedGateB") c.lowSpeedGateB ++
  fl (p ++ ".steeringControl") c.steeringControl ++
  fl (p ++ ".specialContactResponseGate") c.specialContactResponseGate ++
  fl (p ++ ".currentSteering") c.currentSteering ++
  bl (p ++ ".forcedLowSpeedFriction") c.forcedLowSpeedFriction ++
  nt (p ++ ".specialContactResponseMode") (scm c.specialContactResponseMode) ++
  bl (p ++ ".noGroundFrictionGuard") c.noGroundFrictionGuard

def eng (p : String) (e : EngineState) : Out :=
  fl (p ++ ".engineInputMax") e.engineInputMax ++
  fl (p ++ ".lowSpeedFeedbackGateScale") e.lowSpeedFeedbackGateScale ++
  fl (p ++ ".lowSpeedFeedbackFrictionScale") e.lowSpeedFeedbackFrictionScale ++
  fl (p ++ ".lowSpeedFeedbackForce") e.lowSpeedFeedbackForce ++
  fl (p ++ ".engineInputMemory") e.engineInputMemory ++
  fl (p ++ ".targetTransmissionInput") e.targetTransmissionInput ++
  fl (p ++ ".slipRpmScale") e.slipRpmScale ++ fl (p ++ ".shiftCooldown") e.shiftCooldown ++
  bl (p ++ ".useLowSpeedGateB") e.useLowSpeedGateB ++ nt (p ++ ".gearIndex") e.gearIndex.toNat

def gdr (p : String) (g : GearedDriveState) : Out :=
  nt (p ++ ".engineState") (ecs g.engineState) ++ nt (p ++ ".burnoutPhase") (bph g.burnoutPhase) ++
  bl (p ++ ".wheelSpeedOverrideActive") g.wheelSpeedOverrideActive ++
  iso (p ++ ".frameIso") g.frameIso ++ vec (p ++ ".scaledCurrentForce") g.scaledCurrentForce ++
  vec (p ++ ".burnoutCenter") g.burnoutCenter ++
  fl (p ++ ".burnoutBaseRadius") g.burnoutBaseRadius ++
  fl (p ++ ".burnoutTargetRadius") g.burnoutTargetRadius ++
  nt (p ++ ".burnoutStartTick") g.burnoutStartTick.toNat ++
  nt (p ++ ".burnoutExitStartTick") g.burnoutExitStartTick.toNat ++
  vec (p ++ ".burnoutContactNormal") g.burnoutContactNormal ++
  fl (p ++ ".burnoutDirection") g.burnoutDirection ++ vec (p ++ ".localSpeed") g.localSpeed ++
  fl (p ++ ".activeSteerSlowDownScale") g.activeSteerSlowDownScale ++
  bl (p ++ ".wheelDriveSpeedInhibited") g.wheelDriveSpeedInhibited ++
  bl (p ++ ".inputWindowExceeded") g.inputWindowExceeded ++
  nt (p ++ ".shiftDirection") (shd g.shiftDirection) ++
  fl (p ++ ".wheelLongitudinalSpan") g.wheelLongitudinalSpan

def slip (p : String) (s : SlipMemoryState) : Out :=
  bl (p ++ ".active") s.active ++ nt (p ++ ".lastTick") s.lastTick.toNat ++
  nt (p ++ ".startTick") s.startTick.toNat ++ nt (p ++ ".elapsedTicks") s.elapsedTicks.toNat ++
  nt (p ++ ".steeringMemoryTick") s.steeringMemoryTick.toNat ++
  bl (p ++ ".steeringMemorySlip") s.steeringMemorySlip

def integ (p : String) (i : IntegrationFlags) : Out :=
  bl (p ++ ".updateWheelVisuals") i.updateWheelVisuals ++ bl (p ++ ".integrateWheels") i.integrateWheels ++
  bl (p ++ ".integrateEngine") i.integrateEngine ++ bl (p ++ ".zeroHorizontalSpeed") i.zeroHorizontalSpeed ++
  bl (p ++ ".speedBlocked") i.speedBlocked ++ bl (p ++ ".speedBlockedSecondary") i.speedBlockedSecondary

def fbk (p : String) (f : FeedbackState) : Out :=
  spr (p ++ ".forwardSpring") f.forwardSpring ++ spr (p ++ ".sideSpring") f.sideSpring ++
  fl (p ++ ".ramp0") f.ramp0 ++ fl (p ++ ".ramp1") f.ramp1 ++
  fl (p ++ ".springDriveLimit") f.springDriveLimit ++
  fl (p ++ ".springVelocityLimit") f.springVelocityLimit ++
  fl (p ++ ".springValueLimit") f.springValueLimit ++
  fl (p ++ ".surfaceAccumulator") f.surfaceAccumulator

def turbo (p : String) (t : TurboState) : Out :=
  nt (p ++ ".rouletteTickOrigin") t.rouletteTickOrigin.toNat ++ fl (p ++ ".progressRatio") t.progressRatio ++
  fl (p ++ ".impulseScale") t.impulseScale ++ nt (p ++ ".startTick") t.startTick.toNat ++
  nt (p ++ ".endTick") t.endTick.toNat ++ nt (p ++ ".type") (tt t.type) ++
  fl (p ++ ".type2Phase") t.type2Phase

def air (p : String) (a : AirControlState) : Out :=
  bl (p ++ ".refreshMemory") a.refreshMemory ++ nt (p ++ ".memoryTick") a.memoryTick.toNat ++
  vec (p ++ ".memoryAngular") a.memoryAngular

def con (p : String) (c : ContactsState) : Out :=
  nt (p ++ ".bodyImpactState") (imp c.bodyImpactState) ++
  nt (p ++ ".lastBodyContactMaterial") c.lastBodyContactMaterial ++
  nt (p ++ ".lastWheelContactMaterial") c.lastWheelContactMaterial ++
  bl (p ++ ".bodyContactPresent") c.bodyContactPresent ++
  bl (p ++ ".lateralSlowDownContactActive") c.lateralSlowDownContactActive ++
  nt (p ++ ".lateralSlowDownLastTick") c.lateralSlowDownLastTick.toNat ++
  nt (p ++ ".specialContactImpulseCooldownUntil") c.specialContactImpulseCooldownUntil.toNat ++
  nt (p ++ ".frontWheelImpactState") (imp c.frontWheelImpactState) ++
  nt (p ++ ".rearWheelImpactState") (imp c.rearWheelImpactState) ++
  nt (p ++ ".peakRearWheelImpactState") (imp c.peakRearWheelImpactState) ++
  nt (p ++ ".peakFrontWheelImpactState") (imp c.peakFrontWheelImpactState) ++
  nt (p ++ ".peakBodyImpactState") (imp c.peakBodyImpactState) ++
  nt (p ++ ".peakWheelImpactMaterial") c.peakWheelImpactMaterial ++
  nt (p ++ ".peakBodyImpactMaterial") c.peakBodyImpactMaterial ++
  fl (p ++ ".frontWheelImpactBucket") c.frontWheelImpactBucket ++
  fl (p ++ ".rearWheelImpactBucket") c.rearWheelImpactBucket ++
  fl (p ++ ".bodyImpactBucket") c.bodyImpactBucket ++
  nt (p ++ ".wheelContactCount") c.wheelContactCount.toNat ++
  nt (p ++ ".bodyContactCount") c.bodyContactCount.toNat ++
  vec (p ++ ".bodyContactPointSum") c.bodyContactPointSum ++
  vec (p ++ ".bodyContactNormalSum") c.bodyContactNormalSum

def rad (p : String) (r : RadiusSteeringState) : Out :=
  fl (p ++ ".steerAngle") r.steerAngle ++ fl (p ++ ".previousSteerSign") r.previousSteerSign ++
  nt (p ++ ".phase") (rsp r.phase)

def rtState (p : String) (r : RealTimeState) : Out :=
  fl (p ++ ".damperAbsorb") r.damperAbsorb ++ fl (p ++ ".damperVelocity") r.damperVelocity ++
  fl (p ++ ".maxReplacementY") r.maxReplacementY ++ mat (p ++ ".visualRotation") r.visualRotation ++
  mat (p ++ ".contactFrame") r.contactFrame ++ vec (p ++ ".latestContactPoint") r.latestContactPoint ++
  fl (p ++ ".wheelAngularSpeed") r.wheelAngularSpeed ++ bl (p ++ ".contactPresent") r.contactPresent ++
  nt (p ++ ".contactMaterial") r.contactMaterial ++ bl (p ++ ".slipping") r.slipping ++
  vec (p ++ ".peerZAxisInCarLocal") r.peerZAxisInCarLocal ++
  nt (p ++ ".peerCorpusId.value") r.peerCorpusId.value.toNat ++
  nt (p ++ ".contactNormalSampleCount") r.contactNormalSampleCount.toNat ++
  vec (p ++ ".accumulatedContactNormal") r.accumulatedContactNormal ++
  fl (p ++ ".wheelSpinAngle") r.wheelSpinAngle ++
  fl (p ++ ".currentVisualSteerAngle") r.currentVisualSteerAngle ++
  fl (p ++ ".targetVisualSteerAngle") r.targetVisualSteerAngle ++
  bl (p ++ ".rejectedNormalContact") r.rejectedNormalContact ++
  vec (p ++ ".rejectedNormalContactPoint") r.rejectedNormalContactPoint

def wstate (p : String) (s : WheelState) : Out :=
  fl (p ++ ".damperAbsorb") s.damperAbsorb ++ fl (p ++ ".wheelSpinAngle") s.wheelSpinAngle ++
  fl (p ++ ".currentVisualSteerAngle") s.currentVisualSteerAngle ++
  nt (p ++ ".contactMaterial") s.contactMaterial ++ bl (p ++ ".contactPresent") s.contactPresent ++
  bl (p ++ ".slipping") s.slipping ++ vec (p ++ ".worldSurfacePoint") s.worldSurfacePoint ++
  vec (p ++ ".localSurfacePoint") s.localSurfacePoint ++ mat (p ++ ".visualRotation") s.visualRotation ++
  bl (p ++ ".rejectedNormalContact") s.rejectedNormalContact ++
  vec (p ++ ".rejectedNormalContactPoint") s.rejectedNormalContactPoint

def wheel (p : String) (w : SimulationWheel) : Out :=
  bl (p ++ ".killsLateralSpeedOnContact") w.killsLateralSpeedOnContact ++
  nt (p ++ ".axle") (wax w.axle) ++ fl (p ++ ".rollingRadius") w.rollingRadius ++
  vec (p ++ ".forceApplicationPoint") w.forceApplicationPoint ++
  rtState (p ++ ".realTimeState") w.realTimeState ++
  wstate (p ++ ".previousPhysicsState") w.previousPhysicsState ++
  wstate (p ++ ".currentPhysicsState") w.currentPhysicsState ++
  wstate (p ++ ".previousAsyncState") w.previousAsyncState ++
  wstate (p ++ ".asyncState") w.asyncState

def vstate (p : String) (v : VehicleState) : Out :=
  fl (p ++ ".forwardSpeed") v.forwardSpeed ++ fl (p ++ ".sideSpeed") v.sideSpeed ++
  fl (p ++ ".steeringControl") v.steeringControl ++ fl (p ++ ".lowSpeedGateA") v.lowSpeedGateA ++
  fl (p ++ ".lowSpeedGateB") v.lowSpeedGateB ++ nt (p ++ ".turboActive") v.turboActive.toNat ++
  fl (p ++ ".turboProgressRatio") v.turboProgressRatio ++
  nt (p ++ ".wheelSpeedOverrideActive") v.wheelSpeedOverrideActive.toNat ++
  fl (p ++ ".surfaceFeedbackAccumulator") v.surfaceFeedbackAccumulator ++
  fl (p ++ ".feedbackSideSpringValue") v.feedbackSideSpringValue ++
  fl (p ++ ".feedbackForwardSpringValue") v.feedbackForwardSpringValue ++
  fl (p ++ ".feedbackRamp1") v.feedbackRamp1 ++ fl (p ++ ".feedbackRamp0") v.feedbackRamp0 ++
  iso (p ++ ".corpusIso") v.corpusIso ++ nt (p ++ ".vehicleEvent0Value") v.vehicleEvent0Value.toNat ++
  nt (p ++ ".waterSplashEventCounter") v.waterSplashEventCounter.toNat ++
  vec (p ++ ".localLinearSpeed") v.localLinearSpeed ++
  fl (p ++ ".materialFeedbackSpeed") v.materialFeedbackSpeed ++
  fl (p ++ ".materialFeedbackIntensity") v.materialFeedbackIntensity

def vcs (p : String) (v : VehicleCarState) : Out :=
  vstate (p ++ ".base") v.base ++ fl (p ++ ".engineInputMemory") v.engineInputMemory ++
  bl (p ++ ".airControlRefreshMemory") v.airControlRefreshMemory ++
  nt (p ++ ".engineControlState") (ecs v.engineControlState) ++
  nt (p ++ ".shiftDirection") (shd v.shiftDirection) ++
  bl (p ++ ".hasWheelContact") v.hasWheelContact ++ bl (p ++ ".hasBodyContact") v.hasBodyContact ++
  fl (p ++ ".bodyContactVerticalAngle") v.bodyContactVerticalAngle ++
  bl (p ++ ".bodyContactZPositive") v.bodyContactZPositive ++
  fl (p ++ ".bodyContactHorizontalAngle") v.bodyContactHorizontalAngle ++
  bl (p ++ ".noGroundFrictionGuard") v.noGroundFrictionGuard

def frame (p : String) (f : FrameHistory) : Out :=
  vcs (p ++ ".physicsPrevious") f.physicsPrevious ++ vcs (p ++ ".physicsCurrent") f.physicsCurrent ++
  vcs (p ++ ".asyncCurrent") f.asyncCurrent ++ vcs (p ++ ".asyncPrevious") f.asyncPrevious

def dyna (p : String) (d : DynaPart) : Out := spr (p ++ ".spring") d.spring

def fdr (p : String) (f : ForceAccumulators) : Out :=
  vec (p ++ ".force") f.force ++ vec (p ++ ".impulse") f.impulse

def vehicle (p : String) (v : SceneVehicle) : Out :=
  (List.range 2).foldr (fun i acc =>
    let q := p ++ ".vehicleEvents." ++ toString i
    let e := v.vehicleEvents[i]!
    bl (q ++ ".initialized") e.initialized ++ nt (q ++ ".value") e.value.toNat ++ acc) [] ++
  bl (p ++ ".water.splashPending") v.water.splashPending ++
  vec (p ++ ".water.splashLocalSpeed") v.water.splashLocalSpeed ++
  bl (p ++ ".updateAsync") v.updateAsync ++ bl (p ++ ".networked") v.networked ++
  nt (p ++ ".predictionDelayTicks") v.predictionDelayTicks.toNat ++
  fl (p ++ ".asyncPeriodSeconds") v.asyncPeriodSeconds

def mobil (p : String) (m : SceneMobil) : Out :=
  bl (p ++ ".replayMotionChangesLocations") m.replayMotionChangesLocations ++
  bl (p ++ ".replayCollisionUsesInitialTransform") m.replayCollisionUsesInitialTransform ++
  bl (p ++ ".absorbContactEnabled") m.absorbContactEnabled ++
  bl (p ++ ".physicsUpdatesEnabled") m.physicsUpdatesEnabled

/-- The car-level defaults (`CarState`), then each struct's own default. -/
def carDefaults : Out :=
  let c : CarState := {}
  vehicle "CarState.vehicle" c.vehicle ++ mobil "CarState.mobil" c.mobil ++
  nt "CarState.wheels.size" c.wheels.size ++
  ctl "CarState.controls" c.controls ++ fbk "CarState.feedback" c.feedback ++
  fl "CarState.linearSpeedCap" c.linearSpeedCap ++ integ "CarState.integration" c.integration ++
  frame "CarState.frameHistory" c.frameHistory ++ eng "CarState.engine" c.engine ++
  fl "CarState.reverseGearSpeedThreshold" c.reverseGearSpeedThreshold ++
  turbo "CarState.turbo" c.turbo ++ air "CarState.airControl" c.airControl ++
  con "CarState.contacts" c.contacts ++ rad "CarState.radiusSteering" c.radiusSteering ++
  slip "CarState.slipMemory" c.slipMemory ++ gdr "CarState.gearedDrive" c.gearedDrive ++
  nt "CarState.lastComputeForcesTick" c.lastComputeForcesTick.toNat ++
  (List.range 4).foldr (fun i acc => dyna ("CarState.dynaParts." ++ toString i) c.dynaParts[i]! ++ acc) [] ++
  fdr "CarState.forceAccumulators" c.forceAccumulators

def standaloneDefaults : Out :=
  ctl "Controls" {} ++ eng "EngineState" {} ++ gdr "GearedDriveState" {} ++
  slip "SlipMemoryState" {} ++ integ "IntegrationFlags" {} ++ fbk "FeedbackState" {} ++
  turbo "TurboState" {} ++ air "AirControlState" {} ++ con "ContactsState" {} ++
  rad "RadiusSteeringState" {} ++ fdr "ForceAccumulators" {} ++ rtState "RealTimeState" {} ++
  wstate "WheelState" {} ++ wheel "SimulationWheel" {} ++ vstate "VehicleState" {} ++
  vcs "VehicleCarState" {} ++ frame "FrameHistory" {} ++ dyna "DynaPart" {} ++
  mobil "SceneMobil" {}

def dumpDefaults : List (String × Nat) := carDefaults ++ standaloneDefaults

end DefaultsDump
end Engine
end Forever
