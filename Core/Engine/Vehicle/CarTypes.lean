/-
  Car state for ForeverValidator `CSceneVehicleCar` (`engine/scene/scene_vehicle_car.h`) and
  its enums (`scene_vehicle_car_types.h`), plus the constants of
  `scene_vehicle_car_internal.h` that the ported functions use.

  The records carry the C++ member names, and the nesting of the C++ structs. Every data member
  of every struct declared in scene_vehicle_car.h is present (the private helper structs of the
  legacy, model 4/5/6, geared and feedback paths included). The base classes `CSceneVehicle` and
  `CSceneMobil` are held as the `vehicle` and `mobil` members (their own data, see SceneTypes.lean).
  Pointers and references to engine objects are ids (`Option Nat`); `CMwId` is `Option UInt32`.
  The turbo sound source is a sound-output handle with no simulation effect and is not modelled.

  Defaults are the C++ member initializers. The `CarState` defaults also apply the
  `CSceneVehicleCar` constructor's member-initializer list and body (ImpulseFromForce mode, the
  feedback spring values, the geared-drive radii, `linearSpeedCap`, `reverseGearSpeedThreshold`,
  the dyna-part springs). `VehicleReset()` is a function and is not applied by the defaults.

  Parameters that the C++ reads from outside this module (the active tuning reached through
  `Tunings()`, the linear speed of the physics item, the wheel rest rotations, and the calls
  to wheel/collision code) are explicit arguments of the ported functions.
-/
import Core.Engine.Vehicle.Struct
import Core.Engine.Vehicle.Math
import Core.Engine.Vehicle.SceneTypes
import Core.Engine.Vehicle.Material
import Core.Engine.Binary32Math

namespace Forever
namespace Engine

/-- `CSceneVehicleCarEngineControlState`. -/
inductive EngineControlState | steady | gearShift | forwardTransition | reverseTransition | burnoutHold
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarShiftDirection`. -/
inductive ShiftDirection | up | down
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarRadiusSteeringPhase`. -/
inductive RadiusSteeringPhase | idle | directInput | capturedSlipAngle
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarImpactState`. -/
inductive ImpactState | none | low | high
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarBurnoutPhase`. -/
inductive BurnoutPhase | inactive | timedSpin | circularDrift | exitFade
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCarSpecialContactMode`. -/
inductive SpecialContactMode | none | impulseFromForce | solidFeedback | turbo
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleCar::ETurboType`. -/
inductive TurboType | inactive | direct | roulette
  deriving DecidableEq, Repr, Inhabited

/-- `GmSpring<float>` with the given stiffness and damping and zero state (the constructor of
    `CSceneVehicleCar` sets these two members and calls `ClearVals()`). -/
def springWith (stiffness damping : B32) : Spring :=
  { stiffness := stiffness, damping := damping, value := f0, target := f0, velocity := f0 }

/-- `CSceneVehicleCar::SControls`. -/
structure Controls where
  lowSpeedGateA : B32 := f0
  lowSpeedGateB : B32 := f0
  steeringControl : B32 := f0
  specialContactResponseGate : B32 := f0
  currentSteering : B32 := f0
  forcedLowSpeedFriction : Bool := false
  specialContactResponseMode : SpecialContactMode := .none
  noGroundFrictionGuard : Bool := false
  deriving Inhabited

/-- `CSceneVehicleCar::SControlInput`. -/
structure ControlInput where
  lowSpeedGateA : B32 := f0
  lowSpeedGateB : B32 := f0
  steering : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::SConditionState`. The `std::array<..., 4>` members are length-4 arrays. -/
structure ConditionState where
  localSpeed : Vec3 := Vec3.zero
  freeWheeling : Bool := false
  lateralContact : Bool := false
  sliding : Bool := false
  gear : Int := 0
  rpm : B32 := f0
  turningRate : B32 := f0
  turboType : UInt32 := 0
  turboBoostFactor : B32 := f0
  wheelGroundContact : Array Bool := #[false, false, false, false]
  wheelSliding : Array Bool := #[false, false, false, false]
  wheelSurface : Array UInt16 := #[0, 0, 0, 0]
  deriving Inhabited

/-- `CSceneVehicleCar::SFeedback`. The member defaults are `GmSpring` default constructions;
    the car constructor overrides them (see `CarState.feedback`). -/
structure FeedbackState where
  forwardSpring : Spring := gmSpringDefault
  sideSpring : Spring := gmSpringDefault
  ramp0 : B32 := f0
  ramp1 : B32 := f0
  springDriveLimit : B32 := f0
  springVelocityLimit : B32 := f0
  springValueLimit : B32 := f0
  surfaceAccumulator : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::STurbo`. `sourceCorpusId` is a `CHmsCorpusId` (0 = unassigned). -/
structure TurboState where
  rouletteTickOrigin : UInt32 := 0
  progressRatio : B32 := f0
  impulseScale : B32 := f0
  startTick : UInt32 := 0
  endTick : UInt32 := 0
  type : TurboType := .inactive
  sourceCorpusId : HmsCorpusId := {}
  type2Phase : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::SAirControl`. -/
structure AirControlState where
  refreshMemory : Bool := false
  memoryTick : UInt32 := 0
  memoryAngular : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneVehicleCar::SContacts`. The material members are `EPlugSurfaceMaterialId` values
    (`SurfaceMaterialId`, default `Concrete`). -/
structure ContactsState where
  bodyImpactState : ImpactState := .none
  lastBodyContactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  lastWheelContactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  bodyContactPresent : Bool := false
  lateralSlowDownContactActive : Bool := false
  lateralSlowDownLastTick : UInt32 := 0
  specialContactImpulseCooldownUntil : UInt32 := 0
  frontWheelImpactState : ImpactState := .none
  rearWheelImpactState : ImpactState := .none
  peakRearWheelImpactState : ImpactState := .none
  peakFrontWheelImpactState : ImpactState := .none
  peakBodyImpactState : ImpactState := .none
  peakWheelImpactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  peakBodyImpactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  frontWheelImpactBucket : B32 := f0
  rearWheelImpactBucket : B32 := f0
  bodyImpactBucket : B32 := f0
  wheelContactCount : UInt32 := 0
  bodyContactCount : UInt32 := 0
  bodyContactPointSum : Vec3 := Vec3.zero
  bodyContactNormalSum : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneVehicleCar::SRadiusSteeringState`. -/
structure RadiusSteeringState where
  steerAngle : B32 := f0
  previousSteerSign : B32 := f0
  phase : RadiusSteeringPhase := .idle
  deriving Inhabited

/-- `CSceneVehicleCar::SSlipMemoryState`. -/
structure SlipMemoryState where
  active : Bool := false
  lastTick : UInt32 := 0
  startTick : UInt32 := 0
  elapsedTicks : UInt32 := 0
  steeringMemoryTick : UInt32 := 0
  steeringMemorySlip : Bool := false
  deriving Inhabited

/-- `CSceneVehicleCar::SGearedDriveState`. The constructor sets the burnout radii, the
    active steer slow-down scale and the wheel longitudinal span (see `CarState.gearedDrive`). -/
structure GearedDriveState where
  engineState : EngineControlState := .steady
  burnoutPhase : BurnoutPhase := .inactive
  wheelSpeedOverrideActive : Bool := false
  frameIso : Iso4 := zeroIso4
  scaledCurrentForce : Vec3 := Vec3.zero
  burnoutCenter : Vec3 := Vec3.zero
  burnoutBaseRadius : B32 := f0
  burnoutTargetRadius : B32 := f0
  burnoutStartTick : UInt32 := 0
  burnoutExitStartTick : UInt32 := 0
  burnoutContactNormal : Vec3 := Vec3.zero
  burnoutDirection : B32 := f0
  localSpeed : Vec3 := Vec3.zero
  activeSteerSlowDownScale : B32 := f0
  wheelDriveSpeedInhibited : Bool := false
  inputWindowExceeded : Bool := false
  shiftDirection : ShiftDirection := .up
  wheelLongitudinalSpan : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::SForceAccumulators`. -/
structure ForceAccumulators where
  force : Vec3 := Vec3.zero
  impulse : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneVehicleCar::SIntegration`. -/
structure IntegrationFlags where
  updateWheelVisuals : Bool := true
  integrateWheels : Bool := true
  integrateEngine : Bool := true
  zeroHorizontalSpeed : Bool := false
  speedBlocked : Bool := true
  speedBlockedSecondary : Bool := true
  deriving Inhabited

/-- `CSceneVehicleCar::SEngine`. The C++ constructor sets `engineInputMax` 11000, the two
    low-speed feedback scales 1 and 0, `slipRpmScale` 1, `gearIndex` 1; the defaults here
    are the constructor's values. -/
structure EngineState where
  engineInputMax : B32 := flit "11000.0"
  lowSpeedFeedbackGateScale : B32 := f1
  lowSpeedFeedbackFrictionScale : B32 := f0
  lowSpeedFeedbackForce : B32 := f0
  engineInputMemory : B32 := f0
  targetTransmissionInput : B32 := f0
  slipRpmScale : B32 := f1
  shiftCooldown : B32 := f0
  useLowSpeedGateB : Bool := false
  gearIndex : Int := 1
  deriving Inhabited

/-- `CSceneVehicleCar::SSimulationWheel::SRealTimeState`. -/
structure RealTimeState where
  damperAbsorb : B32 := f0
  damperVelocity : B32 := f0
  maxReplacementY : B32 := f0
  visualRotation : Mat3 := Mat3.zero
  contactFrame : Mat3 := Mat3.zero
  latestContactPoint : Vec3 := Vec3.zero
  wheelAngularSpeed : B32 := f0
  contactPresent : Bool := false
  contactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  slipping : Bool := false
  peerZAxisInCarLocal : Vec3 := Vec3.zero
  peerCorpusId : HmsCorpusId := {}
  contactNormalSampleCount : UInt32 := 0
  accumulatedContactNormal : Vec3 := Vec3.zero
  wheelSpinAngle : B32 := f0
  currentVisualSteerAngle : B32 := f0
  targetVisualSteerAngle : B32 := f0
  rejectedNormalContact : Bool := false
  rejectedNormalContactPoint : Vec3 := Vec3.zero
  deriving Inhabited

namespace RealTimeState

/-- The state a `SSimulationWheel` is constructed with: `SRealTimeState::ResetSimulationState`
    sets both matrices to identity. -/
def wheelDefault : RealTimeState :=
  { visualRotation := Mat3.setDiagonal f1 f1 f1, contactFrame := Mat3.setDiagonal f1 f1 f1 }

end RealTimeState

/-- `CSceneVehicleCar::SSimulationWheel::SState`. -/
structure WheelState where
  damperAbsorb : B32 := f0
  wheelSpinAngle : B32 := f0
  currentVisualSteerAngle : B32 := f0
  contactMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  contactPresent : Bool := false
  slipping : Bool := false
  worldSurfacePoint : Vec3 := Vec3.zero
  localSurfacePoint : Vec3 := Vec3.zero
  visualRotation : Mat3 := Mat3.zero
  rejectedNormalContact : Bool := false
  rejectedNormalContactPoint : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneVehicleCar::SSimulationWheel`. The constructor runs `ResetSimulationState()`, so the
    defaults are that reset's values (`rollingRadius` 1, identity matrices, identity surface
    isometries). -/
structure SimulationWheel where
  killsLateralSpeedOnContact : Bool := false
  axle : VehicleWheelAxle := .rear
  rollingRadius : B32 := f1
  surfaceHandler : SurfaceHandler := {}
  forceApplicationPoint : Vec3 := Vec3.zero
  realTimeState : RealTimeState := RealTimeState.wheelDefault
  previousPhysicsState : WheelState := {}
  currentPhysicsState : WheelState := {}
  previousAsyncState : WheelState := {}
  asyncState : WheelState := {}
  deriving Inhabited

/-- `CSceneVehicleCar::SVehicleCarState`: the `CSceneVehicle::SVehicleState` base is `base`. -/
structure VehicleCarState where
  base : VehicleState := {}
  engineInputMemory : B32 := f0
  airControlRefreshMemory : Bool := false
  engineControlState : EngineControlState := .steady
  shiftDirection : ShiftDirection := .up
  hasWheelContact : Bool := false
  hasBodyContact : Bool := false
  bodyContactVerticalAngle : B32 := f0
  bodyContactZPositive : Bool := false
  bodyContactHorizontalAngle : B32 := f0
  noGroundFrictionGuard : Bool := false
  deriving Inhabited

/-- `CSceneVehicleCar::SFrameHistory`. -/
structure FrameHistory where
  physicsPrevious : VehicleCarState := {}
  physicsCurrent : VehicleCarState := {}
  asyncCurrent : VehicleCarState := {}
  asyncPrevious : VehicleCarState := {}
  deriving Inhabited

/-- `CSceneVehicleCar::SDynaPart`. `id` is a `CMwId` (`none` = invalid). The constructor sets
    the spring to stiffness 120 and damping 3 and clears its state. -/
structure DynaPart where
  id : Option UInt32 := none
  spring : Spring := springWith (flit "120.0") (flit "3.0")
  deriving Inhabited

/-- `CSceneVehicleCar::RuntimeClone`. Its `linearSpeedCap` and `reverseGearSpeedThreshold` are
    value-initialized (0), not the constructor's values. -/
structure CarRuntimeClone where
  vehicle : SceneVehicleRuntimeClone := {}
  wheels : Array SimulationWheel := #[]
  controls : Controls := {}
  feedback : FeedbackState := {}
  linearSpeedCap : B32 := f0
  integration : IntegrationFlags := {}
  frameHistory : FrameHistory := {}
  engine : EngineState := {}
  reverseGearSpeedThreshold : B32 := f0
  turbo : TurboState := {}
  airControl : AirControlState := {}
  contacts : ContactsState := {}
  radiusSteering : RadiusSteeringState := {}
  slipMemory : SlipMemoryState := {}
  gearedDrive : GearedDriveState := {}
  lastComputeForcesTick : UInt32 := 0
  dynaPartSprings : Array Spring := Array.replicate 4 gmSpringDefault
  forceAccumulators : ForceAccumulators := {}
  deriving Inhabited

/-- `CSceneVehicleCar::DirtSlideForces`. -/
structure DirtSlideForces where
  front : Vec3 := Vec3.zero
  rear : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneVehicleCar::GearedWheelSideForceResult`. -/
structure GearedWheelSideForceResult where
  force : B32 := f0
  sideLimit : B32 := f0
  sideRequested : B32 := f0
  slipped : Bool := false
  deriving Inhabited

/-- `CSceneVehicleCar::OpposingLongitudinalResult`. -/
structure OpposingLongitudinalResult where
  force : B32 := f0
  slipped : Bool := false
  deriving Inhabited

/-- `CSceneVehicleCar::Model4ForceState`. -/
structure Model4ForceState where
  speedMagnitude : B32 := f0
  steerAngle : B32 := f0
  steerAngleSin : B32 := f0
  steerAngleCos : B32 := f1
  steeredSide : Vec3 := ⟨f1, f0, f0⟩
  forwardSpeed : B32 := f0
  sideSpeedForExit : B32 := f0
  wasRadiusSteeringActive : Int := 0
  slipSeen : Int := 0
  driveForce : B32 := f0
  opposingLongitudinalForce : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::Model5ForceState`. -/
structure Model5ForceState where
  waterActive : Int := 0
  wasSlipping : Bool := false
  slipSeen : Int := 0
  sideForceLimitTotal : B32 := f0
  requestedSideForceTotal : B32 := f0
  tick : UInt32 := 0
  accelBase : B32 := f0
  driveForce : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleCar::Model6ForceState`. -/
structure Model6ForceState where
  frameY : B32 := f0
  waterActive : Int := 0
  dirtSlideSurface : Bool := false
  tick : UInt32 := 0
  slipSeen : Int := 0
  sideForceLimitTotal : B32 := f0
  requestedSideForceTotal : B32 := f0
  wheelCount : UInt32 := 0
  deriving Inhabited

/-- `CSceneVehicleCar::LegacyForceRequest`. Its members are references in C++; here they hold
    the referenced values. The C++ struct has no default construction (no defaults). -/
structure LegacyForceRequest where
  dt : B32
  currentForce : Vec3
  slopeAdherenceA : B32
  slopeAdherenceB : B32
  linearSpeed : Vec3
  angularSpeed : Vec3
  visualSteerYaw : B32
  hasGroundMaterial : Bool
  materialVals : BlendableVals
  outSlipFlag : Int
  outSurfaceFeedback : B32

/-- An effect on the physics item made by a car-level callee that only sees the `CarState`
    (`AddVehicleCentralForce`, `AddVehicleTorque`, `AddVehicleForce`): the integration layer
    (Runtime/Wiring.lean) replays the log, in order, on the item's body. Not part of the C++ car. -/
inductive ItemEffect
  | centralForce (force : Vec3)
  | torque (torque : Vec3)
  | forceAt (force point : Vec3)
  deriving Inhabited

/-- `CSceneVehicleCar` (`CSceneVehicle` and `CSceneMobil` data in `vehicle` and `mobil`).
    `turboSoundSource` (a sound output handle) and the `CSceneObject` base are not modelled.
    `dynaParts` are the four `SDynaPart`s. -/
structure CarState where
  vehicle : SceneVehicle := {}
  mobil : SceneMobil := {}
  vehicleStruct : Option Nat := none
  wheelSurfaceObserver : Option Nat := none
  wheels : Array SimulationWheel := #[]
  controls : Controls := { specialContactResponseMode := .impulseFromForce }
  feedback : FeedbackState :=
    { forwardSpring := springWith (flit "150.0") (flit "8.0")
      sideSpring := springWith (flit "150.0") (flit "8.0")
      springDriveLimit := flit "10.0"
      springVelocityLimit := flit "15.0"
      springValueLimit := f1 }
  linearSpeedCap : B32 := flit "277.77777"
  integration : IntegrationFlags := {}
  frameHistory : FrameHistory := {}
  engine : EngineState := {}
  reverseGearSpeedThreshold : B32 := flit "10.0"
  turbo : TurboState := {}
  airControl : AirControlState := {}
  contacts : ContactsState := {}
  radiusSteering : RadiusSteeringState := {}
  slipMemory : SlipMemoryState := {}
  gearedDrive : GearedDriveState :=
    { burnoutBaseRadius := f1
      burnoutTargetRadius := flit "2.0"
      activeSteerSlowDownScale := f1
      wheelLongitudinalSpan := f1 }
  lastComputeForcesTick : UInt32 := 0
  dynaParts : Array DynaPart := Array.replicate 4 {}
  forceAccumulators : ForceAccumulators := {}
  /-- Integration-layer log of item effects (see `ItemEffect`); empty at rest. -/
  itemEffects : Array ItemEffect := #[]
  /-- Lean-only: uberbug-model observations made by the car code (donut entry, radius
      correction), moved to `HmsWorld.uberLog` by the force hook. The engine never reads it. -/
  uberEvents : Array UberObs := #[]
  deriving Inhabited

namespace CarState

def withEngine (c : CarState) (e : EngineState) : CarState := { c with engine := e }

def withGearedDrive (c : CarState) (g : GearedDriveState) : CarState := { c with gearedDrive := g }

def setWheel (c : CarState) (index : Nat) (w : SimulationWheel) : CarState :=
  { c with wheels := c.wheels.set! index w }

end CarState

/-- Callees outside this module, passed in by the caller (wheel and collision code). The
    generator's test uses the same deterministic stand-ins on both sides. -/
structure VehicleCallees where
  /-- `CSceneVehicleCar::WheelUpdateSpeedFromVehicleSpeed(wheel, speed, dt)`. -/
  wheelUpdateSpeedFromVehicleSpeed : SimulationWheel → B32 → B32 → SimulationWheel
  /-- `CSceneVehicleCar::WheelIntegrate(wheel, dt)`. -/
  wheelIntegrate : SimulationWheel → B32 → SimulationWheel
  /-- `SSimulationWheel::SRealTimeState::Integrate(dt)`. -/
  realTimeIntegrate : RealTimeState → B32 → RealTimeState
  /-- `CSceneVehicleCar::RefreshCollisionTree()`. -/
  refreshCollisionTree : CarState → CarState

/- Constants of `scene_vehicle_car_internal.h` used by the ported functions. -/
namespace CarConstants

def engineInputActiveThreshold : B32 := flit "0.1"
def gearShiftInputMemoryThreshold : B32 := flit "1000.0"
def gearShiftCooldown : B32 := flit "0.025"
def burnoutReverseGearShiftCooldown : B32 := flit "0.002"
def legacyEngineGearChangeCooldown : B32 := flit "0.04"
def legacyEngineWeightedSpeedXScale : B32 := flit "0.3"
def legacyEngineWeightedSpeedYScale : B32 := flit "0.1"
def legacyEngineSpeedNormScale : B32 := flit "0.2"
def legacyEngineCooldownDecayScale : B32 := flit "1.9"
def legacyEngineGroundInputRate : B32 := flit "12.0"
def legacyEngineAirborneInputRate : B32 := flit "3.5"
def slipRpmScaleMax : B32 := flit "1.15"
def slipRpmScaleApproachRate : B32 := flit "0.3"
def wheelVisualDefaultMaxSteerDegrees : B32 := flit "30.0"
def degreesToRadiansDivisor : B32 := flit "180.0"

/-- `CSceneVehicleCar::s_TurboRoulettePeriodMs` (static, `1000ul` in scene_vehicle_car.cpp). -/
def turboRoulettePeriodMs : UInt64 := 1000

end CarConstants

end Engine
end Forever
