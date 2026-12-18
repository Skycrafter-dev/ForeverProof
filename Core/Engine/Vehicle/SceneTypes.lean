/-
  Data members of ForeverValidator's scene-object headers that the vehicle reads:
  * `scene_mobil.h`: `CSceneObjectLink`, `CSceneMobil` (own members) and `CSceneMobil::RuntimeClone`.
  * `scene_vehicle.h`: `CSceneVehicle` (own members), `SVehicleState`, `SStateSampleWindow`,
    `SSurfaceHandler`, `SEventSlot`, `SWaterState`, `EVehicleEvent`, `RuntimeClone`.
  * `plug_solid.h`: `CPlugSolid` (own members) with the `CPlugPhysicalObject` it owns.

  Conventions:
  * Pointers and references to engine objects are ids (`Option Nat`, `none` = nullptr; `Array Nat`
    for owning containers of ids), as in Dynamics/World.lean.
  * `CMwId` is `Option UInt32` (`none` = invalid), as in Vehicle/Struct.lean.
  * Default values are the C++ member initializers. A class with a user-provided constructor
    takes the constructor's values where the constructor is in the same module (`CPlugSolid`'s
    physical object applies `SetInertiaMatrixSphere(1)`); the pointer members that the C++
    constructors allocate (`CSceneMobil`'s `hmsItem`) default to `none` and are assigned by
    the constructing module.
  * Skipped members: `CSceneMobil::callbackBinding` (`unique_ptr` to the callback binding
    object; the Dynamics layer models callbacks as events, see World.lean) and
    `CPlugSolid::s_ParamId_PackBrotherShaders` (static parameter id, no simulation effect).
    The base classes `CSceneObject` and `CMwNod` are outside these headers and are not modelled.
-/
import Core.Engine.Dynamics.World
import Core.Engine.Dynamics.Registry
import Core.Engine.Geometry.Surface
import Core.Engine.Geometry.SurfaceMaterial
import Core.Engine.Gm.Quaternion

namespace Forever
namespace Engine

/-- `GmIso4` after `SetIdentity()`. -/
def identityIso4 : Iso4 := Iso4.setIdentity

/-- `GmIso4 {}`: every member value-initialized to zero. -/
def zeroIso4 : Iso4 := ⟨Mat3.zero, Vec3.zero⟩

/-- `GmSpring<float>::GmSpring()`: stiffness 40, damping `GetCriticalKa()`, state zero. -/
def gmSpringDefault : Spring :=
  let base : Spring := { stiffness := flit "40.0", damping := f0, value := f0, target := f0,
                         velocity := f0 }
  { base with damping := base.getCriticalKa }

/-- `CSceneVehicle::EVehicleEvent`. -/
inductive VehicleEvent | none | waterSplash
  deriving DecidableEq, Repr, Inhabited

/-- `CPlugPhysicalObject()` applies `SetInertiaMatrixSphere(1.0f)` to the default parameters:
    the inertia is `identity * (3 / (radius * (4 * Pi * radius * radius)))` times `1 / mass`
    with radius 1 and mass 1, Pi = 3.1415927f. -/
def sphereInertiaRadiusOne : Mat3 :=
  let radiusScale : B32 := flit "3.0" / (flit "1.0" * (flit "4.0" * flit "3.1415927") * flit "1.0" * flit "1.0")
  Mat3.setDiagonal radiusScale radiusScale radiusScale

/-- `CPlugPhysicalParameters` as held by `CPlugPhysicalObject` (member initializers, then the
    constructor's sphere inertia). -/
def physicalParamsDefault : PhysicalParams :=
  { mass := f1
    impulseInertia := sphereInertiaRadiusOne
    linearFluidFriction := flit "0.1"
    physicalResponseCoefA := flit "0.3"
    physicalResponseCoefB := flit "0.3"
    vehicleContactFeedbackScale := f1
    localCenterOfMass := Vec3.zero }

/-! ### scene_vehicle.h -/

/-- `CSceneVehicle::SVehicleState`. -/
structure VehicleState where
  forwardSpeed : B32 := f0
  sideSpeed : B32 := f0
  steeringControl : B32 := f0
  lowSpeedGateA : B32 := f0
  lowSpeedGateB : B32 := f0
  turboActive : UInt32 := 0
  turboProgressRatio : B32 := f0
  wheelSpeedOverrideActive : UInt32 := 0
  surfaceFeedbackAccumulator : B32 := f0
  feedbackSideSpringValue : B32 := f0
  feedbackForwardSpringValue : B32 := f0
  feedbackRamp1 : B32 := f0
  feedbackRamp0 : B32 := f0
  corpusIso : Iso4 := zeroIso4
  vehicleEvent0Value : UInt32 := 1
  waterSplashEventCounter : UInt32 := 1
  localLinearSpeed : Vec3 := Vec3.zero
  materialFeedbackSpeed : B32 := f0
  materialFeedbackIntensity : B32 := f0
  deriving Inhabited

/-- `CSceneVehicle::SStateSampleWindow`. -/
structure StateSampleWindow where
  previousTick : UInt32 := 0
  currentTick : UInt32 := 0
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicle::SSurfaceHandler`. `tree` is the `CPlugTree *` (`none` = nullptr). The
    constructor sets both isometries to identity. -/
structure SurfaceHandler where
  tree : Option Nat := none
  restIso : Iso4 := identityIso4
  currentIso : Iso4 := identityIso4
  deriving Inhabited

/-- `CSceneVehicle::SEventSlot`. -/
structure EventSlot where
  initialized : Bool := false
  value : UInt32 := 1
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicle::SWaterState`. -/
structure WaterState where
  boxLocal : BoxAligned := { center := Vec3.zero, halfExtents := ⟨flit "-1.0", flit "-1.0", flit "-1.0"⟩ }
  splashPending : Bool := false
  splashLocalSpeed : Vec3 := Vec3.zero
  deriving Inhabited

/-- `CSceneMobil::RuntimeClone`. -/
structure SceneMobilRuntimeClone where
  absorbContactEnabled : Bool := false
  physicsUpdatesEnabled : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicle::RuntimeClone`. -/
structure SceneVehicleRuntimeClone where
  mobil : SceneMobilRuntimeClone := {}
  vehicleEvents : Array EventSlot := #[{}, {}]
  water : WaterState := {}
  updateAsync : Bool := true
  networked : Bool := false
  predictionDelayTicks : UInt32 := 0
  stateSampleWindow : Option StateSampleWindow := none
  asyncPeriodSeconds : B32 := f0
  deriving Inhabited

/-- The own data members of `CSceneVehicle` (its `CSceneMobil` base is `SceneMobil`).
    `materialRemap` holds `CSceneVehicleMaterialRemapIndex` (`u32`) values. -/
structure SceneVehicle where
  tuningContainer : Option Nat := none
  materialContainer : Option Nat := none
  materialRemap : Array UInt32 := #[]
  vehicleEvents : Array EventSlot := #[{}, {}]
  water : WaterState := {}
  updateAsync : Bool := true
  networked : Bool := false
  predictionDelayTicks : UInt32 := 0
  stateSampleWindow : Option StateSampleWindow := none
  asyncPeriodSeconds : B32 := f0
  deriving Inhabited

/-! ### scene_mobil.h -/

/-- The own data members of `CSceneMobil`. The `CSceneObject` base is outside these headers.
    `hmsItem` is the `unique_ptr<CHmsItem>` (allocated by the constructor). `links` are the
    `CSceneObjectLink` ids. -/
structure SceneMobil where
  hmsItem : Option Nat := none
  attachedPhysicsItem : Option Nat := none
  triggerPhysicsItems : Array Nat := #[]
  owningBlock : Option Nat := none
  model : Option Nat := none
  solidMotion : Option Nat := none
  visibilityMotion : Option Nat := none
  links : Array Nat := #[]
  messageHandler : Option Nat := none
  staticSolidAsset : Option Nat := none
  initialItemProperties : Option ItemProps := none
  replayMotionChangesLocations : Bool := false
  replayCollisionUsesInitialTransform : Bool := false
  absorbContactEnabled : Bool := false
  physicsUpdatesEnabled : Bool := false
  deriving Inhabited

/-- `CSceneObjectLink`. The `CMwNod` base is not modelled. `mobilTreeId` is a `CMwId`. -/
structure SceneObjectLink where
  object : Option Nat := none
  mobil : Option Nat := none
  mobilTree : Option Nat := none
  mobilTreeId : Option UInt32 := none
  relativeLocation : Iso4 := zeroIso4
  scene : Option Nat := none
  active : Bool := false
  deriving Inhabited

/-! ### plug_solid.h -/

/-- `CPlugSolid`. `physical` is the parameters of its `CPlugPhysicalObject`; `physicalBoundsTree`
    is that object's `boundsTree_`. `nextGeneratedPlugId` is `mutable` in C++. -/
structure PlugSolid where
  physical : PhysicalParams := physicalParamsDefault
  physicalBoundsTree : Option Nat := none
  nextGeneratedPlugId : UInt32 := 1
  collisionTree : Option Nat := none
  model : Option Nat := none
  exclusionEllipsoidRadius : B32 := f0
  useModel : Bool := true
  deriving Inhabited

end Engine
end Forever
