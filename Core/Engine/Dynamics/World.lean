/-
  Object model for the physics dynamics layer (ForeverValidator
  `engine/physics/dynamics/`: hms_item, hms_corpus, hms_force_field,
  hms_corpus_registry, hms_poc, and the CHmsZoneDynamic methods defined in
  compute_corpus_forces.cpp).

  The C++ objects form a graph of raw pointers (item -> corpuses -> item,
  corpus -> zone, zone -> force fields, ...). The port models the heap
  explicitly: a `HmsWorld` holds every object in an array and a pointer is an
  index (`Nat`), `none` is the null pointer. Object methods become functions
  in the state monad `WM`, so a C++ statement `this->x = y` is a `modify` and a
  later read sees the earlier write, exactly as in the C++.

  External code (anything outside physics/dynamics) is not ported here. Its
  calls are modelled as logged events (`Ev`) plus the minimal state effect that
  the dynamics code reads back (zone back-pointers, force-field lists). The
  C++ differential generator implements the same minimal semantics, see
  `zoneAddCorpus` and friends below and harness/dyna2_vectors.cpp.

  Callbacks (`CHmsItem::CCallback` subclasses) are user code; they are modelled
  as event-only objects identified by their dynamic type (`GetType()`).
-/
import Core.Engine.Dynamics.DynaCore
import Core.Engine.Gm.GeometryHelpers
import Core.Engine.Geometry.PlugSurface
import Core.Engine.Geometry.StaticOctree

namespace Forever
namespace Engine

/-- `EHmsCorpusCat`. The numeric rank orders the categories (see `CHmsCorpusCategoryStore`). -/
inductive HmsCorpusCat
  | staticCat
  | staticVision
  | dynamic
  | dormant
  | background
  deriving DecidableEq, Repr, Inhabited

namespace HmsCorpusCat
def rank : HmsCorpusCat → Nat
  | staticCat => 0
  | staticVision => 1
  | dynamic => 2
  | dormant => 3
  | background => 4
def ofRank : Nat → HmsCorpusCat
  | 0 => staticCat
  | 1 => staticVision
  | 2 => dynamic
  | 3 => dormant
  | _ => background
end HmsCorpusCat

/-- `CPlugPhysicalParameters`: the solid parameters that `RefreshFromSolid` reads. -/
structure PhysicalParams where
  mass : B32
  impulseInertia : Mat3
  linearFluidFriction : B32
  physicalResponseCoefA : B32
  physicalResponseCoefB : B32
  vehicleContactFeedbackScale : B32
  localCenterOfMass : Vec3
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsItem::Properties`. Enum fields are stored as their u32 values. -/
structure ItemProps where
  contactInterest : UInt32 := 0
  collisionGroup : UInt32 := 0
  dynamicType : UInt32 := 0
  active : Bool := true
  collisionStatic : Bool := false
  kinematicOnly : Bool := false
  forcePointDynamicCollisionResponse : Bool := false
  visionStatic : Bool := false
  background : Bool := false
  zombie : Bool := false
  occluderForLightMap : Bool := false
  shadowTexCastedEnabled : Bool := true
  shadowFakeEnabled : Bool := true
  lightLensFlareEnabled : Bool := true
  lightEmitter : Bool := false
  shadowTexCastedCount : UInt8 := 0
  shadowCasterGroupMask : UInt32 := 0
  shadowReceiverGroupMask : UInt32 := 0xfff
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsItem`. Pointers: `solid` indexes `HmsWorld.solids`; `corpuses` are
    corpus ids in vector order; callbacks index `HmsWorld.callbacks`.
    `hasPortals` stands for `!portals.empty()` (no ported code changes portals). -/
structure ItemRec where
  props : ItemProps := {}
  solid : Option Nat := none
  hasPortals : Bool := false
  corpuses : Array Nat := #[]
  sceneMobilOwner : Option Nat := none
  computeForces : Option Nat := none
  afterContacts : Option Nat := none
  absorbContact : Option Nat := none
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsCorpus`. `dyna` is owned by the corpus (`CHmsDyna*` in C++, one per corpus).
    `zone` is `zone_`, `item` is the owning item. -/
structure CorpusRec where
  localIso : Iso4 := ⟨Mat3.zero, Vec3.zero⟩
  item : Option Nat := none
  dyna : Option HmsDyna := none
  zone : Option Nat := none
  /-- `queriedLocation`: the scratch pose that `GetLocation()` fills when a body exists. -/
  queriedLocation : Iso4 := ⟨Mat3.zero, Vec3.zero⟩
  /-- `collisionManagerZone`: index into `HmsWorld.collZones`, none when unregistered. -/
  collisionZone : Option Nat := none
  /-- `collisionManagerGroup`: group index (0..4) inside `collisionZone`. -/
  collisionGroup : Option Nat := none
  /-- `collisionManagerId` (`CHmsCorpusId`, 0 = unassigned). -/
  collisionId : UInt32 := 0
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsZoneDynamic`, restricted to the members the dynamics code reads:
    `forceFields_` (in order) and the damping coefficients. -/
structure ZoneRec where
  fields : Array Nat := #[]
  linearDampingCoef : B32 := f1
  angularDampingCoef : B32 := f1
  /-- `collisionManagerZone_` (index into `HmsWorld.collZones`). -/
  collision : Option Nat := none
  /-- `collisionBuffer_` (index into `HmsWorld.buffers`). -/
  collisionBuffer : Nat := 0
  /-- `dynamicCorpuses_` and `zombieCorpuses_`, in vector order. -/
  dynamicCorpuses : Array Nat := #[]
  zombieCorpuses : Array Nat := #[]
  /-- `waterPlaneEqs_`. -/
  waterPlanes : Array Vec4 := #[]
  /-- `corpusesByCategory_.categories_` (the `CategoryStore` of Registry.lean, wrapped there). -/
  categories : Array (Array Nat) := #[#[], #[], #[], #[], #[]]
  /-- `buildCorpuses_` and `lightEmitterCorpuses_`, in vector order. -/
  buildCorpuses : Array Nat := #[]
  lightEmitterCorpuses : Array Nat := #[]
  deriving DecidableEq, Repr, Inhabited

/-- `GmBoxAligned` (center and half extents). -/
structure HmsBox where
  center : Vec3
  halfExtents : Vec3
  deriving DecidableEq, Repr, Inhabited

/-- The concrete class of a force field. `base` is `CHmsForceField` itself. -/
inductive FieldKind
  | base
  | uniform (hasValue : Bool) (value : Vec3)
  | ball (center : Vec3) (radius strength : B32) (bounds : HmsBox)
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsForceField`: `zone` is `zone_`. -/
structure FieldRec where
  zone : Option Nat := none
  kind : FieldKind := .base
  deriving DecidableEq, Repr, Inhabited

/-- `SHmsPhysicalCollision` (collision/hms_collision.h): a `GmCollision` plus its two actors.
    `a`/`b` are corpus ids, `treeA`/`treeB` tree ids, `groupPair` an index into the default
    collision group pair table (`CHmsItem::DefaultCollisionGroupPairs`). -/
structure PhysCollision extends Collision where
  a : Option Nat := none
  treeA : Option Nat := none
  b : Option Nat := none
  treeB : Option Nat := none
  groupPair : Option Nat := none
  deriving DecidableEq, Repr, Inhabited

/-- `CPlugTree` as the collision code reads it. Trees form an arena: a tree pointer is its
    index in `HmsWorld.trees`. `surface` is `Surface()`, `children` the `GetChild(i)` list. -/
structure TreeRec where
  collisionEnabled : Bool := false
  usesLocation : Bool := false
  box : BoxAligned := {}
  localIso : Iso4 := ⟨Mat3.zero, Vec3.zero⟩
  surface : Option PlugSurface := none
  children : Array Nat := #[]
  deriving Inhabited

/-- `SColOctreeCell::StaticSurface`. `tree` is the tree whose `Surface()` is the record's
    surface; `corpus` is the owning corpus. -/
structure StaticSurfRec where
  location : Iso4 := ⟨Mat3.zero, Vec3.zero⟩
  tree : Nat := 0
  corpus : Nat := 0
  deriving Inhabited

/-- `CHmsCollisionManager::SGroup::MovingCorpusState`. -/
structure MovingState where
  corpus : Nat
  linearSpeedSquared : B32 := f0
  deriving Inhabited

/-- One `CollisionPairSchedule::Pair`. -/
structure PairEntry where
  source : Nat
  target : Nat
  enabled : Bool
  deriving Inhabited

/-- `CHmsCollisionManager::SGroup::SAgainstGroup`. `targetGroup` indexes `CollZoneRec.groups`. -/
structure AgainstRec where
  targetGroup : Option Nat := none
  pairIdx : Option Nat := none
  schedule : Array PairEntry := #[]
  deriving Inhabited

/-- `CHmsCollisionManager::SGroup`. -/
structure GroupRec where
  allCorpuses : Array Nat := #[]
  movingCorpuses : Array MovingState := #[]
  againstGroups : Array AgainstRec := #[]
  staticTrees : Array (StaticOctree.StaticCell StaticSurfRec) := #[]
  groupIndex : Nat := 0
  disabled : Bool := false
  deriving Inhabited

/-- `SHmsSphereBufferContact` (a collision buffer with its merge flag). `tree` is the owning
    tree; `buffer` is its `HmsWorld.buffers` index. -/
structure SphereContactRec where
  tree : Nat
  buffer : Nat
  queued : Bool := false
  deriving Inhabited

/-- `GmVec2` (two binary32 components). -/
structure Vec2 where
  x : B32
  y : B32
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneVehicleWaterZone` (its `GmMap2<unsigned char>` is `waterMap`). -/
structure WaterZoneRec where
  enabled : Bool := false
  cellSize : Vec2 := ⟨f0, f0⟩
  origin : Vec2 := ⟨f0, f0⟩
  dimensionX : Nat := 0
  dimensionY : Nat := 0
  outside : UInt8 := 0
  cells : Array UInt8 := #[]
  surfaceHeight : B32 := flit "-1000000.0"
  secondaryCullHeight : B32 := flit "1000000.0"
  deriving Inhabited

/-- `CHmsCollisionManager::SZone`. Pointers are indices: `groups` (index 0..4), corpus and
    tree ids, buffer ids, and `pairIdx` into the default group pair table. -/
structure CollZoneRec where
  groups : Array GroupRec := #[]
  activeGroupPair : Option Nat := none
  activeCorpusA : Option Nat := none
  activeCorpusB : Option Nat := none
  activeBuffer : Option Nat := none
  activeStaticTarget : Option Nat := none
  zoneId : Nat := 0
  registeredCorpuses : Array Nat := #[]
  nextCorpusRegistrationOrder : Nat := 0
  /-- `ownedSphereContacts`: each entry owns one contact; its position is the contact id. -/
  ownedSphereContacts : Array SphereContactRec := #[]
  /-- `sphereBufferContacts`: queued contact ids. -/
  sphereBufferContacts : Array Nat := #[]
  boundDynamicZones : Array Nat := #[]
  water : WaterZoneRec := {}
  deriving Inhabited

/-- `CHmsPhysicalContact`. Pointers are corpus / tree ids. -/
structure PhysContact where
  owner : Option Nat := none
  contactTree : Option Nat := none
  ownMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  localImpulseNormal : Vec3 := Vec3.zero
  localContactPoint : Vec3 := Vec3.zero
  localRelativeSpeed : Vec3 := Vec3.zero
  replacement : Vec3 := Vec3.zero
  accepted : Bool := false
  peer : Option Nat := none
  peerCollisionTree : Option Nat := none
  peerMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  deriving DecidableEq, Repr, Inhabited

/-- Events of the external code the dynamics layer calls. -/
inductive Ev
  | zoneAddCorpus (zone corpus : Nat)
  | zoneRemoveCorpus (zone corpus : Nat)
  | zoneChangeCat (zone corpus : Nat) (cat : Nat)
  | zoneLightEmitter (zone corpus : Nat) (enabled : UInt32)
  | zoneAddField (zone field : Nat)
  | zoneRemoveField (zone field : Nat)
  | zoneWater (zone : Nat) (plane : Vec4)
  | ownerDestroyed (owner item : Nat)
  | detach (corpus : Nat)
  | callCompute (cb item : Nat) (dt : B32)
  | callAfter (cb item : Nat)
  | callAbsorb (cb item contact : Nat)
  deriving DecidableEq, Repr, Inhabited

/-! ### Observations for the uberbug model

Lean-only records, never read by the engine: the uberbug model (`Uberbug`) is defined on
them. They are written at the points where the C++ runs the corresponding code; adding them
changes no C++-visible value (the differential tests compare every engine member). -/

/-- `CSceneVehicleCar::EnterCircularBurnout` ran: the donut starts (when `started`). -/
structure DonutEntryObs where
  /-- the burnout phase is `CircularDrift` afterwards (the contact normal and angle checks passed) -/
  started : Bool
  /-- the `linearSpeed` argument, car frame (`.z` is the nose speed) -/
  linearSpeed : Vec3
  visualSteerYaw : B32
  /-- the burnout contact normal kept by the entry (world frame) -/
  contactNormal : Vec3
  /-- `burnoutCenter` (world) -/
  center : Vec3
  targetRadius : B32
  baseRadius : B32
  deriving Inhabited, Repr

/-- The radius correction of `CSceneVehicleCar::ApplyCircularBurnoutForces` ran (the pull). -/
structure CorrectionObs where
  /-- `burnoutCenter` (world) -/
  center : Vec3
  radius : B32
  targetRadius : B32
  baseRadius : B32
  radialSpeed : B32
  tangentSpeed : B32
  exponent : B32
  magnitude : B32
  /-- `radialDir * magnitude` (car frame), the force passed to `AddVehicleCentralForce` -/
  force : Vec3
  /-- the `linearSpeed` argument (car frame) -/
  linearSpeed : Vec3
  deriving Inhabited, Repr

/-- One observation, in execution order. -/
inductive UberObs
  /-- a collision substep of `corpus` starts (`PhysicsStep2`, before its forces): duration and the
      dyna's current position and linear speed (world). -/
  | substepBegin (corpus : Nat) (dt : B32) (position linearSpeed : Vec3)
  /-- the substep ends (after `DoPostCollisionDynamic`). -/
  | substepEnd (corpus : Nat) (position linearSpeed : Vec3)
  | donutEntry (e : DonutEntryObs)
  | correction (c : CorrectionObs)
  /-- a stage inside a substep: 1 after the forces (before integration), 2 after the
      pre-collision integration, 3 after the collision response; the dyna's position, linear and
      angular speed, force and torque (world) at that point. -/
  | substepStage (corpus stage : Nat) (position linearSpeed angularSpeed force torque : Vec3)
  deriving Inhabited, Repr

/-- The whole object heap. `callbacks` holds the dynamic type of each callback object
    (0 ComputeForces, 1 AfterContacts, 2 AbsorbContact, 3 neither). -/
structure HmsWorld where
  items : Array ItemRec := #[]
  corpuses : Array CorpusRec := #[]
  zones : Array ZoneRec := #[]
  fields : Array FieldRec := #[]
  callbacks : Array Nat := #[]
  solids : Array PhysicalParams := #[]
  trace : Array Ev := #[]
  /-- Collision-tree arena (`CPlugTree` objects). -/
  trees : Array TreeRec := #[]
  /-- `CPlugSolid::CollisionTree()` per solid (index into `solids`). -/
  solidTrees : Array (Option Nat) := #[]
  /-- `CHmsCollisionManager::SZone` objects. -/
  collZones : Array CollZoneRec := #[]
  /-- `CHmsCollisionBuffer` objects (zone buffers and sphere contact buffers). -/
  buffers : Array (Array PhysCollision) := #[]
  /-- Snapshots recorded by a collision substep observer (test instrumentation, not an
      engine state): one entry per observer call, in call order. -/
  observations : Array (List Nat) := #[]
  /-- The uberbug-model observations of the current tick (see `UberObs`); not an engine state. -/
  uberLog : Array UberObs := #[]
  /-- Callback bodies (`CHmsItem::CCallback` user code), as a `CbHooks` boxed in a `Dynamic`
      (the record mentions `HmsWorld`, so it cannot be a field type). `none` = event-only callbacks. -/
  hooks : Option Dynamic := none
  /-- State of the callback bodies (the car, the race, ...), owned by the integration layer
      (`Runtime/Wiring.lean`) and boxed in a `Dynamic` for the same reason. -/
  ext : Option Dynamic := none
  deriving Inhabited

/-- State monad over the heap: every C++ object write is a `set`. -/
abbrev WM := StateM HmsWorld

/-- The bodies of the `CHmsItem::CCallback` objects: `compute cb item dt` is `ComputeForces`,
    `after cb item` is `AfterContacts`, `absorb cb item contact` is `AbsorbContact` (the contact
    is passed by reference in C++: the returned value is the contact after the call). -/
structure CbHooks where
  compute : Nat → Nat → B32 → WM Unit
  after : Nat → Nat → WM Unit
  absorb : Nat → Nat → PhysContact → WM PhysContact

deriving instance TypeName for CbHooks

/-- The installed callback bodies, if any. -/
def getHooks : WM (Option CbHooks) := do
  return (← get).hooks.bind (·.get? CbHooks)

def emit (e : Ev) : WM Unit := modify fun w => { w with trace := w.trace.push e }

def getItem (i : Nat) : WM ItemRec := do return (← get).items[i]!
def setItem (i : Nat) (x : ItemRec) : WM Unit :=
  modify fun w => { w with items := w.items.set! i x }
def modifyItem (i : Nat) (f : ItemRec → ItemRec) : WM Unit := do
  setItem i (f (← getItem i))

def getCorpus (c : Nat) : WM CorpusRec := do return (← get).corpuses[c]!
def setCorpus (c : Nat) (x : CorpusRec) : WM Unit :=
  modify fun w => { w with corpuses := w.corpuses.set! c x }
def modifyCorpus (c : Nat) (f : CorpusRec → CorpusRec) : WM Unit := do
  setCorpus c (f (← getCorpus c))

def getZone (z : Nat) : WM ZoneRec := do return (← get).zones[z]!
def setZone (z : Nat) (x : ZoneRec) : WM Unit :=
  modify fun w => { w with zones := w.zones.set! z x }

def getField (f : Nat) : WM FieldRec := do return (← get).fields[f]!
def setField (f : Nat) (x : FieldRec) : WM Unit :=
  modify fun w => { w with fields := w.fields.set! f x }
def modifyField (f : Nat) (g : FieldRec → FieldRec) : WM Unit := do
  setField f (g (← getField f))

/-! ### External zone effects (modelled; see the header) -/

namespace CHmsZone

/-- `CHmsZone::RemoveField` (registration code): drops the field by swapping
    the last element into its slot, and clears `zone_` if it pointed here. -/
def removeField (z f : Nat) : WM Unit := do
  emit (.zoneRemoveField z f)
  let zr ← getZone z
  let fields := match zr.fields.findIdx? (· == f) with
    | some idx => (zr.fields.set! idx zr.fields.back!).pop
    | none => zr.fields
  setZone z { zr with fields := fields }
  let fr ← getField f
  if fr.zone == some z then setField f { fr with zone := none }

/-- `CHmsZone::AddField` (registration code). -/
def addField (z f : Nat) : WM Unit := do
  emit (.zoneAddField z f)
  let fr ← getField f
  match fr.zone with
  | some o => if o != z then removeField o f
  | none => pure ()
  let zr ← getZone z
  if !zr.fields.contains f then setZone z { zr with fields := zr.fields.push f }
  modifyField f fun x => { x with zone := some z }

/-- `CHmsZone::RemoveCorpus` (registration code; only the back-pointer is modelled). -/
def removeCorpus (z c : Nat) : WM Unit := do
  emit (.zoneRemoveCorpus z c)
  let cr ← getCorpus c
  if cr.zone == some z then modifyCorpus c fun x => { x with zone := none }

/-- `CHmsZone::AddCorpus` (registration code; only the back-pointer is modelled). -/
def addCorpus (z c : Nat) : WM Unit := do
  emit (.zoneAddCorpus z c)
  let cr ← getCorpus c
  if cr.item.isNone then return
  if cr.zone == some z then return
  match cr.zone with
  | some o => removeCorpus o c
  | none => pure ()
  modifyCorpus c fun x => { x with zone := some z }

/-- `CHmsZone::ChangeCorpusCategory`: the category store is not modelled, only the call. -/
def changeCorpusCategory (z c : Nat) (cat : Nat) : WM Unit :=
  emit (.zoneChangeCat z c cat)

/-- `CHmsZone::CorpusChangeLightEmitter`: only the call is modelled. -/
def corpusChangeLightEmitter (z c : Nat) (enabled : UInt32) : WM Unit :=
  emit (.zoneLightEmitter z c enabled)

/-- `CHmsZone::AppendWaterPlaneEq`: only the call is modelled (the result is discarded by the caller). -/
def appendWaterPlaneEq (z : Nat) (plane : Vec4) : WM Unit :=
  emit (.zoneWater z plane)

end CHmsZone

/-- `CSceneMobil::OnPhysicsItemDestroyed`: only the call is modelled. -/
def sceneMobilOnPhysicsItemDestroyed (owner item : Nat) : WM Unit :=
  emit (.ownerDestroyed owner item)

/-! ### Callback dispatch (`CHmsItem::Run*Callback`). Callback bodies are event-only. -/

/-- `CHmsItem::RunComputeForcesCallback`. -/
def runComputeForcesCallback (i : Nat) (dt : B32) : WM Unit := do
  match (← getItem i).computeForces with
  | some cb =>
    emit (.callCompute cb i dt)
    match ← getHooks with
    | some h => h.compute cb i dt
    | none => pure ()
  | none => pure ()

/-- `CHmsItem::RunAfterContactsCallback`. -/
def runAfterContactsCallback (i : Nat) : WM Unit := do
  match (← getItem i).afterContacts with
  | some cb =>
    emit (.callAfter cb i)
    match ← getHooks with
    | some h => h.after cb i
    | none => pure ()
  | none => pure ()

end Engine
end Forever
