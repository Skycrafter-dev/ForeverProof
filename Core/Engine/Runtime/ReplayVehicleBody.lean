/-
  Port of ForeverValidator `simulation/runtime/replay_vehicle_body.cpp`: `ReplayVehicleBody`
  (the vehicle's `CHmsDyna`, `CHmsItem`, `CHmsCorpus` and its solid).

  Heap model: the three members live in the object heap `HmsWorld`: the corpus
  `hms.corpuses[body.corpus]` owns the dyna (`CorpusRec.dyna`), the item is `hms.items[body.item]`,
  and the solid is `hms.solids[body.solid]` (physical parameters) with its collision tree in
  `hms.solidTrees[body.solid]`. `VehicleBody` (Types.lean) holds those ids. A function that C++
  changes `*this` for (only `InstallEmptyCollisionTree`, which records the new root tree) returns
  the new `VehicleBody`.

  Skipped, as stated by the task: the out-of-line `CHmsDyna` / `CHmsCorpus` definitions of this
  file (`CHmsCorpus::SetItem` is the only one used here and is written as `corpusSetItem`; the
  others exist in the dynamics lane) and the `RuntimeClone` functions (a snapshot is a value copy
  of the heap).
-/
import Core.Engine.Runtime.Types
import Core.Engine.Dynamics.Item
import Core.Engine.Dynamics.Corpus
import Core.Engine.Geometry.PlugSurface

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayDynaParameters` (engine/physics/dynamics/replay_dyna_parameters.h). -/
structure ReplayDynaParameters where
  mass : B32 := f0
  inverseBodyInertia : Mat3 := Mat3.zero
  linearDampingScale : B32 := f0
  angularDampingScale : B32 := f0
  maxStepDistance : B32 := f0
  forceScale : B32 := f0
  localCenterOfMass : Vec3 := Vec3.zero
  deriving DecidableEq, Repr, Inhabited

/-- `ReplayDynaFrameState` (simulation/runtime/replay_dyna_frame_state.h). -/
structure ReplayDynaFrameState where
  rotationQuaternion : Quat
  rotation : Mat3
  position : Vec3
  linearSpeed : Vec3
  linearCorrectionSpeed : Vec3
  angularSpeed : Vec3
  force : Vec3
  torque : Vec3
  inverseInertiaWorld : Mat3
  deriving DecidableEq, Repr, Inhabited

/-- `ReplayDynaFrameState::Location()`: `location.Set(rotation, position)`. -/
def ReplayDynaFrameState.location (f : ReplayDynaFrameState) : Iso4 :=
  Iso4.set f.rotation f.position

/-- `CPlugTree::CPlugTree()` as the collision code reads it: identity local iso, invalid box
    (`SetInvalidBox`), no surface, no children; `ApplyLoadedState(state)` supplies the flags. -/
def newPlugTree (collisionEnabled usesLocation : Bool) : TreeRec :=
  { collisionEnabled := collisionEnabled, usesLocation := usesLocation,
    box := plugInitialBounds, localIso := identityIso4, surface := none, children := #[] }

namespace ReplayVehicleBody

/-- `ReplayVehicleBody()`: allocates the dyna (inside its corpus), the item and the solid, then
    `item.SetSolid(MakeMwNod<CPlugSolid>())`. `vehicleMobil` is the scene mobil index that
    `VehicleBody` records for the car. The dyna starts at the member defaults (all zero,
    inactive, `LinearOnly`), the corpus is not yet linked to the item. -/
def create (vehicleMobil : Nat) : WM VehicleBody := do
  let w ← get
  let solid := w.solids.size
  let item := w.items.size
  let corpus := w.corpuses.size
  set { w with
    solids := w.solids.push physicalParamsDefault
    solidTrees := w.solidTrees.push none
    items := w.items.push CHmsItem.ctor
    corpuses := w.corpuses.push { dyna := some default } }
  CHmsItem.setSolid item (some solid)
  return { item := item, corpus := corpus, solid := solid, vehicleMobil := vehicleMobil,
           collisionTree := none }

/-- The vehicle's dyna (`dyna` member). -/
def dyna (b : VehicleBody) : WM HmsDyna := do
  return ((← getCorpus b.corpus).dyna).getD default

/-- Writes the vehicle's dyna. -/
def modifyDyna (b : VehicleBody) (f : HmsDyna → HmsDyna) : WM Unit :=
  CHmsCorpus.modifyDyna b.corpus f

/-- `CHmsCorpus::SetItem(newItem)` (replay_vehicle_body.cpp). -/
def corpusSetItem (c : Nat) (newItem : Option Nat) : WM Unit := do
  let cr ← getCorpus c
  if cr.item == newItem then return
  match cr.item with
  | some i => CHmsItem.removeCorpus i (some c)
  | none => pure ()
  modifyCorpus c fun x => { x with item := newItem }
  match newItem with
  | some i => CHmsItem.addCorpus i (some c)
  | none => pure ()

/-- `CaptureFrame(source)`. -/
def captureFrame (source : HmsStateDyna) : ReplayDynaFrameState :=
  { rotationQuaternion := source.rotationQuat, rotation := source.rotation,
    position := source.position, linearSpeed := source.linearSpeed,
    linearCorrectionSpeed := source.linearCorrectionSpeed, angularSpeed := source.angularSpeed,
    force := source.force, torque := source.torque,
    inverseInertiaWorld := source.inverseInertiaWorld }

/-- `InstallDynaParameters(parameters)`: `dyna.Parameters()` is overwritten member by member. -/
def installDynaParameters (b : VehicleBody) (parameters : ReplayDynaParameters) : WM Unit :=
  modifyDyna b fun d =>
    { d with dynaParams :=
      { d.dynaParams with
        mass := parameters.mass
        bodyInertiaLike := parameters.inverseBodyInertia
        linearDampingScale := parameters.linearDampingScale
        angularDampingScale := parameters.angularDampingScale
        maxStepDistance := parameters.maxStepDistance
        forceScale := parameters.forceScale
        localCenterOfMass := parameters.localCenterOfMass } }

/-- `InitializeAtSpawn(parameters, spawnLocation)`. -/
def initializeAtSpawn (b : VehicleBody) (parameters : ReplayDynaParameters) (spawnLocation : Iso4) :
    WM Unit := do
  modifyDyna b fun d => d.setDynamicType .fullAngularDynamics
  installDynaParameters b parameters
  modifyDyna b fun d => d.setLocation spawnLocation
  -- `dyna.SetAngularSpeedLimit(100.0f)`
  modifyDyna b fun d => { d with maxAngularSpeed := some (flit "100.0") }
  -- `dyna.SetDynamicActive(true)`
  modifyDyna b fun d => { d with isDynamicActive := true }

/-- `SetSpawnLocation(location)`: `dyna.SetLocation` when a location is given. -/
def setSpawnLocation (b : VehicleBody) (location : Option Iso4) : WM Unit :=
  match location with
  | none => pure ()
  | some l => modifyDyna b fun d => d.setLocation l

/-- `ConstructItem(properties)`: `item.SetProperties(properties)`. -/
def constructItem (b : VehicleBody) (properties : ItemProps) : WM Unit :=
  CHmsItem.setProperties b.item properties

/-- `BuildCorpus()`: `corpus.SetDynamics(&dyna)` (the dyna is owned by the corpus record) and
    `corpus.SetItem(&item)`. -/
def buildCorpus (b : VehicleBody) : WM Unit :=
  corpusSetItem b.corpus (some b.item)

/-- `CaptureDynaParameters()`. -/
def captureDynaParameters (b : VehicleBody) : WM ReplayDynaParameters := do
  let source := (← dyna b).dynaParams
  return { mass := source.mass, inverseBodyInertia := source.bodyInertiaLike,
           linearDampingScale := source.linearDampingScale,
           angularDampingScale := source.angularDampingScale,
           maxStepDistance := source.maxStepDistance, forceScale := source.forceScale,
           localCenterOfMass := source.localCenterOfMass }

/-- `CaptureCurrentFrame()`. -/
def captureCurrentFrame (b : VehicleBody) : WM ReplayDynaFrameState := do
  return captureFrame (← dyna b).currentState

/-- `CaptureWriteState()`. -/
def captureWriteState (b : VehicleBody) : WM ReplayDynaFrameState := do
  return captureFrame (← dyna b).writeState

/-- `InstallPhysicalParameters(parameters)`: the solid's `CPlugPhysicalObject` parameters. -/
def installPhysicalParameters (b : VehicleBody) (parameters : ReplayDynaParameters) : WM Unit :=
  modify fun w => { w with solids := w.solids.modify b.solid fun p =>
    { p with
      mass := parameters.mass
      impulseInertia := parameters.inverseBodyInertia
      linearFluidFriction := parameters.linearDampingScale
      physicalResponseCoefA := parameters.angularDampingScale
      physicalResponseCoefB := parameters.maxStepDistance
      vehicleContactFeedbackScale := parameters.forceScale
      localCenterOfMass := parameters.localCenterOfMass } }

/-- `InstallEmptyCollisionTree()`: a root tree with `visible = false`, `collisionEnabled = true`,
    `rooted = false`, set as the solid's collision tree (`Solid().SetTree(root, 0)`). The tree is
    pushed on `hms.trees`; its id is recorded in the returned body. -/
def installEmptyCollisionTree (b : VehicleBody) : WM VehicleBody := do
  let w ← get
  let t := w.trees.size
  set { w with trees := w.trees.push (newPlugTree true false),
               solidTrees := w.solidTrees.set! b.solid (some t) }
  return { b with collisionTree := some t }

end ReplayVehicleBody

end Runtime
end Engine
end Forever
