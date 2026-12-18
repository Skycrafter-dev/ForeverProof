/-
  Port of ForeverValidator `engine/scene/scene_mobil.cpp` (`CSceneMobil`, `CSceneObjectLink`, and
  the static `CSceneMobilCallbackBinding` of the mobil) over the scene heap of PlugSolid.lean.

  Conventions (see PlugSolid.lean): a mobil `m` is the object index `m`; `none` is nullptr; the
  binding's callback objects are `bindingId m t`. Callback bodies are events in the dynamics
  layer, so the binding's `Callbacks` forwarders reduce to their ids and `InvalidateOwner` has no
  observable effect here.

  Bool results of the C++ `int` predicates are `Bool`. Methods that throw `std::logic_error`
  return `false` and leave the heap unchanged (the C++ throws before it mutates).

  Empty virtual bodies (`AbsorbContact`, `HmsComputeForces`, `HmsAfterContacts`, `VehicleReset`,
  `VehicleBlockSpeedSet`, `VehicleBlockSpeed2Set`) are kept as no-ops with the same signature.
-/
import Core.Engine.Vehicle.PlugSolid

namespace Forever
namespace Engine

/-- The callback id of the binding of mobil `m` for dynamic type `t`
    (0 ComputeForces, 1 AfterContacts, 2 AbsorbContact). -/
def bindingId (m t : Nat) : Nat := 3 * m + t

/-- `item->SceneMobilOwner()`. -/
def itemOwner (item : Nat) : SM (Option Nat) := liftHms (CHmsItem.sceneMobilOwner item)

/-- `item->SetSceneMobilOwner(owner)`. -/
def setItemOwner (item : Nat) (owner : Option Nat) : SM Unit :=
  liftHms (CHmsItem.setSceneMobilOwner item owner)

/-- `CSceneMobilCallbackBinding::Install`: the three callbacks are set to the binding when the
    corresponding flag holds, and to nullptr otherwise. -/
def callbackInstall (m item : Nat) (physicsUpdatesEnabled absorbContactEnabled : Bool) : WM Unit := do
  CHmsItem.callbackSet item 0 (if physicsUpdatesEnabled then some (bindingId m 0) else none)
  CHmsItem.callbackSet item 1 (if physicsUpdatesEnabled then some (bindingId m 1) else none)
  CHmsItem.callbackSet item 2 (if absorbContactEnabled then some (bindingId m 2) else none)

/-- `CSceneMobilCallbackBinding::Matches`. -/
def callbackMatches (m item : Nat) (physicsUpdatesEnabled absorbContactEnabled : Bool) : WM Bool := do
  let c0 ← CHmsItem.callbackGet item 0
  let c1 ← CHmsItem.callbackGet item 1
  let c2 ← CHmsItem.callbackGet item 2
  return c0 == (if physicsUpdatesEnabled then some (bindingId m 0) else none) &&
    c1 == (if physicsUpdatesEnabled then some (bindingId m 1) else none) &&
    c2 == (if absorbContactEnabled then some (bindingId m 2) else none)

/-- `CSceneMobilCallbackBinding::Uninstall`: clears only the callbacks that are this binding. -/
def callbackUninstall (m item : Nat) : WM Unit := do
  for t in [0, 1, 2] do
    if (← CHmsItem.callbackGet item t) == some (bindingId m t) then
      CHmsItem.callbackSet item t none

namespace CSceneMobil

/-- `CSceneMobil()`: a new object with its physics item (owned by the mobil) and the callbacks. -/
def create : SM Nat := do
  let m ← allocObject true
  let item ← newItem
  modifyMobil m fun x => { x with hmsItem := some item }
  setItemOwner item (some m)
  let mb ← mobilAt m
  liftHms (callbackInstall m item mb.physicsUpdatesEnabled mb.absorbContactEnabled)
  return m

/-- `HmsItem()`: the attached physics item, else the mobil's own item. -/
def hmsItemOf (m : Nat) : SM (Option Nat) := do
  let mb ← mobilAt m
  return mb.attachedPhysicsItem <|> mb.hmsItem

/-- `OwningBlock()` / `SetOwningBlock(block)`. -/
def owningBlock (m : Nat) : SM (Option Nat) := do return (← mobilAt m).owningBlock
def setOwningBlock (m : Nat) (block : Option Nat) : SM Unit :=
  modifyMobil m fun x => { x with owningBlock := block }

/-- `IsZombie()`: the item's `zombie` property (false without an item). -/
def isZombie (m : Nat) : SM Bool := do
  match ← hmsItemOf m with
  | none => return false
  | some i => return (← liftHms (CHmsItem.getProperties i)).zombie

/-- `ExistingSolid()`. -/
def existingSolid (m : Nat) : SM (Option Nat) := do
  match ← hmsItemOf m with
  | none => return none
  | some i => liftHms (CHmsItem.solid i)

/-- `DoesMotionChangeLocations()`. -/
def doesMotionChangeLocations (m : Nat) : SM Bool := do return (← mobilAt m).replayMotionChangesLocations

def setReplayMotionChangesLocations (m : Nat) (changesLocations : Bool) : SM Unit :=
  modifyMobil m fun x => { x with replayMotionChangesLocations := changesLocations }

def setReplayCollisionUsesInitialTransform (m : Nat) (usesInitialTransform : Bool) : SM Unit :=
  modifyMobil m fun x => { x with replayCollisionUsesInitialTransform := usesInitialTransform }

def replayCollisionUsesInitialTransform (m : Nat) : SM Bool := do
  return (← mobilAt m).replayCollisionUsesInitialTransform

/-- `SetSolid(solid)`: a null solid is replaced by a new solid whose tree is hidden. -/
def setSolid (x : SceneExt) (m : Nat) (solid : Option Nat) : SM Unit := do
  let resolved ← match solid with
    | some s => pure s
    | none => do
      let s ← CPlugSolid.create
      let t ← x.treeCreate
      x.treeSetIsVisible t false
      CPlugSolid.setOwnedTree x s (some t) 1
      pure s
  if let some i := (← hmsItemOf m) then
    liftHms (CHmsItem.setSolid i (some resolved))

/-- The existing solid of the mobil, or a new one set on its item (`createdSolid`). -/
def existingOrNewSolid (m : Nat) : SM Nat := do
  if let some s := (← existingSolid m) then return s
  let s ← CPlugSolid.create
  if let some i := (← hmsItemOf m) then
    liftHms (CHmsItem.setSolid i (some s))
  return s

/-- `AddTree(tree)`: a null tree is ignored. -/
def addTree (x : SceneExt) (m : Nat) (tree : Option Nat) : SM Unit := do
  let some t := tree | return
  let s ← existingOrNewSolid m
  CPlugSolid.addTree x s t

/-- `FindOrAddNewTreeWithId(id)`: the collision tree's tree with that id, else a new tree. -/
def findOrAddNewTreeWithId (x : SceneExt) (m : Nat) (id : PlugId) : SM Nat := do
  if let some s := (← existingSolid m) then
    if let some root := (← CPlugSolid.collisionTree s) then
      if let some found := (← x.treeGetPlugFromId root id) then
        return found
  let t ← x.treeCreate
  x.treeSetPlugId t id
  addTree x m (some t)
  return t

/-- `SetVisual(visual, shader, material)`: replaces the collision tree by a visual tree. -/
def setVisual (x : SceneExt) (m : Nat) (visual shader material : Option Nat) : SM (Option Nat) := do
  let s ← existingOrNewSolid m
  let t ← x.treeCreate
  x.treeSetVisual t visual shader material
  x.treeUpdateBoundingBox t 1
  CPlugSolid.setOwnedTree x s (some t) 1
  CPlugSolid.collisionTree s

/-- `AddVisual(visual, shader, material)`: a visual tree added to the mobil. -/
def addVisual (x : SceneExt) (m : Nat) (visual shader material : Option Nat) : SM Nat := do
  let t ← x.treeCreate
  x.treeSetVisual t visual shader material
  addTree x m (some t)
  return t

/-- `SetTree(tree)`. -/
def setTree (x : SceneExt) (m : Nat) (tree : Option Nat) : SM Unit := do
  let s ← existingOrNewSolid m
  CPlugSolid.setTree x s tree 1

/-- `GetTree()`: the collision tree of the item's solid. -/
def getTree (m : Nat) : SM (Option Nat) := do
  match ← hmsItemOf m with
  | none => return none
  | some i =>
    match ← liftHms (CHmsItem.solid i) with
    | none => return none
    | some s => CPlugSolid.collisionTree s

/-- `Show()`, `Hide()`, `SetIsVisible(v)`, `GetIsVisible()`. -/
def showMobil (x : SceneExt) (m : Nat) : SM Unit := do
  if let some t := (← getTree m) then x.treeSetIsVisible t true

def hideMobil (x : SceneExt) (m : Nat) : SM Unit := do
  if let some t := (← getTree m) then x.treeSetIsVisible t false

def setIsVisible (x : SceneExt) (m : Nat) (isVisible : Bool) : SM Unit :=
  if isVisible then showMobil x m else hideMobil x m

def getIsVisible (x : SceneExt) (m : Nat) : SM Bool := do
  match ← getTree m with
  | some t => x.treeIsVisible t
  | none => return false

/-- `RefreshPhysicsCallbacks(item)`. -/
def refreshPhysicsCallbacks (m item : Nat) : SM Unit := do
  let mb ← mobilAt m
  liftHms (callbackInstall m item mb.physicsUpdatesEnabled mb.absorbContactEnabled)

/-- `ClearPhysicsCallbacks(item)`. -/
def clearPhysicsCallbacks (m item : Nat) : SM Unit :=
  liftHms (callbackUninstall m item)

/-- `DetachPhysicsItem()`: the attached item is released and the mobil's own item is taken back. -/
def detachPhysicsItem (m : Nat) : SM Unit := do
  let some a := (← mobilAt m).attachedPhysicsItem | return
  clearPhysicsCallbacks m a
  if (← itemOwner a) == some m then setItemOwner a none
  modifyMobil m fun x => { x with attachedPhysicsItem := none }
  if let some h := (← mobilAt m).hmsItem then
    setItemOwner h (some m)
    refreshPhysicsCallbacks m h

/-- `AttachPhysicsItem(item)`. Returns false when the item belongs to another mobil (throws). -/
def attachPhysicsItem (m item : Nat) : SM Bool := do
  if (← mobilAt m).attachedPhysicsItem == some item then return true
  let owner ← itemOwner item
  if owner.isSome && owner != some m then return false
  detachPhysicsItem m
  if let some h := (← mobilAt m).hmsItem then setItemOwner h none
  modifyMobil m fun x => { x with attachedPhysicsItem := some item }
  setItemOwner item (some m)
  refreshPhysicsCallbacks m item
  return true

/-- `AttachTriggerPhysicsItem(item)`. Returns false when the item has another owner (throws). -/
def attachTriggerPhysicsItem (m item : Nat) : SM Bool := do
  if (← mobilAt m).triggerPhysicsItems.contains item then return true
  let owner ← itemOwner item
  if owner.isSome && owner != some m then return false
  modifyMobil m fun x => { x with triggerPhysicsItems := x.triggerPhysicsItems.push item }
  setItemOwner item (some m)
  refreshPhysicsCallbacks m item
  return true

/-- `DetachTriggerPhysicsItem(item)`. -/
def detachTriggerPhysicsItem (m item : Nat) : SM Unit := do
  match (← mobilAt m).triggerPhysicsItems.findIdx? (· == item) with
  | none => return
  | some k =>
    clearPhysicsCallbacks m item
    modifyMobil m fun x => { x with triggerPhysicsItems := eraseAt x.triggerPhysicsItems k }
    if (← itemOwner item) == some m then setItemOwner item none

/-- `OnPhysicsItemDestroyed(item)`. -/
def onPhysicsItemDestroyed (m item : Nat) : SM Unit := do
  if (← mobilAt m).attachedPhysicsItem == some item then
    modifyMobil m fun x => { x with attachedPhysicsItem := none }
    if let some h := (← mobilAt m).hmsItem then
      setItemOwner h (some m)
      refreshPhysicsCallbacks m h
  if let some k := (← mobilAt m).triggerPhysicsItems.findIdx? (· == item) then
    modifyMobil m fun x => { x with triggerPhysicsItems := eraseAt x.triggerPhysicsItems k }

/-- `EnableAbsorbContactCallback(enabled)`. -/
def enableAbsorbContactCallback (m : Nat) (enabled : Bool) : SM Unit := do
  modifyMobil m fun x => { x with absorbContactEnabled := enabled }
  if let some i := (← hmsItemOf m) then refreshPhysicsCallbacks m i
  for t in (← mobilAt m).triggerPhysicsItems do
    refreshPhysicsCallbacks m t

/-- `EnablePhysicsUpdates(enabled)`. -/
def enablePhysicsUpdates (m : Nat) (enabled : Bool) : SM Unit := do
  modifyMobil m fun x => { x with physicsUpdatesEnabled := enabled }
  if let some i := (← hmsItemOf m) then refreshPhysicsCallbacks m i
  for t in (← mobilAt m).triggerPhysicsItems do
    refreshPhysicsCallbacks m t

/-- `EnsurePhysicsCallbacks(absorbContact, physicsUpdates)`: refreshes only the items whose
    binding does not match the flags. -/
def ensurePhysicsCallbacks (m : Nat) (absorbContactEnabled physicsUpdatesEnabled : Bool) : SM Unit := do
  modifyMobil m fun x => { x with absorbContactEnabled := absorbContactEnabled,
                                  physicsUpdatesEnabled := physicsUpdatesEnabled }
  if let some i := (← hmsItemOf m) then
    if !(← liftHms (callbackMatches m i physicsUpdatesEnabled absorbContactEnabled)) then
      refreshPhysicsCallbacks m i
  for t in (← mobilAt m).triggerPhysicsItems do
    if !(← liftHms (callbackMatches m t physicsUpdatesEnabled absorbContactEnabled)) then
      refreshPhysicsCallbacks m t

def isAbsorbContactEnabled (m : Nat) : SM Bool := do return (← mobilAt m).absorbContactEnabled
def arePhysicsUpdatesEnabled (m : Nat) : SM Bool := do return (← mobilAt m).physicsUpdatesEnabled

/-- Empty virtual bodies of `CSceneMobil`. -/
def absorbContact (_m : Nat) (_contact : Nat) : SM Unit := pure ()
def hmsComputeForces (_m : Nat) (_dt : B32) : SM Unit := pure ()
def hmsAfterContacts (_m : Nat) : SM Unit := pure ()
def vehicleReset (_m : Nat) : SM Unit := pure ()
def vehicleBlockSpeedSet (_m : Nat) (_isBlocked : Bool) : SM Unit := pure ()
def vehicleBlockSpeed2Set (_m : Nat) (_isBlocked : Bool) : SM Unit := pure ()

/-- `SetModel(newModel)`. -/
def setModel (m : Nat) (newModel : Option Nat) : SM Unit :=
  modifyMobil m fun x => { x with model := newModel }

/-- `GetModel()`. -/
def getModel (m : Nat) : SM (Option Nat) := do return (← mobilAt m).model

/-- `SetMessageHandler(handler)`. -/
def setMessageHandler (m : Nat) (handler : Option Nat) : SM Unit :=
  modifyMobil m fun x => { x with messageHandler := handler }

/-- `DisconnectFromModel()`. -/
def disconnectFromModel (m : Nat) : SM Unit := setModel m none

/-- `CSceneObjectLink` links of the mobil. -/
def links (m : Nat) : SM (Array Nat) := do return (← mobilAt m).links

/-- `LinkFind(link)`: the index of the link, or `none` (InvalidEngineIndex). -/
def linkFind (m : Nat) (link : Nat) : SM (Option Nat) := do
  return (← mobilAt m).links.findIdx? (· == link)

/-- `LinkFindFromObjectId(objectId)`. -/
def linkFindFromObjectId (m : Nat) (objectId : PlugId) : SM (Option Nat) := do
  let ls := (← mobilAt m).links
  for k in [0:ls.size] do
    if let some o := (← linkAt ls[k]!).object then
      if (← objectAt o).id == objectId then return some k
  return none

/-- `LinkAdd(link)`: appends and returns the index. -/
def linkAdd (m : Nat) (link : Nat) : SM Nat := do
  modifyMobil m fun x => { x with links := x.links.push link }
  return (← mobilAt m).links.size - 1

/-- `LinkRemove(index)`: the link leaves the scene; its object is removed from the scene when it
    was in one. Out-of-range indices are ignored. -/
def linkRemove (x : SceneExt) (m : Nat) (index : Nat) : SM Unit := do
  let mb ← mobilAt m
  if index ≥ mb.links.size then return
  let l := mb.links[index]!
  let lk ← linkAt l
  modifyLink l fun y => { y with scene := none }
  if let some t := lk.object then
    if (← objectAt t).scene.isSome then
      modifyLink l fun y => { y with object := none }
      x.objRemoveFromScene t
  modifyMobil m fun y => { y with links := eraseAt y.links index }

/-- `CSceneMobil::OnEnterScene()`: the base part, then every link enters with the new scene. -/
def onEnterScene (x : SceneExt) (m : Nat) : SM Unit := do
  x.objOnEnterScene m
  let scene := (← objectAt m).scene
  for l in (← mobilAt m).links do
    modifyLink l fun y => { y with scene := scene }

/-- `CSceneMobil::OnLeaveScene()`: every link leaves the scene, then the base part. -/
def onLeaveScene (x : SceneExt) (m : Nat) : SM Unit := do
  for l in (← mobilAt m).links do
    modifyLink l fun y => { y with scene := none }
  x.objOnLeaveScene m

/-- The `CSceneObject::OnEnterScene()` of an object: a mobil runs its own override. -/
def objectOnEnterScene (x : SceneExt) (o : Nat) : SM Unit := do
  if (← objectAt o).isMobil then onEnterScene x o
  else x.objOnEnterScene o

/-- `AddObject(newObject, link)`: `link` is the in/out pointer. Returns the link in use, or the
    unchanged `link` when the object is null or the mobil itself. -/
def addObject (x : SceneExt) (m : Nat) (newObject : Option Nat) (link : Option Nat) : SM (Option Nat) := do
  let some o := newObject | return link
  if o == m then return link
  let l ← match link with
    | some l => pure l
    | none => do
      let l ← newLink
      modifyLink l fun y => { y with active := true }
      pure l
  modifyLink l fun y => { y with object := some o, mobil := some m, mobilTree := none }
  let _ ← linkAdd m l
  modifyObject o fun y => { y with ownedBySceneMobilLink := true }
  if let some scene := (← objectAt m).scene then
    let oo ← objectAt o
    if oo.scene.isSome && oo.scene != some scene then
      x.objRemoveFromScene o
    if (← objectAt o).scene.isNone then
      modifyObject o fun y => { y with scene := some scene }
      objectOnEnterScene x o
    modifyLink l fun y => { y with scene := some scene }
  return some l

mutual

/-- `CreateModelInstance()`: a new mobil with the same model, id, properties, solid and links. -/
partial def createModelInstance (x : SceneExt) (m : Nat) : SM Nat := do
  let c ← create
  setModel c (some m)
  let src ← mobilAt m
  let srcId := (← objectAt m).id
  modifyObject c fun y => { y with id := srcId }
  modifyMobil c fun y => { y with
    staticSolidAsset := src.staticSolidAsset
    initialItemProperties := src.initialItemProperties
    replayMotionChangesLocations := src.replayMotionChangesLocations
    replayCollisionUsesInitialTransform := src.replayCollisionUsesInitialTransform }
  if src.hmsItem.isSome then
    let props ← liftHms (CHmsItem.getProperties (src.hmsItem.get!))
    if let some i := (← hmsItemOf c) then
      liftHms (CHmsItem.setProperties i props)
  if let some s := (← existingSolid m) then
    let ns ← CPlugSolid.createModelInstance x s
    setSolid x c (some ns)
  copyLinksFromMobil x c (some m)
  return c

/-- `CopyLinksFromMobil(source)`: the mobil children of the source's links are cloned and linked
    with the source's relative location, tree id and activity. -/
partial def copyLinksFromMobil (x : SceneExt) (m : Nat) (source : Option Nat) : SM Unit := do
  let some sm := source | return
  for sl in (← mobilAt sm).links do
    let sLink ← linkAt sl
    let some o := sLink.object | continue
    if !(← objectAt o).isMobil then continue
    let child ← createModelInstance x o
    if let some l := (← addObject x m (some child) none) then
      modifyLink l fun y => { y with
        relativeLocation := sLink.relativeLocation
        mobilTreeId := sLink.mobilTreeId
        active := sLink.active }

end

/-- `SetStaticSolidAsset(reference)` / `StaticSolidAsset()`. -/
def setStaticSolidAsset (m : Nat) (reference : Option Nat) : SM Unit :=
  modifyMobil m fun x => { x with staticSolidAsset := reference }

def staticSolidAsset (m : Nat) : SM (Option Nat) := do return (← mobilAt m).staticSolidAsset

/-- `SetInitialItemProperties(properties)`: also applied to the item when there is one. -/
def setInitialItemProperties (m : Nat) (properties : ItemProps) : SM Unit := do
  modifyMobil m fun x => { x with initialItemProperties := some properties }
  if let some i := (← hmsItemOf m) then
    liftHms (CHmsItem.setProperties i properties)

/-- `InitialItemProperties()`. -/
def initialItemProperties (m : Nat) : SM (Option ItemProps) := do
  return (← mobilAt m).initialItemProperties

/-- `~CSceneMobil()`: detaches the physics items, clears their callbacks and owners, stops the
    visibility motion, releases the links, and destroys the mobil's own item. -/
def dtor (x : SceneExt) (m : Nat) : SM Unit := do
  detachPhysicsItem m
  for item in (← mobilAt m).triggerPhysicsItems do
    clearPhysicsCallbacks m item
    if (← itemOwner item) == some m then setItemOwner item none
  modifyMobil m fun y => { y with triggerPhysicsItems := #[] }
  if let some h := (← mobilAt m).hmsItem then
    clearPhysicsCallbacks m h
    setItemOwner h none
  if let some mot := (← mobilAt m).visibilityMotion then
    x.motionStop mot
  for l in (← mobilAt m).links do
    modifyLink l fun y => { y with mobil := none, mobilTree := none }
  if let some h := (← mobilAt m).hmsItem then
    liftHms (CHmsItem.dtor h)
    modifyMobil m fun y => { y with hmsItem := none }

/-- `CaptureRuntimeClone()`. -/
def captureRuntimeClone (m : Nat) : SM SceneMobilRuntimeClone := do
  let mb ← mobilAt m
  return { absorbContactEnabled := mb.absorbContactEnabled,
           physicsUpdatesEnabled := mb.physicsUpdatesEnabled }

/-- `RestoreRuntimeClone(clone)`: through the enable functions, so the callbacks follow. -/
def restoreRuntimeClone (m : Nat) (clone : SceneMobilRuntimeClone) : SM Unit := do
  enableAbsorbContactCallback m clone.absorbContactEnabled
  enablePhysicsUpdates m clone.physicsUpdatesEnabled

end CSceneMobil

/-! ### CSceneObjectLink -/

namespace CSceneObjectLink

/-- `CSceneObjectLink()`: the relative location is set to the identity. -/
def create : SM Nat := newLink

/-- `~CSceneObjectLink()`. -/
def dtor (l : Nat) : SM Unit := do
  modifyLink l fun y => { y with scene := none }
  modifyLink l fun y => { y with mobil := none, mobilTree := none }
  modifyLink l fun y => { y with object := none }

def setObject (l : Nat) (o : Option Nat) : SM Unit :=
  modifyLink l fun y => { y with object := o }

/-- `SetMobil(mobil)`: resets the mobil tree as well. -/
def setMobil (l : Nat) (m : Option Nat) : SM Unit :=
  modifyLink l fun y => { y with mobilTree := none, mobil := m }

def setMobilTree (l : Nat) (t : Option Nat) : SM Unit :=
  modifyLink l fun y => { y with mobilTree := t }

def setMobilTreeId (l : Nat) (treeId : Option UInt32) : SM Unit :=
  modifyLink l fun y => { y with mobilTreeId := treeId }

def setIsActive (l : Nat) (isActive : Bool) : SM Unit :=
  modifyLink l fun y => { y with active := isActive }

def onEnterScene (l : Nat) (newScene : Option Nat) : SM Unit :=
  modifyLink l fun y => { y with scene := newScene }

def onLeaveScene (l : Nat) : SM Unit :=
  modifyLink l fun y => { y with scene := none }

def setRelativeLocation (l : Nat) (iso : Iso4) : SM Unit :=
  modifyLink l fun y => { y with relativeLocation := iso }

def object (l : Nat) : SM (Option Nat) := do return (← linkAt l).object
def mobil (l : Nat) : SM (Option Nat) := do return (← linkAt l).mobil
def mobilTree (l : Nat) : SM (Option Nat) := do return (← linkAt l).mobilTree
def treeId (l : Nat) : SM (Option UInt32) := do return (← linkAt l).mobilTreeId
def relativeLocation (l : Nat) : SM Iso4 := do return (← linkAt l).relativeLocation
def isActive (l : Nat) : SM Bool := do return (← linkAt l).active

end CSceneObjectLink

end Engine
end Forever
