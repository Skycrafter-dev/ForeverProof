/-
  Port of ForeverValidator `engine/scene/plug_solid.cpp` (`CPlugSolid`), together with the scene
  heap that the scene-object ports share (SceneMobil.lean, SceneVehicle.lean).

  Heap model:
  * Every C++ object is an entry of an array of `SceneHeap`; a pointer is its index, `none` is
    nullptr. `CHmsItem` objects live in `SceneHeap.hms.items` (Dynamics/Item.lean); the
    `CSceneMobilCallbackBinding` of mobil `m` owns the callback objects `3*m + t` (t = 0 compute
    forces, 1 after contacts, 2 absorb contact) in `hms.callbacks`.
  * Lifetime is not modelled: `CMwNodRef` counts and `unique_ptr` deletion never free an entry,
    and `MwSetNod` is an assignment of the id.
  * `CMwId` is `PlugId` here, because the scene code compares and renames named tree ids
    (`CMwId` as `Option UInt32` cannot hold names).
  * `CPlugTree` methods (plug_tree.cpp), `CSceneObject` base methods (scene_object.cpp) and
    `CMotion::Stop` are outside this module: they are the fields of `SceneExt`, taken as
    parameters. Plain reads of the tree record (`MwGetId`, `GetIsRooted`, the child list,
    the dynamic-type flag) read `PlugTreeRec` directly.
-/
import Core.Engine.Vehicle.SceneTypes
import Core.Engine.Dynamics.Item

namespace Forever
namespace Engine

/-- `CMwId` as the scene code uses it: invalid, numbered, or named (`SetLocalName`). -/
inductive PlugId
  | invalid
  | number (n : UInt32)
  | name (s : String)
  deriving DecidableEq, Repr, Inhabited

namespace PlugId

def isInvalid : PlugId → Bool
  | .invalid => true
  | _ => false

def hasNumberName : PlugId → Bool
  | .number _ => true
  | _ => false

/-- `TryGetNumber(out)`: the number of a numbered id. -/
def tryGetNumber : PlugId → Option UInt32
  | .number n => some n
  | _ => none

/-- `GetName(out)`: the local name (empty for ids without a name). -/
def getName : PlugId → String
  | .name s => s
  | _ => ""

end PlugId

/-- `CPlugTree` as the scene code reads it. `derivedType` is `typeid(*tree) != typeid(CPlugTree)`.
    `solid` is the owning solid set by `InternalSetSolid`. -/
structure PlugTreeRec where
  id : PlugId := .invalid
  rooted : Bool := false
  visible : Bool := false
  derivedType : Bool := false
  children : Array Nat := #[]
  solid : Option Nat := none
  deriving DecidableEq, Repr, Inhabited

/-- `CSceneObject` as the scene code reads it (base of every object, outside these headers).
    `isMobil` is `dynamic_cast<CSceneMobil *>(object) != nullptr`; the mobil record of an object
    is at the same index in `SceneHeap.mobils`. -/
structure SceneObjRec where
  id : PlugId := .invalid
  scene : Option Nat := none
  ownedBySceneMobilLink : Bool := false
  isMobil : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- The scene heap. `objects`, `mobils` and `vehicles` are aligned: index `o` is the
    `CSceneObject`, `CSceneMobil` and `CSceneVehicle` parts of the same C++ object, and a
    non-mobil object has a default mobil record that is never read. -/
structure SceneHeap where
  hms : HmsWorld := {}
  solids : Array PlugSolid := #[]
  trees : Array PlugTreeRec := #[]
  objects : Array SceneObjRec := #[]
  mobils : Array SceneMobil := #[]
  vehicles : Array SceneVehicle := #[]
  links : Array SceneObjectLink := #[]
  deriving Inhabited

/-- The heap monad of the scene code. -/
abbrev SM := StateM SceneHeap

/-- Runs a `CHmsItem` action (Dynamics/Item.lean) on the item part of the heap. -/
def liftHms {α : Type} (m : WM α) : SM α := fun s =>
  let p : α × HmsWorld := Id.run (m.run s.hms)
  (p.1, { s with hms := p.2 })

/-- `binary32(unsigned)`: `FromUnsignedInteger` (exact conversion of an integer, then one
    rounding to binary32). -/
def fromU32 (n : UInt32) : B32 := Fp.ofInt fmt32 (n.toNat : Int)

/-- The elements of `a` except the one at `k` (`vector::erase`). -/
def eraseAt {α : Type} (a : Array α) (k : Nat) : Array α :=
  a.extract 0 k ++ a.extract (k + 1) a.size

/-- Callbacks outside this module: the `CPlugTree` methods (plug_tree.cpp), the `CSceneObject`
    base methods (scene_object.cpp) and `CMotion::Stop`. Each is a heap transformer. -/
structure SceneExt where
  /-- `make_unique<CPlugTree>()`: a new tree record. -/
  treeCreate : SM Nat
  /-- `CPlugTree::Generate(flags)`. -/
  treeGenerate : Nat → Nat → SM Unit
  /-- `CPlugTree::UpdateBoundingBox(flags)`. -/
  treeUpdateBoundingBox : Nat → Nat → SM Unit
  /-- `CPlugTree::GetRecursiveTreeCount(a, b)`. -/
  treeRecursiveCount : Nat → Nat → Nat → SM Nat
  /-- The trees visited by `GetAllTreeStart` / `GetAllTreeNext`, in order. -/
  treeAllTrees : Nat → SM (Array Nat)
  /-- `CPlugTree::InternalSetMwId(id)`. -/
  treeInternalSetMwId : Nat → PlugId → SM Unit
  /-- `CPlugTree::SetOwningSolidRecursive(solid)`. -/
  treeSetOwningSolidRecursive : Nat → Nat → SM Unit
  /-- `CPlugTree::InternalSetSolid(solid)`. -/
  treeInternalSetSolid : Nat → Option Nat → SM Unit
  /-- `CPlugTree::GetPlugFromId(id)`. -/
  treeGetPlugFromId : Nat → PlugId → SM (Option Nat)
  /-- `CPlugTree::SetPlugId(id)`. -/
  treeSetPlugId : Nat → PlugId → SM Unit
  /-- `CPlugTree::DisconnectFromModel(1, InvalidEngineIndex)`. -/
  treeDisconnectFromModel : Nat → SM Unit
  /-- `CPlugTree::InternalCreateSolidModelInstance()`: a new tree record. -/
  treeCreateSolidModelInstance : Nat → SM Nat
  /-- `CPlugTree::AddChild(child)`. -/
  treeAddChild : Nat → Nat → SM Unit
  /-- `CPlugTree::SetVisual(visual, shader, material, 1)`. -/
  treeSetVisual : Nat → Option Nat → Option Nat → Option Nat → SM Unit
  /-- `CPlugTree::SetIsVisible(flag)`. -/
  treeSetIsVisible : Nat → Bool → SM Unit
  /-- `CPlugTree::IsVisible()`. -/
  treeIsVisible : Nat → SM Bool
  /-- `CSceneObject::OnEnterScene()` (base part only). -/
  objOnEnterScene : Nat → SM Unit
  /-- `CSceneObject::OnLeaveScene()` (base part only). -/
  objOnLeaveScene : Nat → SM Unit
  /-- `CSceneObject::RemoveFromScene()`. -/
  objRemoveFromScene : Nat → SM Unit
  /-- `CMotion::Stop()` of a motion id. -/
  motionStop : Nat → SM Unit

/-! ### Heap accessors -/

def solidAt (s : Nat) : SM PlugSolid := do return (← get).solids[s]!

def setSolidAt (s : Nat) (x : PlugSolid) : SM Unit :=
  modify fun h => { h with solids := h.solids.set! s x }

def modifySolid (s : Nat) (f : PlugSolid → PlugSolid) : SM Unit :=
  modify fun h => { h with solids := h.solids.modify s f }

def treeAt (t : Nat) : SM PlugTreeRec := do return (← get).trees[t]!

def modifyTree (t : Nat) (f : PlugTreeRec → PlugTreeRec) : SM Unit :=
  modify fun h => { h with trees := h.trees.modify t f }

def objectAt (o : Nat) : SM SceneObjRec := do return (← get).objects[o]!

def modifyObject (o : Nat) (f : SceneObjRec → SceneObjRec) : SM Unit :=
  modify fun h => { h with objects := h.objects.modify o f }

def mobilAt (m : Nat) : SM SceneMobil := do return (← get).mobils[m]!

def modifyMobil (m : Nat) (f : SceneMobil → SceneMobil) : SM Unit :=
  modify fun h => { h with mobils := h.mobils.modify m f }

def vehicleAt (v : Nat) : SM SceneVehicle := do return (← get).vehicles[v]!

def modifyVehicle (v : Nat) (f : SceneVehicle → SceneVehicle) : SM Unit :=
  modify fun h => { h with vehicles := h.vehicles.modify v f }

def linkAt (l : Nat) : SM SceneObjectLink := do return (← get).links[l]!

def modifyLink (l : Nat) (f : SceneObjectLink → SceneObjectLink) : SM Unit :=
  modify fun h => { h with links := h.links.modify l f }

/-- `new CPlugSolid()`: the member initializers of the default record. -/
def newSolid : SM Nat := modifyGet fun h =>
  (h.solids.size, { h with solids := h.solids.push {} })

/-- `CHmsItem::CHmsItem()`: a new item in the dynamics heap. -/
def newItem : SM Nat := modifyGet fun h =>
  (h.hms.items.size, { h with hms := { h.hms with items := h.hms.items.push CHmsItem.ctor } })

/-- A new `CSceneObjectLink()`: the relative location is the identity. -/
def newLink : SM Nat := modifyGet fun h =>
  (h.links.size, { h with links := h.links.push { relativeLocation := identityIso4 } })

/-- Allocates the base, mobil and vehicle parts of one object (aligned indices) and the callback
    objects of its binding (`3 * index + t`). Returns the object index. -/
def allocObject (isMobil : Bool) : SM Nat := modifyGet fun h =>
  let o := h.objects.size
  (o, { h with
    objects := h.objects.push { isMobil := isMobil }
    mobils := h.mobils.push {}
    vehicles := h.vehicles.push {}
    hms := { h.hms with callbacks := h.hms.callbacks ++ #[0, 1, 2] } })

/-! ### scene_vehicle.cpp / plug_solid.cpp helpers -/

/-- `duplicateName` of `MakeTreeIdsUnique`: the base name, `_`, the suffix as a signed decimal
    (a suffix above 0x7fffffff reads as negative), padded with spaces to two characters. -/
def duplicateName (baseName : String) (suffix : UInt32) : String :=
  let signed : Int :=
    if suffix.toNat ≤ 0x7fffffff then (suffix.toNat : Int) else (suffix.toNat : Int) - 4294967296
  let digits := toString signed
  let pad := if digits.length < 2 then String.ofList (List.replicate (2 - digits.length) ' ') else ""
  baseName ++ "_" ++ pad ++ digits

/-! ### plug_solid.cpp -/

namespace CPlugSolid

/-- `GivePlugId(out)`: the next generated numbered id (the counter wraps as u32). -/
def givePlugId (s : Nat) : SM PlugId := do
  let sol ← solidAt s
  setSolidAt s { sol with nextGeneratedPlugId := sol.nextGeneratedPlugId + 1 }
  return .number sol.nextGeneratedPlugId

/-- `MakeTreeIdsUnique()`. Rooted trees are visited in order; invalid ids and numbered ids that
    are not below the counter or already used get a fresh number; a duplicate name gets the
    next `duplicateName` suffix that is free. `used` is `usedTreeIds` (key, last suffix). -/
def makeTreeIdsUnique (x : SceneExt) (s : Nat) : SM Unit := do
  let sol ← solidAt s
  let some root := sol.collisionTree | return
  let rootedCount ← x.treeRecursiveCount root 0 1
  if rootedCount ≤ 1 then
    if (← treeAt root).id.isInvalid then
      let id ← givePlugId s
      x.treeInternalSetMwId root id
    return
  let mut used : Array (PlugId × UInt32) := #[]
  for tree in (← x.treeAllTrees root) do
    let rec0 ← treeAt tree
    if !rec0.rooted then continue
    let mut id := rec0.id
    if id.isInvalid then
      id ← givePlugId s
      x.treeInternalSetMwId tree id
    else if id.hasNumberName then
      let number := (id.tryGetNumber).getD 0
      let next := (← solidAt s).nextGeneratedPlugId
      if number ≥ next || used.any (fun e => e.1 == id) then
        id ← givePlugId s
        x.treeInternalSetMwId tree id
    else
      match used.findIdx? (fun e => e.1 == id) with
      | some k =>
        let baseName := id.getName
        let mut suffix := (used[k]!).2
        repeat
          suffix := suffix + 1
          id := .name (duplicateName baseName suffix)
          if !(used.any (fun e => e.1 == id)) then break
        used := used.set! k ((used[k]!).1, suffix)
        x.treeInternalSetMwId tree id
      | none => pure ()
    if !(used.any (fun e => e.1 == id)) then
      used := used.push (id, 0)

/-- `InternalDisconnectSubTree(tree)`. `fuel` bounds the recursion (the arena is finite). -/
def internalDisconnectSubTree (x : SceneExt) : Nat → Nat → SM Unit
  | 0, _ => pure ()
  | fuel + 1, tree => do
    x.treeInternalSetSolid tree none
    let children := (← treeAt tree).children
    for child in children do
      internalDisconnectSubTree x fuel child

/-- `InternalConnectSubTree(tree)`. -/
def internalConnectSubTree (x : SceneExt) (s tree : Nat) : SM Unit := do
  x.treeSetOwningSolidRecursive tree s
  makeTreeIdsUnique x s

/-- `CPlugSolid()`: the member initializers (`nextGeneratedPlugId_ = 1`, exclusion radius 0,
    `useModel = true`). -/
def create : SM Nat := newSolid

/-- `~CPlugSolid()`: unbinds the bounds tree and drops the collision tree. -/
def dtor (s : Nat) : SM Unit :=
  modifySolid s fun p => { p with physicalBoundsTree := none, collisionTree := none }

/-- `CreateDefaultData()`. -/
def createDefaultData (s : Nat) : SM Unit :=
  modifySolid s fun p => { p with
    physical := physicalParamsDefault
    physicalBoundsTree := none
    nextGeneratedPlugId := 1
    collisionTree := none
    model := none
    exclusionEllipsoidRadius := f0
    useModel := true }

/-- `CollisionTree()`. -/
def collisionTree (s : Nat) : SM (Option Nat) := do return (← solidAt s).collisionTree

/-- `SetTree(tree, refreshFlags)`: a no-op when the tree is already the collision tree; otherwise
    the tree is bound (and generated, connected and refreshed when it is not null). -/
def setTree (x : SceneExt) (s : Nat) (tree : Option Nat) (refreshFlags : Nat) : SM Unit := do
  let sol ← solidAt s
  if tree == sol.collisionTree then return
  modifySolid s fun p => { p with collisionTree := tree, physicalBoundsTree := tree }
  match tree with
  | none => pure ()
  | some t =>
    x.treeGenerate t 0
    internalConnectSubTree x s t
    x.treeUpdateBoundingBox t refreshFlags

/-- `SetOwnedTree(tree, refreshFlags)`. Ownership is not modelled, so this is the same
    transition as `SetTree`. -/
def setOwnedTree (x : SceneExt) (s : Nat) (tree : Option Nat) (refreshFlags : Nat) : SM Unit :=
  setTree x s tree refreshFlags

/-- `SetModel(model)`: records the model; when a model is set and `useModel` holds, copies its
    id counter and physical parameters and sets a model instance of its collision tree. -/
def setModel (x : SceneExt) (s : Nat) (model : Option Nat) : SM Unit := do
  modifySolid s fun p => { p with model := model }
  match model with
  | none => pure ()
  | some m =>
    let sol ← solidAt s
    if sol.useModel then
      let ms ← solidAt m
      modifySolid s fun p => { p with nextGeneratedPlugId := ms.nextGeneratedPlugId,
                                      physical := ms.physical }
      let tree ← match ms.collisionTree with
        | some t => do pure (some (← x.treeCreateSolidModelInstance t))
        | none => pure none
      setTree x s tree 0

/-- `CreateModelInstance()`: a new solid whose model is `s`. -/
def createModelInstance (x : SceneExt) (s : Nat) : SM Nat := do
  let c ← create
  setModel x c (some s)
  return c

/-- `GetPlugFromId(id)`. -/
def getPlugFromId (x : SceneExt) (s : Nat) (id : PlugId) : SM (Option Nat) := do
  match (← solidAt s).collisionTree with
  | none => return none
  | some root =>
    if id.isInvalid then return none
    x.treeGetPlugFromId root id

/-- `DisconnectFromModel(keepResolvedTree)`. -/
def disconnectFromModel (x : SceneExt) (s : Nat) (keepResolvedTree : Bool) : SM Unit := do
  if !keepResolvedTree then
    match (← solidAt s).collisionTree with
    | some t =>
      x.treeDisconnectFromModel t
      x.treeGenerate t 0
      x.treeUpdateBoundingBox t 1
    | none => pure ()
  modifySolid s fun p => { p with model := none }

/-- `SetUseModel(enabled)`. -/
def setUseModel (x : SceneExt) (s : Nat) (enabled : Bool) : SM Unit := do
  let sol ← solidAt s
  if enabled == sol.useModel then return
  modifySolid s fun p => { p with useModel := enabled }
  let sol' ← solidAt s
  match sol'.model with
  | none => pure ()
  | some m =>
    if enabled then
      setModel x s (some m)
    else
      match sol'.collisionTree with
      | some t => x.treeDisconnectFromModel t
      | none => pure ()

/-- `AddTree(tree)`: the tree is added as a child of the collision tree. A collision tree of a
    derived type is wrapped in a plain root first. -/
def addTree (x : SceneExt) (s tree : Nat) : SM Unit := do
  if (← solidAt s).collisionTree.isNone then
    let t ← x.treeCreate
    setOwnedTree x s (some t) 1
  let root := ((← solidAt s).collisionTree).get!
  if (← treeAt root).derivedType then
    modifySolid s fun p => { p with collisionTree := none, physicalBoundsTree := none }
    let newRoot ← x.treeCreate
    setOwnedTree x s (some newRoot) 1
    x.treeAddChild newRoot root
  let cur := ((← solidAt s).collisionTree).get!
  x.treeAddChild cur tree
  x.treeUpdateBoundingBox tree 1
  x.treeUpdateBoundingBox cur 0

end CPlugSolid

end Engine
end Forever
