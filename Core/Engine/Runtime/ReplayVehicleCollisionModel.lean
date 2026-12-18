/-
  Port of ForeverValidator `simulation/runtime/replay_vehicle_collision_model.cpp`
  (`ReplayVehicleCollisionModel`) and of `engine/game/replay_vehicle_collision_definition.h`
  (`VehicleCollisionModelDefinition`, the input of `Build`).

  The collision tree is built in the tree arena `heap.hms.trees` (`TreeRec`); a tree pointer is its
  index. The `CPlugTree` calls of the C++ that the arena does not model by itself are written here
  with their C++ names: `ApplyLoadedState` (the flags the collision code reads are
  `collisionEnabled` and `usesLocation`), `SetLocation`, `AddOwnedChild`, `SetSurface`,
  `UpdateBoundingBox` (plug_tree_bounds.cpp, with `GmBoxAligned::AddValidPlugTreeBox`).
  `TreeRec` has no `visible` flag; `UpdateBoundingBox` reads it only for an empty leaf, so it
  takes the visibility of a tree as a function (`isVisible`): the shape trees built here are
  invisible, the root is visible.

  Not modelled (no effect on the arena): `AddOwnedChild`'s `Generate(0)` / `ConnectAsChild`
  (the trees have no owning solid, no generator), `bad_alloc` handling, reference counts.
-/
import Core.Engine.Runtime.ReplayVehicleBody

namespace Forever
namespace Engine
namespace Runtime

/-! ### replay_vehicle_collision_definition.h -/

/-- `VehicleCollisionRole`. -/
inductive VehicleCollisionRole
  | bodyLongitudinal | bodyMain | bodyRear | bodyFront
  | frontLeftWheel | frontRightWheel | rearLeftWheel | rearRightWheel
  deriving DecidableEq, Repr, Inhabited

/-- `VehicleCollisionRoleIndex(role)`. -/
def VehicleCollisionRole.index : VehicleCollisionRole → Nat
  | .bodyLongitudinal => 0 | .bodyMain => 1 | .bodyRear => 2 | .bodyFront => 3
  | .frontLeftWheel => 4 | .frontRightWheel => 5 | .rearLeftWheel => 6 | .rearRightWheel => 7

/-- `VehicleCollisionRolesInDetectorOrder`. -/
def vehicleCollisionRolesInDetectorOrder : Array VehicleCollisionRole :=
  #[.bodyLongitudinal, .bodyMain, .bodyRear, .bodyFront,
    .frontLeftWheel, .frontRightWheel, .rearLeftWheel, .rearRightWheel]

/-- `IsVehicleWheelCollisionRole(role)`. -/
def isVehicleWheelCollisionRole (role : VehicleCollisionRole) : Bool :=
  role == .frontLeftWheel || role == .frontRightWheel || role == .rearLeftWheel ||
    role == .rearRightWheel

/-- `VehicleWheelCollisionRole(wheelIndex)`. -/
def vehicleWheelCollisionRole (wheelIndex : Nat) : VehicleCollisionRole :=
  match wheelIndex with
  | 0 => .frontLeftWheel
  | 1 => .frontRightWheel
  | 2 => .rearRightWheel
  | 3 => .rearLeftWheel
  | _ => .bodyMain

/-- `VehicleCollisionShapeDefinition`. `surfaceType` is the `GmSurf::EGmSurfType` value
    (Sphere 0, Ellipsoid 1, Box 6). -/
structure VehicleCollisionShapeDefinition where
  surfaceType : UInt32 := 1
  localPose : Iso4 := zeroIso4
  localBounds : BoxAligned := {}
  localMaterial : LocalMaterial := {}
  surfaceMaterial : SurfaceMaterialId := SurfaceMaterialId.concrete
  deriving Inhabited

/-- `VehicleCollisionShapeEntry`. -/
structure VehicleCollisionShapeEntry where
  wheelRole : Option VehicleCollisionRole := none
  parentShapeIndex : Option Nat := none
  shape : VehicleCollisionShapeDefinition := {}
  deriving Inhabited

/-- `VehicleCollisionModelDefinition`: the shape entries in archive order. -/
structure VehicleCollisionModelDefinition where
  shapes : Array VehicleCollisionShapeEntry := #[]
  deriving Inhabited

namespace VehicleCollisionModelDefinition

/-- `Shape(role)`: the first entry whose wheel role is `role`. -/
def shape (d : VehicleCollisionModelDefinition) (role : VehicleCollisionRole) :
    Option VehicleCollisionShapeDefinition :=
  (d.shapes.find? (fun e => e.wheelRole == some role)).map (·.shape)

/-- `AddBodyShape(shape, parentShapeIndex)`. -/
def addBodyShape (d : VehicleCollisionModelDefinition) (shape : VehicleCollisionShapeDefinition)
    (parentShapeIndex : Option Nat := none) : VehicleCollisionModelDefinition :=
  let entry : VehicleCollisionShapeEntry :=
    { wheelRole := none, parentShapeIndex := parentShapeIndex, shape := shape }
  { shapes := d.shapes.push entry }

/-- `SetWheelShape(role, shape, parentShapeIndex)`: `(ok, definition')`. -/
def setWheelShape (d : VehicleCollisionModelDefinition) (role : VehicleCollisionRole)
    (shape : VehicleCollisionShapeDefinition) (parentShapeIndex : Option Nat := none) :
    Bool × VehicleCollisionModelDefinition :=
  if !(isVehicleWheelCollisionRole role) || (d.shape role).isSome then (false, d)
  else
    let entry : VehicleCollisionShapeEntry :=
      { wheelRole := some role, parentShapeIndex := parentShapeIndex, shape := shape }
    (true, { shapes := d.shapes.push entry })

/-- `IsComplete()`. -/
def isComplete (d : VehicleCollisionModelDefinition) : Bool := Id.run do
  let mut hasBody := false
  for index in [0:d.shapes.size] do
    let entry := d.shapes[index]!
    if let some p := entry.parentShapeIndex then
      if p ≥ index then return false
    hasBody := hasBody || entry.wheelRole.isNone
  if !hasBody then return false
  for role in vehicleCollisionRolesInDetectorOrder do
    if isVehicleWheelCollisionRole role && (d.shape role).isNone then return false
  return true

end VehicleCollisionModelDefinition

/-! ### CPlugTree operations used by the build -/

/-- `GmBoxAligned::IsValidForPlugTreeRefresh()`: `!(0.0f > halfExtents.x)`. -/
def boxIsValidForPlugTreeRefresh (b : BoxAligned) : Bool := !(f0.gt b.halfExtents.x)

/-- `GmBoxAligned::AddValidPlugTreeBox(other)`; the method writes `*this`, the port returns it. -/
def boxAddValidPlugTreeBox (self other : BoxAligned) : BoxAligned :=
  if self.halfExtents.x.lt f0 then other
  else if other.halfExtents.x.lt f0 then self
  else
    let minPoint0 : Vec3 := ⟨self.center.x - self.halfExtents.x, self.center.y - self.halfExtents.y,
                             self.center.z - self.halfExtents.z⟩
    let maxPoint0 : Vec3 := ⟨self.center.x + self.halfExtents.x, self.center.y + self.halfExtents.y,
                             self.center.z + self.halfExtents.z⟩
    let otherMinX := other.center.x - other.halfExtents.x
    let otherMinY := other.center.y - other.halfExtents.y
    let otherMinZ := other.center.z - other.halfExtents.z
    let minPoint : Vec3 :=
      ⟨if minPoint0.x.gt otherMinX then otherMinX else minPoint0.x,
       if minPoint0.y.gt otherMinY then otherMinY else minPoint0.y,
       if minPoint0.z.gt otherMinZ then otherMinZ else minPoint0.z⟩
    let otherMaxX := other.center.x + other.halfExtents.x
    let otherMaxY := other.center.y + other.halfExtents.y
    let otherMaxZ := other.center.z + other.halfExtents.z
    let maxPoint : Vec3 :=
      ⟨if maxPoint0.x.lt otherMaxX then otherMaxX else maxPoint0.x,
       if maxPoint0.y.lt otherMaxY then otherMaxY else maxPoint0.y,
       if maxPoint0.z.lt otherMaxZ then otherMaxZ else maxPoint0.z⟩
    BoxAligned.setMinMax minPoint maxPoint

/-- `CPlugTree::SetLocation(location)` (the dirty flag is not modelled). -/
def treeSetLocation (t : Nat) (location : Iso4) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun tr => { tr with localIso := location } }

/-- `CPlugTree::SetTreeBounds(bounds)`. -/
def treeSetTreeBounds (t : Nat) (bounds : BoxAligned) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun tr => { tr with box := bounds } }

/-- `CPlugTree::SetInvalidBox()`. -/
def treeSetInvalidBox (t : Nat) : WM Unit :=
  treeSetTreeBounds t plugInitialBounds

/-- `new CPlugTree` + `ApplyLoadedState(state)`: pushes the tree, returns its id. -/
def treeCreate (collisionEnabled usesLocation : Bool) : WM Nat := do
  let w ← get
  set { w with trees := w.trees.push (newPlugTree collisionEnabled usesLocation) }
  return w.trees.size

/-- `CPlugTree::AddOwnedChild(child)`. -/
def treeAddOwnedChild (t child : Nat) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun tr => { tr with children := tr.children.push child } }

/-- `CPlugTree::SetSurface(surface)`. -/
def treeSetSurface (t : Nat) (surface : PlugSurface) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun tr => { tr with surface := some surface } }

/-- `CPlugTree::EnableCollisionOnAncestors()` for a tree without parent: the tree itself. -/
def treeEnableCollisionOnAncestors (t : Nat) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun tr => { tr with collisionEnabled := true } }

/-- `CPlugTree::UpdateBoundingBox(flags)` (plug_tree_bounds.cpp), the C++ int result as `Bool`.
    `fuel` bounds the depth of the recursion (the arena is finite). -/
def treeUpdateBoundingBox (isVisible : Nat → Bool) : Nat → Nat → Nat → WM Bool
  | 0, _, _ => pure false
  | fuel + 1, t, flags => do
    let tr0 := (← get).trees[t]!
    let childCount := tr0.children.size
    -- `GetDecorationBoundingBox(flags, box)` (no visual provider in the collision trees).
    let mut box : BoxAligned := {}
    let mut hasBox := false
    match tr0.surface with
    | some surf =>
      match surf.geom with
      | some geom =>
        let geom1 := if flags != 0 && geom.surf.isSome then geom.computeBoundingBox else geom
        modify fun w => { w with trees := w.trees.modify t fun tr =>
          { tr with surface := some { surf with geom := some geom1 } } }
        if boxIsValidForPlugTreeRefresh geom1.bounds then
          box := geom1.bounds
          hasBox := true
      | none => pure ()
    | none => pure ()
    if !hasBox then
      if childCount == 0 then
        treeSetInvalidBox t
        return !(isVisible t)
      let mut childIndex := 0
      for i in [0:childCount] do
        childIndex := i + 1
        let child := tr0.children[i]!
        let ok ← treeUpdateBoundingBox isVisible fuel child flags
        if ok && boxIsValidForPlugTreeRefresh ((← get).trees[child]!).box then
          box := ((← get).trees[child]!).box
          hasBox := true
          break
      if !hasBox then
        treeSetInvalidBox t
        return false
      for i in [childIndex:childCount] do
        let child := tr0.children[i]!
        let ok ← treeUpdateBoundingBox isVisible fuel child flags
        if ok && boxIsValidForPlugTreeRefresh ((← get).trees[child]!).box then
          box := boxAddValidPlugTreeBox box ((← get).trees[child]!).box
    else
      for i in [0:childCount] do
        let child := tr0.children[i]!
        let ok ← treeUpdateBoundingBox isVisible fuel child flags
        if ok && boxIsValidForPlugTreeRefresh ((← get).trees[child]!).box then
          box := boxAddValidPlugTreeBox box ((← get).trees[child]!).box
    let tr1 := (← get).trees[t]!
    if tr1.usesLocation then
      treeSetTreeBounds t (BoxAligned.setMult box tr1.localIso)
    else
      treeSetTreeBounds t box
    return true

/-- `CPlugSolid::SetTree(tree, refreshFlags)` on the vehicle solid (hms side): no-op when the tree
    is already the collision tree, else bound and refreshed (`UpdateBoundingBox(refreshFlags)`). -/
def solidSetTree (solid : Nat) (tree : Nat) (isVisible : Nat → Bool) (refreshFlags : Nat) : WM Unit := do
  if (← get).solidTrees[solid]! == some tree then return
  modify fun w => { w with solidTrees := w.solidTrees.set! solid (some tree) }
  let n := (← get).trees.size
  let _ ← treeUpdateBoundingBox isVisible (n + 1) tree refreshFlags
  pure ()

/-! ### replay_vehicle_collision_model.cpp -/

/-- `VehicleCollisionTreeState(visible)`: `modelInstance`, `collisionEnabled` and `usesLocation`
    set (only the last two are modelled). -/
def vehicleCollisionTreeCollisionEnabled : Bool := true
def vehicleCollisionTreeUsesLocation : Bool := true

/-- `ReplayVehicleCollisionModel`: the owned root tree (`tree`, `none` once released or never built)
    and the `shapes` by `VehicleCollisionRoleIndex` (tree ids). Tree ids are in `hms.trees`. -/
structure ReplayVehicleCollisionModel where
  tree : Option Nat := none
  shapes : Array (Option Nat) := Array.replicate 8 none
  /-- The shape trees (all invisible), for `UpdateBoundingBox`'s `EmptyLeafRefreshReturn`. -/
  shapeTrees : Array Nat := #[]
  deriving Inhabited

namespace ReplayVehicleCollisionModel

/-- `BuildShapeTree(definition)`: none when the surface type is not Sphere/Ellipsoid/Box. -/
def buildShapeTree (definition : VehicleCollisionShapeDefinition) : WM (Option Nat) := do
  let surfShape? : Option SurfShape :=
    if definition.surfaceType == 0 then some (.sphere definition.localBounds.halfExtents.y)
    else if definition.surfaceType == 1 then some (.ellipsoid definition.localBounds.halfExtents)
    else if definition.surfaceType == 6 then
      some (.box { center := definition.localBounds.center, halfExtents := definition.localBounds.halfExtents })
    else none
  let some surfShape := surfShape? | return none
  let shapeTree ← treeCreate vehicleCollisionTreeCollisionEnabled vehicleCollisionTreeUsesLocation
  treeSetLocation shapeTree definition.localPose
  let collisionSurface : GmSurf := { material := { index := 0 }, shape := surfShape }
  let geometry := PlugSurfaceGeom.setGmSurf PlugSurfaceGeom.create (some collisionSurface)
  let surface : PlugSurface :=
    PlugSurface.attachSingleMaterial (PlugSurface.setGeometry {} (some geometry))
      definition.surfaceMaterial
  treeSetSurface shapeTree surface
  let _ ← treeUpdateBoundingBox (fun _ => false) 1 shapeTree 0
  return some shapeTree

/-- `Build(definition)`: `(success, model')`. On failure the model is empty. -/
def build (definition : VehicleCollisionModelDefinition) :
    WM (Bool × ReplayVehicleCollisionModel) := do
  -- `tree.reset(); shapes.fill(nullptr);`
  let empty : ReplayVehicleCollisionModel := {}
  if !definition.isComplete then return (false, empty)
  let root ← treeCreate vehicleCollisionTreeCollisionEnabled vehicleCollisionTreeUsesLocation
  treeSetLocation root identityIso4
  let entries := definition.shapes
  let mut builtShapes : Array (Option Nat) := Array.replicate entries.size none
  let mut shapes : Array (Option Nat) := Array.replicate 8 none
  let mut shapeTrees : Array Nat := #[]
  for index in [0:entries.size] do
    let entry := entries[index]!
    let shape? ← buildShapeTree entry.shape
    let some shape := shape? | return (false, empty)
    shapeTrees := shapeTrees.push shape
    match entry.parentShapeIndex with
    | some parentIndex =>
      if parentIndex ≥ index || (builtShapes[parentIndex]!).isNone then return (false, empty)
      treeAddOwnedChild (builtShapes[parentIndex]!).get! shape
    | none => treeAddOwnedChild root shape
    builtShapes := builtShapes.set! index (some shape)
    match entry.wheelRole with
    | some role => shapes := shapes.set! role.index (some shape)
    | none => pure ()
  let n := (← get).trees.size
  let _ ← treeUpdateBoundingBox (fun t => t == root) (n + 1) root 0
  return (true, { tree := some root, shapes := shapes, shapeTrees := shapeTrees })

/-- `Shape(role)`. -/
def shape (m : ReplayVehicleCollisionModel) (role : VehicleCollisionRole) : Option Nat :=
  if role.index < m.shapes.size then m.shapes[role.index]! else none

/-- `ReleaseTree()`: `tree->EnableCollisionOnAncestors()`, then ownership moves to the caller.
    Returns the root tree id and the model without it. -/
def releaseTree (m : ReplayVehicleCollisionModel) : WM (Option Nat × ReplayVehicleCollisionModel) := do
  match m.tree with
  | some t => treeEnableCollisionOnAncestors t
  | none => pure ()
  return (m.tree, { m with tree := none })

/-- Visibility of the trees of a built model: only the root of the solid is visible. -/
def isVisible (root : Nat) (t : Nat) : Bool := t == root

end ReplayVehicleCollisionModel

end Runtime
end Engine
end Forever
