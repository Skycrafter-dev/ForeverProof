/-
  `CPlugTree` methods that the vehicle code calls on the collision-tree arena (`HmsWorld.trees`):
  `SetLocation` (plug_tree_hierarchy.cpp) and `UpdateBoundingBox` (plug_tree_bounds.cpp, with
  `GmBoxAligned::AddValidPlugTreeBox` and the `IsValidForPlugTreeRefresh` / `SetInvalidBox` helpers),
  and the replay of the `ExtCall` effects that the wheel code logs.

  `GetDecorationBoundingBox` only has the surface-geometry part here: collision trees carry no
  visual provider. `UpdateBoundingBox(0)` never recomputes geometry bounds (`flags == 0`).
-/
import Core.Engine.Vehicle.Wheels

namespace Forever
namespace Engine
namespace Runtime
namespace TreeOps

/-- `CPlugTree::SetLocation(location)` (the dirty flag is not part of the heap). -/
def setLocation (t : Nat) (iso : Iso4) : WM Unit :=
  modify fun w => { w with trees := w.trees.modify t fun r => { r with localIso := iso } }

/-- `GmBoxAligned::IsValidForPlugTreeRefresh()`: `!(0.0f > halfExtents.x)`. -/
def isValidForPlugTreeRefresh (b : BoxAligned) : Bool := !(f0.gt b.halfExtents.x)

/-- `GmBoxAligned::SetInvalidForPlugTree()`. -/
def invalidBox : BoxAligned :=
  { center := Vec3.zero, halfExtents := ⟨flit "-1.0", flit "-1.0", flit "-1.0"⟩ }

/-- `GmBoxAligned::AddValidPlugTreeBox(other)`. -/
def addValidPlugTreeBox (self other : BoxAligned) : BoxAligned :=
  if self.halfExtents.x.lt f0 then other
  else if other.halfExtents.x.lt f0 then self
  else
    let minPoint : Vec3 := ⟨self.center.x - self.halfExtents.x, self.center.y - self.halfExtents.y,
                            self.center.z - self.halfExtents.z⟩
    let maxPoint : Vec3 := ⟨self.center.x + self.halfExtents.x, self.center.y + self.halfExtents.y,
                            self.center.z + self.halfExtents.z⟩
    let ox := other.center.x - other.halfExtents.x
    let oy := other.center.y - other.halfExtents.y
    let oz := other.center.z - other.halfExtents.z
    let minPoint : Vec3 :=
      ⟨if minPoint.x.gt ox then ox else minPoint.x, if minPoint.y.gt oy then oy else minPoint.y,
       if minPoint.z.gt oz then oz else minPoint.z⟩
    let ox := other.center.x + other.halfExtents.x
    let oy := other.center.y + other.halfExtents.y
    let oz := other.center.z + other.halfExtents.z
    let maxPoint : Vec3 :=
      ⟨if maxPoint.x.lt ox then ox else maxPoint.x, if maxPoint.y.lt oy then oy else maxPoint.y,
       if maxPoint.z.lt oz then oz else maxPoint.z⟩
    BoxAligned.setMinMax minPoint maxPoint

/-- `GetDecorationBoundingBox(0, out)`: the surface geometry bounds, when valid. -/
def decorationBox (t : TreeRec) : Option BoxAligned :=
  match t.surface with
  | some s =>
    match s.geom with
    | some g => if isValidForPlugTreeRefresh g.bounds then some g.bounds else none
    | none => none
  | none => none

/-- `CPlugTree::UpdateBoundingBox(0)`: recomputes the box of tree `t` and, recursively, of its
    children; returns the C++ `int` as `Bool` (the empty-leaf return is `!visible`, taken as
    `true`: it only matters together with a valid box, which an empty leaf never has). -/
partial def updateBoundingBox (t : Nat) : WM Bool := do
  let tr := (← get).trees[t]!
  let childCount := tr.children.size
  let mut box : BoxAligned := {}
  let mut hasBox := false
  match decorationBox tr with
  | some b => box := b; hasBox := true
  | none => pure ()
  if !hasBox then
    if childCount == 0 then
      modify fun w => { w with trees := w.trees.modify t fun r => { r with box := invalidBox } }
      return true
    let mut childIndex := 0
    while childIndex < childCount && !hasBox do
      let child := tr.children[childIndex]!
      let ok ← updateBoundingBox child
      let cb := ((← get).trees[child]!).box
      if ok && isValidForPlugTreeRefresh cb then
        box := cb
        hasBox := true
      childIndex := childIndex + 1
    if !hasBox then
      modify fun w => { w with trees := w.trees.modify t fun r => { r with box := invalidBox } }
      return false
    while childIndex < childCount do
      let child := tr.children[childIndex]!
      let ok ← updateBoundingBox child
      let cb := ((← get).trees[child]!).box
      if ok && isValidForPlugTreeRefresh cb then
        box := addValidPlugTreeBox box cb
      childIndex := childIndex + 1
  else
    for childIndex in [0:childCount] do
      let child := tr.children[childIndex]!
      let ok ← updateBoundingBox child
      let cb := ((← get).trees[child]!).box
      if ok && isValidForPlugTreeRefresh cb then
        box := addValidPlugTreeBox box cb
  let newBox := if tr.usesLocation then BoxAligned.setMult box tr.localIso else box
  modify fun w => { w with trees := w.trees.modify t fun r => { r with box := newBox } }
  return true

/-- Replays the tree and surface effects of a wheel-code log (`ExtCall`), in order. Item effects
    (`hmsAdd*`, `hmsSet*`) are applied to the body by the callee itself and are skipped here. -/
def applyCalls (calls : Array VehicleWheels.ExtCall) : WM Unit := do
  for c in calls do
    match c with
    | .treeSetLocation t iso => setLocation t iso
    | .treeUpdateBoundingBox t => let _ ← updateBoundingBox t
    | .surfaceSetMaterialAt t index material =>
      modify fun w => { w with trees := w.trees.modify t fun r =>
        { r with surface := r.surface.map fun s =>
            { s with materials := s.materials.set! index (some material) } } }
    | _ => pure ()

end TreeOps
end Runtime
end Engine
end Forever
