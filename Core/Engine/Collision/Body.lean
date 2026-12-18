/-
  Port of ForeverValidator `engine/physics/collision/collision_body_geometry.cpp`: the
  collision-body accessors of `CHmsItem`, `CHmsCorpus` and `CPlugTree`.

  `CPlugTree` lives in the rendering module (`engine/rendering/plug_tree.cpp`); the collision
  code reads only the members below, so they are modelled by `TreeRec` (World.lean) and the
  accessors are ported here (the C++ definitions are in collision_body_geometry.cpp).
-/
import Core.Engine.Collision.Heap
import Core.Engine.Dynamics.Item

namespace Forever
namespace Engine

namespace CHmsItem

/-- `CHmsItem::CollisionGroup()`. -/
def collisionGroup (i : Nat) : WM UInt32 := do return (← props i).collisionGroup

/-- `CHmsItem::HasStaticCollisionTree()`. -/
def hasStaticCollisionTree (i : Nat) : WM Bool := do return (← props i).collisionStatic

end CHmsItem

namespace CHmsCorpus

/-- `CHmsCorpus::LocationIso()`: with a body, the current pose is written to `queriedLocation`
    and returned; without one, `localIso`. -/
def locationIso (c : Nat) : WM Iso4 := do
  let cr ← getCorpus c
  match cr.dyna with
  | some d =>
    let loc := Iso4.set d.currentState.rotation d.currentState.position
    setCorpus c { cr with queriedLocation := loc }
    return loc
  | none => return cr.localIso

/-- `CHmsCorpus::VirtualLocationIso()` (the same as `LocationIso` here). -/
def virtualLocationIso (c : Nat) : WM Iso4 := locationIso c

/-- `CHmsCorpus::CollisionTree()`: `item->Solid()->CollisionTree()`. -/
def collisionTree (c : Nat) : WM (Option Nat) := do
  match (← getCorpus c).item with
  | none => return none
  | some i =>
    match (← getItem i).solid with
    | none => return none
    | some s => return (← get).solidTrees[s]!

end CHmsCorpus

namespace TreeRec

/-- `CPlugTree::HasWorldBox()` (`State().collisionEnabled`). -/
def hasWorldBox (t : TreeRec) : Bool := t.collisionEnabled

/-- `CPlugTree::AllowsSurfaceCollision()`. -/
def allowsSurfaceCollision (t : TreeRec) : Bool := t.collisionEnabled

/-- `CPlugTree::HasLocalTransform()` (`UsesLocation()`). -/
def hasLocalTransform (t : TreeRec) : Bool := t.usesLocation

/-- `CPlugTree::ComposeCollisionIso(parentIso, outIso)`. -/
def composeCollisionIso (t : TreeRec) (parentIso : Iso4) : Iso4 :=
  if !t.hasLocalTransform then parentIso
  else Iso4.mult t.localIso parentIso

/-- `CPlugTree::GetTransformedCollisionBox(iso, outBox)`: `outBox.SetMult(Box(), iso)`. -/
def transformedCollisionBox (t : TreeRec) (iso : Iso4) : BoxAligned :=
  BoxAligned.setMult t.box iso

end TreeRec

namespace CollHeap

/-- `CPlugTree::Surface()`. -/
def treeSurface (t : Nat) : WM (Option PlugSurface) := do return (← getTree t).surface

end CollHeap

end Engine
end Forever
