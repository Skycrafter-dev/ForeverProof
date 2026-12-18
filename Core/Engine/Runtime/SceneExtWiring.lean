/-
  `SceneExt` (Vehicle/PlugSolid.lean): the `CPlugTree` and `CSceneObject` methods that the scene code
  calls, implemented over the scene heap's plug-tree arena (`SceneHeap.trees`, ids, children, rooted /
  visible flags, owning solid) and object records.

  Boundaries: the collision data of a tree (box, location, surface) is not in this arena: it lives in the
  collision-tree arena `HmsWorld.trees` and is maintained by `TreeOps` (`UpdateBoundingBox`, `SetLocation`).
  `Generate` (tree generators), `SetVisual` (visual / shader / material nodes) and `DisconnectFromModel`
  (model links) have no data in the record and are no-ops. This record is used by scene construction
  (`SetSolid`, `AddObject`, ...), not by the tick.
-/
import Core.Engine.Vehicle.SceneMobil

namespace Forever
namespace Engine
namespace Runtime

/-- `GetRecursiveTreeCount(requireVisible, requireRooted)`. -/
partial def plugTreeRecursiveCount (trees : Array PlugTreeRec) (t : Nat) (requireVisible requireRooted : Nat) : Nat :=
  let tr := trees[t]!
  if (requireRooted != 0 && !tr.rooted) || (requireVisible != 0 && !tr.visible) then 0
  else tr.children.foldl (fun acc c => acc + plugTreeRecursiveCount trees c requireVisible requireRooted) 1

/-- The descendants of `t` in the order of `GetAllTreeNext` (pre-order, root excluded). -/
partial def plugTreeDescendants (trees : Array PlugTreeRec) (t : Nat) : Array Nat :=
  trees[t]!.children.foldl (fun acc c => (acc.push c) ++ plugTreeDescendants trees c) #[]

/-- `CPlugTree::SetOwningSolidRecursive(solid)`. -/
partial def plugTreeSetOwningSolid (t : Nat) (s : Nat) : SM Unit := do
  modifyTree t fun r => { r with solid := some s }
  for c in (← treeAt t).children do plugTreeSetOwningSolid c s

/-- `CPlugTree::GetPlugFromId(id)`. -/
partial def plugTreeGetPlugFromId (t : Nat) (id : PlugId) : SM (Option Nat) := do
  let tr ← treeAt t
  if !tr.rooted then return none
  if id == tr.id then return some t
  for c in tr.children do
    if let some f ← plugTreeGetPlugFromId c id then return some f
  return none

/-- `CPlugTree::InternalCreateSolidModelInstance()`: a deep copy of the tree (ids and flags kept). -/
partial def plugTreeClone (t : Nat) : SM Nat := do
  let tr ← treeAt t
  let mut kids : Array Nat := #[]
  for c in tr.children do kids := kids.push (← plugTreeClone c)
  modifyGet fun h => (h.trees.size, { h with trees := h.trees.push { tr with children := kids, solid := none } })

/-- `SceneExt`. -/
def sceneExt : SceneExt where
  treeCreate := modifyGet fun h => (h.trees.size, { h with trees := h.trees.push {} })
  treeGenerate := fun _ _ => pure ()
  treeUpdateBoundingBox := fun _ _ => pure ()
  treeRecursiveCount := fun t a b => do return plugTreeRecursiveCount (← get).trees t a b
  treeAllTrees := fun t => do return plugTreeDescendants (← get).trees t
  treeInternalSetMwId := fun t id => modifyTree t fun r => { r with id := id }
  treeSetOwningSolidRecursive := plugTreeSetOwningSolid
  treeInternalSetSolid := fun t s => modifyTree t fun r => { r with solid := s }
  treeGetPlugFromId := plugTreeGetPlugFromId
  treeSetPlugId := fun t id => modifyTree t fun r => { r with id := id }
  treeDisconnectFromModel := fun _ => pure ()
  treeCreateSolidModelInstance := plugTreeClone
  treeAddChild := fun t c => modifyTree t fun r => { r with children := r.children.push c }
  treeSetVisual := fun _ _ _ _ => pure ()
  treeSetIsVisible := fun t v => modifyTree t fun r => { r with visible := v }
  treeIsVisible := fun t => do return (← treeAt t).visible
  objOnEnterScene := fun _ => pure ()
  objOnLeaveScene := fun _ => pure ()
  objRemoveFromScene := fun o => modifyObject o fun r => { r with scene := none }
  motionStop := fun _ => pure ()

end Runtime
end Engine
end Forever
