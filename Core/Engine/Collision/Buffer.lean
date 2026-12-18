/-
  Port of ForeverValidator `engine/physics/collision/collision_buffer.cpp` (the
  `CHmsCollisionBuffer` and `SHmsSphereBufferContact` members) and of the pure parts of
  `collision_sorting.cpp` (`CompareForCollisionResponseSort`, `SortForCollisionResponse`).

  A `CHmsCollisionBuffer` is a `std::vector<SHmsPhysicalCollision>`; the port keeps the
  vector as `Array PhysCollision` in `HmsWorld.buffers`. `Reset(minimumCapacity)` only
  reserves storage (no effect on values) and is ported as a clear.
  `CHmsCollisionBuffer::GetCollision/AddCollision` (the `CGmCollisionBuffer` interface)
  are the `CollisionBuffer` conversion in `geometryBufferAppend` below, used by the
  geometry module's `ComputeCollision` which only appends.
-/
import Core.Engine.Collision.Heap

namespace Forever
namespace Engine

namespace PhysCollision

/-- `SHmsPhysicalCollision::BindCollisionActors`. -/
def bindCollisionActors (c : PhysCollision) (a treeA b treeB : Option Nat)
    (groupPair : Option Nat) : PhysCollision :=
  { c with a := a, treeA := treeA, b := b, treeB := treeB, groupPair := groupPair }

/-- `SHmsPhysicalCollision::NegateContactGeometryForBodyB` (`GmCollision::Neg`). -/
def negateContactGeometryForBodyB (c : PhysCollision) : PhysCollision :=
  { c with toCollision := c.toCollision.neg }

/-- `SHmsPhysicalCollision::CompareForCollisionResponseSort`: 1 (left after right) or -1
    (left before right). Returns 1 for equal keys, as the C++ does. -/
def compareForCollisionResponseSort (l r : PhysCollision) : Int :=
  let pairs : List (B32 × B32) :=
    [(l.contactPoint.x, r.contactPoint.x), (l.contactPoint.y, r.contactPoint.y),
     (l.contactPoint.z, r.contactPoint.z), (l.impulseNormal.x, r.impulseNormal.x),
     (l.impulseNormal.y, r.impulseNormal.y), (l.impulseNormal.z, r.impulseNormal.z),
     (l.separation.x, r.separation.x), (l.separation.y, r.separation.y),
     (l.separation.z, r.separation.z)]
  let rec go : List (B32 × B32) → Int
    | [] => if !l.sphereMergePrimary && r.sphereMergePrimary then -1 else 1
    | (left, right) :: rest =>
      if !(right.le left) then 1
      else if right.lt left then -1
      else go rest
  go pairs

end PhysCollision

namespace CollHeap

/-- `CHmsCollisionBuffer::Reset(minimumCapacity)` and `Clear()`: the vector is emptied. -/
def bufClear (b : Nat) : WM Unit := setBuf b #[]

/-- `CHmsCollisionBuffer::PhysicalCollisionCount()`. -/
def bufCount (b : Nat) : WM Nat := do return (← getBuf b).size

/-- `CHmsCollisionBuffer::AddPhysicalCollision(collision)` (copy append). -/
def bufAdd (b : Nat) (c : PhysCollision) : WM Unit :=
  modifyBuf b fun arr => arr.push c

/-- `CHmsCollisionBuffer::PhysicalCollisionAtOrNull(index)`. -/
def bufAt (b : Nat) (index : Nat) : WM (Option PhysCollision) := do
  return (← getBuf b)[index]?

/-- `CHmsCollisionBuffer::AddPhysicalCollision()` followed by the caller's fill: appends a
    default-constructed contact and returns its index. -/
def bufEmplaceDefault (b : Nat) : WM Nat := do
  let arr ← getBuf b
  setBuf b (arr.push {})
  return arr.size

/-- Appends the contacts `geometry` produced: the geometry module works on `CollisionBuffer`
    (`Array Collision`). Existing entries keep their actor fields; new entries are
    default-constructed `SHmsPhysicalCollision`s carrying the geometry's contact. -/
def bufAbsorbGeometry (b : Nat) (geometry : CollisionBuffer) : WM Unit :=
  modifyBuf b fun arr =>
    (List.range geometry.size).foldl (fun acc i =>
      if i < acc.size then acc.set! i { acc[i]! with toCollision := geometry[i]! }
      else acc.push { toCollision := geometry[i]! }) arr

/-- Current contacts as a `CollisionBuffer` (the geometry module's view of the buffer). -/
def bufAsGeometry (b : Nat) : WM CollisionBuffer := do
  return (← getBuf b).map (·.toCollision)

/-- `SHmsSphereBufferContact::MergeAndAddToCollisions(target)`: the contacts of `source`
    flagged as merge primaries are appended to `target`; the others are appended unless an
    already-appended contact of this batch has the same extra-negation or a normal within the
    sphere alignment threshold. Then `queuedForMerge = false` and the source is cleared.
    Works on the target and source buffers; the search range is fixed at the count after
    the flagged pass, as in the C++. -/
def mergeAndAddToCollisions (target source : Nat) : WM Unit := do
  let src ← getBuf source
  let tgt ← getBuf target
  let sourceCount := src.size
  let firstTargetCollision := tgt.size
  let mut out := tgt
  for i in [0:sourceCount] do
    let c := src[i]!
    if c.sphereMergePrimary then
      out := out.push c
  let targetCountAfterFlagged := out.size
  for i in [0:sourceCount] do
    let c := src[i]!
    if c.sphereMergePrimary then
      continue
    let mut targetIndex := firstTargetCollision
    let mut found := false
    while targetIndex < targetCountAfterFlagged && !found do
      let t := out[targetIndex]!
      if c.extraNegated.isNearlyEqual t.extraNegated ||
          PhysicsTolerance.sphereContactNormalAlignment.lt (Vec3.dot c.impulseNormal t.impulseNormal) then
        found := true
      else
        targetIndex := targetIndex + 1
    if targetIndex == targetCountAfterFlagged then
      out := out.push c
  setBuf target out
  setBuf source #[]

end CollHeap

end Engine
end Forever
