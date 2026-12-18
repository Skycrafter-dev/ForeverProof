/-
  Port of ForeverValidator `engine/physics/geometry/static_collision_octree.cpp`:
  `GmOctree<CHmsCollisionManager::SColOctreeCell>`, the static-surface octree.

  The C++ cell carries an optional `StaticSurface` record (a location and three
  pointers). The builder never reads that record, only copies it, so the port is
  generic over the payload `P`; `StaticSurfaceRecord` is the record with its
  pointers modelled as `Nat` ids (0 for null).

  Differences from the mesh builder (MeshOctree.lean) that are kept as in C++:
  `ShouldSplit` rejects `count <= 1`; `BuildOctreeRecurse` never checks
  `ShouldSplit`; internal nodes are created with the octant box (octree) or the
  span of their children (bintree), and their bounds are then overwritten by the
  recursive call's span. Octant and partition helpers are shared with the mesh
  copy (`Octree` namespace), whose C++ expressions compute the same values.
-/
import Core.Engine.Geometry.OctreeCommon

namespace Forever
namespace Engine
namespace StaticOctree

open Octree

/-- The `StaticSurface` record of `SColOctreeCell`. Pointers are ids (0 = null). -/
structure StaticSurfaceRecord where
  location : Iso4 := ⟨⟨Vec3.zero, Vec3.zero, Vec3.zero⟩, Vec3.zero⟩
  surface : Nat := 0
  tree : Nat := 0
  corpus : Nat := 0
  deriving DecidableEq, Repr, Inhabited

/-- `SColOctreeCell` with the payload `P` (`std::optional<StaticSurface>`). -/
structure StaticCell (P : Type) where
  subtreeEntryCount : Nat := 1
  bounds : BoxAligned := {}
  surface : Option P := none
  deriving Inhabited

namespace StaticCell

/-- `SColOctreeCell::Branch`. -/
def branch {P : Type} (bounds : BoxAligned) : StaticCell P := { bounds := bounds }

/-- `SColOctreeCell::Surface`. -/
def surfaceCell {P : Type} (bounds : BoxAligned) (payload : P) : StaticCell P :=
  { bounds := bounds, surface := some payload }

/-- `SColOctreeCell::SetBounds`. -/
def setBounds {P : Type} (c : StaticCell P) (bounds : BoxAligned) : StaticCell P :=
  { c with bounds := bounds }

/-- `SColOctreeCell::SetSubtreeEntryCount`. -/
def setSubtreeEntryCount {P : Type} (c : StaticCell P) (count : Nat) : StaticCell P :=
  { c with subtreeEntryCount := count }

/-- `SColOctreeCell::ContainsSurface`. -/
def containsSurface {P : Type} (c : StaticCell P) : Bool := c.surface.isSome

end StaticCell

/-- `ShouldSplit` of static_collision_octree.cpp (rejects `count <= 1` too). -/
def shouldSplit (bounds : BoxAligned) (count depth maxDepth minLeafCount : Nat)
    (volumeThreshold : B32) : Bool := Id.run do
  if count <= 1 || (maxDepth != 0 && depth >= maxDepth) ||
      (minLeafCount != 0 && count <= minLeafCount) then
    return false
  if volumeThreshold.gt (flit "1.0e-5") then
    let widthX := bounds.halfExtents.x * flit "2.0"
    let widthY := bounds.halfExtents.y * flit "2.0"
    let widthZ := bounds.halfExtents.z * flit "2.0"
    if (widthY * widthX * widthZ).lt volumeThreshold then
      return false
  let extentSquared :=
    bounds.halfExtents.x * bounds.halfExtents.x +
    bounds.halfExtents.y * bounds.halfExtents.y +
    bounds.halfExtents.z * bounds.halfExtents.z
  return !(extentSquared.eq f0)

/-- `GmOctree<Cell>::AppendInternal(bounds)`: pushes a branch and returns its index. -/
def appendInternal {P : Type} (cells : Array (StaticCell P)) (bounds : BoxAligned) :
    Nat × Array (StaticCell P) :=
  (cells.size, cells.push (StaticCell.branch bounds))

/-- `GmOctree<Cell>::AppendLeaf`: copies the cell and forces its subtree count to 1. -/
def appendLeaf {P : Type} (cells : Array (StaticCell P)) (source : StaticCell P) :
    Array (StaticCell P) :=
  cells.push { source with subtreeEntryCount := 1 }

def setBoundsAt {P : Type} (cells : Array (StaticCell P)) (index : Nat) (bounds : BoxAligned) :
    Array (StaticCell P) :=
  cells.modify index (fun c => c.setBounds bounds)

def setCountAt {P : Type} (cells : Array (StaticCell P)) (index : Nat) (count : Nat) :
    Array (StaticCell P) :=
  cells.modify index (fun c => c.setSubtreeEntryCount count)

/-- `GmOctree<Cell>::BuildBintreeRecurse`. -/
partial def buildBintreeRecurse {P : Type} (cells0 : Array (StaticCell P))
    (source : Array (StaticCell P)) (depth maxDepth minLeafCount : Nat)
    (volumeThreshold : B32) : Nat × Array (StaticCell P) := Id.run do
  if source.isEmpty then
    return (0, cells0)
  let spanB := spanBoundsOf (source.map (·.bounds))
  let mut cells := setBoundsAt cells0 (cells0.size - 1) spanB
  if !shouldSplit spanB source.size depth maxDepth minLeafCount volumeThreshold then
    for record in source do
      cells := appendLeaf cells record
    return (source.size + 1, cells)
  let axis := spanB.longestAxis
  let splitPlane := spanB.center.component axis
  let mut remaining := source
  let mut partitions : Array SpatialPartition :=
    source.map (fun record => partitionRelativeTo record.bounds axis splitPlane)
  let originalCount := remaining.size
  let mut emittedSpanCount := 1
  for partition in [SpatialPartition.below, SpatialPartition.above] do
    let (rem, parts, selected) := extractPartitionByTailRemove remaining partitions partition
    remaining := rem
    partitions := parts
    if selected.size == 1 then
      cells := appendLeaf cells selected[0]!
      emittedSpanCount := emittedSpanCount + 1
    else if selected.size > 1 then
      let (internalIndex, cells1) := appendInternal cells (spanBoundsOf (selected.map (·.bounds)))
      let (childCount, cells2) :=
        buildBintreeRecurse cells1 selected (depth + 1) maxDepth minLeafCount volumeThreshold
      cells := setCountAt cells2 internalIndex childCount
      emittedSpanCount := emittedSpanCount + childCount
  if remaining.size != originalCount && remaining.size > 1 then
    let (internalIndex, cells1) := appendInternal cells (spanBoundsOf (remaining.map (·.bounds)))
    let (childCount, cells2) :=
      buildBintreeRecurse cells1 remaining (depth + 1) maxDepth minLeafCount volumeThreshold
    cells := setCountAt cells2 internalIndex childCount
    emittedSpanCount := emittedSpanCount + childCount
  else
    for record in remaining do
      cells := appendLeaf cells record
    emittedSpanCount := emittedSpanCount + remaining.size
  return (emittedSpanCount, cells)

/-- `GmOctree<Cell>::BuildOctreeRecurse`. -/
partial def buildOctreeRecurse {P : Type} (cells0 : Array (StaticCell P))
    (source : Array (StaticCell P)) : Nat × Array (StaticCell P) := Id.run do
  if source.isEmpty then
    return (0, cells0)
  let spanB := spanBoundsOf (source.map (·.bounds))
  let mut cells := setBoundsAt cells0 (cells0.size - 1) spanB
  let mut memberships : Array OctantMembership :=
    (Array.range source.size).map (fun i => { sourceIndex := i })
  for octant in [0:8] do
    let childBounds := octantBounds spanB octant
    for sourceIndex in [0:source.size] do
      if (source[sourceIndex]!.bounds.testInter childBounds) then
        memberships := memberships.modify sourceIndex (fun m => m.set octant)
  let mut emittedSpanCount := 1
  for octant in [0:8] do
    let mut selected : Array (StaticCell P) := #[]
    let mut membershipIndex := 0
    while membershipIndex < memberships.size do
      let membership := memberships[membershipIndex]!
      if membership.count != 1 || !membership.test octant then
        membershipIndex := membershipIndex + 1
        continue
      selected := selected.push source[membership.sourceIndex]!
      memberships := memberships.set! membershipIndex memberships.back!
      memberships := memberships.pop
    if !selected.isEmpty then
      let (internalIndex, cells1) := appendInternal cells (octantBounds spanB octant)
      let (childCount, cells2) := buildOctreeRecurse cells1 selected
      cells := setCountAt cells2 internalIndex childCount
      emittedSpanCount := emittedSpanCount + childCount
  for membership in memberships do
    cells := appendLeaf cells source[membership.sourceIndex]!
    emittedSpanCount := emittedSpanCount + 1
  return (emittedSpanCount, cells)

/-- `GmOctree<Cell>::Build`. Clears, pushes a zero root, builds from `source` when
it is non-empty (bintree when `useBintree`), then sets the root count. -/
def build {P : Type} (source : Array (StaticCell P)) (useBintree : Bool) (maxDepth minLeafCount : Nat)
    (volumeThreshold : B32) : Array (StaticCell P) :=
  let root : Array (StaticCell P) := #[StaticCell.branch {}]
  let cells :=
    if source.isEmpty then root
    else if useBintree then
      (buildBintreeRecurse root source 0 maxDepth minLeafCount volumeThreshold).2
    else
      (buildOctreeRecurse root source).2
  setCountAt cells 0 cells.size

end StaticOctree
end Engine
end Forever
