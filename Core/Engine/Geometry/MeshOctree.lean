/-
  Port of ForeverValidator `engine/physics/geometry/mesh_octree.cpp`:
  `GmOctree<SMeshOctreeCell>` (the triangle-mesh octree/bintree builder) and the
  `SMeshOctreeCell` constructors and accessors.

  The C++ builder mutates the `cells` vector and returns the emitted span count.
  Here each recursive builder takes the current cells and returns
  `(emittedSpanCount, cells')`. Recursion depth is data-dependent (the tree
  depth), so the recursive builders are `partial`.
-/
import Core.Engine.Geometry.OctreeCommon

namespace Forever
namespace Engine
namespace MeshOctree

open Octree

/-- `ShouldSplit` of mesh_octree.cpp (no `count <= 1` guard, unlike the static
octree's copy). -/
def shouldSplit (bounds : BoxAligned) (sourceCount depth maxDepth minLeafCount : Nat)
    (volumeThreshold : B32) : Bool := Id.run do
  if maxDepth != 0 && depth >= maxDepth then
    return false
  if minLeafCount != 0 && sourceCount <= minLeafCount then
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

/-- `GmOctree<SMeshOctreeCell>::AppendInternal`: pushes a placeholder branch
(bounds centre 0, half extents -1) and returns its index. -/
def appendInternal (cells : Array OctreeCell) : Nat × Array OctreeCell :=
  (cells.size,
   cells.push (OctreeCell.branch ⟨⟨f0, f0, f0⟩, ⟨flit "-1.0", flit "-1.0", flit "-1.0"⟩⟩))

/-- `GmOctree<SMeshOctreeCell>::AppendLeaf`: pushes `Triangle(source.Bounds(), source.TriangleIndex())`. -/
def appendLeaf (cells : Array OctreeCell) (source : OctreeCell) : Array OctreeCell :=
  cells.push (OctreeCell.leaf source.bounds source.triangleIndexValue)

/-- `cells[index].SetBounds(bounds)` on an existing index. -/
def setBoundsAt (cells : Array OctreeCell) (index : Nat) (bounds : BoxAligned) : Array OctreeCell :=
  cells.modify index (fun c => c.setBounds bounds)

/-- `cells[index].SetSubtreeEntryCount(count)` on an existing index. -/
def setCountAt (cells : Array OctreeCell) (index : Nat) (count : Nat) : Array OctreeCell :=
  cells.modify index (fun c => c.setSubtreeEntryCount count)

/-- `GmOctree<SMeshOctreeCell>::BuildOctreeNodes`. -/
partial def buildOctreeNodes (cells0 : Array OctreeCell) (sourceCells : Array OctreeCell) :
    Nat × Array OctreeCell := Id.run do
  if sourceCells.isEmpty then
    return (0, cells0)
  let mut cells := cells0
  let spanB := spanBoundsOf (sourceCells.map (·.bounds))
  if !cells.isEmpty then
    cells := setBoundsAt cells (cells.size - 1) spanB
  let mut memberships : Array OctantMembership :=
    (Array.range sourceCells.size).map (fun i => { sourceIndex := i })
  for octant in [0:8] do
    let childBounds := octantBounds spanB octant
    for sourceIndex in [0:sourceCells.size] do
      if (sourceCells[sourceIndex]!.bounds.testInter childBounds) then
        memberships := memberships.modify sourceIndex (fun m => m.set octant)
  let mut emittedSpanCount := 1
  for octant in [0:8] do
    let mut selected : Array OctreeCell := #[]
    let mut membershipIndex := 0
    while membershipIndex < memberships.size do
      let membership := memberships[membershipIndex]!
      if membership.count != 1 || !membership.test octant then
        membershipIndex := membershipIndex + 1
        continue
      selected := selected.push sourceCells[membership.sourceIndex]!
      if membershipIndex + 1 < memberships.size then
        memberships := memberships.set! membershipIndex memberships.back!
      memberships := memberships.pop
    if !selected.isEmpty then
      let (internalIndex, cells1) := appendInternal cells
      let (childCount, cells2) := buildOctreeNodes cells1 selected
      cells := setCountAt cells2 internalIndex childCount
      emittedSpanCount := emittedSpanCount + childCount
  for membership in memberships do
    cells := appendLeaf cells sourceCells[membership.sourceIndex]!
    emittedSpanCount := emittedSpanCount + 1
  return (emittedSpanCount, cells)

/-- `GmOctree<SMeshOctreeCell>::BuildOctreeRecurse(sourceCount, sourceCells)`
(the C++ copies the source range; the port takes the array). -/
def buildOctreeRecurse (cells : Array OctreeCell) (sourceCells : Array OctreeCell) :
    Nat × Array OctreeCell :=
  buildOctreeNodes cells sourceCells

/-- `GmOctree<SMeshOctreeCell>::BuildBintreeNodes`. -/
partial def buildBintreeNodes (cells0 : Array OctreeCell) (sourceCells : Array OctreeCell)
    (depth maxDepth minLeafCount : Nat) (volumeThreshold : B32) :
    Nat × Array OctreeCell := Id.run do
  if sourceCells.isEmpty then
    return (0, cells0)
  let mut cells := cells0
  let spanB := spanBoundsOf (sourceCells.map (·.bounds))
  if !cells.isEmpty then
    cells := setBoundsAt cells (cells.size - 1) spanB
  if !shouldSplit spanB sourceCells.size depth maxDepth minLeafCount volumeThreshold then
    for source in sourceCells do
      cells := appendLeaf cells source
    return (sourceCells.size + 1, cells)
  let axis := spanB.longestAxis
  let splitPlane := spanB.center.component axis
  let mut remainingCells := sourceCells
  let mut remainingPartitions : Array SpatialPartition :=
    sourceCells.map (fun source => partitionRelativeTo source.bounds axis splitPlane)
  let originalCount := remainingCells.size
  let mut emittedSpanCount := 1
  for partition in [SpatialPartition.below, SpatialPartition.above] do
    let (rem, parts, selected) :=
      extractPartitionByTailRemove remainingCells remainingPartitions partition
    remainingCells := rem
    remainingPartitions := parts
    if selected.size == 1 then
      cells := appendLeaf cells selected[0]!
      emittedSpanCount := emittedSpanCount + 1
    else if selected.size > 1 then
      let (internalIndex, cells1) := appendInternal cells
      let (childCount, cells2) :=
        buildBintreeNodes cells1 selected (depth + 1) maxDepth minLeafCount volumeThreshold
      cells := setCountAt cells2 internalIndex childCount
      emittedSpanCount := emittedSpanCount + childCount
  if remainingCells.size != originalCount && remainingCells.size > 1 then
    let (internalIndex, cells1) := appendInternal cells
    let (childCount, cells2) :=
      buildBintreeNodes cells1 remainingCells (depth + 1) maxDepth minLeafCount volumeThreshold
    cells := setCountAt cells2 internalIndex childCount
    emittedSpanCount := emittedSpanCount + childCount
  else
    for source in remainingCells do
      cells := appendLeaf cells source
    emittedSpanCount := emittedSpanCount + remainingCells.size
  return (emittedSpanCount, cells)

/-- `GmOctree<SMeshOctreeCell>::BuildBintreeRecurse`. -/
partial def buildBintreeRecurse (cells : Array OctreeCell) (sourceCells : Array OctreeCell)
    (depth maxDepth minLeafCount : Nat) (volumeThreshold : B32) : Nat × Array OctreeCell :=
  buildBintreeNodes cells sourceCells depth maxDepth minLeafCount volumeThreshold

/-- `GmOctree<SMeshOctreeCell>::Build`. Clears the cells, appends the root, builds
from `sourceCells` (bintree when `useBintree`, otherwise octree), and sets the
root's subtree count to the total number of cells. -/
def build (sourceCells : Array OctreeCell) (useBintree : Bool) (maxDepth minLeafCount : Nat)
    (volumeThreshold : B32) : Array OctreeCell :=
  let (_, root) := appendInternal #[]
  let (_, cells) :=
    if useBintree then
      buildBintreeNodes root sourceCells 0 maxDepth minLeafCount volumeThreshold
    else
      buildOctreeNodes root sourceCells
  setCountAt cells 0 cells.size

/-- `GmOctree<SMeshOctreeCell>::Cells` and `TakeCells` (the vector is returned as is). -/
def cells (c : Array OctreeCell) : Array OctreeCell := c

end MeshOctree
end Engine
end Forever
