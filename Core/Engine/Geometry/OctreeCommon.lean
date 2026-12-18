/-
  Helpers shared by the two octree builders (`GmOctree<SMeshOctreeCell>` in
  mesh_octree.cpp and `GmOctree<Cell>` in static_collision_octree.cpp). The C++
  files each keep an identical anonymous-namespace copy of these helpers; the
  port uses one copy and says so where the two C++ copies differ.
-/
import Core.Engine.Geometry.BoxOps

namespace Forever
namespace Engine
namespace Octree

/-- `SpatialPartition`. -/
inductive SpatialPartition
  | overlapping
  | below
  | above
  deriving DecidableEq, Inhabited

/-- `SpanBounds`: the union of the boxes, folded from the first one. The caller
guarantees a non-empty array (the C++ calls `front()`). -/
def spanBoundsOf (boxes : Array BoxAligned) : BoxAligned := Id.run do
  let mut bounds := boxes[0]!
  for index in [1:boxes.size] do
    bounds := bounds.union boxes[index]!
  return bounds

/-- `OctantBounds`: the child box of `octant` (bit 4 = +X, bit 2 = +Y, bit 1 = +Z). -/
def octantBounds (bounds : BoxAligned) (octant : Nat) : BoxAligned :=
  let c := bounds.center
  let h := bounds.halfExtents
  let minX := c.x - h.x
  let minY := c.y - h.y
  let minZ := c.z - h.z
  let maxX := c.x + h.x
  let maxY := c.y + h.y
  let maxZ := c.z + h.z
  let childMinX := if (octant &&& 4) != 0 then c.x else minX
  let childMaxX := if (octant &&& 4) != 0 then maxX else c.x
  let childMinY := if (octant &&& 2) != 0 then c.y else minY
  let childMaxY := if (octant &&& 2) != 0 then maxY else c.y
  let childMinZ := if (octant &&& 1) != 0 then c.z else minZ
  let childMaxZ := if (octant &&& 1) != 0 then maxZ else c.z
  { center := ⟨(childMinX + childMaxX) * flit "0.5",
               (childMinY + childMaxY) * flit "0.5",
               (childMinZ + childMaxZ) * flit "0.5"⟩,
    halfExtents := ⟨(childMaxX - childMinX) * flit "0.5",
                    (childMaxY - childMinY) * flit "0.5",
                    (childMaxZ - childMinZ) * flit "0.5"⟩ }

/-- `PartitionRelativeTo`: `Below` when the far face is at or below the plane,
`Above` when the near face is at or above it, otherwise `Overlapping`. -/
def partitionRelativeTo (bounds : BoxAligned) (axis : Axis) (splitPlane : B32) : SpatialPartition :=
  let center := bounds.center.component axis
  let halfExtent := bounds.halfExtents.component axis
  if (center + halfExtent).le splitPlane then .below
  else if (center - halfExtent).ge splitPlane then .above
  else .overlapping

/-- `ExtractPartitionByTailRemove`. Scans in index order; each matching entry is
appended to `selected` and replaced by the last entry (which is then scanned
at the same index). Returns `(remaining, partitions, selected)`. -/
def extractPartitionByTailRemove {α : Type} [Inhabited α] (remaining : Array α)
    (partitions : Array SpatialPartition) (selectedPartition : SpatialPartition) :
    Array α × Array SpatialPartition × Array α := Id.run do
  let mut rem := remaining
  let mut parts := partitions
  let mut selected : Array α := #[]
  let mut index := 0
  while index < rem.size do
    if parts[index]! != selectedPartition then
      index := index + 1
      continue
    selected := selected.push rem[index]!
    if index + 1 < rem.size then
      rem := rem.set! index rem.back!
      parts := parts.set! index parts.back!
    rem := rem.pop
    parts := parts.pop
  return (rem, parts, selected)

/-- `OctantMembership`: the set of octants (a bitset of 8) and the source index. -/
structure OctantMembership where
  octants : Nat := 0
  sourceIndex : Nat := 0
  deriving Inhabited

namespace OctantMembership

/-- `octants.count()`. -/
def count (m : OctantMembership) : Nat :=
  ((List.range 8).filter (fun i => m.octants.testBit i)).length

/-- `octants.test(octant)`. -/
def test (m : OctantMembership) (octant : Nat) : Bool := m.octants.testBit octant

/-- `octants.set(octant)`. -/
def set (m : OctantMembership) (octant : Nat) : OctantMembership :=
  { m with octants := m.octants ||| (1 <<< octant) }

end OctantMembership

end Octree
end Engine
end Forever
