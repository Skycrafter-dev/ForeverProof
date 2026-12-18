/-
  Port of ForeverValidator `engine/physics/geometry/surface_mesh_invariants.cpp`:
  the `GmSurfMesh` octree build, the geometry validation of `SetGeometry`, and the
  vertex edits that refresh the derived data.

  `GmSurfMesh::ComputePlane` and `RecomputeAllPlanes` are in Primitives.lean.
  Mutating methods return the new mesh. `SetGeometry` returns `(ok, mesh')`:
  on a failed index check the mesh is left unchanged, as in C++. The C++
  `try { } catch (std::bad_alloc)` is allocation handling and has no port.
  `GmSurf::UsesSphereContactBuffer` / `GetRollingRadius` and the bounding-box
  helpers of this file are in SurfaceDispatch.lean.
-/
import Core.Engine.Geometry.Primitives
import Core.Engine.Geometry.MeshOctree

namespace Forever
namespace Engine

/-- `kArchivedBoundsTolerance` = `1.0f / 1024.0f`. -/
def archivedBoundsTolerance : B32 := f1 / flit "1024.0"

/-- `HasValidBounds`: finite centre and half extents, non-negative half extents. -/
def hasValidBounds (b : BoxAligned) : Bool :=
  b.center.x.isFinite && b.center.y.isFinite && b.center.z.isFinite &&
  b.halfExtents.x.isFinite && b.halfExtents.y.isFinite && b.halfExtents.z.isFinite &&
  b.halfExtents.x.ge f0 && b.halfExtents.y.ge f0 && b.halfExtents.z.ge f0

/-- `BoundsContainsPoint`: the point lies within the box grown by the tolerance. -/
def boundsContainsPoint (bounds : BoxAligned) (point : Vec3) : Bool :=
  let tol := archivedBoundsTolerance
  point.x.ge (bounds.center.x - bounds.halfExtents.x - tol) &&
  point.x.le (bounds.center.x + bounds.halfExtents.x + tol) &&
  point.y.ge (bounds.center.y - bounds.halfExtents.y - tol) &&
  point.y.le (bounds.center.y + bounds.halfExtents.y + tol) &&
  point.z.ge (bounds.center.z - bounds.halfExtents.z - tol) &&
  point.z.le (bounds.center.z + bounds.halfExtents.z + tol)

/-- `BoundsContainsBounds`: `inner` lies within `outer` grown by the tolerance. -/
def boundsContainsBounds (outer inner : BoxAligned) : Bool :=
  let tol := archivedBoundsTolerance
  (inner.center.x - inner.halfExtents.x).ge (outer.center.x - outer.halfExtents.x - tol) &&
  (inner.center.x + inner.halfExtents.x).le (outer.center.x + outer.halfExtents.x + tol) &&
  (inner.center.y - inner.halfExtents.y).ge (outer.center.y - outer.halfExtents.y - tol) &&
  (inner.center.y + inner.halfExtents.y).le (outer.center.y + outer.halfExtents.y + tol) &&
  (inner.center.z - inner.halfExtents.z).ge (outer.center.z - outer.halfExtents.z - tol) &&
  (inner.center.z + inner.halfExtents.z).le (outer.center.z + outer.halfExtents.z + tol)

/-- `ValidateOctreeNode`. `referenced` marks the triangles already used (the C++
`std::vector<bool>&`); it is threaded through the result. Returns `(valid, referenced')`.
Recursion depth follows the tree, so the function is `partial`. -/
partial def validateOctreeNode (cells : Array OctreeCell) (vertices : Array Vec3)
    (triangles : Array MeshTriangle) (nodeIndex containingEnd : Nat) (referenced : Array Bool) :
    Bool × Array Bool :=
  if nodeIndex >= containingEnd || nodeIndex >= cells.size then
    (false, referenced)
  else
    let cell := cells[nodeIndex]!
    let subtreeEntryCount := cell.subtreeEntryCount
    if subtreeEntryCount == 0 || subtreeEntryCount > containingEnd - nodeIndex ||
        subtreeEntryCount > cells.size - nodeIndex || !hasValidBounds cell.bounds then
      (false, referenced)
    else if cell.containsTriangle then
      let triangleIndex := cell.triangleIndexValue
      if subtreeEntryCount != 1 || triangleIndex >= triangles.size ||
          referenced[triangleIndex]! then
        (false, referenced)
      else
        let triangle := triangles[triangleIndex]!
        if !(triangle.vertexIndex.all (fun vertexIndex =>
            boundsContainsPoint cell.bounds (vertices[vertexIndex]!))) then
          (false, referenced)
        else
          (true, referenced.set! triangleIndex true)
    else if subtreeEntryCount == 1 then
      (false, referenced)
    else
      let subtreeEnd := nodeIndex + subtreeEntryCount
      let rec loop (childIndex : Nat) (refs : Array Bool) (fuel : Nat) : Bool × Array Bool :=
        match fuel with
        | 0 => (false, refs)
        | fuel + 1 =>
          if childIndex < subtreeEnd then
            if !boundsContainsBounds cell.bounds cells[childIndex]!.bounds then
              (false, refs)
            else
              let (ok, refs') := validateOctreeNode cells vertices triangles childIndex subtreeEnd refs
              if !ok then
                (false, refs')
              else
                loop (childIndex + cells[childIndex]!.subtreeEntryCount) refs' fuel
          else
            (childIndex == subtreeEnd, refs)
      loop (nodeIndex + 1) referenced (cells.size + 1)

/-- `ValidateArchivedOctree`: a stored octree is accepted only if it is a valid
tree over the triangles that references every triangle exactly once. -/
def validateArchivedOctree (cells : Array OctreeCell) (vertices : Array Vec3)
    (triangles : Array MeshTriangle) : Bool :=
  if triangles.isEmpty then
    cells.isEmpty
  else if cells.isEmpty || cells[0]!.containsTriangle ||
      cells[0]!.subtreeEntryCount != cells.size then
    false
  else
    let (ok, referenced) := validateOctreeNode cells vertices triangles 0 cells.size
      (Array.replicate triangles.size false)
    ok && referenced.all (fun r => r)

/-- `ValidateTriangleIndices`: every triangle corner indexes an existing vertex. -/
def validateTriangleIndices (vertices : Array Vec3) (triangles : Array MeshTriangle) : Bool :=
  triangles.all (fun triangle => triangle.vertexIndex.all (fun vertexIndex => vertexIndex < vertices.size))

/-- `BuildTriangleCell`: the box of a triangle's corners (min and max per axis,
folded from the first corner), as a leaf cell of the triangle. -/
def buildTriangleCell (mesh : Mesh) (triangle : MeshTriangle) (triangleIndex : Nat) : OctreeCell :=
  let vertex0 := mesh.vertex (triangle.vertexIndex[0]!)
  let extent := Id.run do
    let mut mn := vertex0
    let mut mx := vertex0
    for vertexSlot in [1:3] do
      let vertex := mesh.vertex (triangle.vertexIndex[vertexSlot]!)
      if vertex.x.lt mn.x then mn := { mn with x := vertex.x }
      if vertex.y.lt mn.y then mn := { mn with y := vertex.y }
      if vertex.z.lt mn.z then mn := { mn with z := vertex.z }
      if mx.x.lt vertex.x then mx := { mx with x := vertex.x }
      if mx.y.lt vertex.y then mx := { mx with y := vertex.y }
      if mx.z.lt vertex.z then mx := { mx with z := vertex.z }
    return (mn, mx)
  let (mn, mx) := extent
  let bounds : BoxAligned :=
    { center := ⟨(mx.x + mn.x) * flit "0.5", (mx.y + mn.y) * flit "0.5", (mx.z + mn.z) * flit "0.5"⟩,
      halfExtents := ⟨(mx.x - mn.x) * flit "0.5", (mx.y - mn.y) * flit "0.5",
                      (mx.z - mn.z) * flit "0.5"⟩ }
  OctreeCell.leaf bounds triangleIndex

/-- `GmSurfMesh::BuildOctree`: a bintree over the triangle leaves, no depth or
leaf-count limit, no volume threshold. An empty mesh gets no cells. -/
def buildOctree (m : Mesh) : Mesh :=
  let triangleCount := m.triangleCount
  if triangleCount == 0 then
    { m with octreeCells := #[] }
  else
    let sourceCells : Array OctreeCell := (Array.range triangleCount).map (fun triangleIndex =>
      buildTriangleCell m (m.triangles[triangleIndex]!) triangleIndex)
    { m with octreeCells := MeshOctree.build sourceCells true 0 0 (f0) }

/-- Where the plane data of a new geometry comes from (`PlaneSource`). -/
inductive PlaneSource
  | generated
  | archived
  deriving DecidableEq, Inhabited

/-- `GmSurfMesh::SetGeometry`. The candidate mesh gets the planes (generated
source only), and the archived octree if it validates, otherwise a fresh octree.
Returns `(ok, mesh')`; `ok` is false (and the mesh unchanged) when a triangle
corner indexes a missing vertex. -/
def setGeometry (self : Mesh) (vertices : Array Vec3) (triangles : Array MeshTriangle)
    (meshOctreeCells : Array OctreeCell) (planeSource : PlaneSource) : Bool × Mesh :=
  if !validateTriangleIndices vertices triangles then
    (false, self)
  else
    let candidate0 : Mesh := { vertices := vertices, triangles := triangles, octreeCells := #[] }
    let candidate1 :=
      if planeSource == PlaneSource.generated then candidate0.recomputeAllPlanes else candidate0
    let candidate2 : Mesh :=
      if candidate1.triangles.isEmpty then
        { candidate1 with octreeCells := #[] }
      else if validateArchivedOctree meshOctreeCells candidate1.vertices candidate1.triangles then
        { candidate1 with octreeCells := meshOctreeCells }
      else
        buildOctree candidate1
    (true, candidate2)

/-- `GmSurfMesh::ClearGeometry`. -/
def clearGeometry (_self : Mesh) : Mesh := {}

/-- `GmSurfMesh::RefreshDerivedGeometry`: recompute planes, then rebuild the octree. -/
def refreshDerivedGeometry (m : Mesh) : Mesh := buildOctree m.recomputeAllPlanes

/-- `GmSurfMesh::TranslateVerticesAbove`: vertices strictly above the threshold move by
`yDelta`; the derived geometry is refreshed. -/
def translateVerticesAbove (m : Mesh) (yThreshold yDelta : B32) : Mesh :=
  let vertices := m.vertices.map (fun vertex =>
    if vertex.y.gt yThreshold then { vertex with y := vertex.y + yDelta } else vertex)
  refreshDerivedGeometry { m with vertices := vertices }

/-- `GmSurfMesh::TransformByNOMat`: every vertex is transformed by the isometry;
the derived geometry is refreshed. -/
def transformByNOMat (m : Mesh) (transform : Iso4) : Mesh :=
  let vertices := m.vertices.map (fun vertex => vertex.multIso4 transform)
  refreshDerivedGeometry { m with vertices := vertices }

end Engine
end Forever
