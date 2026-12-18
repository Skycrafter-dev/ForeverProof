/-
  Port of ForeverValidator `engine/physics/geometry/surface_geometry_primitives.cpp`
  (box/segment tests, polygon normals, Iso4 helpers for surfaces, GmSurfMesh
  accessors, GmBoxAligned SAT tests, contact finalisation).

  Two helpers that the module needs but that live in other C++ files are ported
  here as well, because the ported functions call them:
  * `GmSurfMesh::ComputePlane` (surface_mesh_invariants.cpp), used by
    `RecomputeAllPlanes`;
  * `GmSurfMesh::ClipSegment3` (mesh_collision_queries.cpp), the mesh branch of
    `GmSurf::ClipSegment3`.

  Mutating C++ methods become functions returning the new value. Reference-
  returning accessors (`MutableVertex`, `MutableTriangle`) become functions
  that return the mesh with the element assigned.
-/
import Core.Engine.Geometry.Surface
import Core.Engine.Gm.GeometryHelpers

namespace Forever
namespace Engine

/-- `std::fabs` on a surface coordinate (`surfCollisionAbsFloat`). -/
def surfCollisionAbsFloat (value : B32) : B32 := fabsf value

namespace Iso4
/-- `GmIso4::Element(row, column)`, forwarding to the rotation. -/
def element (self : Iso4) (row column : Axis) : B32 := self.rotation.element row column
end Iso4

/-! ### GmBoxAligned -/

namespace BoxAligned

/-- `GmBoxAligned::FromCenterHalfExtents`. -/
def fromCenterHalfExtents (center halfExtents : Vec3) : BoxAligned := ⟨center, halfExtents⟩

/-- `GmBoxAligned::Center`. -/
def getCenter (self : BoxAligned) : Vec3 := self.center

/-- `GmBoxAligned::HalfExtents`. -/
def getHalfExtents (self : BoxAligned) : Vec3 := self.halfExtents

/-- `GmBoxAligned::ClampScalarForGmSurf`. -/
def clampScalarForGmSurf (value minValue maxValue : B32) : B32 :=
  if value.gt maxValue then maxValue
  else if value.lt minValue then minValue
  else value

/-- `GmBoxAligned::SatAxisOverlapsForGmSurf`: `!(radius < |distance|)`. -/
def satAxisOverlapsForGmSurf (distance radius : B32) : Bool :=
  !(radius.lt (surfCollisionAbsFloat distance))

/-- `GmBoxAligned::TestInterSegmentMiddleVector`. -/
def testInterSegmentMiddleVector (self : BoxAligned) (middle delta : Vec3) : Bool :=
  let distance := self.center.opSub middle
  let extent : Vec3 := ⟨fabsf delta.x, fabsf delta.y, fabsf delta.z⟩
  let h := self.halfExtents
  if (extent.x * flit "0.5" + h.x).lt (fabsf distance.x) ||
      (extent.y * flit "0.5" + h.y).lt (fabsf distance.y) ||
      (extent.z * flit "0.5" + h.z).lt (fabsf distance.z) then
    false
  else
    (fabsf (delta.z * distance.y - delta.y * distance.z)).le
        (extent.y * h.z + h.y * extent.z) &&
    (fabsf (distance.z * delta.x - delta.z * distance.x)).le
        (extent.z * h.x + extent.x * h.z) &&
    (fabsf (distance.x * delta.y - distance.y * delta.x)).le
        (extent.x * h.y + extent.y * h.x)

/-- `GmBoxAligned::TestInterSegment`. -/
def testInterSegment (self : BoxAligned) (start stop : Vec3) : Bool :=
  let middle : Vec3 :=
    ⟨(start.x + stop.x) * flit "0.5",
     (start.y + stop.y) * flit "0.5",
     (start.z + stop.z) * flit "0.5"⟩
  self.testInterSegmentMiddleVector middle (stop.opSub start)

/-- `GmBoxAligned::OverlapsOrientedRelativeTo`. -/
def overlapsOrientedRelativeTo (self rhs : BoxAligned) (rhsToSelf : Iso4)
    (absRhsToSelfRotation : Mat3) : Bool :=
  -- `TransformPointForGmSurf` is `point.Mult(*this)`, i.e. `multIso4`.
  let centerBInA := rhs.center.multIso4 rhsToSelf
  let delta := centerBInA.subtractForCollision self.center
  let axes : List Axis := [.X, .Y, .Z]
  -- Loop 1: this box's axes.
  let ok1 := axes.all fun axis =>
    let radius :=
      self.halfExtents.component axis +
        absRhsToSelfRotation.element axis .X * rhs.halfExtents.x +
        absRhsToSelfRotation.element axis .Y * rhs.halfExtents.y +
        absRhsToSelfRotation.element axis .Z * rhs.halfExtents.z
    satAxisOverlapsForGmSurf (delta.component axis) radius
  -- Loop 2: rhs box's axes.
  let ok2 := axes.all fun axis =>
    let distance :=
      rhsToSelf.element .X axis * delta.x +
        rhsToSelf.element .Y axis * delta.y +
        rhsToSelf.element .Z axis * delta.z
    let radius :=
      rhs.halfExtents.component axis +
        absRhsToSelfRotation.element .X axis * self.halfExtents.x +
        absRhsToSelfRotation.element .Y axis * self.halfExtents.y +
        absRhsToSelfRotation.element .Z axis * self.halfExtents.z
    satAxisOverlapsForGmSurf distance radius
  -- Loop 3: cross products of edge axes. `a` and `b` range over the cycles
  -- (axis, next, other) = (k, k+1, k+2) mod 3.
  let ok3 := axes.all fun aAxis => axes.all fun bAxis =>
    let aNext := aAxis.nextAxis
    let aOther := aAxis.otherAxis
    let bNext := bAxis.nextAxis
    let bOther := bAxis.otherAxis
    let distance :=
      delta.component aOther * rhsToSelf.element aNext bAxis -
        delta.component aNext * rhsToSelf.element aOther bAxis
    let radius :=
      self.halfExtents.component aNext * absRhsToSelfRotation.element aOther bAxis +
        self.halfExtents.component aOther * absRhsToSelfRotation.element aNext bAxis +
        rhs.halfExtents.component bNext * absRhsToSelfRotation.element aAxis bOther +
        rhs.halfExtents.component bOther * absRhsToSelfRotation.element aAxis bNext
    satAxisOverlapsForGmSurf distance radius
  ok1 && ok2 && ok3

/-- `GmBoxAligned::TriangleAxisOverlapsForGmSurf`. -/
def triangleAxisOverlapsForGmSurf (self : BoxAligned) (v0 v1 v2 axis : Vec3) : Bool :=
  let p0 := v0.dot axis
  let p1 := v1.dot axis
  let p2 := v2.dot axis
  let projections : Vec3 := ⟨p0, p1, p2⟩
  let minP := projections.minComponentForGmSurf
  let maxP := projections.maxComponentForGmSurf
  let radius :=
    self.halfExtents.x * fabsf axis.x +
      self.halfExtents.y * fabsf axis.y +
      self.halfExtents.z * fabsf axis.z
  !(radius.lt minP) && !(maxP.lt (-radius))

/-- `GmBoxAligned::TrianglePlaneOverlapsForGmSurf`. -/
def trianglePlaneOverlapsForGmSurf (self : BoxAligned) (v0 normal : Vec3) : Bool :=
  let planeOffset := -(normal.dot v0)
  let h := self.halfExtents
  -- For each axis: `!(0 < n)` gives (min, max) = (-h, h); otherwise (h, -h).
  let vminX := if !(f0.lt normal.x) then -h.x else h.x
  let vmaxX := if !(f0.lt normal.x) then h.x else -h.x
  let vminY := if !(f0.lt normal.y) then -h.y else h.y
  let vmaxY := if !(f0.lt normal.y) then h.y else -h.y
  let vminZ := if !(f0.lt normal.z) then -h.z else h.z
  let vmaxZ := if !(f0.lt normal.z) then h.z else -h.z
  let vmin : Vec3 := ⟨vminX, vminY, vminZ⟩
  let vmax : Vec3 := ⟨vmaxX, vmaxY, vmaxZ⟩
  !(f0.lt (vmax.dot normal + planeOffset)) && (f0.le (vmin.dot normal + planeOffset))

/-- `GmBoxAligned::OverlapsTriangleInLocalSpaceForGmSurf`. -/
def overlapsTriangleInLocalSpaceForGmSurf (self : BoxAligned) (v0 v1 v2 : Vec3) : Bool :=
  let h := self.halfExtents
  let triangleX : Vec3 := ⟨v0.x, v1.x, v2.x⟩
  let minX := triangleX.minComponentForGmSurf
  let maxX := triangleX.maxComponentForGmSurf
  let triangleY : Vec3 := ⟨v0.y, v1.y, v2.y⟩
  let minY := triangleY.minComponentForGmSurf
  let maxY := triangleY.maxComponentForGmSurf
  let triangleZ : Vec3 := ⟨v0.z, v1.z, v2.z⟩
  let minZ := triangleZ.minComponentForGmSurf
  let maxZ := triangleZ.maxComponentForGmSurf
  if h.x.lt minX || maxX.lt (-h.x) then false
  else if h.y.lt minY || maxY.lt (-h.y) then false
  else if h.z.lt minZ || maxZ.lt (-h.z) then false
  else
    let edge01 := v1.subtractForCollision v0
    let edge12 := v2.subtractForCollision v1
    let edge20 := v0.subtractForCollision v2
    let normal := edge01.cross edge12
    if !self.trianglePlaneOverlapsForGmSurf v0 normal then false
    else
      let boxAxes : List Vec3 := [⟨f1, f0, f0⟩, ⟨f0, f1, f0⟩, ⟨f0, f0, f1⟩]
      [edge01, edge12, edge20].all fun edge =>
        boxAxes.all fun boxAxis =>
          self.triangleAxisOverlapsForGmSurf v0 v1 v2 (edge.cross boxAxis)

end BoxAligned

/-! ### GmIso4 surface helpers -/

namespace Iso4

/-- `GmIso4::TranslationForGmSurf`. -/
def translationForGmSurf (self : Iso4) : Vec3 := self.translation

/-- `GmIso4::TransformPointForGmSurf`: `point.Mult(*this)`. -/
def transformPointForGmSurf (self : Iso4) (point : Vec3) : Vec3 := point.multIso4 self

/-- `GmIso4::SetMultPointForGmSurf`. -/
def setMultPointForGmSurf (self : Iso4) (point : Vec3) : Vec3 := point.setMultIso4 self

/-- `GmIso4::InverseRotateTranslatedPointForGmSurf`. -/
def inverseRotateTranslatedPointForGmSurf (self : Iso4) (point : Vec3) : Vec3 :=
  (point.subtractForCollision self.translationForGmSurf).multTransposeMat3 self.rotation

/-- `GmIso4::ScaleRowsForGmSurf`: multiplies row `r` of the rotation and the
translation component `r` by `rowScale.r`, keeping the C++ operand order for each
product (`rowScale * e` for the first column of a row, `e * rowScale` otherwise). -/
def scaleRowsForGmSurf (self : Iso4) (rowScale : Vec3) : Iso4 :=
  let rs := rowScale
  let bX := self.rotation.basisX
  let bY := self.rotation.basisY
  let bZ := self.rotation.basisZ
  let t := self.translation
  { rotation :=
      { basisX := ⟨rs.x * bX.x, rs.y * bX.y, rs.z * bX.z⟩,
        basisY := ⟨bY.x * rs.x, bY.y * rs.y, bY.z * rs.z⟩,
        basisZ := ⟨rs.x * bZ.x, rs.y * bZ.y, rs.z * bZ.z⟩ },
    translation := ⟨t.x * rs.x, t.y * rs.y, t.z * rs.z⟩ }

end Iso4

/-! ### Polygon and LocatedGmSurf -/

namespace Polygon

/-- `GmSurfPolygon::ComputeNormalFromVertices`. Writes only `normal`. -/
def computeNormalFromVertices (self : Polygon) : Polygon :=
  let v := self.vertices
  let edge10x := v[1]!.x - v[0]!.x
  let edge10y := v[1]!.y - v[0]!.y
  let edge10z := v[1]!.z - v[0]!.z
  let edge20x := v[2]!.x - v[0]!.x
  let edge20y := v[2]!.y - v[0]!.y
  let edge20z := v[2]!.z - v[0]!.z
  let nx := edge20z * edge10y - edge20y * edge10z
  let ny := edge10z * edge20x - edge20z * edge10x
  let nz := edge10x * edge20y - edge20x * edge10y
  let lengthSq := (ny * ny + nx * nx) + nz * nz
  if !(PhysicsTolerance.surfaceDirectionLengthSquared.le lengthSq) then
    { self with normal := ⟨f1, f0, f0⟩ }
  else
    let length := sqrtf lengthSq
    let invLength := f1 / length
    { self with normal := ⟨invLength * nx, ny * invLength, invLength * nz⟩ }

end Polygon

namespace Collision

/-- `GmCollision::FinalizePolygonCollisionForGmSurf`. -/
def finalizePolygonCollisionForGmSurf (c : Collision) (polygon : Located)
    (transformContactPoint : Bool) : Collision :=
  if !polygon.enabled then c
  else
    let c := if transformContactPoint then
        { c with contactPoint := c.contactPoint.multIso4 polygon.iso }
      else c
    let polygonRotation := polygon.iso.rotation
    { c with
      impulseNormal := c.impulseNormal.multMat3 polygonRotation,
      separation := c.separation.multMat3 polygonRotation }

/-- `GmCollision::FinishPolygonMaterialsForGmSurf`. -/
def finishPolygonMaterialsForGmSurf (c : Collision) (sphere polygon : Located) : Collision :=
  { c with localMaterialA := sphere.localMaterial, localMaterialB := polygon.localMaterial }

end Collision

/-! ### GmSurfMesh accessors and mesh helpers -/

namespace Mesh

def vertexCount (m : Mesh) : Nat := m.vertices.size
def triangleCount (m : Mesh) : Nat := m.triangles.size
def octreeCellCount (m : Mesh) : Nat := m.octreeCells.size

/-- `GmSurfMesh::Vertex`. -/
def vertex (m : Mesh) (index : Nat) : Vec3 := m.vertices[index]!

/-- `GmSurfMesh::Triangle`. -/
def triangle (m : Mesh) (index : Nat) : MeshTriangle := m.triangles[index]!

/-- `GmSurfMesh::OctreeCell`. -/
def octreeCell (m : Mesh) (index : Nat) : OctreeCell := m.octreeCells[index]!

/-- `GmSurfMesh::MutableVertex(index) = value`. -/
def mutableVertex (m : Mesh) (index : Nat) (value : Vec3) : Mesh :=
  { m with vertices := m.vertices.set! index value }

/-- `GmSurfMesh::MutableTriangle(index) = value`. -/
def mutableTriangle (m : Mesh) (index : Nat) (value : MeshTriangle) : Mesh :=
  { m with triangles := m.triangles.set! index value }

/-- `GmSurfMesh::ComputePlane` (surface_mesh_invariants.cpp). -/
def computePlane (m : Mesh) (triangleIndex : Nat) : Mesh :=
  let t := m.triangle triangleIndex
  let vertex0 := m.vertex (t.vertexIndex[0]!)
  let edge10 := GmMath.subtract (m.vertex (t.vertexIndex[1]!)) vertex0
  let edge20 := GmMath.subtract (m.vertex (t.vertexIndex[2]!)) vertex0
  let normalSeed := GmMath.cross edge10 edge20
  let normal := GmMath.normalizeOr normalSeed normalSeed PhysicsTolerance.surfaceDirectionLengthSquared
  let planeDistance :=
    (-normal.x * vertex0.x - normal.y * vertex0.y) - normal.z * vertex0.z
  m.mutableTriangle triangleIndex { t with normal := normal, planeDistance := planeDistance }

/-- `GmSurfMesh::RecomputeAllPlanes`. -/
def recomputeAllPlanes (m : Mesh) : Mesh := Id.run do
  let mut result := m
  for triangleIndex in [0:m.triangleCount] do
    result := result.computePlane triangleIndex
  return result

/-- `GmSurfMesh::ClipSegment3` (mesh_collision_queries.cpp). Returns the
`bool` result together with the two out-parameters (`ratio`, `material`);
the C++ writes `ratio` unconditionally and `material` only on success. -/
def clipSegment3 (m : Mesh) (start delta : Vec3) (material0 : LocalMaterial) :
    Bool × B32 × LocalMaterial := Id.run do
  let mut ratio : B32 := flit "2.0"
  let middle : Vec3 :=
    ⟨start.x + delta.x * flit "0.5",
     start.y + delta.y * flit "0.5",
     start.z + delta.z * flit "0.5"⟩
  let mut nearestMaterial : LocalMaterial := {}
  let mut cellIndex := 1
  while cellIndex < m.octreeCellCount do
    let cell := m.octreeCell cellIndex
    if !cell.containsTriangle then
      cellIndex := cellIndex +
        (if cell.bounds.testInterSegmentMiddleVector middle delta then 1
         else cell.subtreeEntryCount)
      continue
    cellIndex := cellIndex + 1
    let triangle := m.triangle cell.triangleIndexValue
    let normal := triangle.normal
    let planeDistance :=
      normal.y * start.y + normal.x * start.x + normal.z * start.z + triangle.planeDistance
    let approach := -(delta.y * normal.y + normal.x * delta.x + normal.z * delta.z)
    if planeDistance.lt f0 || approach.lt planeDistance ||
        (fabsf planeDistance * flit "1.0e-5").ge (fabsf approach) then
      continue
    let intersection := planeDistance / approach
    if ratio.lt intersection then
      continue
    let point : Vec3 :=
      ⟨start.x + delta.x * intersection,
       start.y + delta.y * intersection,
       start.z + delta.z * intersection⟩
    let origin := m.vertex (triangle.vertexIndex[0]!)
    let first := (m.vertex (triangle.vertexIndex[1]!)).opSub origin
    let second := (m.vertex (triangle.vertexIndex[2]!)).opSub origin
    let offset := point.opSub origin
    let dominant0 : Axis :=
      if (fabsf normal.x).lt (fabsf normal.y) then .Y else .X
    let dominant : Axis :=
      if (fabsf (normal.component dominant0)).lt (fabsf normal.z) then .Z else dominant0
    let next := dominant.nextAxis
    let other := dominant.otherAxis
    let determinant :=
      first.component next * second.component other - second.component next * first.component other
    let firstNumerator :=
      second.component other * offset.component next - second.component next * offset.component other
    let secondNumerator :=
      offset.component other * first.component next - first.component other * offset.component next
    let limit := fabsf determinant * flit "100000.0"
    if (fabsf firstNumerator).ge limit || (fabsf secondNumerator).ge limit then
      continue
    let inverse := f1 / determinant
    let firstWeight := firstNumerator * inverse
    let secondWeight := inverse * secondNumerator
    if firstWeight.lt f0 || secondWeight.lt f0 || (firstWeight + secondWeight).gt f1 then
      continue
    ratio := intersection
    nearestMaterial := triangle.material
  if !(ratio.lt f1) then
    return (false, ratio, material0)
  return (true, ratio, nearestMaterial)

end Mesh

/-! ### GmSurf::ClipSegment3 -/

/-- `GmSurf::ClipSegment3` for a surface pointer and an iso pointer (either may be
null). Sphere and mesh surfaces are the only shapes that answer; other shapes
return false and leave `ratio`/`material` unchanged. -/
def clipSegment3 (surf : Option GmSurf) (iso : Option Iso4) (start delta : Vec3)
    (ratio0 : B32) (material0 : LocalMaterial) : Bool × B32 × LocalMaterial :=
  match surf, iso with
  | some s, some tr =>
    match s.shape with
    | .mesh m =>
      let localStart := (start.opSub tr.translation).multTransposeMat3 tr.rotation
      let localDelta := delta.setMultTransposeMat3 tr.rotation
      m.clipSegment3 localStart localDelta material0
    | .sphere radius =>
      let distance := start.opSub tr.translation
      let along := delta.x * distance.x + distance.y * delta.y + distance.z * delta.z
      let lengthSquared := delta.y * delta.y + delta.x * delta.x + delta.z * delta.z
      let distanceSquared :=
        distance.z * distance.z + distance.y * distance.y + distance.x * distance.x
      let discriminant :=
        along * flit "4.0" * along -
          flit "4.0" * lengthSquared * (distanceSquared - radius * radius)
      if discriminant.lt f0 || !(lengthSquared.gt f0) then
        (false, ratio0, material0)
      else
        let intersection := (-along - sqrtf discriminant * flit "0.5") / lengthSquared
        if intersection.lt f0 || intersection.gt f1 then
          (false, ratio0, material0)
        else
          (true, intersection, s.material)
    | _ => (false, ratio0, material0)
  | _, _ => (false, ratio0, material0)

end Engine
end Forever
