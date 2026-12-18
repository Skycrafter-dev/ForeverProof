/-
  Port of ForeverValidator `engine/physics/geometry/surface_shape_dispatch.cpp`
  (per-shape bounding boxes, contact-buffer and rolling-radius queries, and the
  type-directed `Collide` double dispatch) together with the two out-of-file
  pieces it relies on that are part of this module: `GmCollision::Neg`
  (plug_surface_collision.cpp) and the `GmSurf::GetBoundingBox` /
  `GmSurfSphere::GetSphereBoundingBox` / `GmSurfEllipsoid::GetEllipsoidBoundingBox`
  helpers of surface_mesh_invariants.cpp.

  C++ virtual methods become a `match` on `SurfShape`; `dynamic_cast` on the other
  operand becomes a match on its shape. Out-parameters are returned.
-/
import Core.Engine.Geometry.ShapeIntersections
import Core.Engine.Geometry.TriangleIntersection
import Core.Engine.Geometry.MeshQueries

namespace Forever
namespace Engine

/-- `GmCollision::Neg`: flips the contact to the other side (normal, separation,
extra vector, and the two material pairs). -/
def Collision.neg (c : Collision) : Collision :=
  { c with
    impulseNormal := ⟨-c.impulseNormal.x, -c.impulseNormal.y, -c.impulseNormal.z⟩
    separation := ⟨-c.separation.x, -c.separation.y, -c.separation.z⟩
    localMaterialA := c.localMaterialB
    localMaterialB := c.localMaterialA
    materialA := c.materialB
    materialB := c.materialA
    extraNegated := ⟨-c.extraNegated.x, -c.extraNegated.y, -c.extraNegated.z⟩ }

/-- `FinishReversedCollision`: when the reversed call hit, negates every contact
appended from `firstNewCollision` on. Returns the hit flag and the buffer. -/
def finishReversedCollision (firstNewCollision : Nat) (result : Bool × CollisionBuffer) :
    Bool × CollisionBuffer :=
  let (collided, buf) := result
  if !collided then
    (false, buf)
  else
    let negated := Id.run do
      let mut out := buf
      for collisionIndex in [firstNewCollision:buf.size] do
        out := out.set! collisionIndex (out[collisionIndex]!.neg)
      return out
    (true, negated)

namespace GmSurf

/-- `GmSurfSphere::GetSphereBoundingBox` / `GmSurfEllipsoid::GetEllipsoidBoundingBox`
(the ellipsoid writes its radii as the half extents). -/
def sphereBoundingBox (radius : B32) : BoxAligned :=
  { center := ⟨f0, f0, f0⟩, halfExtents := ⟨radius, radius, radius⟩ }

def ellipsoidBoundingBox (radii : Vec3) : BoxAligned :=
  { center := ⟨f0, f0, f0⟩, halfExtents := radii }

/-- `GmSurfMesh::GetMeshBoundingBox`. The root cell's box when the octree exists,
otherwise the vertex extent of the triangles, otherwise the empty box
(centre 0, half extents -1). -/
def meshBoundingBox (m : Mesh) : BoxAligned :=
  if m.triangleCount != 0 && m.octreeCellCount != 0 then
    let rootCell := m.octreeCell 0
    rootCell.bounds
  else if m.triangleCount != 0 then
    let firstTriangle := m.triangle 0
    let first := m.vertex (firstTriangle.vertexIndex[0]!)
    let extent := Id.run do
      let mut mn := first
      let mut mx := first
      for triangleIndex in [0:m.triangleCount] do
        let triangle := m.triangle triangleIndex
        for vertexSlot in [0:3] do
          let vertex := m.vertex (triangle.vertexIndex[vertexSlot]!)
          if vertex.x.lt mn.x then mn := { mn with x := vertex.x }
          if vertex.y.lt mn.y then mn := { mn with y := vertex.y }
          if vertex.z.lt mn.z then mn := { mn with z := vertex.z }
          if mx.x.lt vertex.x then mx := { mx with x := vertex.x }
          if mx.y.lt vertex.y then mx := { mx with y := vertex.y }
          if mx.z.lt vertex.z then mx := { mx with z := vertex.z }
      return (mn, mx)
    let (mn, mx) := extent
    { center := ⟨(mx.x + mn.x) * flit "0.5", (mx.y + mn.y) * flit "0.5", (mx.z + mn.z) * flit "0.5"⟩,
      halfExtents := ⟨(mx.x - mn.x) * flit "0.5", (mx.y - mn.y) * flit "0.5",
                      (mx.z - mn.z) * flit "0.5"⟩ }
  else
    { center := ⟨f0, f0, f0⟩, halfExtents := ⟨flit "-1.0", flit "-1.0", flit "-1.0"⟩ }

/-- `GmSurf::ComputeBoundingBox` (virtual). The polygon writes nothing, so its
box is the incoming `old` value. -/
def computeBoundingBox (s : GmSurf) (old : BoxAligned) : BoxAligned :=
  match s.shape with
  | .sphere radius => sphereBoundingBox radius
  | .ellipsoid radii => ellipsoidBoundingBox radii
  | .box b => { center := b.center, halfExtents := b.halfExtents }
  | .polygon _ => old
  | .mesh m => meshBoundingBox m

/-- `GmSurf::GetBoundingBox`: forwards to `ComputeBoundingBox`. -/
def getBoundingBox (s : GmSurf) (old : BoxAligned) : BoxAligned := computeBoundingBox s old

/-- `GmSurf::UsesSphereContactBuffer` (virtual; spheres and ellipsoids say yes). -/
def usesSphereContactBuffer (s : GmSurf) : Bool :=
  match s.shape with
  | .sphere _ => true
  | .ellipsoid _ => true
  | _ => false

/-- `GmSurf::GetRollingRadius(float &outRadius)`: returns the flag and the new
out-value. Sphere: its radius. Ellipsoid: `radii.y`. Other shapes leave `old`. -/
def getRollingRadius (s : GmSurf) (old : B32) : Bool × B32 :=
  match s.shape with
  | .sphere radius => (true, radius)
  | .ellipsoid radii => (true, radii.y)
  | _ => (false, old)

/-- `GmSurf::Collide(self, other, buf)` (virtual, dispatched on `self`'s shape and
`other`'s shape). Unhandled pairs go to `GmCollision_NotHandled`. -/
def collide (self other : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let firstNew := buf.size
  match self.surf.shape, other.surf.shape with
  | .sphere _, .sphere _ => gmCollisionSphereSphere self other buf
  | .sphere _, .ellipsoid _ => gmCollisionSphereEllipsoid self other buf
  | .sphere _, .polygon _ => gmCollisionSpherePolygon self other buf
  | .sphere _, .box _ => gmCollisionSphereBox self other buf
  | .sphere _, .mesh _ => gmCollisionSphereMesh self other buf
  | .ellipsoid _, .sphere _ =>
    finishReversedCollision firstNew (gmCollisionSphereEllipsoid other self buf)
  | .ellipsoid _, .polygon _ => gmCollisionEllipsoidPolygon self other buf
  | .ellipsoid _, .mesh _ => gmCollisionEllipsoidMesh self other buf
  | .ellipsoid _, _ => gmCollisionNotHandled self other buf
  | .polygon _, .sphere _ =>
    finishReversedCollision firstNew (gmCollisionSpherePolygon other self buf)
  | .polygon _, .ellipsoid _ =>
    finishReversedCollision firstNew (gmCollisionEllipsoidPolygon other self buf)
  | .polygon _, _ => gmCollisionNotHandled self other buf
  | .box _, .sphere _ =>
    finishReversedCollision firstNew (gmCollisionSphereBox other self buf)
  | .box _, .box _ => gmCollisionBoxBox self other buf
  | .box _, .mesh _ => gmCollisionBoxMesh self other buf
  | .box _, _ => gmCollisionNotHandled self other buf
  | .mesh _, .sphere _ =>
    finishReversedCollision firstNew (gmCollisionSphereMesh other self buf)
  | .mesh _, .ellipsoid _ =>
    finishReversedCollision firstNew (gmCollisionEllipsoidMesh other self buf)
  | .mesh _, .box _ =>
    finishReversedCollision firstNew (gmCollisionBoxMesh other self buf)
  | .mesh _, .mesh _ => gmCollisionMeshMesh self other buf
  | .mesh _, .polygon _ => gmCollisionNotHandled self other buf

end GmSurf

end Engine
end Forever
