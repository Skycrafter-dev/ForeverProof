/-
  Data types for ForeverValidator's surface-geometry intersections:
  `engine/physics/geometry/gm_surface.h` (LocatedGmSurf, GmCollision, GmSurf
  and its shapes, GmSurfMeshTriangle, SMeshOctreeCell, GmSurfMesh),
  `engine/physics/collision/gm_collision_buffer.h` (the contact buffer),
  `engine/game/surface_material.h` (GmLocalMaterialIndex) and `GmBoxAligned`
  from `engine/core/gm_types.h`.

  Only the fields that the ported functions read or write are modelled.
  * `GmCollision::materialA`, `materialB` and `sphereMergePrimary` are modelled
    (added for the mesh/plug collision glue; a freshly appended contact keeps
    their defaults: concrete, concrete, false).
  * `GmSurfMeshTriangle::planeDistance` is modelled (ComputePlane writes it and
    ClipSegment3 reads it).
  * `GmSurfPolygon` has no other fields; `GmSurfMesh` has no other fields
    (vertices, triangles, octreeCells).

  A contact buffer is an `Array Collision`: `AddCollision` followed by field
  assignments is `push` of the fully built contact, because the C++ code never
  reads a field of the new contact before setting it.
-/
import Core.Engine.Gm.Transform
import Core.Engine.Geometry.SurfaceMaterial

namespace Forever
namespace Engine

/-- `GmLocalMaterialIndex`: a `u16` index, default 0. -/
structure LocalMaterial where
  index : UInt16 := 0
  deriving DecidableEq, Repr, Inhabited

/-- `GmBoxAligned` (center and half extents). -/
structure BoxAligned where
  center : Vec3 := Vec3.zero
  halfExtents : Vec3 := Vec3.zero
  deriving DecidableEq, Repr, Inhabited

/-- `GmSurfMeshTriangle`. `vertexIndex` is `std::array<u32, 3>`. -/
structure MeshTriangle where
  normal : Vec3 := Vec3.zero
  planeDistance : B32 := f0
  vertexIndex : Array Nat := #[0, 0, 0]
  material : LocalMaterial := {}
  deriving Repr, Inhabited

/-- `SMeshOctreeCell` (`GmMeshOctreeCell`). A leaf has `triangleIndex = some _`. -/
structure OctreeCell where
  subtreeEntryCount : Nat := 1
  bounds : BoxAligned := {}
  triangleIndex : Option Nat := none
  deriving DecidableEq, Repr, Inhabited

namespace OctreeCell
def containsTriangle (c : OctreeCell) : Bool := c.triangleIndex.isSome
/-- `TriangleIndex()`; only valid on leaves. -/
def triangleIndexValue (c : OctreeCell) : Nat := c.triangleIndex.getD 0
/-- A leaf cell with the given triangle (`SMeshOctreeCell::Triangle`). -/
def leaf (bounds : BoxAligned) (triangleIndex : Nat) : OctreeCell :=
  { subtreeEntryCount := 1, bounds := bounds, triangleIndex := some triangleIndex }
/-- A branch cell with no triangle (`SMeshOctreeCell::Branch`). -/
def branch (bounds : BoxAligned) : OctreeCell :=
  { subtreeEntryCount := 1, bounds := bounds, triangleIndex := none }
/-- `SMeshOctreeCell::SetBounds`. -/
def setBounds (c : OctreeCell) (bounds : BoxAligned) : OctreeCell := { c with bounds := bounds }
/-- `SMeshOctreeCell::SetSubtreeEntryCount`. -/
def setSubtreeEntryCount (c : OctreeCell) (count : Nat) : OctreeCell :=
  { c with subtreeEntryCount := count }
end OctreeCell

/-- `GmSurfPolygon`. `vertices` is `std::array<GmVec3, 4>`; only the first
`vertexCount` entries are meaningful. -/
structure Polygon where
  vertices : Array Vec3 := #[Vec3.zero, Vec3.zero, Vec3.zero, Vec3.zero]
  vertexCount : Nat := 0
  normal : Vec3 := Vec3.zero
  backSide : Bool := false
  deriving Repr, Inhabited

/-- `GmSurfMesh` (vertices, triangles, octree cells). -/
structure Mesh where
  vertices : Array Vec3 := #[]
  triangles : Array MeshTriangle := #[]
  octreeCells : Array OctreeCell := #[]
  deriving Repr, Inhabited

/-- The shape payload of a `GmSurf`; the C++ class hierarchy with its
`GmSurf::material` base field kept in `GmSurf`. -/
inductive SurfShape where
  | sphere (radius : B32)
  | ellipsoid (radii : Vec3)
  | box (box : BoxAligned)
  | polygon (poly : Polygon)
  | mesh (mesh : Mesh)
  deriving Repr, Inhabited

/-- `GmSurf`: the base `material` plus the shape. -/
structure GmSurf where
  material : LocalMaterial := {}
  shape : SurfShape
  deriving Repr, Inhabited

/-- `LocatedGmSurf`: a surface placed by an isometry. In C++ these are pointers;
the Lean port owns the values (the surface is never mutated through them). -/
structure Located where
  surf : GmSurf
  iso : Iso4
  enabled : Bool
  deriving Repr, Inhabited

/-- `GmCollision`, restricted to the fields the ported code uses. -/
structure Collision where
  separation : Vec3 := Vec3.zero
  impulseNormal : Vec3 := Vec3.zero
  contactPoint : Vec3 := Vec3.zero
  localMaterialA : LocalMaterial := {}
  localMaterialB : LocalMaterial := {}
  materialA : SurfaceMaterialId := SurfaceMaterialId.concrete
  materialB : SurfaceMaterialId := SurfaceMaterialId.concrete
  sphereMergePrimary : Bool := false
  extraNegated : Vec3 := Vec3.zero
  deriving DecidableEq, Repr, Inhabited

/-- `CGmCollisionBuffer` as the list of contacts it holds, in append order. -/
abbrev CollisionBuffer := Array Collision

/-- The next axis in the cycle X → Y → Z → X (`AxisCycle::next`, `(k + 1) % 3`). -/
def Axis.nextAxis : Axis → Axis
  | .X => .Y
  | .Y => .Z
  | .Z => .X

/-- The third axis of a cycle (`AxisCycle::other`): `(k + 2) % 3`. -/
def Axis.otherAxis : Axis → Axis
  | .X => .Z
  | .Y => .X
  | .Z => .Y

namespace Located

/-- `LocatedGmSurf::SphereRadius` (the C++ static_cast is UB for other types;
the port returns 0 there, callers only use it on spheres). -/
def sphereRadius (l : Located) : B32 :=
  match l.surf.shape with
  | .sphere r => r
  | _ => f0

/-- `LocatedGmSurf::LocalMaterial`. -/
def localMaterial (l : Located) : LocalMaterial := l.surf.material

/-- `LocatedGmSurf::BoxCenter`. -/
def boxCenter (l : Located) : Vec3 :=
  match l.surf.shape with
  | .box b => b.center
  | _ => Vec3.zero

/-- `LocatedGmSurf::BoxHalfExtents`. -/
def boxHalfExtents (l : Located) : Vec3 :=
  match l.surf.shape with
  | .box b => b.halfExtents
  | _ => Vec3.zero

/-- `LocatedGmSurf::EllipsoidRadii`. -/
def ellipsoidRadii (l : Located) : Vec3 :=
  match l.surf.shape with
  | .ellipsoid r => r
  | _ => Vec3.zero

/-- `LocatedGmSurf::EllipsoidBoundRadius`: starts from `radii.x` and takes `radii.y`
and `radii.z` when `!(r <= radius)` (the C++ update rule, NaN-aware). -/
def ellipsoidBoundRadius (l : Located) : B32 :=
  match l.surf.shape with
  | .ellipsoid r =>
    let radius := r.x
    let radius := if !(r.y.le radius) then r.y else radius
    if !(r.z.le radius) then r.z else radius
  | _ => f0

/-- `LocatedGmSurf::Polygon` (the pointer's referent). -/
def polygon (l : Located) : Polygon :=
  match l.surf.shape with
  | .polygon p => p
  | _ => {}

/-- `LocatedGmSurf::Mesh` (the pointer's referent). -/
def mesh (l : Located) : Mesh :=
  match l.surf.shape with
  | .mesh m => m
  | _ => {}

end Located

end Engine
end Forever
