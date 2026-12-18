/-
  Port of the ForeverValidator plug-surface layer in `engine/physics/geometry/`:
  `plug_surface.cpp`, `plug_surface_geometry.cpp`, `plug_surface_material.cpp`,
  `plug_surface_material_library.cpp` and `plug_surface_collision.cpp` (the
  collision glue; `GmCollision::Neg` is in SurfaceDispatch.lean).

  Modelling choices:
  * A `CPlugMaterial` is modelled by its `SurfaceMaterialId`, the only field the
    collision code reads. A null material reference is `none`.
  * `CMwNodRef` holds are pointers in C++; the port holds values (the geometry
    node and materials are never shared-mutated in this module).
  * `CPlugSurfaceGeom::Id`/`SetId` (a `CMwId` asset identity that no collision
    code reads) are not modelled.
  * The C++ null dereferences (`GeomBox()` / `MaterialAt()` on a missing
    geometry or an out-of-range index) are undefined behaviour; the port returns
    the default box / `none` there and documents it per function.
  * `ComputeCollisionOptimizedCpu` calls `GmCollision_Ellipsoid_Mesh_OptimizedCpu`,
    which is defined outside this module; it is passed in as a parameter.
-/
import Core.Engine.Geometry.SurfaceDispatch
import Core.Engine.Geometry.MeshInvariants

namespace Forever
namespace Engine

/-! ### CPlugSurfaceMaterialData (plug_surface_material.cpp) -/

/-- `CPlugSurfaceMaterialData`: friction and restitution coefficients. -/
structure PlugSurfaceMaterialData where
  frictionCoef : B32 := f0
  restitutionCoef : B32 := f0
  deriving DecidableEq, Repr, Inhabited

namespace PlugSurfaceMaterialData

/-- `CPlugSurfaceMaterialData::ForMaterial`. -/
def forMaterial (materialId : SurfaceMaterialId) : PlugSurfaceMaterialData :=
  if materialId == SurfaceMaterialId.ice || materialId == SurfaceMaterialId.rubber ||
      materialId == SurfaceMaterialId.test then
    { frictionCoef := f0, restitutionCoef := f0 }
  else if materialId == SurfaceMaterialId.slidingRubber then
    { frictionCoef := f0, restitutionCoef := flit "-0.5" }
  else if materialId == SurfaceMaterialId.golfBall then
    { frictionCoef := f1, restitutionCoef := flit "0.95" }
  else if materialId == SurfaceMaterialId.golfWall || materialId == SurfaceMaterialId.golfGround then
    { frictionCoef := f1, restitutionCoef := flit "0.8" }
  else
    { frictionCoef := f1, restitutionCoef := flit "0.5" }

/-- `CPlugSurfaceMaterialData::GetRestitutionCoefWith`: the combined restitution of
two materials (the product when both are bouncy, the bouncy one alone, else the
sum). -/
def getRestitutionCoefWith (self other : PlugSurfaceMaterialData) : B32 :=
  let selfRestitution := self.restitutionCoef
  let otherRestitution := other.restitutionCoef
  if selfRestitution.gt f0 then
    if otherRestitution.gt f0 then
      otherRestitution * selfRestitution
    else
      otherRestitution
  else if otherRestitution.gt f0 then
    selfRestitution
  else
    otherRestitution + selfRestitution

end PlugSurfaceMaterialData

/-! ### CPlugSurfaceMaterialLibrary (plug_surface_material_library.cpp) -/

/-- `CPlugSurfaceMaterialLibrary::Default(id)`: the library holds one material per
id below `EPlugSurfaceMaterialId_Count`, each with that surface id. Returns the
material's surface id, or `none` when the id is out of range (null).
The lazy `EnsureInitialized` and the `PlugSurfaceMaterials()` singleton are
allocation bookkeeping with no effect on the returned ids. -/
def libraryDefault (id : Nat) : Option SurfaceMaterialId :=
  if id < SurfaceMaterialId.count then some id else none

/-- `CPlugSurfaceMaterialLibrary::Default(EPlugSurfaceMaterialId)`: the enum overload
forwards to the `u32` overload. -/
def libraryDefaultEnum (id : SurfaceMaterialId) : Option SurfaceMaterialId :=
  libraryDefault id

/-! ### CPlugSurfaceGeom (plug_surface_geometry.cpp) -/

/-- The bounds of a geometry with no surface: centre 0, half extents -1. -/
def plugInitialBounds : BoxAligned :=
  { center := ⟨f0, f0, f0⟩, halfExtents := ⟨flit "-1.0", flit "-1.0", flit "-1.0"⟩ }

/-- `CPlugSurfaceGeom`. -/
structure PlugSurfaceGeom where
  hasDefaultData : Bool := true
  bounds : BoxAligned := plugInitialBounds
  surf : Option GmSurf := none

namespace PlugSurfaceGeom

/-- `CPlugSurfaceGeom::CPlugSurfaceGeom` (the default value). -/
def create : PlugSurfaceGeom := {}

/-- `CPlugSurfaceGeom::ComputeBoundingBox`: `gmSurf->GetBoundingBox(bounds_)`. -/
def computeBoundingBox (g : PlugSurfaceGeom) : PlugSurfaceGeom :=
  match g.surf with
  | some s => { g with bounds := s.getBoundingBox g.bounds }
  | none => g

/-- `CPlugSurfaceGeom::CreateDefaultData`. -/
def createDefaultData (_g : PlugSurfaceGeom) : PlugSurfaceGeom :=
  { hasDefaultData := true, bounds := plugInitialBounds, surf := none }

/-- `CPlugSurfaceGeom::SetGmSurf`: stores the surface and, when there is one, its box. -/
def setGmSurf (g : PlugSurfaceGeom) (s : Option GmSurf) : PlugSurfaceGeom :=
  let g := { g with surf := s }
  if s.isSome then computeBoundingBox g else g

/-- `CPlugSurfaceGeom::Surface`. -/
def surface (g : PlugSurfaceGeom) : Option GmSurf := g.surf

/-- `CPlugSurfaceGeom::HasDefaultData`. -/
def hasDefaultDataOf (g : PlugSurfaceGeom) : Bool := g.hasDefaultData

/-- `CPlugSurfaceGeom::SetHasDefaultData`. -/
def setHasDefaultData (g : PlugSurfaceGeom) (value : Bool) : PlugSurfaceGeom :=
  { g with hasDefaultData := value }

/-- `CPlugSurfaceGeom::Bounds`. -/
def boundsOf (g : PlugSurfaceGeom) : BoxAligned := g.bounds

/-- `CPlugSurfaceGeom::TranslateMeshVerticesAbove`: only a mesh surface moves; its
box is recomputed. -/
def translateMeshVerticesAbove (g : PlugSurfaceGeom) (yThreshold yDelta : B32) :
    PlugSurfaceGeom :=
  match g.surf with
  | some s =>
    match s.shape with
    | .mesh m =>
      computeBoundingBox { g with surf := some { s with shape := .mesh (Engine.translateVerticesAbove m yThreshold yDelta) } }
    | _ => g
  | none => g

/-- `CPlugSurfaceGeom::TransformByNOMat`: only a mesh surface is transformed. -/
def transformByNOMat (g : PlugSurfaceGeom) (transform : Iso4) : PlugSurfaceGeom :=
  match g.surf with
  | some s =>
    match s.shape with
    | .mesh m =>
      computeBoundingBox { g with surf := some { s with shape := .mesh (Engine.transformByNOMat m transform) } }
    | _ => g
  | none => g

end PlugSurfaceGeom

/-! ### CPlugSurface (plug_surface.cpp) -/

/-- `CPlugSurface`: a geometry node (`CMwNodRef<CPlugSurfaceGeom>`) and the
material references, one per local material index. -/
structure PlugSurface where
  geom : Option PlugSurfaceGeom := none
  materials : Array (Option SurfaceMaterialId) := #[]

namespace PlugSurface

/-- `CPlugSurface::SetGeometry`. -/
def setGeometry (s : PlugSurface) (newGeom : Option PlugSurfaceGeom) : PlugSurface :=
  { s with geom := newGeom }

/-- `CPlugSurface::GeometryNode`. -/
def geometryNode (s : PlugSurface) : Option PlugSurfaceGeom := s.geom

/-- `CPlugSurface::Geometry`: the geometry's surface, or none without geometry. -/
def geometry (s : PlugSurface) : Option GmSurf := s.geom.bind (fun g => g.surf)

/-- `CPlugSurface::CloneMeshSurface`. Only a mesh surface can be cloned; the clone
gets the same id flags and materials, and its box is computed from the copied mesh
(as `SetGmSurf` does). The `bad_alloc` path has no port. -/
def cloneMeshSurface (s : PlugSurface) : Option PlugSurface :=
  match s.geom with
  | none => none
  | some g =>
    match g.surf with
    | some sourceSurf =>
      match sourceSurf.shape with
      | .mesh _ =>
        let clonedGeom : PlugSurfaceGeom :=
          PlugSurfaceGeom.setGmSurf
            { hasDefaultData := g.hasDefaultData, bounds := plugInitialBounds }
            (some sourceSurf)
        some { geom := some clonedGeom, materials := s.materials }
      | _ => none
    | none => none

/-- `CPlugSurface::SetMaterialCount`: every material reference becomes null. -/
def setMaterialCount (s : PlugSurface) (materialCount : Nat) : PlugSurface :=
  { s with materials := Array.replicate materialCount none }

/-- `CPlugSurface::ClearMaterials`. -/
def clearMaterials (s : PlugSurface) : PlugSurface := { s with materials := #[] }

/-- `CPlugSurface::AttachSingleMaterial`: the list becomes that one material. -/
def attachSingleMaterial (s : PlugSurface) (material : SurfaceMaterialId) : PlugSurface :=
  { s with materials := #[some material] }

/-- `CPlugSurface::SetMaterialAt`: `(ok, surface')`; fails when the index is out of range. -/
def setMaterialAt (s : PlugSurface) (localIndex : Nat) (material : Option SurfaceMaterialId) :
    Bool × PlugSurface :=
  if localIndex >= s.materials.size then
    (false, s)
  else
    (true, { s with materials := s.materials.set! localIndex material })

/-- `CPlugSurface::TranslateMeshVerticesAbove`. -/
def translateMeshVerticesAbove (s : PlugSurface) (yThreshold yDelta : B32) : PlugSurface :=
  match s.geom with
  | some g => { s with geom := some (g.translateMeshVerticesAbove yThreshold yDelta) }
  | none => s

/-- `CPlugSurface::UsesSphereContactBuffer`. -/
def usesSphereContactBuffer (s : PlugSurface) : Bool :=
  match s.geometry with
  | some surf => surf.usesSphereContactBuffer
  | none => false

/-- `CPlugSurface::GeomBox`. The C++ dereferences the geometry; without one this
port returns the default box (undefined behaviour in C++). -/
def geomBox (s : PlugSurface) : BoxAligned :=
  match s.geom with
  | some g => g.bounds
  | none => plugInitialBounds

/-- `CPlugSurface::MaterialCount`. -/
def materialCount (s : PlugSurface) : Nat := s.materials.size

/-- `CPlugSurface::MaterialAt`. Out of range (undefined in C++) gives `none`. -/
def materialAt (s : PlugSurface) (localIndex : Nat) : Option SurfaceMaterialId :=
  (s.materials[localIndex]?).join

/-- `CPlugSurface::SingleMaterial`: the only material when there is exactly one. -/
def singleMaterial (s : PlugSurface) : Option SurfaceMaterialId :=
  if s.materials.size == 1 then s.materials[0]! else none

/-- `CPlugSurface::AllowsStaticCollisionRecordAppend`: `!(0 > halfExtents.x)`. A
negative extent suppresses the record; NaN stays appendable. -/
def allowsStaticCollisionRecordAppend (s : PlugSurface) : Bool :=
  !((s.geomBox.halfExtents.x).lt f0)

/-- `CPlugSurface::SurfaceMaterialIdFromLocalIndex`. An out-of-range or null
reference is undefined in C++; the port returns `none` and the callers below
fall back to concrete. -/
def surfaceMaterialIdFromLocalIndex (s : PlugSurface) (localIndex : Nat) :
    Option SurfaceMaterialId :=
  s.materialAt localIndex

end PlugSurface

/-- `SPlugSurfaceLocatedPair`: two surfaces with their placements. The C++ accessors
(`FirstSurface`, `FirstLocation`, `SecondSurface`, `SecondLocation`) are the fields. -/
structure PlugSurfaceLocatedPair where
  first : PlugSurface
  firstIso : Iso4
  second : PlugSurface
  secondIso : Iso4

/-! ### Collision glue (plug_surface_collision.cpp) -/

/-- The `LocatedGmSurf` of a plug surface at a placement (`enabled` is set, as
in the C++ `{Geometry(), &iso, 1}`); none when the surface has no geometry. -/
def locatedOf (surf : Option GmSurf) (iso : Iso4) : Option Located :=
  surf.map (fun g => { surf := g, iso := iso, enabled := true })

/-- `GmSurf::ComputeCollision(a, b, buf)`: a null operand gives no contacts; otherwise
`a`'s shape dispatches against `b`. -/
def gmSurfComputeCollision (a b : Option Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  match a, b with
  | some la, some lb => GmSurf.collide la lb buf
  | _, _ => (false, buf)

/-- The material ids of the contacts appended from `firstNew` on: `materialA` from
the first surface's table, `materialB` from the second's. -/
def assignMaterialIds (first second : PlugSurface) (firstNew : Nat) (buf : CollisionBuffer) :
    CollisionBuffer := Id.run do
  let mut out := buf
  for collisionIndex in [firstNew:buf.size] do
    let collision := out[collisionIndex]!
    let materialA := ((first.surfaceMaterialIdFromLocalIndex
      collision.localMaterialA.index.toNat).getD SurfaceMaterialId.concrete)
    let collision := { collision with materialA := materialA }
    let materialB := ((second.surfaceMaterialIdFromLocalIndex
      collision.localMaterialB.index.toNat).getD SurfaceMaterialId.concrete)
    out := out.set! collisionIndex { collision with materialB := materialB }
  return out

/-- `CPlugSurface::ComputeCollision(pair, buf)`. -/
def plugComputeCollision (pair : PlugSurfaceLocatedPair) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  let firstNew := buf.size
  let surfaceB := locatedOf pair.second.geometry pair.secondIso
  let surfaceA := locatedOf pair.first.geometry pair.firstIso
  let (ok, buf1) := gmSurfComputeCollision surfaceA surfaceB buf
  if !ok then
    (false, buf1)
  else
    (true, assignMaterialIds pair.first pair.second firstNew buf1)

/-- `CPlugSurface::ComputeCollisionOptimizedCpu(pair, buf)`. A mesh second surface
takes the optimized sphere query for a sphere first surface and the ellipsoid
query (`ellipsoidMeshOptimized`, defined outside this module) for an ellipsoid; every
other pairing takes the generic dispatch. -/
def plugComputeCollisionOptimizedCpu
    (ellipsoidMeshOptimized : Located → Located → CollisionBuffer → Bool × CollisionBuffer)
    (pair : PlugSurfaceLocatedPair) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let firstNew := buf.size
  let surfaceB := locatedOf pair.second.geometry pair.secondIso
  let surfaceA := locatedOf pair.first.geometry pair.firstIso
  let (collided, buf1) :=
    match surfaceA, surfaceB with
    | some la, some lb =>
      match lb.surf.shape with
      | .mesh _ =>
        match la.surf.shape with
        | .sphere _ => gmCollisionSphereMeshOptimizedCpu la lb buf
        | .ellipsoid _ => ellipsoidMeshOptimized la lb buf
        | _ => gmSurfComputeCollision surfaceA surfaceB buf
      | _ => gmSurfComputeCollision surfaceA surfaceB buf
    | _, _ => gmSurfComputeCollision surfaceA surfaceB buf
  if !collided then
    (false, buf1)
  else
    (true, assignMaterialIds pair.first pair.second firstNew buf1)

end Engine
end Forever
