/-
  Geometry-intersection differential test: replays harness/geom_vectors.txt
  (generated from ForeverValidator's C++ by harness/geom_vectors.cpp) through the
  Lean port in Core/Engine/Geometry/*.lean.

  The decoders below read the C++ input order exactly; the encoders write the
  C++ output order. Every case returns the same words the C++ printed.
  Contact buffers are `count, contact*` (14 words per contact), mirroring
  `wBuf` in the generator.
-/
import Tests.Harness
import Core.Engine.Geometry.ShapeIntersections
import Core.Engine.Geometry.TriangleIntersection
open Forever Engine Harness

/-! ### Decoders (C++ input order) -/

def lmatIn : R LocalMaterial := do pure ⟨UInt16.ofNat (← word)⟩

def boxIn : R BoxAligned := do
  let c ← vec3
  let h ← vec3
  pure ⟨c, h⟩

def triangleIn : R MeshTriangle := do
  let n ← vec3
  let pd ← f32
  let a ← nat
  let b ← nat
  let c ← nat
  let m ← lmatIn
  pure { normal := n, planeDistance := pd, vertexIndex := #[a, b, c], material := m }

def cellIn : R OctreeCell := do
  let sub ← nat
  let bnd ← boxIn
  let hasTri ← bool
  let ti ← nat
  pure { subtreeEntryCount := sub, bounds := bnd, triangleIndex := if hasTri then some ti else none }

def meshBody : R Mesh := do
  let nv ← nat
  let vs ← (List.range nv).mapM fun _ => vec3
  let nt ← nat
  let ts ← (List.range nt).mapM fun _ => triangleIn
  let nc ← nat
  let cs ← (List.range nc).mapM fun _ => cellIn
  pure { vertices := vs.toArray, triangles := ts.toArray, octreeCells := cs.toArray }

def polyBody : R Polygon := do
  let cnt ← nat
  let vs ← (List.range 4).mapM fun _ => vec3
  let n ← vec3
  let bs ← bool
  pure { vertices := vs.toArray, vertexCount := cnt, normal := n, backSide := bs }

/-- A surface: kind word (0 sphere, 1 ellipsoid, 2 box, 3 polygon, 4 mesh), material, payload. -/
def surfIn : R GmSurf := do
  let kind ← nat
  let m ← lmatIn
  let shape ← match kind with
    | 0 => SurfShape.sphere <$> f32
    | 1 => SurfShape.ellipsoid <$> vec3
    | 2 => (do let c ← vec3; let h ← vec3; pure (SurfShape.box ⟨c, h⟩))
    | 3 => SurfShape.polygon <$> polyBody
    | _ => SurfShape.mesh <$> meshBody
  pure { material := m, shape := shape }

/-- A mesh given as a surface (kind word 4, material, mesh body). -/
def surfMesh : R Mesh := do
  let _ ← nat
  let _ ← lmatIn
  meshBody

def locIn : R Located := do
  let s ← surfIn
  let t ← iso4
  let e ← bool
  pure { surf := s, iso := t, enabled := e }

def colIn : R Collision := do
  let sep ← vec3
  let nrm ← vec3
  let cp ← vec3
  let ma ← lmatIn
  let mb ← lmatIn
  let en ← vec3
  pure { separation := sep, impulseNormal := nrm, contactPoint := cp,
         localMaterialA := ma, localMaterialB := mb, extraNegated := en }

def bufIn : R CollisionBuffer := do
  let k ← nat
  let cs ← (List.range k).mapM fun _ => colIn
  pure cs.toArray

def intervalIn : R TriTriInterval := do
  let b ← f32
  let d0 ← f32
  let d1 ← f32
  let s0 ← f32
  let s1 ← f32
  let c ← bool
  pure { base := b, delta0 := d0, delta1 := d1, scale0 := s0, scale1 := s1, coplanar := c }

/-- `GmAxis` as a word (0 = X, 1 = Y, 2 = Z); `Harness.axis` decodes it. -/
def axisWord : Axis → Nat
  | .X => 0
  | .Y => 1
  | .Z => 2

/-! ### Encoders (C++ output order) -/

def oNat (n : Nat) : List Nat := [n]
def oMat (m : LocalMaterial) : List Nat := [m.index.toNat]
def oBox (b : BoxAligned) : List Nat := oV b.center ++ oV b.halfExtents
def oTri (t : MeshTriangle) : List Nat :=
  oV t.normal ++ [t.planeDistance.bits] ++ t.vertexIndex.toList ++ oMat t.material
def oCell (c : OctreeCell) : List Nat :=
  [c.subtreeEntryCount] ++ oBox c.bounds ++
    [if c.containsTriangle then 1 else 0] ++ [c.triangleIndex.getD 0]
def oPoly (p : Polygon) : List Nat :=
  [p.vertexCount] ++ (p.vertices.toList.flatMap oV) ++ oV p.normal ++ oB p.backSide
def oMesh (m : Mesh) : List Nat :=
  [m.vertices.size] ++ (m.vertices.toList.flatMap oV) ++
  [m.triangles.size] ++ (m.triangles.toList.flatMap oTri) ++
  [m.octreeCells.size] ++ (m.octreeCells.toList.flatMap oCell)
def oCol (c : Collision) : List Nat :=
  oV c.separation ++ oV c.impulseNormal ++ oV c.contactPoint ++
    oMat c.localMaterialA ++ oMat c.localMaterialB ++ oV c.extraNegated
def oBuf (b : CollisionBuffer) : List Nat :=
  [b.size] ++ (b.toList.flatMap oCol)

/-! ### Dispatch table -/

def table : String → Option Case
  -- surface_geometry_primitives.cpp
  | "GmBoxAligned.TestInterSegmentMiddleVector" => some do
    let b ← boxIn; let m ← vec3; let d ← vec3
    pure (oB (b.testInterSegmentMiddleVector m d))
  | "GmBoxAligned.TestInterSegment" => some do
    let b ← boxIn; let s ← vec3; let e ← vec3
    pure (oB (b.testInterSegment s e))
  | "GmSurf.ClipSegment3" => some do
    let hs ← bool; let hi ← bool
    let s ← surfIn; let t ← iso4
    let st ← vec3; let dl ← vec3; let r0 ← f32; let m0 ← lmatIn
    let (ok, r, m) := clipSegment3 (if hs then some s else none) (if hi then some t else none) st dl r0 m0
    pure (oB ok ++ oF r ++ oMat m)
  | "GmSurfPolygon.ComputeNormalFromVertices" => some do
    let p ← polyBody
    pure (oV p.computeNormalFromVertices.normal)
  | "GmBoxAligned.ClampScalarForGmSurf" => some do
    let v ← f32; let lo ← f32; let hi ← f32
    pure (oF (BoxAligned.clampScalarForGmSurf v lo hi))
  | "surfCollisionAbsFloat.primitives" => some do pure (oF (surfCollisionAbsFloat (← f32)))
  | "surfCollisionAbsFloat.triangle" => some do pure (oF (surfCollisionAbsFloat (← f32)))
  | "GmIso4.TranslationForGmSurf" => some do
    let t ← iso4; pure (oV t.translationForGmSurf)
  | "GmIso4.TransformPointForGmSurf" => some do
    let t ← iso4; let p ← vec3; pure (oV (t.transformPointForGmSurf p))
  | "GmIso4.SetMultPointForGmSurf" => some do
    let t ← iso4; let p ← vec3; pure (oV (t.setMultPointForGmSurf p))
  | "GmIso4.InverseRotateTranslatedPointForGmSurf" => some do
    let t ← iso4; let p ← vec3; pure (oV (t.inverseRotateTranslatedPointForGmSurf p))
  | "LocatedGmSurf.SphereRadius" => some do
    let l ← locIn; pure (oF l.sphereRadius)
  | "LocatedGmSurf.LocalMaterial" => some do
    let l ← locIn; pure (oMat l.localMaterial)
  | "LocatedGmSurf.BoxCenter" => some do
    let l ← locIn; pure (oV l.boxCenter)
  | "LocatedGmSurf.BoxHalfExtents" => some do
    let l ← locIn; pure (oV l.boxHalfExtents)
  | "LocatedGmSurf.EllipsoidBoundRadius" => some do
    let l ← locIn; pure (oF l.ellipsoidBoundRadius)
  | "LocatedGmSurf.EllipsoidRadii" => some do
    let l ← locIn; pure (oV l.ellipsoidRadii)
  | "LocatedGmSurf.Polygon" => some do
    let l ← locIn; pure (oPoly l.polygon)
  | "LocatedGmSurf.Mesh" => some do
    let l ← locIn; pure (oMesh l.mesh)
  | "GmSurfMesh.VertexCount" => some do
    let m ← surfMesh; pure (oNat m.vertexCount)
  | "GmSurfMesh.TriangleCount" => some do
    let m ← surfMesh; pure (oNat m.triangleCount)
  | "GmSurfMesh.OctreeCellCount" => some do
    let m ← surfMesh; pure (oNat m.octreeCellCount)
  | "GmSurfMesh.Vertex" => some do
    let m ← surfMesh; let k ← nat; pure (oV (m.vertex k))
  | "GmSurfMesh.Triangle" => some do
    let m ← surfMesh; let k ← nat; pure (oTri (m.triangle k))
  | "GmSurfMesh.OctreeCell" => some do
    let m ← surfMesh; let k ← nat; pure (oCell (m.octreeCell k))
  | "GmSurfMesh.MutableVertex" => some do
    let m ← surfMesh; let k ← nat; let v ← vec3
    pure (oMesh (m.mutableVertex k v))
  | "GmSurfMesh.MutableTriangle" => some do
    let m ← surfMesh; let k ← nat; let t ← triangleIn
    pure (oMesh (m.mutableTriangle k t))
  | "GmSurfMesh.RecomputeAllPlanes" => some do
    let m ← surfMesh; pure (oMesh m.recomputeAllPlanes)
  | "GmSurfMesh.ComputePlane" => some do
    let m ← surfMesh; let k ← nat; pure (oMesh (m.computePlane k))
  | "GmSurfMesh.ClipSegment3" => some do
    let m ← surfMesh; let s ← vec3; let d ← vec3; let _ ← f32; let m0 ← lmatIn
    let (ok, r, mat) := m.clipSegment3 s d m0
    pure (oB ok ++ oF r ++ oMat mat)
  | "GmBoxAligned.FromCenterHalfExtents" => some do
    let c ← vec3; let h ← vec3; pure (oBox (BoxAligned.fromCenterHalfExtents c h))
  | "GmBoxAligned.Center" => some do
    let b ← boxIn; pure (oV b.getCenter)
  | "GmBoxAligned.HalfExtents" => some do
    let b ← boxIn; pure (oV b.getHalfExtents)
  | "GmBoxAligned.OverlapsOrientedRelativeTo" => some do
    let a ← boxIn; let b ← boxIn; let r ← iso4; let m ← mat3
    pure (oB (a.overlapsOrientedRelativeTo b r m))
  | "GmCollision.FinalizePolygonCollisionForGmSurf" => some do
    let c ← colIn; let p ← locIn; let tr ← bool
    pure (oCol (c.finalizePolygonCollisionForGmSurf p tr))
  | "GmCollision.FinishPolygonMaterialsForGmSurf" => some do
    let c ← colIn; let s ← locIn; let p ← locIn
    pure (oCol (c.finishPolygonMaterialsForGmSurf s p))
  | "GmIso4.ScaleRowsForGmSurf" => some do
    let t ← iso4; let s ← vec3; pure (oI (t.scaleRowsForGmSurf s))
  | "GmBoxAligned.TriangleAxisOverlapsForGmSurf" => some do
    let b ← boxIn; let v0 ← vec3; let v1 ← vec3; let v2 ← vec3; let ax ← vec3
    pure (oB (b.triangleAxisOverlapsForGmSurf v0 v1 v2 ax))
  | "GmBoxAligned.TrianglePlaneOverlapsForGmSurf" => some do
    let b ← boxIn; let v0 ← vec3; let n ← vec3
    pure (oB (b.trianglePlaneOverlapsForGmSurf v0 n))
  | "GmBoxAligned.OverlapsTriangleInLocalSpaceForGmSurf" => some do
    let b ← boxIn; let v0 ← vec3; let v1 ← vec3; let v2 ← vec3
    pure (oB (b.overlapsTriangleInLocalSpaceForGmSurf v0 v1 v2))
  | "GmBoxAligned.SatAxisOverlapsForGmSurf" => some do
    let d ← f32; let r ← f32; pure (oB (BoxAligned.satAxisOverlapsForGmSurf d r))
  -- gmsurf_shape_intersections.cpp
  | "SSpherePolygonCollide.EmitFeatureCollision" => some do
    let s ← locIn; let p ← locIn; let buf ← bufIn
    let c ← vec3; let f ← vec3; let rej ← bool
    let ctx : SpherePolygonCollide :=
      { sphere := s, polygon := p, poly := p.polygon, sphereCenterLocal := c }
    let (r, b) := ctx.emitFeatureCollision f rej buf
    pure (oB r ++ oBuf b)
  | "GmCollision_NotHandled" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionNotHandled a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Sphere_Sphere" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionSphereSphere a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Sphere_Ellipsoid" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionSphereEllipsoid a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Sphere_Box" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionSphereBox a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Box_Box" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionBoxBox a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Sphere_Polygon" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionSpherePolygon a b buf
    pure (oB r ++ oBuf out)
  | "GmCollision_Ellipsoid_Polygon" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionEllipsoidPolygon a b buf
    pure (oB r ++ oBuf out)
  -- gmsurf_triangle_intersection.cpp
  | "TriTriInterval.BuildNoDiv" => some do
    let c0 ← f32; let c1 ← f32; let c2 ← f32; let s0 ← f32; let s1 ← f32; let s2 ← f32
    let t := TriTriInterval.buildNoDiv c0 c1 c2 s0 s1 s2
    pure (oF t.base ++ oF t.delta0 ++ oF t.delta1 ++ oF t.scale0 ++ oF t.scale1 ++ oB t.coplanar)
  | "TriTriInterval.OverlapsScaled" => some do
    let a ← intervalIn; let b ← intervalIn
    pure (oB (a.overlapsScaled b))
  | "CoplanarTriTriProjection.FromNormal" => some do
    let n ← vec3
    let p := CoplanarTriTriProjection.fromNormal n
    pure [axisWord p.axisU, axisWord p.axisV]
  | "CoplanarTriTriProjection.ProjectU" => some do
    let au ← axis; let av ← axis; let v ← vec3
    pure (oF (({ axisU := au, axisV := av } : CoplanarTriTriProjection).projectU v))
  | "CoplanarTriTriProjection.ProjectV" => some do
    let au ← axis; let av ← axis; let v ← vec3
    pure (oF (({ axisU := au, axisV := av } : CoplanarTriTriProjection).projectV v))
  | "CoplanarTriTriProjection.EdgeEdgeIntersectsInclusive" => some do
    let au ← axis; let av ← axis
    let a0 ← vec3; let a1 ← vec3; let b0 ← vec3; let b1 ← vec3
    pure (oB (({ axisU := au, axisV := av } : CoplanarTriTriProjection).edgeEdgeIntersectsInclusive a0 a1 b0 b1))
  | "CoplanarTriTriProjection.EdgeSignedArea" => some do
    let au ← axis; let av ← axis
    let s ← vec3; let e ← vec3; let q ← vec3
    pure (oF (({ axisU := au, axisV := av } : CoplanarTriTriProjection).edgeSignedArea s e q))
  | "CoplanarTriTriProjection.PointStrictlyInsideTri" => some do
    let au ← axis; let av ← axis
    let q ← vec3; let t0 ← vec3; let t1 ← vec3; let t2 ← vec3
    pure (oB (({ axisU := au, axisV := av } : CoplanarTriTriProjection).pointStrictlyInsideTri q t0 t1 t2))
  | "GmCoplanarTriTri" => some do
    let n ← vec3
    let a0 ← vec3; let a1 ← vec3; let a2 ← vec3
    let b0 ← vec3; let b1 ← vec3; let b2 ← vec3
    pure (oB (gmCoplanarTriTri n a0 a1 a2 b0 b1 b2))
  | "SMeshMeshCollide.EmitCollision" => some do
    let ma ← surfMesh; let iso ← iso4; let bToA ← iso4
    let ta ← triangleIn; let tb ← triangleIn; let buf ← bufIn
    pure (oBuf (buf.push (emitMeshCollision ma iso bToA ta tb)))
  | "SMeshMeshCollide.TriTri" => some do
    let ma ← surfMesh; let mb ← surfMesh; let isoA ← iso4; let bToA ← iso4; let absM ← mat3
    let buf ← bufIn; let ka ← nat; let kb ← nat
    let ctx : MeshPair :=
      { meshA := ma, meshB := mb, isoA := isoA, bToA := bToA, absBToARotation := absM }
    match ctx.triTri (OctreeCell.leaf {} ka) (OctreeCell.leaf {} kb) with
    | none => pure (oB false ++ oBuf buf)
    | some c => pure (oB true ++ oBuf (buf.push c))
  | "SMeshMeshCollide.TreeTree" => some do
    let ma ← surfMesh; let mb ← surfMesh; let isoA ← iso4; let bToA ← iso4; let absM ← mat3
    let buf ← bufIn; let ia ← nat; let ib ← nat
    let ctx : MeshPair :=
      { meshA := ma, meshB := mb, isoA := isoA, bToA := bToA, absBToARotation := absM }
    let st := ctx.treeTree ia ib { buf := buf, hit := false }
    pure (oB st.hit ++ oBuf st.buf)
  | "GmCollision_Mesh_Mesh" => some do
    let a ← locIn; let b ← locIn; let buf ← bufIn
    let (r, out) := gmCollisionMeshMesh a b buf
    pure (oB r ++ oBuf out)
  -- ADD NEW CASES ABOVE THIS LINE
  | _ => none

def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/geom_vectors.txt") table
