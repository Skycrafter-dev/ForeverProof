/-
  Port of ForeverValidator `engine/physics/geometry/mesh_collision_queries.cpp`:
  sphere, ellipsoid and box queries against a triangle mesh, the optimized-CPU
  sphere query, and the contact-to-world transforms. `GmSurfMesh::ClipSegment3`
  is in Primitives.lean (`Mesh.clipSegment3`).

  Each function that appends contacts takes the buffer and returns
  `(hit, buffer')`; `hit` is the C++ `int` result as a `Bool`.
-/
import Core.Engine.Geometry.Primitives
import Core.Engine.Geometry.BoxOps
import Core.Engine.Geometry.MeshOctree

namespace Forever
namespace Engine

/-- `SSphereMeshCollide` (the buffer is threaded explicitly). -/
structure SphereMeshCollide where
  sphereCenterMesh : Vec3
  radius : B32
  materialA : LocalMaterial
  triangleNormal : Vec3
  triangleMaterial : LocalMaterial

namespace SphereMeshCollide

/-- `SSphereMeshCollide::EmitFeatureCollision`. -/
def emitFeatureCollision (ctx : SphereMeshCollide) (featurePointLocal : Vec3)
    (minDistanceSq : B32) (requireRadiusContainment : Bool) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  let featureToCenter := ctx.sphereCenterMesh.subtractForCollision featurePointLocal
  let distanceSq := featureToCenter.dot featureToCenter
  if (requireRadiusContainment && (ctx.radius * ctx.radius).lt distanceSq) ||
      !(minDistanceSq.lt distanceSq) then
    (false, buf)
  else
    let distance := sqrtf distanceSq
    let invDistance := f1 / distance
    let normal : Vec3 :=
      ⟨featureToCenter.x * invDistance, featureToCenter.y * invDistance,
       featureToCenter.z * invDistance⟩
    let distanceMinusRadius := distance - ctx.radius
    let penetrationScale := distanceMinusRadius * invDistance
    let penetration : Vec3 :=
      ⟨featureToCenter.x * penetrationScale, featureToCenter.y * penetrationScale,
       featureToCenter.z * penetrationScale⟩
    let separationAlongTriangleNormal := penetration.dot ctx.triangleNormal
    let c : Collision :=
      { impulseNormal := normal
        separation := ctx.triangleNormal.scaleForCollision separationAlongTriangleNormal
        contactPoint := featurePointLocal
        localMaterialA := ctx.materialA
        localMaterialB := ctx.triangleMaterial
        sphereMergePrimary := false
        extraNegated := ctx.triangleNormal }
    (true, buf.push c)

/-- `SSphereMeshCollide::EmitEndpointBCollision`. The second square root is the
asymmetric endpoint response of the C++ (`distance` is square-rooted again). -/
def emitEndpointBCollision (ctx : SphereMeshCollide) (featurePointLocal : Vec3)
    (minDistance : B32) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let featureToCenter := ctx.sphereCenterMesh.subtractForCollision featurePointLocal
  let distanceSq := featureToCenter.dot featureToCenter
  let distance := sqrtf distanceSq
  if (ctx.radius * ctx.radius).lt distance || !(minDistance.lt distance) then
    (false, buf)
  else
    let endpointDistance := sqrtf distance
    let invEndpointDistance := f1 / endpointDistance
    let normal : Vec3 :=
      ⟨featureToCenter.x * invEndpointDistance, featureToCenter.y * invEndpointDistance,
       featureToCenter.z * invEndpointDistance⟩
    let endpointDistanceMinusRadius := endpointDistance - ctx.radius
    let endpointPenetrationScale := endpointDistanceMinusRadius * invEndpointDistance
    let penetration : Vec3 :=
      ⟨featureToCenter.x * endpointPenetrationScale, featureToCenter.y * endpointPenetrationScale,
       featureToCenter.z * endpointPenetrationScale⟩
    let separationAlongTriangleNormal := penetration.dot ctx.triangleNormal
    let c : Collision :=
      { impulseNormal := normal
        separation := ctx.triangleNormal.scaleForCollision separationAlongTriangleNormal
        contactPoint := featurePointLocal
        localMaterialA := ctx.materialA
        localMaterialB := ctx.triangleMaterial
        sphereMergePrimary := false
        extraNegated := ctx.triangleNormal }
    (true, buf.push c)

/-- `SSphereMeshCollide::CollideTriangle(const GmVec3 vertices[3])`. `vertices`
holds the three corners. -/
def collideTriangle (ctx : SphereMeshCollide) (vertices : Array Vec3) (buf : CollisionBuffer) :
    Bool × CollisionBuffer := Id.run do
  let planeDistance :=
    (ctx.sphereCenterMesh.subtractForCollision vertices[0]!).dot ctx.triangleNormal
  if ctx.radius.lt planeDistance || planeDistance.lt f0 then
    return (false, buf)
  let edgeReach := sqrtf (ctx.radius * ctx.radius - planeDistance * planeDistance)
  let projectedPoint :=
    ctx.sphereCenterMesh.addForCollision (ctx.triangleNormal.scaleForCollision (-planeDistance))
  for edgeIndex in [0:3] do
    let nextIndex := if edgeIndex == 2 then 0 else edgeIndex + 1
    let edgeStart := vertices[edgeIndex]!
    let edgeEnd := vertices[nextIndex]!
    let edgeDir :=
      (edgeEnd.subtractForCollision edgeStart).normalizeForCollision
        PhysicsTolerance.surfaceDirectionLengthSquared
    let edgeNormal := edgeDir.cross ctx.triangleNormal
    let edgeDistance := (projectedPoint.subtractForCollision edgeStart).dot edgeNormal
    if edgeReach.lt edgeDistance then
      return (false, buf)
    if edgeDistance.gt f0 then
      let alongFromStart := (projectedPoint.subtractForCollision edgeStart).dot edgeDir
      if alongFromStart.lt f0 then
        return emitFeatureCollision ctx edgeStart PhysicsTolerance.surfaceDirectionLengthSquared true buf
      let alongFromEnd := (projectedPoint.subtractForCollision edgeEnd).dot edgeDir
      if !(f0.lt alongFromEnd) then
        let featurePoint :=
          projectedPoint.addForCollision (edgeNormal.scaleForCollision (-edgeDistance))
        return emitFeatureCollision ctx featurePoint PhysicsTolerance.collisionDistance false buf
      return emitEndpointBCollision ctx edgeEnd PhysicsTolerance.surfaceDirectionLengthSquared buf
  if planeDistance.gt f0 then
    let c : Collision :=
      { impulseNormal := ctx.triangleNormal
        separation := ctx.triangleNormal.scaleForCollision (planeDistance - ctx.radius)
        contactPoint := projectedPoint
        localMaterialA := ctx.materialA
        localMaterialB := ctx.triangleMaterial
        sphereMergePrimary := true
        extraNegated := ctx.triangleNormal }
    return (true, buf.push c)
  return (false, buf)

end SphereMeshCollide

/-- `TransformMeshCollisionsToWorldForGmSurf`: contacts from `firstNew` on are
rotated by the mesh rotation (normal and separation) and moved by the mesh iso
(contact point). -/
def transformMeshCollisionsToWorld (buf : CollisionBuffer) (firstNew : Nat) (meshIso : Iso4) :
    CollisionBuffer := Id.run do
  let mut out := buf
  for collisionIndex in [firstNew:buf.size] do
    let collision := out[collisionIndex]!
    let meshRotation := meshIso.rotation
    let collision := { collision with
      impulseNormal := collision.impulseNormal.multMat3 meshRotation }
    let collision := { collision with
      separation := collision.separation.multMat3 meshRotation }
    let collision := { collision with
      contactPoint := collision.contactPoint.multIso4 meshIso }
    out := out.set! collisionIndex collision
  return out

/-- `TransformEllipsoidMeshCollisionsToWorldForGmSurf`. -/
def transformEllipsoidMeshCollisionsToWorld (buf : CollisionBuffer) (firstNew : Nat)
    (unitContactToWorld unitNormalToWorld : Iso4) : CollisionBuffer := Id.run do
  let mut out := buf
  for collisionIndex in [firstNew:buf.size] do
    let collision := out[collisionIndex]!
    let collision := { collision with
      contactPoint := collision.contactPoint.multIso4 unitContactToWorld }
    let collision := { collision with
      impulseNormal := collision.impulseNormal.multEllipsoidMeshWorldNormalForGmSurf
        unitNormalToWorld.rotation }
    let collision := { collision with
      impulseNormal := collision.impulseNormal.normalizeForCollision
        PhysicsTolerance.surfaceDirectionLengthSquared }
    let collision := { collision with
      separation := collision.separation.multMat3 unitContactToWorld.rotation }
    out := out.set! collisionIndex collision
  return out

/-- The per-cell query of the sphere-vs-mesh walks. The non-optimized walk uses
`BoxAligned.testInter` (`sphereBox.TestInter(cell)`); the optimized walk uses
`OptimizedCpuBoundsIntersect(sphereBox, cell)`. Both walks share everything else. -/
def sphereMeshWalk (sphere meshLocated : Located) (buf0 : CollisionBuffer)
    (intersects : BoxAligned → BoxAligned → Bool) : Bool × CollisionBuffer := Id.run do
  let mesh := meshLocated.mesh
  let radius := sphere.sphereRadius
  let sphereToMesh0 := if sphere.enabled then sphere.iso else Iso4.setIdentity
  let sphereToMesh := if meshLocated.enabled then sphereToMesh0.multInverse meshLocated.iso
    else sphereToMesh0
  let zero : Vec3 := ⟨f0, f0, f0⟩
  let sphereHalf : Vec3 := ⟨radius, radius, radius⟩
  let sphereBox := (BoxAligned.fromCenterHalfExtents zero sphereHalf).mult sphereToMesh
  let sphereCenterMesh := sphereToMesh.translationForGmSurf
  let mut hit := false
  let mut buf := buf0
  let mut cellIndex := 0
  while cellIndex < mesh.octreeCells.size do
    let cell := mesh.octreeCell cellIndex
    if !intersects sphereBox cell.bounds then
      cellIndex := cellIndex + cell.subtreeEntryCount
      continue
    if cell.containsTriangle then
      let triangle := mesh.triangle cell.triangleIndexValue
      let vertices : Array Vec3 :=
        #[mesh.vertex triangle.vertexIndex[0]!, mesh.vertex triangle.vertexIndex[1]!,
          mesh.vertex triangle.vertexIndex[2]!]
      let ctx : SphereMeshCollide :=
        { sphereCenterMesh := sphereCenterMesh, radius := radius,
          materialA := sphere.localMaterial, triangleNormal := triangle.normal,
          triangleMaterial := triangle.material }
      let (ok, buf') := ctx.collideTriangle vertices buf
      buf := buf'
      if ok then
        hit := true
    cellIndex := cellIndex + 1
  if hit then
    buf := transformMeshCollisionsToWorld buf (buf0.size) meshLocated.iso
  return (hit, buf)

/-- `GmCollision_Sphere_Mesh`. -/
def gmCollisionSphereMesh (sphere meshLocated : Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  sphereMeshWalk sphere meshLocated buf (fun box cellBounds => box.testInter cellBounds)

/-- `OptimizedCpuBoundsIntersect(query, candidate)`: the per-axis test of the
optimized walk (`candidate` is the cell). -/
def optimizedCpuBoundsIntersect (query candidate : BoxAligned) : Bool :=
  if (candidate.halfExtents.z + query.halfExtents.z).lt
      (fabsf (candidate.center.z - query.center.z)) then
    false
  else if (candidate.halfExtents.y + query.halfExtents.y).lt
      (fabsf (candidate.center.y - query.center.y)) then
    false
  else
    !((candidate.halfExtents.x + query.halfExtents.x).lt
      (fabsf (candidate.center.x - query.center.x)))

/-- `GmCollision_Sphere_Mesh_OptimizedCpu`: the same walk over the mesh's raw
arrays, with `OptimizedCpuBoundsIntersect`. The sphere-vs-mesh callers outside the
module use this one. -/
def gmCollisionSphereMeshOptimizedCpu (sphere meshLocated : Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  sphereMeshWalk sphere meshLocated buf
    (fun query candidate => optimizedCpuBoundsIntersect query candidate)

/-- `GmCollision_Ellipsoid_Mesh`: the ellipsoid is mapped to the unit sphere, the
mesh triangles are walked in that space, and the contacts are mapped back. -/
def gmCollisionEllipsoidMesh (ellipsoid meshLocated : Located) (buf0 : CollisionBuffer) :
    Bool × CollisionBuffer := Id.run do
  let mesh := meshLocated.mesh
  let radii := ellipsoid.ellipsoidRadii
  let invRadii : Vec3 := ⟨f1 / radii.x, f1 / radii.y, f1 / radii.z⟩
  let ellipsoidToMesh0 := if ellipsoid.enabled then ellipsoid.iso else Iso4.setIdentity
  let ellipsoidToMesh :=
    if meshLocated.enabled then ellipsoidToMesh0.multInverse meshLocated.iso else ellipsoidToMesh0
  let zero : Vec3 := ⟨f0, f0, f0⟩
  let ellipsoidBox := (BoxAligned.fromCenterHalfExtents zero radii).mult ellipsoidToMesh
  let meshToEllipsoid := ellipsoidToMesh.setInverse
  let meshToUnitSphereTransform := meshToEllipsoid.scaleRowsForGmSurf invRadii
  let unitSphereContactToWorldTransform :=
    (Iso4.setNUScaleTrans radii zero).multInverse meshToEllipsoid |>.mult meshLocated.iso
  let unitSphereNormalToWorldTransform :=
    (Iso4.setNUScaleTrans invRadii zero).multInverse meshToEllipsoid |>.mult meshLocated.iso
  let mut hit := false
  let mut buf := buf0
  let mut cellIndex := 0
  while cellIndex < mesh.octreeCells.size do
    let cell := mesh.octreeCell cellIndex
    if !ellipsoidBox.testInter cell.bounds then
      cellIndex := cellIndex + cell.subtreeEntryCount
      continue
    if cell.containsTriangle then
      let triangle := mesh.triangle cell.triangleIndexValue
      let verticesUnit : Array Vec3 :=
        #[meshToUnitSphereTransform.setMultPointForGmSurf (mesh.vertex triangle.vertexIndex[0]!),
          meshToUnitSphereTransform.setMultPointForGmSurf (mesh.vertex triangle.vertexIndex[1]!),
          meshToUnitSphereTransform.setMultPointForGmSurf (mesh.vertex triangle.vertexIndex[2]!)]
      let edge01 := verticesUnit[1]!.subtractForCollision verticesUnit[0]!
      let edge02 := verticesUnit[2]!.subtractForCollision verticesUnit[0]!
      let normalX := edge02.z * edge01.y - edge02.y * edge01.z
      let normalY := edge01.z * edge02.x - edge02.z * edge01.x
      let normalZ := edge01.x * edge02.y - edge02.x * edge01.y
      let normalLenSq := (normalY * normalY + normalX * normalX) + normalZ * normalZ
      if normalLenSq.gt PhysicsTolerance.surfaceDirectionLengthSquared then
        let normalLen := sqrtf normalLenSq
        let invNormalLen := f1 / normalLen
        let unitTriangleNormal : Vec3 :=
          ⟨normalX * invNormalLen, normalY * invNormalLen, invNormalLen * normalZ⟩
        let firstNew := buf.size
        let ctx : SphereMeshCollide :=
          { sphereCenterMesh := zero, radius := f1, materialA := ellipsoid.localMaterial,
            triangleNormal := unitTriangleNormal, triangleMaterial := triangle.material }
        let (ok, buf') := ctx.collideTriangle verticesUnit buf
        buf := buf'
        if ok then
          buf := transformEllipsoidMeshCollisionsToWorld buf firstNew
            unitSphereContactToWorldTransform unitSphereNormalToWorldTransform
          hit := true
    cellIndex := cellIndex + 1
  return (hit, buf)

/-- `GmCollision_Box_Mesh`: the first triangle whose corners overlap the box in
box space produces one contact and ends the walk. -/
def gmCollisionBoxMesh (box meshLocated : Located) (buf0 : CollisionBuffer) :
    Bool × CollisionBuffer := Id.run do
  let mesh := meshLocated.mesh
  let boxCenter := box.boxCenter
  let boxHalfExtents := box.boxHalfExtents
  let boxToMesh0 := if box.enabled then box.iso else Iso4.setIdentity
  let boxToMesh :=
    if meshLocated.enabled then boxToMesh0.multInverse meshLocated.iso else boxToMesh0
  let boxQuery := (BoxAligned.fromCenterHalfExtents boxCenter boxHalfExtents).mult boxToMesh
  let mut cellIndex := 0
  while cellIndex < mesh.octreeCells.size do
    let cell := mesh.octreeCell cellIndex
    if !boxQuery.testInter cell.bounds then
      cellIndex := cellIndex + cell.subtreeEntryCount
      continue
    if cell.containsTriangle then
      let triangle := mesh.triangle cell.triangleIndexValue
      let meshVertices : Array Vec3 :=
        #[mesh.vertex triangle.vertexIndex[0]!, mesh.vertex triangle.vertexIndex[1]!,
          mesh.vertex triangle.vertexIndex[2]!]
      let boxLocalVertices : Array Vec3 := meshVertices.map (fun v =>
        (boxToMesh.inverseRotateTranslatedPointForGmSurf v).subtractForCollision boxCenter)
      let zero : Vec3 := ⟨f0, f0, f0⟩
      let localBox := BoxAligned.fromCenterHalfExtents zero boxHalfExtents
      if localBox.overlapsTriangleInLocalSpaceForGmSurf boxLocalVertices[0]! boxLocalVertices[1]!
          boxLocalVertices[2]! then
        let c : Collision :=
          { separation := zero
            contactPoint := meshVertices[0]!.multIso4 meshLocated.iso
            impulseNormal := triangle.normal.multMat3 meshLocated.iso.rotation
            localMaterialA := box.localMaterial
            localMaterialB := triangle.material }
        return (true, buf0.push c)
    cellIndex := cellIndex + 1
  return (false, buf0)

end Engine
end Forever
