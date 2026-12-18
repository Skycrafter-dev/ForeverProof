/-
  Port of ForeverValidator `engine/physics/geometry/gmsurf_shape_intersections.cpp`:
  primitive-pair collision tests (sphere/sphere, sphere/ellipsoid, sphere/box,
  box/box, sphere/polygon, ellipsoid/polygon) and the contact construction.

  Each function that appends contacts takes the buffer and returns
  `(result, buffer')`. A `false` result leaves the buffer untouched, as in C++
  where no `AddCollision` happens.
-/
import Core.Engine.Geometry.Primitives

namespace Forever
namespace Engine

/-- `SSpherePolygonCollide` (the per-pair context). The buffer is threaded
through `emitFeatureCollision` explicitly. -/
structure SpherePolygonCollide where
  sphere : Located
  polygon : Located
  poly : Polygon
  sphereCenterLocal : Vec3

namespace SpherePolygonCollide

/-- `SSpherePolygonCollide::EmitFeatureCollision`. -/
def emitFeatureCollision (ctx : SpherePolygonCollide) (featurePointLocal : Vec3)
    (rejectIfOutsideRadius : Bool) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let radius := ctx.sphere.sphereRadius
  let centerToFeature := ctx.sphereCenterLocal.subtractForCollision featurePointLocal
  let distance := sqrtf (centerToFeature.dot centerToFeature)
  if rejectIfOutsideRadius && radius.lt distance then
    (false, buf)
  else
    let scale := (distance - radius) * (f1 / distance)
    let scaledDelta := centerToFeature.scaleForCollision scale
    let separationAlongNormal := ctx.poly.normal.dot scaledDelta
    let c : Collision :=
      { impulseNormal := ctx.poly.normal
        contactPoint := featurePointLocal
        separation := ctx.poly.normal.scaleForCollision separationAlongNormal }
    let c := c.finalizePolygonCollisionForGmSurf ctx.polygon true
    let c := c.finishPolygonMaterialsForGmSurf ctx.sphere ctx.polygon
    (true, buf.push c)

end SpherePolygonCollide

/-- `GmCollision_NotHandled`. -/
def gmCollisionNotHandled (_a _b : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  (false, buf)

/-- `GmCollision_Sphere_Sphere`. -/
def gmCollisionSphereSphere (a b : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let centerA := a.iso.translationForGmSurf
  let centerB := b.iso.translationForGmSurf
  let deltaAB := centerB.subtractForCollision centerA
  let radiusA := a.sphereRadius
  let radiusB := b.sphereRadius
  let radiusSum := radiusA + radiusB
  let distanceSq := deltaAB.dot deltaAB
  if !(distanceSq.lt (radiusSum * radiusSum)) then
    (false, buf)
  else
    let distance := sqrtf distanceSq
    let c : Collision :=
      if !(PhysicsTolerance.collisionDistance.lt distance) then
        { impulseNormal := ⟨f0, flit "-1.0", f0⟩
          separation := ⟨f0, radiusB, f0⟩
          contactPoint := centerA }
      else
        let unitAB := deltaAB.scaleForCollision (f1 / distance)
        { impulseNormal := unitAB.scaleForCollision (flit "-1.0")
          separation := unitAB.scaleForCollision (radiusSum - distance)
          contactPoint :=
            ⟨centerA.x + radiusA * unitAB.x,
             centerA.y + radiusA * unitAB.y,
             centerA.z + radiusA * unitAB.z⟩ }
    let c := { c with localMaterialA := a.localMaterial, localMaterialB := b.localMaterial }
    (true, buf.push c)

/-- `GmCollision_Sphere_Ellipsoid`. -/
def gmCollisionSphereEllipsoid (sphere ellipsoid : Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer :=
  let sphereCenter := sphere.iso.translationForGmSurf
  let ellipsoidCenter := ellipsoid.iso.translationForGmSurf
  let deltaSphereToEllipsoid := ellipsoidCenter.subtractForCollision sphereCenter
  let sphereRadius := sphere.sphereRadius
  let ellipsoidBoundRadius := ellipsoid.ellipsoidBoundRadius
  let radiusSum := sphereRadius + ellipsoidBoundRadius
  let distanceSq := deltaSphereToEllipsoid.dot deltaSphereToEllipsoid
  if !(distanceSq.lt (radiusSum * radiusSum)) then
    (false, buf)
  else
    let distance := sqrtf distanceSq
    let c : Collision :=
      if !(PhysicsTolerance.collisionDistance.lt distance) then
        { impulseNormal := ⟨f0, flit "-1.0", f0⟩
          separation := ⟨f0, radiusSum, f0⟩
          contactPoint := sphereCenter }
      else
        let unitSphereToEllipsoid := deltaSphereToEllipsoid.scaleForCollision (f1 / distance)
        { impulseNormal := unitSphereToEllipsoid.scaleForCollision (flit "-1.0")
          separation := unitSphereToEllipsoid.scaleForCollision (radiusSum - distance)
          contactPoint :=
            ⟨sphereCenter.x + sphereRadius * unitSphereToEllipsoid.x,
             sphereCenter.y + sphereRadius * unitSphereToEllipsoid.y,
             sphereCenter.z + sphereRadius * unitSphereToEllipsoid.z⟩ }
    let c := { c with localMaterialA := sphere.localMaterial,
                       localMaterialB := ellipsoid.localMaterial }
    (true, buf.push c)

/-- `GmCollision_Sphere_Box`. -/
def gmCollisionSphereBox (sphere box : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let sphereCenter := sphere.iso.translationForGmSurf
  let boxWorldCenter := box.iso.translationForGmSurf
  let sphereLocal :=
    (sphereCenter.subtractForCollision boxWorldCenter).multTransposeMat3 box.iso.rotation
  let boxCenter := box.boxCenter
  let boxHalfExtents := box.boxHalfExtents
  let boxMin := boxCenter.subtractForCollision boxHalfExtents
  let boxMax : Vec3 :=
    ⟨boxCenter.x + boxHalfExtents.x,
     boxCenter.y + boxHalfExtents.y,
     boxCenter.z + boxHalfExtents.z⟩
  if boxMin.x.le sphereLocal.x && sphereLocal.x.le boxMax.x &&
      boxMin.y.le sphereLocal.y && sphereLocal.y.le boxMax.y &&
      boxMin.z.le sphereLocal.z && sphereLocal.z.le boxMax.z then
    (false, buf)
  else
    -- (axis, faceCoord) of the first violated face, in the C++ test order.
    let face : Option (Nat × B32) :=
      if sphereLocal.x.lt boxMin.x then some (0, boxMin.x)
      else if sphereLocal.x.gt boxMax.x then some (0, boxMax.x)
      else if sphereLocal.y.lt boxMin.y then some (1, boxMin.y)
      else if sphereLocal.y.gt boxMax.y then some (1, boxMax.y)
      else if sphereLocal.z.lt boxMin.z then some (2, boxMin.z)
      else if sphereLocal.z.gt boxMax.z then some (2, boxMax.z)
      else none
    match face with
    | none => (false, buf)
    | some (axis, faceCoord) =>
      let sphereRadius := sphere.sphereRadius
      let sphereRadiusSq := sphereRadius * sphereRadius
      let axisDelta :=
        if axis == 0 then sphereLocal.x - faceCoord
        else if axis == 1 then sphereLocal.y - faceCoord
        else sphereLocal.z - faceCoord
      if sphereRadiusSq.lt (axisDelta * axisDelta) then
        (false, buf)
      else
        let closestLocal : Vec3 :=
          ⟨if axis == 0 then faceCoord
            else BoxAligned.clampScalarForGmSurf sphereLocal.x boxMin.x boxMax.x,
           if axis == 1 then faceCoord
            else BoxAligned.clampScalarForGmSurf sphereLocal.y boxMin.y boxMax.y,
           if axis == 2 then faceCoord
            else BoxAligned.clampScalarForGmSurf sphereLocal.z boxMin.z boxMax.z⟩
        let localDelta := sphereLocal.subtractForCollision closestLocal
        if (localDelta.dot localDelta).gt sphereRadiusSq then
          (false, buf)
        else
          let contactPoint := closestLocal.multIso4 box.iso
          let contactToSphere := sphereCenter.subtractForCollision contactPoint
          let distance := sqrtf (contactToSphere.dot contactToSphere)
          let normal := contactToSphere.scaleForCollision (f1 / distance)
          let penetrationScale := distance - sqrtf sphereRadiusSq
          let c : Collision :=
            { contactPoint := contactPoint
              impulseNormal := normal
              separation := normal.scaleForCollision penetrationScale
              localMaterialA := sphere.localMaterial
              localMaterialB := box.localMaterial }
          (true, buf.push c)

/-- `GmCollision_Box_Box`. -/
def gmCollisionBoxBox (a b : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let bInA := b.iso.multInverse a.iso
  let r := bInA.rotation
  let absBInA : Mat3 :=
    ⟨⟨fabsf r.basisX.x, fabsf r.basisX.y, fabsf r.basisX.z⟩,
     ⟨fabsf r.basisY.x, fabsf r.basisY.y, fabsf r.basisY.z⟩,
     ⟨fabsf r.basisZ.x, fabsf r.basisZ.y, fabsf r.basisZ.z⟩⟩
  let boxA := BoxAligned.fromCenterHalfExtents a.boxCenter a.boxHalfExtents
  let boxB := BoxAligned.fromCenterHalfExtents b.boxCenter b.boxHalfExtents
  if !(boxA.overlapsOrientedRelativeTo boxB bInA absBInA) then
    (false, buf)
  else
    let c : Collision :=
      { contactPoint := a.iso.translationForGmSurf
        separation := Vec3.zero
        impulseNormal := ⟨f1, f0, f0⟩
        localMaterialA := a.localMaterial
        localMaterialB := b.localMaterial }
    (true, buf.push c)

/-- `GmCollision_Sphere_Polygon`. -/
def gmCollisionSpherePolygon (sphere polygon : Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer := Id.run do
  let poly := polygon.polygon
  let radius := sphere.sphereRadius
  let mut sphereCenter : Vec3 := Vec3.zero
  if sphere.enabled then
    sphereCenter := sphere.iso.translationForGmSurf
  if polygon.enabled then
    sphereCenter := sphereCenter.multInverseIso4LocalForGmSurf polygon.iso
  let ctx : SpherePolygonCollide :=
    { sphere := sphere, polygon := polygon, poly := poly, sphereCenterLocal := sphereCenter }
  let sphereFromVertex0 := sphereCenter.subtractForCollision (poly.vertices[0]!)
  let planeDistance := sphereFromVertex0.dot poly.normal
  if radius.lt planeDistance then
    return (false, buf)
  if planeDistance.lt f0 && !poly.backSide then
    return (false, buf)
  let edgeReach := sqrtf (radius * radius - planeDistance * planeDistance)
  let projectedPoint :=
    sphereCenter.addForCollision (poly.normal.scaleForCollision (-planeDistance))
  for vertexIndex in [0:poly.vertexCount] do
    let nextVertexIndex := if vertexIndex == poly.vertexCount - 1 then 0 else vertexIndex + 1
    let vi := poly.vertices[vertexIndex]!
    let vj := poly.vertices[nextVertexIndex]!
    let edgeDir :=
      (vj.subtractForCollision vi).normalizeForCollision
        PhysicsTolerance.surfaceDirectionLengthSquared
    let edgeNormal := edgeDir.cross poly.normal
    let edgeDistance := (projectedPoint.subtractForCollision vi).dot edgeNormal
    if edgeReach.lt edgeDistance then
      return (false, buf)
    if !(planeDistance.lt f0) then
      if edgeDistance.gt f0 then
        let alongFromStart := (projectedPoint.subtractForCollision vi).dot edgeDir
        if alongFromStart.lt f0 then
          return ctx.emitFeatureCollision vi true buf
        let alongFromEnd := (projectedPoint.subtractForCollision vj).dot edgeDir
        if !(f0.lt alongFromEnd) then
          let featurePoint :=
            projectedPoint.addForCollision (edgeNormal.scaleForCollision (-edgeDistance))
          return ctx.emitFeatureCollision featurePoint false buf
        return ctx.emitFeatureCollision vj true buf
    else if edgeDistance.gt f0 then
      return (false, buf)
  -- The contact is built in the appended slot; nothing above was appended.
  let c : Collision :=
    if !(f0.lt planeDistance) then
      let c0 : Collision :=
        { impulseNormal := poly.normal.scaleForCollision (flit "-1.0")
          separation := poly.normal.scaleForCollision (planeDistance - radius) }
      let c0 := c0.finalizePolygonCollisionForGmSurf polygon false
      { c0 with contactPoint := projectedPoint }
    else
      let c0 : Collision :=
        { impulseNormal := poly.normal
          separation := poly.normal.scaleForCollision (planeDistance - radius)
          contactPoint := projectedPoint }
      c0.finalizePolygonCollisionForGmSurf polygon true
  let c := c.finishPolygonMaterialsForGmSurf sphere polygon
  return (true, buf.push c)

/-- `GmCollision_Ellipsoid_Polygon`. -/
def gmCollisionEllipsoidPolygon (ellipsoid polygon : Located) (buf : CollisionBuffer) :
    Bool × CollisionBuffer := Id.run do
  let poly := polygon.polygon
  let radii := ellipsoid.ellipsoidRadii
  let mut ellipsoidCenter : Vec3 := Vec3.zero
  if ellipsoid.enabled then
    ellipsoidCenter := ellipsoid.iso.translationForGmSurf
  if polygon.enabled then
    ellipsoidCenter := ellipsoidCenter.multInverseIso4LocalForGmSurf polygon.iso
  let planeDistance :=
    (ellipsoidCenter.subtractForCollision (poly.vertices[0]!)).dot poly.normal
  let boundRadius := ellipsoid.ellipsoidBoundRadius
  if boundRadius.lt planeDistance then
    return (false, buf)
  if planeDistance.lt f0 && !poly.backSide then
    return (false, buf)
  -- `GmIso4 baseIso`: the polygon's frame, or identity, then inverted ellipsoid frame.
  let baseIso0 : Iso4 := if polygon.enabled then polygon.iso else Iso4.setIdentity
  let baseIso : Iso4 := if ellipsoid.enabled then baseIso0.multInverse ellipsoid.iso else baseIso0
  let invRadii : Vec3 := ⟨f1 / radii.x, f1 / radii.y, f1 / radii.z⟩
  let unitFromPolygon := baseIso.scaleRowsForGmSurf invRadii
  -- tempPolygon: vertices[0..3] zeroed, then the first vertexCount transformed.
  let mut tempVertices : Array Vec3 := #[Vec3.zero, Vec3.zero, Vec3.zero, Vec3.zero]
  for vertexIndex in [0:poly.vertexCount] do
    tempVertices := tempVertices.set! vertexIndex
      ((poly.vertices[vertexIndex]!).multIso4 unitFromPolygon)
  let tempPoly : Polygon :=
    { vertices := tempVertices
      vertexCount := poly.vertexCount
      normal := Vec3.zero
      backSide := poly.backSide }
  let tempPoly := tempPoly.computeNormalFromVertices
  let tempSphere : Located :=
    { surf := { material := ellipsoid.localMaterial, shape := .sphere f1 }
      iso := Iso4.setIdentity
      enabled := false }
  let tempPolygonLocated : Located :=
    { surf := { material := polygon.surf.material, shape := .polygon tempPoly }
      iso := Iso4.setIdentity
      enabled := false }
  let firstNew := buf.size
  let (okSphere, bufAfter) := gmCollisionSpherePolygon tempSphere tempPolygonLocated buf
  if !okSphere then
    return (false, bufAfter)
  let zero := Vec3.zero
  let polygonFromUnit := (Iso4.setNUScaleTrans radii zero).multInverse baseIso
  let normalFromUnit := (Iso4.setNUScaleTrans invRadii zero).multInverse baseIso
  let mut result := bufAfter
  for collisionIndex in [firstNew:bufAfter.size] do
    result := result.modify collisionIndex fun c =>
      { c with
        contactPoint := c.contactPoint.multIso4 polygonFromUnit,
        separation := c.separation.multMat3 polygonFromUnit.rotation,
        impulseNormal := c.impulseNormal.transformAndNormalizeDirectionForGmSurf
          normalFromUnit PhysicsTolerance.surfaceDirectionLengthSquared,
        extraNegated := c.extraNegated.transformAndNormalizeDirectionForGmSurf
          normalFromUnit PhysicsTolerance.surfaceDirectionLengthSquared }
  return (true, result)

end Engine
end Forever
