/-
  Port of ForeverValidator `engine/physics/geometry/gmsurf_triangle_intersection.cpp`:
  triangle/triangle interval test, coplanar fallback, the paired octree
  traversal of two meshes, and `GmCollision_Mesh_Mesh`.

  `TriTri` returns the contact it emits (`none` when there is no hit) and
  `TreeTree` threads the state `(buffer, hit)` explicitly. The C++ early returns
  inside TreeTree are the `hit` checks below.
-/
import Core.Engine.Geometry.Primitives

namespace Forever
namespace Engine

/-- `TriTriInterval` (the projection of a triangle onto the intersection line
as `base + delta * scale` terms, see `buildNoDiv`). -/
structure TriTriInterval where
  base : B32 := f0
  delta0 : B32 := f0
  delta1 : B32 := f0
  scale0 : B32 := f0
  scale1 : B32 := f0
  coplanar : Bool := false
  deriving Inhabited

namespace TriTriInterval

/-- `TriTriInterval::BuildNoDiv`. -/
def buildNoDiv (axisCoord0 axisCoord1 axisCoord2 signedDist0 signedDist1 signedDist2 : B32) :
    TriTriInterval :=
  if !(f0.lt (signedDist0 * signedDist1)) then
    if !(f0.lt (signedDist0 * signedDist2)) then
      if f0.lt (signedDist1 * signedDist2) || !(signedDist0.eq f0) then
        { delta0 := (axisCoord1 - axisCoord0) * signedDist0
          delta1 := (axisCoord2 - axisCoord0) * signedDist0
          scale0 := signedDist0 - signedDist1
          scale1 := signedDist0 - signedDist2
          base := axisCoord0 }
      else if !(signedDist1.eq f0) then
        { delta0 := (axisCoord0 - axisCoord1) * signedDist1
          delta1 := (axisCoord2 - axisCoord1) * signedDist1
          scale0 := signedDist1 - signedDist0
          scale1 := signedDist1 - signedDist2
          base := axisCoord1 }
      else if !(signedDist2.eq f0) then
        { delta0 := (axisCoord0 - axisCoord2) * signedDist2
          delta1 := (axisCoord1 - axisCoord2) * signedDist2
          scale0 := signedDist2 - signedDist0
          scale1 := signedDist2 - signedDist1
          base := axisCoord2 }
      else
        { coplanar := true }
    else
      { delta0 := signedDist1 * (axisCoord0 - axisCoord1)
        delta1 := signedDist1 * (axisCoord2 - axisCoord1)
        scale0 := signedDist1 - signedDist0
        scale1 := signedDist1 - signedDist2
        base := axisCoord1 }
  else
    { delta0 := signedDist2 * (axisCoord0 - axisCoord2)
      delta1 := signedDist2 * (axisCoord1 - axisCoord2)
      scale0 := signedDist2 - signedDist0
      scale1 := signedDist2 - signedDist1
      base := axisCoord2 }

/-- `TriTriInterval::OverlapsScaled(rhs)`. Self's own fields are used where the
C++ names them unqualified (`base`, `delta*`, `scale*`). -/
def overlapsScaled (self rhs : TriTriInterval) : Bool :=
  let aScale := self.scale0 * self.scale1
  let bScale := rhs.scale0 * rhs.scale1
  let commonScale := aScale * bScale
  let intervalAStart0 := commonScale * self.base + bScale * self.delta0 * self.scale1
  let intervalAEnd0 := commonScale * self.base + bScale * self.delta1 * self.scale0
  let intervalBStart0 := commonScale * rhs.base + aScale * rhs.delta0 * rhs.scale1
  let intervalBEnd0 := commonScale * rhs.base + aScale * rhs.delta1 * rhs.scale0
  let (intervalAStart, intervalAEnd) :=
    if intervalAEnd0.lt intervalAStart0 then (intervalAEnd0, intervalAStart0)
    else (intervalAStart0, intervalAEnd0)
  let (intervalBStart, intervalBEnd) :=
    if intervalBEnd0.lt intervalBStart0 then (intervalBEnd0, intervalBStart0)
    else (intervalBStart0, intervalBEnd0)
  !(intervalAEnd.lt intervalBStart) && !(intervalBEnd.lt intervalAStart)

end TriTriInterval

/-- `CoplanarTriTriProjection`: the two axes kept when projecting onto a plane. -/
structure CoplanarTriTriProjection where
  axisU : Axis
  axisV : Axis

namespace CoplanarTriTriProjection

/-- `CoplanarTriTriProjection::FromNormal`: drops the dominant normal axis,
preferring to drop X, then Y, then Z. -/
def fromNormal (normal : Vec3) : CoplanarTriTriProjection :=
  let absX := surfCollisionAbsFloat normal.x
  let absY := surfCollisionAbsFloat normal.y
  let absZ := surfCollisionAbsFloat normal.z
  if !(absY.lt absX) then
    if !(absY.lt absZ) then ⟨.X, .Z⟩ else ⟨.X, .Y⟩
  else if absZ.lt absX then ⟨.Y, .Z⟩
  else ⟨.X, .Y⟩

/-- `CoplanarTriTriProjection::ProjectU`. -/
def projectU (self : CoplanarTriTriProjection) (v : Vec3) : B32 := v.component self.axisU

/-- `CoplanarTriTriProjection::ProjectV`. -/
def projectV (self : CoplanarTriTriProjection) (v : Vec3) : B32 := v.component self.axisV

/-- `CoplanarTriTriProjection::EdgeEdgeIntersectsInclusive`. -/
def edgeEdgeIntersectsInclusive (self : CoplanarTriTriProjection) (edgeAStart edgeAEnd
    edgeBStart edgeBEnd : Vec3) : Bool :=
  let ax := self.projectU edgeAEnd - self.projectU edgeAStart
  let ay := self.projectV edgeAEnd - self.projectV edgeAStart
  let bx := self.projectU edgeBStart - self.projectU edgeBEnd
  let byv := self.projectV edgeBStart - self.projectV edgeBEnd
  let cx := self.projectU edgeAStart - self.projectU edgeBStart
  let cy := self.projectV edgeAStart - self.projectV edgeBStart
  let determinant := ay * bx - ax * byv
  let firstParamNumerator := byv * cx - bx * cy
  if determinant.gt f0 then
    if firstParamNumerator.ge f0 && firstParamNumerator.le determinant then
      let secondParamNumerator := ax * cy - ay * cx
      secondParamNumerator.ge f0 && secondParamNumerator.le determinant
    else false
  else if determinant.lt f0 then
    if firstParamNumerator.le f0 && determinant.le firstParamNumerator then
      let secondParamNumerator := ax * cy - ay * cx
      secondParamNumerator.le f0 && determinant.le secondParamNumerator
    else false
  else false

/-- `CoplanarTriTriProjection::EdgeSignedArea`. -/
def edgeSignedArea (self : CoplanarTriTriProjection) (edgeStart edgeEnd point : Vec3) : B32 :=
  let edgeU := self.projectU edgeEnd - self.projectU edgeStart
  let edgeV := self.projectV edgeEnd - self.projectV edgeStart
  let pointU := self.projectU point - self.projectU edgeStart
  let pointV := self.projectV point - self.projectV edgeStart
  edgeV * pointU - edgeU * pointV

/-- `CoplanarTriTriProjection::PointStrictlyInsideTri`. -/
def pointStrictlyInsideTri (self : CoplanarTriTriProjection) (point tri0 tri1 tri2 : Vec3) :
    Bool :=
  let side0 := self.edgeSignedArea tri0 tri1 point
  let side1 := self.edgeSignedArea tri1 tri2 point
  let side2 := self.edgeSignedArea tri2 tri0 point
  (side0 * side1).gt f0 && (side0 * side2).gt f0

end CoplanarTriTriProjection

/-- `GmCoplanarTriTri`: the coplanar triangle test in the projection plane. -/
def gmCoplanarTriTri (normal triA0 triA1 triA2 triB0 triB1 triB2 : Vec3) : Bool :=
  let projection := CoplanarTriTriProjection.fromNormal normal
  let triA : Array Vec3 := #[triA0, triA1, triA2]
  let triB : Array Vec3 := #[triB0, triB1, triB2]
  let edgePairHit := [0, 1, 2].any fun edgeA =>
    let nextA := if edgeA == 2 then 0 else edgeA + 1
    [0, 1, 2].any fun edgeB =>
      let nextB := if edgeB == 2 then 0 else edgeB + 1
      projection.edgeEdgeIntersectsInclusive triA[edgeA]! triA[nextA]! triB[edgeB]! triB[nextB]!
  edgePairHit ||
    projection.pointStrictlyInsideTri triA[0]! triB[0]! triB[1]! triB[2]! ||
    projection.pointStrictlyInsideTri triB[0]! triA[0]! triA[1]! triA[2]!

/-- The per-pair context `SMeshMeshCollide` (its `hit` and collision buffer are
state, see `MeshPairState`). -/
structure MeshPair where
  meshA : Mesh
  meshB : Mesh
  isoA : Iso4
  bToA : Iso4
  absBToARotation : Mat3

/-- `SMeshMeshCollide`'s mutable state. -/
structure MeshPairState where
  buf : CollisionBuffer
  hit : Bool := false

/-- `SMeshMeshCollide::EmitCollision`, as the contact built for the triangle
pair (vertex 0 of A's triangle as the contact point; B's normal in A then world). -/
def emitMeshCollision (meshA : Mesh) (isoA bToA : Iso4) (triangleA triangleB : MeshTriangle) :
    Collision :=
  let contactPoint := (meshA.vertex (triangleA.vertexIndex[0]!)).multIso4 isoA
  let impulseNormal := (triangleB.normal.multMat3 bToA.rotation).multMat3 isoA.rotation
  { separation := Vec3.zero
    contactPoint := contactPoint
    impulseNormal := impulseNormal
    localMaterialA := triangleA.material
    localMaterialB := triangleB.material }

namespace MeshPair

/-- `SMeshMeshCollide::EmitCollision`. -/
def emitCollision (ctx : MeshPair) (triangleA triangleB : MeshTriangle) : Collision :=
  emitMeshCollision ctx.meshA ctx.isoA ctx.bToA triangleA triangleB

/-- `SMeshMeshCollide::TriTri`: the contact of one leaf pair, or `none`. -/
def triTri (ctx : MeshPair) (cellA cellB : OctreeCell) : Option Collision :=
  let triangleA := ctx.meshA.triangle cellA.triangleIndexValue
  let triangleB := ctx.meshB.triangle cellB.triangleIndexValue
  let a0 := ctx.meshA.vertex (triangleA.vertexIndex[0]!)
  let a1 := ctx.meshA.vertex (triangleA.vertexIndex[1]!)
  let a2 := ctx.meshA.vertex (triangleA.vertexIndex[2]!)
  let b0 := (ctx.meshB.vertex (triangleB.vertexIndex[0]!)).multIso4 ctx.bToA
  let b1 := (ctx.meshB.vertex (triangleB.vertexIndex[1]!)).multIso4 ctx.bToA
  let b2 := (ctx.meshB.vertex (triangleB.vertexIndex[2]!)).multIso4 ctx.bToA
  let normalA := (a1.subtractForCollision a0).cross (a2.subtractForCollision a0)
  let planeA := -(normalA.dot a0)
  let dBA0 := normalA.dot b0 + planeA
  let dBA1 := normalA.dot b1 + planeA
  let dBA2 := normalA.dot b2 + planeA
  if f0.lt (dBA0 * dBA1) && f0.lt (dBA0 * dBA2) then
    none
  else
    let normalB := (b1.subtractForCollision b0).cross (b2.subtractForCollision b0)
    let planeB := -(normalB.dot b0)
    let dAB0 := normalB.dot a0 + planeB
    let dAB1 := normalB.dot a1 + planeB
    let dAB2 := normalB.dot a2 + planeB
    if f0.lt (dAB0 * dAB1) && f0.lt (dAB0 * dAB2) then
      none
    else
      let lineDir := normalA.cross normalB
      -- Dominant axis of the line direction, ties keep the earlier axis.
      let absYl := surfCollisionAbsFloat lineDir.y
      let (axis0, maxAbs0) : Axis × B32 :=
        if (surfCollisionAbsFloat lineDir.x).lt absYl then (.Y, absYl)
        else (.X, surfCollisionAbsFloat lineDir.x)
      let axis : Axis :=
        if maxAbs0.lt (surfCollisionAbsFloat lineDir.z) then .Z else axis0
      let intervalA := TriTriInterval.buildNoDiv
        (a0.component axis) (a1.component axis) (a2.component axis) dAB0 dAB1 dAB2
      if intervalA.coplanar then
        if !gmCoplanarTriTri normalA a0 a1 a2 b0 b1 b2 then none
        else some (emitMeshCollision ctx.meshA ctx.isoA ctx.bToA triangleA triangleB)
      else
        let intervalB := TriTriInterval.buildNoDiv
          (b0.component axis) (b1.component axis) (b2.component axis) dBA0 dBA1 dBA2
        if intervalB.coplanar then
          if !gmCoplanarTriTri normalA a0 a1 a2 b0 b1 b2 then none
          else some (emitMeshCollision ctx.meshA ctx.isoA ctx.bToA triangleA triangleB)
        else if !(intervalA.overlapsScaled intervalB) then none
        else some (emitMeshCollision ctx.meshA ctx.isoA ctx.bToA triangleA triangleB)

mutual

/-- `SMeshMeshCollide::TreeTree(cellIndexA, cellIndexB)`. Recursion over the two
octrees; the C++ `return` statements are the early exits here. Termination
follows the subtree sizes, so this is `partial` (the sizes are data). -/
partial def treeTree (ctx : MeshPair) (cellIndexA cellIndexB : Nat) (st : MeshPairState) :
    MeshPairState :=
  let cellA := ctx.meshA.octreeCell cellIndexA
  let cellB := ctx.meshB.octreeCell cellIndexB
  if !cellA.bounds.overlapsOrientedRelativeTo cellB.bounds ctx.bToA ctx.absBToARotation then
    st
  else
    let leafA := cellA.containsTriangle
    let leafB := cellB.containsTriangle
    let st : MeshPairState :=
      if leafA && leafB then
        match ctx.triTri cellA cellB with
        | some c => { buf := st.buf.push c, hit := true }
        | none => st
      else st
    if st.hit then st
    else if !leafA && (leafB || cellA.subtreeEntryCount > cellB.subtreeEntryCount) then
      let stop := cellIndexA + cellA.subtreeEntryCount
      childLoopA ctx cellIndexA cellIndexB (cellIndexA + 1) stop st
    else if !leafB then
      let stop := cellIndexB + cellB.subtreeEntryCount
      childLoopB ctx cellIndexA cellIndexB (cellIndexB + 1) stop st
    else st

/-- The `for (child = cellIndexA + 1; child < end;)` loop over A's children. -/
partial def childLoopA (ctx : MeshPair) (cellIndexA cellIndexB child stop : Nat)
    (st : MeshPairState) : MeshPairState :=
  if child < stop then
    let st := treeTree ctx child cellIndexB st
    if st.hit then st
    else childLoopA ctx cellIndexA cellIndexB
      (child + (ctx.meshA.octreeCell child).subtreeEntryCount) stop st
  else st

/-- The `for (child = cellIndexB + 1; child < end;)` loop over B's children. -/
partial def childLoopB (ctx : MeshPair) (cellIndexA cellIndexB child stop : Nat)
    (st : MeshPairState) : MeshPairState :=
  if child < stop then
    let st := treeTree ctx cellIndexA child st
    if st.hit then st
    else childLoopB ctx cellIndexA cellIndexB
      (child + (ctx.meshB.octreeCell child).subtreeEntryCount) stop st
  else st

end

end MeshPair

/-- `GmCollision_Mesh_Mesh`. -/
def gmCollisionMeshMesh (a b : Located) (buf : CollisionBuffer) : Bool × CollisionBuffer :=
  let bToA := b.iso.multInverse a.iso
  let r := bToA.rotation
  let absBToA : Mat3 :=
    ⟨⟨fabsf r.basisX.x, fabsf r.basisX.y, fabsf r.basisX.z⟩,
     ⟨fabsf r.basisY.x, fabsf r.basisY.y, fabsf r.basisY.z⟩,
     ⟨fabsf r.basisZ.x, fabsf r.basisZ.y, fabsf r.basisZ.z⟩⟩
  let ctx : MeshPair :=
    { meshA := a.mesh, meshB := b.mesh, isoA := a.iso, bToA := bToA,
      absBToARotation := absBToA }
  let st := ctx.treeTree 0 0 { buf := buf, hit := false }
  (st.hit, st.buf)

end Engine
end Forever
