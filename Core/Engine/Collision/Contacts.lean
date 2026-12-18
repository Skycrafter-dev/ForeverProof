/-
  Port of the contact and impulse code of ForeverValidator's collision module:
  * `collision_contact_payload.cpp`: the `CHmsCorpus` local-frame payload helpers and the
    `CHmsPhysicalContact` initialisers.
  * `collision_contact_routing.cpp` is in Collision/Zone.lean (sphere contacts, tagging).
  * `collision_response.cpp`: `CHmsZoneDynamic::ComputeCollisionResponse`.
  * `solve_impulse.cpp`: `CHmsZoneDynamic::SolveImpulse`, `CHmsCorpus::*ForSolveImpulse`,
    `CHmsDyna::AngularEffectiveMassTermForSolveImpulse`, `SHmsPhysicalCollision::
    NegateContactGeometryForBodyB`.

  A `CHmsPhysicalContact` is a stack object in C++; here it is a value (`PhysContact`) that
  the functions take and return. The absorb callback (`CHmsItem::RunAbsorbContactCallback`,
  user code) is an event with the constant contact id 0 and does not change the value
  (the Dynamics-layer convention, see Dynamics/Item.lean).
-/
import Core.Engine.Collision.Sorting
import Core.Engine.Dynamics.Item

namespace Forever
namespace Engine

/-- The callback argument for `RunAbsorbContactCallback(contact)`: contacts are values here. -/
def absorbContactArg : Option Nat := some 0

/-- The default group pair table (`CHmsItem::DefaultCollisionGroupPairs`, collision_groups.cpp). -/
def defaultCollisionGroupPairs : Array CollisionGroupPair :=
  #[⟨3, 1, false, false, true⟩, ⟨2, 4, false, true, false⟩, ⟨3, 3, true, true, true⟩,
    ⟨3, 4, true, true, true⟩, ⟨1, 5, false, true, false⟩]

/-- The pair of a collision (`CollisionGroupPair()`); the C++ dereferences a null pointer when
    the collision has none (not reachable by the ported scheduling), the port uses entry 0. -/
def pairOf (c : PhysCollision) : CollisionGroupPair :=
  defaultCollisionGroupPairs[c.groupPair.getD 0]!

namespace SolveImpulse

/-- `kImpulseSpeedEpsilon` (solve_impulse.cpp). -/
def kImpulseSpeedEpsilon : B32 := flit "1.0e-5"

/-- `SplitEqualPriorityReplacement`: `replacementA = separation * (-massB / (massB + massA))`,
    `replacementB = separation * (massA / (massB + massA))`. -/
def splitEqualPriorityReplacement (collision : PhysCollision) (massA massB : B32) :
    Vec3 × Vec3 :=
  let invSum := f1 / (massB + massA)
  let scaleA := (-massB) * invSum
  let scaleB := massA * invSum
  let replacementA : Vec3 := ⟨collision.separation.x * scaleA, scaleA * collision.separation.y,
                              scaleA * collision.separation.z⟩
  let replacementB : Vec3 := ⟨collision.separation.x * scaleB, scaleB * collision.separation.y,
                              scaleB * collision.separation.z⟩
  (replacementA, replacementB)

end SolveImpulse

/-- `ClampTangentSpeedForSolveImpulse` (solve_impulse.cpp, static). -/
def clampTangentSpeedForSolveImpulse (speed normal : Vec3) (materialFrictionProduct : B32) : Vec3 :=
  let normalSpeed := normal.z * speed.z + normal.x * speed.x + normal.y * speed.y
  let normalComponent : Vec3 := ⟨normal.x * normalSpeed, normal.y * normalSpeed,
                                 normalSpeed * normal.z⟩
  let tangent0 : Vec3 := ⟨speed.x - normalComponent.x, speed.y - normalComponent.y,
                          speed.z - normalComponent.z⟩
  let normalLenSq := Vec3.lengthSquaredYXZ normalComponent
  let normalLen := sqrtf normalLenSq
  let tangentLenSq := Vec3.lengthSquaredYXZ tangent0
  let tangentLen := sqrtf tangentLenSq
  let tangentLimit := normalLen * materialFrictionProduct
  let tangent :=
    if tangentLen.gt tangentLimit then
      let tangentClampScale := tangentLimit / tangentLen
      ({ x := tangentClampScale * tangent0.x, y := tangent0.y * tangentClampScale,
         z := tangentClampScale * tangent0.z } : Vec3)
    else tangent0
  ⟨tangent.x + normalComponent.x, tangent.y + normalComponent.y, tangent.z + normalComponent.z⟩

/-- `CHmsDyna::AngularEffectiveMassTermForSolveImpulse(collision, unitImpulse, sideB)`. -/
def HmsDyna.angularEffectiveMassTermForSolveImpulse (d : HmsDyna) (collision : PhysCollision)
    (unitImpulse : Vec3) (sideB : Bool) : B32 :=
  let center := d.worldCenterOfMass d.currentState
  let contactLeverArm := Vec3.opSub collision.contactPoint center
  let angular0 := Vec3.cross contactLeverArm unitImpulse
  let angular := Vec3.setMultMat3 angular0 d.currentState.inverseInertiaWorld
  let angularAtPoint := Vec3.cross angular contactLeverArm
  let angularDot :=
    if sideB then Vec3.dot angularAtPoint unitImpulse
    else angularAtPoint.y * unitImpulse.y + angularAtPoint.x * unitImpulse.x +
      angularAtPoint.z * unitImpulse.z
  angularDot + d.inverseMass

namespace CHmsCorpus

/-- `CHmsCorpus::LocationForCollisionResponse()`: the body's current pose, or `localIso`. -/
def locationForCollisionResponse (c : Nat) : WM Iso4 := do
  let cr ← getCorpus c
  match cr.dyna with
  | none => return cr.localIso
  | some d => return Iso4.set d.currentState.rotation d.currentState.position

/-- `CHmsCorpus::TranslationForCollisionResponse()`. -/
def translationForCollisionResponse (c : Nat) : WM Vec3 := do
  return (← locationForCollisionResponse c).translation

/-- `CHmsCorpus::LocalImpulseNormalForCollisionResponse(collision, &before)` (the `before`
    out-parameter is unused by every caller and is not returned). -/
def localImpulseNormalForCollisionResponse (c : Nat) (collision : PhysCollision) : WM Vec3 := do
  let some i := (← getCorpus c).item | return Vec3.zero
  if !(← CHmsItem.requestsLocalContactPayloadForCollisionResponse i) then
    return Vec3.zero
  let localVec : Vec3 := ⟨collision.impulseNormal.x, collision.impulseNormal.y, collision.impulseNormal.z⟩
  return Vec3.multTransposeMat3 localVec (← locationForCollisionResponse c).rotation

/-- `CHmsCorpus::LocalContactPointForCollisionResponse(collision, &before)`. -/
def localContactPointForCollisionResponse (c : Nat) (collision : PhysCollision) : WM Vec3 := do
  let some i := (← getCorpus c).item | return Vec3.zero
  if !(← CHmsItem.requestsLocalContactPayloadForCollisionResponse i) then
    return Vec3.zero
  let translation ← translationForCollisionResponse c
  let localVec : Vec3 := ⟨collision.contactPoint.x - translation.x,
                       collision.contactPoint.y - translation.y,
                       collision.contactPoint.z - translation.z⟩
  return Vec3.multTransposeMat3 localVec (← locationForCollisionResponse c).rotation

/-- `CHmsCorpus::WantsAbsorbContactForCollisionResponse()`. -/
def wantsAbsorbContactForCollisionResponse (c : Nat) : WM Bool := do
  match (← getCorpus c).item with
  | some i => CHmsItem.wantsAbsorbContactCallback i
  | none => return false

/-- `CHmsCorpus::RunAbsorbContactForCollisionResponse(contact)`. -/
def runAbsorbContactForCollisionResponse (c : Nat) (contact : PhysContact) : WM PhysContact := do
  match (← getCorpus c).item with
  | some i => CHmsItem.runAbsorbContactCallbackWith i contact
  | none => return contact

/-- `CHmsCorpus::LocationForSolveImpulse()`: `localIso` without a body, else the current pose. -/
def locationForSolveImpulse (c : Nat) : WM Iso4 := locationForCollisionResponse c

/-- `CHmsCorpus::CollisionPointVelocityForSolveImpulse(point)`. -/
def collisionPointVelocityForSolveImpulse (c : Nat) (point : Vec3) : WM Vec3 := do
  match (← getCorpus c).dyna with
  | some d => return d.getSpeed point
  | none => return Vec3.zero

/-- `CHmsCorpus::UsesLinearImpulseOnlyForSolveImpulse()`. -/
def usesLinearImpulseOnlyForSolveImpulse (c : Nat) : WM Bool := do
  match (← getCorpus c).item with
  | some i => return (← CHmsItem.props i).forcePointDynamicCollisionResponse
  | none => return false

/-- `CHmsCorpus::RunContactHandlerAndApplyReplacementForSolveImpulse(contact, worldReplacement,
    relativeSpeed, sideAContact)`. Returns the contact, the (possibly rewritten) world
    replacement and relative speed. A null contact (`none`) leaves everything unchanged. -/
def runContactHandlerAndApplyReplacementForSolveImpulse (c : Nat) (contact : Option PhysContact)
    (worldReplacement relativeSpeed : Vec3) (sideAContact : Bool) :
    WM (Option PhysContact × Vec3 × Vec3) := do
  match contact with
  | none => return (none, worldReplacement, relativeSpeed)
  | some ct0 =>
    let location ← locationForSolveImpulse c
    let rotation := location.rotation
    let ct1 := { ct0 with accepted := true,
                          replacement := Vec3.multTransposeMat3 worldReplacement rotation }
    let speedIn := if sideAContact then Vec3.negated relativeSpeed else relativeSpeed
    let localSpeed := Vec3.multTransposeMat3 speedIn rotation
    let ct2 := { ct1 with localRelativeSpeed := localSpeed }
    let ct2' ← match (← getCorpus c).item with
      | some i => CHmsItem.runAbsorbContactCallbackWith i ct2
      | none => pure ct2
    let worldReplacement' :=
      if sideAContact then ct2'.replacement.localToWorldMat3SideAForSolveImpulse rotation
      else ct2'.replacement.localToWorldMat3ForSolveImpulse rotation
    let localRelativeSpeed' := Vec3.multMat3 ct2'.localRelativeSpeed rotation
    let ct3 := { ct2' with localRelativeSpeed := localRelativeSpeed' }
    let relativeSpeed' :=
      if sideAContact then Vec3.negated ct3.localRelativeSpeed else relativeSpeed
    return (some ct3, worldReplacement', relativeSpeed')

/-- `CHmsCorpus::ApplyImpulseForSolveImpulse(targetDyna, collision, speedAtPoint, restitution,
    materialFrictionProduct, sideB)` on this corpus's body (`targetDyna` is always the
    corpus's own dyna in the C++ call sites). -/
def applyImpulseForSolveImpulse (c : Nat) (collision : PhysCollision) (speedAtPoint : Vec3)
    (restitution materialFrictionProduct : B32) (sideB : Bool) : WM Unit := do
  let cr ← getCorpus c
  let some target := cr.dyna | return
  let normal := collision.impulseNormal
  let adjustedSpeed := clampTangentSpeedForSolveImpulse speedAtPoint normal materialFrictionProduct
  let negAdjustedSpeed : Vec3 := ⟨-adjustedSpeed.x, -adjustedSpeed.y, -adjustedSpeed.z⟩
  let speedLenSq := Vec3.lengthSquaredYXZ negAdjustedSpeed
  let speed := sqrtf speedLenSq
  if !(speed.gt SolveImpulse.kImpulseSpeedEpsilon) then
    return
  let invSpeed := f1 / speed
  let impulseDir : Vec3 := ⟨invSpeed * negAdjustedSpeed.x, negAdjustedSpeed.y * invSpeed,
                             invSpeed * negAdjustedSpeed.z⟩
  let usesLinearOnly ← usesLinearImpulseOnlyForSolveImpulse c
  let mut denominator := target.inverseMass
  if target.usesFullAngularDynamics && !usesLinearOnly then
    denominator := target.angularEffectiveMassTermForSolveImpulse collision impulseDir sideB
  let restitutionScale := speed * (restitution + f1)
  let impulseMagnitude := restitutionScale / denominator
  let impulse : Vec3 := ⟨impulseDir.x * impulseMagnitude, impulseDir.y * impulseMagnitude,
                          impulseMagnitude * impulseDir.z⟩
  if usesLinearOnly then
    modifyDyna c fun d => d.addImpulse impulse
  else
    modifyDyna c fun d => d.addImpulseAtPoint impulse collision.contactPoint

end CHmsCorpus

/-! ### Initialisers of `CHmsPhysicalContact` (collision_contact_payload.cpp) -/

namespace PhysContact

/-- `CHmsPhysicalContact::InitForCollisionAResponse(collision)`. -/
def initForCollisionAResponse (collision : PhysCollision) : WM PhysContact := do
  let a := collision.a.getD 0
  let localImpulseNormal ← CHmsCorpus.localImpulseNormalForCollisionResponse a collision
  let localContactPoint ← CHmsCorpus.localContactPointForCollisionResponse a collision
  return { owner := collision.a, contactTree := collision.treeA,
           ownMaterial := collision.materialA,
           localImpulseNormal := localImpulseNormal, localContactPoint := localContactPoint,
           localRelativeSpeed := Vec3.zero, replacement := Vec3.zero, accepted := false,
           peer := collision.b, peerCollisionTree := collision.treeB,
           peerMaterial := collision.materialB }

/-- `CHmsPhysicalContact::InitForCollisionBResponse(collision)`. -/
def initForCollisionBResponse (collision : PhysCollision) : WM PhysContact := do
  let b := collision.b.getD 0
  let localImpulseNormal ← CHmsCorpus.localImpulseNormalForCollisionResponse b collision
  let localContactPoint ← CHmsCorpus.localContactPointForCollisionResponse b collision
  return { owner := collision.b, contactTree := collision.treeB,
           ownMaterial := collision.materialB,
           localImpulseNormal := localImpulseNormal, localContactPoint := localContactPoint,
           localRelativeSpeed := Vec3.zero, replacement := Vec3.zero, accepted := false,
           peer := collision.a, peerCollisionTree := collision.treeA,
           peerMaterial := collision.materialA }

/-- `CHmsPhysicalContact::SetLocalRelativeSpeedForCollisionResponse(corpus, relSpeed)`. -/
def setLocalRelativeSpeedForCollisionResponse (ct : PhysContact) (c : Nat) (relSpeed : Vec3) :
    WM PhysContact := do
  match (← getCorpus c).item with
  | some i =>
    if (← CHmsItem.requestsLocalContactPayloadForCollisionResponse i) then
      let rot := (← CHmsCorpus.locationForCollisionResponse c).rotation
      return { ct with localRelativeSpeed := Vec3.multTransposeMat3 relSpeed rot }
    else return ct
  | none => return ct

end PhysContact

/-! ### solve_impulse.cpp -/

namespace CollSolve

/-- `CHmsZoneDynamic::SolveImpulse(sourceCollision, contactA, contactB)`. The collision is
    copied; the copy is negated for body B. Returns the two contacts as updated. -/
def solveImpulse (source : PhysCollision) (contactA contactB : Option PhysContact) :
    WM (Option PhysContact × Option PhysContact) := do
  let a := source.a.getD 0
  let b := source.b.getD 0
  let matA := PlugSurfaceMaterialData.forMaterial source.materialA
  let matB := PlugSurfaceMaterialData.forMaterial source.materialB
  let restitution := PlugSurfaceMaterialData.getRestitutionCoefWith matA matB
  let itemA := (← getCorpus a).item.getD 0
  let itemB := (← getCorpus b).item.getD 0
  let dynamicTypeA := (← CHmsItem.props itemA).dynamicType
  let dynamicTypeB := (← CHmsItem.props itemB).dynamicType
  let solidA := (← getItem itemA).solid.getD 0
  let solidB := (← getItem itemB).solid.getD 0
  let massA := (← get).solids[solidA]!.mass
  let massB := (← get).solids[solidB]!.mass
  let (replacementA0, replacementB0) :=
    if dynamicTypeB < dynamicTypeA then
      (Vec3.negated source.separation, Vec3.zero)
    else if dynamicTypeA < dynamicTypeB then
      (Vec3.zero, source.separation)
    else
      SolveImpulse.splitEqualPriorityReplacement source massA massB
  let speedA ← CHmsCorpus.collisionPointVelocityForSolveImpulse a source.contactPoint
  let speedB ← CHmsCorpus.collisionPointVelocityForSolveImpulse b source.contactPoint
  let relativeSpeed0 := Vec3.opSub speedB speedA
  let dynaA := (← getCorpus a).dyna.isSome
  let dynaB := (← getCorpus b).dyna.isSome
  let (contactA', replacementA, relativeSpeed1) ←
    CHmsCorpus.runContactHandlerAndApplyReplacementForSolveImpulse a contactA
      replacementA0 relativeSpeed0 true
  if dynaA then
    CHmsCorpus.modifyDyna a fun d => d.addReplacement replacementA
  let (contactB', replacementB, relativeSpeed2) ←
    CHmsCorpus.runContactHandlerAndApplyReplacementForSolveImpulse b contactB
      replacementB0 relativeSpeed1 false
  if dynaB then
    CHmsCorpus.modifyDyna b fun d => d.addReplacement replacementB
  let _ := relativeSpeed2
  let rejectedA := match contactA' with | some ct => !ct.accepted | none => false
  let rejectedB := match contactB' with | some ct => !ct.accepted | none => false
  if rejectedA || rejectedB then
    return (contactA', contactB')
  let materialFrictionProduct := matA.frictionCoef * matB.frictionCoef
  CHmsCorpus.applyImpulseForSolveImpulse a source speedA restitution materialFrictionProduct false
  let negated : PhysCollision := PhysCollision.negateContactGeometryForBodyB source
  CHmsCorpus.applyImpulseForSolveImpulse b negated speedB restitution materialFrictionProduct true
  return (contactA', contactB')

end CollSolve

namespace CollResponse

/-- `CHmsZoneDynamic::ComputeCollisionResponse(collisionBuffer)`. Sorts the buffer, then for
    each contact runs the contact handlers or the impulse solver, as the pair flags say. -/
def computeCollisionResponse (buf : Nat) : WM Unit := do
  CollHeap.bufSortForCollisionResponse buf
  let collisions ← CollHeap.getBuf buf
  for collision in collisions do
    let a := collision.a.getD 0
    let b := collision.b.getD 0
    let contactHandlerA ← CHmsCorpus.wantsAbsorbContactForCollisionResponse a
    let contactHandlerB ← CHmsCorpus.wantsAbsorbContactForCollisionResponse b
    let pair := pairOf collision
    let aGroup ← match (← getCorpus a).item with
      | some i => CHmsItem.collisionGroupForCollisionResponse i
      | none => pure 0
    let side := CollisionGroupPair.contactSideForCollisionResponse pair aGroup
    let otherSide := CollisionGroupPair.oppositeContactSideForCollisionResponse side
    let mut contactA : Option PhysContact := none
    let mut contactB : Option PhysContact := none
    if pair.contactHandlerEnabledForResponse side && contactHandlerA then
      contactA := some (← PhysContact.initForCollisionAResponse collision)
    if pair.contactHandlerEnabledForResponse otherSide && contactHandlerB then
      contactB := some (← PhysContact.initForCollisionBResponse collision)
    if pair.solveImpulse then
      let _ ← CollSolve.solveImpulse collision contactA contactB
      continue
    let speedA ← match (← getCorpus a).dyna with
      | some d => pure (d.getSpeed collision.contactPoint)
      | none => pure Vec3.zero
    let speedB ← match (← getCorpus b).dyna with
      | some d => pure (d.getSpeed collision.contactPoint)
      | none => pure Vec3.zero
    let relativeSpeed := Vec3.opSub speedB speedA
    if let some ct := contactA then
      let ct' ← PhysContact.setLocalRelativeSpeedForCollisionResponse ct a (Vec3.negated relativeSpeed)
      let ct'' ← CHmsCorpus.runAbsorbContactForCollisionResponse a ct'
      contactA := some ct''
    if let some ct := contactB then
      let ct' ← PhysContact.setLocalRelativeSpeedForCollisionResponse ct b relativeSpeed
      let ct'' ← CHmsCorpus.runAbsorbContactForCollisionResponse b ct'
      contactB := some ct''

end CollResponse

end Engine
end Forever
