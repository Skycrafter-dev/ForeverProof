/-
  Port of ForeverValidator `engine/physics/dynamics/compute_corpus_forces.cpp`:
  `CHmsForceField` and its subclasses `CHmsForceFieldUniform` and
  `CHmsForceFieldBall` (constructors, destructor, SetZone, OwningZone,
  Configure, ComputeBoundingBox, GetValue), `CHmsZoneDynamic::ResetForceFields`,
  `CHmsZoneDynamic::ComputeCorpusForces`.

  Virtual `GetValue` dispatches on `FieldKind`. Destructors run the
  `RemoveField` side effect (the object itself stays in the heap, unreachable).
-/
import Core.Engine.Dynamics.Corpus

namespace Forever
namespace Engine

namespace CHmsForceField

/-- `CHmsForceField::CHmsForceField()`. -/
def ctorBase : FieldRec := { zone := none, kind := .base }

/-- `CHmsForceFieldUniform::CHmsForceFieldUniform()`: `hasValue(false)`, `value{0.0f, -9.81f, 0.0f}`. -/
def ctorUniform : FieldRec :=
  { zone := none, kind := .uniform false ⟨f0, -(flit "9.81"), f0⟩ }

/-- `ComputeBoundingBox()` of a ball: zero centre, half extents equal to the radius. -/
def ballComputeBoundingBox (radius : B32) : HmsBox :=
  { center := ⟨f0, f0, f0⟩, halfExtents := ⟨radius, radius, radius⟩ }

/-- `CHmsForceFieldBall::CHmsForceFieldBall()`: centre 0, radius 2, strength 1, then the bounding box. -/
def ctorBall : FieldRec :=
  let radius := flit "2.0"
  { zone := none
    kind := .ball ⟨f0, f0, f0⟩ radius (flit "1.0") (ballComputeBoundingBox radius) }

/-- `CHmsForceField::GetValue` for the base class: returns 0 (no value). -/
def getValueOf (fr : FieldRec) (position : Vec3) : Option Vec3 :=
  match fr.kind with
  | .base => none
  | .uniform hasValue value => if hasValue then some value else none
  | .ball center radius strength _ =>
    let delta : Vec3 := ⟨center.x - position.x, center.y - position.y, center.z - position.z⟩
    let distanceSq := (delta.z * delta.z + delta.x * delta.x) + delta.y * delta.y
    let radiusSq := radius * radius
    if !(radiusSq.gt distanceSq) then none
    else if !(distanceSq.gt PhysicsTolerance.forceFieldDistanceSquared) then none
    else
      let ballForceScale := -strength / distanceSq
      some ⟨delta.x * ballForceScale, delta.y * ballForceScale, ballForceScale * delta.z⟩

/-- `CHmsForceField::GetValue(position, out)` on the heap. -/
def getValue (f : Nat) (position : Vec3) : WM (Option Vec3) := do
  return getValueOf (← getField f) position

/-- `CHmsForceField::SetZone(zone, location)`. The location is not used. -/
def setZone (f : Nat) (zone : Option Nat) : WM Unit := do
  let fr ← getField f
  if fr.zone == zone then return
  match fr.zone with
  | some z => CHmsZone.removeField z f
  | none => pure ()
  match zone with
  | some z => CHmsZone.addField z f
  | none => pure ()

/-- `CHmsForceField::OwningZone()`. -/
def owningZone (f : Nat) : WM (Option Nat) := do return (← getField f).zone

/-- Destructor of every force field class: `if (zone_) zone_->RemoveField(this)`. -/
def dtor (f : Nat) : WM Unit := do
  match (← getField f).zone with
  | some z => CHmsZone.removeField z f
  | none => pure ()

/-- `CHmsForceFieldUniform::Configure`. Only meaningful on uniform fields. -/
def uniformConfigure (f : Nat) (newHasValue : Bool) (newValue : Vec3) : WM Unit :=
  modifyField f fun fr =>
    match fr.kind with
    | .uniform _ _ => { fr with kind := .uniform newHasValue newValue }
    | _ => fr

/-- `CHmsForceFieldBall::Configure(center, radius, strength)`: stores then recomputes the box. -/
def ballConfigure (f : Nat) (newCenter : Vec3) (newRadius newStrength : B32) : WM Unit :=
  modifyField f fun fr =>
    match fr.kind with
    | .ball _ _ _ _ => { fr with kind := .ball newCenter newRadius newStrength (ballComputeBoundingBox newRadius) }
    | _ => fr

/-- `CHmsForceFieldBall::ComputeBoundingBox()` on the heap. -/
def ballComputeBoundingBoxOf (f : Nat) : WM Unit :=
  modifyField f fun fr =>
    match fr.kind with
    | .ball center radius strength _ => { fr with kind := .ball center radius strength (ballComputeBoundingBox radius) }
    | _ => fr

end CHmsForceField

namespace CHmsZoneDynamic

/-- `CHmsZoneDynamic::ResetForceFields(linearDamping, angularDamping)`: removes the fields from the back, then sets the coefficients. -/
partial def removeAllFields (z : Nat) : WM Unit := do
  let zr ← getZone z
  if zr.fields.isEmpty then return
  CHmsZone.removeField z zr.fields.back!
  removeAllFields z

def resetForceFields (z : Nat) (linearDamping angularDamping : B32) : WM Unit := do
  removeAllFields z
  let zr ← getZone z
  setZone z { zr with linearDampingCoef := linearDamping, angularDampingCoef := angularDamping }

/-- `CHmsZoneDynamic::ComputeCorpusForces(corpus, dt)`. -/
def computeCorpusForces (z c : Nat) (dt : B32) : WM Unit := do
  let cr ← getCorpus c
  let some d0 := cr.dyna | return
  let d1 := d0.validateDynamicState
  let some i := cr.item | return
  let props := (← getItem i).props
  let params := d1.dynaParams
  if props.kinematicOnly then
    let zero := Vec3.zeroForComputeCorpusForces
    let d2 := (d1.setForce zero).setTorque zero
    setCorpus c { cr with dyna := some d2 }
    return
  let zr ← getZone z
  let mut accumulatedForce := Vec3.zeroForComputeCorpusForces
  for f in zr.fields do
    match ← CHmsForceField.getValue f d1.currentState.position with
    | some fieldValue =>
      accumulatedForce := accumulatedForce.addScaledForComputeCorpusForces fieldValue
        (params.forceScale * params.mass)
    | none => pure ()
  let linearSpeed := d1.getLinearSpeed
  accumulatedForce := accumulatedForce.addScaledForComputeCorpusForces linearSpeed
    ((-zr.linearDampingCoef) * params.linearDampingScale)
  let mut d2 := d1.setForce accumulatedForce
  if d2.usesFullAngularDynamics then
    let angularSpeed := d2.getAngularSpeed
    let dampingTorque := angularSpeed.scaleInPlaceForComputeCorpusForces
      ((-zr.angularDampingCoef) * params.angularDampingScale)
    d2 := d2.setTorque dampingTorque
  modifyCorpus c fun x => { x with dyna := some d2 }
  CHmsCorpus.computeOwnerForces c dt

end CHmsZoneDynamic

end Engine
end Forever
