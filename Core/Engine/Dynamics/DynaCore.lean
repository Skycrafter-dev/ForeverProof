/-
  Port of ForeverValidator `engine/physics/dynamics/dyna_core.cpp`: the
  `CHmsDyna` / `CHmsStateDyna` state and force helpers.

  Conventions:
  * A C++ member function that mutates `*this` becomes a pure function that
    takes the old object (`self`) and returns the new one. Writes that the C++
    performs on several fields are threaded through `{ x with ... }` in the
    same order as the C++ statements, so later reads see the earlier writes.
  * A C++ `out` reference that is fully assigned on every path becomes the
    returned value; the old contents of `out` are not an input.
  * Every floating-point expression keeps the C++ operand order and
    parenthesization; `+ - * /` are binary32 (`B32`).
  * `int` returns of the predicates are `Bool`.
  * Overloads are named by their arity: `addForce` / `addForceAtPoint`,
    `addImpulse` / `addImpulseAtPoint`, `addLocalForce` /
    `addLocalForceAtPoint`, `addLocalImpulse` / `addLocalImpulseAtPoint`.
  * `CHmsDyna::CaptureRuntimeClone(RuntimeClone &)` is `captureRuntimeCloneInto`;
    it overwrites every field of the clone, so the clone's old value is not an input.
-/
import Core.Engine.Dynamics.Types

namespace Forever
namespace Engine

namespace DynaConst

/-- `kVectorLengthEpsilonSquared` (`constexpr float 1.0e-10f`). -/
def vectorLengthEpsilonSquared : B32 := flit "1.0e-10"

/-- `kReplacementDirectionEpsilon` (`constexpr float 0.01f`). -/
def replacementDirectionEpsilon : B32 := flit "0.01"

/-- `kReplacementDirectionEpsilon * kReplacementDirectionEpsilon`, folded in binary32. -/
def replacementDirectionEpsilonSquared : B32 :=
  replacementDirectionEpsilon * replacementDirectionEpsilon

end DynaConst

namespace HmsStateDyna

/-- `CHmsStateDyna::Reset`. The quaternion, rotation, position and inverse inertia are left unchanged. -/
def reset (s : HmsStateDyna) : HmsStateDyna :=
  { s with
    linearSpeed := Vec3.zero
    linearCorrectionSpeed := Vec3.zero
    angularSpeed := Vec3.zero
    force := Vec3.zero
    torque := Vec3.zero
    tweakedLinearSpeedValid := false
    tweakedLinearSpeed := Vec3.zero }

end HmsStateDyna

namespace HmsDyna

/-- `CopyIso4PoseToDynaState`. -/
def copyIso4Pose (state : HmsStateDyna) (location : Iso4) : HmsStateDyna :=
  { state with rotation := location.rotation, position := location.translation }

/-- `CHmsDyna::Reset`. Does not touch `dynaParams`. -/
def reset (self : HmsDyna) : HmsDyna :=
  let tempState := self.tempState.reset
  let writeState := self.writeState.reset
  let currentState := self.currentState.reset
  let self1 : HmsDyna :=
    { self with tempState := tempState, writeState := writeState, currentState := currentState }
  let self2 : HmsDyna := { self1 with pendingCollisionReplacements := #[] }
  { self2 with maxAngularSpeed := none, isDynamicActive := false, dynamicType := .linearOnly }

/-- `CHmsDyna::ClearCollisionReplacements`. -/
def clearCollisionReplacements (self : HmsDyna) : HmsDyna :=
  { self with pendingCollisionReplacements := #[] }

/-- `CHmsDyna::InverseMass`. -/
def inverseMass (self : HmsDyna) : B32 := f1 / self.dynaParams.mass

/-- `CHmsDyna::UsesFullAngularDynamics`. -/
def usesFullAngularDynamics (self : HmsDyna) : Bool :=
  self.dynamicType == .fullAngularDynamics

/-- `CHmsDyna::UsesAngularIntegration`. -/
def usesAngularIntegration (self : HmsDyna) : Bool :=
  self.dynamicType != .linearOnly

/-- `CHmsDyna::IsKinematicOrFrozen`. -/
def isKinematicOrFrozen (self : HmsDyna) : Bool :=
  self.dynamicType == .frozen

/-- `CHmsDyna::Activate` (`if (!active) active = true`, which equals setting it to true). -/
def activate (self : HmsDyna) : HmsDyna := { self with isDynamicActive := true }

/-- `CHmsDyna::WorldCenterOfMass(state)`. -/
def worldCenterOfMass (self : HmsDyna) (state : HmsStateDyna) : Vec3 :=
  Vec3.setMultIso4 self.dynaParams.localCenterOfMass (Iso4.set state.rotation state.position)

/-- `CHmsDyna::WorldCenterOfMassForAddForceAtPoint(state)`: expanded dot products, same order. -/
def worldCenterOfMassForAddForceAtPoint (self : HmsDyna) (state : HmsStateDyna) : Vec3 :=
  let com := self.dynaParams.localCenterOfMass
  let r := state.rotation
  ⟨r.element .X .Y * com.y + r.element .X .X * com.x + r.element .X .Z * com.z + state.position.x,
   r.element .Y .Y * com.y + r.element .Y .X * com.x + r.element .Y .Z * com.z + state.position.y,
   r.element .Z .Y * com.y + r.element .Z .X * com.x + r.element .Z .Z * com.z + state.position.z⟩

/-- `CHmsDyna::ValidateDynamicState`: `writeState = currentState`. -/
def validateDynamicState (self : HmsDyna) : HmsDyna :=
  { self with writeState := self.currentState }

/-- `CHmsDyna::CopyStateToTemp`: `tempState = currentState`. -/
def copyStateToTemp (self : HmsDyna) : HmsDyna :=
  { self with tempState := self.currentState }

/-- `CHmsDyna::CopyTempToState`: `writeState = tempState`. -/
def copyTempToState (self : HmsDyna) : HmsDyna :=
  { self with writeState := self.tempState }

/-- `CHmsDyna::SetDynamicType`: sets the type and zeroes angular speed and torque in both states. -/
def setDynamicType (self : HmsDyna) (newDynamicType : EDynamicType) : HmsDyna :=
  let writeState : HmsStateDyna :=
    { self.writeState with angularSpeed := Vec3.zero, torque := Vec3.zero }
  let currentState : HmsStateDyna :=
    { self.currentState with angularSpeed := Vec3.zero, torque := Vec3.zero }
  { self with dynamicType := newDynamicType, writeState := writeState, currentState := currentState }

/-- `CHmsDyna::SetLocation(location)`. -/
def setLocation (self : HmsDyna) (location : Iso4) : HmsDyna :=
  let w0 : HmsStateDyna := { self.writeState with rotationQuat := Quat.setMat3 location.rotation }
  let w1 := copyIso4Pose w0 location
  let w2 : HmsStateDyna :=
    { w1 with inverseInertiaWorld :=
        Mat3.multTranspose (Mat3.setMult w1.rotation self.dynaParams.bodyInertiaLike) w1.rotation }
  let c0 : HmsStateDyna := { self.currentState with rotationQuat := w2.rotationQuat }
  let c1 := copyIso4Pose c0 location
  let c2 : HmsStateDyna := { c1 with inverseInertiaWorld := w2.inverseInertiaWorld }
  { self with writeState := w2, currentState := c2 }

/-- `CHmsDyna::SetTranslation(translation)`. -/
def setTranslation (self : HmsDyna) (translation : Vec3) : HmsDyna :=
  setLocation self (Iso4.set self.currentState.rotation translation)

/-- `CHmsDyna::RotateOf(rotation)`. -/
def rotateOf (self : HmsDyna) (rotation : Mat3) : HmsDyna :=
  let rotated := Mat3.orthoNormalize (Mat3.setMult rotation self.currentState.rotation)
  setLocation self (Iso4.set rotated self.currentState.position)

/-- `CHmsDyna::ApplyReplacement`: position += replacement (operand order kept). -/
def applyReplacement (self : HmsDyna) (replacement : Vec3) : HmsDyna :=
  let p := self.currentState.position
  let newPosition : Vec3 :=
    ⟨p.x + replacement.x, replacement.y + p.y, replacement.z + p.z⟩
  { self with currentState := { self.currentState with position := newPosition } }

/-- `CHmsDyna::SetForce`. -/
def setForce (self : HmsDyna) (force : Vec3) : HmsDyna :=
  { self with currentState := { self.currentState with force := force } }

/-- `CHmsDyna::SetTorque`. -/
def setTorque (self : HmsDyna) (torque : Vec3) : HmsDyna :=
  { self with currentState := { self.currentState with torque := torque } }

/-- `CHmsDyna::AddForce(force, point)`: accumulates the force and the lever-arm torque. -/
def addForceAtPoint (self : HmsDyna) (force point : Vec3) : HmsDyna :=
  let s0 := self.currentState
  let forceSum : Vec3 :=
    ⟨force.x + s0.force.x, s0.force.y + force.y, force.z + s0.force.z⟩
  let state0 : HmsStateDyna := { s0 with force := forceSum }
  let center := self.worldCenterOfMassForAddForceAtPoint state0
  let rx := point.x - center.x
  let ry := point.y - center.y
  let rz := point.z - center.z
  -- SubtractProductsRounded(a, b, c, d) = a * b - c * d
  let torqueX := ry * force.z - rz * force.y
  let torqueY := rz * force.x - rx * force.z
  let torqueZ := rx * force.y - ry * force.x
  let torque : Vec3 :=
    ⟨state0.torque.x + torqueX, state0.torque.y + torqueY, state0.torque.z + torqueZ⟩
  { self with currentState := { state0 with torque := torque } }

/-- `CHmsDyna::AddForce(force)`. -/
def addForce (self : HmsDyna) (force : Vec3) : HmsDyna :=
  let s := self.currentState.force
  let newForce : Vec3 := ⟨s.x + force.x, force.y + s.y, force.z + s.z⟩
  { self with currentState := { self.currentState with force := newForce } }

/-- `CHmsDyna::GetForce(out)`: the current force. -/
def getForce (self : HmsDyna) : Vec3 := self.currentState.force

/-- `CHmsDyna::AddTorque`. -/
def addTorque (self : HmsDyna) (torque : Vec3) : HmsDyna :=
  let s := self.currentState.torque
  let newTorque : Vec3 := ⟨s.x + torque.x, torque.y + s.y, torque.z + s.z⟩
  { self with currentState := { self.currentState with torque := newTorque } }

/-- The rotation part of `IntegrateStep` for a dynamic body (`dst` already has the linear update).
    Low angular speed copies the rotation; otherwise the quaternion is advanced, normalized and the
    position is shifted so that the centre of mass stays put. -/
private def integrateRotation (self : HmsDyna) (src dst : HmsStateDyna) (dt : B32) : HmsStateDyna :=
  let angularSpeedLen2 := src.angularSpeed.lengthSquaredYXZ
  if !(DynaConst.vectorLengthEpsilonSquared.lt angularSpeedLen2) then
    { dst with rotation := src.rotation, rotationQuat := src.rotationQuat }
  else
    let sourceQuat := src.rotationQuat
    let angularSpeed := src.angularSpeed
    let halfScale := flit "0.5"
    let derivativeW :=
      ((((-angularSpeed.x) * sourceQuat.x - angularSpeed.y * sourceQuat.y) -
          sourceQuat.z * angularSpeed.z) * halfScale)
    let derivativeX :=
      (((sourceQuat.w * angularSpeed.x + angularSpeed.y * sourceQuat.z) -
          sourceQuat.y * angularSpeed.z) * halfScale)
    let derivativeY :=
      (((angularSpeed.y * sourceQuat.w - sourceQuat.z * angularSpeed.x) +
          angularSpeed.z * sourceQuat.x) * halfScale)
    let derivativeZ :=
      (((sourceQuat.y * angularSpeed.x - angularSpeed.y * sourceQuat.x) +
          sourceQuat.w * angularSpeed.z) * halfScale)
    let advanced : Quat :=
      ⟨derivativeW * dt + sourceQuat.w, derivativeX * dt + sourceQuat.x,
       derivativeY * dt + sourceQuat.y, dt * derivativeZ + sourceQuat.z⟩
    let newQuat := Quat.normalize advanced
    let newRotation := Mat3.setQuat newQuat
    let localCom := self.dynaParams.localCenterOfMass
    let oldCom := Vec3.setMultMat3 localCom src.rotation
    let newCom := Vec3.setMultMat3 localCom newRotation
    let deltaComX := newCom.x - oldCom.x
    let deltaComY := newCom.y - oldCom.y
    let deltaComZ := newCom.z - oldCom.z
    let newPosition : Vec3 :=
      ⟨dst.position.x - deltaComX, dst.position.y - deltaComY, dst.position.z - deltaComZ⟩
    { dst with rotationQuat := newQuat, rotation := newRotation, position := newPosition }

/-- Clamp of `IntegrateStep` to the configured maximum angular speed. -/
private def clampAngularSpeed (maxAngularSpeed : Option B32) (s : Vec3) : Vec3 :=
  match maxAngularSpeed with
  | none => s
  | some configuredMax =>
    let angularLen2 := (s.y * s.y + s.x * s.x) + s.z * s.z
    if (configuredMax * configuredMax).lt angularLen2 then
      let angularSpeedClampScale := configuredMax / sqrtf angularLen2
      ⟨s.x * angularSpeedClampScale, angularSpeedClampScale * s.y, angularSpeedClampScale * s.z⟩
    else s

/-- `CHmsDyna::IntegrateStep(src, dst, dt) const`. Writes only `dst`; fields of `dst` that the
    C++ does not write keep their input values (e.g. the angular state when the body does not
    integrate angles). -/
def integrateStep (self : HmsDyna) (src dst : HmsStateDyna) (dt : B32) : HmsStateDyna :=
  if self.isKinematicOrFrozen then src
  else
    let invMass := self.inverseMass
    let forceMassX := src.force.x * invMass
    let forceMassY := src.force.y * invMass
    let forceMassZ := src.force.z * invMass
    let linearPositionDeltaX := src.linearSpeed.x * dt
    let linearPositionDeltaY := src.linearSpeed.y * dt
    let linearPositionDeltaZ := src.linearSpeed.z * dt
    let position1 : Vec3 :=
      ⟨linearPositionDeltaX + src.position.x, src.position.y + linearPositionDeltaY,
       src.position.z + linearPositionDeltaZ⟩
    let correctionPositionDeltaX := src.linearCorrectionSpeed.x * dt
    let correctionPositionDeltaY := src.linearCorrectionSpeed.y * dt
    let correctionPositionDeltaZ := src.linearCorrectionSpeed.z * dt
    let position2 : Vec3 :=
      ⟨position1.x + correctionPositionDeltaX, position1.y + correctionPositionDeltaY,
       position1.z + correctionPositionDeltaZ⟩
    let forceSpeedDeltaX := forceMassX * dt
    let forceSpeedDeltaY := forceMassY * dt
    let forceSpeedDeltaZ := dt * forceMassZ
    let linearSpeed : Vec3 :=
      ⟨src.linearSpeed.x + forceSpeedDeltaX, src.linearSpeed.y + forceSpeedDeltaY,
       src.linearSpeed.z + forceSpeedDeltaZ⟩
    let linearDst : HmsStateDyna :=
      { dst with position := position2, linearCorrectionSpeed := Vec3.zero, linearSpeed := linearSpeed }
    if !self.usesAngularIntegration then
      { linearDst with rotation := src.rotation }
    else
      let angularAccel := Vec3.setMultMat3 src.torque src.inverseInertiaWorld
      let rotated := integrateRotation self src linearDst dt
      let torqueSpeedDeltaX := angularAccel.x * dt
      let torqueSpeedDeltaY := angularAccel.y * dt
      let torqueSpeedDeltaZ := dt * angularAccel.z
      let angularSpeed0 : Vec3 :=
        ⟨src.angularSpeed.x + torqueSpeedDeltaX, src.angularSpeed.y + torqueSpeedDeltaY,
         src.angularSpeed.z + torqueSpeedDeltaZ⟩
      let angularSpeed := clampAngularSpeed self.maxAngularSpeed angularSpeed0
      let withSpeed : HmsStateDyna := { rotated with angularSpeed := angularSpeed }
      let inverseInertia :=
        Mat3.mult (Mat3.mult (Mat3.setTranspose withSpeed.rotation) self.dynaParams.bodyInertiaLike)
          withSpeed.rotation
      { withSpeed with inverseInertiaWorld := inverseInertia }

/-- `CHmsDyna::DoPreCollisionDynamic(dt)`: integrates `currentState` in place, then clears the replacements. -/
def doPreCollisionDynamic (self : HmsDyna) (dt : B32) : HmsDyna :=
  let integrated := self.integrateStep self.currentState self.currentState dt
  let cleared := self.clearCollisionReplacements
  { cleared with currentState := integrated }

/-- `CHmsDyna::AddImpulse(impulse, point)`. -/
def addImpulseAtPoint (self : HmsDyna) (impulse point : Vec3) : HmsDyna :=
  if self.isKinematicOrFrozen then self
  else
    let d := self.activate
    let s := d.currentState
    let invMass := d.inverseMass
    let impulseMassX := impulse.x * invMass
    let impulseMassY := impulse.y * invMass
    let impulseMassZ := impulse.z * invMass
    let s1 : HmsStateDyna :=
      { s with linearSpeed :=
          ⟨s.linearSpeed.x + impulseMassX, s.linearSpeed.y + impulseMassY,
           impulseMassZ + s.linearSpeed.z⟩ }
    let s2 : HmsStateDyna :=
      if d.usesFullAngularDynamics then
        let center := d.worldCenterOfMass s1
        let rx := point.x - center.x
        let ry := point.y - center.y
        let rz := point.z - center.z
        let angularImpulse0 : Vec3 :=
          ⟨ry * impulse.z - rz * impulse.y, rz * impulse.x - rx * impulse.z,
           rx * impulse.y - ry * impulse.x⟩
        let angularImpulse := Vec3.multMat3 angularImpulse0 s1.inverseInertiaWorld
        { s1 with angularSpeed :=
            ⟨s1.angularSpeed.x + angularImpulse.x, s1.angularSpeed.y + angularImpulse.y,
             angularImpulse.z + s1.angularSpeed.z⟩ }
      else s1
    { d with currentState := s2 }

/-- `CHmsDyna::AddImpulse(impulse)`. -/
def addImpulse (self : HmsDyna) (impulse : Vec3) : HmsDyna :=
  if self.isKinematicOrFrozen then self
  else
    let d := self.activate
    let s := d.currentState
    let invMass := d.inverseMass
    let impulseMassX := impulse.x * invMass
    let impulseMassY := impulse.y * invMass
    let impulseMassZ := impulse.z * invMass
    let linearSpeed : Vec3 :=
      ⟨impulseMassX + s.linearSpeed.x, s.linearSpeed.y + impulseMassY,
       impulseMassZ + s.linearSpeed.z⟩
    { d with currentState := { s with linearSpeed := linearSpeed } }

/-- `CHmsDyna::GetSpeed(point, out) const`: linear speed plus the angular contribution. -/
def getSpeed (self : HmsDyna) (point : Vec3) : Vec3 :=
  if self.isKinematicOrFrozen then Vec3.zero
  else
    let s := self.currentState
    let out0 := s.linearSpeed
    if self.usesFullAngularDynamics then
      let center := self.worldCenterOfMass s
      let rx := point.x - center.x
      let ry := point.y - center.y
      let rz := point.z - center.z
      let speedX := rz * s.angularSpeed.y - s.angularSpeed.z * ry
      let speedY := s.angularSpeed.z * rx - rz * s.angularSpeed.x
      let speedZ := ry * s.angularSpeed.x - rx * s.angularSpeed.y
      ⟨out0.x + speedX, out0.y + speedY, out0.z + speedZ⟩
    else out0

/-- `CHmsDyna::GetLinearSpeed(out)`. -/
def getLinearSpeed (self : HmsDyna) : Vec3 := self.currentState.linearSpeed

/-- `CHmsDyna::SetLinearSpeed`. -/
def setLinearSpeed (self : HmsDyna) (speed : Vec3) : HmsDyna :=
  { self with currentState := { self.currentState with linearSpeed := speed } }

/-- `CHmsDyna::GetAngularSpeed(out)`. -/
def getAngularSpeed (self : HmsDyna) : Vec3 := self.currentState.angularSpeed

/-- `CHmsDyna::SetAngularSpeed`. -/
def setAngularSpeed (self : HmsDyna) (speed : Vec3) : HmsDyna :=
  { self with currentState := { self.currentState with angularSpeed := speed } }

/-- `CHmsDyna::LocalDirectionToWorld(local)`: rotation times a direction. -/
def localDirectionToWorld (self : HmsDyna) (localVec : Vec3) : Vec3 :=
  let rot := self.currentState.rotation
  ⟨rot.element .X .Y * localVec.y + rot.element .X .X * localVec.x + rot.element .X .Z * localVec.z,
   rot.element .Y .X * localVec.x + rot.element .Y .Y * localVec.y + rot.element .Y .Z * localVec.z,
   rot.element .Z .X * localVec.x + rot.element .Z .Y * localVec.y + rot.element .Z .Z * localVec.z⟩

/-- `CHmsDyna::LocalPointToWorld(local)`: rotation times a point, plus the position. -/
def localPointToWorld (self : HmsDyna) (localVec : Vec3) : Vec3 :=
  let state := self.currentState
  let rot := state.rotation
  ⟨rot.element .X .Y * localVec.y + rot.element .X .X * localVec.x + rot.element .X .Z * localVec.z +
      state.position.x,
   rot.element .Y .Y * localVec.y + rot.element .Y .X * localVec.x + rot.element .Y .Z * localVec.z +
      state.position.y,
   rot.element .Z .Y * localVec.y + rot.element .Z .X * localVec.x + rot.element .Z .Z * localVec.z +
      state.position.z⟩

/-- `CHmsDyna::WorldDirectionToLocal(world)`: `world.MultTranspose(rotation)`. -/
def worldDirectionToLocal (self : HmsDyna) (worldVec : Vec3) : Vec3 :=
  Vec3.multTransposeMat3 worldVec self.currentState.rotation

/-- `CHmsDyna::AddLocalForce(localForce, localPoint)`. -/
def addLocalForceAtPoint (self : HmsDyna) (localForce localPoint : Vec3) : HmsDyna :=
  let force := self.localDirectionToWorld localForce
  let point := self.localPointToWorld localPoint
  self.addForceAtPoint force point

/-- `CHmsDyna::SetLocalForce`. -/
def setLocalForce (self : HmsDyna) (localForce : Vec3) : HmsDyna :=
  self.setForce (self.localDirectionToWorld localForce)

/-- `CHmsDyna::AddLocalForce(localForce)`. -/
def addLocalForce (self : HmsDyna) (localForce : Vec3) : HmsDyna :=
  self.addForce (self.localDirectionToWorld localForce)

/-- `CHmsDyna::GetLocalForce(out)`. -/
def getLocalForce (self : HmsDyna) : Vec3 :=
  self.worldDirectionToLocal self.getForce

/-- `CHmsDyna::SetLocalTorque`. -/
def setLocalTorque (self : HmsDyna) (localTorque : Vec3) : HmsDyna :=
  self.setTorque (self.localDirectionToWorld localTorque)

/-- `CHmsDyna::AddLocalTorque`. -/
def addLocalTorque (self : HmsDyna) (localTorque : Vec3) : HmsDyna :=
  self.addTorque (self.localDirectionToWorld localTorque)

/-- `CHmsDyna::AddLocalImpulse(localImpulse, localPoint)`. -/
def addLocalImpulseAtPoint (self : HmsDyna) (localImpulse localPoint : Vec3) : HmsDyna :=
  let impulse := self.localDirectionToWorld localImpulse
  let point := self.localPointToWorld localPoint
  self.addImpulseAtPoint impulse point

/-- `CHmsDyna::AddLocalImpulse(localImpulse)`. -/
def addLocalImpulse (self : HmsDyna) (localImpulse : Vec3) : HmsDyna :=
  self.addImpulse (self.localDirectionToWorld localImpulse)

/-- `CHmsDyna::SetLocalLinearSpeed`. -/
def setLocalLinearSpeed (self : HmsDyna) (localSpeed : Vec3) : HmsDyna :=
  self.setLinearSpeed (self.localDirectionToWorld localSpeed)

/-- `CHmsDyna::GetLocalLinearSpeed(out)`. -/
def getLocalLinearSpeed (self : HmsDyna) : Vec3 :=
  self.worldDirectionToLocal self.getLinearSpeed

/-- `CHmsDyna::SetLocalAngularSpeed`. -/
def setLocalAngularSpeed (self : HmsDyna) (localSpeed : Vec3) : HmsDyna :=
  self.setAngularSpeed (self.localDirectionToWorld localSpeed)

/-- `CHmsDyna::GetLocalAngularSpeed(out)`. -/
def getLocalAngularSpeed (self : HmsDyna) : Vec3 :=
  self.worldDirectionToLocal self.getAngularSpeed

/-- `CHmsDyna::AddReplacement`: activates the body and queues the replacement. -/
def addReplacement (self : HmsDyna) (replacement : Vec3) : HmsDyna :=
  let d := self.activate
  { d with pendingCollisionReplacements := d.pendingCollisionReplacements.push replacement }

/-- One step of the replacement synthesis loop: the running sum `sum` absorbs the next replacement
    after removing the part of `sum` that `next` projects onto. Operand order kept. -/
private def synthesizeStep (sum next : Vec3) : Vec3 :=
  let projection := (next.x * sum.x + sum.y * next.y) + sum.z * next.z
  let work : Vec3 :=
    if projection.gt f0 then
      let sumLen2 := sum.z * sum.z + (sum.y * sum.y + sum.x * sum.x)
      if DynaConst.vectorLengthEpsilonSquared.lt sumLen2 then
        let projectionClamped := if sumLen2.lt projection then sumLen2 else projection
        let projectionScale := projectionClamped / sumLen2
        let projectedX := projectionScale * sum.x
        let projectedY := projectionScale * sum.y
        let projectedZ := projectionScale * sum.z
        ⟨sum.x - projectedX, sum.y - projectedY, sum.z - projectedZ⟩
      else sum
    else sum
  ⟨work.x + next.x, work.y + next.y, work.z + next.z⟩

/-- `CHmsDyna::ComputeSynthetizedReplacement(out)`. Returns the zero vector when there are no
    replacements or when the sum is too short. -/
def computeSynthetizedReplacement (self : HmsDyna) : Vec3 :=
  match self.pendingCollisionReplacements.toList with
  | [] => Vec3.zero
  | first :: rest =>
    let sum := rest.foldl synthesizeStep first
    let len2 := sum.z * sum.z + (sum.y * sum.y + sum.x * sum.x)
    if DynaConst.replacementDirectionEpsilonSquared.lt len2 then
      let root := sqrtf len2
      let invRoot := f1 / root
      let unitX := invRoot * sum.x
      let unitY := invRoot * sum.y
      let unitZ := invRoot * sum.z
      let epsilonX := DynaConst.replacementDirectionEpsilon * unitX
      let epsilonY := DynaConst.replacementDirectionEpsilon * unitY
      let epsilonZ := DynaConst.replacementDirectionEpsilon * unitZ
      ⟨sum.x - epsilonX, sum.y - epsilonY, sum.z - epsilonZ⟩
    else Vec3.zero

/-- `CHmsDyna::DoPostCollisionDynamic`. Applies the synthesized replacement (replacements stay queued). -/
def doPostCollisionDynamic (self : HmsDyna) : HmsDyna :=
  self.applyReplacement self.computeSynthetizedReplacement

/-- `CHmsDyna::CaptureRuntimeClone()`: copies every field. -/
def captureRuntimeClone (self : HmsDyna) : HmsRuntimeClone :=
  { maxAngularSpeed := self.maxAngularSpeed
    dynaParams := self.dynaParams
    tempState := self.tempState
    writeState := self.writeState
    currentState := self.currentState
    pendingCollisionReplacements := self.pendingCollisionReplacements
    isDynamicActive := self.isDynamicActive
    dynamicType := self.dynamicType }

/-- `CHmsDyna::CaptureRuntimeClone(RuntimeClone &)`: overwrites every field, so the old clone is not an input. -/
def captureRuntimeCloneInto (self : HmsDyna) : HmsRuntimeClone :=
  self.captureRuntimeClone

/-- `CHmsDyna::PrepareRuntimeCloneRestore`. The only effect in C++ is `reserve`, which changes
    capacity and not the contents; the bad_alloc `false` path is not modelled. -/
def prepareRuntimeCloneRestore (_clone : HmsRuntimeClone) : Bool := true

/-- `CHmsDyna::RestoreRuntimeClone(clone)`: overwrites every field from the clone. -/
def restoreRuntimeClone (clone : HmsRuntimeClone) : HmsDyna :=
  { maxAngularSpeed := clone.maxAngularSpeed
    dynaParams := clone.dynaParams
    tempState := clone.tempState
    writeState := clone.writeState
    currentState := clone.currentState
    pendingCollisionReplacements := clone.pendingCollisionReplacements
    isDynamicActive := clone.isDynamicActive
    dynamicType := clone.dynamicType }

end HmsDyna

end Engine
end Forever
