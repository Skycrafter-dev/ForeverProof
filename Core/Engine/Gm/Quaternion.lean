/-
  Port of ForeverValidator `engine/core/gm_quaternion.cpp`: GmQuat and
  GmSpring<float>.

  Conventions: a method that overwrites `*this` completely takes only its
  inputs; a method that reads `*this` takes it as `self`.
  Operations keep the C++ order and parenthesization token for token.
-/
import Core.Engine.Gm.Vector

namespace Forever
namespace Engine

/-- `AxisFromIndex` in gm_quaternion.cpp / gm_matrix.cpp: 0 -> X, 1 -> Y, otherwise Z. -/
def axisFromIndex (index : Nat) : Axis :=
  if index == 0 then .X else if index == 1 then .Y else .Z

/-- `GmSpring<float>`. Field order as in the C++ struct. -/
structure Spring where
  stiffness : B32
  damping : B32
  value : B32
  target : B32
  velocity : B32
  deriving DecidableEq, Repr, Inhabited

namespace Quat

/-- `VectorComponent(GmQuat&, index)`: 0 -> x, 1 -> y, otherwise z. -/
def setVectorComponent (q : Quat) (index : Nat) (v : B32) : Quat :=
  if index == 0 then { q with x := v }
  else if index == 1 then { q with y := v }
  else { q with z := v }

/-- `QuaternionDot`. -/
def quaternionDot (left right : Quat) : B32 :=
  let xy := left.x * right.x + left.y * right.y
  let zw := left.z * right.z + left.w * right.w
  xy + zw

/-- `GmQuat::Set(const GmQuat&)`. -/
def set (rhs : Quat) : Quat := rhs

/-- `GmQuat::SetIdentity`. -/
def setIdentity : Quat := ⟨f1, f0, f0, f0⟩

/-- `GmQuat::SetMult(lhs, rhs)`. -/
def setMult (lhs rhs : Quat) : Quat :=
  let vectorDot := (lhs.x * rhs.x + lhs.y * rhs.y) + lhs.z * rhs.z
  let w := lhs.w * rhs.w - vectorDot
  let x := ((lhs.x * rhs.w + lhs.w * rhs.x) + lhs.y * rhs.z) - lhs.z * rhs.y
  let y := ((lhs.w * rhs.y + lhs.y * rhs.w) + lhs.z * rhs.x) - lhs.x * rhs.z
  let z := ((lhs.w * rhs.z + lhs.z * rhs.w) + lhs.x * rhs.y) - lhs.y * rhs.x
  ⟨w, x, y, z⟩

/-- `GmQuat::Mult(rhs)`. -/
def mult (self rhs : Quat) : Quat := setMult self rhs

/-- `GmQuat::SetInverse`. -/
def setInverse (rhs : Quat) : Quat := ⟨rhs.w, -rhs.x, -rhs.y, -rhs.z⟩

/-- `GmQuat::Normalize`. -/
def normalize (self : Quat) : Quat :=
  let xy := self.x * self.x + self.w * self.w
  let lengthSquared := (xy + self.y * self.y) + self.z * self.z
  let inverseLength := f1 / sqrtf lengthSquared
  ⟨self.w * inverseLength, self.x * inverseLength, self.y * inverseLength,
   self.z * inverseLength⟩

/-- `GmQuat::Set(const GmMat3&)`. Every component is written on both branches. -/
def setMat3 (matrix : Mat3) : Quat :=
  let trace := (matrix.element .X .X + matrix.element .Y .Y) + matrix.element .Z .Z
  if trace.gt f0 then
    let root := sqrtf (trace + f1)
    let scale := flit "0.5" / root
    ⟨root * flit "0.5",
     (matrix.element .Z .Y - matrix.element .Y .Z) * scale,
     (matrix.element .X .Z - matrix.element .Z .X) * scale,
     (matrix.element .Y .X - matrix.element .X .Y) * scale⟩
  else
    let dominant0 : Nat :=
      if (matrix.element .X .X).lt (matrix.element .Y .Y) then 1 else 0
    let dominant : Nat :=
      if (matrix.element (axisFromIndex dominant0) (axisFromIndex dominant0)).lt
          (matrix.element .Z .Z) then 2 else dominant0
    let nextIdx : Nat := (dominant + 1) % 3
    let finalIdx : Nat := (nextIdx + 1) % 3
    let dominantAxis := axisFromIndex dominant
    let nextAxis := axisFromIndex nextIdx
    let finalAxis := axisFromIndex finalIdx
    let rootArgument :=
      (matrix.element dominantAxis dominantAxis -
        (matrix.element finalAxis finalAxis + matrix.element nextAxis nextAxis)) + f1
    let root := sqrtf rootArgument
    let scale := flit "0.5" / root
    let w := (matrix.element finalAxis nextAxis - matrix.element nextAxis finalAxis) * scale
    let q : Quat := ⟨w, f0, f0, f0⟩
    let q := setVectorComponent q dominant (root * flit "0.5")
    let q := setVectorComponent q nextIdx
      ((matrix.element dominantAxis nextAxis + matrix.element nextAxis dominantAxis) * scale)
    setVectorComponent q finalIdx
      ((matrix.element dominantAxis finalAxis + matrix.element finalAxis dominantAxis) * scale)

/-- `GmQuat::SetSlerp(src, dst, blend)` (`src` is taken by value in C++). -/
def setSlerp (src0 dst : Quat) (blend : B32) : Quat :=
  let dot0 := quaternionDot src0 dst
  let (dot1, src) : B32 × Quat :=
    if dot0.lt f0 then
      (-dot0, ⟨-src0.w, -src0.x, -src0.y, -src0.z⟩)
    else (dot0, src0)
  -- std::clamp(dot, 0.0f, 1.0f)
  let dot := if dot1.lt f0 then f0 else if f1.lt dot1 then f1 else dot1
  let fromWeight0 := f1 - blend
  let toWeight0 := blend
  -- std::max(std::fabs(fromWeight), std::fabs(toWeight))
  let weightMagnitude :=
    if (fabsf fromWeight0).lt (fabsf toWeight0) then fabsf toWeight0 else fabsf fromWeight0
  let (fromWeight, toWeight) : B32 × B32 :=
    if ((f1 - dot) * weightMagnitude).gt (flit "1.0e-5") then
      let angle := ciAcos false dot
      let sine := ciSin angle
      if (fabsf sine).ge (flit "1.0e-5") then
        let inverseSine := f1 / sine
        (ciSin (angle * fromWeight0) * inverseSine, ciSin (angle * blend) * inverseSine)
      else (fromWeight0, toWeight0)
    else (fromWeight0, toWeight0)
  ⟨fromWeight * src.w + toWeight * dst.w,
   fromWeight * src.x + toWeight * dst.x,
   fromWeight * src.y + toWeight * dst.y,
   fromWeight * src.z + toWeight * dst.z⟩

/-- `GmQuat::GetRotation(float &angle, GmVec3 &axis)`. Returns `(angle, axis)`. -/
def getRotation (self : Quat) : B32 × Vec3 :=
  let axis0 : Vec3 := ⟨self.x, self.y, self.z⟩
  let lengthSquared := axis0.z * axis0.z + axis0.y * axis0.y + axis0.x * axis0.x
  if lengthSquared.le (flit "9.9999994396249292e-11") then
    (f0, ⟨f1, f0, f0⟩)
  else
    let inverseLength := f1 / sqrtf lengthSquared
    let axis : Vec3 := ⟨axis0.x * inverseLength, axis0.y * inverseLength,
      axis0.z * inverseLength⟩
    let dominant0 : Nat := if (fabsf axis.x).lt (fabsf axis.y) then 1 else 0
    let dominantMagnitude := if dominant0 == 0 then fabsf axis.x else fabsf axis.y
    let dominant : Nat := if dominantMagnitude.lt (fabsf axis.z) then 2 else dominant0
    let quaternionComponent :=
      if dominant == 0 then self.x else if dominant == 1 then self.y else self.z
    let axisComponent :=
      if dominant == 0 then axis.x else if dominant == 1 then axis.y else axis.z
    (flit "2.0" * ciAtan2 (quaternionComponent / axisComponent) self.w, axis)

end Quat

namespace Spring

/-- `GmSpring<float>::GetCriticalKa`. -/
def getCriticalKa (self : Spring) : B32 :=
  let root := sqrtf self.stiffness
  root + root

/-- `GmSpring<float>::ClearVals`. -/
def clearVals (self : Spring) : Spring :=
  { self with value := f0, target := f0, velocity := f0 }

/-- `GmSpring<float>::Integrate(dt)`. -/
def integrate (self : Spring) (dt : B32) : Spring :=
  let acceleration := (self.target - self.value) * self.stiffness - self.damping * self.velocity
  let nextVelocity := acceleration * dt + self.velocity
  { self with velocity := nextVelocity, value := dt * nextVelocity + self.value }

/-- `GmSpring<float>::GmSpring()`: stiffness 40, damping = GetCriticalKa(), others 0. -/
def ctor : Spring :=
  let s : Spring := ⟨flit "40.0", f0, f0, f0, f0⟩
  { s with damping := s.getCriticalKa }

end Spring

end Engine
end Forever
