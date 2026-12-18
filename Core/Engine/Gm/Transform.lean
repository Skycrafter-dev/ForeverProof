/-
  Port of ForeverValidator `engine/core/gm_transform.cpp`: GmIso4.

  Conventions as in Vector.lean / Quaternion.lean / Matrix.lean: a method that
  overwrites `*this` completely takes only its inputs; a method that reads
  `*this` takes it as `self`.
-/
import Core.Engine.Gm.Matrix

namespace Forever
namespace Engine

namespace Iso4

/-- `GmIso4::Set(rotation, translation)`. -/
def set (newRotation : Mat3) (newTranslation : Vec3) : Iso4 := ⟨newRotation, newTranslation⟩

/-- `GmIso4::SetTranslation`. -/
def setTranslation (self : Iso4) (newTranslation : Vec3) : Iso4 :=
  { self with translation := newTranslation }

/-- `GmIso4::SetIdentity`. -/
def setIdentity : Iso4 := ⟨Mat3.setIdentity, Vec3.zero⟩

/-- `GmIso4::SetUScaleTrans(scale, translation)`. -/
def setUScaleTrans (scale : B32) (newTranslation : Vec3) : Iso4 :=
  ⟨Mat3.setDiagonal scale scale scale, newTranslation⟩

/-- `GmIso4::SetNUScaleTrans(scale, translation)`. -/
def setNUScaleTrans (scale newTranslation : Vec3) : Iso4 :=
  ⟨Mat3.setDiagonal scale.x scale.y scale.z, newTranslation⟩

/-- `GmIso4::SetInverse(const GmIso4&)`. -/
def setInverse (rhs : Iso4) : Iso4 :=
  let inverseRotation := Mat3.setTranspose rhs.rotation
  let inverseTranslation := GmMath.transformDirection inverseRotation (GmMath.negate rhs.translation)
  ⟨inverseRotation, inverseTranslation⟩

/-- `GmIso4::Inverse`. -/
def inverse (self : Iso4) : Iso4 := setInverse self

/-- `GmIso4::UScaleSetInverse(const GmIso4&)`. -/
def uScaleSetInverse (rhs : Iso4) : Iso4 :=
  let scaleLengthSquared := GmMath.lengthSquared (rhs.rotation.row .X)
  let inverseScaleLengthSquared := f1 / scaleLengthSquared
  let inverseRotation := (Mat3.setTranspose rhs.rotation).multScale inverseScaleLengthSquared
  let inverseTranslation := GmMath.transformDirection inverseRotation (GmMath.negate rhs.translation)
  ⟨inverseRotation, inverseTranslation⟩

/-- `GmIso4::NUScaleSetInverse(const GmIso4&)`. Rows are scaled in X, Y, Z order. -/
def nuScaleSetInverse (rhs : Iso4) : Iso4 :=
  let transposed := Mat3.setTranspose rhs.rotation
  let scaleRow (m : Mat3) (a : Axis) : Mat3 :=
    let row := m.row a
    m.setRow a (GmMath.scale row (f1 / GmMath.lengthSquared row))
  let inverseRotation := scaleRow (scaleRow (scaleRow transposed .X) .Y) .Z
  let inverseTranslation := GmMath.transformDirection inverseRotation (GmMath.negate rhs.translation)
  ⟨inverseRotation, inverseTranslation⟩

/-- `GmIso4::SetMult(lhs, rhs)`. -/
def setMult (lhs rhs : Iso4) : Iso4 :=
  ⟨GmMath.compose lhs.rotation rhs.rotation, GmMath.transformPoint rhs lhs.translation⟩

/-- `GmIso4::Mult(const GmIso4&)`. -/
def mult (self rhs : Iso4) : Iso4 := setMult self rhs

/-- `GmIso4::MultInverse(const GmIso4&)`. -/
def multInverse (self rhs : Iso4) : Iso4 := mult self (setInverse rhs)

/-- `GmIso4::LeftMult(const GmIso4&)`. -/
def leftMult (self lhs : Iso4) : Iso4 := setMult lhs self

/-- `GmIso4::RotateX(angle)`. -/
def rotateX (self : Iso4) (angle : B32) : Iso4 :=
  { self with rotation := self.rotation.rotateX angle }

/-- `GmIso4::RotateY(angle)`. -/
def rotateY (self : Iso4) (angle : B32) : Iso4 :=
  { self with rotation := self.rotation.rotateY angle }

/-- `GmIso4::RotateZ(angle)`. -/
def rotateZ (self : Iso4) (angle : B32) : Iso4 :=
  { self with rotation := self.rotation.rotateZ angle }

/-- `GmIso4::SetBlend(src, dst, blend)`. -/
def setBlend (src dst : Iso4) (blend : B32) : Iso4 :=
  let newRotation := Mat3.setBlend src.rotation dst.rotation blend
  let newTranslation := GmMath.add (GmMath.scale src.translation (f1 - blend))
    (GmMath.scale dst.translation blend)
  ⟨newRotation, newTranslation⟩

/-- `GmIso4::IsNearlyEqual`. -/
def isNearlyEqual (self rhs : Iso4) : Bool :=
  self.translation.isNearlyEqual rhs.translation && self.rotation.isNearlyEqual rhs.rotation

end Iso4

end Engine
end Forever
