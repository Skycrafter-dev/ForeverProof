/-
  Port of ForeverValidator `engine/core/gm_matrix.cpp`: GmMat3.

  Conventions: a method that overwrites `*this` completely takes only its
  inputs; a method that reads `*this` takes it as `self`. Operations keep the
  C++ order and parenthesization token for token. Row/column data moves
  (swaps in Transpose) are expressed as the equal row gathers.
-/
import Core.Engine.Gm.Quaternion

namespace Forever
namespace Engine

namespace Vec3

/-- Component `a` of the vector replaced by `c` (used by `GmMat3::SetRow`). -/
def withComponent (v : Vec3) : Axis → B32 → Vec3
  | .X, c => { v with x := c }
  | .Y, c => { v with y := c }
  | .Z, c => { v with z := c }

end Vec3

namespace Mat3

/-- `GmMat3::Basis(axis) = value`. -/
def withBasis (m : Mat3) : Axis → Vec3 → Mat3
  | .X, v => { m with basisX := v }
  | .Y, v => { m with basisY := v }
  | .Z, v => { m with basisZ := v }

/-- `GmMat3::SetRow(axis, row)`. -/
def setRow (m : Mat3) (a : Axis) (row : Vec3) : Mat3 :=
  ⟨m.basisX.withComponent a row.x, m.basisY.withComponent a row.y, m.basisZ.withComponent a row.z⟩

/-- `GmMat3::GetLine(index, value)`. -/
def getLine (m : Mat3) (index : Nat) : Vec3 := m.basis (axisFromIndex index)

/-- `GmMat3::SetLine(index, value)`. -/
def setLine (m : Mat3) (index : Nat) (value : Vec3) : Mat3 :=
  m.withBasis (axisFromIndex index) value

/-- `GmMat3::Set(const GmMat3&)`. -/
def set (rhs : Mat3) : Mat3 := rhs

/-- `GmMat3::SetIdentity`. -/
def setIdentity : Mat3 :=
  ⟨⟨f1, f0, f0⟩, ⟨f0, f1, f0⟩, ⟨f0, f0, f1⟩⟩

/-- `GmMat3::Set(GmQuat)`. -/
def setQuat (q : Quat) : Mat3 :=
  let twoX := q.x * flit "2.0"
  let twoY := q.y * flit "2.0"
  let twoZ := q.z * flit "2.0"
  let xw2 := q.w * twoX
  let yw2 := q.w * twoY
  let zw2 := q.w * twoZ
  let xx2 := q.x * twoX
  let xy2 := q.x * twoY
  let xz2 := q.x * twoZ
  let yy2 := q.y * twoY
  let yz2 := q.y * twoZ
  let zz2 := q.z * twoZ
  ⟨⟨(f1 - yy2) - zz2, xy2 + zw2, xz2 - yw2⟩,
   ⟨xy2 - zw2, (f1 - xx2) - zz2, yz2 + xw2⟩,
   ⟨xz2 + yw2, yz2 - xw2, (f1 - xx2) - yy2⟩⟩

/-- `GmMat3::Mult(float scale)`. -/
def multScale (self : Mat3) (scale : B32) : Mat3 :=
  ⟨GmMath.scale self.basisX scale, GmMath.scale self.basisY scale, GmMath.scale self.basisZ scale⟩

/-- `GmMat3::Transpose`: the swap sequence yields the rows of the original as columns. -/
def transpose (self : Mat3) : Mat3 := ⟨self.row .X, self.row .Y, self.row .Z⟩

/-- `GmMat3::SetTranspose(const GmMat3&)`. -/
def setTranspose (rhs : Mat3) : Mat3 := ⟨rhs.row .X, rhs.row .Y, rhs.row .Z⟩

/-- `GmMat3::SetMult(lhs, rhs)`. -/
def setMult (lhs rhs : Mat3) : Mat3 := GmMath.compose lhs rhs

/-- `GmMat3::Mult(const GmMat3&)`. -/
def mult (self rhs : Mat3) : Mat3 := GmMath.compose self rhs

/-- `GmMat3::LeftMult(const GmMat3&)`. -/
def leftMult (self lhs : Mat3) : Mat3 := GmMath.compose lhs self

/-- `GmMat3::MultTranspose(const GmMat3&)`. -/
def multTranspose (self rhs : Mat3) : Mat3 := GmMath.multiplyByTranspose self rhs

/-- `GmMat3::SetBlend(src, dst, blend)`. -/
def setBlend (src dst : Mat3) (blend : B32) : Mat3 :=
  let fromRotation := Quat.setMat3 src
  let toRotation := Quat.setMat3 dst
  let blendedRotation := Quat.setSlerp fromRotation toRotation blend
  let rotationEpsilon := flit "1.0e-5"
  if (fabsf (fromRotation.x - blendedRotation.x)).lt rotationEpsilon &&
      (fabsf (fromRotation.y - blendedRotation.y)).lt rotationEpsilon &&
      (fabsf (fromRotation.z - blendedRotation.z)).lt rotationEpsilon &&
      (fabsf (fromRotation.w - blendedRotation.w)).lt rotationEpsilon then
    src
  else
    setQuat blendedRotation

/-- `GmMat3::RotateX(angle)`. -/
def rotateX (self : Mat3) (angle : B32) : Mat3 :=
  let sine := ciSin angle
  let cosine := ciCos angle
  let oldY := self.row .Y
  let oldZ := self.row .Z
  let m1 := self.setRow .Y (GmMath.add (GmMath.scale oldY cosine) (GmMath.scale oldZ (-sine)))
  m1.setRow .Z (GmMath.add (GmMath.scale oldY sine) (GmMath.scale oldZ cosine))

/-- `GmMat3::RotateY(angle)`. -/
def rotateY (self : Mat3) (angle : B32) : Mat3 :=
  let sine := ciSin angle
  let cosine := ciCos angle
  let oldX := self.row .X
  let oldZ := self.row .Z
  let m1 := self.setRow .X (GmMath.add (GmMath.scale oldX cosine) (GmMath.scale oldZ sine))
  m1.setRow .Z (GmMath.add (GmMath.scale oldX (-sine)) (GmMath.scale oldZ cosine))

/-- `GmMat3::RotateZ(angle)`. -/
def rotateZ (self : Mat3) (angle : B32) : Mat3 :=
  let sine := ciSin angle
  let cosine := ciCos angle
  let oldX := self.row .X
  let oldY := self.row .Y
  let m1 := self.setRow .X (GmMath.add (GmMath.scale oldX cosine) (GmMath.scale oldY (-sine)))
  m1.setRow .Y (GmMath.add (GmMath.scale oldX sine) (GmMath.scale oldY cosine))

/-- `QuarterTurnCosines[4] = {1, 0, -1, 0}`. -/
def quarterTurnCosine : Nat → B32
  | 0 => f1
  | 2 => flit "-1.0"
  | _ => f0

/-- `GmMat3::SetRotateQuarterY(quarterTurn)`. -/
def setRotateQuarterY (quarterTurn : Nat) : Mat3 :=
  let index := quarterTurn % 4
  let cosine := quarterTurnCosine index
  let sine := quarterTurnCosine ((index + 3) % 4)
  ⟨⟨cosine, f0, -sine⟩, ⟨f0, f1, f0⟩, ⟨sine, f0, cosine⟩⟩

/-- `GmMat3::SetUpVandDOV(up, directionOfView)`. -/
def setUpVandDOV (up directionOfView : Vec3) : Mat3 :=
  let sideSeed := GmMath.cross up directionOfView
  let side := GmMath.normalizeOr sideSeed sideSeed PhysicsTolerance.surfaceDirectionLengthSquared
  let normalizedUp := GmMath.normalizeOr up up PhysicsTolerance.surfaceDirectionLengthSquared
  ⟨side, normalizedUp, GmMath.cross side normalizedUp⟩

/-- `GmMat3::IsNearlyEqual`. -/
def isNearlyEqual (self rhs : Mat3) : Bool :=
  (self.row .X).isNearlyEqual (rhs.row .X) && (self.row .Y).isNearlyEqual (rhs.row .Y) &&
    (self.row .Z).isNearlyEqual (rhs.row .Z)

/-- `GmMat3::Inverse`. On a zero determinant the matrix is unchanged and `false` is returned. -/
def inverse (self : Mat3) : Bool × Mat3 :=
  let rowX := self.row .X
  let rowY := self.row .Y
  let rowZ := self.row .Z
  let cofactor00 := rowZ.z * rowY.y - rowY.z * rowZ.y
  let cofactor01 := rowX.z * rowZ.y - rowX.y * rowZ.z
  let cofactor02 := rowX.y * rowY.z - rowX.z * rowY.y
  let determinant := (rowZ.x * cofactor02 + rowX.x * cofactor00) + rowY.x * cofactor01
  if determinant.eq f0 then (false, self)
  else
    let inverseDeterminant := f1 / determinant
    let inv : Mat3 :=
      ⟨⟨cofactor00 * inverseDeterminant,
          (rowZ.x * rowY.z - rowY.x * rowZ.z) * inverseDeterminant,
          (rowY.x * rowZ.y - rowZ.x * rowY.y) * inverseDeterminant⟩,
       ⟨cofactor01 * inverseDeterminant,
          (rowZ.z * rowX.x - rowX.z * rowZ.x) * inverseDeterminant,
          (rowX.y * rowZ.x - rowX.x * rowZ.y) * inverseDeterminant⟩,
       ⟨cofactor02 * inverseDeterminant,
          (rowX.z * rowY.x - rowY.z * rowX.x) * inverseDeterminant,
          (rowY.y * rowX.x - rowX.y * rowY.x) * inverseDeterminant⟩⟩
    (true, inv)

/-- `GmMat3::IsOrthogonal`. -/
def isOrthogonal (self : Mat3) : Bool :=
  let rowX := self.row .X
  let rowY := self.row .Y
  let rowZ := self.row .Z
  (fabsf (GmMath.dot rowX rowY)).lt (flit "0.001") &&
    (fabsf (GmMath.dot rowX rowZ)).lt (flit "0.001") &&
    (fabsf (GmMath.dot rowY rowZ)).lt (flit "0.001")

/-- `HasUnitLength` (anonymous namespace in gm_matrix.cpp). -/
private def hasUnitLength (value : Vec3) : Bool :=
  (fabsf (sqrtf (GmMath.lengthSquared value) - f1)).lt (flit "0.001")

/-- `GmMat3::IsIndirect`. -/
def isIndirect (self : Mat3) : Bool :=
  let rowX := self.row .X
  let rowY := self.row .Y
  let rowZ := self.row .Z
  (GmMath.dot rowZ (GmMath.cross rowX rowY)).lt f0

/-- `GmMat3::IsOrthonormal`. -/
def isOrthonormal (self : Mat3) : Bool :=
  hasUnitLength (self.row .X) && hasUnitLength (self.row .Y) && hasUnitLength (self.row .Z) &&
    self.isOrthogonal

/-- `GmMat3::OrthoNormalize`. -/
def orthoNormalize (self : Mat3) : Mat3 :=
  let rowX := GmMath.normalizeOr (self.row .X) (self.row .X) PhysicsTolerance.surfaceDirectionLengthSquared
  let rowZSeed := GmMath.cross rowX (self.row .Y)
  let rowZ := GmMath.normalizeOr rowZSeed rowZSeed PhysicsTolerance.surfaceDirectionLengthSquared
  let m1 := self.setRow .X rowX
  let m2 := m1.setRow .Y (GmMath.cross rowZ rowX)
  m2.setRow .Z rowZ

end Mat3
end Engine
end Forever
