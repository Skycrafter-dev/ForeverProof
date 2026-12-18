/-
  Port of ForeverValidator `engine/core/gm_vector.cpp`: GmVec3, GmVec4 and
  GmIso4::GetDir.

  Conventions:
  * A mutating C++ method becomes a function taking the old value (`self`)
    and returning the new one. A method that overwrites `*this` completely
    takes only its inputs.
  * Every expression keeps the C++ operation order and parenthesization.
-/
import Core.Engine.Gm.GeometryHelpers

namespace Forever
namespace Engine

namespace Vec4

/-- `GmVec4::PlaneEqIsNearlyEqual`. The two tolerance parameters are unused in C++. -/
def planeEqIsNearlyEqual (self other : Vec4) : Bool :=
  let normalDot := other.y * self.y + other.x * self.x + other.z * self.z
  normalDot.ge (flit "0.9900000095367432") &&
    (fabsf (self.w - other.w)).le (flit "0.10000000149011612")

/-- `GmVec4::PlaneEqMult`. -/
def planeEqMult (self : Vec4) (iso : Iso4) : Vec4 :=
  let r := iso.rotation
  let nx := (r.basisX.y * self.y + r.basisX.x * self.x) + r.basisX.z * self.z
  let ny := (r.basisY.x * self.x + r.basisY.y * self.y) + r.basisY.z * self.z
  let nz := (r.basisZ.x * self.x + r.basisZ.y * self.y) + r.basisZ.z * self.z
  ⟨nx, ny, nz,
   self.w - ((nx * iso.translation.x + ny * iso.translation.y) + nz * iso.translation.z)⟩

end Vec4

namespace Vec3

/-- `GmVec3::ZeroForComputeCorpusForces`. -/
def zeroForComputeCorpusForces : Vec3 := ⟨f0, f0, f0⟩

def dot (self rhs : Vec3) : B32 := self.x * rhs.x + self.y * rhs.y + self.z * rhs.z

def lengthSquaredForCollision (self : Vec3) : B32 :=
  self.y * self.y + self.x * self.x + self.z * self.z

def lengthSquaredYXZ (self : Vec3) : B32 :=
  let xy := self.y * self.y + self.x * self.x
  xy + self.z * self.z

def negated (self : Vec3) : Vec3 := ⟨-self.x, -self.y, -self.z⟩

/-- `GmVec3::operator-`. -/
def opSub (self rhs : Vec3) : Vec3 := ⟨self.x - rhs.x, self.y - rhs.y, self.z - rhs.z⟩

def cross (self rhs : Vec3) : Vec3 :=
  ⟨self.y * rhs.z - self.z * rhs.y,
   self.z * rhs.x - self.x * rhs.z,
   self.x * rhs.y - self.y * rhs.x⟩

def subtractForCollision (self rhs : Vec3) : Vec3 :=
  ⟨self.x - rhs.x, self.y - rhs.y, self.z - rhs.z⟩

def addForCollision (self rhs : Vec3) : Vec3 :=
  ⟨self.x + rhs.x, self.y + rhs.y, self.z + rhs.z⟩

def scaleForCollision (self : Vec3) (scale : B32) : Vec3 :=
  ⟨self.x * scale, self.y * scale, self.z * scale⟩

def normalizeForCollision (self : Vec3) (epsilonSq : B32) : Vec3 :=
  let lengthSq := self.dot self
  if epsilonSq.lt lengthSq then self.scaleForCollision (f1 / sqrtf lengthSq) else self

def minComponentForGmSurf (self : Vec3) : B32 :=
  let out := if self.x.lt self.y then self.x else self.y
  if out.lt self.z then out else self.z

def maxComponentForGmSurf (self : Vec3) : B32 :=
  let out := if self.x.gt self.y then self.x else self.y
  if out.gt self.z then out else self.z

def multEllipsoidMeshWorldNormalForGmSurf (self : Vec3) (rotation : Mat3) : Vec3 :=
  let resultX := (rotation.element .X .X * self.x + rotation.element .X .Y * self.y) +
    rotation.element .X .Z * self.z
  let resultY := (rotation.element .Y .X * self.x + rotation.element .Y .Y * self.y) +
    rotation.element .Y .Z * self.z
  let resultZ := (rotation.element .Z .X * self.x + rotation.element .Z .Y * self.y) +
    rotation.element .Z .Z * self.z
  ⟨resultX, resultY, resultZ⟩

/-- `Mult(const GmMat3&)`. -/
def multMat3 (self : Vec3) (matrix : Mat3) : Vec3 := GmMath.transformDirection matrix self

/-- `Mult(const GmIso4&)`. -/
def multIso4 (self : Vec3) (transform : Iso4) : Vec3 := GmMath.transformPoint transform self

/-- `MultTranspose(const GmMat3&)`. -/
def multTransposeMat3 (self : Vec3) (matrix : Mat3) : Vec3 :=
  GmMath.transformDirectionTranspose matrix self

def transformAndNormalizeDirectionForGmSurf (self : Vec3) (iso : Iso4) (epsilonSq : B32) : Vec3 :=
  (self.multMat3 iso.rotation).normalizeForCollision epsilonSq

def multInverseIso4LocalForGmSurf (self : Vec3) (iso : Iso4) : Vec3 :=
  let shifted : Vec3 := ⟨self.x - iso.translation.x, self.y - iso.translation.y,
    self.z - iso.translation.z⟩
  shifted.multTransposeMat3 iso.rotation

/-- `MultInverse(const GmIso4&)`. -/
def multInverseIso4 (self : Vec3) (transform : Iso4) : Vec3 :=
  GmMath.transformDirectionTranspose transform.rotation (GmMath.subtract self transform.translation)

def localToWorldMat3ForSolveImpulse (self : Vec3) (rotation : Mat3) : Vec3 :=
  ⟨(rotation.element .X .Y * self.y + rotation.element .X .X * self.x) +
      rotation.element .X .Z * self.z,
   (rotation.element .Y .X * self.x + rotation.element .Y .Y * self.y) +
      rotation.element .Y .Z * self.z,
   (rotation.element .Z .X * self.x + rotation.element .Z .Y * self.y) +
      rotation.element .Z .Z * self.z⟩

def localToWorldMat3SideAForSolveImpulse (self : Vec3) (rotation : Mat3) : Vec3 :=
  ⟨(rotation.element .X .Y * self.y + rotation.element .X .X * self.x) +
      rotation.element .X .Z * self.z,
   (rotation.element .Y .Y * self.y + rotation.element .Y .X * self.x) +
      rotation.element .Y .Z * self.z,
   (rotation.element .Z .Y * self.y + rotation.element .Z .X * self.x) +
      rotation.element .Z .Z * self.z⟩

def scaleInPlaceForComputeCorpusForces (self : Vec3) (scale : B32) : Vec3 :=
  ⟨self.x * scale, self.y * scale, scale * self.z⟩

def accumulateForComputeCorpusForces (self value : Vec3) : Vec3 :=
  ⟨value.x + self.x, value.y + self.y, value.z + self.z⟩

def addScaledForComputeCorpusForces (self value : Vec3) (scale : B32) : Vec3 :=
  self.accumulateForComputeCorpusForces (value.scaleInPlaceForComputeCorpusForces scale)

def physicsStep2LinearSpeedLength (self : Vec3) : B32 :=
  sqrtf ((self.y * self.y + self.x * self.x) + self.z * self.z)

def physicsStep2AngularSpeedLength (self : Vec3) : B32 :=
  sqrtf ((self.x * self.x + self.y * self.y) + self.z * self.z)

def normalizeIfAboveAngleEpsilon (self : Vec3) : Vec3 :=
  GmMath.normalizeOr self self PhysicsTolerance.surfaceDirectionLengthSquared

/-- `GmVec3::GetAngle`, with `AngleEpsilon = 1.0e-5f`. -/
def getAngle (lhs rhs : Vec3) : B32 :=
  let angleEpsilon := flit "1.0e-5"
  let contractedDot :=
    fromDouble (Fp.toB64 (GmMath.dot lhs rhs) * (dint 1 - Fp.toB64 angleEpsilon))
  let angle := ciAcos false contractedDot
  if angle.le angleEpsilon then angle
  else
    let normalizedLhs := GmMath.normalizeOr lhs lhs PhysicsTolerance.surfaceDirectionLengthSquared
    let normalizedRhs := GmMath.normalizeOr rhs rhs PhysicsTolerance.surfaceDirectionLengthSquared
    if (GmMath.cross normalizedLhs normalizedRhs).y.lt f0 then -angle else angle

/-- `SetMult(const GmVec3&, const GmMat3&)`. -/
def setMultMat3 (source : Vec3) (matrix : Mat3) : Vec3 := GmMath.transformDirection matrix source

/-- `SetMult(const GmVec3&, const GmIso4&)`. -/
def setMultIso4 (source : Vec3) (transform : Iso4) : Vec3 := GmMath.transformPoint transform source

/-- `SetMultTranspose(const GmVec3&, const GmMat3&)`. -/
def setMultTransposeMat3 (source : Vec3) (matrix : Mat3) : Vec3 :=
  GmMath.transformDirectionTranspose matrix source

def isNearlyEqual (self rhs : Vec3) : Bool :=
  GmMath.nearlyEqual self.x rhs.x && GmMath.nearlyEqual self.y rhs.y &&
    GmMath.nearlyEqual self.z rhs.z

end Vec3

namespace Iso4

/-- `GmIso4::GetDir`. -/
def getDir (self : Iso4) : Vec3 := self.rotation.basisZ

end Iso4

end Engine
end Forever
