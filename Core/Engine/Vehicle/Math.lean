/-
  Port of ForeverValidator `engine/scene/scene_vehicle_math.cpp` / `.h`, including
  `SmoothValue` (global in the C++).

  `GmVec3` is `Vec3` (binary32 components). The `GmMath`/`GmVec3` helpers are the ones already
  ported under `Forever.Engine.Gm`.
-/
import Core.Engine.Vehicle.Tuning

namespace Forever
namespace Engine

/-- `SmoothValue(current, target, maxStep)`. -/
def smoothValue (current target maxStep : B32) : B32 :=
  if (target + maxStep).lt current then
    subF32 current maxStep
  else if (subF32 target maxStep).gt current then
    current + maxStep
  else
    target

namespace SceneVehicleMath

/-- `SceneVehicleMath::WheelSpinAnglePeriod = 512.0f * Pi`. -/
def wheelSpinAnglePeriod : B32 := flit "512.0" * pi

/-- `Zero()`: `GmVec3 {}`. -/
def zero : Vec3 := Vec3.zero

/-- `Accumulate(accumulator, value)`: returns the new accumulator. -/
def accumulate (accumulator value : Vec3) : Vec3 := GmMath.add accumulator value

def lengthSquared (value : Vec3) : B32 := GmMath.lengthSquared value

def lengthSquaredYXZ (value : Vec3) : B32 := value.y * value.y + value.x * value.x + value.z * value.z

def dot (left right : Vec3) : B32 := GmMath.dot left right

def dotXYZ (left right : Vec3) : B32 := GmMath.dot left right

def dotYXZ (left right : Vec3) : B32 :=
  left.y * right.y + left.x * right.x + left.z * right.z

def scale (value : Vec3) (s : B32) : Vec3 := GmMath.scale value s

def add (left right : Vec3) : Vec3 := GmMath.add left right

def subtract (left right : Vec3) : Vec3 := GmMath.subtract left right

def cross (left right : Vec3) : Vec3 := GmMath.cross left right

def normalizeOr (value shortVectorResult : Vec3) (minimumLengthSquared : B32) : Vec3 :=
  GmMath.normalizeOr value shortVectorResult minimumLengthSquared

def normalizeIfLongEnough (value : Vec3) (minimumLengthSquared : B32) : Vec3 :=
  normalizeOr value value minimumLengthSquared

/-- `GmVec3::GetAngle`. -/
def angle (left right : Vec3) : B32 := Vec3.getAngle left right

def subtractProducts (a b c d : B32) : B32 := subF32 (a * b) (c * d)

/-- `Reciprocal(value) = 1.0f / value`. -/
def reciprocal (value : B32) : B32 := f1 / value

def verticalComponent (value : Vec3) : B32 := value.y

/-- `ZeroScaled(value)`: the argument is ignored and the result is `0.0f`. -/
def zeroScaled (_value : B32) : B32 := f0

def directSpringForce (restAbsorb damperAbsorb springCoefficient staticSpringScale : B32) : B32 :=
  subF32 restAbsorb damperAbsorb * (springCoefficient * staticSpringScale)

def followAbsorbForce (restAbsorb damperAbsorb springCoefficient damperCoefficient
    damperVelocity : B32) : B32 :=
  let springForce := subF32 restAbsorb damperAbsorb * springCoefficient
  subF32 springForce (damperCoefficient * damperVelocity)

def followAbsorbTarget (restAbsorb baseAbsorb deltaTime followCoefficient : B32) : B32 :=
  let displacement := subF32 restAbsorb baseAbsorb
  displacement * deltaTime * followCoefficient + baseAbsorb

end SceneVehicleMath

end Engine
end Forever
