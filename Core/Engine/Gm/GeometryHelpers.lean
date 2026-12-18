/-
  Port of ForeverValidator `engine/physics/geometry/geometry_helpers.cpp`
  (namespace `GmMath`) and `physics_tolerances.h`.
-/
import Core.Engine.Gm.Types

namespace Forever
namespace Engine

namespace PhysicsTolerance
def collisionDistance : B32 := flit "1.0e-5"
def surfaceDirectionLength : B32 := flit "1.0e-5"
/-- `constexpr float` product, folded in binary32. -/
def surfaceDirectionLengthSquared : B32 := surfaceDirectionLength * surfaceDirectionLength
def collisionSpeedSquared : B32 := flit "1.0e-5"
def sphereContactNormalAlignment : B32 := flit "0.8660254"
def forceFieldDistance : B32 := flit "1.0e-5"
def forceFieldDistanceSquared : B32 := forceFieldDistance * forceFieldDistance
end PhysicsTolerance

namespace GmMath

private def sumProducts (l r : Vec3) : B32 :=
  let xy := l.x * r.x + l.y * r.y
  xy + l.z * r.z

def scale (v : Vec3) (s : B32) : Vec3 := ⟨v.x * s, v.y * s, v.z * s⟩

private def normalize (v : Vec3) (lengthSquared : B32) : Vec3 :=
  scale v (f1 / sqrtf lengthSquared)

def dot (l r : Vec3) : B32 := sumProducts l r
def lengthSquared (v : Vec3) : B32 := sumProducts v v
def add (l r : Vec3) : Vec3 := ⟨l.x + r.x, l.y + r.y, l.z + r.z⟩
def subtract (l r : Vec3) : Vec3 := ⟨l.x - r.x, l.y - r.y, l.z - r.z⟩
def negate (v : Vec3) : Vec3 := ⟨-v.x, -v.y, -v.z⟩
def cross (l r : Vec3) : Vec3 :=
  ⟨l.y * r.z - l.z * r.y, l.z * r.x - l.x * r.z, l.x * r.y - l.y * r.x⟩

def normalizeOr (v shortVectorResult : Vec3) (minimumLengthSquared : B32) : Vec3 :=
  let ls := lengthSquared v
  if ls.gt minimumLengthSquared then normalize v ls else shortVectorResult

def transformDirection (m : Mat3) (d : Vec3) : Vec3 :=
  ⟨dot (m.row .X) d, dot (m.row .Y) d, dot (m.row .Z) d⟩

def transformDirectionTranspose (m : Mat3) (d : Vec3) : Vec3 :=
  ⟨dot m.basisX d, dot m.basisY d, dot m.basisZ d⟩

def transformPoint (t : Iso4) (p : Vec3) : Vec3 :=
  add (transformDirection t.rotation p) t.translation

def compose (first second : Mat3) : Mat3 :=
  ⟨transformDirection second first.basisX, transformDirection second first.basisY,
   transformDirection second first.basisZ⟩

def multiplyByTranspose (l r : Mat3) : Mat3 :=
  ⟨⟨dot r.basisX l.basisX, dot r.basisY l.basisX, dot r.basisZ l.basisX⟩,
   ⟨dot r.basisX l.basisY, dot r.basisY l.basisY, dot r.basisZ l.basisY⟩,
   ⟨dot r.basisX l.basisZ, dot r.basisY l.basisZ, dot r.basisZ l.basisZ⟩⟩

def nearlyEqual (value reference : B32) : Bool :=
  let tolerance := fabsf reference * flit "1.0e-5"
  (reference - tolerance).le value && value.le (reference + tolerance)

end GmMath
end Engine
end Forever
