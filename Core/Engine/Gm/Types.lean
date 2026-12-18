/-
  Port of ForeverValidator `engine/core/gm_types.h`: geometry value types.
  All components are binary32 (`B32`); arithmetic on them is IEEE binary32
  with round-to-nearest-even, one rounding per C++ operation.

  Conventions (same as the C++):
  * `Mat3` stores three basis vectors (columns). `Element row column` is
    `(basis column).row`; `Row axis` gathers that component of every basis.
  * Operator precedence/associativity of `+ - * /` on `B32` is the C++ one,
    so C++ expressions port token for token: `a*b + c*d + e*f` means
    `((a*b) + (c*d)) + (e*f)` in both languages.
-/
import Core.Engine.Binary32Math

namespace Forever
namespace Engine

/-- `GmAxis`. -/
inductive Axis | X | Y | Z
  deriving DecidableEq, Repr, Inhabited

structure Vec3 where
  x : B32
  y : B32
  z : B32
  deriving DecidableEq, Repr, Inhabited

structure Vec4 where
  x : B32
  y : B32
  z : B32
  w : B32
  deriving DecidableEq, Repr, Inhabited

/-- `GmQuat` (field order w, x, y, z as in the C++ struct). -/
structure Quat where
  w : B32
  x : B32
  y : B32
  z : B32
  deriving DecidableEq, Repr, Inhabited

structure Mat3 where
  basisX : Vec3
  basisY : Vec3
  basisZ : Vec3
  deriving DecidableEq, Repr, Inhabited

structure Iso4 where
  rotation : Mat3
  translation : Vec3
  deriving DecidableEq, Repr, Inhabited

/-- binary32 `0.0f`. -/
def f0 : B32 := Fp.zero fmt32 false
/-- binary32 `1.0f`. -/
def f1 : B32 := flit "1.0"

namespace Vec3
def zero : Vec3 := ⟨f0, f0, f0⟩
def component (v : Vec3) : Axis → B32
  | .X => v.x | .Y => v.y | .Z => v.z
end Vec3

namespace Mat3
def zero : Mat3 := ⟨Vec3.zero, Vec3.zero, Vec3.zero⟩
def basis (m : Mat3) : Axis → Vec3
  | .X => m.basisX | .Y => m.basisY | .Z => m.basisZ
/-- `Element(row, column)` = component `row` of basis `column`. -/
def element (m : Mat3) (row column : Axis) : B32 := (m.basis column).component row
def row (m : Mat3) (a : Axis) : Vec3 :=
  ⟨m.basisX.component a, m.basisY.component a, m.basisZ.component a⟩
def setDiagonal (x y z : B32) : Mat3 :=
  ⟨⟨x, f0, f0⟩, ⟨f0, y, f0⟩, ⟨f0, f0, z⟩⟩
end Mat3

/-- `CIsqrt` (both C++ modes agree; see `ciSqrt`). -/
def sqrtf (x : B32) : B32 := ciSqrt false x
def fabsf (x : B32) : B32 := x.abs

end Engine
end Forever
