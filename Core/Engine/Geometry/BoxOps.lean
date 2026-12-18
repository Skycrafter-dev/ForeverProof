/-
  `GmBoxAligned` operations that the geometry module calls but that are defined in
  other ForeverValidator files: `TestInter`, `Union`, `SetMult`/`Mult` (from
  `engine/core/gm_bounds.cpp`) and `LongestAxis` (from
  `engine/physics/collision/collision_groups.cpp`). `std::min`/`std::max` are
  the C++ operators on floats, `(b < a) ? b : a` and `(a < b) ? b : a`.
-/
import Core.Engine.Geometry.Surface
import Core.Engine.Gm.GeometryHelpers

namespace Forever
namespace Engine

/-- `std::min(a, b)` on binary32. -/
def stdMinF (a b : B32) : B32 := if b.lt a then b else a

/-- `std::max(a, b)` on binary32. -/
def stdMaxF (a b : B32) : B32 := if a.lt b then b else a

/-- `std::fabs` applied componentwise to a matrix (`AbsoluteElements`). -/
def absoluteElements (m : Mat3) : Mat3 :=
  ⟨⟨fabsf m.basisX.x, fabsf m.basisX.y, fabsf m.basisX.z⟩,
   ⟨fabsf m.basisY.x, fabsf m.basisY.y, fabsf m.basisY.z⟩,
   ⟨fabsf m.basisZ.x, fabsf m.basisZ.y, fabsf m.basisZ.z⟩⟩

namespace BoxAligned

/-- `AxisIntervalsOverlap` (gm_bounds.cpp): `!(extentSum < |centerB - centerA|)`. -/
private def axisIntervalsOverlap (centerA extentA centerB extentB : B32) : Bool :=
  let distance := fabsf (centerB - centerA)
  let extentSum := extentB + extentA
  !(extentSum.lt distance)

/-- `GmBoxAligned::TestInter` (returns `int` in C++; `true` for 1). -/
def testInter (self rhs : BoxAligned) : Bool :=
  if !axisIntervalsOverlap self.center.z self.halfExtents.z rhs.center.z rhs.halfExtents.z then
    false
  else if !axisIntervalsOverlap self.center.y self.halfExtents.y rhs.center.y rhs.halfExtents.y then
    false
  else
    axisIntervalsOverlap self.center.x self.halfExtents.x rhs.center.x rhs.halfExtents.x

/-- `GmBoxAligned::SetMinMax`. -/
def setMinMax (minPoint maxPoint : Vec3) : BoxAligned :=
  { center := GmMath.scale (GmMath.add minPoint maxPoint) (flit "0.5"),
    halfExtents := GmMath.scale (GmMath.subtract maxPoint minPoint) (flit "0.5") }

/-- `GmBoxAligned::Union`. The C++ method writes `*this`; the port returns the new box. -/
def union (self other : BoxAligned) : BoxAligned :=
  if !(self.halfExtents.x.ge f0) then
    other
  else if !(other.halfExtents.x.ge f0) then
    self
  else
    let minPoint : Vec3 :=
      ⟨stdMinF (self.center.x - self.halfExtents.x) (other.center.x - other.halfExtents.x),
       stdMinF (self.center.y - self.halfExtents.y) (other.center.y - other.halfExtents.y),
       stdMinF (self.center.z - self.halfExtents.z) (other.center.z - other.halfExtents.z)⟩
    let maxPoint : Vec3 :=
      ⟨stdMaxF (self.center.x + self.halfExtents.x) (other.center.x + other.halfExtents.x),
       stdMaxF (self.center.y + self.halfExtents.y) (other.center.y + other.halfExtents.y),
       stdMaxF (self.center.z + self.halfExtents.z) (other.center.z + other.halfExtents.z)⟩
    setMinMax minPoint maxPoint

/-- `GmBoxAligned::SetMult(box, transform)`: the centre is transformed as a point,
the half extents by the absolute rotation. -/
def setMult (box : BoxAligned) (transform : Iso4) : BoxAligned :=
  { center := GmMath.transformPoint transform box.center,
    halfExtents := GmMath.transformDirection (absoluteElements transform.rotation) box.halfExtents }

/-- `GmBoxAligned::Mult(transform)`. -/
def mult (self : BoxAligned) (transform : Iso4) : BoxAligned := setMult self transform

/-- `GmBoxAligned::LongestAxis`: ties keep the earlier axis (X before Y before Z). -/
def longestAxis (self : BoxAligned) : Axis := Id.run do
  let mut axis := Axis.X
  let mut longest := self.halfExtents.x
  if self.halfExtents.y.gt longest then
    axis := Axis.Y
    longest := self.halfExtents.y
  if self.halfExtents.z.gt longest then
    axis := Axis.Z
  return axis

end BoxAligned

end Engine
end Forever
