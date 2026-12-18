/-
  `EPlugSurfaceMaterialId` (ForeverValidator `engine/game/surface_material.h`).
  The enum is `std::uint8_t`; it is modelled as a `Nat` holding the same value.
  Only the ids the physics code names are given a constant; `count` is
  `EPlugSurfaceMaterialId_Count`.
-/
namespace Forever
namespace Engine

abbrev SurfaceMaterialId := Nat

namespace SurfaceMaterialId

/-- `EPlugSurfaceMaterialId_Concrete` (the default of `GmCollision`). -/
def concrete : SurfaceMaterialId := 0
def ice : SurfaceMaterialId := 3
def rubber : SurfaceMaterialId := 9
def slidingRubber : SurfaceMaterialId := 10
def test : SurfaceMaterialId := 11
def golfBall : SurfaceMaterialId := 23
def golfWall : SurfaceMaterialId := 24
def golfGround : SurfaceMaterialId := 25

/-- `EPlugSurfaceMaterialId_Count`. -/
def count : Nat := 31

end SurfaceMaterialId

end Engine
end Forever
