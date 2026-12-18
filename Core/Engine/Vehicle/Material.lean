/-
  Port of ForeverValidator `engine/scene/scene_vehicle_material.cpp` / `.h`.

  `CPlugBitmap *` is modelled as an opaque handle (`Option UInt64`, `none` = nullptr): the
  pointer is only stored and compared here. The CMwNod base (refcounting, bookkeeping) is not
  modelled. The C++ destructors are defaulted and have no effect on the values.
-/
import Core.Engine.Gm.Types

namespace Forever
namespace Engine

/-- `CSceneVehicleMaterial::SBlendableVals`. -/
structure BlendableVals where
  x : B32 := f0
  y : B32 := f0
  z : B32 := f0
  w : B32 := f0
  deriving Inhabited

/-- `CSceneVehicleMaterial`. -/
structure SceneVehicleMaterial where
  blendableVals : BlendableVals := {}
  fakeContactBitmap : Option UInt64 := none
  fakeContactPeriodX : B32 := f0
  fakeContactPeriodZ : B32 := f0
  fakeContactSpeedScale : B32 := f0
  fakeContactDepthMax : B32 := f0
  feedbackSpeedDivisor : B32 := f0
  feedbackScale : B32 := f0
  materialNaturalId : UInt32 := 0
  deriving Inhabited

namespace SceneVehicleMaterial

/-- `Configure(...)`: every member is overwritten, the bitmap pointer is cleared. -/
def configure (_m : SceneVehicleMaterial) (blendableValues : BlendableVals)
    (contactPeriodX contactPeriodZ contactSpeedScale contactDepthMax
      feedbackSpeedDenominator feedbackScaleValue : B32) (naturalId : UInt32) :
    SceneVehicleMaterial :=
  { blendableVals := blendableValues
    fakeContactBitmap := none
    fakeContactPeriodX := contactPeriodX
    fakeContactPeriodZ := contactPeriodZ
    fakeContactSpeedScale := contactSpeedScale
    fakeContactDepthMax := contactDepthMax
    feedbackSpeedDivisor := feedbackSpeedDenominator
    feedbackScale := feedbackScaleValue
    materialNaturalId := naturalId }

/-- `AttachFakeContactBitmap(bitmap)`. -/
def attachFakeContactBitmap (m : SceneVehicleMaterial) (bitmap : Option UInt64) :
    SceneVehicleMaterial :=
  { m with fakeContactBitmap := bitmap }

end SceneVehicleMaterial

/-- A fake-contact texture as `CreateFakeContacts` samples it: `available` is false when the
    engine cannot get its texels (not in system memory and `ReGenerate` fails); `pixels` holds
    `*GetPixel(x, y)` at index `y * width + x`. -/
structure FakeContactBitmapData where
  available : Bool := false
  width : Nat := 0
  height : Nat := 0
  pixels : ByteArray := ByteArray.empty
  deriving Inhabited

/-- `CSceneVehicleMaterialContainer`. -/
structure SceneVehicleMaterialContainer where
  materials : Array SceneVehicleMaterial := #[]
  /-- The fake-contact textures: a material's `fakeContactBitmap` is an index into this array. -/
  fakeContactBitmaps : Array FakeContactBitmapData := #[]
  deriving Inhabited

namespace SceneVehicleMaterialContainer

/-- `Clear()`. -/
def clear (_c : SceneVehicleMaterialContainer) : SceneVehicleMaterialContainer := {}

/-- `AddMaterial()`: appends a default material. The C++ returns a reference to it; the port
    returns the new container and the index of that element. -/
def addMaterial (c : SceneVehicleMaterialContainer) : SceneVehicleMaterialContainer × Nat :=
  ({ c with materials := c.materials.push {} }, c.materials.size)

/-- `MaterialCount()`. -/
def materialCount (c : SceneVehicleMaterialContainer) : UInt32 := c.materials.size.toUInt32

/-- `MaterialAt(index)`: unchecked indexing in C++. -/
def materialAt (c : SceneVehicleMaterialContainer) (index : UInt32) : SceneVehicleMaterial :=
  c.materials[index.toNat]!

end SceneVehicleMaterialContainer

end Engine
end Forever
