/-
  Port of ForeverValidator `engine/physics/dynamics/hms_poc.cpp` and the
  `CHmsSoundSource` members of `hms_poc.h`.

  Not modelled: the `CHmsPoc` base-class constructor and destructor
  (`hms_zone_element.cpp`, outside this module), and the `CMwNodRef<CPlugSound>`
  reference count (bookkeeping, no simulated value). `sound` is kept as an id.
-/
import Core.Engine.Dynamics.World

namespace Forever
namespace Engine

/-- `CHmsSoundSource`. -/
structure HmsSoundSource where
  sound : Option Nat := none
  volume : B32 := f1
  pitch : B32 := f1
  pan : B32 := f0
  playing : Bool := false
  deriving DecidableEq, Repr, Inhabited

namespace HmsSoundSource

/-- `ResetSoundParams()`: volume 1, pitch 1, pan 0. -/
def resetSoundParams (s : HmsSoundSource) : HmsSoundSource :=
  { s with volume := f1, pitch := f1, pan := f0 }

/-- `CHmsSoundSource::CHmsSoundSource()`: the base constructor, then `ResetSoundParams()`. -/
def ctor : HmsSoundSource := resetSoundParams {}

end HmsSoundSource

end Engine
end Forever
