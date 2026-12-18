/-
  The uberbug, reduced to the lines that make the speed.

  Of the whole tick, three pieces of the game decide an uber; everything else only adds or takes
  a bounded amount (`SpeedGain.lean`):

  1. **The centre** (`EnterCircularBurnout`): `targetRadius = BurnoutRadiusFromSpeed(nose speed)
     + baseRadius`, the centre that far from the body centre along the world tangent
     (`enterCircularBurnoutPlace_started`).
  2. **The pull** (`ApplyCircularBurnoutForces`), two lines of floats: `pullMagnitude` below.
  3. **Its speed over a substep**: `K = |pullMagnitude| · dt / m` (`kernelSpeed`), which can raise
     the squared speed by at most `2·V·K + K²`.

  `radiusCorrection_is_kernel` proves that every pull the engine applies is exactly `pullMagnitude`
  of its own observed radius, target, radial and tangential speeds.
-/
import Uberbug.EngineFacts
import Uberbug.SpeedGain

namespace Forever
namespace Uber
open Engine Engine.CarDyn

/-- **The pull**, as the game computes it (floats):
    `exponent = (r − R)·a − v_r·b`, `magnitude = (t² / r) · e^exponent`, with `t²` computed in
    double precision and rounded to float, and `e^x` the engine's `ciExp`. For the StadiumCar,
    `a = 1` and `b = 0.2`. -/
def pullMagnitude (t r R vr a b : B32) : B32 :=
  let exponent := (r - R) * a - vr * b
  (Fp.toB32 (@Fp.mul fmt64 (d64 t) (d64 t)) / r) * ciExp exponent

/-- Every pull the engine applies is the kernel: its magnitude is `pullMagnitude` of its own
    tangential speed, radius, target radius and radial speed, with the tuning's two scales. -/
theorem radiusCorrection_is_kernel (t : CarTuning) (car : CarState) (bc ls : Vec3) (yaw : B32)
    (g : Bool) (w : Int) (k : CorrectionObs) (h : radiusCorrection t car bc ls yaw g w = some k) :
    k.magnitude = pullMagnitude k.tangentSpeed k.radius k.targetRadius k.radialSpeed
      t.gearedDrive.burnout.radiusCorrectionScale t.gearedDrive.burnout.radiusCorrectionSpeedScale := by
  have hs := radiusCorrection_spec t car bc ls yaw g w k h
  simp only at hs
  obtain ⟨_, _, _, _, _, hr, hrs, hts, htr, hexp, hmag, _⟩ := hs
  rw [hmag, hexp, hr, hrs, hts, htr]
  rfl

end Uber
end Forever
