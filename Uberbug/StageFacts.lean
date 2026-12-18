/-
  Exact facts about how each stage of a collision substep changes the body's linear velocity,
  proved from the engine functions (`CHmsDyna`). They are the engine side of the stage bounds of
  `SpeedGain.lean`:

  * post-collision (`DoPostCollisionDynamic`) never changes the velocity (its budget is 0);
  * the pre-collision integration (`DoPreCollisionDynamic`) changes it by exactly
    `(force · 1/m) · dt` per component, in float arithmetic, and by nothing when the body is
    kinematic or frozen: the forces stage is the total force of the substep, pull included.
-/
import Core.Engine.Dynamics.DynaCore

namespace Forever
namespace Uber
open Engine

/-- The post-collision replacement moves the body; it never changes its velocity. -/
theorem doPostCollisionDynamic_linearSpeed (d : HmsDyna) :
    d.doPostCollisionDynamic.currentState.linearSpeed = d.currentState.linearSpeed := rfl

theorem integrateRotation_linearSpeed (d : HmsDyna) (src dst : HmsStateDyna) (dt : B32) :
    (HmsDyna.integrateRotation d src dst dt).linearSpeed = dst.linearSpeed := by
  unfold HmsDyna.integrateRotation
  dsimp only
  split <;> rfl

/-- The integration adds `(force · 1/m) · dt` to the velocity, component by component, in the
    engine's float operations (`v + (F·m⁻¹)·dt`; the C++ writes `dt · (F_z·m⁻¹)` for z). -/
theorem doPreCollisionDynamic_linearSpeed (d : HmsDyna) (dt : B32)
    (h : d.isKinematicOrFrozen = false) :
    (d.doPreCollisionDynamic dt).currentState.linearSpeed =
      let v := d.currentState.linearSpeed
      let F := d.currentState.force
      let im := d.inverseMass
      (⟨v.x + F.x * im * dt, v.y + F.y * im * dt, v.z + dt * (F.z * im)⟩ : Vec3) := by
  simp only [HmsDyna.doPreCollisionDynamic, HmsDyna.integrateStep, h, Bool.false_eq_true, ↓reduceIte]
  split
  · rfl
  · simp only [integrateRotation_linearSpeed]

/-- A kinematic or frozen body is not integrated: its velocity stays. -/
theorem doPreCollisionDynamic_linearSpeed_frozen (d : HmsDyna) (dt : B32)
    (h : d.isKinematicOrFrozen = true) :
    (d.doPreCollisionDynamic dt).currentState.linearSpeed = d.currentState.linearSpeed := by
  simp only [HmsDyna.doPreCollisionDynamic, HmsDyna.integrateStep, h]
  rfl

end Uber
end Forever
