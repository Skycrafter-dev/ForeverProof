/-
  What the uberbug model relies on about the engine, proved from the ported engine functions
  (which are differential-tested against ForeverValidator): a donut-start or pull observation is
  recorded only where the game runs that step, under the game's own conditions, and it holds the
  values the game computed.
-/
import Core.Engine.Vehicle.Handling

namespace Forever
namespace Uber
open Engine Engine.CarDyn

@[simp] theorem withGearedDrive_uberEvents (c : CarState) (f) :
    (withGearedDrive c f).uberEvents = c.uberEvents := rfl

@[simp] theorem withGearedDrive_burnoutPhase (c : CarState) (f) :
    (withGearedDrive c f).gearedDrive = f c.gearedDrive := rfl

/-! ### The donut start -/

/-- `EnterCircularBurnout` records exactly one donut-start observation: the one made of its
    arguments and of the car it produced. -/
theorem enterCircularBurnout_uberEvents (t : CarTuning) (car : CarState) (env : CarEnv)
    (ls : Vec3) (yaw : B32) :
    (enterCircularBurnout t car env ls yaw).uberEvents =
      car.uberEvents.push (.donutEntry (donutEntryObs (enterCircularBurnoutCore t car env ls yaw) ls yaw)) :=
  rfl

theorem enterCircularBurnout_uberEvents_of (t : CarTuning) (c car : CarState) (env : CarEnv)
    (ls : Vec3) (yaw : B32) (h : c.uberEvents = car.uberEvents) :
    (enterCircularBurnout t c env ls yaw).uberEvents =
      car.uberEvents.push (.donutEntry (donutEntryObs (enterCircularBurnoutCore t c env ls yaw) ls yaw)) := by
  rw [enterCircularBurnout_uberEvents, h]

/-- `TryEnterForwardBurnout` records a donut start only when the game's conditions for one hold:
    no forced low-speed friction, ground material, gas and brake held (both low-speed gates above
    the threshold), nose speed strictly between `donutSpeedLow` and `donutSpeedHigh`, steering
    held. Otherwise it records nothing. -/
theorem tryEnterForwardBurnout_uberEvents (t : CarTuning) (car : CarState) (env : CarEnv)
    (ls : Vec3) (yaw frameY : B32) (tick : UInt32) (g : Int) :
    (tryEnterForwardBurnout t car env ls yaw frameY tick g).uberEvents = car.uberEvents ∨
    (car.controls.forcedLowSpeedFriction = false ∧ g ≠ 0 ∧
      car.controls.lowSpeedGateA.gt lowSpeedGateThreshold = true ∧
      car.controls.lowSpeedGateB.gt lowSpeedGateThreshold = true ∧
      ls.z.lt t.gearedDrive.burnout.donutSpeedHigh = true ∧
      ls.z.gt t.gearedDrive.burnout.donutSpeedLow = true ∧
      (fabsf yaw).lt scalarEpsilon = false ∧
      ∃ c, (tryEnterForwardBurnout t car env ls yaw frameY tick g).uberEvents =
        car.uberEvents.push (.donutEntry (donutEntryObs (enterCircularBurnoutCore t c env ls yaw) ls yaw))) := by
  unfold tryEnterForwardBurnout
  by_cases h1 : (car.controls.forcedLowSpeedFriction || g == 0) = true
  · left; simp only [h1, ↓reduceIte]
  · simp only [h1, Bool.false_eq_true, ↓reduceIte]
    by_cases h2 : (!(car.controls.lowSpeedGateA.gt lowSpeedGateThreshold &&
                    car.controls.lowSpeedGateB.gt lowSpeedGateThreshold)) = true
    · left; simp only [h2, ↓reduceIte]
    · simp only [h2, Bool.false_eq_true, ↓reduceIte]
      simp only [Bool.or_eq_true, beq_iff_eq, not_or, Bool.not_eq_true] at h1
      simp at h2
      by_cases h3 : (ls.z.lt t.gearedDrive.burnout.donutSpeedHigh &&
          ls.z.gt t.gearedDrive.burnout.donutSpeedLow && !((fabsf yaw).lt scalarEpsilon)) = true
      · simp only [h3, ↓reduceIte]
        have h3' := h3
        simp only [Bool.and_eq_true, Bool.not_eq_true'] at h3'
        exact Or.inr ⟨h1.1, h1.2, h2.1, h2.2, h3'.1.1, h3'.1.2, h3'.2, _,
          enterCircularBurnout_uberEvents_of _ _ _ _ _ _ (by split <;> rfl)⟩
      · left; simp only [h3, Bool.false_eq_true, ↓reduceIte]; split <;> rfl

/-- The end of a donut start that `started` (the phase is `CircularDrift` afterwards): the world
    contact normal it kept passed the game's check (`y < 0.75` is false) and is the one it was given,
    the tangent was inside the angle limits, the target radius is
    `BurnoutRadiusFromSpeed(nose speed) + baseRadius`, and the centre is `targetRadius` metres along
    the world tangent from the body centre. -/
theorem enterCircularBurnoutPlace_started (t : CarTuning) (c3 : CarState) (tangent bc ls : Vec3)
    (yaw : B32)
    (h : (enterCircularBurnoutPlace t c3 tangent bc ls yaw).gearedDrive.burnoutPhase = .circularDrift) :
    let c := enterCircularBurnoutPlace t c3 tangent bc ls yaw
    let signedAngle := SceneVehicleMath.angle ⟨f0, f0, f1⟩ tangent * signNonNegative yaw
    c3.gearedDrive.burnoutPhase = .circularDrift ∧
    c3.gearedDrive.burnoutContactNormal.y.lt (flit "0.75") = false ∧
    c.gearedDrive.burnoutContactNormal = c3.gearedDrive.burnoutContactNormal ∧
    signedAngle.gt t.gearedDrive.burnout.angleLimitPositive = false ∧
    signedAngle.lt (-t.gearedDrive.burnout.angleLimitNegative) = false ∧
    c.gearedDrive.burnoutTargetRadius =
      t.m6GetBurnoutRadiusFromSpeed ls.z + c3.gearedDrive.burnoutBaseRadius ∧
    c.gearedDrive.burnoutCenter =
      SceneVehicleMath.add (transformPoint c3.gearedDrive.frameIso bc)
        (SceneVehicleMath.scale (transformDirection c3.gearedDrive.frameIso tangent)
          c.gearedDrive.burnoutTargetRadius) := by
  unfold enterCircularBurnoutPlace at h ⊢
  by_cases hn : c3.gearedDrive.burnoutContactNormal.y.lt (flit "0.75") = true
  · simp [hn] at h
    split at h <;> simp at h
  · simp only [hn] at h ⊢
    by_cases ha : (Fp.gt (SceneVehicleMath.angle ⟨f0, f0, f1⟩ tangent * signNonNegative yaw)
        t.gearedDrive.burnout.angleLimitPositive ||
        Fp.lt (SceneVehicleMath.angle ⟨f0, f0, f1⟩ tangent * signNonNegative yaw)
          (-t.gearedDrive.burnout.angleLimitNegative)) = true
    · simp [ha] at h
    · simp only [ha] at h ⊢
      simp only [Bool.or_eq_true, not_or, Bool.not_eq_true] at ha hn
      simp_all

/-! ### The pull -/

/-- `ApplyCircularBurnoutForces` records exactly the radius correction it applies
    (`radiusCorrection`), and nothing when there is none. -/
theorem applyCircularBurnoutForces_uberEvents (cb : CarCallees) (t : CarTuning) (car : CarState)
    (bc cf ls as : Vec3) (yaw : B32) (g : Bool) (w : Int) :
    (applyCircularBurnoutForces cb t car bc cf ls as yaw g w).uberEvents =
      car.uberEvents ++ (match radiusCorrection t car bc ls yaw g w with
        | some k => #[UberObs.correction k] | none => #[]) :=
  rfl

/-- The pull happens only in an active donut whose checks pass (gas, brake and steering held in
    the donut's direction, no body contact, no lateral slow-down contact, ground, no water), whose
    contact normal has not drifted past `angleLimit` and whose radius needs correcting; and it is the
    game's formula: `exponent = (r − R)·a − v_r·b`, magnitude `t²/r · e^exponent`, force toward the
    centre. -/
theorem radiusCorrection_spec (t : CarTuning) (car : CarState) (bc ls : Vec3) (yaw : B32) (g : Bool)
    (w : Int) (k : CorrectionObs) (h : radiusCorrection t car bc ls yaw g w = some k) :
    let geo := pullGeometry car bc ls
    car.gearedDrive.burnoutPhase = .circularDrift ∧
    circularPullChecksPass car yaw g w = true ∧
    geo.normalDrift.gt t.gearedDrive.burnout.angleLimit = false ∧
    (geo.radius.gt car.gearedDrive.burnoutBaseRadius || geo.radius.lt t.gearedDrive.burnout.radiusMin) = true ∧
    k.center = car.gearedDrive.burnoutCenter ∧
    k.radius = geo.radius ∧ k.radialSpeed = geo.radialSpeed ∧ k.tangentSpeed = geo.tangentSpeed ∧
    k.targetRadius = car.gearedDrive.burnoutTargetRadius ∧
    k.exponent = (geo.radius - car.gearedDrive.burnoutTargetRadius) * t.gearedDrive.burnout.radiusCorrectionScale -
      geo.radialSpeed * t.gearedDrive.burnout.radiusCorrectionSpeedScale ∧
    k.magnitude = (Fp.toB32 (@Fp.mul fmt64 (d64 geo.tangentSpeed) (d64 geo.tangentSpeed)) / geo.radius) *
      ciExp k.exponent ∧
    k.force = SceneVehicleMath.scale geo.radialDir k.magnitude := by
  unfold radiusCorrection at h
  intro geo
  by_cases h1 : (car.gearedDrive.burnoutPhase != .circularDrift) = true
  · simp [h1] at h
  · simp only [h1] at h
    by_cases h2 : (!circularPullChecksPass car yaw g w) = true
    · simp [h2] at h
    · simp only [h2] at h
      by_cases h3 : geo.normalDrift.gt t.gearedDrive.burnout.angleLimit = true
      · simp [geo, h3] at h
      · by_cases h4 : (!(geo.radius.gt car.gearedDrive.burnoutBaseRadius ||
            geo.radius.lt t.gearedDrive.burnout.radiusMin)) = true
        · simp [geo, h3, h4] at h
        · simp only [geo, h3, h4] at h
          simp at h1 h2 h3 h4
          cases h
          simp_all [geo]
          rcases Bool.eq_false_or_eq_true (Fp.gt (pullGeometry car bc ls).radius car.gearedDrive.burnoutBaseRadius)
            with hb | hb <;> simp_all

/-- The checks of the pull, spelled out. -/
theorem circularPullChecksPass_iff (car : CarState) (yaw : B32) (g : Bool) (w : Int) :
    circularPullChecksPass car yaw g w = true ↔
      car.controls.lowSpeedGateA.lt lowSpeedGateThreshold = false ∧
      car.controls.lowSpeedGateB.lt lowSpeedGateThreshold = false ∧
      (fabsf yaw).lt scalarEpsilon = false ∧
      (car.gearedDrive.burnoutDirection == signNonNegative yaw) = true ∧
      car.contacts.lateralSlowDownContactActive = false ∧
      car.contacts.bodyContactPresent = false ∧
      g = true ∧ w = 0 ∧ car.controls.forcedLowSpeedFriction = false := by
  unfold circularPullChecksPass
  simp [and_assoc]

end Uber
end Forever
