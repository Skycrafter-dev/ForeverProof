/-
  Differential test for the wheel module: replays harness/vwheels_vectors.txt (generated from
  ForeverValidator's scene_vehicle_car_wheels.cpp by harness/build_vwheels.sh) through the Lean port
  Forever.Engine.Vehicle.Wheels.

  Word order (the encoders of harness/vwheels_vectors.cpp, read here in the same order):
  * car cases: seed, core (wheels, contacts, air control, accumulators, the item's solid, collision
    tree, location, dynamics, linear speed), controls (gate A/B, forced friction, the two gear flags,
    turbo phase), tuning (the fields the wheel code reads), then the case's own inputs. Outputs:
    core, the item's effect log, then the case's own outputs.
  * pure cases and surface-handler / wheel-only cases: their own inputs and outputs.

  The callees of other modules (the item's HmsItem writes, the tree / surface / bitmap / material
  lookups, the physical object setters, BuildWorldComToImpulsePoint and friends, SetWheelCount,
  SState::Reset) take the same formulas as the generator's stand-ins.
-/
import Tests.Harness
import Core.Engine.Vehicle.Wheels
open Forever Engine Harness

namespace VWheelsHarness
open VehicleWheels

def bn (b : Bool) : Nat := if b then 1 else 0
def u32 : R UInt32 := do pure (← nat).toUInt32
/-- An `Option` encoded as a flag word and, when set, the value. -/
def rOpt (r : R α) : R (Option α) := do
  if (← bool) then pure (some (← r)) else pure none
def oOpt (o : Option Nat) : List Nat := match o with
  | none => [0]
  | some v => [1, v]

/-! ### Stand-in world (the formulas of the generator) -/

/-- `gval(k) = ((k * 37 + 11) % 201) - 100`. -/
def gvalL (k : Nat) : Int := (((k * 37 + 11) % 201 : Nat) : Int) - 100
def gfL (k : Nat) : B32 := Fp.ofInt fmt32 (gvalL k) / flit "8.0"
def isoOfK (k : Nat) : Iso4 :=
  { rotation := Mat3.setIdentity, translation := ⟨gfL k, gfL (k + 1), gfL (k + 2)⟩ }
def thisToRootOfK (k : Nat) : Iso4 :=
  { rotation := Mat3.setIdentity, translation := ⟨gfL (k + 5), gfL (k + 6), gfL (k + 7)⟩ }
def surfacePresentL (seed id : Nat) : Bool := (id + seed) % 5 != 0
def geomFlagL (seed id : Nat) : Bool := (id + seed) % 5 != 2
def geomRadiusL (seed id : Nat) : B32 :=
  let v := gfL (id + seed + 3)
  v * v + flit "0.5"
def materialCountL (seed id : Nat) : UInt32 := UInt32.ofNat (1 + (id + seed) % 3)
def bitmapOkL (seed h : Nat) : Bool := (h + seed) % 5 != 0

/-- The callee record of the generator's stand-ins for the given seed. -/
def mkCallees (seed : Nat) : WheelCallees where
  hmsAddForce s f p := { s with calls := s.calls.push (.hmsAddForce f p) }
  hmsAddForceCentral s f := { s with calls := s.calls.push (.hmsAddForceCentral f) }
  hmsAddTorque s t := { s with calls := s.calls.push (.hmsAddTorque t) }
  hmsAddImpulse s i := { s with calls := s.calls.push (.hmsAddImpulse i) }
  hmsSetLinearSpeed s v := { s with calls := s.calls.push (.hmsSetLinearSpeed v) }
  hmsSetAngularSpeed s v := { s with calls := s.calls.push (.hmsSetAngularSpeed v) }
  treeSetLocation s t iso := { s with calls := s.calls.push (.treeSetLocation t iso) }
  treeUpdateBoundingBox s t := { s with calls := s.calls.push (.treeUpdateBoundingBox t) }
  surfaceSetMaterialAt s t idx m := { s with calls := s.calls.push (.surfaceSetMaterialAt t idx m) }
  buildWorldComToImpulsePoint wp wc := ⟨wp.x - wc.x, wp.y - wc.y, wp.z - wc.z⟩
  buildPointImpulseTorqueSeed c i :=
    ⟨c.y * i.z - c.z * i.y, c.z * i.x - i.z * c.x, i.y * c.x - c.y * i.x⟩
  scaleAndAddPointImpulseAngularDelta ang delta tuning :=
    let a := tuning.contactResponse.pointImpulseAngularScale
    let d1 : Vec3 := ⟨a * delta.x, a * delta.y, a * delta.z⟩
    let d2 : Vec3 := { d1 with y := tuning.contactResponse.pointImpulseAngularYScale * d1.y }
    (⟨ang.x + d2.x, ang.y + d2.y, ang.z + d2.z⟩, d2)
  setWheelCount car n :=
    { car with wheels := (Array.range n).map (fun i =>
        if h : i < car.wheels.size then car.wheels[i] else default) }
  wheelStateReset w :=
    { w with damperAbsorb := f0, wheelSpinAngle := f0, currentVisualSteerAngle := f0,
             contactPresent := false, slipping := false,
             worldSurfacePoint := Vec3.zero, localSurfacePoint := Vec3.zero,
             visualRotation := Mat3.setIdentity, rejectedNormalContact := false,
             rejectedNormalContactPoint := Vec3.zero }
  onWheelSurfaceUpdated car _ := car
  plugFromSurfaceId sid :=
    match sid with
    | none => none
    | some n => if (n.toNat + seed) % 4 == 0 then none else some ((n.toNat + seed) % 3)
  treeLocalIso t := isoOfK (t * 7 + seed)
  treeThisToRoot t := thisToRootOfK (t * 7 + seed)
  surfaceGeometryRollingRadius t :=
    if surfacePresentL seed t then some (geomFlagL seed t, geomRadiusL seed t) else none
  treeMaterialCount t := if surfacePresentL seed t then some (materialCountL seed t) else none
  materialAt idx :=
    let i := idx.toNat
    let h := (i + seed) % 7
    { fakeContactBitmap := if (i + seed) % 4 == 0 then none else some (UInt64.ofNat h),
      fakeContactPeriodX := flit "1.0" + Fp.abs (gfL (i + 11)),
      fakeContactPeriodZ := flit "1.0" + Fp.abs (gfL (i + 12)),
      fakeContactSpeedScale := gfL (i + 13),
      fakeContactDepthMax := gfL (i + 14) }
  fakeContactImage hu :=
    let h := hu.toNat
    if bitmapOkL seed h then
      some { width := 2 + (h + seed) % 5, height := 3 + (h + seed) % 4,
             pixel := fun x y => UInt8.ofNat ((x * 31 + y * 17 + h * 7 + seed) % 256) }
    else none
  setPhysicalComPos p c := { p with localCenterOfMass := c }
  setPhysicalInertiaMatrixBox p mass size :=
    { p with impulseInertia := ⟨⟨mass * size.x, f0, f0⟩, ⟨f0, mass * size.y, f0⟩, ⟨f0, f0, mass * size.z⟩⟩ }

/-! ### Decoders and encoders (same order as the generator) -/

def rRT : R RealTimeState := do
  let damperAbsorb ← f32
  let damperVelocity ← f32
  let maxReplacementY ← f32
  let visualRotation ← mat3
  let contactFrame ← mat3
  let latestContactPoint ← vec3
  let wheelAngularSpeed ← f32
  let contactPresent ← bool
  let contactMaterial ← nat
  let slipping ← bool
  let peerZAxisInCarLocal ← vec3
  let peerCorpusId ← nat
  let contactNormalSampleCount ← u32
  let accumulatedContactNormal ← vec3
  let wheelSpinAngle ← f32
  let currentVisualSteerAngle ← f32
  let targetVisualSteerAngle ← f32
  let rejectedNormalContact ← bool
  let rejectedNormalContactPoint ← vec3
  pure { damperAbsorb, damperVelocity, maxReplacementY, visualRotation, contactFrame,
         latestContactPoint, wheelAngularSpeed, contactPresent, contactMaterial, slipping,
         peerZAxisInCarLocal, peerCorpusId := HmsCorpusId.fromValue peerCorpusId.toUInt32,
         contactNormalSampleCount, accumulatedContactNormal, wheelSpinAngle,
         currentVisualSteerAngle, targetVisualSteerAngle, rejectedNormalContact,
         rejectedNormalContactPoint }

def oRT (r : RealTimeState) : List Nat :=
  oF r.damperAbsorb ++ oF r.damperVelocity ++ oF r.maxReplacementY ++ oM r.visualRotation ++
  oM r.contactFrame ++ oV r.latestContactPoint ++ oF r.wheelAngularSpeed ++
  [bn r.contactPresent, r.contactMaterial] ++ [bn r.slipping] ++ oV r.peerZAxisInCarLocal ++
  [r.peerCorpusId.value.toNat, r.contactNormalSampleCount.toNat] ++
  oV r.accumulatedContactNormal ++ oF r.wheelSpinAngle ++ oF r.currentVisualSteerAngle ++
  oF r.targetVisualSteerAngle ++ [bn r.rejectedNormalContact] ++ oV r.rejectedNormalContactPoint

def rWS : R WheelState := do
  let damperAbsorb ← f32
  let wheelSpinAngle ← f32
  let currentVisualSteerAngle ← f32
  let contactMaterial ← nat
  let contactPresent ← bool
  let slipping ← bool
  let worldSurfacePoint ← vec3
  let localSurfacePoint ← vec3
  let visualRotation ← mat3
  let rejectedNormalContact ← bool
  let rejectedNormalContactPoint ← vec3
  pure { damperAbsorb, wheelSpinAngle, currentVisualSteerAngle, contactMaterial, contactPresent,
         slipping, worldSurfacePoint, localSurfacePoint, visualRotation, rejectedNormalContact,
         rejectedNormalContactPoint }

def oWS (s : WheelState) : List Nat :=
  oF s.damperAbsorb ++ oF s.wheelSpinAngle ++ oF s.currentVisualSteerAngle ++
  [s.contactMaterial] ++ [bn s.contactPresent, bn s.slipping] ++ oV s.worldSurfacePoint ++
  oV s.localSurfacePoint ++ oM s.visualRotation ++ [bn s.rejectedNormalContact] ++
  oV s.rejectedNormalContactPoint

def rSH : R SurfaceHandler := do
  let tree ← rOpt nat
  let restIso ← iso4
  let currentIso ← iso4
  pure { tree, restIso, currentIso }

def oSH (h : SurfaceHandler) : List Nat :=
  oOpt h.tree ++ oI h.restIso ++ oI h.currentIso

def rWheel : R SimulationWheel := do
  let killsLateralSpeedOnContact ← bool
  let axleN ← nat
  let rollingRadius ← f32
  let surfaceHandler ← rSH
  let forceApplicationPoint ← vec3
  let realTimeState ← rRT
  let previousPhysicsState ← rWS
  let currentPhysicsState ← rWS
  let previousAsyncState ← rWS
  let asyncState ← rWS
  pure { killsLateralSpeedOnContact, axle := if axleN == 1 then .front else .rear,
         rollingRadius, surfaceHandler, forceApplicationPoint, realTimeState,
         previousPhysicsState, currentPhysicsState, previousAsyncState, asyncState }

def oWheel (w : SimulationWheel) : List Nat :=
  [bn w.killsLateralSpeedOnContact, if w.axle == .front then 1 else 0] ++ oF w.rollingRadius ++
  oSH w.surfaceHandler ++ oV w.forceApplicationPoint ++ oRT w.realTimeState ++
  oWS w.previousPhysicsState ++ oWS w.currentPhysicsState ++ oWS w.previousAsyncState ++
  oWS w.asyncState

def impactOf : Nat → ImpactState
  | 1 => .low
  | 2 => .high
  | _ => .none

def impactCode : ImpactState → Nat
  | .none => 0
  | .low => 1
  | .high => 2

def rContacts : R ContactsState := do
  let bodyImpactState ← nat
  let lastBodyContactMaterial ← nat
  let lastWheelContactMaterial ← nat
  let bodyContactPresent ← bool
  let lateralSlowDownContactActive ← bool
  let lateralSlowDownLastTick ← u32
  let specialContactImpulseCooldownUntil ← u32
  let frontWheelImpactState ← nat
  let rearWheelImpactState ← nat
  let peakRearWheelImpactState ← nat
  let peakFrontWheelImpactState ← nat
  let peakBodyImpactState ← nat
  let peakWheelImpactMaterial ← nat
  let peakBodyImpactMaterial ← nat
  let frontWheelImpactBucket ← f32
  let rearWheelImpactBucket ← f32
  let bodyImpactBucket ← f32
  let wheelContactCount ← u32
  let bodyContactCount ← u32
  let bodyContactPointSum ← vec3
  let bodyContactNormalSum ← vec3
  pure { bodyImpactState := impactOf bodyImpactState, lastBodyContactMaterial,
         lastWheelContactMaterial, bodyContactPresent, lateralSlowDownContactActive,
         lateralSlowDownLastTick, specialContactImpulseCooldownUntil,
         frontWheelImpactState := impactOf frontWheelImpactState,
         rearWheelImpactState := impactOf rearWheelImpactState,
         peakRearWheelImpactState := impactOf peakRearWheelImpactState,
         peakFrontWheelImpactState := impactOf peakFrontWheelImpactState,
         peakBodyImpactState := impactOf peakBodyImpactState, peakWheelImpactMaterial,
         peakBodyImpactMaterial, frontWheelImpactBucket, rearWheelImpactBucket,
         bodyImpactBucket, wheelContactCount, bodyContactCount, bodyContactPointSum,
         bodyContactNormalSum }

def oContacts (c : ContactsState) : List Nat :=
  [impactCode c.bodyImpactState, c.lastBodyContactMaterial, c.lastWheelContactMaterial,
   bn c.bodyContactPresent, bn c.lateralSlowDownContactActive, c.lateralSlowDownLastTick.toNat,
   c.specialContactImpulseCooldownUntil.toNat, impactCode c.frontWheelImpactState,
   impactCode c.rearWheelImpactState, impactCode c.peakRearWheelImpactState,
   impactCode c.peakFrontWheelImpactState, impactCode c.peakBodyImpactState,
   c.peakWheelImpactMaterial, c.peakBodyImpactMaterial] ++
  oF c.frontWheelImpactBucket ++ oF c.rearWheelImpactBucket ++ oF c.bodyImpactBucket ++
  [c.wheelContactCount.toNat, c.bodyContactCount.toNat] ++
  oV c.bodyContactPointSum ++ oV c.bodyContactNormalSum

def rPhys : R PhysicalParams := do
  let mass ← f32
  let impulseInertia ← mat3
  let linearFluidFriction ← f32
  let physicalResponseCoefA ← f32
  let physicalResponseCoefB ← f32
  let vehicleContactFeedbackScale ← f32
  let localCenterOfMass ← vec3
  pure { mass, impulseInertia, linearFluidFriction, physicalResponseCoefA, physicalResponseCoefB,
         vehicleContactFeedbackScale, localCenterOfMass }

def oPhys (p : PhysicalParams) : List Nat :=
  oF p.mass ++ oM p.impulseInertia ++ oF p.linearFluidFriction ++ oF p.physicalResponseCoefA ++
  oF p.physicalResponseCoefB ++ oF p.vehicleContactFeedbackScale ++ oV p.localCenterOfMass

def zeroStateDyna (rot : Mat3) (pos lin ang : Vec3) (inv : Mat3) : HmsStateDyna :=
  { rotationQuat := ⟨f0, f0, f0, f0⟩, rotation := rot, position := pos, linearSpeed := lin,
    linearCorrectionSpeed := Vec3.zero, angularSpeed := ang, force := Vec3.zero,
    torque := Vec3.zero, inverseInertiaWorld := inv, tweakedLinearSpeedValid := false,
    tweakedLinearSpeed := Vec3.zero }

/-- The dynamics of corpus 0 as the wheel code reads it (`CurrentState()` and `Parameters()`). -/
def rDynaOpt : R (Option HmsDyna) := do
  if (← bool) then
    let rot ← mat3
    let pos ← vec3
    let lin ← vec3
    let ang ← vec3
    let inv ← mat3
    let mass ← f32
    let com ← vec3
    let st := zeroStateDyna rot pos lin ang inv
    pure (some { maxAngularSpeed := none,
                 dynaParams := { mass, bodyInertiaLike := Mat3.zero, linearDampingScale := f0,
                                 angularDampingScale := f0, maxStepDistance := f0,
                                 forceScale := f0, localCenterOfMass := com },
                 tempState := st, writeState := st, currentState := st,
                 pendingCollisionReplacements := #[], isDynamicActive := false,
                 dynamicType := .linearOnly })
  else pure none

def oDynaOpt (d : Option HmsDyna) : List Nat :=
  match d with
  | none => [0]
  | some d => [1] ++ oM d.currentState.rotation ++ oV d.currentState.position ++
      oV d.currentState.linearSpeed ++ oV d.currentState.angularSpeed ++
      oM d.currentState.inverseInertiaWorld ++ oF d.dynaParams.mass ++
      oV d.dynaParams.localCenterOfMass

def oCall : ExtCall → List Nat
  | .hmsAddForce f p => [0] ++ oV f ++ oV p
  | .hmsAddForceCentral f => [1] ++ oV f
  | .hmsAddTorque t => [2] ++ oV t
  | .hmsAddImpulse i => [3] ++ oV i
  | .hmsSetLinearSpeed v => [4] ++ oV v
  | .hmsSetAngularSpeed v => [5] ++ oV v
  | .treeSetLocation t i => [6, t] ++ oI i
  | .treeUpdateBoundingBox t => [7, t]
  | .surfaceSetMaterialAt t idx m => [8, t, idx, m]

def oCalls (calls : Array ExtCall) : List Nat :=
  [calls.size] ++ calls.toList.flatMap oCall

/-- The car part of the output (the encoder `encCore` of the generator). -/
def oCore (s : Sim) : List Nat :=
  let c := s.car
  [c.wheels.size] ++ c.wheels.toList.flatMap oWheel ++ oContacts c.contacts ++
  [bn c.airControl.refreshMemory, c.airControl.memoryTick.toNat] ++ oV c.airControl.memoryAngular ++
  oV c.forceAccumulators.force ++ oV c.forceAccumulators.impulse ++
  oPhys s.item.solid ++ oOpt s.item.collisionTree ++ oI s.item.location ++
  oDynaOpt s.item.dyna ++ oV s.item.linearSpeed

/-- The output of a car case: the car part, then the item's effect log. -/
def oSim (s : Sim) : List Nat := oCore s ++ oCalls s.calls

/-- The car part of the input (wheels, contacts, air control, accumulators, item). -/
def rCore : R Sim := do
  let n ← nat
  let mut wheels : Array SimulationWheel := #[]
  for _ in [0:n] do
    wheels := wheels.push (← rWheel)
  let contacts ← rContacts
  let refresh ← bool
  let tick ← u32
  let memoryAngular ← vec3
  let force ← vec3
  let impulse ← vec3
  let solid ← rPhys
  let collisionTree ← rOpt nat
  let location ← iso4
  let dyna ← rDynaOpt
  let linearSpeed ← vec3
  pure { car := { wheels, contacts, airControl := { refreshMemory := refresh, memoryTick := tick,
                                                    memoryAngular },
                  forceAccumulators := { force, impulse } },
         item := { solid, collisionTree, location, dyna, linearSpeed }, calls := #[] }

structure Controls3 where
  lowA : B32
  lowB : B32
  forced : Bool
  overrideActive : Bool
  inhibited : Bool
  type2Phase : B32

def rControls : R Controls3 := do
  pure { lowA := ← f32, lowB := ← f32, forced := ← bool, overrideActive := ← bool,
         inhibited := ← bool, type2Phase := ← f32 }

/-- The tuning fields of `encTuning`; the others keep their defaults. -/
def rTuning : R CarTuning := do
  let wfm ← nat
  let hm ← nat
  let wheelSpringCoef ← f32
  let wheelDamperCoef ← f32
  let damperModulationMaxAbsorb ← f32
  let wheelRestDamperAbsorb ← f32
  let wheelStaticSpringScale ← f32
  let wheelAbsorbFollowCoef ← f32
  let bodyContactTangentLimitOther ← f32
  let bodyContactTangentLimitMetal ← f32
  let bodyContactImpulseMetal ← f32
  let bodyContactImpulseOther ← f32
  let wheelContactImpulseMetal ← f32
  let wheelContactImpulseOther ← f32
  let pointImpulseAngularScale ← f32
  let pointImpulseAngularYScale ← f32
  let pointImpulseAngularSpeedMax ← f32
  let pointImpulseLinearSpeedGrowthLimitSq ← f32
  let singleMaterial ← nat
  let solidPhysicalMass ← f32
  let solidInertiaMass ← f32
  let solidInertiaBoxSize ← vec3
  let solidCenterZHalfExtentScale ← f32
  let solidCenterYOffset ← f32
  let solidPhysicalResponseCoefB ← f32
  let groundedSolidFeedback1 ← f32
  let slowDownScale ← f32
  let engineSpeedNorm ← f32
  let engineInputMaximum ← f32
  let wheelAngularSpeedOverride ← f32
  pure { engineSpeedNorm,
         wheelForceMode := if wfm == 0 then .directSpring else if wfm == 1 then .followAbsorb
                           else .followAbsorbWithImpulse,
         handlingModel := if hm == 4 then .gearedDrive else .standard,
         suspension := { wheelSpringCoef, wheelDamperCoef, damperModulationMaxAbsorb,
                         wheelRestDamperAbsorb, wheelStaticSpringScale, wheelAbsorbFollowCoef },
         contactResponse := { bodyContactTangentLimitOther, bodyContactTangentLimitMetal,
                              bodyContactImpulseMetal, bodyContactImpulseOther,
                              wheelContactImpulseMetal, wheelContactImpulseOther,
                              pointImpulseAngularScale, pointImpulseAngularYScale,
                              pointImpulseAngularSpeedMax, pointImpulseLinearSpeedGrowthLimitSq,
                              singleMaterial := singleMaterial.toUInt8 },
         bodyAirResponse := { solidPhysicalMass, solidInertiaMass, solidInertiaBoxSize,
                              solidCenterZHalfExtentScale, solidCenterYOffset,
                              solidPhysicalResponseCoefB, groundedSolidFeedback1 },
         steering := { slowDownScale },
         gearedDrive := { input := { engineInputMaximum },
                          burnout := { wheelAngularSpeedOverride } } }

/-- The car input of a car case: seed, core, controls (applied to the car), tuning. -/
def rCarIn : R (Nat × Sim × CarTuning) := do
  let seed ← nat
  let core ← rCore
  let c ← rControls
  let tuning ← rTuning
  let car := { core.car with
    vehicle := { core.car.vehicle with materialRemap :=
                   (Array.range 31).map (fun i => UInt32.ofNat ((i * 7 + seed) % 5)) },
    controls := { lowSpeedGateA := c.lowA, lowSpeedGateB := c.lowB,
                  forcedLowSpeedFriction := c.forced },
    gearedDrive := { core.car.gearedDrive with wheelSpeedOverrideActive := c.overrideActive,
                                               wheelDriveSpeedInhibited := c.inhibited },
    turbo := { core.car.turbo with type2Phase := c.type2Phase } }
  pure (seed, { core with car := car }, tuning)

def rContactIn : R ContactIn := do
  let tree ← rOpt nat
  let peerMaterial ← nat
  let localImpulseNormal ← vec3
  let localContactPoint ← vec3
  let localRelativeSpeed ← vec3
  let replacement ← vec3
  let accepted ← bool
  let peer : Option (Iso4 × Nat) ← rOpt (do
    let i ← iso4
    let n ← nat
    pure (i, n))
  let phys : PhysContact :=
    { contactTree := tree, peerMaterial, localImpulseNormal, localContactPoint, localRelativeSpeed,
      replacement, accepted, peer := peer.map (fun _ => 0) }
  let peerLocation : Iso4 := match peer with
    | some (i, _) => i
    | none => zeroIso4
  let peerNum : Nat := match peer with
    | some (_, n) => n
    | none => 0
  pure { phys, peerLocation, peerId := HmsCorpusId.fromValue peerNum.toUInt32 }

def oContactOut (c : PhysContact) : List Nat := [bn c.accepted] ++ oV c.replacement

/-! ### The case table -/

abbrev Case := R (List Nat)

def table : String → Option Case
  | "GetRouletteValue01" => some do
      let tick ← nat
      let period ← nat
      pure (oF (getRouletteValue01 tick.toUInt64 period.toUInt64))
  | "GetRouletteBoostFactorFromValue01" => some do
      let v ← f32
      pure (oF (getRouletteBoostFactorFromValue01 v))
  | "GetRouletteCurrentBoostFactor" => some do
      let v ← f32
      pure (oF (getRouletteBoostFactorFromValue01 v))
  | "ComputeImpulse" => some do
      let mass ← f32
      let inertia ← mat3
      let rest ← f32
      let speed ← vec3
      let normal ← vec3
      let lever ← vec3
      pure (oV (computeImpulse mass inertia rest speed normal lever))
  | "BuildLinearSpeedAfterPointImpulse" => some do
      let lin ← vec3
      let w ← vec3
      let inv ← f32
      pure (oV (buildLinearSpeedAfterPointImpulse lin w inv))
  | "RejectPointImpulseLinearSpeedGrowth" => some do
      let lin ← vec3
      let cand ← vec3
      let t ← rTuning
      pure (oB (rejectPointImpulseLinearSpeedGrowth lin cand
        t.contactResponse.pointImpulseLinearSpeedGrowthLimitSq))
  | "ClampAngularSpeedAfterPointImpulse" => some do
      let a ← vec3
      let t ← rTuning
      pure (oV (clampAngularSpeedAfterPointImpulse a t.contactResponse.pointImpulseAngularSpeedMax))
  | "OtherVehicleForces" => some do
      let (_, s, _) ← rCarIn
      pure (oSim (otherNoop s))
  | "OtherUpdateAsync" => some do
      let (_, s, _) ← rCarIn
      pure (oSim (otherNoop s))
  | "OtherVehiclePhysics" => some do
      let (_, s, _) ← rCarIn
      pure (oSim (otherNoop s))
  | "ComputeAndApplyContactImpulse" => some do
      let (seed, s, t) ← rCarIn
      let rest ← f32
      let speed ← vec3
      let normal ← vec3
      let point ← vec3
      pure (oSim (computeAndApplyContactImpulse (mkCallees seed) s t rest speed normal point))
  | "AddVehicleForce" => some do
      let (seed, s, t) ← rCarIn
      let force ← vec3
      let point ← vec3
      pure (oSim (addVehicleForce (mkCallees seed) s force point))
  | "AddVehicleCentralForce" => some do
      let (seed, s, _) ← rCarIn
      let force ← vec3
      pure (oSim (addVehicleCentralForce (mkCallees seed) s force))
  | "AddVehicleTorque" => some do
      let (seed, s, _) ← rCarIn
      let torque ← vec3
      pure (oSim (addVehicleTorque (mkCallees seed) s torque))
  | "SetVehicleLinearSpeed" => some do
      let (seed, s, _) ← rCarIn
      let v ← vec3
      pure (oSim (setVehicleLinearSpeed (mkCallees seed) s v))
  | "SetVehicleAngularSpeed" => some do
      let (seed, s, _) ← rCarIn
      let v ← vec3
      pure (oSim (setVehicleAngularSpeed (mkCallees seed) s v))
  | "AccumulateCentralImpulse" => some do
      let (_, s, _) ← rCarIn
      let v ← vec3
      pure (oSim (accumulateCentralImpulse s v))
  | "AccumulatePointImpulse" => some do
      let (_, s, _) ← rCarIn
      let v ← vec3
      pure (oSim (accumulatePointImpulse s v))
  | "AddVehicleImpulse1" => some do
      let (seed, s, _) ← rCarIn
      let v ← vec3
      pure (oSim (addVehicleImpulseCentral (mkCallees seed) s v))
  | "AddVehicleImpulse2" => some do
      let (seed, s, t) ← rCarIn
      let v ← vec3
      let p ← vec3
      pure (oSim (addVehicleImpulseAt (mkCallees seed) s v p t))
  | "GetWheelFromSurfaceTree" => some do
      let (_, s, _) ← rCarIn
      let t ← rOpt nat
      pure (oSim s ++ [getWheelFromSurfaceTree s.car t])
  | "IsGroundContact" => some do
      let (_, s, _) ← rCarIn
      pure (oSim s ++ [bn (isGroundContact s.car)])
  | "GetMaxSpeed" => some do
      let (_, s, t) ← rCarIn
      pure (oSim s ++ oF (getMaxSpeed t))
  | "WheelGetCount" => some do
      let (_, s, _) ← rCarIn
      pure (oSim s ++ [wheelGetCount s.car])
  | "WheelIsSliding" => some do
      let (_, s, _) ← rCarIn
      let i ← nat
      pure (oSim s ++ [bn (wheelIsSliding s.car i)])
  | "WheelGetContactMaterial" => some do
      let (_, s, _) ← rCarIn
      let i ← nat
      pure (oSim s ++ [(wheelGetContactMaterial s.car i).toNat])
  | "WheelGetAsyncGroundContactPos" => some do
      let (_, s, _) ← rCarIn
      let i ← nat
      pure (oSim s ++ oV (wheelGetAsyncGroundContactPos s.car i))
  | "IsAllWheelGroundContactId" => some do
      let (_, s, _) ← rCarIn
      let m ← nat
      pure (oSim s ++ [bn (isAllWheelGroundContactId s.car m)])
  | "IsGroundContactId" => some do
      let (_, s, _) ← rCarIn
      let m ← nat
      let out : List Nat := match isGroundContactId s.car m with
        | none => [0]
        | some (ax, id) => [1] ++ oV ax ++ [id.toNat]
      pure (oSim s ++ out)
  | "WheelAddForceToVehicle" => some do
      let (seed, s, t) ← rCarIn
      let i ← nat
      pure (oSim (wheelAddForceToVehicle (mkCallees seed) s i t))
  | "WheelAbsorbContact" => some do
      let (seed, s, t) ← rCarIn
      let i ← nat
      let cin ← rContactIn
      let (s', cin') := wheelAbsorbContact (mkCallees seed) s i cin t
      pure (oSim s' ++ oContactOut cin'.phys)
  | "AbsorbContact" => some do
      let (seed, s, t) ← rCarIn
      let cin ← rContactIn
      let (s', cin') := absorbContact (mkCallees seed) s cin t
      pure (oSim s' ++ oContactOut cin'.phys)
  | "CreateFakeContacts" => some do
      let (seed, s, t) ← rCarIn
      pure (oSim (createFakeContacts (mkCallees seed) s t))
  | "RefreshCollisionTree" => some do
      let (seed, s, _) ← rCarIn
      pure (oSim (refreshCollisionTree (mkCallees seed) s))
  | "SSurfaceHandlerInit" => some do
      let seed ← nat
      let sid ← rOpt u32
      pure (oSH (surfaceHandlerInit (mkCallees seed) sid))
  | "SSurfaceHandlerUpdateSurface" => some do
      let (seed, s, _) ← rCarIn
      let h ← rSH
      pure (oSim (surfaceHandlerUpdateSurface (mkCallees seed) s h))
  | "SSurfaceHandlerReset" => some do
      let _ ← nat
      let h ← rSH
      pure (oSH (surfaceHandlerReset h))
  | "SSurfaceHandlerCtor" => some do
      pure (oSH surfaceHandlerDefault)
  | "CopyRestSurfaceIso" => some do
      let w ← rWheel
      pure (oWheel (copyRestSurfaceIso w))
  | "OffsetCurrentSurfaceY" => some do
      let w ← rWheel
      let y ← f32
      pure (oWheel (offsetCurrentSurfaceY w y))
  | "WheelUpdateSpeedFromVehicleSpeed" => some do
      let (_, s, t) ← rCarIn
      let i ← nat
      let speed ← f32
      let dt ← f32
      pure (oSim (wheelUpdateSpeedFromVehicleSpeed s i speed dt t))
  | "SRealTimeStateIntegrate" => some do
      let rt ← rRT
      let dt ← f32
      pure (oRT (realTimeStateIntegrate rt dt))
  | "WheelReset" => some do
      let (seed, s, t) ← rCarIn
      let i ← nat
      pure (oSim (wheelReset (mkCallees seed) s i t))
  | "WheelIntegrate" => some do
      let (seed, s, t) ← rCarIn
      let i ← nat
      let dt ← f32
      pure (oSim (wheelIntegrate (mkCallees seed) s i dt t))
  | "ApplySingleMaterialRefFromTuning" => some do
      let (seed, s, t) ← rCarIn
      let i ← nat
      pure (oSim (applySingleMaterialRefFromTuning (mkCallees seed) s i t))
  | "UpdateParamsFromTuning" => some do
      let (seed, s, t) ← rCarIn
      pure (oSim (updateParamsFromTuning (mkCallees seed) s t))
  | "GetSurfaceTreeRollingRadius" => some do
      let seed ← nat
      let t ← rOpt nat
      let w : SimulationWheel := { surfaceHandler := { tree := t } }
      let (ok, radius) := getSurfaceTreeRollingRadius (mkCallees seed) w
      pure ([bn ok] ++ oF radius)
  | "VehicleInitFromSolid" => some do
      let (seed, s, _) ← rCarIn
      let hasDef ← bool
      let defs ← if hasDef then do
          let n ← nat
          let mut arr : Array SourceWheel := #[]
          for _ in [0:n] do
            let kills ← bool
            let axleN ← nat
            let sid ← rOpt u32
            arr := arr.push { killsLateralSpeedOnContact := kills,
                              axle := if axleN == 1 then .front else .rear, surfaceId := sid }
          pure (some arr)
        else pure none
      pure (oSim (vehicleInitFromSolid (mkCallees seed) s defs))
  | _ => none

end VWheelsHarness

open VWheelsHarness in
def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/vwheels_vectors.txt") table
