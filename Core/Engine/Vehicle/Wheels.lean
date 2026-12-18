/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_wheels.cpp`: wheel suspension,
  contact absorption, point-impulse application, the turbo roulette helpers, the fake contacts,
  surface-handler updates and the wheel integration step.

  Every C++ function defined in the source file becomes a function from the car state (and the
  explicit tuning / item / callee inputs) to the new state. Operation order is the C++ order,
  token for token; `x -= e` is `x - e`, `x += e` is `x + e`, `a > b` is `b < a` (`Fp.gt`).

  External inputs:
  * The physics item (`HmsItem()`): the solid parameters, corpus 0's location and dynamics, the
    collision tree and the linear speed. Reads are fields of `ItemView`; writes that the C++
    makes into the item (`AddForce`, `AddImpulse`, `SetLinearSpeed`, ...) are callbacks in
    `WheelCallees` that return the new `Sim` (the production wiring records or applies them).
    The dynamics state the car writes (`CHmsDyna::CurrentState`) is held in `ItemView.dyna`.
  * The active tuning (`Tunings()->ActiveTuning()`) is the `tuning` argument.
  * Functions of other modules (`BuildWorldComToImpulsePoint`, `BuildPointImpulseTorqueSeed`,
    `ScaleAndAddPointImpulseAngularDelta`, `SetWheelCount`, `SSurfaceId`/tree lookups,
    `CPlugTree`/`CPlugSurface` accessors, the fake-contact bitmaps, the solid's physical object
    setters, `SState::Reset`, `OnWheelSurfaceUpdated`) are callbacks in `WheelCallees`.
  * Surface trees are `Option Nat` ids; `CHmsCorpus` peers are `ContactIn.peerLocation` /
    `peerId` (valid when `phys.peer` is some).
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Tuning
import Core.Engine.Collision.Contacts

namespace Forever
namespace Engine
namespace VehicleWheels

/-! ### Constants (`scene_vehicle_car_internal.h`, `scene_vehicle_math.h`, `surface_material.h`) -/

def turboRouletteZeroPhaseEnd : B32 := flit "4.0" / flit "7.0"
def turboRouletteHalfPhaseEnd : B32 := flit "6.0" / flit "7.0"
def turboRouletteBoostBase : B64 := dlit "1.0"
def scalarEpsilon : B32 := flit "1.0e-5"
def vectorEpsilonSquared : B32 := flit "1.0e-10"
def wheelAngularAccelNegative : B32 := -(flit "100.0")
def wheelAngularAccelPositive : B32 := flit "100.0"
def wheelLowSpeedGateASpeedScale : B64 := dlit "200.0"
/-- `static_cast<double>(0.995f)`. -/
def wheelNoContactDamping : B64 := Fp.toB64 (flit "0.995")
/-- `SceneVehicleMath::SpeedKilometersPerHourScale`. -/
def speedKilometersPerHourScale : B32 := flit "3.6"
/-- `CIsinQuarterPi()`: the binary32 encoding of sin(pi/4). -/
def sinQuarterPi : B32 := ⟨0x3f3504f3⟩
/-- `UINT32_MAX` as returned by the `unsigned long` wheel lookup. -/
def wheelNotFound : Nat := 4294967295

def surfaceMaterialMetal : SurfaceMaterialId := 4
def surfaceMaterialWater : SurfaceMaterialId := 13
def surfaceMaterialGolfBall : SurfaceMaterialId := 23

/-- `Binary32::FromUnsignedInteger(n)`. -/
def fromU (n : Nat) : B32 := Fp.ofInt fmt32 (n : Int)

/-- `GmFunc::Mod(value, minValue, maxValue)` (float overload, gm_func.cpp). -/
def gmFuncModF (value minValue maxValue : B32) : B32 :=
  if minValue.lt value && value.lt maxValue then value
  else
    let period := maxValue - minValue
    let wrapped0 := ciFmod (value - minValue) period
    let wrapped := if wrapped0.lt f0 then wrapped0 + period else wrapped0
    wrapped + minValue

/-! ### Environment records -/

/-- An effect on the physics item or on a surface tree, as recorded by the environment. -/
inductive ExtCall
  | hmsAddForce (force point : Vec3)
  | hmsAddForceCentral (force : Vec3)
  | hmsAddTorque (torque : Vec3)
  | hmsAddImpulse (impulse : Vec3)
  | hmsSetLinearSpeed (speed : Vec3)
  | hmsSetAngularSpeed (speed : Vec3)
  | treeSetLocation (tree : Nat) (location : Iso4)
  | treeUpdateBoundingBox (tree : Nat)
  | surfaceSetMaterialAt (tree : Nat) (index : Nat) (material : SurfaceMaterialId)
  deriving DecidableEq, Repr, Inhabited

/-- The physics item as the wheel code reads it. `solid` is `Solid()->Physical().Parameters()`,
    `location` is `CorpusAt(0)->GetLocation()`, `dyna` is `CorpusAt(0)->Dynamics()` (none =
    nullptr), `linearSpeed` is what `GetLinearSpeed` reports. -/
structure ItemView where
  solid : PhysicalParams
  collisionTree : Option Nat := none
  location : Iso4 := zeroIso4
  dyna : Option HmsDyna := none
  linearSpeed : Vec3 := Vec3.zero
  deriving Inhabited

/-- The state the wheel functions act on: the car, the physics item, and the effect log. -/
structure Sim where
  car : CarState
  item : ItemView
  calls : Array ExtCall := #[]
  deriving Inhabited

/-- A `CHmsPhysicalContact` plus its peer corpus (`peer->GetLocation()`, `peer->Id()`), which
    are read only when `phys.peer` is some. -/
structure ContactIn where
  phys : PhysContact := {}
  peerLocation : Iso4 := zeroIso4
  peerId : HmsCorpusId := {}
  deriving Inhabited

/-- A wheel entry of the vehicle definition (`CSceneVehicleStruct::SSimulationWheel`). -/
structure SourceWheel where
  killsLateralSpeedOnContact : Bool := false
  axle : VehicleWheelAxle := .rear
  surfaceId : Option UInt32 := none
  deriving Inhabited

/-- A fake-contact texture: its size and the pixel at (x, y). -/
structure FakeContactImage where
  width : Nat
  height : Nat
  pixel : Nat → Nat → UInt8

/-- Callees outside this module, passed in by the caller. Item and tree writes return the new
    `Sim`; reads return values. -/
structure WheelCallees where
  /-- `CHmsItem::AddForce(force, point)`. -/
  hmsAddForce : Sim → Vec3 → Vec3 → Sim
  /-- `CHmsItem::AddForce(force)`. -/
  hmsAddForceCentral : Sim → Vec3 → Sim
  /-- `CHmsItem::AddTorque(torque)`. -/
  hmsAddTorque : Sim → Vec3 → Sim
  /-- `CHmsItem::AddImpulse(impulse)`. -/
  hmsAddImpulse : Sim → Vec3 → Sim
  /-- `CHmsItem::SetLinearSpeed(speed)`. -/
  hmsSetLinearSpeed : Sim → Vec3 → Sim
  /-- `CHmsItem::SetAngularSpeed(speed)`. -/
  hmsSetAngularSpeed : Sim → Vec3 → Sim
  /-- `CPlugTree::SetLocation(iso)` on tree `t`. -/
  treeSetLocation : Sim → Nat → Iso4 → Sim
  /-- `CPlugTree::UpdateBoundingBox(0)` on tree `t`. -/
  treeUpdateBoundingBox : Sim → Nat → Sim
  /-- `CPlugSurface::SetMaterialAt(index, PlugSurfaceMaterials().Default(material))`. -/
  surfaceSetMaterialAt : Sim → Nat → Nat → SurfaceMaterialId → Sim
  /-- `CSceneVehicleCar::BuildWorldComToImpulsePoint(out, worldPoint, worldCom)`, returns `out`. -/
  buildWorldComToImpulsePoint : Vec3 → Vec3 → Vec3
  /-- `CSceneVehicleCar::BuildPointImpulseTorqueSeed(out, worldComToPoint, worldImpulse)`. -/
  buildPointImpulseTorqueSeed : Vec3 → Vec3 → Vec3
  /-- `ScaleAndAddPointImpulseAngularDelta(state, delta, tuning)`: `(state.angularSpeed, delta)`. -/
  scaleAndAddPointImpulseAngularDelta : Vec3 → Vec3 → CarTuning → Vec3 × Vec3
  /-- `CSceneVehicleCar::SetWheelCount(n)`. -/
  setWheelCount : CarState → Nat → CarState
  /-- `SState::Reset()` applied to a wheel state. -/
  wheelStateReset : WheelState → WheelState
  /-- `OnWheelSurfaceUpdated(*this, wheel)` of the observer, for wheel `i`. -/
  onWheelSurfaceUpdated : CarState → Nat → CarState
  /-- `CSceneVehicle` surface lookup: `solid.GetPlugFromId(surfaceId)`. -/
  plugFromSurfaceId : Option UInt32 → Option Nat
  /-- `tree->LocalIso()`. -/
  treeLocalIso : Nat → Iso4
  /-- `tree->GetThisToRootTransfo(out, 1, nullptr)`. -/
  treeThisToRoot : Nat → Iso4
  /-- `tree->Surface()->Geometry()->GetRollingRadius(out)`: none when the surface or its
      geometry is null, else `(returned flag, radius)`. -/
  surfaceGeometryRollingRadius : Nat → Option (Bool × B32)
  /-- `tree->Surface()->MaterialCount()`: none when the surface is null. -/
  treeMaterialCount : Nat → Option UInt32
  /-- `MaterialContainer()->MaterialAt(index)`. -/
  materialAt : UInt32 → SceneVehicleMaterial
  /-- The fake-contact bitmap for `bitmap`: none when it cannot be sampled (the C++ returns). -/
  fakeContactImage : UInt64 → Option FakeContactImage
  /-- `CPlugPhysicalObject::SetComPos(com)` on the physical parameters. -/
  setPhysicalComPos : PhysicalParams → Vec3 → PhysicalParams
  /-- `CPlugPhysicalObject::SetInertiaMatrixBox(mass, boxSize)` on the physical parameters. -/
  setPhysicalInertiaMatrixBox : PhysicalParams → B32 → Vec3 → PhysicalParams

/-! ### Small helpers -/

def wheelAt (s : Sim) (i : Nat) : SimulationWheel := s.car.wheels[i]!

def putWheel (s : Sim) (i : Nat) (w : SimulationWheel) : Sim :=
  { s with car := s.car.setWheel i w }

def withAcc (s : Sim) (f : ForceAccumulators → ForceAccumulators) : Sim :=
  { s with car := { s.car with forceAccumulators := f s.car.forceAccumulators } }

def withContacts (s : Sim) (f : ContactsState → ContactsState) : Sim :=
  { s with car := { s.car with contacts := f s.car.contacts } }

def withRt (w : SimulationWheel) (f : RealTimeState → RealTimeState) : SimulationWheel :=
  { w with realTimeState := f w.realTimeState }

/-- `CSceneVehicle::SSurfaceHandler::Reset()`: `currentIso = restIso`. -/
def surfaceHandlerReset (h : SurfaceHandler) : SurfaceHandler := { h with currentIso := h.restIso }

/-- `CSceneVehicle::SSurfaceHandler::OffsetCurrentY(offset)`. -/
def surfaceHandlerOffsetCurrentY (h : SurfaceHandler) (offset : B32) : SurfaceHandler :=
  let t := h.currentIso.translation
  { h with currentIso := { h.currentIso with translation := { t with y := t.y + offset } } }

/-- `CSceneVehicle::SSurfaceHandler::UpdateSurface()`: `tree->SetLocation(currentIso)`. -/
def surfaceHandlerUpdateSurface (cb : WheelCallees) (s : Sim) (h : SurfaceHandler) : Sim :=
  match h.tree with
  | some t => cb.treeSetLocation s t h.currentIso
  | none => s

/-! ### Dynamics (`SDynaMath::ComputeImpulse`) -/

/-- `SDynaMath::ComputeImpulse(mass, inertia, restitution, speed, normal, lever, out)`. The C++
    zeroes `out` when the effective mass is tiny and then overwrites every component, so the
    result is the scaled normal in both cases. -/
def computeImpulse (mass : B32) (inertia : Mat3) (restitution : B32) (speed normal lever : Vec3) :
    Vec3 :=
  let angularUnit : Vec3 :=
    Vec3.multMat3 ⟨SceneVehicleMath.subtractProducts normal.z lever.y normal.y lever.z,
      SceneVehicleMath.subtractProducts normal.x lever.z lever.x normal.z,
      SceneVehicleMath.subtractProducts normal.y lever.x normal.x lever.y⟩ inertia
  let angularSpeedAtPoint : Vec3 :=
    ⟨SceneVehicleMath.subtractProducts lever.z angularUnit.y angularUnit.z lever.y,
      SceneVehicleMath.subtractProducts lever.x angularUnit.z lever.z angularUnit.x,
      SceneVehicleMath.subtractProducts angularUnit.x lever.y lever.x angularUnit.y⟩
  let speedAlongNormal := SceneVehicleMath.dotYXZ speed normal
  let numerator := (restitution - f1) * speedAlongNormal
  let angularMassTerm := SceneVehicleMath.dotXYZ normal angularSpeedAtPoint
  let effectiveMassDenom := f1 / mass + angularMassTerm
  let impulseScale := numerator / effectiveMassDenom
  ⟨normal.x * impulseScale, normal.y * impulseScale, impulseScale * normal.z⟩

/-! ### Roulette helpers -/

/-- `GetRouletteValue01(tickDelta, period)` (`period` is non-zero). -/
def getRouletteValue01 (tickDelta period : UInt64) : B32 :=
  let remainder : UInt32 := (tickDelta % period).toUInt32
  let phase := fromU remainder.toNat / fromU period.toNat
  if phase.lt turboRouletteZeroPhaseEnd then f0
  else if phase.lt turboRouletteHalfPhaseEnd then flit "0.5"
  else f1

/-- `GetRouletteBoostFactorFromValue01(value)`. -/
def getRouletteBoostFactorFromValue01 (value : B32) : B32 :=
  fromDouble (Fp.toB64 value + turboRouletteBoostBase)

/-- `GetRouletteCurrentBoostFactor()`. -/
def getRouletteCurrentBoostFactor (car : CarState) : B32 :=
  getRouletteBoostFactorFromValue01 car.turbo.type2Phase

/-! ### Impulses on the item -/

/-- `SolidLeverToPoint(solid, point)`. -/
def solidLeverToPoint (item : ItemView) (point : Vec3) : Vec3 :=
  let c := item.solid.localCenterOfMass
  ⟨point.x - c.x, point.y - c.y, point.z - c.z⟩

def otherNoop (s : Sim) : Sim := s

def addVehicleForce (cb : WheelCallees) (s : Sim) (force point : Vec3) : Sim :=
  let s1 := cb.hmsAddForce s force point
  withAcc s1 fun a => { a with force := ⟨a.force.x + force.x, force.y + a.force.y, force.z + a.force.z⟩ }

def addVehicleCentralForce (cb : WheelCallees) (s : Sim) (force : Vec3) : Sim :=
  let s1 := cb.hmsAddForceCentral s force
  withAcc s1 fun a => { a with force := ⟨a.force.x + force.x, force.y + a.force.y, force.z + a.force.z⟩ }

def addVehicleTorque (cb : WheelCallees) (s : Sim) (torque : Vec3) : Sim :=
  cb.hmsAddTorque s torque

def setVehicleLinearSpeed (cb : WheelCallees) (s : Sim) (speed : Vec3) : Sim :=
  cb.hmsSetLinearSpeed s speed

def setVehicleAngularSpeed (cb : WheelCallees) (s : Sim) (speed : Vec3) : Sim :=
  cb.hmsSetAngularSpeed s speed

def accumulateCentralImpulse (s : Sim) (impulse : Vec3) : Sim :=
  withAcc s fun a => { a with impulse := ⟨a.impulse.x + impulse.x, impulse.y + a.impulse.y, impulse.z + a.impulse.z⟩ }

def accumulatePointImpulse (s : Sim) (impulseLocal : Vec3) : Sim :=
  withAcc s fun a => { a with impulse := ⟨impulseLocal.x + a.impulse.x, impulseLocal.y + a.impulse.y, impulseLocal.z + a.impulse.z⟩ }

def buildLinearSpeedAfterPointImpulse (linear worldImpulse : Vec3) (invMass : B32) : Vec3 :=
  let deltaX := worldImpulse.x * invMass
  let deltaY := worldImpulse.y * invMass
  let deltaZ := worldImpulse.z * invMass
  ⟨linear.x + deltaX, linear.y + deltaY, linear.z + deltaZ⟩

/-- `RejectPointImpulseLinearSpeedGrowth`: true when the candidate speed grows too much. -/
def rejectPointImpulseLinearSpeedGrowth (linear candidate : Vec3) (growthLimitSq : B32) : Bool :=
  let preSq := linear.y * linear.y + linear.x * linear.x + linear.z * linear.z
  let candSq := candidate.y * candidate.y + candidate.x * candidate.x + candidate.z * candidate.z
  let growth := candSq - preSq
  preSq.lt candSq && growthLimitSq.lt growth

/-- `ClampAngularSpeedAfterPointImpulse`: scales the angular speed down to the maximum. -/
def clampAngularSpeedAfterPointImpulse (angular : Vec3) (maxAngularSpeed : B32) : Vec3 :=
  let currentSq := angular.y * angular.y + angular.x * angular.x + angular.z * angular.z
  if (maxAngularSpeed * maxAngularSpeed).lt currentSq then
    let maxD : B64 := Fp.toB64 maxAngularSpeed
    let len := ciSqrt false currentSq
    let clampScale : B32 := fromDouble (maxD / Fp.toB64 len)
    ⟨angular.x * clampScale, angular.y * clampScale, angular.z * clampScale⟩
  else angular

/-- `AddVehicleImpulse(impulse)`: the central variant. -/
def addVehicleImpulseCentral (cb : WheelCallees) (s : Sim) (impulse : Vec3) : Sim :=
  accumulateCentralImpulse (cb.hmsAddImpulse s impulse) impulse

/-- `AddVehicleImpulse(impulseLocal, pointLocal)`. Does nothing when the item has no dynamics. -/
def addVehicleImpulseAt (cb : WheelCallees) (s : Sim) (impulseLocal pointLocal : Vec3)
    (tuning : CarTuning) : Sim :=
  match s.item.dyna with
  | none => s
  | some dyna =>
    let state := dyna.currentState
    let params := dyna.dynaParams
    let worldImpulse := Vec3.setMultMat3 impulseLocal state.rotation
    let stateIso : Iso4 := Iso4.set state.rotation state.position
    let worldPoint := Vec3.setMultIso4 pointLocal stateIso
    let worldCom := Vec3.setMultIso4 params.localCenterOfMass stateIso
    let invMass := f1 / params.mass
    let candidate0 := buildLinearSpeedAfterPointImpulse state.linearSpeed worldImpulse invMass
    let candidate :=
      if rejectPointImpulseLinearSpeedGrowth state.linearSpeed candidate0
          tuning.contactResponse.pointImpulseLinearSpeedGrowthLimitSq then Vec3.zero
      else candidate0
    let worldComToPoint := cb.buildWorldComToImpulsePoint worldPoint worldCom
    let torqueSeed := cb.buildPointImpulseTorqueSeed worldComToPoint worldImpulse
    let torque := Vec3.multMat3 torqueSeed state.inverseInertiaWorld
    let (angular1, _torque) := cb.scaleAndAddPointImpulseAngularDelta state.angularSpeed torque tuning
    let angular2 := clampAngularSpeedAfterPointImpulse angular1
      tuning.contactResponse.pointImpulseAngularSpeedMax
    let state' := { state with linearSpeed := candidate, angularSpeed := angular2 }
    let s1 := { s with item := { s.item with dyna := some { dyna with currentState := state' } } }
    accumulatePointImpulse s1 impulseLocal

/-- `ComputeAndApplyContactImpulse(restitution, speed, normal, point)`. -/
def computeAndApplyContactImpulse (cb : WheelCallees) (s : Sim) (tuning : CarTuning)
    (restitution : B32) (speed normal point : Vec3) : Sim :=
  let lever := solidLeverToPoint s.item point
  let impulse := computeImpulse s.item.solid.mass s.item.solid.impulseInertia restitution speed normal lever
  addVehicleImpulseAt cb s impulse point tuning

/-! ### Wheel lookups -/

/-- `GetWheelFromSurfaceTree(surfaceTree)`: the first wheel on that tree, else `UINT32_MAX`. -/
def getWheelFromSurfaceTree (car : CarState) (surfaceTree : Option Nat) : Nat :=
  match (List.range car.wheels.size).find? (fun i => (car.wheels[i]!).surfaceHandler.tree == surfaceTree) with
  | some i => i
  | none => wheelNotFound

/-- `IsGroundContact()`. -/
def isGroundContact (car : CarState) : Bool :=
  car.wheels.any (fun w => w.realTimeState.contactPresent)

/-- `GetMaxSpeed()`: `engineSpeedNorm * 3.6` computed in double, rounded to binary32. -/
def getMaxSpeed (tuning : CarTuning) : B32 :=
  Fp.toB32 (Fp.toB64 tuning.engineSpeedNorm * Fp.toB64 speedKilometersPerHourScale)

/-- `WheelGetCount()`. -/
def wheelGetCount (car : CarState) : Nat := car.wheels.size

/-- `WheelIsSliding(i)`. -/
def wheelIsSliding (car : CarState) (i : Nat) : Bool :=
  let w := car.wheels[i]!
  w.asyncState.slipping && w.asyncState.contactPresent

/-- `WheelGetContactMaterial(i)`: `0xffff` without contact. -/
def wheelGetContactMaterial (car : CarState) (i : Nat) : UInt16 :=
  let w := car.wheels[i]!
  if !w.asyncState.contactPresent then 0xffff
  else UInt16.ofNat w.asyncState.contactMaterial

/-- `WheelGetAsyncGroundContactPos(i)`. -/
def wheelGetAsyncGroundContactPos (car : CarState) (i : Nat) : Vec3 :=
  (car.wheels[i]!).asyncState.localSurfacePoint

/-- `IsAllWheelGroundContactId(materialId)`. -/
def isAllWheelGroundContactId (car : CarState) (materialId : Nat) : Bool :=
  let wrong := car.wheels.any (fun w =>
    w.realTimeState.contactPresent && w.realTimeState.contactMaterial != materialId)
  if wrong then false
  else
    let missing := car.wheels.foldl (fun n w => if w.realTimeState.contactPresent then n else n + 1) 0
    missing != car.wheels.size

/-- `IsGroundContactId(materialId, outPeerAxis, outPeerCorpusId)`: the first wheel in contact with
    that material, as `(peer axis, peer corpus id value)`. -/
def isGroundContactId (car : CarState) (materialId : Nat) : Option (Vec3 × UInt32) :=
  match car.wheels.toList.find? (fun w =>
      w.realTimeState.contactPresent && w.realTimeState.contactMaterial == materialId) with
  | some w => some (w.realTimeState.peerZAxisInCarLocal, w.realTimeState.peerCorpusId.value)
  | none => none

/-- `WheelAddForceToVehicle(wheel, ignoredInputForce)`. -/
def wheelAddForceToVehicle (cb : WheelCallees) (s : Sim) (i : Nat) (tuning : CarTuning) : Sim :=
  let w := wheelAt s i
  if !w.realTimeState.contactPresent then s
  else
    let susp := tuning.suspension
    match tuning.wheelForceMode with
    | .directSpring =>
      let fy := SceneVehicleMath.directSpringForce susp.wheelRestDamperAbsorb
        w.realTimeState.damperAbsorb susp.wheelSpringCoef susp.wheelStaticSpringScale
      addVehicleForce cb s ⟨f0, fy, f0⟩ w.forceApplicationPoint
    | .followAbsorb | .followAbsorbWithImpulse =>
      let fy := SceneVehicleMath.followAbsorbForce susp.wheelRestDamperAbsorb
        w.realTimeState.damperAbsorb susp.wheelSpringCoef susp.wheelDamperCoef
        w.realTimeState.damperVelocity
      addVehicleForce cb s ⟨f0, fy, f0⟩ w.forceApplicationPoint

/-! ### Contact absorption -/

def bodyContactImpulse (tuning : CarTuning) (material : SurfaceMaterialId) : B32 :=
  if material == surfaceMaterialMetal then tuning.contactResponse.bodyContactImpulseMetal
  else tuning.contactResponse.bodyContactImpulseOther

def bodyContactTangentLimit (tuning : CarTuning) (material : SurfaceMaterialId) : B32 :=
  if material == surfaceMaterialMetal then tuning.contactResponse.bodyContactTangentLimitMetal
  else tuning.contactResponse.bodyContactTangentLimitOther

def wheelContactImpulse (tuning : CarTuning) (material : SurfaceMaterialId) : B32 :=
  if material == surfaceMaterialMetal then tuning.contactResponse.wheelContactImpulseMetal
  else tuning.contactResponse.wheelContactImpulseOther

/-- `ApplyFollowAbsorbImpulse(car, wheel, contact, tuning, replacementClampBlocked)`. -/
def applyFollowAbsorbImpulse (cb : WheelCallees) (s : Sim) (i : Nat) (cin : ContactIn)
    (tuning : CarTuning) (replacementClampBlocked : Bool) : Sim :=
  let p := cin.phys
  let restitution := -(wheelContactImpulse tuning p.peerMaterial)
  let speedAtContact := p.localRelativeSpeed
  let normal := p.localImpulseNormal
  let normalSpeed := SceneVehicleMath.dotYXZ normal speedAtContact
  if !(normalSpeed.lt f0) then s
  else
    let normalComponent : Vec3 := ⟨normal.x * normalSpeed, normal.y * normalSpeed, normalSpeed * normal.z⟩
    let normalComponentY := SceneVehicleMath.verticalComponent normalComponent
    if replacementClampBlocked || !(normalComponentY.lt f0) then
      computeAndApplyContactImpulse cb s tuning restitution speedAtContact normal p.localContactPoint
    else
      let normalComponentXZ := SceneVehicleMath.zeroScaled normalComponentY
      let verticalNormalComponent : Vec3 :=
        ⟨normalComponentXZ, SceneVehicleMath.verticalComponent normalComponent, normalComponentXZ⟩
      let speedWithoutVerticalNormal : Vec3 :=
        ⟨speedAtContact.x - verticalNormalComponent.x, speedAtContact.y - normalComponentY,
          speedAtContact.z - verticalNormalComponent.z⟩
      if (SceneVehicleMath.dotYXZ normal speedWithoutVerticalNormal).lt f0 then
        let currentSurfacePoint := (wheelAt s i).surfaceHandler.currentIso.translation
        computeAndApplyContactImpulse cb s tuning restitution speedWithoutVerticalNormal normal
          currentSurfacePoint
      else s

/-- `ApplyFollowAbsorbReplacement(wheel, contact, tuning)`: returns the wheel, the contact and
    the clamp-blocked flag. -/
def applyFollowAbsorbReplacement (w : SimulationWheel) (contact : PhysContact) (tuning : CarTuning) :
    SimulationWheel × PhysContact × Bool :=
  let replacementY := SceneVehicleMath.verticalComponent contact.replacement
  if replacementY.gt f0 then
    let damperAbsorbMax := tuning.suspension.damperModulationMaxAbsorb
    let (candidate, blocked) :=
      if damperAbsorbMax.ge (-scalarEpsilon) then
        let clampedReplacementY := w.realTimeState.damperAbsorb - damperAbsorbMax
        if clampedReplacementY.le replacementY then (clampedReplacementY, true)
        else (replacementY, false)
      else (replacementY, false)
    let replacementToSubtract := candidate
    let previousMax := w.realTimeState.maxReplacementY
    let replacementMax := if !(replacementToSubtract.gt previousMax) then previousMax else replacementToSubtract
    let w' := withRt w fun rt => { rt with maxReplacementY := replacementMax }
    let replacementXZ := SceneVehicleMath.zeroScaled replacementToSubtract
    let c := contact.replacement
    let contact' := { contact with replacement := ⟨c.x - replacementXZ, c.y - replacementToSubtract, c.z - replacementXZ⟩ }
    (w', contact', blocked)
  else (w, contact, true)

/-- `WheelAbsorbContact(wheel, contact)` for wheel `i`. -/
def wheelAbsorbContact (cb : WheelCallees) (s : Sim) (i : Nat) (cin : ContactIn)
    (tuning : CarTuning) : Sim × ContactIn :=
  let p := cin.phys
  let w0 := wheelAt s i
  let present := (fabsf p.localImpulseNormal.x).lt sinQuarterPi
  let rt1 := { w0.realTimeState with contactPresent := present }
  let rt2 := if present then rt1
    else { rt1 with rejectedNormalContactPoint := p.localContactPoint, rejectedNormalContact := true }
  let car1 := if present then s.car
    else { s.car with contacts := { s.car.contacts with lateralSlowDownContactActive := true } }
  let rt3 := if present then
      { rt2 with contactNormalSampleCount := rt2.contactNormalSampleCount + 1,
                 accumulatedContactNormal := SceneVehicleMath.accumulate rt2.accumulatedContactNormal p.localImpulseNormal,
                 contactMaterial := p.peerMaterial }
    else rt2
  let rt4 := match p.peer with
    | none => rt3
    | some _ =>
      let peerZ := cin.peerLocation.getDir
      let selfIso := s.item.location
      { rt3 with peerZAxisInCarLocal := Vec3.multTransposeMat3 peerZ selfIso.rotation,
                 peerCorpusId := cin.peerId }
  let rt5 := { rt4 with latestContactPoint := p.localContactPoint }
  let p1 := { p with accepted := false }
  let w1 := { w0 with realTimeState := rt5 }
  let s1 := { s with car := car1.setWheel i w1 }
  let cin1 : ContactIn := { cin with phys := p1 }
  if tuning.wheelForceMode != .followAbsorbWithImpulse then (s1, cin1)
  else
    let (w2, p2, blocked) := applyFollowAbsorbReplacement w1 p1 tuning
    let cin2 : ContactIn := { cin with phys := p2 }
    let s2 := { s1 with car := s1.car.setWheel i w2 }
    if w2.realTimeState.contactPresent then
      (applyFollowAbsorbImpulse cb s2 i cin2 tuning blocked, cin2)
    else
      let restitution := -(bodyContactImpulse tuning p2.peerMaterial)
      if (SceneVehicleMath.dotYXZ p2.localImpulseNormal p2.localRelativeSpeed).lt f0 then
        let impulsePoint : Vec3 :=
          ⟨p2.localContactPoint.x, s2.item.solid.localCenterOfMass.y, p2.localContactPoint.z⟩
        (computeAndApplyContactImpulse cb s2 tuning restitution p2.localRelativeSpeed
          p2.localImpulseNormal impulsePoint, cin2)
      else (s2, cin2)

/-- `AbsorbBodyContactWithImpulse(car, contact, tuning)`. -/
def absorbBodyContactWithImpulse (cb : WheelCallees) (s : Sim) (cin : ContactIn) (tuning : CarTuning) :
    Sim × ContactIn :=
  let p := cin.phys
  let n := p.localImpulseNormal
  let r := p.localRelativeSpeed
  let speedAlongNormal := n.y * r.y + n.x * r.x + n.z * r.z
  let s1 :=
    if speedAlongNormal.lt f0 then
      let restitution := -(bodyContactImpulse tuning p.peerMaterial)
      let tangentLimit := bodyContactTangentLimit tuning p.peerMaterial
      let normalSpeed : Vec3 := ⟨n.x * speedAlongNormal, n.y * speedAlongNormal, speedAlongNormal * n.z⟩
      let tangentSpeed0 : Vec3 := ⟨r.x - normalSpeed.x, r.y - normalSpeed.y, r.z - normalSpeed.z⟩
      let normalSpeedLen := ciSqrt false (SceneVehicleMath.lengthSquaredYXZ normalSpeed)
      let tangentLen := ciSqrt false (SceneVehicleMath.lengthSquaredYXZ tangentSpeed0)
      let tangentMax := normalSpeedLen * tangentLimit
      let tangentSpeed : Vec3 :=
        if tangentLen.gt tangentMax then
          let tangentClampScale := tangentMax / tangentLen
          ⟨tangentClampScale * tangentSpeed0.x, tangentSpeed0.y * tangentClampScale,
            tangentClampScale * tangentSpeed0.z⟩
        else tangentSpeed0
      let impulseNormal0 : Vec3 :=
        ⟨-(tangentSpeed.x + normalSpeed.x), -(tangentSpeed.y + normalSpeed.y),
          -(tangentSpeed.z + normalSpeed.z)⟩
      let impulseNormalLen := ciSqrt false (SceneVehicleMath.lengthSquaredYXZ impulseNormal0)
      if scalarEpsilon.lt impulseNormalLen then
        let invLen := f1 / impulseNormalLen
        let impulseNormal : Vec3 :=
          ⟨invLen * impulseNormal0.x, impulseNormal0.y * invLen, invLen * impulseNormal0.z⟩
        computeAndApplyContactImpulse cb s tuning restitution r impulseNormal p.localContactPoint
      else s
    else s
  (s1, { cin with phys := { p with accepted := false } })

/-- `CSceneVehicleCar::AbsorbContact(contact)`. -/
def absorbContact (cb : WheelCallees) (s : Sim) (cin : ContactIn) (tuning : CarTuning) :
    Sim × ContactIn :=
  let p := cin.phys
  if p.peerMaterial == surfaceMaterialWater || p.peerMaterial == surfaceMaterialGolfBall then
    (s, { cin with phys := { p with accepted := false, replacement := Vec3.zero } })
  else
    let s0 := { s with car := { s.car with airControl := { s.car.airControl with refreshMemory := true } } }
    let wheelIndex := getWheelFromSurfaceTree s0.car p.contactTree
    let impact := fabsf (SceneVehicleMath.dotYXZ p.localImpulseNormal p.localRelativeSpeed)
    let s1 :=
      if wheelIndex == wheelNotFound || !(p.localImpulseNormal.y.gt (flit "0.2")) then
        withContacts s0 fun c => { c with bodyImpactBucket := c.bodyImpactBucket + impact }
      else
        let w := wheelAt s0 wheelIndex
        if !isFrontVehicleWheel w.axle then
          withContacts s0 fun c => { c with rearWheelImpactBucket := c.rearWheelImpactBucket + impact }
        else
          withContacts s0 fun c => { c with frontWheelImpactBucket := impact + c.frontWheelImpactBucket }
    if wheelIndex != wheelNotFound then
      let s2 := withContacts s1 fun c => { c with lastWheelContactMaterial := p.peerMaterial }
      let (s3, cin3) := wheelAbsorbContact cb s2 wheelIndex cin tuning
      (withContacts s3 fun c => { c with wheelContactCount := c.wheelContactCount + 1 }, cin3)
    else
      let p1 :=
        if p.localImpulseNormal.y.lt (-(flit "0.75")) && tuning.handlingModel == .gearedDrive then
          let alongNormal := SceneVehicleMath.dotYXZ p.localImpulseNormal p.replacement
          { p with replacement := SceneVehicleMath.scale p.localImpulseNormal alongNormal }
        else p
      let s2 := withContacts s1 fun c =>
        { c with bodyContactPointSum := SceneVehicleMath.accumulate c.bodyContactPointSum p1.localContactPoint,
                 bodyContactNormalSum := SceneVehicleMath.accumulate c.bodyContactNormalSum p1.localImpulseNormal,
                 bodyContactCount := c.bodyContactCount + 1,
                 bodyContactPresent := true,
                 lastBodyContactMaterial := p1.peerMaterial }
      let cin2 : ContactIn := { cin with phys := p1 }
      if tuning.wheelForceMode == .followAbsorbWithImpulse then
        absorbBodyContactWithImpulse cb s2 cin2 tuning
      else (s2, cin2)

/-! ### Fake contacts -/

/-- `FakeContactTextureIndex(coordinate, period, dim)`. -/
def fakeContactTextureIndex (coordinate period : B32) (dim : Nat) : UInt32 :=
  let wrapped := ciFmod coordinate period
  let absWrapped := fabsf wrapped
  let v := (absWrapped / period) * fromU dim
  UInt32.ofNat v.truncInt.toNat

/-- `FakeContactSpeedFromPixel(pixel, forwardSpeed, speedScale)`. -/
def fakeContactSpeedFromPixel (pixel : UInt8) (forwardSpeed speedScale : B32) : B32 :=
  let pixelRatio := fromU pixel.toNat / flit "255.0"
  let pixelSpeed := pixelRatio * forwardSpeed
  pixelSpeed * speedScale

/-- The fake-contact loop of `CreateFakeContacts`. `fuel` is the wheel count; `i` the index. -/
def createFakeContactsLoop (cb : WheelCallees) (tuning : CarTuning) (linearSpeed : Vec3) :
    Nat → Nat → Sim → Sim
  | 0, _, s => s
  | fuel + 1, i, s =>
    if i >= s.car.wheels.size then s
    else
      let w := wheelAt s i
      if !w.realTimeState.contactPresent then createFakeContactsLoop cb tuning linearSpeed fuel (i + 1) s
      else
        let remapped : UInt32 := (s.car.vehicle.materialRemap.getD w.realTimeState.contactMaterial 0)
        let material := cb.materialAt remapped
        match material.fakeContactBitmap with
        | none => s
        | some bitmap =>
          match cb.fakeContactImage bitmap with
          | none => s
          | some image =>
            let worldSamplePoint := Vec3.setMultIso4 w.surfaceHandler.restIso.translation s.item.location
            let pixelX := fakeContactTextureIndex worldSamplePoint.x material.fakeContactPeriodX image.width
            let pixelY := fakeContactTextureIndex worldSamplePoint.z material.fakeContactPeriodZ image.height
            let pixel := image.pixel pixelX.toNat pixelY.toNat
            if pixel == 0 then createFakeContactsLoop cb tuning linearSpeed fuel (i + 1) s
            else
              let fakeSpeed0 := fakeContactSpeedFromPixel pixel linearSpeed.z material.fakeContactSpeedScale
              let fakeSpeed :=
                if material.fakeContactDepthMax.lt fakeSpeed0 then material.fakeContactDepthMax
                else fakeSpeed0
              let fakeContact : PhysContact :=
                { contactTree := none,
                  ownMaterial := SurfaceMaterialId.concrete,
                  localImpulseNormal := ⟨f0, f1, f0⟩,
                  localContactPoint := w.surfaceHandler.restIso.translation,
                  localRelativeSpeed := ⟨f0, -fakeSpeed, f0⟩,
                  replacement := Vec3.zero,
                  peer := none,
                  peerCollisionTree := none,
                  peerMaterial := w.realTimeState.contactMaterial }
              let (s') := (wheelAbsorbContact cb s i { phys := fakeContact } tuning).1
              createFakeContactsLoop cb tuning linearSpeed fuel (i + 1) s'
  termination_by fuel => fuel

/-- `CSceneVehicleCar::CreateFakeContacts()`. -/
def createFakeContacts (cb : WheelCallees) (s : Sim) (tuning : CarTuning) : Sim :=
  createFakeContactsLoop cb tuning s.item.linearSpeed s.car.wheels.size 0 s

/-- `CSceneVehicleCar::RefreshCollisionTree()`. -/
def refreshCollisionTree (cb : WheelCallees) (s : Sim) : Sim :=
  match s.item.collisionTree with
  | some t => cb.treeUpdateBoundingBox s t
  | none => s

/-! ### Surface handler -/

/-- `CSceneVehicle::SSurfaceHandler::SSurfaceHandler()`. -/
def surfaceHandlerDefault : SurfaceHandler := {}

/-- `CSceneVehicle::SSurfaceHandler::Init(solid, surfaceId)`. -/
def surfaceHandlerInit (cb : WheelCallees) (surfaceId : Option UInt32) : SurfaceHandler :=
  match cb.plugFromSurfaceId surfaceId with
  | some t =>
    let rest := cb.treeLocalIso t
    { tree := some t, restIso := rest, currentIso := rest }
  | none => { tree := none, restIso := identityIso4, currentIso := identityIso4 }

/-- `SSimulationWheel::GetSurfaceTreeRollingRadius(outRadius)`: the flag and the radius. -/
def getSurfaceTreeRollingRadius (cb : WheelCallees) (w : SimulationWheel) : Bool × B32 :=
  match w.surfaceHandler.tree with
  | none => (false, f0)
  | some t =>
    match cb.surfaceGeometryRollingRadius t with
    | none => (false, f0)
    | some (ret, radius) => (ret, radius)

/-- `CSceneVehicleCar::VehicleInitFromSolid()`. `definition` is the vehicle struct's wheels
    (none when the car has no `vehicleStruct`). -/
def vehicleInitFromSolid (cb : WheelCallees) (s : Sim) (definition : Option (Array SourceWheel)) :
    Sim :=
  match definition with
  | none => s
  | some source =>
    let s1 : Sim := { s with car := cb.setWheelCount s.car source.size }
    (List.range s1.car.wheels.size).foldl (fun (acc : Sim) (i : Nat) =>
      let w0 := wheelAt acc i
      let src := source[i]!
      let w1 : SimulationWheel :=
        { w0 with killsLateralSpeedOnContact := src.killsLateralSpeedOnContact,
                  axle := src.axle,
                  surfaceHandler := surfaceHandlerInit cb src.surfaceId }
      match w1.surfaceHandler.tree with
      | some t =>
        let (ok, radius) := getSurfaceTreeRollingRadius cb w1
        let w2 := if ok then { w1 with rollingRadius := radius } else w1
        let thisToRoot := cb.treeThisToRoot t
        putWheel acc i { w2 with forceApplicationPoint := thisToRoot.translation }
      | none => putWheel acc i { w1 with forceApplicationPoint := Vec3.zero }) s1

/-- `SSimulationWheel::ApplySingleMaterialRefFromTuning(tuning)` for wheel `i`. -/
def applySingleMaterialRefFromTuning (cb : WheelCallees) (s : Sim) (i : Nat) (tuning : CarTuning) :
    Sim :=
  match (wheelAt s i).surfaceHandler.tree with
  | none => s
  | some t =>
    let material := tuning.contactResponse.singleMaterial
    if material.toNat < SurfaceMaterialId.count then
      cb.surfaceSetMaterialAt s t 0 material.toNat
    else s

/-- `CSceneVehicleCar::UpdateParamsFromTuning()`. -/
def updateParamsFromTuning (cb : WheelCallees) (s : Sim) (tuning : CarTuning) : Sim :=
  let wheelCount := s.car.wheels.size
  if wheelCount == 0 then s
  else
    let pass := (List.range wheelCount).foldl
      (fun (acc : Sim × Vec3 × Vec3 × B32) (i : Nat) =>
        let (s', minP, maxP, bottomSum) := acc
        let w := wheelAt s' i
        let s'' :=
          match w.surfaceHandler.tree with
          | none => s'
          | some t =>
            if cb.treeMaterialCount t == some 1 then applySingleMaterialRefFromTuning cb s' i tuning
            else s'
        let point := w.surfaceHandler.restIso.translation
        let bottomY := point.y - w.rollingRadius
        if i == 0 then (s'', point, point, bottomY)
        else
          let minP' : Vec3 :=
            ⟨if point.x.lt minP.x then point.x else minP.x,
             if point.y.lt minP.y then point.y else minP.y,
             if point.z.lt minP.z then point.z else minP.z⟩
          let maxP' : Vec3 :=
            ⟨if maxP.x.lt point.x then point.x else maxP.x,
             if maxP.y.lt point.y then point.y else maxP.y,
             if maxP.z.lt point.z then point.z else maxP.z⟩
          (s'', minP', maxP', bottomSum + bottomY))
      (s, Vec3.zero, Vec3.zero, f0)
    let (s1, minP, maxP, bottomSum) := pass
    let center := SceneVehicleMath.scale (SceneVehicleMath.add minP maxP) (flit "0.5")
    let halfExtents := SceneVehicleMath.scale (SceneVehicleMath.subtract maxP minP) (flit "0.5")
    let longitudinalSpan := halfExtents.z + halfExtents.z
    let centerZOffset := tuning.bodyAirResponse.solidCenterZHalfExtentScale * halfExtents.z
    let inverseWheelCount := f1 / fromU wheelCount
    let averageBottomY := inverseWheelCount * bottomSum
    let localCenterOfMass : Vec3 :=
      ⟨center.x, averageBottomY + tuning.bodyAirResponse.solidCenterYOffset, center.z + centerZOffset⟩
    let phys1 : PhysicalParams :=
      { s1.item.solid with mass := tuning.bodyAirResponse.solidPhysicalMass,
                           vehicleContactFeedbackScale := tuning.bodyAirResponse.groundedSolidFeedback1,
                           linearFluidFriction := f0,
                           physicalResponseCoefA := f0,
                           physicalResponseCoefB := tuning.bodyAirResponse.solidPhysicalResponseCoefB }
    let phys2 := cb.setPhysicalComPos phys1 localCenterOfMass
    let phys3 := cb.setPhysicalInertiaMatrixBox phys2 tuning.bodyAirResponse.solidInertiaMass
      tuning.bodyAirResponse.solidInertiaBoxSize
    let gd := { s1.car.gearedDrive with wheelLongitudinalSpan := longitudinalSpan }
    let gd2 := { gd with activeSteerSlowDownScale := tuning.steering.slowDownScale }
    let eng := { s1.car.engine with engineInputMax := tuning.gearedDrive.input.engineInputMaximum }
    let car' : CarState := { s1.car with gearedDrive := gd2, engine := eng }
    { s1 with car := car', item := { s1.item with solid := phys3 } }

/-- `SSurfaceHandler::UpdateSurface()` on wheel `i`'s handler. -/
def updateSurfaceOf (cb : WheelCallees) (s : Sim) (i : Nat) : Sim :=
  surfaceHandlerUpdateSurface cb s (wheelAt s i).surfaceHandler

/-- `SSimulationWheel::CopyRestSurfaceIso()`. -/
def copyRestSurfaceIso (w : SimulationWheel) : SimulationWheel :=
  { w with surfaceHandler := surfaceHandlerReset w.surfaceHandler }

/-- `SSimulationWheel::OffsetCurrentSurfaceY(yOffset)`. -/
def offsetCurrentSurfaceY (w : SimulationWheel) (yOffset : B32) : SimulationWheel :=
  { w with surfaceHandler := surfaceHandlerOffsetCurrentY w.surfaceHandler yOffset }

/-! ### Wheel speed, integration and reset -/

/-- `WheelUpdateSpeedFromVehicleSpeed(wheel, vehicleForwardSpeed, dt)` for wheel `i`. -/
def wheelUpdateSpeedFromVehicleSpeed (s : Sim) (i : Nat) (vehicleForwardSpeed dt : B32)
    (tuning : CarTuning) : Sim :=
  let w := wheelAt s i
  let gd := s.car.gearedDrive
  let rt := w.realTimeState
  if rt.contactPresent then
    if gd.wheelSpeedOverrideActive && !gd.wheelDriveSpeedInhibited then
      putWheel s i (withRt w fun r => { r with wheelAngularSpeed := tuning.gearedDrive.burnout.wheelAngularSpeedOverride })
    else
      putWheel s i (withRt w fun r => { r with wheelAngularSpeed := vehicleForwardSpeed / w.rollingRadius })
  else
    let c := s.car.controls
    let (target, acc, speed) : B32 × B32 × B32 :=
      if c.lowSpeedGateB.gt scalarEpsilon then
        let t0 := f1 - c.lowSpeedGateB
        let t1 := if t0.le f0 then f0 else if t0.ge f1 then f1 else t0
        (t1, wheelAngularAccelNegative, rt.wheelAngularSpeed)
      else if c.lowSpeedGateA.gt scalarEpsilon && !gd.wheelDriveSpeedInhibited && !c.forcedLowSpeedFriction then
        (fromDouble (Fp.toB64 c.lowSpeedGateA * wheelLowSpeedGateASpeedScale), wheelAngularAccelPositive,
          rt.wheelAngularSpeed)
      else
        (f0, f0, fromDouble (Fp.toB64 rt.wheelAngularSpeed * wheelNoContactDamping))
    let speed' :=
      if (fabsf acc).lt scalarEpsilon then speed
      else
        let next := acc * dt + speed
        if acc.gt f0 && next.gt target then target
        else if acc.lt f0 && next.lt target then target
        else next
    putWheel s i (withRt w fun r => { r with wheelAngularSpeed := speed' })

/-- `SSimulationWheel::SRealTimeState::Integrate(dt)`. -/
def realTimeStateIntegrate (rt : RealTimeState) (dt : B32) : RealTimeState :=
  let spinInput := rt.wheelAngularSpeed * dt + rt.wheelSpinAngle
  let rt1 := { rt with wheelSpinAngle := gmFuncModF spinInput f0 SceneVehicleMath.wheelSpinAnglePeriod }
  let normalLenSq := SceneVehicleMath.lengthSquaredYXZ rt.accumulatedContactNormal
  let rt2 :=
    if normalLenSq.gt vectorEpsilonSquared then
      let len := ciSqrt false normalLenSq
      let invLen := f1 / len
      let n0 := rt1.accumulatedContactNormal
      let n : Vec3 := ⟨n0.x * invLen, n0.y * invLen, invLen * n0.z⟩
      let directionOfView : Vec3 := ⟨f0, -n.z, n.y⟩
      { rt1 with accumulatedContactNormal := n, contactFrame := Mat3.setUpVandDOV n directionOfView }
    else rt1
  let current := rt2.currentVisualSteerAngle
  let target := rt2.targetVisualSteerAngle
  let steer :=
    if target.gt current then
      let next := current + dt
      if next.gt target then target else next
    else
      let next := current - dt
      if target.gt next then target else next
  { rt2 with currentVisualSteerAngle := steer }

/-- `CSceneVehicleCar::WheelReset(wheel)` for wheel `i`. -/
def wheelReset (cb : WheelCallees) (s : Sim) (i : Nat) (tuning : CarTuning) : Sim :=
  let w0 := wheelAt s i
  let absorb := tuning.suspension.wheelRestDamperAbsorb
  let negativeAbsorb := -absorb
  let sh1 := surfaceHandlerOffsetCurrentY (surfaceHandlerReset w0.surfaceHandler) negativeAbsorb
  let s1 := surfaceHandlerUpdateSurface cb s sh1
  let rt1 : RealTimeState :=
    { w0.realTimeState with maxReplacementY := f0,
                            damperVelocity := f0,
                            damperAbsorb := absorb,
                            wheelAngularSpeed := f0,
                            wheelSpinAngle := f0,
                            contactPresent := false,
                            contactFrame := Mat3.setIdentity,
                            accumulatedContactNormal := Vec3.zero,
                            currentVisualSteerAngle := f0,
                            targetVisualSteerAngle := f0,
                            slipping := false,
                            contactNormalSampleCount := 0,
                            rejectedNormalContact := false,
                            rejectedNormalContactPoint := Vec3.zero }
  let w1 : SimulationWheel :=
    { w0 with surfaceHandler := sh1,
              realTimeState := rt1,
              previousPhysicsState := cb.wheelStateReset w0.previousPhysicsState,
              currentPhysicsState := cb.wheelStateReset w0.currentPhysicsState,
              previousAsyncState := cb.wheelStateReset w0.previousAsyncState,
              asyncState := cb.wheelStateReset w0.asyncState }
  putWheel s1 i w1

/-- `CSceneVehicleCar::WheelIntegrate(wheel, dt)` for wheel `i`. -/
def wheelIntegrate (cb : WheelCallees) (s : Sim) (i : Nat) (dt : B32) (tuning : CarTuning) : Sim :=
  let w0 := wheelAt s i
  let susp := tuning.suspension
  let rt0 := w0.realTimeState
  let w1 : SimulationWheel :=
    match tuning.wheelForceMode with
    | .directSpring =>
      let absorb1 := rt0.damperAbsorb - rt0.maxReplacementY
      let w' : SimulationWheel := { w0 with realTimeState := { rt0 with damperAbsorb := absorb1, maxReplacementY := f0 } }
      let w'' := copyRestSurfaceIso w'
      let acceleration := (susp.wheelRestDamperAbsorb - absorb1) * susp.wheelSpringCoef
        - susp.wheelDamperCoef * rt0.damperVelocity
      let damperVelocity := acceleration * dt + rt0.damperVelocity
      let absorb2 := dt * damperVelocity + absorb1
      let w3 := withRt w'' fun r => { r with damperVelocity := damperVelocity, damperAbsorb := absorb2 }
      offsetCurrentSurfaceY w3 (-absorb2)
    | .followAbsorb | .followAbsorbWithImpulse =>
      let baseAbsorb := rt0.damperAbsorb - rt0.maxReplacementY
      let w' := copyRestSurfaceIso w0
      let targetAbsorb := SceneVehicleMath.followAbsorbTarget susp.wheelRestDamperAbsorb baseAbsorb dt
        susp.wheelAbsorbFollowCoef
      let w3 := withRt w' fun r => { r with damperVelocity := (targetAbsorb - rt0.damperAbsorb) / dt,
                                            damperAbsorb := targetAbsorb,
                                            maxReplacementY := f0 }
      offsetCurrentSurfaceY w3 (-targetAbsorb)
  let s1 := surfaceHandlerUpdateSurface cb (putWheel s i w1) w1.surfaceHandler
  match s1.car.wheelSurfaceObserver with
  | none => s1
  | some _ => { s1 with car := cb.onWheelSurfaceUpdated s1.car i }

end VehicleWheels
end Engine
end Forever
