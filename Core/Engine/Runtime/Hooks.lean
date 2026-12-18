/-
  Wiring of the vehicle modules (Vehicle/*) into the callback records they were ported against, and the
  bodies of the three `CHmsItem::CCallback` objects of the vehicle mobil (`CbHooks`):
  ComputeForces -> `CSceneVehicleCar::HmsComputeForces`, AfterContacts -> `HmsAfterContacts`,
  AbsorbContact -> `CSceneVehicleCar::AbsorbContact` (the trigger mobils' AbsorbContact is in Wiring.lean).

  Architecture (see Ext.lean): a callback body runs inside the physics step (`WM`, state `HmsWorld`)
  and finds the non-heap state (`car`, `tuning`, `race`, ...) in `HmsWorld.ext`. Car functions are pure
  on `CarState`; the physics item (`HmsItem()`) is the body (`HmsDyna`) of corpus 0, copied into the
  pure `VehicleFeedback.PhysicsItem` / `VehicleWheels.ItemView` for the duration of one callback and
  written back afterwards. Nothing else reads the body in between, so the copy is exact.

  Effects the pure code cannot perform directly:
  * `CPlugTree::SetLocation` / `UpdateBoundingBox` on wheel and vehicle trees: wheel-code `ExtCall`
    logs are replayed after the callback (`TreeOps.applyCalls`); the effects of `WheelIntegrate` and
    `RefreshCollisionTree`, which are called through pure callbacks of the powertrain, are applied after
    `ComputeForces` (`wheelIntegrate` sets the tree to the wheel's `currentIso`; the root box is updated
    once, as the last effect of `IntegrateVehicle`).
  * Item effects of the car-level callees (`CarCallees`, `LegacyCallees`: `AddVehicleCentralForce`,
    `AddVehicleTorque`, `AddVehicleForce`) are logged in `CarState.itemEffects` and replayed on the
    body, in order, when the legacy model returns (`applyItemEffects`).
  * The wheel-surface observer (`OnWheelSurfaceUpdated`) sets `movedByUpdateSurface[i]` for every
    wheel after the integration loop.

  Fake-contact textures come from the material container (`fakeContactBitmaps`). Known boundary:
  water is not wired (`waterZone` is none).
-/
import Core.Engine.Runtime.Ext
import Core.Engine.Runtime.TreeOps
import Core.Engine.Vehicle.Feedback
import Core.Engine.Vehicle.LegacyModels
import Core.Engine.Vehicle.Handling
import Core.Engine.Vehicle.Car
import Core.Engine.Vehicle.CarPowertrain
import Core.Engine.Vehicle.SceneVehicle
import Core.Engine.Geometry.SurfaceDispatch

namespace Forever
namespace Engine
namespace Runtime

open VehicleFeedback (World PhysicsItem FeedbackCallees)

/-! ### Context of one callback invocation -/

/-- Read-only data of one callback invocation. -/
structure Ctx where
  tuning : CarTuning
  materials : SceneVehicleMaterialContainer
  /-- the heap at callback entry, for tree reads. -/
  world : HmsWorld
  /-- `CorpusAt(0)->GetLocation()`. -/
  loc : Iso4
  /-- `HmsItem()->Solid()->Physical().Parameters().localCenterOfMass`. -/
  com : Vec3
  /-- `CMwCmdBufferCore::Current()->Timer().GetTickTime()` and `GetSchemePeriod()`. -/
  tick : UInt32
  period : UInt32
  /-- `CHmsItem::props.zombie`. -/
  zombie : Bool
  /-- `CSceneVehicle::MaterialRemapAt(id)` table. -/
  remap : Array UInt32 := #[]

/-! ### WheelCallees -/

namespace Wire

open VehicleWheels (Sim ExtCall ItemView ContactIn WheelCallees)

/-- A body mutation on the item of a `Sim` (the log keeps the call). -/
def bodyOp (s : Sim) (f : HmsDyna → HmsDyna) (e : ExtCall) : Sim :=
  match s.item.dyna with
  | none => { s with calls := s.calls.push e }
  | some d =>
    let d' := f d
    { s with item := { s.item with dyna := some d', linearSpeed := d'.getLocalLinearSpeed },
             calls := s.calls.push e }

/-- A car-level item effect (logged in the car, replayed on the body later). -/
def logOp (s : Sim) (e : ItemEffect) : Sim :=
  { s with car := { s.car with itemEffects := s.car.itemEffects.push e } }

/-- `CPlugPhysicalObject::SetInertiaMatrixBox(mass, size)`. -/
def setInertiaMatrixBox (p : PhysicalParams) (mass : B32) (size : Vec3) : PhysicalParams :=
  let scaledX := size.x * flit "2.0"
  let scaledY := size.y * flit "2.0"
  let scaledZ := flit "2.0" * size.z
  let inverseMass := f1 / mass
  let inverseMassScale := inverseMass * flit "12.0"
  let scaledZSq := scaledZ * scaledZ
  let scaledYSq := scaledY * scaledY
  let scaledXSq := scaledX * scaledX
  let ixx := inverseMassScale / (scaledYSq + scaledZSq)
  let iyy := inverseMassScale / (scaledZSq + scaledXSq)
  let izz := inverseMassScale / (scaledXSq + scaledYSq)
  { p with impulseInertia := Mat3.setDiagonal ixx iyy izz }

/-- `CPlugTree::GetThisToRootTransfo(out, 1, nullptr)`: the product of the local locations up the
    parent chain (`usesLocation` trees only contribute). -/
partial def thisToRoot (trees : Array TreeRec) (t : Nat) : Iso4 :=
  let tr := trees[t]!
  let own : Iso4 := if tr.usesLocation then tr.localIso else Iso4.setIdentity
  match (List.range trees.size).find? (fun p => trees[p]!.children.contains t) with
  | none => own
  | some p => Iso4.mult own (thisToRoot trees p)

/-- `WheelCallees`: `onBody` selects whether the item effects act on the body of the `Sim` (callbacks that
    carry the item) or are logged in the car (callbacks that only see the car). -/
def mkWheelCallees (ctx : Ctx) (onBody : Bool) : WheelCallees where
  hmsAddForce := fun s f p =>
    if onBody then bodyOp s (·.addLocalForceAtPoint f p) (.hmsAddForce f p)
    else logOp s (.forceAt f p)
  hmsAddForceCentral := fun s f =>
    if onBody then bodyOp s (·.addLocalForce f) (.hmsAddForceCentral f)
    else logOp s (.centralForce f)
  hmsAddTorque := fun s t =>
    if onBody then bodyOp s (·.addLocalTorque t) (.hmsAddTorque t)
    else logOp s (.torque t)
  hmsAddImpulse := fun s i => bodyOp s (·.addLocalImpulse i) (.hmsAddImpulse i)
  hmsSetLinearSpeed := fun s v => bodyOp s (·.setLocalLinearSpeed v) (.hmsSetLinearSpeed v)
  hmsSetAngularSpeed := fun s v => bodyOp s (·.setLocalAngularSpeed v) (.hmsSetAngularSpeed v)
  treeSetLocation := fun s t iso => { s with calls := s.calls.push (.treeSetLocation t iso) }
  treeUpdateBoundingBox := fun s t => { s with calls := s.calls.push (.treeUpdateBoundingBox t) }
  surfaceSetMaterialAt := fun s t i m => { s with calls := s.calls.push (.surfaceSetMaterialAt t i m) }
  buildWorldComToImpulsePoint := buildWorldComToImpulsePoint
  buildPointImpulseTorqueSeed := buildPointImpulseTorqueSeed
  scaleAndAddPointImpulseAngularDelta := scaleAndAddPointImpulseAngularDelta
  setWheelCount := fun c n => setWheelCount c n.toUInt32
  wheelStateReset := wheelStateReset
  -- the observer's `movedByUpdateSurface` flag is set by the callback bodies after the integration loop
  onWheelSurfaceUpdated := fun c _ => c
  -- start-only: the wheel surfaces are bound by `ReplayVehicleWheelSurfaces` (`SSurfaceHandler::Init`)
  plugFromSurfaceId := fun _ => none
  treeLocalIso := fun t => ctx.world.trees[t]!.localIso
  treeThisToRoot := fun t => thisToRoot ctx.world.trees t
  surfaceGeometryRollingRadius := fun t =>
    match ctx.world.trees[t]!.surface with
    | none => none
    | some s =>
      match s.geom with
      | none => none
      | some g =>
        match g.surf with
        | none => none
        | some gs => some (GmSurf.getRollingRadius gs f0)
  treeMaterialCount := fun t => (ctx.world.trees[t]!.surface).map (·.materials.size.toUInt32)
  materialAt := fun i => ctx.materials.materialAt i
  fakeContactImage := fun id =>
    match ctx.materials.fakeContactBitmaps[id.toNat]? with
    | some b =>
      if b.available then
        some { width := b.width, height := b.height,
               pixel := fun x y => b.pixels.get! (y * b.width + x) }
      else none
    | none => none
  setPhysicalComPos := fun p v => { p with localCenterOfMass := v }
  setPhysicalInertiaMatrixBox := setInertiaMatrixBox

/-- The solid parameters of an item with the feedback scale and fluid friction of its views. -/
def solidOf (i : PhysicsItem) : PhysicalParams :=
  let a := i.solidFeedbackScale
  let b := i.solidLinearFluidFriction
  { i.solid with vehicleContactFeedbackScale := a, linearFluidFriction := b }

/-- `CHmsCorpus::RefreshFromSolid()`'s parameter copy. -/
def dynaParamsOf (p : PhysicalParams) : HmsDynaParams :=
  { mass := p.mass
    bodyInertiaLike := p.impulseInertia
    linearDampingScale := p.linearFluidFriction
    angularDampingScale := p.physicalResponseCoefA
    maxStepDistance := p.physicalResponseCoefB
    forceScale := p.vehicleContactFeedbackScale
    localCenterOfMass := p.localCenterOfMass }

/-- `CSceneVehicleCar::AddVehicleForce(force, point)`'s car-side effect. -/
def accForce (c : CarState) (f : Vec3) : CarState :=
  { c with forceAccumulators := { c.forceAccumulators with
      force := ⟨c.forceAccumulators.force.x + f.x, f.y + c.forceAccumulators.force.y,
                f.z + c.forceAccumulators.force.z⟩ } }

/-- The `Sim` of a feedback `World` (the item as the wheel code reads it). -/
def simOfWorld (w : World) : Sim :=
  { car := w.car
    item := { solid := solidOf w.item
              collisionTree := w.item.collisionTree
              location := w.item.corpusLocation
              dyna := w.item.dyna
              linearSpeed := w.item.linearSpeed }
    calls := w.item.calls }

/-- Writes a `Sim` back into the `World` it came from. -/
def worldOfSim (w : World) (s : Sim) : World :=
  { car := s.car
    item := PhysicsItem.refresh
      { w.item with dyna := s.item.dyna, solid := s.item.solid,
                    solidFeedbackScale := s.item.solid.vehicleContactFeedbackScale,
                    solidLinearFluidFriction := s.item.solid.linearFluidFriction,
                    calls := s.calls } }

/-- Runs a wheel-code function on the item of a feedback `World`. -/
def viaSim (ctx : Ctx) (w : World) (f : WheelCallees → Sim → Sim) : World :=
  worldOfSim w (f (mkWheelCallees ctx true) (simOfWorld w))

/-- The `SimulationWheel`-only callees of `IntegrateVehicle`, closed over the car (the wheel functions
    read `gearedDrive` and `controls`, which do not change during the wheel loop). -/
def mkVehicleCallees (ctx : Ctx) (car : CarState) : VehicleCallees where
  wheelUpdateSpeedFromVehicleSpeed := fun w v dt =>
    let s : Sim := { car := { car with wheels := #[w] }, item := { solid := physicalParamsDefault } }
    (VehicleWheels.wheelUpdateSpeedFromVehicleSpeed s 0 v dt ctx.tuning).car.wheels[0]!
  wheelIntegrate := fun w dt =>
    let s : Sim := { car := { car with wheels := #[w], wheelSurfaceObserver := none },
                     item := { solid := physicalParamsDefault } }
    (VehicleWheels.wheelIntegrate (mkWheelCallees ctx true) s 0 dt ctx.tuning).car.wheels[0]!
  realTimeIntegrate := VehicleWheels.realTimeStateIntegrate
  -- the bounding box of the collision tree is refreshed after the callback (`TreeOps.updateBoundingBox`)
  refreshCollisionTree := fun c => c

/-- `CSceneVehicle::WaterSplash(localSpeed)` on the car (a live vehicle; zombies are not simulated). -/
def waterSplash (c : CarState) (localSpeed : Vec3) : CarState :=
  let slot := c.vehicle.vehicleEvents[VehicleEvent.waterSplash.index]!
  let bumped : EventSlot := { slot with value := slot.value + 1 }
  let evs := c.vehicle.vehicleEvents.set! VehicleEvent.waterSplash.index bumped
  { c with vehicle := { c.vehicle with
      vehicleEvents := evs,
      water := { c.vehicle.water with splashLocalSpeed := localSpeed, splashPending := true } } }

/-- `CSceneVehicle::MaterialRemapAt(id)`. -/
def materialRemapAt (c : CarState) (id : UInt32) : UInt32 := c.vehicle.materialRemap.getD id.toNat 0

/-- `CSceneVehicle::VehicleStateComputeBlendVal()` (live vehicles; `commandBuffer` = tick, period). -/
def computeBlendVal (ctx : Ctx) (c : CarState) : B32 × CarState :=
  let sv := c.vehicle
  let tick0 := ctx.tick
  let tick := if sv.networked then (if tick0 > sv.predictionDelayTicks then tick0 - sv.predictionDelayTicks else 0)
              else tick0
  let period := ctx.period
  let blend :=
    if ctx.zombie then
      match sv.stateSampleWindow with
      | none => f0
      | some w =>
        if w.previousTick == w.currentTick then f0
        else if tick ≤ w.previousTick then f0
        else if tick ≥ w.currentTick then f1
        else fromU32 (tick - w.previousTick) / fromU32 (w.currentTick - w.previousTick)
    else
      if period == 0 || tick % period == 0 then f1 else fromU32 (tick % period) / fromU32 period
  let r := if blend.lt f0 then f0 else if blend.gt f1 then f1 else blend
  (r, c)

/-- `CSceneVehicle::VehicleReset()` (base part): the pending splash is cleared. -/
def baseVehicleReset (c : CarState) : CarState :=
  { c with vehicle := { c.vehicle with water := { c.vehicle.water with splashPending := false } } }

/-- `CSceneVehicle::CaptureRuntimeClone()` / `RestoreRuntimeClone(clone)` (the mobil part of the clone
    is the car's `mobil` flags, handled by the car). -/
def captureVehicleRuntimeClone (v : SceneVehicle) : SceneVehicleRuntimeClone :=
  { updateAsync := v.updateAsync, networked := v.networked, predictionDelayTicks := v.predictionDelayTicks,
    stateSampleWindow := v.stateSampleWindow, asyncPeriodSeconds := v.asyncPeriodSeconds,
    vehicleEvents := v.vehicleEvents, water := v.water }

def restoreVehicleRuntimeClone (v : SceneVehicle) (c : SceneVehicleRuntimeClone) : SceneVehicle :=
  { v with updateAsync := c.updateAsync, networked := c.networked, predictionDelayTicks := c.predictionDelayTicks,
           stateSampleWindow := c.stateSampleWindow, asyncPeriodSeconds := c.asyncPeriodSeconds,
           vehicleEvents := c.vehicleEvents, water := c.water }

/-- `CSceneVehicleCar::RefreshCollisionTree` etc. are above; this is `CarEnv`. -/
def mkCarEnv (ctx : Ctx) (hasFirstDyna : Bool) : CarEnv :=
  { bodyCenter := ctx.com, activeTuning := some ctx.tuning, hasFirstDyna := hasFirstDyna, hasSolid := true }

/-- `CarCallees` without the force pipeline: item effects are logged. `computeForces` and
    `afterContacts` are completed in `mkCarCallees` (item-less versions: the item-backed ones are the
    callback bodies). -/
def mkCarCalleesBase (ctx : Ctx) : CarCallees where
  addVehicleCentralForce := fun c f => accForce { c with itemEffects := c.itemEffects.push (.centralForce f) } f
  addVehicleTorque := fun c t => { c with itemEffects := c.itemEffects.push (.torque t) }
  wheelAddForceToVehicle := fun c i _ =>
    let s : Sim := { car := c, item := { solid := physicalParamsDefault } }
    let wcb := mkWheelCallees ctx false
    let s' := VehicleWheels.wheelAddForceToVehicle wcb s i ctx.tuning
    s'.car
  wheelReset := fun w =>
    let s : Sim := { car := { wheels := #[w] }, item := { solid := physicalParamsDefault } }
    (VehicleWheels.wheelReset (mkWheelCallees ctx true) s 0 ctx.tuning).car.wheels[0]!
  materialRemapAt := fun i => ctx.remap.getD i.toNat 0
  materialAt := fun i => ctx.materials.materialAt i
  vehicleStateReset := fun _ => VehicleState.reset
  vehicleStateSet := VehicleState.set
  vehicleStateSetBlend := VehicleState.setBlend
  vehicleStateComputeBlendVal := computeBlendVal ctx
  vehicleEventValue := fun e => (default : SceneVehicle).vehicleEvents[e.index]!.value
  rouletteCurrentBoostFactor := VehicleWheels.getRouletteCurrentBoostFactor
  computeForces := fun c _ => c
  afterContacts := fun c => c
  baseVehicleUpdateAsync := fun c => c
  baseOnEnterScene := fun c => c
  updateParamsFromTuning := fun c =>
    let s : Sim := { car := c, item := { solid := physicalParamsDefault } }
    (VehicleWheels.updateParamsFromTuning (mkWheelCallees ctx true) s ctx.tuning).car
  baseVehicleReset := baseVehicleReset
  captureVehicleRuntimeClone := captureVehicleRuntimeClone
  restoreVehicleRuntimeClone := restoreVehicleRuntimeClone
  -- `ReplayVehicleWheelSurfaces::PreservesVehicleDynamics()` returns true (replay_vehicle_wheel_surfaces.h)
  observerPreservesDynamics := fun _ => true
  detachPhysicsItem := fun c => { c with mobil := { c.mobil with attachedPhysicsItem := none } }

/-- `FeedbackCallees`. -/
def mkFeedbackCalleesNoModel (ctx : Ctx) : FeedbackCallees where
  isGroundContact := VehicleWheels.isGroundContact
  isAllWheelGroundContactId := VehicleWheels.isAllWheelGroundContactId
  isGroundContactId := VehicleWheels.isGroundContactId
  addVehicleCentralForce := fun w f => viaSim ctx w fun wcb s => VehicleWheels.addVehicleCentralForce wcb s f
  addVehicleTorque := fun w t => viaSim ctx w fun wcb s => VehicleWheels.addVehicleTorque wcb s t
  addVehicleImpulse := fun w i => viaSim ctx w fun wcb s => VehicleWheels.addVehicleImpulseCentral wcb s i
  setVehicleLinearSpeed := fun w v => viaSim ctx w fun wcb s => VehicleWheels.setVehicleLinearSpeed wcb s v
  setVehicleAngularSpeed := fun w v => viaSim ctx w fun wcb s => VehicleWheels.setVehicleAngularSpeed wcb s v
  createFakeContacts := fun w => viaSim ctx w fun wcb s => VehicleWheels.createFakeContacts wcb s ctx.tuning
  integrateVehicle := fun w dt =>
    let restRotations := w.car.wheels.map (·.surfaceHandler.restIso.rotation)
    let vcb := mkVehicleCallees ctx w.car
    let car' := integrateVehicle ctx.tuning w.car w.item.linearSpeed dt restRotations vcb
    { w with car := car' }
  otherVehicleForces := fun w => w
  computeForcesModel := fun _ t w req => (w, t, req)
  refreshCorpusesFromSolid := fun w =>
    let solid : PhysicalParams := solidOf w.item
    let p : HmsDynaParams := dynaParamsOf solid
    let dyna' := w.item.dyna.map fun d => { d with dynaParams := p }
    { w with item := PhysicsItem.refresh { w.item with solid := solid, dyna := dyna' } }
  waterZone := fun _ => none
  waterSplash := waterSplash
  vehicleEventValue := fun c e => c.vehicle.vehicleEvents[e.index]!.value
  materialAt := fun c m => ctx.materials.materialAt (materialRemapAt c m.toUInt32)
  surfaceCurrentPoint := fun h => h.currentIso.translation
  clearContactCarryStamp := clearContactCarryStamp
  rouletteValue01 := VehicleWheels.getRouletteValue01
  rouletteBoostFactorFromValue01 := VehicleWheels.getRouletteBoostFactorFromValue01

/-- `LegacyCallees`. -/
def mkLegacyCallees (ctx : Ctx) : Legacy.LegacyCallees where
  wheelGetCount := VehicleWheels.wheelGetCount
  bodyCenterOfMass := fun _ => ctx.com
  tickTime := fun _ => ctx.tick
  getWheelMaterial := fun c i => (getWheelMaterial (mkCarCalleesBase ctx) c.wheels[i]!).blendableVals
  wheelAddForceToVehicle := fun c i f => (mkCarCalleesBase ctx).wheelAddForceToVehicle c i f
  addVehicleCentralForce := fun c f => (mkCarCalleesBase ctx).addVehicleCentralForce c f
  addVehicleTorque := fun c t => (mkCarCalleesBase ctx).addVehicleTorque c t
  addVehicleForce := fun c f p => accForce { c with itemEffects := c.itemEffects.push (.forceAt f p) } f
  applyWaterForces := fun c f =>
    let fcb := mkFeedbackCalleesNoModel ctx
    let (w', b) := VehicleFeedback.applyWaterForces fcb ctx.tuning
      { car := c, item := { corpusLocation := ctx.loc } } f
    (w'.car, if b then 1 else 0)
  markAllWheelsSlipping := markAllWheelsSlipping
  canApplyDirtSlideForces := fun c => (c, canApplyDirtSlideForces c)
  buildDirtSlideForces := fun t c ls us =>
    let r := buildDirtSlideForces t c ls us
    (c, { front := r.front, rear := r.rear })
  computeSlipAccelerationBlend := fun t c tick lim req => (c, computeSlipAccelerationBlend t c tick lim req)
  burnoutSideForceFade := fun t c tick => (c, burnoutSideForceFade t c tick)
  tryEnterForwardBurnout := fun t c ls yaw frameY tick hasGround =>
    tryEnterForwardBurnout t c (mkCarEnv ctx true) ls yaw frameY tick hasGround
  updateGearDirection := fun c ls => updateGearDirection ctx.tuning c ls
  advanceBurnoutPhases := fun t c tick => let (slip, c') := advanceBurnoutPhases t c tick; (c', slip)
  captureBurnoutReferenceFrame := fun c => captureBurnoutReferenceFrame c ctx.loc
  allWheelsContactMaterial := fun c id => (c, allWheelsContactMaterial c id)
  applyCircularBurnoutForces := fun t c cf ls as yaw hasGround water =>
    applyCircularBurnoutForces (mkCarCalleesBase ctx) t c ctx.com cf ls as yaw (hasGround != 0) water
  computeGearedWheelSideForce := fun t c i mv ls as ramp _dt =>
    let (r, c') := computeGearedWheelSideForce (mkCarCalleesBase ctx) t c c.wheels[i]! mv ls as ramp
    (c', { force := r.force, sideLimit := r.sideLimit, sideRequested := r.sideRequested, slipped := r.slipped })
  updateSlipMemory := updateSlipMemory
  computeOpposingLongitudinalForce := fun t c mv ls drive frameY tick flag =>
    let ((force, slipped), c') := computeOpposingLongitudinalForce (mkCarCalleesBase ctx) t c mv ls drive frameY tick flag
    (c', { force := force, slipped := slipped })
  computeGearedDriveForce := fun t c mv ls tick water mix => (c, computeGearedDriveForce t c mv ls tick water mix)
  gearedSteerAssistRamp := gearedSteerAssistRamp

/-- `ComputeForcesModel3..6`, then the replay of the logged item effects on the body. -/
def runModel (ctx : Ctx) (model : Nat) (t : CarTuning) (w : World) (req : LegacyForceRequest) :
    World × CarTuning × LegacyForceRequest :=
  let cs := mkLegacyCallees ctx
  let c0 : Legacy.LegacyCtx := { car := { w.car with itemEffects := #[] }, tuning := t, req := req }
  let c1 :=
    match model with
    | 4 => Legacy.computeForcesModel4 cs c0
    | 5 => Legacy.computeForcesModel5 cs c0
    | 6 => Legacy.computeForcesModel6 cs c0
    | _ => Legacy.computeForcesModel3 cs c0
  let effects := c1.car.itemEffects
  let item := effects.foldl (fun (i : PhysicsItem) e =>
    match e with
    | .centralForce f => i.mapDyna (·.addLocalForce f)
    | .torque tq => i.mapDyna (·.addLocalTorque tq)
    | .forceAt f p => i.mapDyna (·.addLocalForceAtPoint f p)) w.item
  ({ car := { c1.car with itemEffects := #[] }, item := item }, c1.tuning, c1.req)

/-- `FeedbackCallees`. -/
def mkFeedbackCallees (ctx : Ctx) : FeedbackCallees :=
  { mkFeedbackCalleesNoModel ctx with computeForcesModel := fun model t w req => runModel ctx model t w req }

/-- `CarCallees` (the force pipeline entries are the item-less versions). -/
def mkCarCallees (ctx : Ctx) : CarCallees :=
  { mkCarCalleesBase ctx with
    computeForces := fun c dt =>
      (VehicleFeedback.computeForces (mkFeedbackCallees ctx) ctx.tuning {} {} { car := c, item := {} } dt ctx.tick).1.car
    afterContacts := fun c => VehicleFeedback.afterContacts (mkFeedbackCallees ctx) { car := c, item := {} } }


/-! ### Callback bodies -/

/-- `HmsCorpus::GetLocation()` without its scratch write (the pose of the write state). -/
def corpusPose (cr : CorpusRec) : Iso4 :=
  match cr.dyna with
  | some d => Iso4.set d.writeState.rotation d.writeState.position
  | none => cr.localIso

/-- The context of a callback of the vehicle (`loc` given by the caller). -/
def mkCtx (s : SimState) (loc : Iso4) : WM Ctx := do
  let w ← get
  let solid := w.solids[s.body.solid]!
  let it := w.items[s.body.item]!
  return { tuning := s.tuning, materials := s.materials, world := w, loc := loc,
           com := solid.localCenterOfMass, tick := s.pw.tickTimeMs, period := s.pw.schemePeriod,
           zombie := it.props.zombie, remap := s.car.vehicle.materialRemap }

/-- The feedback `World` of the vehicle: the car and the body of corpus 0 (`HmsItem()`). -/
def mkWorld (s : SimState) (loc : Iso4) : WM World := do
  let w ← get
  let cr := w.corpuses[s.body.corpus]!
  let solid := w.solids[s.body.solid]!
  let item : PhysicsItem := PhysicsItem.refresh
    { corpusLocalLocation := cr.localIso, corpusLocation := loc,
      solidFeedbackScale := solid.vehicleContactFeedbackScale,
      solidLinearFluidFriction := solid.linearFluidFriction,
      dyna := cr.dyna, solid := solid, collisionTree := s.body.collisionTree }
  return { car := s.car, item := item }

/-- Writes the body and the solid parameters of a feedback `World` back into the heap. -/
def commitItem (s : SimState) (item : PhysicsItem) : WM Unit := do
  modifyCorpus s.body.corpus fun c => { c with dyna := item.dyna }
  modify fun w => { w with solids := w.solids.set! s.body.solid (solidOf item) }
  TreeOps.applyCalls item.calls

/-- `CSceneVehicleCar::HmsComputeForces(dt)` on the vehicle mobil's item. -/
def vehicleCompute (s : SimState) (dt : B32) : WM Unit := do
  let c := s.car
  let early := c.integration.speedBlocked || c.integration.speedBlockedSecondary ||
    c.vehicle.water.boxLocal.halfExtents.x.lt f0
  let integrateWheels := !early && c.integration.integrateWheels
  let modelPath := integrateWheels && !c.integration.zeroHorizontalSpeed
  let cr0 ← getCorpus s.body.corpus
  let loc ← if modelPath then CHmsCorpus.getLocation s.body.corpus else pure (corpusPose cr0)
  let ctx ← mkCtx s loc
  let w0 ← mkWorld s loc
  let ramp0 := s.vstruct.feedbackRamp0Curve.getD {}
  let ramp1 := s.vstruct.feedbackRamp1Curve.getD {}
  let (w1, t1) := VehicleFeedback.computeForces (mkFeedbackCallees ctx) s.tuning ramp0 ramp1 w0 dt ctx.tick
  commitItem s w1.item
  -- effects of the pure powertrain callbacks (see the header): wheel trees, then the root box
  if integrateWheels then
    for wheel in w1.car.wheels do
      match wheel.surfaceHandler.tree with
      | some t => TreeOps.setLocation t wheel.surfaceHandler.currentIso
      | none => pure ()
  if !early then
    match s.body.collisionTree with
    | some t => let _ ← TreeOps.updateBoundingBox t
    | none => pure ()
  let moved :=
    if integrateWheels && c.wheelSurfaceObserver.isSome then
      s.wheelSurfaces.movedByUpdateSurface.map fun _ => true
    else s.wheelSurfaces.movedByUpdateSurface
  -- uberbug-model observations of the car code go to the world log, in execution order
  modify fun w => { w with uberLog := w.uberLog ++ w1.car.uberEvents }
  setExt { s with car := { w1.car with uberEvents := #[] }, tuning := t1,
                  wheelSurfaces := { s.wheelSurfaces with movedByUpdateSurface := moved } }

/-- `CSceneVehicleCar::HmsAfterContacts()`. -/
def vehicleAfter (s : SimState) : WM Unit := do
  let loc := corpusPose (← getCorpus s.body.corpus)
  let ctx ← mkCtx s loc
  let w0 ← mkWorld s loc
  let car' := VehicleFeedback.afterContacts (mkFeedbackCallees ctx) w0
  setExt { s with car := car' }

/-- `CSceneVehicleCar::AbsorbContact(contact)`: the contact after the call. -/
def vehicleAbsorb (s : SimState) (contact : PhysContact) : WM PhysContact := do
  let p := contact
  -- the wheel path reads the locations of both corpora (`GetLocation()` writes `queriedLocation`)
  let wheelIndex := VehicleWheels.getWheelFromSurfaceTree s.car p.contactTree
  let wheelPath := !(p.peerMaterial == VehicleWheels.surfaceMaterialWater ||
    p.peerMaterial == VehicleWheels.surfaceMaterialGolfBall) && wheelIndex != VehicleWheels.wheelNotFound
  let cr0 ← getCorpus s.body.corpus
  let loc ← if wheelPath && p.peer.isSome then CHmsCorpus.getLocation s.body.corpus else pure (corpusPose cr0)
  let (peerLocation, peerId) ← match p.peer with
    | some pc =>
      let loc' ← CHmsCorpus.getLocation pc
      pure (loc', ({ value := (← getCorpus pc).collisionId } : HmsCorpusId))
    | none => pure (zeroIso4, ({} : HmsCorpusId))
  let ctx ← mkCtx s loc
  let w0 ← mkWorld s loc
  let sim := simOfWorld w0
  let cin : VehicleWheels.ContactIn := { phys := p, peerLocation := peerLocation, peerId := peerId }
  let (sim', cin') := VehicleWheels.absorbContact (mkWheelCallees ctx true) sim cin s.tuning
  let w1 := worldOfSim w0 sim'
  commitItem s w1.item
  setExt { s with car := w1.car }
  return cin'.phys

/-- The callback bodies of the vehicle mobil; `triggerAbsorb m item contact` is the AbsorbContact of a
    checkpoint trigger mobil `m` (`CGameCtnReplayCheckpointMobil::AbsorbContact`). -/
def mkHooks (triggerAbsorb : SimState → Nat → Nat → PhysContact → WM PhysContact) : CbHooks where
  compute := fun cb _item dt => do
    let some s ← getExt | return
    if cb == bindingId s.body.vehicleMobil 0 then vehicleCompute s dt
  after := fun cb _item => do
    let some s ← getExt | return
    if cb == bindingId s.body.vehicleMobil 1 then vehicleAfter s
  absorb := fun cb item contact => do
    let some s ← getExt | return contact
    if cb == bindingId s.body.vehicleMobil 2 then vehicleAbsorb s contact
    else triggerAbsorb s (cb / 3) item contact

end Wire

end Runtime
end Engine
end Forever
