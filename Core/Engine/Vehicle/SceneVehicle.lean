/-
  Port of ForeverValidator `engine/scene/scene_vehicle.cpp` (`SSurfaceId`, `CSceneVehicle`, and
  `CSceneVehicle::SVehicleState`) over the scene heap of PlugSolid.lean.

  A vehicle `v` is the object index `v`: its `CSceneMobil` part is the mobil `v` (SceneMobil.lean)
  and its `CSceneVehicle` part is `vehicles[v]`.

  Parameters from outside the module:
  * `BuildVehicleMaterialsRemap` takes the bound material container itself (`materialContainer`
    holds its id; the caller resolves it).
  * `GetVehicleTuning` takes the resolver of the tuning container (`ActiveTuning()`).
  * `VehicleStateComputeBlendVal` takes the current command buffer's timer as
    `Option (tickTime, schemePeriod)` (none when `CMwCmdBufferCore::Current()` is null).

  Empty bodies (`VehicleInitFromSolid`, `VehicleUpdateAsync`, `UpdateParamsFromTuning`) are kept as
  no-ops.
-/
import Core.Engine.Vehicle.SceneMobil
import Core.Engine.Vehicle.Material
import Core.Engine.Geometry.SurfaceMaterial

namespace Forever
namespace Engine

/-! ### SSurfaceId (wraps a CMwId; `none` is the invalid id) -/

namespace SSurfaceId

/-- `SSurfaceId()` / `Reset()`: `SetInvalid()`. -/
def reset : Option UInt32 := none

/-- `operator=(VehicleWheelSurfaceId)`: the invalid enum value is an invalid id, any other value
    is the number id. -/
def assign (isInvalid : Bool) (surfaceId : UInt32) : Option UInt32 :=
  if isInvalid then none else some surfaceId

/-- `Id()`. -/
def id (s : Option UInt32) : Option UInt32 := s

end SSurfaceId

/-! ### CSceneVehicle::SVehicleState -/

/-- `BlendVehicleStateValue(from, to, blend)` (scene_vehicle.cpp): `from * (1 - blend) + to * blend`. -/
def blendVehicleStateValue (src dst blend : B32) : B32 :=
  src * (f1 - blend) + dst * blend

namespace VehicleState

/-- `VehicleStateReset()`: every member assigned its reset value (the identity corpus pose,
    event counters at 1). -/
def reset : VehicleState :=
  { forwardSpeed := f0, sideSpeed := f0, steeringControl := f0, lowSpeedGateA := f0,
    lowSpeedGateB := f0, turboActive := 0, turboProgressRatio := f0, wheelSpeedOverrideActive := 0,
    surfaceFeedbackAccumulator := f0, feedbackSideSpringValue := f0,
    feedbackForwardSpringValue := f0, feedbackRamp1 := f0, feedbackRamp0 := f0,
    corpusIso := identityIso4, vehicleEvent0Value := 1, waterSplashEventCounter := 1,
    localLinearSpeed := Vec3.zero, materialFeedbackSpeed := f0, materialFeedbackIntensity := f0 }

/-- `VehicleStateSet(rhs)`: the copy `*this = rhs`. -/
def set (_self rhs : VehicleState) : VehicleState := rhs

/-- `VehicleStateSetBlend(from, to, blend)`: every member is assigned; the counters and the
    turbo and wheel-override flags are taken from `to`. -/
def setBlend (_self src dst : VehicleState) (blend : B32) : VehicleState :=
  { forwardSpeed := blendVehicleStateValue src.forwardSpeed dst.forwardSpeed blend,
    sideSpeed := blendVehicleStateValue src.sideSpeed dst.sideSpeed blend,
    steeringControl := blendVehicleStateValue src.steeringControl dst.steeringControl blend,
    lowSpeedGateA := blendVehicleStateValue src.lowSpeedGateA dst.lowSpeedGateA blend,
    lowSpeedGateB := blendVehicleStateValue src.lowSpeedGateB dst.lowSpeedGateB blend,
    turboActive := dst.turboActive,
    turboProgressRatio := blendVehicleStateValue src.turboProgressRatio dst.turboProgressRatio blend,
    wheelSpeedOverrideActive := dst.wheelSpeedOverrideActive,
    surfaceFeedbackAccumulator :=
      blendVehicleStateValue src.surfaceFeedbackAccumulator dst.surfaceFeedbackAccumulator blend,
    feedbackSideSpringValue :=
      blendVehicleStateValue src.feedbackSideSpringValue dst.feedbackSideSpringValue blend,
    feedbackForwardSpringValue :=
      blendVehicleStateValue src.feedbackForwardSpringValue dst.feedbackForwardSpringValue blend,
    feedbackRamp1 := blendVehicleStateValue src.feedbackRamp1 dst.feedbackRamp1 blend,
    feedbackRamp0 := blendVehicleStateValue src.feedbackRamp0 dst.feedbackRamp0 blend,
    corpusIso := Iso4.setBlend src.corpusIso dst.corpusIso blend,
    vehicleEvent0Value := dst.vehicleEvent0Value,
    waterSplashEventCounter := dst.waterSplashEventCounter,
    localLinearSpeed :=
      ⟨blendVehicleStateValue src.localLinearSpeed.x dst.localLinearSpeed.x blend,
       blendVehicleStateValue src.localLinearSpeed.y dst.localLinearSpeed.y blend,
       blendVehicleStateValue src.localLinearSpeed.z dst.localLinearSpeed.z blend⟩,
    materialFeedbackSpeed :=
      blendVehicleStateValue src.materialFeedbackSpeed dst.materialFeedbackSpeed blend,
    materialFeedbackIntensity :=
      blendVehicleStateValue src.materialFeedbackIntensity dst.materialFeedbackIntensity blend }

end VehicleState

/-! ### CSceneVehicle -/

namespace VehicleEvent

/-- `EVehicleEvent` as the slot index (`EVehicleEvent_None = 0`, `EVehicleEvent_WaterSplash = 1`). -/
def index : VehicleEvent → Nat
  | .none => 0
  | .waterSplash => 1

end VehicleEvent

namespace CSceneVehicle

/-- `CSceneVehicle()`: the mobil part, then the event slots (already at their initializers). -/
def create : SM Nat := CSceneMobil.create

/-- `~CSceneVehicle()`: the base destructor. -/
def dtor (x : SceneExt) (v : Nat) : SM Unit := CSceneMobil.dtor x v

/-- `CaptureRuntimeClone()`. -/
def captureRuntimeClone (v : Nat) : SM SceneVehicleRuntimeClone := do
  let mob ← CSceneMobil.captureRuntimeClone v
  let sv ← vehicleAt v
  return { mobil := mob, vehicleEvents := sv.vehicleEvents, water := sv.water,
           updateAsync := sv.updateAsync, networked := sv.networked,
           predictionDelayTicks := sv.predictionDelayTicks,
           stateSampleWindow := sv.stateSampleWindow, asyncPeriodSeconds := sv.asyncPeriodSeconds }

/-- `RestoreRuntimeClone(clone)`: the mobil part first, then the vehicle members. -/
def restoreRuntimeClone (v : Nat) (clone : SceneVehicleRuntimeClone) : SM Unit := do
  CSceneMobil.restoreRuntimeClone v clone.mobil
  modifyVehicle v fun sv => { sv with
    vehicleEvents := clone.vehicleEvents, water := clone.water, updateAsync := clone.updateAsync,
    networked := clone.networked, predictionDelayTicks := clone.predictionDelayTicks,
    stateSampleWindow := clone.stateSampleWindow, asyncPeriodSeconds := clone.asyncPeriodSeconds }

/-- `TuningsSet(tunings)`. -/
def tuningsSet (v : Nat) (tunings : Option Nat) : SM Unit :=
  modifyVehicle v fun sv => { sv with tuningContainer := tunings }

/-- `BindMaterialContainer(container)`. -/
def bindMaterialContainer (v : Nat) (container : Nat) : SM Unit :=
  modifyVehicle v fun sv => { sv with materialContainer := some container }

/-- `ClearMaterialRemap()`. -/
def clearMaterialRemap (v : Nat) : SM Unit :=
  modifyVehicle v fun sv => { sv with materialRemap := #[] }

/-- `MaterialRemapAt(materialId)` (read). -/
def materialRemapAt (v : Nat) (materialId : Nat) : SM UInt32 := do
  return (← vehicleAt v).materialRemap[materialId]!

/-- `MaterialRemapAt(materialId) = index` (write). -/
def setMaterialRemapAt (v : Nat) (materialId : Nat) (index : UInt32) : SM Unit :=
  modifyVehicle v fun sv => { sv with materialRemap := sv.materialRemap.set! materialId index }

/-- `SetWaterBoxLocal(box)` / `WaterBoxLocal()`. -/
def setWaterBoxLocal (v : Nat) (box : BoxAligned) : SM Unit :=
  modifyVehicle v fun sv => { sv with water := { sv.water with boxLocal := box } }

def waterBoxLocal (v : Nat) : SM BoxAligned := do return (← vehicleAt v).water.boxLocal

/-- `VehicleEventValue(event)`. -/
def vehicleEventValue (v : Nat) (event : VehicleEvent) : SM UInt32 := do
  return (← vehicleAt v).vehicleEvents[event.index]!.value

/-- `WaterSplashPending()` / `WaterSplashLocalSpeed()`. -/
def waterSplashPending (v : Nat) : SM Bool := do return (← vehicleAt v).water.splashPending
def waterSplashLocalSpeed (v : Nat) : SM Vec3 := do return (← vehicleAt v).water.splashLocalSpeed

/-- `UpdateEvent(event, value)`: the first update only initializes the slot; later updates
    report whether the value changed (the comparison is on the full 64-bit value). -/
def updateEvent (v : Nat) (event : VehicleEvent) (value : UInt64) : SM Nat := do
  let sv ← vehicleAt v
  let slot := sv.vehicleEvents[event.index]!
  let newSlot : EventSlot :=
    if !slot.initialized then { initialized := true, value := value.toUInt32 }
    else { slot with value := value.toUInt32 }
  let changed : Nat := if !slot.initialized then 0 else if slot.value.toUInt64 == value then 0 else 1
  if slot.initialized && slot.value.toUInt64 == value then return 0
  modifyVehicle v fun y =>
    let evs := y.vehicleEvents.set! event.index newSlot
    { y with vehicleEvents := evs }
  return changed

/-- `WaterSplash(localSpeed)`: a live vehicle counts a splash; a zombie that is not visible
    ignores it; otherwise the splash is pending with its local speed. -/
def waterSplash (x : SceneExt) (v : Nat) (localSpeed : Vec3) : SM Unit := do
  let zombie ← CSceneMobil.isZombie v
  if !zombie then
    let sv ← vehicleAt v
    let slot := sv.vehicleEvents[VehicleEvent.waterSplash.index]!
    let bumped : EventSlot := { slot with value := slot.value + 1 }
    modifyVehicle v fun y =>
      let evs := y.vehicleEvents.set! VehicleEvent.waterSplash.index bumped
      { y with vehicleEvents := evs }
  else
    let visible ← CSceneMobil.getIsVisible x v
    if !visible then return
  modifyVehicle v fun y =>
    let w := { y.water with splashLocalSpeed := localSpeed, splashPending := true }
    { y with water := w }

/-- `BuildVehicleMaterialsRemap()`: the remap is indexed by the natural material id and holds
    the index of the last material of the container with that id (0 when none). -/
def buildVehicleMaterialsRemap (v : Nat) (container : Option SceneVehicleMaterialContainer) :
    SM Unit := do
  let initial := Array.replicate SurfaceMaterialId.count (0 : UInt32)
  match container with
  | none => modifyVehicle v fun y => { y with materialRemap := initial }
  | some c =>
    let mut remap := initial
    for i in [0:(SceneVehicleMaterialContainer.materialCount c).toNat] do
      let material := SceneVehicleMaterialContainer.materialAt c i.toUInt32
      if material.materialNaturalId.toNat < remap.size then
        remap := remap.set! material.materialNaturalId.toNat i.toUInt32
    modifyVehicle v fun y => { y with materialRemap := remap }

/-- `SetIsUpdateAsync(isUpdateAsync)`. -/
def setIsUpdateAsync (v : Nat) (isUpdateAsync : Bool) : SM Unit :=
  modifyVehicle v fun sv => { sv with updateAsync := isUpdateAsync }

/-- `VehicleIsNetworkedSet(isNetworked)`. -/
def vehicleIsNetworkedSet (v : Nat) (isNetworked : Bool) : SM Unit :=
  modifyVehicle v fun sv => { sv with networked := isNetworked }

/-- `VehicleStateComputeBlendVal()`: the blend between the two sampled states of a zombie, or
    the position in the scheme period of a live vehicle; clamped to `[0, 1]`. -/
def vehicleStateComputeBlendVal (v : Nat) (commandBuffer : Option (UInt64 × UInt64)) : SM B32 := do
  let some (tickTime, schemePeriod) := commandBuffer | return f0
  let sv ← vehicleAt v
  let mut tick := tickTime.toUInt32
  if sv.networked then
    tick := if tick > sv.predictionDelayTicks then tick - sv.predictionDelayTicks else 0
  let period := schemePeriod.toUInt32
  let blend ←
    if (← CSceneMobil.isZombie v) then
      pure (match sv.stateSampleWindow with
        | none => f0
        | some w =>
          if w.previousTick == w.currentTick then f0
          else if tick ≤ w.previousTick then f0
          else if tick ≥ w.currentTick then f1
          else fromU32 (tick - w.previousTick) / fromU32 (w.currentTick - w.previousTick))
    else
      pure (if period == 0 || tick % period == 0 then f1
            else fromU32 (tick % period) / fromU32 period)
  if blend.lt f0 then return f0
  if blend.gt f1 then return f1
  return blend

/-- `SetSolid(solid)`: the mobil's solid, then `VehicleInitFromSolid()` (empty). -/
def setSolid (x : SceneExt) (v : Nat) (solid : Option Nat) : SM Unit :=
  CSceneMobil.setSolid x v solid

/-- `OnEnterScene()`. -/
def onEnterScene (x : SceneExt) (v : Nat) : SM Unit := CSceneMobil.onEnterScene x v

/-- `VehicleReset()`: the mobil reset, then the pending splash is cleared. -/
def vehicleReset (v : Nat) : SM Unit := do
  CSceneMobil.vehicleReset v
  modifyVehicle v fun sv => { sv with water := { sv.water with splashPending := false } }

/-- `VehicleInitFromSolid()`, `VehicleUpdateAsync()`, `UpdateParamsFromTuning()`: empty. -/
def vehicleInitFromSolid (_v : Nat) : SM Unit := pure ()
def vehicleUpdateAsync (_v : Nat) : SM Unit := pure ()
def updateParamsFromTuning (_v : Nat) : SM Unit := pure ()

/-- `GetVehicleTuning()`: the active tuning of the tuning container, resolved by the caller. -/
def getVehicleTuning {α : Type} (v : Nat) (activeTuning : Option Nat → α) : SM α := do
  return activeTuning (← vehicleAt v).tuningContainer

/-- `WheelGetCount()`, `WheelIsSliding(i)`, `WheelGetContactMaterial(i)`,
    `WheelGetAsyncGroundContactPos(i)`: the base vehicle has no wheels. -/
def wheelGetCount : Nat := 0
def wheelIsSliding (_wheelIndex : Nat) : Bool := false
def wheelGetContactMaterial (_wheelIndex : Nat) : UInt16 := 0
def wheelGetAsyncGroundContactPos (_wheelIndex : Nat) : Vec3 := Vec3.zero

end CSceneVehicle

end Engine
end Forever
