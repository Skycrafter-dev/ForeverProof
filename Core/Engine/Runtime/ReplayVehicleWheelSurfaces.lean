/-
  Port of ForeverValidator `simulation/runtime/replay_vehicle_wheel_surfaces.cpp`:
  `ReplayVehicleWheelSurfaces`, the observer that owns one local tree per wheel and binds the
  wheel surface handlers to the collision model's wheel shapes.

  State: `WheelSurfaces` (Types.lean): `movedByUpdateSurface[i]` and the owned local tree id
  (`localTrees[i]`, present where `localTreePresent[i]`) per binding; `wheelBindings.size()` is
  `movedByUpdateSurface.size`. The wheel trees are in `heap.hms.trees`. Each function takes the
  car (the wheels' surface handlers are in `CarState.wheels`) and returns the new `WheelSurfaces`
  and car; tree writes are `WM` actions on the heap.

  `wheel` pointers of the C++ are wheel indices here. `OnWheelSurfaceUpdated(car, wheel)` is
  `markWheelSurfaceUpdated` for that wheel index.

  Also defined here, from `engine/game/replay_vehicle_wheel_definition.h`, the part of the wheel
  definition that the build reads: `VehicleWheelDefinition`, `VehicleWheelSetDefinition`.

  `RuntimeClone` (the flags) is a value copy of `WheelSurfaces`; `restoreRuntimeClone` is only the
  tree-location effect of `RestoreRuntimeClone` (each wheel's bound tree is placed at the wheel's
  current pose).
-/
import Core.Engine.Runtime.ReplayVehicleCollisionModel

namespace Forever
namespace Engine
namespace Runtime

/-- `VehicleWheelDefinition` (the fields read by the replay runtime). -/
structure VehicleWheelDefinition where
  surfaceId : Option UInt32 := none
  killsLateralSpeedOnContact : Bool := false
  axle : VehicleWheelAxle := .rear
  rollingRadius : B32 := f0
  forceApplicationPoint : Vec3 := Vec3.zero
  initialSurfacePoint : Vec3 := Vec3.zero
  restSurfacePose : Iso4 := zeroIso4
  collisionRole : VehicleCollisionRole := .bodyMain
  deriving Inhabited

/-- `VehicleWheelSetDefinition` (`wheels` in canonical order: front-left, front-right,
    rear-right, rear-left). -/
structure VehicleWheelSetDefinition where
  wheels : Array VehicleWheelDefinition := #[]
  restDamperAbsorb : B32 := f0
  deriving Inhabited

namespace ReplayVehicleWheelSurfaces

/-- `wheelBindings.size()`. -/
def bindingCount (ws : WheelSurfaces) : Nat := ws.movedByUpdateSurface.size

/-- `SanitizeWheelBorrowedPointers(car)`: every wheel unbinds its tree and clears its peer. -/
def sanitizeWheelBorrowedPointers (car : CarState) : CarState :=
  { car with wheels := car.wheels.map fun w =>
    { w with surfaceHandler := { w.surfaceHandler with tree := none },
             realTimeState := { w.realTimeState with peerCorpusId := {} } } }

/-- `Reset(car)`: sanitizes the wheels (when a car is given) and clears the bindings. -/
def reset (car : Option CarState) : WheelSurfaces × Option CarState :=
  ({}, car.map sanitizeWheelBorrowedPointers)

/-- `MarkWheelSurfaceUpdated(car, wheel)` / `OnWheelSurfaceUpdated(car, wheel)` for the wheel at
    `wheelIndex` (`wheel` is found by address in the C++; a wheel not of the car is ignored). -/
def markWheelSurfaceUpdated (ws : WheelSurfaces) (car : CarState) (wheelIndex : Nat) : WheelSurfaces :=
  if wheelIndex < car.wheels.size && wheelIndex < bindingCount ws then
    { ws with movedByUpdateSurface := ws.movedByUpdateSurface.set! wheelIndex true }
  else ws

/-- `EnsureBinding(wheelIndex)`: grows the bindings (new ones empty), then creates the owned local
    tree if absent (flags: invisible, not pickable, no shadows, not rooted, not dirty). -/
def ensureBinding (ws : WheelSurfaces) (wheelIndex : Nat) : WM WheelSurfaces := do
  let requiredSize := wheelIndex + 1
  let ws1 : WheelSurfaces :=
    if bindingCount ws < requiredSize then
      { movedByUpdateSurface :=
          ws.movedByUpdateSurface ++ Array.replicate (requiredSize - bindingCount ws) false
        localTrees := ws.localTrees ++ Array.replicate (requiredSize - ws.localTrees.size) 0
        localTreePresent :=
          ws.localTreePresent ++ Array.replicate (requiredSize - ws.localTreePresent.size) false }
    else ws
  if ws1.localTreePresent[wheelIndex]! then return ws1
  let tree ← treeCreate false false
  return { ws1 with localTrees := ws1.localTrees.set! wheelIndex tree,
                    localTreePresent := ws1.localTreePresent.set! wheelIndex true }

/-- `LocalTree(wheelIndex)`: the owned local tree of a binding, null without binding. -/
def localTree (ws : WheelSurfaces) (wheelIndex : Nat) : Option Nat :=
  if wheelIndex < bindingCount ws && ws.localTreePresent[wheelIndex]! then
    some ws.localTrees[wheelIndex]!
  else none

/-- `BeginWheelFromReplayState(wheelIndex, wheel)`. -/
def beginWheelFromReplayState (ws : WheelSurfaces) (car : CarState) (wheelIndex : Nat) :
    WM (WheelSurfaces × CarState) := do
  let ws1 ← ensureBinding ws wheelIndex
  let w := car.wheels[wheelIndex]!
  let tree := (localTree ws1 wheelIndex).get!
  treeSetLocation tree w.surfaceHandler.currentIso
  return (ws1, car.setWheel wheelIndex { w with surfaceHandler := { w.surfaceHandler with tree := some tree } })

/-- `UpdateLocalIsoFromWheel(wheelIndex, wheel)`. -/
def updateLocalIsoFromWheel (ws : WheelSurfaces) (car : CarState) (wheelIndex : Nat) : WM Unit := do
  match localTree ws wheelIndex with
  | some tree => treeSetLocation tree (car.wheels[wheelIndex]!).surfaceHandler.currentIso
  | none => pure ()

/-- `UseLocalHandlerTree(wheelIndex, wheel)`. -/
def useLocalHandlerTree (ws : WheelSurfaces) (car : CarState) (wheelIndex : Nat) : CarState :=
  match localTree ws wheelIndex with
  | some tree =>
    let w := car.wheels[wheelIndex]!
    car.setWheel wheelIndex { w with surfaceHandler := { w.surfaceHandler with tree := some tree } }
  | none => car

/-- `BindWheelToSourceTree(wheelIndex, tree, wheel)`. -/
def bindWheelToSourceTree (ws : WheelSurfaces) (car : CarState) (wheelIndex : Nat) (tree : Nat) :
    WM CarState := do
  if wheelIndex ≥ bindingCount ws then return car
  let w := car.wheels[wheelIndex]!
  let car1 := car.setWheel wheelIndex { w with surfaceHandler := { w.surfaceHandler with tree := some tree } }
  updateLocalIsoFromWheel ws car1 wheelIndex
  return car1

/-- `ShouldPreserveBoundWheelRestBox(wheelIndex)`. -/
def shouldPreserveBoundWheelRestBox (ws : WheelSurfaces) (wheelIndex : Nat) : Bool :=
  wheelIndex < bindingCount ws && !(ws.movedByUpdateSurface[wheelIndex]!)

/-- `SetBoundSourceTreeLocation(tree, iso)`. -/
def setBoundSourceTreeLocation (tree : Nat) (iso : Iso4) : WM Unit := treeSetLocation tree iso

/-- `PreserveBoundWheelSurfaceRestBox(tree, wheel)`: `bounds = tree->Box(); bounds.center =
    wheel->forceApplicationPoint; tree->SetTreeBounds(bounds)`. -/
def preserveBoundWheelSurfaceRestBox (tree : Nat) (w : SimulationWheel) : WM Unit := do
  let bounds := ((← get).trees[tree]!).box
  treeSetTreeBounds tree { bounds with center := w.forceApplicationPoint }

/-- `BindCollisionShapes(collisionModel, wheelDefinitions, car)`. -/
def bindCollisionShapes (ws : WheelSurfaces) (collisionModel : ReplayVehicleCollisionModel)
    (wheelDefinitions : VehicleWheelSetDefinition) (car : CarState) : WM CarState := do
  let mut car := car
  for wheelIndex in [0:car.wheels.size] do
    let w := car.wheels[wheelIndex]!
    if wheelIndex ≥ wheelDefinitions.wheels.size then
      car := useLocalHandlerTree ws car wheelIndex
      continue
    let definition := wheelDefinitions.wheels[wheelIndex]!
    match collisionModel.shape definition.collisionRole with
    | none =>
      car := useLocalHandlerTree ws car wheelIndex
    | some tree =>
      setBoundSourceTreeLocation tree w.surfaceHandler.currentIso
      if shouldPreserveBoundWheelRestBox ws wheelIndex then
        preserveBoundWheelSurfaceRestBox tree w
      car ← bindWheelToSourceTree ws car wheelIndex tree
  return car

/-- `RestoreRuntimeClone(clone, car)`, the tree effect: each wheel's bound tree is set to the
    wheel's current pose (the flags are restored by the value copy of `WheelSurfaces`). -/
def restoreRuntimeClone (car : CarState) : WM Unit := do
  for wheelIndex in [0:car.wheels.size] do
    let w := car.wheels[wheelIndex]!
    match w.surfaceHandler.tree with
    | some tree => treeSetLocation tree w.surfaceHandler.currentIso
    | none => pure ()

/-- `CanRestoreRuntimeClone(clone, car)`. -/
def canRestoreRuntimeClone (ws clone : WheelSurfaces) (car : CarState) : Bool :=
  clone.movedByUpdateSurface.size == bindingCount ws &&
    clone.movedByUpdateSurface.size == car.wheels.size

end ReplayVehicleWheelSurfaces

end Runtime
end Engine
end Forever
