/-
  Data types of the replay runtime: the control tick (`simulation/control/replay_control_timeline.h`),
  the race state (`engine/game/trackmania_race.h`, `trackmania_player.h`), the checkpoint trigger
  table (`ReplayStaticCorpusCollection` / `CGameCtnReplayCheckpointTrigger`), and `SimState`,
  everything one `ReplaySimulationRuntime` instance holds that changes or is read by a tick.

  Map loading is not translated: the static corpuses, trees and surfaces live in `heap.hms`, and the
  trigger table, environment force fields and vehicle definitions are inputs of `SimState`.
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.PlugSolid
import Core.Engine.Vehicle.Struct
import Core.Engine.Vehicle.Material
import Core.Engine.Runtime.ReplayPhysicsWorld
import Core.Engine.Runtime.ReplayFinishTimeEstimator

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayVehicleControlState`. -/
structure VehicleControlState where
  lowSpeedGateA : B32 := f0
  lowSpeedGateB : B32 := f0
  steering : B32 := f0
  deriving Inhabited

/-- `ReplayRaceTransitionActions` (stunt fields are not read by the race tick). -/
structure RaceTransitionActions where
  establishRaceSpawn : Bool := false
  suppressVehicleForceCallbacks : Bool := false
  enableRaceSimulation : Bool := false
  resetAtRaceStart : Bool := false
  enableStuntsSimulation : Bool := false
  finishRace : Bool := false
  stuntsTimeLimitMs : UInt32 := 0
  respawnAtCheckpointCount : UInt32 := 0
  deriving Inhabited

/-- `ReplayControlTick`. -/
structure TickInput where
  periodMs : UInt32 := 0
  timeMs : UInt32 := 0
  observe : Bool := false
  actions : RaceTransitionActions := {}
  controls : VehicleControlState := {}
  deriving Inhabited

/-- `ReplayRaceProgress`. -/
structure RaceProgress where
  installedTriggerCount : UInt32 := 0
  preparedEventCount : UInt32 := 0
  checkpointCount : UInt32 := 0
  finishCount : UInt32 := 0
  freewheelClearCount : UInt32 := 0
  lastBlockRole : UInt32 := 0
  lastPrepareTimeMs : UInt32 := 0
  lastAcceptedBlockId : UInt32 := 0
  lastContactBlockId : UInt32 := 0
  currentLapCheckpointCount : UInt32 := 0
  totalCheckpointEventCount : UInt32 := 0
  completedLapCount : UInt32 := 0
  requiredLapCount : UInt32 := 1
  requiredCheckpointCount : UInt32 := 0
  raceCompleted : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- `ReplayAcceptedCheckpointEvent`. -/
structure AcceptedCheckpointEvent where
  checkpointSlot : UInt32 := 0
  checkpointIndex : UInt32 := 0
  lap : UInt64 := 1
  eventIndex : UInt64 := 0
  finish : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- `BlockRaceRole` (u32): StartLine 0, FinishLine 1, Checkpoint 2, None 3, StartFinishLine 4. -/
abbrev BlockRaceRole := UInt32

/-- `EChallengePlayMode` as a number (`Shortcut` is the value compared in `OnFinishLine`). -/
structure PlayMode where
  isShortcut : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- `CTrackManiaRace` (the members the race tick reads and writes; stunt members are not ported).
    `player*` are `CTrackManiaPlayerInfo` (`previousSpawnIso_`, `currentSpawnIso_`, `preparedEvent_`). -/
structure RaceState where
  playerPreviousSpawn : Iso4 := zeroIso4
  playerCurrentSpawn : Iso4 := zeroIso4
  playerEventPrepared : Bool := false
  checkpointSlotsPassed : Array UInt8 := #[]
  playerSpawnLocation : Option Iso4 := none
  lastAcceptedSpawnLocation : Option Iso4 := none
  currentSpawnLocationInitialized : Bool := false
  currentTransformCheckpointFreewheelClearEnabled : Bool := true
  preparedEventTimeMs : UInt32 := 0
  replayPlayMode : PlayMode := {}
  replayNbLaps : UInt32 := 1
  progress : RaceProgress := {}
  acceptedCheckpointEvents : Array AcceptedCheckpointEvent := #[]
  acceptedCheckpointEventCount : UInt64 := 0
  deriving Inhabited

/-- A checkpoint / finish trigger owner (`CGameCtnReplayCheckpointTrigger`): the scene mobil index
    that owns the trigger items (`heap.mobils[mobil]`, callback ids `bindingId mobil t`), the race
    identity of its block, and the `ReplayStaticCorpusCollection` lookups for that block. -/
structure CheckpointTrigger where
  mobil : Nat
  raceRole : BlockRaceRole
  respawnUsesCurrentTransform : Bool
  /-- `checkpointCourse->RaceBlockIdForCheckpointBlock(block)`. -/
  raceBlockId : UInt32
  /-- `checkpointCourse->CheckpointSlotForBlock(block)`. -/
  checkpointSlot : Option UInt32
  /-- `checkpointCourse->SpawnIsoForCheckpointBlock(block)`. -/
  spawnIso : Option Iso4
  deriving Inhabited

/-- The heap ids of the vehicle body (`ReplayVehicleBody`: dyna, item, corpus, solid) and the
    wheel collision trees owned by `ReplayVehicleWheelSurfaces` (`ownedLocalTree` per wheel). -/
structure VehicleBody where
  item : Nat
  corpus : Nat
  /-- index into `heap.hms.solids` (`CHmsItem::Solid()`). -/
  solid : Nat
  /-- `CHmsCorpus::Id()`. -/
  vehicleMobil : Nat := 0
  /-- the vehicle's `CPlugSolid::CollisionTree()` root tree id. -/
  collisionTree : Option Nat := none
  deriving Inhabited

/-- `ReplayVehicleWheelSurfaces`: `wheelBindings[i].movedByUpdateSurface`. -/
structure WheelSurfaces where
  movedByUpdateSurface : Array Bool := #[]
  /-- `wheelBindings[i].ownedLocalTree` heap tree ids (valid where `localTreePresent[i]`). -/
  localTrees : Array Nat := #[]
  /-- `wheelBindings[i].ownedLocalTree != nullptr` (a binding made by `EnsureBinding` for a
      higher index has no tree yet). Added by `ReplayVehicleWheelSurfaces.lean`. -/
  localTreePresent : Array Bool := #[]
  deriving Inhabited

/-- The finish-time capture members of `ReplaySimulationRuntime::State`
    (`captureFinishTransition`, `finishTransitionFound`, `finishBeforeSubstep`,
    `finishElapsedSeconds`, `finishSubstepStartSeconds`, `finishSubstepDurationSeconds`,
    `finishSubstepSnapshot`). The snapshot is a boxed `FinishSnapshot`
    (`ReplaySimulationRuntime.lean`: the object heap and the non-heap state at the
    `BeforeCollisionSubstep` call), boxed because `SimState` contains it. Added by
    `ReplaySimulationRuntime.lean`. -/
structure FinishCapture where
  captureFinishTransition : Bool := false
  finishTransitionFound : Bool := false
  finishBeforeSubstep : Bool := false
  finishElapsedSeconds : B64 := dlit "0.0"
  finishSubstepStartSeconds : B64 := dlit "0.0"
  finishSubstepDurationSeconds : B32 := f0
  finishSubstepSnapshot : Option Dynamic := none
  deriving Inhabited

/-- Everything a `ReplaySimulationRuntime` holds that a tick reads or writes, plus the map inputs.
    `heap.hms` is the object heap; `heap.mobils[body.vehicleMobil]` is the vehicle mobil. -/
structure SimState where
  heap : SceneHeap
  /-- `ReplayPhysicsWorld` (zone, scheme period, tick time). -/
  pw : PhysicsWorld
  car : CarState
  /-- the active tuning (`ReplayVehicleSimulation::tuning_`); curve interpolation state included. -/
  tuning : CarTuning
  /-- `vehicleStruct_` (feedback ramp curves, wheel definitions). -/
  vstruct : SceneVehicleStruct
  materials : SceneVehicleMaterialContainer
  body : VehicleBody
  wheelSurfaces : WheelSurfaces
  race : RaceState
  triggers : Array CheckpointTrigger := #[]
  /-- `ReplayEnvironment`: the zone damping coefficients and the force-field heap ids installed
      each tick by `InstallOnZone`. -/
  envLinearDamping : B32 := f1
  envAngularDamping : B32 := f1
  envFields : Array Nat := #[]
  firstStep : Bool := true
  stuntsEnabled : Bool := false
  finishTime : Option FinishTimeEstimate := none
  /-- Finish-time capture state (appended with a default by `ReplaySimulationRuntime.lean`). -/
  finish : FinishCapture := {}
  deriving Inhabited

end Runtime
end Engine
end Forever
