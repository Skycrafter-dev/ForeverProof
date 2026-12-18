/-
  Port of ForeverValidator `engine/game/trackmania_race.cpp` (`CTrackManiaRace`, Reference path:
  every stunt function is skipped; `ConfigureReplayStuntsSimulation`, `UpdateStunts`,
  `SetReplayStuntSimulationState`, `ApplyReplayStuntRespawnPenalty` are no-ops while
  `stuntsEnabled` is false, which holds for every run of the proof).

  State: `RaceState` (the race members and the `CTrackManiaPlayer` fields) in `Types.lean`. The
  functions that touch more than the race (`ClearVehicleFreewheelState` reaches the car,
  `InternalPrepareEvent` reads the command buffer timer, `OnCheckpoint` / `OnFinishLine` read the
  checkpoint course) take and return the whole `SimState`.

  Boundaries (inputs, not translated):
  * `checkpointCourse` (`ReplayStaticCorpusCollection`, bound by map loading) is non-null for every
    run: its lookups `RaceBlockIdForCheckpointBlock`, `CheckpointSlotForBlock`,
    `SpawnIsoForCheckpointBlock` are the fields of `CheckpointTrigger` in `SimState.triggers`;
    `InstallRaceTriggerHooks` and `CheckpointCount` are the arguments of `prepareCheckpoints`.
  * A `CGameCtnBlock *` of a checkpoint is the `CheckpointTrigger` that owns its mobil
    (`GetBlockFromCheckpointMobil(mobil)` is the lookup by `CheckpointTrigger.mobil`); its
    `BlockInfoRef()` is non-null for every trigger (`PrepareOwner` always makes one).
  * `CMwCmdBufferCore::Current()->Timer().GetTickTime()` is `SimState.pw.tickTimeMs`.
  * `RecordAcceptedCheckpoint` throws when the event counter reaches `UINT64_MAX`: unreachable
    (one event per accepted checkpoint), not modelled.
  * `RuntimeClone` capture/restore is a value copy of `RaceState` (the clone has no other effect).
-/
import Core.Engine.Runtime.Ext
import Core.Engine.Vehicle.Car

namespace Forever
namespace Engine
namespace Runtime

/-- `BlockRaceRole::FinishLine`. -/
def blockRaceRoleFinishLine : BlockRaceRole := 1
/-- `BlockRaceRole::Checkpoint`. -/
def blockRaceRoleCheckpoint : BlockRaceRole := 2
/-- `BlockRaceRole::None`. -/
def blockRaceRoleNone : BlockRaceRole := 3
/-- `BlockRaceRole::StartFinishLine`. -/
def blockRaceRoleStartFinishLine : BlockRaceRole := 4

/-! ### CTrackManiaPlayerInfo (trackmania_player.cpp / .h) -/

namespace CTrackManiaPlayerInfo

/-- `SetSpawnLoc(spawnIso, updateHistory)`. -/
def setSpawnLoc (r : RaceState) (spawnIso : Iso4) (updateHistory : Int) : RaceState :=
  let r1 := if updateHistory != 0 then { r with playerPreviousSpawn := spawnIso } else r
  { r1 with playerCurrentSpawn := spawnIso }

/-- `SetPreviousSpawnLocation(spawnIso)`. -/
def setPreviousSpawnLocation (r : RaceState) (spawnIso : Iso4) : RaceState :=
  { r with playerPreviousSpawn := spawnIso }

/-- `MarkEventPrepared()`. -/
def markEventPrepared (r : RaceState) : RaceState := { r with playerEventPrepared := true }

end CTrackManiaPlayerInfo

namespace CTrackManiaRace

/-! ### Configuration -/

/-- `ResetValidationSession()`: `player`, the slots, the spawn locations, the progress and the
    accepted events are reset; `vehicle` and `checkpointCourse` become null (not modelled:
    both stay bound); the stunt configuration is disabled. -/
def resetValidationSession (r : RaceState) : RaceState :=
  let r1 : RaceState :=
    { r with
      playerPreviousSpawn := zeroIso4
      playerCurrentSpawn := zeroIso4
      playerEventPrepared := false
      checkpointSlotsPassed := #[]
      playerSpawnLocation := none
      lastAcceptedSpawnLocation := none
      currentSpawnLocationInitialized := false
      preparedEventTimeMs := 0
      progress := {}
      acceptedCheckpointEvents := #[]
      acceptedCheckpointEventCount := 0 }
  { r1 with progress := { r1.progress with requiredLapCount := r1.replayNbLaps } }

/-- `SetReplayChallengePlayMode(playMode)`. -/
def setReplayChallengePlayMode (r : RaceState) (playMode : PlayMode) : RaceState :=
  { r with replayPlayMode := playMode }

/-- `InitNbLapsAndCheckpoints(nbLaps)`: `nbLaps` is an `unsigned long`; it saturates at `u32` max. -/
def initNbLapsAndCheckpoints (r : RaceState) (nbLaps : Nat) : RaceState :=
  let laps : UInt32 := if nbLaps ≤ 4294967295 then UInt32.ofNat nbLaps else 4294967295
  { r with replayNbLaps := laps, progress := { r.progress with requiredLapCount := laps } }

/-- `SetCurrentTransformCheckpointFreewheelClearEnabled(enabled)`. -/
def setCurrentTransformCheckpointFreewheelClearEnabled (r : RaceState) (enabled : Bool) :
    RaceState :=
  { r with currentTransformCheckpointFreewheelClearEnabled := enabled }

/-- `SetInitialSpawnLocation(spawnIso)`. -/
def setInitialSpawnLocation (r : RaceState) (spawnIso : Iso4) : RaceState :=
  let r1 := CTrackManiaPlayerInfo.setSpawnLoc r spawnIso 1
  { r1 with playerSpawnLocation := some spawnIso, currentSpawnLocationInitialized := true }

/-- `HasRespawnLocation()`. -/
def hasRespawnLocation (r : RaceState) : Bool := r.playerSpawnLocation.isSome

/-- `RespawnLocation()`: `player.Info().CurrentSpawnLocation()`. -/
def respawnLocation (r : RaceState) : Iso4 := r.playerCurrentSpawn

/-- `ClearAcceptedCheckpointEvents()`: the events of the tick; the sequence counter is kept. -/
def clearAcceptedCheckpointEvents (r : RaceState) : RaceState :=
  { r with acceptedCheckpointEvents := #[] }

/-- `PrepareCheckpoints()`. `installedTriggerCount` is `checkpointCourse->InstallRaceTriggerHooks`
    and `checkpointCount` is `checkpointCourse->CheckpointCount()` (map inputs). -/
def prepareCheckpoints (r : RaceState) (installedTriggerCount checkpointCount : UInt32) : RaceState :=
  let r1 := { r with progress := { r.progress with installedTriggerCount := installedTriggerCount,
                                                   requiredCheckpointCount := checkpointCount } }
  { r1 with checkpointSlotsPassed := Array.replicate (checkpointCount.toNat + 1) 0 }

/-! ### Event helpers -/

/-- `GetPlayerFromMobil(mobil)`: the player when `mobil` is the bound vehicle (`vehicle` is
    `heap.mobils[body.vehicleMobil]`, always bound during a run). -/
def getPlayerFromMobil (s : SimState) (mobil : Option Nat) : Bool :=
  match mobil with
  | some m => m == s.body.vehicleMobil
  | none => false

/-- `GetBlockFromCheckpointMobil(mobil)`: the trigger (block) whose owning mobil is `mobil`. -/
def getBlockFromCheckpointMobil (s : SimState) (mobil : Option Nat) : Option CheckpointTrigger :=
  match mobil with
  | some m => s.triggers.find? (fun t => t.mobil == m)
  | none => none

/-- `InternalPrepareEvent(player)`: `preparedEventTimeMs_` is the command buffer tick time (`u32`
    narrowing of the `unsigned long`). -/
def internalPrepareEvent (s : SimState) : SimState :=
  let r := CTrackManiaPlayerInfo.markEventPrepared s.race
  let t := s.pw.tickTimeMs
  { s with race := { r with preparedEventTimeMs := t,
                            progress := { r.progress with lastPrepareTimeMs := t,
                                                          preparedEventCount := r.progress.preparedEventCount + 1 } } }

/-- `StoreSpawnLocation(spawnIso)`. -/
def storeSpawnLocation (r : RaceState) (spawnIso : Iso4) : RaceState :=
  let r1 := { r with lastAcceptedSpawnLocation := some spawnIso, playerSpawnLocation := some spawnIso }
  CTrackManiaPlayerInfo.setSpawnLoc r1 spawnIso 0

/-- `EnsurePreviousSpawnLocationInitialized(spawnIso)`. -/
def ensurePreviousSpawnLocationInitialized (r : RaceState) (spawnIso : Iso4) : RaceState :=
  if r.currentSpawnLocationInitialized then r
  else { (CTrackManiaPlayerInfo.setPreviousSpawnLocation r spawnIso) with
         currentSpawnLocationInitialized := true }

/-- `ResetCheckpointSlots()`. -/
def resetCheckpointSlots (r : RaceState) : RaceState :=
  { r with checkpointSlotsPassed := r.checkpointSlotsPassed.map (fun _ => 0),
           progress := { r.progress with currentLapCheckpointCount := 0 } }

/-- `RecordAcceptedCheckpoint(checkpointIndex, checkpointSlot, finish)`. -/
def recordAcceptedCheckpoint (r : RaceState) (checkpointIndex checkpointSlot : UInt32) (finish : Bool) :
    RaceState :=
  { r with
    acceptedCheckpointEvents := r.acceptedCheckpointEvents.push
      { checkpointSlot := checkpointSlot, checkpointIndex := checkpointIndex,
        lap := r.progress.completedLapCount.toUInt64 + 1,
        eventIndex := r.acceptedCheckpointEventCount + 1, finish := finish }
    acceptedCheckpointEventCount := r.acceptedCheckpointEventCount + 1 }

/-- `ClearVehicleFreewheelState()`: `vehicle->VehicleFreeWheelingSet(0)`, then the counter. -/
def clearVehicleFreewheelState (s : SimState) : SimState :=
  { s with car := vehicleFreeWheelingSet s.car 0,
           race := { s.race with progress :=
             { s.race.progress with freewheelClearCount := s.race.progress.freewheelClearCount + 1 } } }

/-- `InternalOnCheckpoint(raceTime, score, checkpointIndex, checkpointSlot, playerInfo, spawnIso,
    triggerMobil, playSound)`: returns the new state and the C++ int result (1 accepted).
    `raceTime`, `score`, `triggerMobil` and `playSound` are not read. -/
def internalOnCheckpoint (s : SimState) (checkpointIndex checkpointSlot : Nat)
    (spawnIso : Option Iso4) : SimState × Bool :=
  let r := s.race
  if checkpointIndex ≥ r.checkpointSlotsPassed.size || checkpointSlot ≥ r.checkpointSlotsPassed.size then
    (s, false)
  else if r.checkpointSlotsPassed[checkpointSlot]! != 0 then
    (s, false)
  else Id.run do
    let required := r.progress.requiredCheckpointCount
    -- recorded before mutating race state
    let mut r1 := recordAcceptedCheckpoint r (UInt32.ofNat checkpointIndex) (UInt32.ofNat checkpointSlot)
      (decide (checkpointSlot = required.toNat))
    r1 := { r1 with checkpointSlotsPassed := r1.checkpointSlotsPassed.set! checkpointSlot 1 }
    if checkpointIndex != required.toNat then
      r1 := { r1 with progress := { r1.progress with
        currentLapCheckpointCount := r1.progress.currentLapCheckpointCount + 1,
        checkpointCount := r1.progress.checkpointCount + 1 } }
    r1 := { r1 with progress := { r1.progress with
      totalCheckpointEventCount := r1.progress.totalCheckpointEventCount + 1 } }
    match spawnIso with
    | some iso =>
      r1 := ensurePreviousSpawnLocationInitialized r1 iso
      r1 := storeSpawnLocation r1 iso
    | none =>
      let previousSpawn := r1.playerPreviousSpawn
      r1 := CTrackManiaPlayerInfo.setSpawnLoc r1 previousSpawn 0
      if r1.currentSpawnLocationInitialized then
        r1 := { r1 with playerSpawnLocation := some previousSpawn }
    return (clearVehicleFreewheelState { s with race := r1 }, true)

/-- `OnCheckpoint(player, block)`. -/
def onCheckpoint (s : SimState) (checkpointBlock : Option CheckpointTrigger) : SimState := Id.run do
  let mut s := s
  s := { s with race := { s.race with progress :=
    { s.race.progress with
      lastBlockRole := match checkpointBlock with | some b => b.raceRole | none => 0
      lastContactBlockId := match checkpointBlock with | some b => b.raceBlockId | none => 0 } } }
  if s.race.currentTransformCheckpointFreewheelClearEnabled &&
      (match checkpointBlock with | some b => b.respawnUsesCurrentTransform | none => false) then
    s := clearVehicleFreewheelState s
  let checkpointSlot : Option UInt32 := checkpointBlock.bind (·.checkpointSlot)
  let some slot := checkpointSlot | return s
  let mut spawnIso : Option Iso4 := checkpointBlock.bind (·.spawnIso)
  if (match checkpointBlock with | some b => b.respawnUsesCurrentTransform | none => false) then
    spawnIso := some s.race.playerCurrentSpawn
  let (s1, accepted) := internalOnCheckpoint s s.race.progress.currentLapCheckpointCount.toNat
    slot.toNat spawnIso
  if !accepted then return s1
  return { s1 with race := { s1.race with progress :=
    { s1.race.progress with lastAcceptedBlockId := s1.race.progress.lastContactBlockId } } }

/-- `OnFinishLine(player, block)`. -/
def onFinishLine (s : SimState) (finishBlock : Option CheckpointTrigger) : SimState := Id.run do
  let mut s := s
  s := { s with race := { s.race with progress :=
    { s.race.progress with
      lastBlockRole := match finishBlock with | some b => b.raceRole | none => 0 } } }
  let p := s.race.progress
  if p.raceCompleted || p.currentLapCheckpointCount < p.requiredCheckpointCount then
    return s
  if s.race.replayPlayMode.isShortcut then
    let r1 := recordAcceptedCheckpoint s.race p.requiredCheckpointCount p.requiredCheckpointCount true
    return { s with race := { r1 with progress :=
      { r1.progress with finishCount := r1.progress.finishCount + 1,
                         completedLapCount := 1, raceCompleted := true } } }
  let finishSlot := p.requiredCheckpointCount
  let (s1, accepted) := internalOnCheckpoint s finishSlot.toNat finishSlot.toNat none
  if !accepted then return s1
  let mut r2 := s1.race
  r2 := { r2 with progress := { r2.progress with finishCount := r2.progress.finishCount + 1,
                                                 completedLapCount := r2.progress.completedLapCount + 1 } }
  if r2.progress.requiredLapCount != 0 && r2.progress.requiredLapCount ≤ r2.progress.completedLapCount then
    return { s1 with race := { r2 with progress := { r2.progress with raceCompleted := true } } }
  return { s1 with race := resetCheckpointSlots r2 }

/-- `OnCheckpointContact(item, contact)`: `hms` is the object heap at the time of the callback
    (the items, their scene mobil owners and the corpuses of the contact). -/
def onCheckpointContact (hms : HmsWorld) (s : SimState) (item : Nat) (contact : PhysContact) :
    SimState := Id.run do
  let some peer := contact.peer | return s
  let some peerItem := hms.corpuses[peer]!.item | return s
  let some itemMobil := hms.items[item]!.sceneMobilOwner | return s
  let some block := getBlockFromCheckpointMobil s (some itemMobil) | return s
  if block.raceRole == blockRaceRoleNone then return s
  -- `contactPlayer == nullptr || contactPlayer != GetPlayingPlayer()`: there is one player.
  if !(getPlayerFromMobil s (hms.items[peerItem]!.sceneMobilOwner)) then return s
  let s1 := internalPrepareEvent s
  if block.raceRole == blockRaceRoleFinishLine || block.raceRole == blockRaceRoleStartFinishLine then
    return onFinishLine s1 (some block)
  else if block.raceRole == blockRaceRoleCheckpoint then
    return onCheckpoint s1 (some block)
  else
    return s1

/-- `OnCheckpointContact` as the callback body sees it: the heap is the live world (`get`) and the
    non-heap state is the `ext` slot (`Ext.lean`). -/
def onCheckpointContactM (item : Nat) (contact : PhysContact) : WM Unit := do
  match ← getExt with
  | none => pure ()
  | some s =>
    let hms ← get
    setExt (onCheckpointContact hms s item contact)

end CTrackManiaRace

end Runtime
end Engine
end Forever
