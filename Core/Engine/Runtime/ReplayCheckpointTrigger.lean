/-
  Port of ForeverValidator `engine/game/replay_checkpoint_trigger.cpp`:
  `CGameCtnReplayCheckpointMobil` and `CGameCtnReplayCheckpointTrigger`.

  The trigger identity data (`RaceCheckpointIdentity`: race role, race block id, respawn-uses-
  current-transform flag) and the mobil index are the fields of `CheckpointTrigger`
  (`SimState.triggers`, an input built by map loading). The contact observer of every trigger mobil
  is the race (`PrepareOwner(identity, observer)` is always called with the replay's
  `CTrackManiaRace`), so `AbsorbContact` forwards to `CTrackManiaRace.onCheckpointContact`.

  Boundary: `Reset` and `PrepareOwner` allocate the mobil, block info and block objects of map
  loading and are not translated; `MobilOwner`, `OwnsBlock` and `Identity` are the field reads below.
-/
import Core.Engine.Runtime.TrackManiaRace

namespace Forever
namespace Engine
namespace Runtime

/-- `CGameCtnReplayCheckpointTrigger::RaceCheckpointIdentity`. -/
structure RaceCheckpointIdentity where
  raceRole : BlockRaceRole := blockRaceRoleNone
  raceBlockId : UInt32 := 0
  respawnUsesCurrentTransform : Bool := false
  deriving DecidableEq, Repr, Inhabited

/-- `RaceCheckpointIdentity::FromRaceBlock(raceRole, raceBlockId, respawnUsesCurrentTransform)`. -/
def RaceCheckpointIdentity.fromRaceBlock (raceRole : BlockRaceRole) (raceBlockId : UInt32)
    (respawnUsesCurrentTransform : Bool) : RaceCheckpointIdentity :=
  { raceRole := raceRole, raceBlockId := raceBlockId,
    respawnUsesCurrentTransform := respawnUsesCurrentTransform }

/-- `CGameCtnReplayCheckpointTrigger::Identity()`. -/
def CheckpointTrigger.identity (t : CheckpointTrigger) : RaceCheckpointIdentity :=
  { raceRole := t.raceRole, raceBlockId := t.raceBlockId,
    respawnUsesCurrentTransform := t.respawnUsesCurrentTransform }

/-- `CGameCtnReplayCheckpointTrigger::MobilOwner()`: the scene mobil index. -/
def CheckpointTrigger.mobilOwner (t : CheckpointTrigger) : Nat := t.mobil

/-- `CGameCtnReplayCheckpointMobil::AbsorbContact(contact)`: `item = contact.self->Item()`; when
    there is an item (and the observer, which is always set), the race observes the contact. The
    contact is not modified. `item` is the corpus owner's item of the contact (`contact.owner`). -/
def CGameCtnReplayCheckpointMobil.absorbContact (hms : HmsWorld) (s : SimState)
    (contact : PhysContact) : SimState :=
  let item : Option Nat := match contact.owner with
    | some c => hms.corpuses[c]!.item
    | none => none
  match item with
  | some i => CTrackManiaRace.onCheckpointContact hms s i contact
  | none => s

/-- The same on the live world and the `ext` slot, as the `CbHooks.absorb` body of a trigger
    mobil uses it. Returns the contact unchanged. -/
def CGameCtnReplayCheckpointMobil.absorbContactM (contact : PhysContact) : WM PhysContact := do
  match ← getExt with
  | none => pure ()
  | some s =>
    let hms ← get
    setExt (CGameCtnReplayCheckpointMobil.absorbContact hms s contact)
  return contact

end Runtime
end Engine
end Forever
