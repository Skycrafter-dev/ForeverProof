/-
  Port of ForeverValidator `simulation/runtime/replay_physics_world.cpp` (Reference path).

  `ReplayPhysicsWorld` owns a dynamic collision zone (`zone_`, a `CHmsZoneDynamic`, here the
  heap index `zone`) and a command buffer (`commandBuffer_`). The command buffer only carries the
  scheme period and the tick time: they are the only fields read by `Step` and by the clone.

  Boundaries:
  * `ConnectMapScene` (the map scene's `SelectCollisionZone`) belongs to the map loader, which is an
    input here (the collision zone it selects is the `StartInput.mapScene` field).
    `InstallEnvironment` is `PhysicsWorld.installEnvironment` in ReplayEnvironment.lean.
  * `commandBuffer_.InstallAsCurrent()` (called by `SetSimulationTime`) makes this command buffer
    the one `CMwCmdBufferCore::Current()` returns; here the timer is always the `pw` of the
    `SimState` (`pw.tickTimeMs` is what `Timer().GetTickTime()` reads).
  * `StepOptimizedCpu` needs `DetectCollisionsCorpusOptimizedCpu`, which is not on the Reference
    path, so it is not ported here.
-/
import Core.Engine.Collision.PhysicsStep
import Core.Engine.Collision.Registration

namespace Forever
namespace Engine
namespace Runtime

/-- The part of `ReplayPhysicsWorld` that the Reference path reads: the zone index and the
    command buffer timer (`GetSchemePeriod()`, `GetTickTime()`). -/
structure PhysicsWorld where
  zone : Nat
  schemePeriod : UInt32 := 0
  tickTimeMs : UInt32 := 0
  deriving DecidableEq, Repr, Inhabited

/-- `ReplayPhysicsWorld::ReplayPhysicsWorld()`: `zone_.ResetSimulationState()`; the local collision
    zone reset and command buffer reset are the zero state of this record. -/
def PhysicsWorld.create (zone : Nat) : WM PhysicsWorld := do
  ZoneReg.resetSimulationState zone
  return { zone := zone }

/-- `ReplayPhysicsWorld::AddVehicleBody(corpus)` after the map scene has been connected:
    `zone_.SetCollisionManagerZone(*collisionZone_)`, then `zone_.AddCorpus(&corpus)`. -/
def PhysicsWorld.addVehicleBody (pw : PhysicsWorld) (collisionZone corpus : Nat) : WM Unit := do
  ZoneReg.setCollisionManagerZone pw.zone collisionZone
  CHmsZone.addCorpus pw.zone corpus

/-- `ReplayPhysicsWorld::SetSimulationTime(tick)`:
    `commandBuffer_.SetSimulationTime(tick.periodMs, tick.timeMs)` and `InstallAsCurrent()`. -/
def PhysicsWorld.setSimulationTime (pw : PhysicsWorld) (periodMs timeMs : UInt32) :
    PhysicsWorld :=
  { pw with schemePeriod := periodMs, tickTimeMs := timeMs }

/-- `ReplayPhysicsWorld::Step()`: `zone_.PhysicsStep2()`, which takes the scheme period of the
    current command buffer (`SetSimulationTime` installed this one as current) and the observer
    registered by `zone_.SetCollisionSubstepObserver` (`none` = nullptr). -/
def PhysicsWorld.stepObserved (pw : PhysicsWorld)
    (observer : Option (Bool → Nat → B32 → WM Unit)) : WM Unit :=
  CollStep.physicsStep2 pw.zone pw.schemePeriod observer

/-- `ReplayPhysicsWorld::Step()` without an observer. -/
def PhysicsWorld.step (pw : PhysicsWorld) : WM Unit :=
  pw.stepObserved none

/-- `ReplayPhysicsWorld::RuntimeClone` (the two timer fields). -/
structure PhysicsWorldClone where
  schemePeriodMs : UInt32
  tickTimeMs : UInt32
  deriving DecidableEq, Repr, Inhabited

/-- `ReplayPhysicsWorld::CaptureRuntimeClone()`. -/
def PhysicsWorld.captureRuntimeClone (pw : PhysicsWorld) : PhysicsWorldClone :=
  { schemePeriodMs := pw.schemePeriod, tickTimeMs := pw.tickTimeMs }

/-- `ReplayPhysicsWorld::RestoreRuntimeClone(clone)`:
    `commandBuffer_.SetSimulationTime(clone.schemePeriodMs, clone.tickTimeMs)`. -/
def PhysicsWorld.restoreRuntimeClone (pw : PhysicsWorld) (clone : PhysicsWorldClone) :
    PhysicsWorld :=
  pw.setSimulationTime clone.schemePeriodMs clone.tickTimeMs

end Runtime
end Engine
end Forever
