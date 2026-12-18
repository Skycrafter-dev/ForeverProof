/-
  Wiring: every callback record of the vehicle modules filled with the real Lean function it names
  (see Hooks.lean for the records and for how the callback bodies reach the car state), then `start`
  and `tick`, the entry points of the verified runtime.

  Records (all built per call from the current state, because the car module passes the active tuning
  by value and the curve-evaluating functions return the tuning, which `Hooks.vehicleCompute` threads
  back into `SimState.tuning`):
  * `VehicleCallees`            -> `Wire.mkVehicleCallees`   (Vehicle/CarTypes.lean)
  * `CarCallees`, `CarEnv`      -> `Wire.mkCarCallees`, `carEnvOf`   (Vehicle/Handling.lean)
  * `FeedbackCallees`           -> `Wire.mkFeedbackCallees`  (Vehicle/Feedback.lean)
  * `Legacy.LegacyCallees`      -> `Wire.mkLegacyCallees`    (Vehicle/LegacyModels.lean)
  * `VehicleWheels.WheelCallees`-> `Wire.mkWheelCallees`     (Vehicle/Wheels.lean); its `ExtCall` log entries
                                   are applied to the heap by `TreeOps.applyCalls`, the item effects act on
                                   the body of corpus 0
  * `SceneExt`                  -> `sceneExt`                (SceneExtWiring.lean, Vehicle/PlugSolid.lean)
  * collision step boundaries   -> `PhysicsWorld.step` = `CollStep.physicsStep2 zone period none`: no
                                   observer, Reference detection only (`CollDetect.detectCollisionsCorpus`).
-/
import Core.Engine.Runtime.Hooks
import Core.Engine.Runtime.SceneExtWiring
import Core.Engine.Runtime.ReplaySimulationRuntime

namespace Forever
namespace Engine
namespace Runtime

/-- The body of `CGameCtnReplayCheckpointMobil::AbsorbContact` for trigger mobils. -/
def triggerAbsorb (_s : SimState) (_mobil : Nat) (_item : Nat) (contact : PhysContact) : WM PhysContact :=
  CGameCtnReplayCheckpointMobil.absorbContactM contact

/-- The callback bodies of the physics items (vehicle mobil and checkpoint trigger mobils). -/
def hooks : CbHooks := Wire.mkHooks triggerAbsorb

/-- The read-only context of a callee record, from the state. -/
def ctxOfState (s : SimState) : Ctx :=
  let w := s.heap.hms
  { tuning := s.tuning, materials := s.materials, world := w,
    loc := Wire.corpusPose w.corpuses[s.body.corpus]!,
    com := (w.solids[s.body.solid]!).localCenterOfMass,
    tick := s.pw.tickTimeMs, period := s.pw.schemePeriod,
    zombie := (w.items[s.body.item]!).props.zombie, remap := s.car.vehicle.materialRemap }

/-- All callee records for the runtime functions, for the current state. -/
def callees (s : SimState) : Callees :=
  let ctx := ctxOfState s
  { car := Wire.mkCarCallees ctx
    vehicle := Wire.mkVehicleCallees ctx s.car
    wheels := Wire.mkWheelCallees ctx true
    hooks := hooks }

namespace Wiring

/-- `ReplaySimulationRuntime::Start`. -/
def start (input : StartInput) (spawnLocation : Iso4) (firstTick : TickInput) (s : SimState) :
    SimState × ReplaySimulationRunResult :=
  Runtime.start (callees s) input spawnLocation firstTick s

/-- `ReplaySimulationRuntime::Step`, Reference path: one tick. -/
def tick (s : SimState) (input : TickInput) : SimState :=
  step (callees s) s input

end Wiring

/-- One tick of the runtime (`Wiring.tick`). -/
def tick (s : SimState) (input : TickInput) : SimState := Wiring.tick s input

end Runtime
end Engine
end Forever
