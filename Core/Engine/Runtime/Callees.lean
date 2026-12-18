/-
  The callback records that the runtime functions take as an explicit parameter, and the
  environment record that the car module reads from the body (`carEnvOf`).

  `Callees` is built once by the orchestrator (`Wiring.lean`, `callees`): the car module
  (`CarCallees`, `VehicleCallees`), the wheel module (`VehicleWheels.WheelCallees`) and the physics
  item callback bodies (`CbHooks`, installed for the duration of `ReplayPhysicsWorld::Step()`).
-/
import Core.Engine.Vehicle.Handling
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Wheels
import Core.Engine.Dynamics.World
import Core.Engine.Runtime.Types

namespace Forever
namespace Engine
namespace Runtime

/-- The callees outside the runtime: car module, vehicle module, wheel module, item callback bodies. -/
structure Callees where
  car : CarCallees
  vehicle : VehicleCallees
  wheels : VehicleWheels.WheelCallees
  hooks : CbHooks

/-- The values the car module reads from outside the car (`CarEnv`): corpus-local center of mass of
    the vehicle solid (`HmsItem()->Solid()->Physical().Parameters().localCenterOfMass`), the active
    tuning (`Tunings()->ActiveTuning()` is `s.tuning`), `HmsItem()->FirstDyna() != nullptr` and
    `HmsItem()->Solid() != nullptr`. -/
def carEnvOf (s : SimState) : CarEnv :=
  let hms := s.heap.hms
  let item := hms.items[s.body.item]!
  let firstDyna : Option HmsDyna :=
    if item.corpuses.isEmpty then none else hms.corpuses[item.corpuses[0]!]!.dyna
  { bodyCenter := (hms.solids[s.body.solid]!).localCenterOfMass
    activeTuning := some s.tuning
    hasFirstDyna := firstDyna.isSome
    hasSolid := item.solid.isSome }

/-- Runs a `WM` action (object heap) on the heap of `s`; the result and the new state. -/
def runHms {α : Type} (s : SimState) (m : WM α) : α × SimState :=
  let p : α × HmsWorld := Id.run (m.run s.heap.hms)
  (p.1, { s with heap := { s.heap with hms := p.2 } })

/-- Runs an `SM` action (scene heap) on the heap of `s`; the result and the new state. -/
def runSM {α : Type} (s : SimState) (m : SM α) : α × SimState :=
  let p : α × SceneHeap := Id.run (m.run s.heap)
  (p.1, { s with heap := p.2 })

/-- `s.car.mobil` is the car's own `CSceneMobil` record; the scene heap holds the same object at
    `heap.mobils[body.vehicleMobil]`. After an `SM` mobil call the car's copy follows the heap. -/
def syncCarMobil (s : SimState) : SimState :=
  { s with car := { s.car with mobil := s.heap.mobils[s.body.vehicleMobil]! } }

end Runtime
end Engine
end Forever
