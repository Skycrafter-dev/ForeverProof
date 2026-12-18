/-
  Callback state transport. The callback bodies of the physics item run inside the physics step
  (`WM`, state `HmsWorld`) but read and write the car, the tuning, the race, ...: those travel in
  `HmsWorld.ext` (a `Dynamic` holding the `SimState` without its heap) for the duration of
  `ReplayPhysicsWorld::Step()`.
-/
import Core.Engine.Runtime.Types

namespace Forever
namespace Engine
namespace Runtime

deriving instance TypeName for SimState

/-- The `SimState` held by the heap's `ext` slot (its own `heap` field is a placeholder). -/
def getExt : WM (Option SimState) := do
  return (← get).ext.bind (·.get? SimState)

/-- Replaces the `ext` slot. -/
def setExt (s : SimState) : WM Unit :=
  modify fun w => { w with ext := some (Dynamic.mk { s with heap := default }) }

/-- Runs `step` (a physics step on the heap) with the callback bodies `hooks` installed and the
    non-heap state `s` available to them; the updated non-heap state is read back afterwards. -/
def runWorldStep (hooks : CbHooks) (step : WM Unit) (s : SimState) : SimState :=
  let hms0 : HmsWorld :=
    { s.heap.hms with hooks := some (Dynamic.mk hooks), ext := some (Dynamic.mk { s with heap := default }) }
  let ((), hms1) := step.run hms0
  match hms1.ext.bind (·.get? SimState) with
  | some e => { e with heap := { s.heap with hms := { hms1 with hooks := none, ext := none } } }
  | none => { s with heap := { s.heap with hms := { hms1 with hooks := none, ext := none } } }

end Runtime
end Engine
end Forever
