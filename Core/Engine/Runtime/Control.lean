/-
  The per-tick control values of the race tick (`engine/game/control.cpp` and
  `simulation/control/replay_control_timeline.h`).

  `control.cpp` defines the UI control tree (`CControlBase`, `CControlContainer`, `CSceneToy`,
  stack expressions, layout): none of it is read by `ReplaySimulationRuntime::Step`, so it is not
  translated. What the race tick reads from the control side is the control timeline entry
  `ReplayControlTick`, which `Types.lean` holds as `TickInput` (with `VehicleControlState` and
  `RaceTransitionActions`; the stunt input state and `comparisonTarget` are not read by the
  Reference path and are not kept). This file adds the one conversion the tick performs:
  `ReplayVehicleSimulation::ApplyControls` builds `CSceneVehicleCar::SControlInput` from
  `ReplayVehicleControlState`.
-/
import Core.Engine.Runtime.Types

namespace Forever
namespace Engine
namespace Runtime

/-- `{controls.lowSpeedGateA, controls.lowSpeedGateB, controls.steering}` as the
    `CSceneVehicleCar::SControlInput` aggregate passed to `ApplyControlInput`. -/
def controlInputOfControls (controls : VehicleControlState) : ControlInput :=
  { lowSpeedGateA := controls.lowSpeedGateA
    lowSpeedGateB := controls.lowSpeedGateB
    steering := controls.steering }

end Runtime
end Engine
end Forever
