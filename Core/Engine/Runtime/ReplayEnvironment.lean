/-
  Port of ForeverValidator `simulation/runtime/replay_environment.cpp`: only
  `ReplayForceFieldSet::InstallOnZone` and `ReplayEnvironment::InstallOnZone` (called every tick by
  `ReplaySimulationRuntime::Step` through `ReplayPhysicsWorld::InstallEnvironment`).

  Boundaries: `BuildFromDefinition` / `Build` (they create the force fields from the environment
  definition) and `InstallWater` belong to map loading and are not translated: the force field
  objects are heap ids in `SimState.envFields`, the damping coefficients are
  `SimState.envLinearDamping` / `envAngularDamping` (the definition's
  `zoneLinearDampingCoefficient`, `zoneAngularDampingCoefficient`).
-/
import Core.Engine.Runtime.ReplayPhysicsWorld
import Core.Engine.Dynamics.ForceFields

namespace Forever
namespace Engine
namespace Runtime

/-- `ReplayForceFieldSet::InstallOnZone(zone, itemHooksEnabled, linearDamping, angularDamping)`:
    `fields` are the heap ids of the set's force fields, in order. -/
def ReplayForceFieldSet.installOnZone (fields : Array Nat) (zone : Nat) (itemHooksEnabled : Bool)
    (linearDamping angularDamping : B32) : WM Unit := do
  CHmsZoneDynamic.resetForceFields zone linearDamping angularDamping
  if itemHooksEnabled then
    for field in fields do
      CHmsZone.addField zone field

/-- `ReplayEnvironment::InstallOnZone(zone, definition, itemHooksEnabled)`: the damping
    coefficients are those of the definition. -/
def ReplayEnvironment.installOnZone (fields : Array Nat) (zone : Nat)
    (zoneLinearDampingCoefficient zoneAngularDampingCoefficient : B32) (itemHooksEnabled : Bool) :
    WM Unit :=
  ReplayForceFieldSet.installOnZone fields zone itemHooksEnabled
    zoneLinearDampingCoefficient zoneAngularDampingCoefficient

/-- `ReplayPhysicsWorld::InstallEnvironment(environment, definition, vehicleForceCallbacksEnabled)`:
    `environment.InstallOnZone(zone_, definition, vehicleForceCallbacksEnabled)`. -/
def PhysicsWorld.installEnvironment (pw : PhysicsWorld) (fields : Array Nat)
    (zoneLinearDampingCoefficient zoneAngularDampingCoefficient : B32)
    (vehicleForceCallbacksEnabled : Bool) : WM Unit :=
  ReplayEnvironment.installOnZone fields pw.zone zoneLinearDampingCoefficient
    zoneAngularDampingCoefficient vehicleForceCallbacksEnabled

end Runtime
end Engine
end Forever
