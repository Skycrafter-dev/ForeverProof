/-
  Port of ForeverValidator `engine/scene/scene_vehicle_struct.cpp` / `.h` and
  `engine/game/vehicle_wheel_axle.h`.

  `SSurfaceId` wraps a `CMwId`; the port keeps the observable part: `none` is an invalid id,
  `some n` a numbered one. `BindFeedbackCurves` copies the curve bindings; the C++ shares the
  curve storage by reference, which the port does not model (the curves are values here).
-/
import Core.Engine.Vehicle.Tuning

namespace Forever
namespace Engine

/-- `VehicleWheelAxle`. -/
inductive VehicleWheelAxle | rear | front
  deriving DecidableEq, Repr, Inhabited

/-- `IsFrontVehicleWheel`. -/
def isFrontVehicleWheel (axle : VehicleWheelAxle) : Bool := axle == .front

/-- `CSceneVehicleStruct::SSimulationWheel` (definition-side wheel). -/
structure StructWheel where
  /-- `SSurfaceId`: `none` is the invalid (reset) id. -/
  surfaceId : Option UInt32 := none
  killsLateralSpeedOnContact : Bool := false
  axle : VehicleWheelAxle := .rear
  deriving Inhabited

namespace StructWheel

/-- `SSimulationWheel::Reset`. -/
def reset (_w : StructWheel) : StructWheel :=
  { surfaceId := none, killsLateralSpeedOnContact := false, axle := .rear }

end StructWheel

/-- `CSceneVehicleStruct`. -/
structure SceneVehicleStruct where
  simulationWheels : Array StructWheel := #[]
  feedbackRamp1Curve : TuningCurve := none
  feedbackRamp0Curve : TuningCurve := none
  default30To100Curve : TuningCurve := none
  deriving Inhabited

namespace SceneVehicleStruct

/-- `ResetSimulationState()`. -/
def resetSimulationState (_s : SceneVehicleStruct) : SceneVehicleStruct :=
  { simulationWheels := #[], feedbackRamp1Curve := none, feedbackRamp0Curve := none,
    default30To100Curve := none }

/-- `SetSimulationWheelCount(count)`: `std::vector::resize`; new wheels are default-constructed. -/
def setSimulationWheelCount (s : SceneVehicleStruct) (count : Nat) : SceneVehicleStruct :=
  if count ≤ s.simulationWheels.size then
    { s with simulationWheels := s.simulationWheels.extract 0 count }
  else
    { s with simulationWheels :=
        s.simulationWheels ++ Array.replicate (count - s.simulationWheels.size) {} }

/-- `SimulationWheelAt(index)`: unchecked indexing in C++. -/
def simulationWheelAt (s : SceneVehicleStruct) (index : Nat) : StructWheel :=
  s.simulationWheels[index]!

/-- `BindFeedbackCurves(ramp1, ramp0, default30To100)`. -/
def bindFeedbackCurves (s : SceneVehicleStruct) (ramp1 ramp0 default30To100 : TuningCurve) :
    SceneVehicleStruct :=
  { s with feedbackRamp1Curve := ramp1, feedbackRamp0Curve := ramp0,
           default30To100Curve := default30To100 }

/-- `FeedbackRamp1Curve()`: the bound curve (`none` where the C++ dereferences an unbound one). -/
def feedbackRamp1 (s : SceneVehicleStruct) : TuningCurve := s.feedbackRamp1Curve

/-- `FeedbackRamp0Curve()`. -/
def feedbackRamp0 (s : SceneVehicleStruct) : TuningCurve := s.feedbackRamp0Curve

end SceneVehicleStruct

end Engine
end Forever
