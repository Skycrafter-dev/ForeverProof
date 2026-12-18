/-
  Port of ForeverValidator `engine/scene/scene_vehicle_car_powertrain.cpp`: engine input,
  transmission state, steering integration, wheel visual state and the vehicle integration step.

  Every C++ method becomes a function from the car state (and explicit tuning / callee inputs)
  to the new car state. Early returns and branch order are kept. Operation order is kept
  token for token; `x -= e` is `x - e` and `x += e` is `x + e`.

  Not modelled here: `CSceneVehicleCar::UpdateWheelVisualState` and `IntegrateVehicle` reach
  wheel and collision code through `VehicleCallees`.
-/
import Core.Engine.Vehicle.CarTypes
import Core.Engine.Vehicle.Tuning

namespace Forever
namespace Engine

open CarConstants

/-- `AreAllWheelsAirborne()`: true when no wheel reports a contact. -/
def areAllWheelsAirborne (car : CarState) : Bool :=
  !car.wheels.any (fun w => w.realTimeState.contactPresent)

/-- `ClampEngineInput()`. -/
def clampEngineInput (car : CarState) : CarState :=
  let memory := car.engine.engineInputMemory
  let maxInput := car.engine.engineInputMax
  let clamped : B32 :=
    if !(memory.le f0) then
      (if !(maxInput.gt memory) then maxInput else memory)
    else
      f0
  car.withEngine { car.engine with engineInputMemory := clamped }

/-- `TransmissionWeightedSpeed()`. -/
def transmissionWeightedSpeed (car : CarState) : B32 :=
  let v := car.gearedDrive.localSpeed
  let speedSq := v.z * v.z + legacyEngineWeightedSpeedXScale * v.x * v.x +
    legacyEngineWeightedSpeedYScale * v.y * v.y
  ciSqrt false speedSq

/-- `IntegrateLegacyEngine(tuning, input, dt, blocked)`. -/
def integrateLegacyEngine (tuning : CarTuning) (car : CarState) (input dt : B32)
    (blocked : Bool) : CarState := Id.run do
  let mut inp := Fp.abs input
  let groundReady := !blocked && !(f0.lt car.engine.shiftCooldown)
  let storedGear := car.engine.gearIndex
  let ratioIndex : Nat := if storedGear < 2 then 0 else (storedGear - 1).toNat
  let speed := transmissionWeightedSpeed car
  let targetInput :=
    (speed / (tuning.engineSpeedNorm * legacyEngineSpeedNormScale)) *
      CarTuning.gearRatio tuning ratioIndex
  let mut e := car.engine
  if groundReady then
    inp := targetInput
    if !e.useLowSpeedGateB then
      if storedGear == 0 then
        e := { e with gearIndex := 1, shiftCooldown := legacyEngineGearChangeCooldown }
      else if (CarTuning.upshiftThreshold tuning ratioIndex).lt targetInput && storedGear < 5 then
        e := { e with gearIndex := storedGear + 1, shiftCooldown := legacyEngineGearChangeCooldown }
      else if targetInput.lt (CarTuning.downshiftThreshold tuning ratioIndex) && storedGear > 1 then
        e := { e with gearIndex := storedGear - 1, shiftCooldown := legacyEngineGearChangeCooldown }
    else if storedGear != 0 then
      e := { e with gearIndex := 0, shiftCooldown := legacyEngineGearChangeCooldown }
  else if !(e.shiftCooldown.lt f0) && !((dt + dt).lt e.shiftCooldown) then
    let decayed := subF32 e.engineInputMemory (e.engineInputMax * dt * legacyEngineCooldownDecayScale)
    e := { e with engineInputMemory := decayed }
  let rate := if groundReady then legacyEngineGroundInputRate else legacyEngineAirborneInputRate
  let inputGap := subF32 (e.engineInputMax * inp) e.engineInputMemory
  e := { e with engineInputMemory := e.engineInputMemory + inputGap * dt * rate }
  return car.withEngine e

/-- `UpdateDirectionalTransitionInput(tuning, dt, inputActive, state)`. -/
def updateDirectionalTransitionInput (tuning : CarTuning) (car : CarState) (dt : B32)
    (inputActive : Bool) (state : EngineControlState) : CarState := Id.run do
  let index : Nat := if state == .forwardTransition then 1 else 0
  let speedZ := car.gearedDrive.localSpeed.z
  let ei := tuning.gearedDrive.input
  let outside : Bool :=
    if state == .forwardTransition then
      ei.forwardTransitionSpeedHigh.lt speedZ || speedZ.lt ei.forwardTransitionSpeedLow
    else
      speedZ.lt ei.reverseTransitionSpeedLow || ei.reverseTransitionSpeedHigh.lt speedZ
  let mut gd := car.gearedDrive
  let mut e := car.engine
  gd := { gd with inputWindowExceeded := outside }
  e := { e with slipRpmScale := f1 }
  let absSpeedZ := Fp.abs speedZ
  e := { e with targetTransmissionInput :=
    absSpeedZ * CarTuning.gearRatio tuning index +
      CarTuning.targetInputBias tuning index * f0 }
  if outside || !inputActive then
    let nextMemory := subF32 e.engineInputMemory (ei.groundInputFall * dt)
    e := { e with engineInputMemory := nextMemory }
    if nextMemory.le e.targetTransmissionInput then
      e := { e with engineInputMemory := e.targetTransmissionInput }
      gd := { gd with engineState := .steady, inputWindowExceeded := false }
  else
    e := { e with engineInputMemory := ei.transitionInputRise * dt + e.engineInputMemory }
  return (car.withEngine e).withGearedDrive gd

/-- `UpdateTransmissionTransitions(tuning, inputActive, burnoutState)`. -/
def updateTransmissionTransitions (tuning : CarTuning) (car : CarState) (inputActive : Bool)
    (burnoutState : Bool) : CarState := Id.run do
  let speedZ := car.gearedDrive.localSpeed.z
  let ei := tuning.gearedDrive.input
  let mut e := car.engine
  let mut gd := car.gearedDrive
  if ei.forwardTransitionSpeedLow.lt speedZ && speedZ.lt ei.forwardTransitionSpeedHigh &&
      inputActive && !e.useLowSpeedGateB && gd.engineState == .steady then
    gd := { gd with engineState := .forwardTransition, inputWindowExceeded := false }
    if e.gearIndex == 0 then
      e := { e with shiftCooldown := gearShiftCooldown, gearIndex := 1 }
  else if ei.reverseTransitionSpeedLow.lt speedZ && speedZ.lt ei.reverseTransitionSpeedHigh &&
      inputActive && e.useLowSpeedGateB && gd.engineState == .steady then
    gd := { gd with engineState := .reverseTransition, inputWindowExceeded := false }
    if e.gearIndex != 0 then
      e := { e with gearIndex := 0, shiftCooldown := gearShiftCooldown }
  if gd.engineState != .steady && gd.engineState != .gearShift then
    return (car.withEngine e).withGearedDrive gd
  if !e.useLowSpeedGateB then
    if e.gearIndex == 0 then
      gd := { gd with engineState := .gearShift, shiftDirection := .up }
      if e.engineInputMemory.lt gearShiftInputMemoryThreshold then
        e := { e with shiftCooldown := gearShiftCooldown, gearIndex := 1 }
    let gear := e.gearIndex
    if gear > 0 then
      let upshift := CarTuning.upshiftThreshold tuning gear.toNat * e.engineInputMax
      if upshift.lt e.targetTransmissionInput && gear < 5 then
        e := { e with shiftCooldown := gearShiftCooldown, gearIndex := gear + 1 }
        gd := { gd with engineState := .gearShift, shiftDirection := .up }
        return (car.withEngine e).withGearedDrive gd
      let downshift := CarTuning.downshiftThreshold tuning gear.toNat * e.engineInputMax
      if e.targetTransmissionInput.lt downshift && gear > 1 then
        e := { e with shiftCooldown := gearShiftCooldown, gearIndex := gear - 1 }
        gd := { gd with engineState := .gearShift, shiftDirection := .down }
  else if e.gearIndex != 0 then
    gd := { gd with engineState := .gearShift, shiftDirection := .down }
    if e.engineInputMemory.lt gearShiftInputMemoryThreshold then
      let cooldown : B32 :=
        if burnoutState then burnoutReverseGearShiftCooldown else gearShiftCooldown
      e := { e with gearIndex := 0, shiftCooldown := cooldown }
  return (car.withEngine e).withGearedDrive gd

/-- `IntegrateGearedEngine(tuning, dt, inputActive, blocked)`. -/
def integrateGearedEngine (tuning : CarTuning) (car : CarState) (dt : B32)
    (inputActive : Bool) (blocked : Bool) : CarState := Id.run do
  let ei := tuning.gearedDrive.input
  if blocked then
    let e := car.engine
    let eim :=
      if inputActive then ei.airborneInputRise * dt + e.engineInputMemory
      else subF32 e.engineInputMemory (ei.airborneInputFall * dt)
    return car.withEngine { e with engineInputMemory := eim }
  let burnoutState :=
    car.gearedDrive.burnoutPhase == .timedSpin || car.gearedDrive.burnoutPhase == .circularDrift
  let mut c := car
  if burnoutState && c.engine.gearIndex != 0 then
    c := c.withGearedDrive { c.gearedDrive with engineState := .burnoutHold }
  else if c.gearedDrive.engineState == .burnoutHold then
    c := c.withGearedDrive { c.gearedDrive with engineState := .steady }
  match c.gearedDrive.engineState with
  | .forwardTransition | .reverseTransition =>
    c := updateDirectionalTransitionInput tuning c dt inputActive c.gearedDrive.engineState
  | .burnoutHold =>
    let mut e := c.engine
    e := { e with targetTransmissionInput := e.engineInputMax, slipRpmScale := slipRpmScaleMax }
    if e.engineInputMemory.lt e.engineInputMax then
      e := { e with engineInputMemory := ei.burnoutHoldInputRise * dt + e.engineInputMemory }
    else if e.engineInputMax.lt e.engineInputMemory then
      e := { e with engineInputMemory := ei.airborneInputFall * dt + e.engineInputMemory }
    c := c.withEngine e
  | _ =>
    let mut e := c.engine
    if c.slipMemory.active && inputActive then
      if e.slipRpmScale.lt slipRpmScaleMax then
        let approach := subF32 slipRpmScaleMax e.slipRpmScale * slipRpmScaleApproachRate * dt
        e := { e with slipRpmScale := approach + e.slipRpmScale }
      else
        e := { e with slipRpmScale := slipRpmScaleMax }
    else
      e := { e with slipRpmScale := f1 }
    let gear := e.gearIndex
    let slipSpeed := c.gearedDrive.localSpeed.z * e.slipRpmScale
    let absSlipSpeed := Fp.abs slipSpeed
    e := { e with targetTransmissionInput :=
      absSlipSpeed * CarTuning.gearRatio tuning gear.toNat }
    if (!e.useLowSpeedGateB && gear == 0) || (e.useLowSpeedGateB && gear != 0) then
      e := { e with targetTransmissionInput := f0 }
    let mut gd := c.gearedDrive
    if !(e.engineInputMemory.lt e.targetTransmissionInput) then
      let fall : B32 :=
        if inputActive then
          if !c.slipMemory.active || burnoutState then ei.groundInputBrake
          else ei.airborneInputFall
        else
          ei.groundInputFall
      let nextMemory := subF32 e.engineInputMemory (fall * dt)
      e := { e with engineInputMemory := nextMemory }
      if nextMemory.lt e.targetTransmissionInput then
        gd := { gd with engineState := .steady }
    else
      let nextMemory := ei.groundInputRise * dt + e.engineInputMemory
      e := { e with engineInputMemory := nextMemory }
      if e.targetTransmissionInput.lt nextMemory then
        gd := { gd with engineState := .steady }
    c := (c.withEngine e).withGearedDrive gd
  return updateTransmissionTransitions tuning c inputActive burnoutState

/-- `EngineIntegrate(input, dt)`. `tuning` is `Tunings()->ActiveTuning()`. -/
def engineIntegrate (car : CarState) (tuning : CarTuning) (input dt : B32) : CarState := Id.run do
  let inputActive := input.gt engineInputActiveThreshold
  let allAirborne := areAllWheelsAirborne car
  let mut c := car
  if f0.lt c.engine.shiftCooldown then
    c := c.withEngine { c.engine with shiftCooldown := subF32 c.engine.shiftCooldown dt }
  let blocked := allAirborne || f0.lt c.engine.shiftCooldown
  if tuning.handlingModel != .gearedDrive then
    c := integrateLegacyEngine tuning c input dt blocked
  else
    c := integrateGearedEngine tuning c dt inputActive blocked
  return clampEngineInput c

/-- `UpdateWheelVisualState(wheel, tuning, vehicleForwardSpeed, dt, visualSpeedDenominator)`.
    `restRotation` is `wheel.surfaceHandler.RestRotation()`; the car supplies the steering. -/
def updateWheelVisualState (car : CarState) (wheel : SimulationWheel) (restRotation : Mat3)
    (tuning : CarTuning) (vehicleForwardSpeed dt visualSpeedDenominator : B32)
    (callees : VehicleCallees) : SimulationWheel := Id.run do
  let mut w := wheel
  w := { w with realTimeState := { w.realTimeState with visualRotation := restRotation } }
  let mut wheelVisualSteerAngle : B32 := f0
  if isFrontVehicleWheel w.axle then
    let mut yaw : B32 := f0
    if !(visualSpeedDenominator.lt (flit "1.0e-5")) then
      yaw := (-car.controls.currentSteering) / visualSpeedDenominator
    w := { w with realTimeState := { w.realTimeState with
      visualRotation := w.realTimeState.visualRotation.rotateY yaw } }
    let mut maxSteerDegrees := wheelVisualDefaultMaxSteerDegrees
    if let some curve := tuning.visual.wheelSteerAngleFromSpeedCurve then
      let curveInput := Fp.abs vehicleForwardSpeed * SceneVehicleMath.speedKilometersPerHourScale
      maxSteerDegrees := (curve.getValue curveInput 0).1
    let maxSteerRadians := (maxSteerDegrees * SceneVehicleMath.pi) / degreesToRadiansDivisor
    wheelVisualSteerAngle := (-car.controls.currentSteering) * maxSteerRadians
  w := { w with realTimeState := { w.realTimeState with
    targetVisualSteerAngle := wheelVisualSteerAngle } }
  w := callees.wheelUpdateSpeedFromVehicleSpeed w vehicleForwardSpeed dt
  w := { w with realTimeState := callees.realTimeIntegrate w.realTimeState dt }
  return w

/-- `UpdateCurrentSteering(tuning, dt)`: slews `currentSteering` toward `steeringControl`. -/
def updateCurrentSteering (tuning : CarTuning) (car : CarState) (dt : B32) : CarState := Id.run do
  let c := car.controls
  if tuning.steering.slewRate.le f0 then
    return { car with controls := { c with currentSteering := c.steeringControl } }
  let direction : B32 := if (subF32 c.currentSteering c.steeringControl).lt f0 then f1 else -f1
  let candidate := tuning.steering.slewRate * direction * dt + c.currentSteering
  let mut next := candidate
  if c.steeringControl.le c.currentSteering then
    if c.steeringControl.gt candidate then
      next := c.steeringControl
  else if c.steeringControl.lt candidate then
    next := c.steeringControl
  return { car with controls := { c with currentSteering := next } }

/-- `IntegrateVehicle(dt)`. `linearSpeed` is the physics item's linear speed, `restRotations`
    the rest rotation of each wheel's surface handler, and `tuning` the active tuning. -/
def integrateVehicle (tuning : CarTuning) (car : CarState) (linearSpeed : Vec3) (dt : B32)
    (restRotations : Array Mat3) (callees : VehicleCallees) : CarState := Id.run do
  let vehicleForwardSpeed := linearSpeed.z
  let mut c := car
  if c.integration.updateWheelVisuals then
    let visualSpeedDenominator :=
      Fp.abs vehicleForwardSpeed * tuning.visual.wheelSpeedScale + tuning.visual.wheelSpeedBase
    for wheelIndex in [0:c.wheels.size] do
      let w := updateWheelVisualState c c.wheels[wheelIndex]! restRotations[wheelIndex]!
        tuning vehicleForwardSpeed dt visualSpeedDenominator callees
      c := c.setWheel wheelIndex w
  if c.integration.integrateWheels then
    for wheelIndex in [0:c.wheels.size] do
      c := c.setWheel wheelIndex (callees.wheelIntegrate c.wheels[wheelIndex]! dt)
  if c.integration.integrateEngine then
    if !c.controls.forcedLowSpeedFriction then
      let input := if !c.engine.useLowSpeedGateB then c.controls.lowSpeedGateA
                   else c.controls.lowSpeedGateB
      c := engineIntegrate c tuning input dt
    else
      c := c.withEngine { c.engine with engineInputMemory := f0 }
  c := updateCurrentSteering tuning c dt
  return callees.refreshCollisionTree c

end Engine
end Forever
