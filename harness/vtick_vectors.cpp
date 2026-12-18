// Whole-tick differential vectors: ForeverValidator's Reference runtime (ReplaySimulationRuntime::Step)
// on the A10 map, as the full dynamic state at race ticks 100,200,...,900 plus the inputs of the next
// 100 ticks and the state after 1, 10 and 100 ticks. Tests/VTickVectors.lean replays them.
//
// Built by harness/build_vtick.sh (CMake against the real ForeverValidator tree, -ffp-contract=off,
// deterministic-execution scope as in PhysicsSandbox::AdvanceTicks). See the layout comment below.
//
// START TICK N: the state after the sandbox has executed prestartTicks + N control ticks, i.e.
//   PhysicsSandbox::ReadState().tick == N and .timeMs == 10 * N (race time N * 10 ms). The canonical
//   timeline's prestart (2600 ms = 260 ticks, ReplayControlTick::timeMs 10..2600) comes before race tick 0.
//   The next tick to execute has ReplayControlTick::timeMs == 2600 + 10 * N + 10 (3610 for N = 100); the
//   INPUTS words list that tick and the 99 after it, as the runtime's Step received them (the log comes
//   from intercepting ReplaySimulationRuntime::Step with the linker's --wrap). "After k ticks" is the
//   state after executing the first k of them (k = 1, 10, 100; N + 100 is the next line's start).
//   The inputs are a script (harness/inputs/a10_base.txt by default) installed with
//   PhysicsSandbox::ReplaceInputs, or a recorded replay (REPLAY, see harness/build_vtick.sh).
//
// FILES
//   vtick_map.txt      one line "MAP <hex words>": the static part (layout "MAP words" below).
//   vtick_vectors.txt  one line per N: "<N> | <start dyn> | <inputs> | <after 1> | <after 10> | <after 100>"
//                      (hex words, ' | ' separated, every section is a space separated word list).
//
// MAP words (Tests/VTickVectors.lean: decodeMap):
//   version, Sitems, Scorpuses, Ssolids, Strees        static entry counts (zones, fields, collision zones
//                                                       and buffers are fully dynamic: count 0)
//   world: encWorld of the heap at race tick 0 (items, corpuses, zones, fields, solids, solid trees, trees,
//          collision zones, buffers, callback kinds); the vehicle's entries are the LAST of every table
//   zone id of the physics world, body (item corpus solid collisionTree?), wheel local trees,
//   env (linear, angular damping, force field ids), mobils (hmsItem attached triggerItems flags...),
//   triggers, tuning (pT), vehicle struct (pStruct), vehicle materials (pContainer)
// DYN words (per state; the layout encoded by Lean `encodeDyn`):
//   scalars (schemePeriod tickTime firstStep stuntsEnabled finishTime?),
//   heap overlays: items>=S, corpuses>=S, zones, fields, solids>=S, trees>=S, collision zones (without the
//   static octree cells), buffers; mobil flags; car (CSceneVehicleCar::RuntimeClone + wheel tree ids);
//   tuning; vehicle struct curves; race; wheelSurfaces.movedByUpdateSurface.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#define private public
#define protected public
#include <forevervalidator/experimental/physics_sandbox.h>
#include <forevervalidator/native.h>
#include "simulation/runtime/replay_simulation_runtime.h"
#include "simulation/runtime/replay_simulation_definition.h"
#include "simulation/runtime/replay_environment.h"
#include "simulation/runtime/replay_physics_world.h"
#include "simulation/runtime/replay_vehicle_body.h"
#include "simulation/runtime/replay_vehicle_simulation.h"
#include "simulation/backends/optimized_cpu/optimized_cpu_vehicle_forces.h"
#include "engine/core/cmw_nod.h"
#include "engine/core/func_keys_real.h"
#include "engine/game/replay_checkpoint_trigger.h"
#include "engine/game/trackmania_race.h"
#include "engine/physics/collision/hms_collision.h"
#include "engine/physics/collision/hms_collision_manager.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/physics/dynamics/hms_dyna.h"
#include "engine/physics/dynamics/hms_force_field.h"
#include "engine/physics/dynamics/hms_item.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/plug_surface.h"
#include "engine/physics/world/hms_zone.h"
#include "engine/rendering/plug_tree.h"
#include "engine/scene/plug_solid.h"
#include "engine/scene/replay_static_scene_corpuses.h"
#include "engine/scene/scene_mobil.h"
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle_car_tuning.h"
#include "engine/scene/scene_vehicle_material.h"
#include "engine/scene/scene_vehicle_struct.h"
#undef protected
#undef private

using namespace forevervalidator;
using namespace forevervalidator::experimental;

using Words = std::vector<uint64_t>;
static uint64_t fb(float f) { uint32_t b; std::memcpy(&b, &f, sizeof b); return b; }
static void pf(Words &w, float f) { w.push_back(fb(f)); }
static void pu(Words &w, uint64_t v) { w.push_back(v); }
static void pb(Words &w, bool b) { w.push_back(b ? 1u : 0u); }
static void pv(Words &w, const GmVec3 &v) { pf(w, v.x); pf(w, v.y); pf(w, v.z); }
static void pm(Words &w, const GmMat3 &m) { pv(w, m.basisX); pv(w, m.basisY); pv(w, m.basisZ); }
static uint32_t fbits(float f) { return (uint32_t)fb(f); }

// ---- copied encoders (harness/vhandling_vectors.cpp: pKeys..pT, pIso..pAccum, pCloneFull) ----------

// Encodings. Curves: bound, then interp (0 linear, 1 constant), count, (x, value)*.
static void pKeys(Words &w, const CFuncKeysReal &c) {
    pu(w, c.interpolationMode == CFuncKeysReal::Constant ? 1u : 0u);
    pu(w, c.keyPositions.size());
    for (size_t i = 0; i < c.keyPositions.size(); ++i) {
        pf(w, c.keyPositions[i]);
        pf(w, c.values[i]);
    }
}
static void pSlot(Words &w, const CSceneVehicleTuningCurve &slot) {
    pb(w, slot.IsBound());
    if (slot.IsBound()) pKeys(w, slot.Value());
}
static void pFloats(Words &w, std::initializer_list<float> xs) {
    for (float x : xs) pf(w, x);
}
static void pFloatArray(Words &w, const std::vector<float> &a) {
    pu(w, a.size());
    for (float x : a) pf(w, x);
}

// Tuning encoding (the Lean decoder reads the same order: see Tests/VehTuneVectors.lean).
static void pT(Words &w, const CSceneVehicleCarTuning &t) {
    pf(w, t.engineSpeedNorm);
    pf(w, t.lowSpeedFrictionMagnitude);
    pf(w, t.lowSpeedLinearDamping);
    pSlot(w, t.lateralContactSlowDownFromSpeedCurve);
    pSlot(w, t.maxSideFrictionFromSpeedCurve);
    pSlot(w, t.rolloverLateralFromSpeedCurve);
    pSlot(w, t.rolloverLateralCoefFromAngleCurve);
    pu(w, static_cast<uint64_t>(t.wheelForceMode));
    pu(w, static_cast<uint64_t>(t.handlingModel));
    // visual
    pf(w, t.visual.wheelSpeedBase);
    pf(w, t.visual.wheelSpeedScale);
    pSlot(w, t.visual.wheelSteerAngleFromSpeedCurve);
    // steering
    pf(w, t.steering.slewRate);
    pf(w, t.steering.assistFullSpeed);
    pf(w, t.steering.slowDownScale);
    pSlot(w, t.steering.driveTorqueFromSpeedCurve);
    pSlot(w, t.steering.slowDownFromSpeedCurve);
    // suspension
    pf(w, t.suspension.wheelSpringCoef);
    pf(w, t.suspension.wheelDamperCoef);
    pf(w, t.suspension.damperModulationMaxAbsorb);
    pf(w, t.suspension.damperModulationMinAbsorb);
    pf(w, t.suspension.wheelRestDamperAbsorb);
    pf(w, t.suspension.wheelStaticSpringScale);
    pf(w, t.suspension.wheelAbsorbFollowCoef);
    pSlot(w, t.suspension.damperAbsorbModulationCurve);
    // contact response
    const auto &cr = t.contactResponse;
    pFloats(w, {cr.bodyImpactFeedbackHighThreshold, cr.bodyImpactFeedbackLowThreshold,
                cr.wheelImpactFeedbackHighThreshold, cr.wheelImpactFeedbackLowThreshold,
                cr.bodyContactTangentLimitOther, cr.bodyContactTangentLimitMetal,
                cr.bodyContactImpulseMetal, cr.bodyContactImpulseOther,
                cr.wheelContactImpulseOther, cr.wheelContactImpulseMetal,
                cr.pointImpulseAngularYScale, cr.pointImpulseAngularScale,
                cr.pointImpulseAngularSpeedMax, cr.pointImpulseLinearSpeedGrowthLimitSq,
                cr.specialContactImpulseMagnitude, cr.specialSolidFeedbackValue});
    pu(w, static_cast<uint64_t>(cr.singleMaterial));
    // body air response
    const auto &ba = t.bodyAirResponse;
    pf(w, ba.solidPhysicalMass);
    pf(w, ba.solidInertiaMass);
    pv(w, ba.solidInertiaBoxSize);
    pf(w, ba.solidCenterZHalfExtentScale);
    pf(w, ba.solidCenterYOffset);
    pf(w, ba.solidPhysicalResponseCoefB);
    pf(w, ba.airborneSolidFeedback0);
    pf(w, ba.airTorqueLinearCoef);
    pf(w, ba.airTorqueQuadraticCoef);
    pf(w, ba.groundedSolidFeedback1);
    pf(w, ba.airborneSolidFeedback1);
    pf(w, ba.slopeAdherence1Min);
    pf(w, ba.slopeAdherence1Max);
    pf(w, ba.slopeAdherence2Min);
    pf(w, ba.slopeAdherence2Max);
    pu(w, ba.airControlMemoryTickWindow);
    pf(w, ba.airControlYSwitchThreshold);
    pSlot(w, ba.airControlZScaleCurve);
    // radius steering
    const auto &rs = t.radiusSteering;
    pf(w, rs.steerTorqueSpeedScale);
    pf(w, rs.angularDampingLinear);
    pf(w, rs.angularDampingQuadratic);
    pf(w, rs.lateralFrictionLinear);
    pf(w, rs.lateralFrictionQuadratic);
    pf(w, rs.captureExitSideSpeedMax);
    pSlot(w, rs.steerRadiusFromSpeedCurve);
    pf(w, rs.inputSteerRadiusScale);
    pSlot(w, rs.maxFrictionForceFromSpeedCurve);
    pf(w, rs.slippingFrictionScale);
    pf(w, rs.capturedAngleRate);
    pf(w, rs.capturedAngleRadiusScale);
    pf(w, rs.steerAngleLimit);
    pf(w, rs.steerAngleFromInputScale);
    // slip response
    const auto &sr = t.slipResponse;
    pSlot(w, sr.accelFromSpeedCurve);
    pSlot(w, sr.slippingAccelFromSpeedCurve);
    pf(w, sr.slippingAccelScale);
    pu(w, sr.lateralSlowDownTickWindow);
    pf(w, sr.rolloverTorqueCap);
    pu(w, sr.steeringMemoryTicks);
    pu(w, sr.slipSlowdownEnabled);
    pu(w, sr.slipSlowdownTicks);
    pf(w, sr.longitudinalTorqueScale);
    // geared drive
    const auto &gd = t.gearedDrive;
    pFloats(w, {gd.forwardAccelBase, gd.forwardAccelSpeedCoef, gd.forwardAccelCapWhenSlipping,
                gd.forwardAccelCap, gd.speedLimitForce, gd.forceZScale,
                gd.sideForceToDriveTorqueScale, gd.slippingSteerTorqueScale, gd.lateralForceScale,
                gd.slippingSideFrictionScale, gd.sideFrictionSlipBlend,
                gd.driveSideFrictionSlipBlend, gd.slipRatioScale, gd.currentForceTorqueMin,
                gd.currentTorqueXScale, gd.currentTorqueZScale, gd.perSlippingWheelAccelScale,
                gd.lowSpeedBSlippingGripScale, gd.forwardAccelCapWhenSlippingReverse,
                gd.forwardAccelCapReverse, gd.dirtSlideSideForceScale, gd.dirtSlideGateScale,
                gd.dirtSlideForwardForceScale, gd.dirtSlideForwardGateScale});
    const auto &tr = gd.transmission;
    pf(w, tr.reverseSpeedNorm);
    pSlot(w, tr.rearGearAccelFromSpeedCurve);
    pFloatArray(w, tr.gearSpeedRatio);
    pFloatArray(w, tr.upshiftThreshold);
    pFloatArray(w, tr.downshiftThreshold);
    pFloatArray(w, tr.rpmWanted);
    pFloatArray(w, tr.targetInputBias);
    pFloatArray(w, tr.rpmDelta);
    const auto &bo = gd.burnout;
    pf(w, bo.reverseForceThreshold);
    pSlot(w, bo.rolloverLateralFromSpeedRatioCurve);
    pf(w, bo.donutSpeedHigh);
    pf(w, bo.donutSpeedLow);
    pSlot(w, bo.radiusFromSpeedCurve);
    pSlot(w, bo.lateralSpeedFromRadiusCurve);
    pf(w, bo.lateralCorrectionScale);
    pf(w, bo.angleTorqueScale);
    pf(w, bo.angularDampingLinear);
    pf(w, bo.angleReturnQuadratic);
    pf(w, bo.tangentAngularDamping);
    pf(w, bo.radiusCorrectionScale);
    pf(w, bo.radiusCorrectionSpeedScale);
    pf(w, bo.radiusMin);
    pf(w, bo.tangentSpeedMax);
    pSlot(w, bo.donutRolloverFromSpeedCurve);
    pf(w, bo.angleLimit);
    pf(w, bo.angleLimitPositive);
    pf(w, bo.angleLimitNegative);
    pu(w, bo.durationTicks);
    pf(w, bo.driveFadeScale);
    pf(w, bo.sideForceFadeScale);
    pSlot(w, bo.rolloverFromSpeedCurve);
    pu(w, bo.exitDurationTicks);
    pf(w, bo.exitAccelFadeScale);
    pf(w, bo.exitMinSpeed);
    pf(w, bo.exitSteerGripScale);
    pf(w, bo.exitBonusAccelScale);
    pf(w, bo.wheelAngularSpeedOverride);
    pf(w, bo.exitSideFrictionScale);
    const auto &in = gd.input;
    pFloats(w, {in.engineInputMaximum, in.burnoutHoldInputRise, in.airborneInputRise,
                in.airborneInputFall, in.groundInputBrake, in.groundInputRise,
                in.transitionInputRise, in.groundInputFall, in.forwardTransitionSpeedHigh,
                in.forwardTransitionSpeedLow, in.reverseTransitionSpeedHigh,
                in.reverseTransitionSpeedLow});
    // water
    const auto &wa = t.water;
    pf(w, wa.buoyancyForce);
    pf(w, wa.splashHorizontalSpeedThreshold);
    pf(w, wa.splashTotalSpeedThreshold);
    pSlot(w, wa.splashVerticalImpulseCurve);
    pSlot(w, wa.splashHorizontalImpulseCurve);
    pSlot(w, wa.frictionFromSpeedCurve);
    pf(w, wa.angularLinearDamping);
    pf(w, wa.angularSpeedDamping);
    // turbo
    pf(w, t.turbo.impulseScaleA);
    pf(w, t.turbo.impulseScaleB);
    pu(w, t.turbo.durationA);
    pu(w, t.turbo.durationB);
    // feedback
    pSlot(w, t.feedback.surfaceCurve);
    pf(w, t.feedback.surfaceBaseRate);
    pf(w, t.feedback.forceDivisor);
}

static void pIso(Words &w, const GmIso4 &i) { pm(w, i.rotation); pv(w, i.translation); }
static void pSpr(Words &w, const GmSpring<float> &s) {
    pf(w, s.stiffness); pf(w, s.damping); pf(w, s.value); pf(w, s.target); pf(w, s.velocity);
}
static void pWS(Words &w, const CSceneVehicleCar::SSimulationWheel::SState &s) {
    pf(w, s.damperAbsorb); pf(w, s.wheelSpinAngle); pf(w, s.currentVisualSteerAngle);
    pu(w, static_cast<uint64_t>(s.contactMaterial)); pb(w, s.contactPresent); pb(w, s.slipping);
    pv(w, s.worldSurfacePoint); pv(w, s.localSurfacePoint); pm(w, s.visualRotation);
    pb(w, s.rejectedNormalContact); pv(w, s.rejectedNormalContactPoint);
}
static void pRTS(Words &w, const CSceneVehicleCar::SSimulationWheel::SRealTimeState &r) {
    pf(w, r.damperAbsorb); pf(w, r.damperVelocity); pf(w, r.maxReplacementY);
    pm(w, r.visualRotation); pm(w, r.contactFrame); pv(w, r.latestContactPoint);
    pf(w, r.wheelAngularSpeed); pb(w, r.contactPresent); pu(w, static_cast<uint64_t>(r.contactMaterial));
    pb(w, r.slipping); pv(w, r.peerZAxisInCarLocal); pu(w, r.contactNormalSampleCount);
    pv(w, r.accumulatedContactNormal); pf(w, r.wheelSpinAngle); pf(w, r.currentVisualSteerAngle);
    pf(w, r.targetVisualSteerAngle); pb(w, r.rejectedNormalContact); pv(w, r.rejectedNormalContactPoint);
}
static void pWheel(Words &w, const CSceneVehicleCar::SSimulationWheel &s) {
    pb(w, s.killsLateralSpeedOnContact);
    pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
    pf(w, s.rollingRadius);
    pIso(w, s.surfaceHandler.currentIso);
    pIso(w, s.surfaceHandler.restIso);
    pv(w, s.forceApplicationPoint);
    pRTS(w, s.realTimeState);
    pWS(w, s.previousPhysicsState);
    pWS(w, s.currentPhysicsState);
    pWS(w, s.previousAsyncState);
    pWS(w, s.asyncState);
}
static void pVS(Words &w, const CSceneVehicle::SVehicleState &s) {
    pf(w, s.forwardSpeed); pf(w, s.sideSpeed); pf(w, s.steeringControl);
    pf(w, s.lowSpeedGateA); pf(w, s.lowSpeedGateB);
    pu(w, s.turboActive); pf(w, s.turboProgressRatio); pu(w, s.wheelSpeedOverrideActive);
    pf(w, s.surfaceFeedbackAccumulator); pf(w, s.feedbackSideSpringValue);
    pf(w, s.feedbackForwardSpringValue); pf(w, s.feedbackRamp1); pf(w, s.feedbackRamp0);
    pIso(w, s.corpusIso); pu(w, s.vehicleEvent0Value); pu(w, s.waterSplashEventCounter);
    pv(w, s.localLinearSpeed); pf(w, s.materialFeedbackSpeed); pf(w, s.materialFeedbackIntensity);
}
static void pVSC(Words &w, const CSceneVehicleCar::SVehicleCarState &s) {
    pVS(w, s);
    pf(w, s.engineInputMemory); pb(w, s.airControlRefreshMemory);
    pu(w, static_cast<uint64_t>(s.engineControlState)); pu(w, static_cast<uint64_t>(s.shiftDirection));
    pb(w, s.hasWheelContact); pb(w, s.hasBodyContact); pf(w, s.bodyContactVerticalAngle);
    pb(w, s.bodyContactZPositive); pf(w, s.bodyContactHorizontalAngle); pb(w, s.noGroundFrictionGuard);
}
static void pControls(Words &w, const CSceneVehicleCar::SControls &c) {
    pf(w, c.lowSpeedGateA); pf(w, c.lowSpeedGateB); pf(w, c.steeringControl);
    pf(w, c.specialContactResponseGate); pf(w, c.currentSteering); pb(w, c.forcedLowSpeedFriction);
    pu(w, static_cast<uint64_t>(c.specialContactResponseMode)); pb(w, c.noGroundFrictionGuard);
}
static void pFeedback(Words &w, const CSceneVehicleCar::SFeedback &f) {
    pSpr(w, f.forwardSpring); pSpr(w, f.sideSpring);
    pf(w, f.ramp0); pf(w, f.ramp1); pf(w, f.springDriveLimit); pf(w, f.springVelocityLimit);
    pf(w, f.springValueLimit); pf(w, f.surfaceAccumulator);
}
static void pIntegration(Words &w, const CSceneVehicleCar::SIntegration &i) {
    pb(w, i.updateWheelVisuals); pb(w, i.integrateWheels); pb(w, i.integrateEngine);
    pb(w, i.zeroHorizontalSpeed); pb(w, i.speedBlocked); pb(w, i.speedBlockedSecondary);
}
static void pEngine(Words &w, const CSceneVehicleCar::SEngine &e) {
    pf(w, e.engineInputMax); pf(w, e.lowSpeedFeedbackGateScale); pf(w, e.lowSpeedFeedbackFrictionScale);
    pf(w, e.lowSpeedFeedbackForce); pf(w, e.engineInputMemory); pf(w, e.targetTransmissionInput);
    pf(w, e.slipRpmScale); pf(w, e.shiftCooldown); pb(w, e.useLowSpeedGateB);
    pu(w, static_cast<uint64_t>(static_cast<uint32_t>(e.gearIndex)));
}
static void pTurbo(Words &w, const CSceneVehicleCar::STurbo &t) {
    pu(w, t.rouletteTickOrigin); pf(w, t.progressRatio); pf(w, t.impulseScale);
    pu(w, t.startTick); pu(w, t.endTick); pu(w, static_cast<uint64_t>(t.type)); pf(w, t.type2Phase);
}
static void pAir(Words &w, const CSceneVehicleCar::SAirControl &a) {
    pb(w, a.refreshMemory); pu(w, a.memoryTick); pv(w, a.memoryAngular);
}
static void pContacts(Words &w, const CSceneVehicleCar::SContacts &c) {
    pu(w, static_cast<uint64_t>(c.bodyImpactState));
    pu(w, static_cast<uint64_t>(c.lastBodyContactMaterial));
    pu(w, static_cast<uint64_t>(c.lastWheelContactMaterial));
    pb(w, c.bodyContactPresent); pb(w, c.lateralSlowDownContactActive);
    pu(w, c.lateralSlowDownLastTick); pu(w, c.specialContactImpulseCooldownUntil);
    pu(w, static_cast<uint64_t>(c.frontWheelImpactState));
    pu(w, static_cast<uint64_t>(c.rearWheelImpactState));
    pu(w, static_cast<uint64_t>(c.peakRearWheelImpactState));
    pu(w, static_cast<uint64_t>(c.peakFrontWheelImpactState));
    pu(w, static_cast<uint64_t>(c.peakBodyImpactState));
    pu(w, static_cast<uint64_t>(c.peakWheelImpactMaterial));
    pu(w, static_cast<uint64_t>(c.peakBodyImpactMaterial));
    pf(w, c.frontWheelImpactBucket); pf(w, c.rearWheelImpactBucket); pf(w, c.bodyImpactBucket);
    pu(w, c.wheelContactCount); pu(w, c.bodyContactCount);
    pv(w, c.bodyContactPointSum); pv(w, c.bodyContactNormalSum);
}
static void pRadius(Words &w, const CSceneVehicleCar::SRadiusSteeringState &r) {
    pf(w, r.steerAngle); pf(w, r.previousSteerSign); pu(w, static_cast<uint64_t>(r.phase));
}
static void pSlip(Words &w, const CSceneVehicleCar::SSlipMemoryState &s) {
    pb(w, s.active); pu(w, s.lastTick); pu(w, s.startTick); pu(w, s.elapsedTicks);
    pu(w, s.steeringMemoryTick); pb(w, s.steeringMemorySlip);
}
static void pGeared(Words &w, const CSceneVehicleCar::SGearedDriveState &g) {
    pu(w, static_cast<uint64_t>(g.engineState)); pu(w, static_cast<uint64_t>(g.burnoutPhase));
    pb(w, g.wheelSpeedOverrideActive); pIso(w, g.frameIso); pv(w, g.scaledCurrentForce);
    pv(w, g.burnoutCenter); pf(w, g.burnoutBaseRadius); pf(w, g.burnoutTargetRadius);
    pu(w, g.burnoutStartTick); pu(w, g.burnoutExitStartTick); pv(w, g.burnoutContactNormal);
    pf(w, g.burnoutDirection); pv(w, g.localSpeed); pf(w, g.activeSteerSlowDownScale);
    pb(w, g.wheelDriveSpeedInhibited); pb(w, g.inputWindowExceeded);
    pu(w, static_cast<uint64_t>(g.shiftDirection)); pf(w, g.wheelLongitudinalSpan);
}
static void pAccum(Words &w, const CSceneVehicleCar::SForceAccumulators &a) { pv(w, a.force); pv(w, a.impulse); }

// The runtime clone: the vehicle fields the clone carries, then the car fields. Lean: rClone / oClone.
static void pCloneFull(Words &w, const CSceneVehicleCar::RuntimeClone &k) {
    pb(w, k.vehicle.updateAsync); pb(w, k.vehicle.networked); pu(w, k.vehicle.predictionDelayTicks);
    pf(w, k.vehicle.asyncPeriodSeconds);
    pu(w, k.wheels.size());
    for (const auto &s : k.wheels) pWheel(w, s);
    pControls(w, k.controls);
    pFeedback(w, k.feedback);
    pf(w, k.linearSpeedCap);
    pIntegration(w, k.integration);
    pVSC(w, k.frameHistory.physicsPrevious);
    pVSC(w, k.frameHistory.physicsCurrent);
    pVSC(w, k.frameHistory.asyncCurrent);
    pVSC(w, k.frameHistory.asyncPrevious);
    pEngine(w, k.engine);
    pf(w, k.reverseGearSpeedThreshold);
    pTurbo(w, k.turbo);
    pAir(w, k.airControl);
    pContacts(w, k.contacts);
    pRadius(w, k.radiusSteering);
    pSlip(w, k.slipMemory);
    pGeared(w, k.gearedDrive);
    pu(w, k.lastComputeForcesTick);
    for (const auto &s : k.dynaPartSprings) pSpr(w, s);
    pAccum(w, k.forceAccumulators);
}


static void pMaterial(Words &w, const CSceneVehicleMaterial &m) {
    pFloats(w, {m.blendableVals.x, m.blendableVals.y, m.blendableVals.z, m.blendableVals.w});
    pu(w, m.fakeContactBitmap ? 1u : 0u);
    pFloats(w, {m.fakeContactPeriodX, m.fakeContactPeriodZ, m.fakeContactSpeedScale,
                m.fakeContactDepthMax, m.feedbackSpeedDivisor, m.feedbackScale});
    pu(w, m.materialNaturalId);
}
// A fake-contact texture as CSceneVehicleCar::CreateFakeContacts samples it: available (in system
// memory, or regenerated: the call the simulation makes on first use), size, and *GetPixel(x, y) for
// every pixel, row by row.
static void pFakeContactBitmap(Words &w, CPlugBitmap *bitmap) {
    CPlugFileImg *image = bitmap->Image();
    bool available = image->IsInSystemMemory() != 0 || bitmap->ReGenerate() != 0;
    image = bitmap->Image();
    pb(w, available);
    u32 width = available ? (u32)image->Width() : 0u, height = available ? (u32)image->Height() : 0u;
    pu(w, width); pu(w, height);
    for (u32 y = 0; y < height; ++y)
        for (u32 x = 0; x < width; ++x) pu(w, *image->GetPixel(x, y));
}
static void pContainer(Words &w, const CSceneVehicleMaterialContainer &c) {
    pu(w, c.materials.size());
    for (const auto &m : c.materials) pMaterial(w, *m);
    for (const auto &m : c.materials)
        if (m->fakeContactBitmap) pFakeContactBitmap(w, m->fakeContactBitmap);
}
static void pStructWheel(Words &w, const CSceneVehicleStruct::SSimulationWheel &s) {
    u32 number = 0;
    if (s.surfaceId.Id().TryGetNumber(number)) pu(w, number + 1u);
    else pu(w, 0u);
    pb(w, s.killsLateralSpeedOnContact);
    pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
}
static void pStruct(Words &w, const CSceneVehicleStruct &s) {
    pu(w, s.simulationWheels.size());
    for (const auto &x : s.simulationWheels) pStructWheel(w, x);
    pSlot(w, s.feedbackRamp1Curve);
    pSlot(w, s.feedbackRamp0Curve);
    pSlot(w, s.default30To100Curve);
}

// ---- the live runtime: the Step wrapper (linker --wrap) -------------------------------------------
// ReplaySimulationRuntime::State is private to replay_simulation_runtime.cpp; the mirror below repeats its
// member list (checked at run time against the public state view).
struct StateMirror : CHmsCollisionSubstepObserver {
  struct Snapshot {
    ReplaySimulationRuntime::RuntimeClone runtime;
    CTrackManiaRace::RuntimeClone race;
  };
  void BeforeCollisionSubstep(CHmsCorpus &, float) override {}
  void AfterCollisionSubstep(CHmsCorpus &, float) override {}
  ReplayPhysicsWorld world;
  ReplayEnvironment environment;
  ReplayVehicleBody body;
  ReplayVehicleSimulation vehicle;
  CTrackManiaRace &race;
  forevervalidator::SimulationBackend backend;
  const ReplaySimulationDefinition *definition = nullptr;
  bool staticSceneReady = false;
  bool firstStep = true;
  bool stuntsEnabled = false;
  ReplaySimulationRuntime::Phase phase = ReplaySimulationRuntime::Phase::Detached;
  forevervalidator::simulation::OptimizedCpuVehicleForceContext optimizedCpuVehicleForces;
  std::unique_ptr<OptimizedCpuStaticSurfaceTransformCache> optimizedCpuStaticTransforms;
  std::optional<forevervalidator::FinishTimeEstimate> finishTime;
  bool captureFinishTransition = false;
  bool finishTransitionFound = false;
  bool finishBeforeSubstep = false;
  double finishElapsedSeconds = 0.0;
  double finishSubstepStartSeconds = 0.0;
  float finishSubstepDurationSeconds = 0.0f;
  std::optional<Snapshot> finishSubstepSnapshot;
  Snapshot finishTickSnapshot;
};

static ReplaySimulationRuntime *g_rt = nullptr;
static std::vector<ReplayControlTick> g_log;  // every executed control tick, in execution order

extern "C" ReplaySimulationStepExecution __real__ZN23ReplaySimulationRuntime4StepERK17ReplayControlTick(
    ReplaySimulationRuntime *self, const ReplayControlTick &tick);
extern "C" ReplaySimulationStepExecution __wrap__ZN23ReplaySimulationRuntime4StepERK17ReplayControlTick(
    ReplaySimulationRuntime *self, const ReplayControlTick &tick) {
  g_rt = self;
  g_log.push_back(tick);
  return __real__ZN23ReplaySimulationRuntime4StepERK17ReplayControlTick(self, tick);
}
static StateMirror *mirror() { return reinterpret_cast<StateMirror *>(g_rt->state_.get()); }

// ---- registries (heap ids) ------------------------------------------------------------------------
template <class T>
struct Idx {
  std::vector<T *> v;
  std::unordered_map<const void *, long> m;
  long add(T *p) {
    if (!p) return -1;
    auto it = m.find((const void *)p);
    if (it != m.end()) return it->second;
    m[(const void *)p] = (long)v.size();
    v.push_back(p);
    return (long)v.size() - 1;
  }
  long id(const void *p) const {
    if (!p) return -1;
    auto it = m.find(p);
    return it == m.end() ? -1 : it->second;
  }
  size_t size() const { return v.size(); }
  void clear() { v.clear(); m.clear(); }
};
struct Reg {
  Idx<CHmsItem> items;
  Idx<CHmsCorpus> corpuses;
  Idx<CHmsZoneDynamic> zones;
  Idx<CHmsForceField> fields;
  std::vector<int> fieldKinds;
  Idx<CPlugSolid> solids;
  Idx<CPlugTree> trees;
  Idx<CHmsCollisionManager::SZone> collZones;
  Idx<CHmsCollisionBuffer> buffers;  // rebuilt for every state
  Idx<CSceneMobil> mobils;
  size_t Sitems = 0, Scorp = 0, Ssol = 0, Strees = 0;
};
static Reg R;

static long treeId(const CPlugTree *t) { return R.trees.id(t); }
static long corpusId(const CHmsCorpus *c) { return R.corpuses.id(c); }
static long itemId(const CHmsItem *i) { return R.items.id(i); }
static long zoneId(const CHmsZoneDynamic *z) { return R.zones.id(z); }
static long zoneIdBase(const CHmsZone *z) {
  for (size_t k = 0; k < R.zones.size(); ++k)
    if ((const CHmsZone *)R.zones.v[k] == z) return (long)k;
  return -1;
}
static long fieldId(const CHmsForceField *f) { return R.fields.id(f); }
static long collZoneId(const CHmsCollisionManager::SZone *z) { return R.collZones.id(z); }
static long solidId(const CPlugSolid *s) { return R.solids.id(s); }
static long bufferId(const CHmsCollisionBuffer *b) { return R.buffers.id(b); }
static long mobilId(const CSceneMobil *m) { return R.mobils.id(m); }
static long pairId(const CHmsItem::SHmsCollisionGroupPair *p) {
  if (!p) return -1;
  u32 count = 0;
  const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
  for (u32 k = 0; k < count; ++k)
    if (p == &table[k]) return (long)k;
  return -1;
}
// Callback identity: 3 * mobil + type (Forever.Engine.bindingId).
static long cbIdOf(const CHmsItem *it, const CHmsItem::CCallback *cb, uint32_t type) {
  if (!cb) return -1;
  if (cb->GetType() != (CHmsItem::ECallback)type) { fprintf(stderr, "callback type mismatch\n"); std::abort(); }
  long m = mobilId(it->sceneMobilOwner);
  if (m < 0) { fprintf(stderr, "item has a callback but no registered mobil owner\n"); std::abort(); }
  return 3 * m + (long)type;
}

// ---- encoding (the style of harness/coll_vectors.cpp) ---------------------------------------------
struct Enc {
  Words w;
  void u(uint64_t x) { if (x == UINT64_MAX) { fprintf(stderr, "unregistered id\n"); std::abort(); } w.push_back(x); }
  void f(float x) { w.push_back(fbits(x)); }
  void b(bool x) { w.push_back(x ? 1 : 0); }
  void v3(const GmVec3 &a) { f(a.x); f(a.y); f(a.z); }
  void v4(const GmVec4 &a) { f(a.x); f(a.y); f(a.z); f(a.w); }
  void m3(const GmMat3 &m) { v3(m.basisX); v3(m.basisY); v3(m.basisZ); }
  void iso(const GmIso4 &t) { m3(t.rotation); v3(t.translation); }
  void box(const GmBoxAligned &x) { v3(x.center); v3(x.halfExtents); }
  void quat(const GmQuat &q) { f(q.w); f(q.x); f(q.y); f(q.z); }
  void opt(long k) { u(k < 0 ? 0 : (uint64_t)k + 1); }
  void list(const std::vector<long> &ids) { u(ids.size()); for (long k : ids) u((uint64_t)k); }
};

static void encProps(Enc &e, const CHmsItem::Properties &p) {
  e.u((uint32_t)p.contactInterest);
  e.u((uint32_t)p.collisionGroup);
  e.u((uint32_t)p.dynamicType);
  e.b(p.active);
  e.b(p.collisionStatic);
  e.b(p.kinematicOnly);
  e.b(p.forcePointDynamicCollisionResponse);
  e.b(p.visionStatic);
  e.b(p.background);
  e.b(p.zombie);
  e.b(p.occluderForLightMap);
  e.b(p.shadowTexCastedEnabled);
  e.b(p.shadowFakeEnabled);
  e.b(p.lightLensFlareEnabled);
  e.b(p.lightEmitter);
  e.u(p.shadowTexCastedCount);
  e.u(p.shadowCasterGroupMask);
  e.u(p.shadowReceiverGroupMask);
}
static void encState(Enc &e, const CHmsDyna::CHmsStateDyna &s) {
  e.quat(s.rotationQuat); e.m3(s.rotation); e.v3(s.position); e.v3(s.linearSpeed);
  e.v3(s.linearCorrectionSpeed); e.v3(s.angularSpeed); e.v3(s.force); e.v3(s.torque);
  e.m3(s.inverseInertiaWorld); e.b(s.tweakedLinearSpeedValid); e.v3(s.tweakedLinearSpeed);
}
static void encDyna(Enc &e, const CHmsDyna &d) {
  e.b(d.maxAngularSpeed.has_value());
  e.f(d.maxAngularSpeed.has_value() ? *d.maxAngularSpeed : 0.0f);
  const CHmsDynaParams &p = d.dynaParams;
  e.f(p.mass); e.m3(p.bodyInertiaLike); e.f(p.linearDampingScale); e.f(p.angularDampingScale);
  e.f(p.maxStepDistance); e.f(p.forceScale); e.v3(p.localCenterOfMass);
  encState(e, d.tempState); encState(e, d.writeState); encState(e, d.currentState);
  e.u(d.pendingCollisionReplacements_.size());
  for (const GmVec3 &v : d.pendingCollisionReplacements_) e.v3(v);
  e.b(d.isDynamicActive);
  e.u((uint32_t)d.dynamicType);
}
static void encGmSurf(Enc &e, const GmSurf *s) {
  if (auto p = dynamic_cast<const GmSurfSphere *>(s)) {
    e.u(0); e.u(s->material.Index()); e.f(p->radius);
  } else if (auto p = dynamic_cast<const GmSurfEllipsoid *>(s)) {
    e.u(1); e.u(s->material.Index()); e.v3(p->radii);
  } else if (auto p = dynamic_cast<const GmSurfBox *>(s)) {
    e.u(2); e.u(s->material.Index()); e.v3(p->center); e.v3(p->halfExtents);
  } else if (auto p = dynamic_cast<const GmSurfPolygon *>(s)) {
    e.u(3); e.u(s->material.Index()); e.u(p->vertexCount);
    for (int i = 0; i < 4; i++) e.v3(p->vertices[i]);
    e.v3(p->normal); e.b(p->backSide);
  } else {
    auto mp = dynamic_cast<const GmSurfMesh *>(s);
    e.u(4); e.u(s->material.Index());
    e.u(mp->vertices.size());
    for (const auto &v : mp->vertices) e.v3(v);
    e.u(mp->triangles.size());
    for (const auto &t : mp->triangles) {
      e.v3(t.normal); e.f(t.planeDistance);
      e.u(t.vertexIndex[0]); e.u(t.vertexIndex[1]); e.u(t.vertexIndex[2]);
      e.u(t.material.Index());
    }
    e.u(mp->octreeCells.size());
    for (const auto &c : mp->octreeCells) {
      e.u(c.SubtreeEntryCount()); e.box(c.Bounds());
      e.b(c.ContainsTriangle()); e.u(c.ContainsTriangle() ? c.TriangleIndex() : 0u);
    }
  }
}
static void encPlugSurface(Enc &e, const CPlugSurface &s) {
  e.b(s.geom != nullptr);
  if (s.geom != nullptr) {
    e.b(s.geom->HasDefaultData());
    e.box(s.geom->Bounds());
    e.b(s.geom->Surface() != nullptr);
    if (s.geom->Surface()) encGmSurf(e, s.geom->Surface());
  }
  e.u(s.materials.size());
  for (const auto &m : s.materials) {
    e.b(m.Get() != nullptr);
    e.u(m.Get() ? (uint32_t)m.Get()->SurfaceMaterialId() : 0u);
  }
}
static void encTree(Enc &e, const CPlugTree *t) {
  e.b(t->state_.collisionEnabled);
  e.b(t->state_.usesLocation);
  e.box(t->box);
  e.iso(t->localIso);
  e.b(t->surface.Get() != nullptr);
  if (t->surface.Get()) encPlugSurface(e, *t->surface.Get());
  std::vector<long> kids;
  for (const auto &c : t->children) kids.push_back(treeId(c.get()));
  e.list(kids);
}
static void encCell(Enc &e, const CHmsCollisionManager::SColOctreeCell &c) {
  e.u(c.SubtreeEntryCount());
  e.box(c.Bounds());
  e.b(c.ContainsSurface());
  if (c.ContainsSurface()) {
    const auto &s = c.SurfaceData();
    e.iso(s.location);
    e.opt(treeId(s.tree));
    e.opt(corpusId(s.corpus));
  }
}
static void encPhysCollision(Enc &e, const SHmsPhysicalCollision &c) {
  e.v3(c.separation); e.v3(c.impulseNormal); e.v3(c.contactPoint);
  e.u(c.localMaterialA.Index()); e.u(c.localMaterialB.Index());
  e.u((uint32_t)c.materialA); e.u((uint32_t)c.materialB);
  e.b(c.sphereMergePrimary); e.v3(c.extraNegated);
  e.opt(corpusId(c.CorpusA())); e.opt(treeId(c.TreeA()));
  e.opt(corpusId(c.CorpusB())); e.opt(treeId(c.TreeB()));
  e.opt(pairId(c.collisionGroupPair));
}
static void encBuffer(Enc &e, const CHmsCollisionBuffer &buf) {
  e.u(buf.collisions.size());
  for (const SHmsPhysicalCollision &c : buf.collisions) encPhysCollision(e, c);
}
static long groupIndexOf(const CHmsCollisionManager::SZone *cz, const CHmsCollisionManager::SGroup *g) {
  if (!g) return -1;
  for (u32 k = 0; k < CHmsCollisionManager_GroupCount; ++k)
    if (&cz->groups[k] == g) return (long)k;
  return -1;
}
static long ownedPos(const SHmsSphereBufferContact *c) {
  for (size_t z = 0; z < R.collZones.size(); ++z) {
    auto *cz = R.collZones.v[z];
    for (size_t k = 0; k < cz->ownedSphereContacts.size(); ++k)
      if (cz->ownedSphereContacts[k].contact.get() == c) return (long)k;
  }
  return -1;
}
static void encCollZone(Enc &e, const CHmsCollisionManager::SZone &cz, bool withStatic) {
  for (u32 g = 0; g < CHmsCollisionManager_GroupCount; ++g) {
    const CHmsCollisionManager::SGroup &gr = cz.groups[g];
    std::vector<long> all;
    for (CHmsCorpus *c : gr.allCorpuses) all.push_back(corpusId(c));
    e.list(all);
    e.u(gr.movingCorpuses.size());
    for (const auto &m : gr.movingCorpuses) { e.u((uint64_t)corpusId(m.corpus)); e.f(m.linearSpeedSquared); }
    e.u(gr.againstGroups.size());
    for (const auto &ag : gr.againstGroups) {
      e.opt(groupIndexOf(&cz, ag.targetGroup));
      e.opt(pairId(ag.collisionGroupPair));
      e.u(ag.collisionSchedule.pairs_.size());
      for (const auto &p : ag.collisionSchedule.pairs_) {
        e.u((uint64_t)corpusId(p.source)); e.u((uint64_t)corpusId(p.target)); e.b(p.enabled);
      }
    }
    if (withStatic) {
      e.u(gr.staticTrees.GetCount());
      for (u32 k = 0; k < gr.staticTrees.GetCount(); ++k) encCell(e, gr.staticTrees[k]);
    }
    e.u(gr.groupIndex);
    e.b(gr.disabled);
  }
  e.opt(pairId(cz.activeCollisionGroupPair));
  e.opt(corpusId(cz.activeCorpusA));
  e.opt(corpusId(cz.activeCorpusB));
  e.opt(bufferId(cz.activeCollisionBuffer));
  e.opt(groupIndexOf(&cz, cz.activeStaticTargetGroup));
  e.u(cz.zoneId);
  std::vector<long> reg;
  for (CHmsCorpus *c : cz.registeredCorpuses) reg.push_back(corpusId(c));
  e.list(reg);
  e.u(cz.nextCorpusRegistrationOrder);
  e.u(cz.ownedSphereContacts.size());
  for (const auto &o : cz.ownedSphereContacts) {
    e.opt(treeId(o.tree));
    e.u((uint64_t)bufferId(o.contact.get()));
    e.b(o.contact->queuedForMerge);
  }
  std::vector<long> queued;
  for (SHmsSphereBufferContact *s : cz.sphereBufferContacts) queued.push_back(ownedPos(s));
  e.list(queued);
  std::vector<long> bound;
  for (CHmsZoneDynamic *z : cz.boundDynamicZones) bound.push_back(zoneId(z));
  e.list(bound);
  e.b(cz.waterZone.enabled);
}
static void encCorpus(Enc &e, const CHmsCorpus *c) {
  e.iso(c->localIso);
  e.opt(itemId(c->item));
  e.b(c->dyna != nullptr);
  if (c->dyna) encDyna(e, *c->dyna);
  e.opt(zoneId(dynamic_cast<const CHmsZoneDynamic *>(c->zone_)));
  e.iso(c->queriedLocation);
  e.opt(collZoneId(c->collisionManagerZone));
  e.opt(c->collisionManagerGroup && c->collisionManagerZone
            ? groupIndexOf(c->collisionManagerZone, c->collisionManagerGroup) : -1);
  e.u(c->collisionManagerId.Value());
}
static void encItem(Enc &e, const CHmsItem *it) {
  encProps(e, it->properties);
  e.opt(it->solid.Get() ? solidId(it->solid.Get()) : -1);
  e.b(!it->portals.empty());
  std::vector<long> cs;
  for (CHmsCorpus *c : it->corpuses) cs.push_back(corpusId(c));
  e.list(cs);
  e.opt(mobilId(it->sceneMobilOwner));
  e.opt(cbIdOf(it, it->computeForcesCallback, 0));
  e.opt(cbIdOf(it, it->afterContactsCallback, 1));
  e.opt(cbIdOf(it, it->absorbContactCallback, 2));
}
static void encZone(Enc &e, const CHmsZoneDynamic *z) {
  e.f(z->linearDampingCoef_);
  e.f(z->angularDampingCoef_);
  std::vector<long> fl;
  for (CHmsForceField *f : z->forceFields_) fl.push_back(fieldId(f));
  e.list(fl);
  std::vector<long> dyn, zomb;
  for (CHmsCorpus *c : z->dynamicCorpuses_) dyn.push_back(corpusId(c));
  for (CHmsCorpus *c : z->zombieCorpuses_) zomb.push_back(corpusId(c));
  e.list(dyn);
  e.list(zomb);
  e.u((uint64_t)bufferId(&z->collisionBuffer_));
  e.opt(collZoneId(z->collisionManagerZone_));
  e.u(z->corpusesByCategory_.categories_.size());
  for (const auto &cat : z->corpusesByCategory_.categories_) {
    std::vector<long> ids;
    for (CHmsCorpus *c : cat) ids.push_back(corpusId(c));
    e.list(ids);
  }
  std::vector<long> build, light;
  for (CHmsCorpus *c : z->buildCorpuses_) build.push_back(corpusId(c));
  for (CHmsCorpus *c : z->lightEmitterCorpuses_) light.push_back(corpusId(c));
  e.list(build);
  e.list(light);
  e.u(z->waterPlaneEqs_.size());
  for (const GmVec4 &p : z->waterPlaneEqs_) { e.f(p.x); e.f(p.y); e.f(p.z); e.f(p.w); }
}
static void encField(Enc &e, const CHmsForceField *f, int kind) {
  e.opt(zoneIdBase(f->zone_));
  e.u((uint64_t)kind);
  if (kind == 1) {
    auto *u = static_cast<const CHmsForceFieldUniform *>(f);
    e.b(u->hasValue); e.v3(u->value);
  } else if (kind == 2) {
    auto *b = static_cast<const CHmsForceFieldBall *>(f);
    e.v3(b->center); e.f(b->radius); e.f(b->strength); e.box(b->bounds);
  }
}
static void encSolidParams(Enc &e, CPlugSolid *s) {
  const CPlugPhysicalParameters &p = s->Physical().Parameters();
  e.f(p.mass); e.m3(p.impulseInertia); e.f(p.linearFluidFriction); e.f(p.physicalResponseCoefA);
  e.f(p.physicalResponseCoefB); e.f(p.vehicleContactFeedbackScale); e.v3(p.localCenterOfMass);
}

// ---- discovery ------------------------------------------------------------------------------------
static void addTreeRec(CPlugTree *t) {
  if (!t || R.trees.id(t) >= 0) return;
  R.trees.add(t);
  for (const auto &c : t->children) addTreeRec(c.get());
}
static void addSolid(CPlugSolid *s) {
  if (!s || R.solids.id(s) >= 0) return;
  R.solids.add(s);
  addTreeRec(s->CollisionTree());
}
static void rebuildBuffers() {
  R.buffers.clear();
  for (size_t z = 0; z < R.zones.size(); ++z) R.buffers.add(&R.zones.v[z]->collisionBuffer_);
  for (size_t z = 0; z < R.collZones.size(); ++z)
    for (const auto &o : R.collZones.v[z]->ownedSphereContacts) R.buffers.add(o.contact.get());
}

struct Trigger {
  long mobil;
  uint32_t role;
  bool respawnCurrent;
  uint32_t blockId;
  std::optional<uint32_t> slot;
  std::optional<GmIso4> spawn;
};
static std::vector<Trigger> g_triggers;

static void discover(StateMirror *st) {
  CHmsZoneDynamic &zone = st->world.zone_;
  auto *cz = st->world.collisionZone_;
  CHmsCorpus *veh = &st->body.Corpus();
  CSceneVehicleCar &car = st->vehicle.Car();
  R.zones.add(&zone);
  R.collZones.add(cz);
  // static corpuses: the registration order of the collision zone, then anything else listed
  std::vector<CHmsCorpus *> stat;
  auto push = [&](CHmsCorpus *c) {
    if (c && c != veh && std::find(stat.begin(), stat.end(), c) == stat.end()) stat.push_back(c);
  };
  for (CHmsCorpus *c : cz->registeredCorpuses) push(c);
  for (u32 g = 0; g < CHmsCollisionManager_GroupCount; ++g) {
    for (CHmsCorpus *c : cz->groups[g].allCorpuses) push(c);
    for (const auto &m : cz->groups[g].movingCorpuses) push(m.corpus);
  }
  for (CHmsCorpus *c : zone.dynamicCorpuses_) push(c);
  for (CHmsCorpus *c : zone.zombieCorpuses_) push(c);
  for (const auto &cat : zone.corpusesByCategory_.categories_) for (CHmsCorpus *c : cat) push(c);
  // mobils: the car, then the checkpoint trigger owners in course order
  R.mobils.add(&car);
  ReplayStaticCorpusCollection *course = st->race.checkpointCourse;
  if (course) {
    for (u32 i = 0; i < course->Count(); ++i) {
      ReplayStaticCorpus *sc = course->CorpusAt(i);
      if (!sc->IsRaceTriggerMobil() || !sc->checkpointIdentity.has_value()) continue;
      CSceneMobil *m = sc->checkpointTrigger.MobilOwner();
      if (!m) continue;
      long mi = R.mobils.add(m);
      Trigger t;
      t.mobil = mi;
      t.role = (uint32_t)sc->checkpointIdentity->raceRole;
      t.respawnCurrent = sc->checkpointIdentity->respawnUsesCurrentTransform;
      const CGameCtnBlock *blk = sc->checkpointTrigger.BlockOwner();
      t.blockId = course->RaceBlockIdForCheckpointBlock(blk);
      t.slot = course->CheckpointSlotForBlock(blk);
      if (const GmIso4 *s = course->SpawnIsoForCheckpointBlock(blk)) t.spawn = *s; else t.spawn.reset();
      g_triggers.push_back(t);
    }
  }
  // static corpuses -> corpuses, items, solids, trees
  for (CHmsCorpus *c : stat) R.corpuses.add(c);
  R.Scorp = R.corpuses.size();
  for (CHmsCorpus *c : stat) {
    if (c->item) { R.items.add(c->item); addSolid(c->item->solid.Get()); }
  }
  // owners of static items must be known mobils
  for (size_t k = 0; k < R.items.size(); ++k) {
    CSceneMobil *o = R.items.v[k]->sceneMobilOwner;
    if (o && mobilId(o) < 0) R.mobils.add(o);
  }
  // mobil own items (the car's own item is not the body item)
  for (size_t m = 0; m < R.mobils.size(); ++m) {
    CSceneMobil *mb = R.mobils.v[m];
    if (mb->hmsItem) R.items.add(mb->hmsItem.get());
    for (CHmsItem *ti : mb->triggerPhysicsItems) R.items.add(ti);
  }
  // static cell trees (surfaces located in static trees)
  for (u32 g = 0; g < CHmsCollisionManager_GroupCount; ++g)
    for (u32 k = 0; k < cz->groups[g].staticTrees.GetCount(); ++k) {
      const auto &c = cz->groups[g].staticTrees[k];
      if (c.ContainsSurface()) addTreeRec(c.SurfaceData().tree);
    }
  R.Sitems = R.items.size();
  R.Ssol = R.solids.size();
  R.Strees = R.trees.size();
  // vehicle objects last
  R.corpuses.add(veh);
  R.items.add(&st->body.Item());
  addSolid(&st->body.Solid());
  for (const auto &wb : st->vehicle.wheelSurfaces_.wheelBindings) addTreeRec(wb.ownedLocalTree.get());
  for (u32 i = 0; i < car.WheelGetCount(); ++i) addTreeRec(car.WheelAt(i).surfaceHandler.Tree());
}

// ---- the world, the map and the dynamic overlay ----------------------------------------------------
static void encWorldFull(Enc &e) {
  rebuildBuffers();
  e.u(R.items.size());
  for (CHmsItem *it : R.items.v) encItem(e, it);
  e.u(R.corpuses.size());
  for (CHmsCorpus *c : R.corpuses.v) encCorpus(e, c);
  e.u(R.zones.size());
  for (auto *z : R.zones.v) encZone(e, z);
  e.u(R.fields.size());
  for (size_t k = 0; k < R.fields.size(); ++k) encField(e, R.fields.v[k], R.fieldKinds[k]);
  e.u(R.solids.size());
  for (CPlugSolid *s : R.solids.v) encSolidParams(e, s);
  e.u(R.solids.size());
  for (CPlugSolid *s : R.solids.v) e.opt(treeId(s->CollisionTree()));
  e.u(R.trees.size());
  for (CPlugTree *t : R.trees.v) encTree(e, t);
  e.u(R.collZones.size());
  for (auto *z : R.collZones.v) encCollZone(e, *z, true);
  e.u(R.buffers.size());
  for (CHmsCollisionBuffer *b : R.buffers.v) encBuffer(e, *b);
  // callback kinds: 3 per mobil
  e.u(3 * R.mobils.size());
  for (size_t m = 0; m < R.mobils.size(); ++m) { e.u(0); e.u(1); e.u(2); }
}

static void encRace(Enc &e, CTrackManiaRace &race) {
  auto c = race.CaptureRuntimeClone();
  e.iso(c.player.info_.previousSpawnIso_);
  e.iso(c.player.info_.currentSpawnIso_);
  e.b(c.player.info_.preparedEvent_);
  e.u(c.checkpointSlotsPassed.size());
  for (auto b : c.checkpointSlotsPassed) e.u(b);
  e.b(c.playerSpawnLocation.has_value());
  e.iso(c.playerSpawnLocation.has_value() ? *c.playerSpawnLocation : GmIso4{});
  e.b(c.lastAcceptedSpawnLocation.has_value());
  e.iso(c.lastAcceptedSpawnLocation.has_value() ? *c.lastAcceptedSpawnLocation : GmIso4{});
  e.b(c.currentSpawnLocationInitialized);
  e.b(race.currentTransformCheckpointFreewheelClearEnabled_);
  e.u(c.preparedEventTimeMs);
  e.b(c.replayPlayMode == EChallengePlayMode::Shortcut);
  e.u(c.replayNbLaps);
  const auto &p = c.progress;
  e.u(p.installedTriggerCount); e.u(p.preparedEventCount); e.u(p.checkpointCount); e.u(p.finishCount);
  e.u(p.freewheelClearCount); e.u(p.lastBlockRole); e.u(p.lastPrepareTimeMs); e.u(p.lastAcceptedBlockId);
  e.u(p.lastContactBlockId); e.u(p.currentLapCheckpointCount); e.u(p.totalCheckpointEventCount);
  e.u(p.completedLapCount); e.u(p.requiredLapCount); e.u(p.requiredCheckpointCount); e.b(p.raceCompleted);
  e.u(c.acceptedCheckpointEvents.size());
  for (const auto &ev : c.acceptedCheckpointEvents) {
    e.u(ev.checkpointSlot); e.u(ev.checkpointIndex); e.u(ev.lap); e.u(ev.eventIndex); e.b(ev.finish);
  }
  e.u(c.acceptedCheckpointEventCount);
}

static CSceneVehicleCarTuning *activeTuning(StateMirror *st) {
  return st->vehicle.Car().Tunings()->ActiveTuning();
}

// The dynamic overlay (Lean: encodeDyn / decodeDyn).
static Words encDyn() {
  StateMirror *st = mirror();
  rebuildBuffers();
  Enc e;
  auto clone = st->world.CaptureRuntimeClone();
  e.u(clone.schemePeriodMs); e.u(clone.tickTimeMs);
  e.b(st->firstStep); e.b(st->stuntsEnabled);
  e.b(st->finishTime.has_value());
  e.u(st->finishTime ? st->finishTime->lowerBoundNs : 0);
  e.u(st->finishTime ? st->finishTime->upperBoundNs : 0);
  e.u(st->finishTime ? st->finishTime->estimatedNs : 0);
  // heap overlays
  e.u(R.items.size() - R.Sitems);
  for (size_t k = R.Sitems; k < R.items.size(); ++k) encItem(e, R.items.v[k]);
  e.u(R.corpuses.size() - R.Scorp);
  for (size_t k = R.Scorp; k < R.corpuses.size(); ++k) encCorpus(e, R.corpuses.v[k]);
  e.u(R.zones.size());
  for (auto *z : R.zones.v) encZone(e, z);
  e.u(R.fields.size());
  for (size_t k = 0; k < R.fields.size(); ++k) encField(e, R.fields.v[k], R.fieldKinds[k]);
  e.u(R.solids.size() - R.Ssol);
  for (size_t k = R.Ssol; k < R.solids.size(); ++k) {
    encSolidParams(e, R.solids.v[k]);
    e.opt(treeId(R.solids.v[k]->CollisionTree()));
  }
  e.u(R.trees.size() - R.Strees);
  for (size_t k = R.Strees; k < R.trees.size(); ++k) encTree(e, R.trees.v[k]);
  e.u(R.collZones.size());
  for (auto *z : R.collZones.v) encCollZone(e, *z, false);
  e.u(R.buffers.size());
  for (CHmsCollisionBuffer *b : R.buffers.v) encBuffer(e, *b);
  // mobil flags
  e.u(R.mobils.size());
  for (CSceneMobil *m : R.mobils.v) { e.b(m->absorbContactEnabled); e.b(m->physicsUpdatesEnabled); }
  // car
  CSceneVehicleCar &car = st->vehicle.Car();
  CSceneVehicleCar::RuntimeClone cc;
  car.CaptureRuntimeClone(cc);
  pCloneFull(e.w, cc);
  for (u32 i = 0; i < car.WheelGetCount(); ++i) e.opt(treeId(car.WheelAt(i).surfaceHandler.Tree()));
  // car extras (not in pCloneFull): vehicle events, water state, state sample window, peer / source corpus ids
  for (int i = 0; i < 2; ++i) { e.b(cc.vehicle.vehicleEvents[i].initialized); e.u(cc.vehicle.vehicleEvents[i].value); }
  e.v3(cc.vehicle.water.boxLocal.center); e.v3(cc.vehicle.water.boxLocal.halfExtents);
  e.b(cc.vehicle.water.splashPending); e.v3(cc.vehicle.water.splashLocalSpeed);
  e.b(cc.vehicle.stateSampleWindow.has_value());
  e.u(cc.vehicle.stateSampleWindow ? cc.vehicle.stateSampleWindow->previousTick : 0);
  e.u(cc.vehicle.stateSampleWindow ? cc.vehicle.stateSampleWindow->currentTick : 0);
  for (const auto &w : cc.wheels) e.u(w.realTimeState.peerCorpusId.Value());
  e.u(cc.turbo.sourceCorpusId.Value());
  // tuning, struct curves
  pT(e.w, *activeTuning(st));
  const CSceneVehicleStruct &vs = car.vehicleStruct->get();
  pSlot(e.w, vs.feedbackRamp1Curve);
  pSlot(e.w, vs.feedbackRamp0Curve);
  pSlot(e.w, vs.default30To100Curve);
  encRace(e, st->race);
  e.u(st->vehicle.wheelSurfaces_.wheelBindings.size());
  for (const auto &wb : st->vehicle.wheelSurfaces_.wheelBindings) e.b(wb.movedByUpdateSurface);
  return e.w;
}

static Words encMap() {
  StateMirror *st = mirror();
  CSceneVehicleCar &car = st->vehicle.Car();
  Enc e;
  e.u(1);  // version
  e.u(R.Sitems); e.u(R.Scorp); e.u(R.Ssol); e.u(R.Strees);
  encWorldFull(e);
  rebuildBuffers();
  e.u(zoneId(&st->world.zone_));
  e.u(R.items.id(&st->body.Item())); e.u(R.corpuses.id(&st->body.Corpus()));
  e.u(R.solids.id(&st->body.Solid())); e.opt(treeId(st->body.Solid().CollisionTree()));
  e.u(st->vehicle.wheelSurfaces_.wheelBindings.size());
  for (const auto &wb : st->vehicle.wheelSurfaces_.wheelBindings) e.opt(treeId(wb.ownedLocalTree.get()));
  e.f(st->definition->environment.zoneLinearDampingCoefficient);
  e.f(st->definition->environment.zoneAngularDampingCoefficient);
  e.u(R.fields.size());
  for (size_t k = 0; k < R.fields.size(); ++k) e.u(k);
  e.u(R.mobils.size());
  for (CSceneMobil *m : R.mobils.v) {
    e.opt(itemId(m->hmsItem.get()));
    e.opt(itemId(m->attachedPhysicsItem));
    e.u(m->triggerPhysicsItems.size());
    for (CHmsItem *t : m->triggerPhysicsItems) e.u(itemId(t));
    e.b(m->replayMotionChangesLocations);
    e.b(m->replayCollisionUsesInitialTransform);
  }
  e.u(g_triggers.size());
  for (const Trigger &t : g_triggers) {
    e.u(t.mobil); e.u(t.role); e.b(t.respawnCurrent); e.u(t.blockId);
    e.b(t.slot.has_value()); e.u(t.slot ? *t.slot : 0);
    e.b(t.spawn.has_value()); e.iso(t.spawn ? *t.spawn : GmIso4{});
  }
  pT(e.w, *activeTuning(st));
  pStruct(e.w, car.vehicleStruct->get());
  pContainer(e.w, *car.MaterialContainer());
  e.u(car.materialRemap.size());
  for (u32 r : car.materialRemap) e.u(r);
  for (int i = 0; i < 4; ++i) {
    u32 n = 0;
    if (car.dynaParts[i].id.TryGetNumber(n)) e.u((uint64_t)n + 1); else e.u(0);
  }
  return e.w;
}

// Hash of the static part (entries below the S counts, and the static octree cells) to prove it never changes.
static uint64_t fnv(const Words &w, uint64_t h = 1469598103934665603ull) {
  for (uint64_t x : w) { h ^= x; h *= 1099511628211ull; }
  return h;
}
static std::array<uint64_t, 5> staticDigest() {
  rebuildBuffers();
  std::array<uint64_t, 5> d{};
  { Enc e; for (size_t k = 0; k < R.Sitems; ++k) encItem(e, R.items.v[k]); d[0] = fnv(e.w); }
  { Enc e; for (size_t k = 0; k < R.Scorp; ++k) encCorpus(e, R.corpuses.v[k]); d[1] = fnv(e.w); }
  { Enc e; for (size_t k = 0; k < R.Ssol; ++k) { encSolidParams(e, R.solids.v[k]); e.opt(treeId(R.solids.v[k]->CollisionTree())); } d[2] = fnv(e.w); }
  { Enc e; for (size_t k = 0; k < R.Strees; ++k) encTree(e, R.trees.v[k]); d[3] = fnv(e.w); }
  { Enc e; for (u32 g = 0; g < CHmsCollisionManager_GroupCount; ++g) {
      auto &gr = R.collZones.v[0]->groups[g];
      for (u32 k = 0; k < gr.staticTrees.GetCount(); ++k) encCell(e, gr.staticTrees[k]);
    } d[4] = fnv(e.w); }
  return d;
}

static void encTick(Words &w, const ReplayControlTick &t) {
  pu(w, t.periodMs); pu(w, t.timeMs); pb(w, t.observe);
  pb(w, t.actions.establishRaceSpawn); pb(w, t.actions.suppressVehicleForceCallbacks);
  pb(w, t.actions.enableRaceSimulation); pb(w, t.actions.resetAtRaceStart);
  pb(w, t.actions.enableStuntsSimulation); pb(w, t.actions.finishRace);
  pu(w, t.actions.stuntsTimeLimitMs); pu(w, t.actions.respawnAtCheckpointCount);
  pf(w, t.controls.lowSpeedGateA); pf(w, t.controls.lowSpeedGateB); pf(w, t.controls.steering);
}

// ---- script (uberlab's ParseScript) ---------------------------------------------------------------
template <class Rr>
static auto &Need(Rr &&r, const char *what) {
  if (!r) { fprintf(stderr, "FAIL %s: %s\n", what, r.Error().diagnostic.c_str()); exit(2); }
  return r.Value();
}
static std::vector<PhysicsSandboxInputEvent> ParseScript(const std::string &path, const std::vector<PhysicsSandboxInputEvent> &canon) {
  std::vector<PhysicsSandboxInputEvent> out;
  int origin = 0;
  for (auto &e : canon) if (e.action == PhysicsSandboxInputAction::RaceRunning) { origin = e.timeMs; break; }
  for (auto &e : canon) if (e.timeMs < origin || e.action == PhysicsSandboxInputAction::RaceRunning || e.action == PhysicsSandboxInputAction::FinishLine) out.push_back(e);
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    auto h = line.find('#'); if (h != std::string::npos) line = line.substr(0, h);
    std::istringstream ss(line);
    double t; std::string cmd, val;
    if (!(ss >> t >> cmd >> val)) continue;
    PhysicsSandboxInputEvent e;
    e.timeMs = origin + (int)std::lround(t * 1000.0) + 10;
    if (cmd == "press" || cmd == "rel") {
      e.value.kind = PhysicsSandboxInputValueKind::Switch;
      e.value.switchState = cmd == "press" ? PhysicsSandboxSwitchState::Pressed : PhysicsSandboxSwitchState::Released;
      if (val == "up") e.action = PhysicsSandboxInputAction::Accelerate;
      else if (val == "down") e.action = PhysicsSandboxInputAction::Brake;
      else if (val == "left") e.action = PhysicsSandboxInputAction::SteerLeft;
      else if (val == "right") e.action = PhysicsSandboxInputAction::SteerRight;
      else continue;
    } else if (cmd == "steer" || cmd == "gas") {
      e.action = cmd == "steer" ? PhysicsSandboxInputAction::Steer : PhysicsSandboxInputAction::Gas;
      e.value.kind = PhysicsSandboxInputValueKind::Analog;
      e.value.analog = std::stoi(val);
    } else continue;
    out.push_back(e);
  }
  return out;
}

static void writeWords(FILE *f, const Words &w) {
  char buf[24];
  for (size_t i = 0; i < w.size(); ++i) {
    int n = snprintf(buf, sizeof buf, i ? " %llx" : "%llx", (unsigned long long)w[i]);
    fwrite(buf, 1, (size_t)n, f);
  }
}

int main(int argc, char **argv) {
  if (argc < 5) {
    fprintf(stderr, "usage: vtick_vectors PACKS MAP SCRIPT OUTDIR   (env: REPLAY, STARTS)\n");
    return 2;
  }
  std::string packs = argv[1];
  std::string chall = argv[2];
  std::string script = argv[3];
  std::string outdir = argc > 4 ? argv[4] : ".";
  PhysicsSandboxOptions opt;
  opt.backend = SimulationBackend::Reference;
  // REPLAY=<file.Replay.Gbx>: load a recorded replay (its own map and inputs) instead of map + script.
  const char *replayPath = getenv("REPLAY");
  opt.timelineMode = replayPath ? PhysicsSandboxTimelineMode::RecordedReplay : PhysicsSandboxTimelineMode::Canonical;
  // STARTS=a,b,c: start ticks of the vector lines (default 100,200,...,900).
  std::vector<int> starts;
  if (const char *ss = getenv("STARTS")) {
    std::stringstream in(ss);
    std::string tok;
    while (std::getline(in, tok, ',')) if (!tok.empty()) starts.push_back(std::stoi(tok));
  } else if (const char *ev = getenv("STARTS_EVERY")) {
    // every N ticks until the run ends (lines past the end of a replay are dropped)
    int every = atoi(ev);
    for (int n = 0; n <= 200000; n += every) starts.push_back(n);
  } else {
    for (int n = 100; n <= 900; n += 100) starts.push_back(n);
  }
  if (!replayPath) opt.simulationHorizonMs = 60000;
  auto pk = OpenInstalledPackDirectory(packs);
  if (!pk) { fprintf(stderr, "packs fail\n"); return 2; }
  auto sbr = CreatePhysicsSandbox(std::move(pk).Value(), opt);
  if (!sbr) { fprintf(stderr, "sandbox fail %s\n", sbr.Error().diagnostic.c_str()); return 2; }
  PhysicsSandbox sim = std::move(sbr).Value();
  if (replayPath) {
    auto rb = Need(ReadNativeReplayFile(replayPath, ReplayIdentity{replayPath}), "read replay");
    Need(sim.LoadReplay({rb.data(), rb.size()}, ReplayIdentity{replayPath}), "load replay");
    fprintf(stderr, "replay %s loaded\n", replayPath);
  } else {
  auto bytes = Need(ReadNativeReplayFile(chall, ReplayIdentity{chall}), "read map");
  Need(sim.LoadScenario({bytes.data(), bytes.size()}, ReplayIdentity{chall}), "load");
  auto canon = Need(sim.ReadInputs(), "canon");
  {
    auto ev = ParseScript(script, canon);
    std::stable_sort(ev.begin(), ev.end(), [](auto &a, auto &b) { return a.timeMs < b.timeMs; });
    Need(sim.ReplaceInputs(ev), "inputs");
    fprintf(stderr, "events %zu\n", ev.size());
  }
  }
  if (!g_rt) { fprintf(stderr, "no Step observed during load\n"); return 3; }
  auto v0 = Need(sim.ReadState(), "rs0");
  StateMirror *st = mirror();
  // layout check of the mirror against the public view
  {
    const auto f = st->body.CaptureCurrentFrame();
    if (st->phase != ReplaySimulationRuntime::Phase::Idle || st->definition == nullptr ||
        f.position.x != v0.car.position.x || f.position.y != v0.car.position.y ||
        f.position.z != v0.car.position.z) {
      fprintf(stderr, "StateMirror layout check failed\n");
      return 3;
    }
  }
  fprintf(stderr, "at load: view tick %llu time %llu, logged ticks %zu\n", (unsigned long long)v0.tick, (unsigned long long)v0.timeMs, g_log.size());
  // force fields (static objects of the environment), in definition order
  for (const auto &up : st->environment.forceFields.fields) {
    CHmsForceField *f = up.get();
    R.fields.add(f);
    R.fieldKinds.push_back(dynamic_cast<CHmsForceFieldUniform *>(f) ? 1 : dynamic_cast<CHmsForceFieldBall *>(f) ? 2 : 0);
  }
  discover(st);
  fprintf(stderr, "registry: items %zu (static %zu) corpuses %zu (static %zu) solids %zu (static %zu) trees %zu (static %zu) fields %zu mobils %zu triggers %zu\n",
          R.items.size(), R.Sitems, R.corpuses.size(), R.Scorp, R.solids.size(), R.Ssol, R.trees.size(), R.Strees,
          R.fields.size(), R.mobils.size(), g_triggers.size());
  for (size_t i = 0; i < st->vehicle.wheelSurfaces_.wheelBindings.size(); ++i)
    fprintf(stderr, "wheel %zu: ownedLocalTree %ld handler tree %ld\n", i,
            treeId(st->vehicle.wheelSurfaces_.wheelBindings[i].ownedLocalTree.get()),
            treeId(st->vehicle.Car().WheelAt((u32)i).surfaceHandler.Tree()));
  fprintf(stderr, "vehicle: item %ld corpus %ld solid %ld collisionTree %ld; trees %zu mobil flags: ", R.items.id(&st->body.Item()),
          R.corpuses.id(&st->body.Corpus()), R.solids.id(&st->body.Solid()), treeId(st->body.Solid().CollisionTree()), R.trees.size());
  for (auto *m : R.mobils.v) fprintf(stderr, "[abs %d upd %d] ", m->absorbContactEnabled, m->physicsUpdatesEnabled);
  fprintf(stderr, "\n");
  for (size_t k = 0; k < R.items.size(); ++k) {
    const CHmsItem *it = R.items.v[k];
    if (it->computeForcesCallback || it->afterContactsCallback || it->absorbContactCallback || k >= R.Sitems || it->sceneMobilOwner)
      fprintf(stderr, "item %zu: owner %ld cb %ld %ld %ld solid %ld\n", k, mobilId(it->sceneMobilOwner),
              it->computeForcesCallback ? cbIdOf(it, it->computeForcesCallback, 0) : -1,
              it->afterContactsCallback ? cbIdOf(it, it->afterContactsCallback, 1) : -1,
              it->absorbContactCallback ? cbIdOf(it, it->absorbContactCallback, 2) : -1, solidId(it->solid.Get()));
  }
  fprintf(stderr, "materials %zu remap %zu: ", st->vehicle.Car().MaterialContainer()->materials.size(), st->vehicle.Car().materialRemap.size());
  for (u32 r : st->vehicle.Car().materialRemap) fprintf(stderr, "%u ", r);
  fprintf(stderr, "\n");
  const auto digest0 = staticDigest();
  {
    Words m = encMap();
    FILE *f = fopen((outdir + "/vtick_map.txt").c_str(), "w");
    fprintf(f, "MAP ");
    writeWords(f, m);
    fputc('\n', f);
    fclose(f);
    fprintf(stderr, "map words: %zu\n", m.size());
  }
  struct Snap { size_t cursor; Words dyn; };
  std::map<int, Snap> snaps;
  std::set<int> want;
  for (int n : starts) { want.insert(n); want.insert(n + 1); want.insert(n + 10); want.insert(n + 100); }
  int cur = (int)v0.tick;
  uint64_t lastTick = v0.tick;
  for (int target : want) {
    if (target < cur) continue;
    if (target > cur) {
      auto r = sim.AdvanceTicks((uint32_t)(target - cur));
      if (!r && replayPath) {
        // a recorded replay ends with its run (e.g. at the finish): later horizons are left empty
        fprintf(stderr, "replay ends at tick %d (advance to %d refused)\n", cur, target);
        break;
      }
      if (!r) { fprintf(stderr, "advance failed at %d: %s\n", cur, r.Error().diagnostic.c_str()); return 4; }
      lastTick = r.Value().tick;
      cur = target;
    }
    if ((int)lastTick != cur) { fprintf(stderr, "tick mismatch %llu vs %d\n", (unsigned long long)lastTick, cur); return 4; }
    Snap s{g_log.size(), encDyn()};
    snaps[cur] = std::move(s);
    const auto dg = staticDigest();
    if (dg != digest0) {
      fprintf(stderr, "STATIC PART CHANGED at tick %d (items/corpuses/solids/trees/cells): ", cur);
      for (int k = 0; k < 5; ++k) fprintf(stderr, "%d ", dg[k] != digest0[k]);
      fprintf(stderr, "\n");
      return 5;
    }
  }
  // lines
  FILE *f = fopen((outdir + "/vtick_vectors.txt").c_str(), "w");
  for (int n : starts) {
    if (!snaps.count(n)) continue;  // past the end of the run
    const Snap &s0 = snaps[n];
    Words in;
    for (size_t i = 0; i < 100; ++i) {
      if (s0.cursor + i >= g_log.size() && !replayPath) { fprintf(stderr, "missing logged tick\n"); return 6; }
      // past the end of a replay: pad with the last executed tick (never run, its horizon section is empty)
      encTick(in, g_log[std::min(s0.cursor + i, g_log.size() - 1)]);
    }
    if (n == 0 || n == starts.front()) fprintf(stderr, "first input tick: period %u time %u (cursor %zu); last %u\n", g_log[s0.cursor].periodMs,
                          g_log[s0.cursor].timeMs, s0.cursor, g_log[s0.cursor + 99].timeMs);
    fprintf(f, "%d | ", n);
    writeWords(f, s0.dyn); fputs(" | ", f);
    writeWords(f, in); fputs(" | ", f);
    // a horizon past the end of a replay is an empty section
    auto dynOr = [&](int t) { auto it = snaps.find(t); return it == snaps.end() ? Words{} : it->second.dyn; };
    writeWords(f, dynOr(n + 1)); fputs(" | ", f);
    writeWords(f, dynOr(n + 10)); fputs(" | ", f);
    writeWords(f, dynOr(n + 100));
    fputc('\n', f);
    fprintf(stderr, "N=%d dyn words %zu\n", n, s0.dyn.size());
  }
  fclose(f);
  return 0;
}
