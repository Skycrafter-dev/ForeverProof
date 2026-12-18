// Differential vectors for the legacy handling models: scene_vehicle_car_legacy_models.cpp
// (ComputeForcesModel3..6 and their helpers). The module source is #included below, so the real
// code is what runs. Callees that live in other modules (wheels, handling/burnout, scene vehicle
// forces, water, hms item, tick source, geared steer assist) are stand-ins defined at the end of
// this file. Each stand-in logs one `cb <name> <hash> ; <nd> <index value>... <results...>` line
// per call: the hash is the FNV-1a of the car-state words before the call followed by the
// arguments; the pairs are the car-state words that the call changed; the results follow. The
// Lean test replays these lines (Tests/VLegacyVectors.lean, LegacyCallees), so the port's own
// logic is what is checked. Callees that depend on their arguments only log `cb <name> <hash> ;
// <results...>` with the hash of the arguments.
//
// Case line: <test> <input words...> ; <output words...>   (hex unsigned integers)
// Floats are raw bits. Tunings: pT (see the vehtune module). Car subset: pLegacy.
// Usage: vlegacy_vectors [N]   (N cases per test)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <functional>
#include <optional>
#include <memory>
#include <array>
#include <limits>

#define private public
#define protected public
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle_struct.h"
#include "engine/scene/scene_vehicle_material.h"
#include "engine/scene/scene_vehicle_math.h"
#include "engine/scene/scene_vehicle_car_tuning.h"
#include "engine/scene/scene_vehicle_tuning.h"
#include "engine/core/func_keys_real.h"
#include "engine/core/mw_cmd_buffer_core.h"
#include "engine/core/mw_timer.h"
#include "engine/physics/dynamics/hms_item.h"
#include "engine/scene/scene_mobil.h"
#undef protected
#undef private

// Module sources under test (the tuning module sources give the tuning, its curves and ActiveTuning).
#include "engine/core/func_keys_real.cpp"
#include "engine/scene/scene_vehicle_math.cpp"
#include "engine/scene/scene_vehicle_material.cpp"
#include "engine/scene/scene_vehicle_struct.cpp"
#include "engine/scene/scene_vehicle_car_tuning.cpp"
#include "engine/scene/scene_vehicle_car_legacy_models.cpp"

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    float uf(float lo, float hi) {
        return lo + (hi - lo) * static_cast<float>(next() >> 40) / 16777216.0f;
    }
    int ui(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<uint64_t>(hi - lo + 1)); }
    bool chance(int percent) { return ui(0, 99) < percent; }
};

using Words = std::vector<uint64_t>;

static uint64_t fb(float f) {
    uint32_t b;
    std::memcpy(&b, &f, sizeof b);
    return b;
}
static void pf(Words &w, float f) { w.push_back(fb(f)); }
static void pu(Words &w, uint64_t v) { w.push_back(v); }
static void pb(Words &w, bool b) { w.push_back(b ? 1u : 0u); }
static void pv(Words &w, const GmVec3 &v) { pf(w, v.x); pf(w, v.y); pf(w, v.z); }
static void pm(Words &w, const GmMat3 &m) { pv(w, m.basisX); pv(w, m.basisY); pv(w, m.basisZ); }

// A random value: mostly uniform in [-5, 60], sometimes special values.
static float rv(Rng &r) {
    int k = r.ui(0, 99);
    if (k < 6) return 0.0f;
    if (k < 8) return -0.0f;
    if (k < 12) return 1.0f;
    if (k < 14) return -1.0f;
    if (k < 16) return 3.6f;
    if (k < 18) return 200.0f / 3.6f;
    return r.uf(-5.0f, 60.0f);
}
static float rpos(Rng &r) { return r.chance(10) ? 0.0f : r.uf(0.0f, 1.0f); }

// Pool of curve objects owned by the current case.
static std::deque<CFuncKeysReal> g_pool;

// Random keys (sorted, possibly with duplicates) bound to `slot`.
static void bindCurve(CSceneVehicleTuningCurve &slot, Rng &r, float xlo, float xhi, float vlo,
                      float vhi, int maxKeys = 12) {
    g_pool.emplace_back();
    CFuncKeysReal &c = g_pool.back();
    int n = r.ui(0, maxKeys);
    std::vector<CFuncKeysReal::Key> keys;
    for (int i = 0; i < n; ++i) {
        float x = (i > 0 && r.chance(20)) ? keys.back().x : r.uf(xlo, xhi);
        keys.push_back({x, r.uf(vlo, vhi)});
    }
    std::stable_sort(keys.begin(), keys.end(),
                     [](const CFuncKeysReal::Key &a, const CFuncKeysReal::Key &b) { return a.x < b.x; });
    c.SetKeys(keys, r.chance(50) ? CFuncKeysReal::Constant : CFuncKeysReal::Linear);
    slot.Bind(c);
}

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

// Random tuning: every float random, every curve bound with random keys, gear arrays of one
// random length in [6, 8] (the gear functions index up to gear 5).
static void randomTuning(CSceneVehicleCarTuning &t, Rng &r) {
    g_pool.clear();
    auto F = [&](float &f) { f = rv(r); };
    auto P = [&](float &f) { f = rpos(r); };
    F(t.engineSpeedNorm);
    F(t.lowSpeedFrictionMagnitude);
    F(t.lowSpeedLinearDamping);
    t.wheelForceMode = static_cast<CSceneVehicleCarWheelForceMode>(r.ui(0, 2));
    t.handlingModel = static_cast<CSceneVehicleCarHandlingModel>(
        std::array<int, 5>{0, 1, 3, 4, 5}[r.ui(0, 4)]);
    // Curve bindings: speed curves take x in km/h (speed * 3.6), angle/ratio curves a small range.
    const float sx0 = -200.0f, sx1 = 1100.0f;
    bindCurve(t.lateralContactSlowDownFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(t.maxSideFrictionFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(t.rolloverLateralFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(t.rolloverLateralCoefFromAngleCurve, r, -1.0f, 3.0f, -2.0f, 2.0f);
    F(t.visual.wheelSpeedBase);
    F(t.visual.wheelSpeedScale);
    bindCurve(t.visual.wheelSteerAngleFromSpeedCurve, r, sx0, sx1, -30.0f, 60.0f);
    if (r.chance(10)) t.visual.wheelSteerAngleFromSpeedCurve.Reset();  // default 30 degrees
    F(t.steering.slewRate);
    F(t.steering.assistFullSpeed);
    F(t.steering.slowDownScale);
    bindCurve(t.steering.driveTorqueFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(t.steering.slowDownFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(t.suspension.wheelSpringCoef);
    F(t.suspension.wheelDamperCoef);
    F(t.suspension.damperModulationMaxAbsorb);
    F(t.suspension.damperModulationMinAbsorb);
    F(t.suspension.wheelRestDamperAbsorb);
    F(t.suspension.wheelStaticSpringScale);
    F(t.suspension.wheelAbsorbFollowCoef);
    bindCurve(t.suspension.damperAbsorbModulationCurve, r, -1.0f, 3.0f, -2.0f, 2.0f);
    auto &cr = t.contactResponse;
    F(cr.bodyImpactFeedbackHighThreshold);
    F(cr.bodyImpactFeedbackLowThreshold);
    F(cr.wheelImpactFeedbackHighThreshold);
    F(cr.wheelImpactFeedbackLowThreshold);
    F(cr.bodyContactTangentLimitOther);
    F(cr.bodyContactTangentLimitMetal);
    F(cr.bodyContactImpulseMetal);
    F(cr.bodyContactImpulseOther);
    F(cr.wheelContactImpulseOther);
    F(cr.wheelContactImpulseMetal);
    F(cr.pointImpulseAngularYScale);
    F(cr.pointImpulseAngularScale);
    F(cr.pointImpulseAngularSpeedMax);
    F(cr.pointImpulseLinearSpeedGrowthLimitSq);
    F(cr.specialContactImpulseMagnitude);
    F(cr.specialSolidFeedbackValue);
    cr.singleMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 12));
    auto &ba = t.bodyAirResponse;
    F(ba.solidPhysicalMass);
    F(ba.solidInertiaMass);
    F(ba.solidInertiaBoxSize.x);
    F(ba.solidInertiaBoxSize.y);
    F(ba.solidInertiaBoxSize.z);
    F(ba.solidCenterZHalfExtentScale);
    F(ba.solidCenterYOffset);
    F(ba.solidPhysicalResponseCoefB);
    F(ba.airborneSolidFeedback0);
    F(ba.airTorqueLinearCoef);
    F(ba.airTorqueQuadraticCoef);
    F(ba.groundedSolidFeedback1);
    F(ba.airborneSolidFeedback1);
    F(ba.slopeAdherence1Min);
    F(ba.slopeAdherence1Max);
    F(ba.slopeAdherence2Min);
    F(ba.slopeAdherence2Max);
    ba.airControlMemoryTickWindow = static_cast<u32>(r.next());
    F(ba.airControlYSwitchThreshold);
    bindCurve(ba.airControlZScaleCurve, r, -1.0f, 3.0f, -2.0f, 2.0f);
    auto &rs = t.radiusSteering;
    F(rs.steerTorqueSpeedScale);
    F(rs.angularDampingLinear);
    F(rs.angularDampingQuadratic);
    F(rs.lateralFrictionLinear);
    F(rs.lateralFrictionQuadratic);
    F(rs.captureExitSideSpeedMax);
    bindCurve(rs.steerRadiusFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(rs.inputSteerRadiusScale);
    bindCurve(rs.maxFrictionForceFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(rs.slippingFrictionScale);
    F(rs.capturedAngleRate);
    F(rs.capturedAngleRadiusScale);
    F(rs.steerAngleLimit);
    F(rs.steerAngleFromInputScale);
    auto &sr = t.slipResponse;
    bindCurve(sr.accelFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(sr.slippingAccelFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(sr.slippingAccelScale);
    sr.lateralSlowDownTickWindow = static_cast<u32>(r.ui(0, 600));
    F(sr.rolloverTorqueCap);
    sr.steeringMemoryTicks = static_cast<u32>(r.ui(0, 5));
    sr.slipSlowdownEnabled = static_cast<u32>(r.ui(0, 1));
    sr.slipSlowdownTicks = static_cast<u32>(r.ui(0, 2000));
    F(sr.longitudinalTorqueScale);
    auto &gd = t.gearedDrive;
    F(gd.forwardAccelBase);
    F(gd.forwardAccelSpeedCoef);
    F(gd.forwardAccelCapWhenSlipping);
    F(gd.forwardAccelCap);
    F(gd.speedLimitForce);
    F(gd.forceZScale);
    F(gd.sideForceToDriveTorqueScale);
    F(gd.slippingSteerTorqueScale);
    F(gd.lateralForceScale);
    F(gd.slippingSideFrictionScale);
    F(gd.sideFrictionSlipBlend);
    F(gd.driveSideFrictionSlipBlend);
    F(gd.slipRatioScale);
    F(gd.currentForceTorqueMin);
    F(gd.currentTorqueXScale);
    F(gd.currentTorqueZScale);
    F(gd.perSlippingWheelAccelScale);
    F(gd.lowSpeedBSlippingGripScale);
    F(gd.forwardAccelCapWhenSlippingReverse);
    F(gd.forwardAccelCapReverse);
    F(gd.dirtSlideSideForceScale);
    F(gd.dirtSlideGateScale);
    F(gd.dirtSlideForwardForceScale);
    F(gd.dirtSlideForwardGateScale);
    auto &tr = gd.transmission;
    F(tr.reverseSpeedNorm);
    bindCurve(tr.rearGearAccelFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    const int gears = r.ui(6, 8);
    tr.gearSpeedRatio.clear();
    tr.upshiftThreshold.clear();
    tr.downshiftThreshold.clear();
    tr.rpmWanted.clear();
    tr.targetInputBias.clear();
    tr.rpmDelta.clear();
    float ratio = 0.5f;
    for (int i = 0; i < gears; ++i) {
        ratio += r.uf(0.1f, 0.9f);
        tr.gearSpeedRatio.push_back(ratio);
        tr.upshiftThreshold.push_back(r.uf(0.0f, 60.0f));
        tr.downshiftThreshold.push_back(r.uf(0.0f, 60.0f));
        tr.rpmWanted.push_back(r.uf(-5.0f, 80.0f));
        tr.targetInputBias.push_back(r.uf(-2.0f, 2.0f));
        tr.rpmDelta.push_back(r.uf(-1.0f, 1.0f));
    }
    auto &bo = gd.burnout;
    F(bo.reverseForceThreshold);
    bindCurve(bo.rolloverLateralFromSpeedRatioCurve, r, -1.0f, 3.0f, -2.0f, 2.0f);
    F(bo.donutSpeedHigh);
    F(bo.donutSpeedLow);
    bindCurve(bo.radiusFromSpeedCurve, r, sx0, sx1, 0.0f, 80.0f);
    bindCurve(bo.lateralSpeedFromRadiusCurve, r, 0.0f, 80.0f, -2.0f, 400.0f);
    F(bo.lateralCorrectionScale);
    F(bo.angleTorqueScale);
    F(bo.angularDampingLinear);
    F(bo.angleReturnQuadratic);
    F(bo.tangentAngularDamping);
    F(bo.radiusCorrectionScale);
    F(bo.radiusCorrectionSpeedScale);
    F(bo.radiusMin);
    F(bo.tangentSpeedMax);
    bindCurve(bo.donutRolloverFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(bo.angleLimit);
    F(bo.angleLimitPositive);
    F(bo.angleLimitNegative);
    bo.durationTicks = static_cast<u32>(r.ui(0, 2000));
    F(bo.driveFadeScale);
    F(bo.sideForceFadeScale);
    bindCurve(bo.rolloverFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    bo.exitDurationTicks = static_cast<u32>(r.ui(0, 1000));
    F(bo.exitAccelFadeScale);
    F(bo.exitMinSpeed);
    F(bo.exitSteerGripScale);
    F(bo.exitBonusAccelScale);
    F(bo.wheelAngularSpeedOverride);
    F(bo.exitSideFrictionScale);
    auto &in = gd.input;
    F(in.engineInputMaximum);
    F(in.burnoutHoldInputRise);
    F(in.airborneInputRise);
    F(in.airborneInputFall);
    F(in.groundInputBrake);
    F(in.groundInputRise);
    F(in.transitionInputRise);
    F(in.groundInputFall);
    F(in.forwardTransitionSpeedHigh);
    F(in.forwardTransitionSpeedLow);
    F(in.reverseTransitionSpeedHigh);
    F(in.reverseTransitionSpeedLow);
    auto &wa = t.water;
    F(wa.buoyancyForce);
    F(wa.splashHorizontalSpeedThreshold);
    F(wa.splashTotalSpeedThreshold);
    bindCurve(wa.splashVerticalImpulseCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(wa.splashHorizontalImpulseCurve, r, sx0, sx1, -2.0f, 2.0f);
    bindCurve(wa.frictionFromSpeedCurve, r, sx0, sx1, -2.0f, 2.0f);
    F(wa.angularLinearDamping);
    F(wa.angularSpeedDamping);
    F(t.turbo.impulseScaleA);
    F(t.turbo.impulseScaleB);
    t.turbo.durationA = static_cast<u32>(r.ui(0, 3000));
    t.turbo.durationB = static_cast<u32>(r.ui(0, 3000));
    bindCurve(t.feedback.surfaceCurve, r, -1.0f, 3.0f, -2.0f, 2.0f);
    F(t.feedback.surfaceBaseRate);
    F(t.feedback.forceDivisor);
    (void)P;
}

// ---- car subset (the same order is read by Tests/VLegacyVectors.lean: encState) ---------------
// Wheels, controls, engine gate, reverse threshold, radius steering, slip memory, geared drive,
// turbo and the force accumulators: every field the legacy models read or write (directly or
// through a callee).
static void pLegacy(Words &w, const CSceneVehicleCar &c) {
    pu(w, c.wheels.size());
    for (const auto &s : c.wheels) {
        pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
        pb(w, s.realTimeState.contactPresent);
        pb(w, s.realTimeState.slipping);
        pf(w, s.realTimeState.damperAbsorb);
        pv(w, s.realTimeState.accumulatedContactNormal);
        pv(w, s.realTimeState.latestContactPoint);
        pv(w, s.forceApplicationPoint);
    }
    pf(w, c.controls.lowSpeedGateA);
    pf(w, c.controls.lowSpeedGateB);
    pf(w, c.controls.steeringControl);
    pf(w, c.controls.currentSteering);
    pb(w, c.controls.forcedLowSpeedFriction);
    pb(w, c.controls.noGroundFrictionGuard);
    pb(w, c.engine.useLowSpeedGateB);
    pf(w, c.reverseGearSpeedThreshold);
    pf(w, c.radiusSteering.steerAngle);
    pf(w, c.radiusSteering.previousSteerSign);
    pu(w, static_cast<uint64_t>(c.radiusSteering.phase));
    pb(w, c.slipMemory.active);
    pu(w, c.slipMemory.lastTick);
    pu(w, c.slipMemory.startTick);
    pu(w, c.slipMemory.elapsedTicks);
    pu(w, c.slipMemory.steeringMemoryTick);
    pb(w, c.slipMemory.steeringMemorySlip);
    pu(w, static_cast<uint64_t>(c.gearedDrive.burnoutPhase));
    pu(w, c.gearedDrive.burnoutStartTick);
    pu(w, c.gearedDrive.burnoutExitStartTick);
    pv(w, c.gearedDrive.localSpeed);
    pv(w, c.gearedDrive.scaledCurrentForce);
    pm(w, c.gearedDrive.frameIso.rotation);
    pv(w, c.gearedDrive.frameIso.translation);
    pf(w, c.gearedDrive.wheelLongitudinalSpan);
    pv(w, c.gearedDrive.burnoutCenter);
    pv(w, c.gearedDrive.burnoutContactNormal);
    pf(w, c.gearedDrive.burnoutBaseRadius);
    pf(w, c.gearedDrive.burnoutTargetRadius);
    pf(w, c.gearedDrive.burnoutDirection);
    pf(w, c.gearedDrive.activeSteerSlowDownScale);
    pu(w, c.turbo.type == CSceneVehicleCar::ETurboType_Inactive ? 0u : 1u);
    pf(w, c.turbo.impulseScale);
    pv(w, c.forceAccumulators.force);
    pv(w, c.forceAccumulators.impulse);
}

// ---- requests and cases -----------------------------------------------------------------------
static GmVec3 rvec3(Rng &r, float lo, float hi) { return {r.uf(lo, hi), r.uf(lo, hi), r.uf(lo, hi)}; }

// A car in a random legacy state. Four wheels (Model5 reads all four).
static CSceneVehicleCar *makeLegacyCar(Rng &r) {
    CSceneVehicleCar *car = new CSceneVehicleCar();
    car->wheels.clear();
    car->wheels.resize(4);
    for (auto &w : car->wheels) {
        w.axle = r.chance(40) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
        w.realTimeState.contactPresent = r.chance(75);
        w.realTimeState.slipping = r.chance(35);
        w.realTimeState.damperAbsorb = r.chance(10) ? 0.0f : r.uf(0.0f, 1.0f);
        GmVec3 n = rvec3(r, -1.0f, 1.0f);
        n.z = r.chance(15) ? 0.0f : std::fabs(n.z) + 0.05f;
        w.realTimeState.accumulatedContactNormal = n;
        w.realTimeState.latestContactPoint = rvec3(r, -2.0f, 2.0f);
        w.forceApplicationPoint = rvec3(r, -2.0f, 2.0f);
    }
    auto &c = car->controls;
    c.lowSpeedGateA = r.chance(20) ? 0.0f : (r.chance(20) ? 0.1f : r.uf(0.0f, 1.0f));
    c.lowSpeedGateB = r.chance(20) ? 0.0f : (r.chance(20) ? 0.1f : r.uf(0.0f, 1.0f));
    c.steeringControl = r.chance(15) ? 0.0f : r.uf(-1.0f, 1.0f);
    c.currentSteering = r.chance(15) ? 0.0f : r.uf(-1.0f, 1.0f);
    c.forcedLowSpeedFriction = r.chance(20);
    c.noGroundFrictionGuard = r.chance(30);
    car->engine.useLowSpeedGateB = r.chance(40);
    car->reverseGearSpeedThreshold = r.chance(70) ? 10.0f : r.uf(0.0f, 20.0f);
    auto &rs = car->radiusSteering;
    rs.steerAngle = r.chance(30) ? 0.0f : r.uf(-1.0f, 1.0f);
    rs.previousSteerSign = r.chance(40) ? 1.0f : -1.0f;
    rs.phase = static_cast<CSceneVehicleCarRadiusSteeringPhase>(r.ui(0, 2));
    auto &sm = car->slipMemory;
    sm.active = r.chance(50);
    sm.lastTick = static_cast<u32>(r.ui(0, 600));
    sm.startTick = static_cast<u32>(r.ui(0, 600));
    sm.elapsedTicks = static_cast<u32>(r.ui(0, 300));
    sm.steeringMemoryTick = static_cast<u32>(r.ui(0, 600));
    sm.steeringMemorySlip = r.chance(50);
    auto &g = car->gearedDrive;
    g.burnoutPhase = static_cast<CSceneVehicleCarBurnoutPhase>(r.ui(0, 3));
    g.burnoutStartTick = static_cast<u32>(r.ui(0, 600));
    g.burnoutExitStartTick = static_cast<u32>(r.ui(0, 600));
    g.localSpeed = {r.uf(-3.0f, 3.0f), r.uf(-3.0f, 3.0f), r.chance(15) ? r.uf(-3.0f, 2.0f) : r.uf(-5.0f, 300.0f)};
    g.scaledCurrentForce = rvec3(r, -20.0f, 20.0f);
    g.frameIso.rotation.basisX = rvec3(r, -1.0f, 1.0f);
    g.frameIso.rotation.basisY = rvec3(r, -1.0f, 1.0f);
    g.frameIso.rotation.basisZ = rvec3(r, -1.0f, 1.0f);
    g.frameIso.translation = rvec3(r, -2.0f, 2.0f);
    g.wheelLongitudinalSpan = r.uf(0.5f, 2.0f);
    g.burnoutCenter = rvec3(r, -2.0f, 2.0f);
    g.burnoutContactNormal = rvec3(r, -1.0f, 1.0f);
    g.burnoutBaseRadius = r.uf(0.0f, 2.0f);
    g.burnoutTargetRadius = r.uf(0.0f, 4.0f);
    g.burnoutDirection = r.chance(50) ? 1.0f : -1.0f;
    g.activeSteerSlowDownScale = r.uf(0.0f, 1.0f);
    car->turbo.type = r.chance(30) ? CSceneVehicleCar::ETurboType_Inactive : CSceneVehicleCar::ETurboType_Direct;
    car->turbo.impulseScale = r.chance(30) ? 0.0f : r.uf(0.0f, 3.0f);
    return car;
}

static CSceneVehicleCar *g_car = nullptr;
static std::vector<std::string> g_cb;
static uint32_t g_tick = 0;
static CSceneVehicleMaterial g_mat;
static CSceneVehicleTunings g_tunings;
alignas(16) static unsigned char g_hmsBuf[4096];

static std::set<std::string> g_cbSeen;   // identical records of one case are emitted once

// FNV-1a over the 64-bit words of a record (the Lean replay computes the same hash).
static uint64_t hashWords(const Words &w) {
    uint64_t h = 1469598103934665603ull;
    for (uint64_t x : w) h = (h ^ x) * 1099511628211ull;
    return h;
}

// `in` is the pre-state words followed by the arguments; `out` is the post-state words followed
// by the results. The record keeps the hash of `in`, the post-state as the words that differ
// from the pre-state (count, then index/value pairs), and the results.
static void cbEmit(const char *name, const Words &in, const Words &out) {
    Words pre;
    pLegacy(pre, *g_car);
    const size_t L = pre.size();
    Words diffs;
    uint64_t nd = 0;
    for (size_t i = 0; i < L; ++i) {
        if (in[i] != out[i]) { nd++; diffs.push_back(i); diffs.push_back(out[i]); }
    }
    char buf[32];
    std::string s = std::string("cb ") + name;
    std::snprintf(buf, sizeof buf, " %llx ;", static_cast<unsigned long long>(hashWords(in)));
    s += buf;
    std::snprintf(buf, sizeof buf, " %llx", static_cast<unsigned long long>(nd));
    s += buf;
    for (uint64_t x : diffs) { std::snprintf(buf, sizeof buf, " %llx", static_cast<unsigned long long>(x)); s += buf; }
    for (size_t i = L; i < out.size(); ++i) { std::snprintf(buf, sizeof buf, " %llx", static_cast<unsigned long long>(out[i])); s += buf; }
    if (g_cbSeen.insert(s).second) g_cb.push_back(s);
}

// A callee that depends on its arguments only: the key is the hash of the arguments.
static void cbEmitRaw(const char *name, const Words &args, const Words &results) {
    char buf[32];
    std::string s = std::string("cb ") + name;
    std::snprintf(buf, sizeof buf, " %llx ;", static_cast<unsigned long long>(hashWords(args)));
    s += buf;
    for (uint64_t x : results) { std::snprintf(buf, sizeof buf, " %llx", static_cast<unsigned long long>(x)); s += buf; }
    if (g_cbSeen.insert(s).second) g_cb.push_back(s);
}

// One case of a whole-model test. `which`: 3, 4, 5 or 6.
static void caseEntry(int which, Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    CSceneVehicleCar *car = makeLegacyCar(r);
    g_car = car;
    pLegacy(in, *car);
    g_tick = static_cast<uint32_t>(r.ui(0, 600));
    float dt = r.uf(0.001f, 0.05f);
    GmVec3 currentForce = rvec3(r, -40.0f, 40.0f);
    float slopeA = r.chance(10) ? 0.0f : r.uf(0.0f, 1.0f);
    float slopeB = r.chance(10) ? 0.0f : r.uf(0.0f, 1.0f);
    GmVec3 linearSpeed = {r.uf(-5.0f, 5.0f), r.uf(-5.0f, 5.0f),
                          r.chance(15) ? r.uf(-2.0f, 2.0f) : r.uf(-10.0f, 300.0f)};
    GmVec3 angularSpeed = rvec3(r, -3.0f, 3.0f);
    float yaw = r.uf(-0.6f, 0.6f);
    int hasGround = r.chance(85) ? 1 : 0;
    CSceneVehicleMaterial::SBlendableVals mv;
    mv.x = r.uf(0.0f, 1.2f);
    mv.y = r.chance(10) ? 0.0f : r.uf(0.0f, 1.5f);
    mv.z = r.uf(0.0f, 1.5f);
    mv.w = r.uf(0.0f, 1.0f);
    int outSlip = r.chance(20) ? 1 : 0;
    float outSurf = r.chance(50) ? 0.0f : r.uf(-5.0f, 5.0f);
    pf(in, dt);
    pv(in, currentForce);
    pf(in, slopeA);
    pf(in, slopeB);
    pv(in, linearSpeed);
    pv(in, angularSpeed);
    pf(in, yaw);
    pu(in, static_cast<uint64_t>(hasGround));
    pf(in, mv.x); pf(in, mv.y); pf(in, mv.z); pf(in, mv.w);
    pu(in, static_cast<uint64_t>(outSlip));
    pf(in, outSurf);

    g_tunings.SetActiveTuning(t);
    car->tuningContainer = &g_tunings;
    int slip = outSlip;
    float surf = outSurf;
    switch (which) {
    case 3: car->ComputeForcesModel3(dt, currentForce, slopeA, slopeB, linearSpeed, angularSpeed, yaw, hasGround, &mv, slip, surf); break;
    case 4: car->ComputeForcesModel4(dt, currentForce, slopeA, slopeB, linearSpeed, angularSpeed, yaw, hasGround, &mv, slip, surf); break;
    case 5: car->ComputeForcesModel5(dt, currentForce, slopeA, slopeB, linearSpeed, angularSpeed, yaw, hasGround, &mv, slip, surf); break;
    default: car->ComputeForcesModel6(dt, currentForce, slopeA, slopeB, linearSpeed, angularSpeed, yaw, hasGround, &mv, slip, surf); break;
    }
    pLegacy(out, *car);
    pT(out, t);
    pu(out, static_cast<uint64_t>(static_cast<uint32_t>(slip)));
    pf(out, surf);
}

// ---- stand-ins for callees owned by other modules -----------------------------------------------
// Each logs its call (see the header comment). The effects only touch the encoded subset.

unsigned long CSceneVehicleCar::WheelGetCount(void) const {
    Words in, out;
    pLegacy(in, *this);
    unsigned long n = wheels.size();
    pLegacy(out, *this);
    pu(out, n);
    cbEmit("WheelGetCount", in, out);
    return n;
}

CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) { return wheels[wheelIndex]; }
const CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) const { return wheels[wheelIndex]; }

CSceneVehicleMaterial *CSceneVehicleCar::GetWheelMaterial(const SSimulationWheel &wheel) {
    Words in, out;
    pLegacy(in, *this);
    u32 idx = static_cast<u32>(&wheel - wheels.data());
    pu(in, idx);
    float base = 0.5f + 0.5f * static_cast<float>(idx) + (wheel.realTimeState.contactPresent ? 0.25f : 0.0f);
    g_mat.blendableVals.x = 0.3f + 0.1f * static_cast<float>(idx);
    g_mat.blendableVals.y = 0.5f + wheel.realTimeState.damperAbsorb * 0.5f;
    g_mat.blendableVals.z = 0.8f;
    g_mat.blendableVals.w = base;
    pLegacy(out, *this);
    pf(out, g_mat.blendableVals.x);
    pf(out, g_mat.blendableVals.y);
    pf(out, g_mat.blendableVals.z);
    pf(out, g_mat.blendableVals.w);
    cbEmit("GetWheelMaterial", in, out);
    return &g_mat;
}

void CSceneVehicleCar::WheelAddForceToVehicle(SSimulationWheel &wheel, const GmVec3 &force) {
    Words in, out;
    pLegacy(in, *this);
    pu(in, static_cast<u32>(&wheel - wheels.data()));
    pv(in, force);
    forceAccumulators.force = {forceAccumulators.force.x + force.x, forceAccumulators.force.y + force.y,
                               forceAccumulators.force.z + force.z};
    pLegacy(out, *this);
    cbEmit("WheelAddForceToVehicle", in, out);
}

void CSceneVehicleCar::AddVehicleCentralForce(const GmVec3 &force) {
    Words in, out;
    pLegacy(in, *this);
    pv(in, force);
    forceAccumulators.force = {forceAccumulators.force.x + force.x, forceAccumulators.force.y + force.y,
                               forceAccumulators.force.z + force.z};
    pLegacy(out, *this);
    cbEmit("AddVehicleCentralForce", in, out);
}

void CSceneVehicleCar::AddVehicleTorque(const GmVec3 &torque) {
    Words in, out;
    pLegacy(in, *this);
    pv(in, torque);
    forceAccumulators.impulse = {forceAccumulators.impulse.x + torque.x, forceAccumulators.impulse.y + torque.y,
                                 forceAccumulators.impulse.z + torque.z};
    pLegacy(out, *this);
    cbEmit("AddVehicleTorque", in, out);
}

void CSceneVehicleCar::AddVehicleForce(const GmVec3 &force, const GmVec3 &point) {
    Words in, out;
    pLegacy(in, *this);
    pv(in, force);
    pv(in, point);
    forceAccumulators.force = {forceAccumulators.force.x + force.x * 0.5f, forceAccumulators.force.y + force.y * 0.5f,
                               forceAccumulators.force.z + force.z * 0.5f};
    forceAccumulators.impulse = {forceAccumulators.impulse.x + point.x, forceAccumulators.impulse.y + point.y,
                                 forceAccumulators.impulse.z + point.z};
    pLegacy(out, *this);
    cbEmit("AddVehicleForce", in, out);
}

int CSceneVehicleCar::ApplyWaterForces(const GmVec3 &forceToSubtract) {
    Words in, out;
    pLegacy(in, *this);
    pv(in, forceToSubtract);
    int result = forceToSubtract.x > 0.5f ? 1 : 0;
    forceAccumulators.impulse.y = forceAccumulators.impulse.y - 0.25f * forceToSubtract.y;
    pLegacy(out, *this);
    pu(out, static_cast<uint64_t>(result));
    cbEmit("ApplyWaterForces", in, out);
    return result;
}

void CSceneVehicleCar::MarkAllWheelsSlipping() {
    Words in, out;
    pLegacy(in, *this);
    for (auto &w : wheels) w.realTimeState.slipping = true;
    pLegacy(out, *this);
    cbEmit("MarkAllWheelsSlipping", in, out);
}

int CSceneVehicleCar::CanApplyDirtSlideForces() {
    Words in, out;
    pLegacy(in, *this);
    int result = controls.lowSpeedGateB > 0.3f ? 1 : 0;
    pLegacy(out, *this);
    pu(out, static_cast<uint64_t>(result));
    cbEmit("CanApplyDirtSlideForces", in, out);
    return result;
}

CSceneVehicleCar::DirtSlideForces CSceneVehicleCar::BuildDirtSlideForces(
    const CSceneVehicleCarTuning *tuning, const GmVec3 &linearSpeed, const GmVec3 &unitSpeed) const {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pv(in, linearSpeed);
    pv(in, unitSpeed);
    DirtSlideForces d;
    d.front = {linearSpeed.x * 0.5f, unitSpeed.y, linearSpeed.z * 0.1f};
    d.rear = {unitSpeed.x * 2.0f, linearSpeed.y, -linearSpeed.z};
    pLegacy(out, *this);
    pv(out, d.front);
    pv(out, d.rear);
    cbEmit("BuildDirtSlideForces", in, out);
    return d;
}

float CSceneVehicleCar::ComputeSlipAccelerationBlend(const CSceneVehicleCarTuning *tuning, u32 tick,
                                                     float accumulatedSideForceLimit,
                                                     float accumulatedRequestedSideForce) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pu(in, tick);
    pf(in, accumulatedSideForceLimit);
    pf(in, accumulatedRequestedSideForce);
    float v = std::fabs(accumulatedRequestedSideForce) / (std::fabs(accumulatedSideForceLimit) + 1.0f);
    if (v > 1.0f) v = 1.0f;
    pLegacy(out, *this);
    pf(out, v);
    cbEmit("ComputeSlipAccelerationBlend", in, out);
    return v;
}

float CSceneVehicleCar::BurnoutSideForceFade(const CSceneVehicleCarTuning *tuning, u32 tick) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pu(in, tick);
    float v = (tick & 1u) ? 1.0f : 0.5f;
    pLegacy(out, *this);
    pf(out, v);
    cbEmit("BurnoutSideForceFade", in, out);
    return v;
}

void CSceneVehicleCar::TryEnterForwardBurnout(const CSceneVehicleCarTuning *tuning, const GmVec3 &linearSpeed,
                                              float visualSteerYaw, float frameY, u32 tick, int hasGroundMaterial) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pv(in, linearSpeed);
    pf(in, visualSteerYaw);
    pf(in, frameY);
    pu(in, tick);
    pu(in, static_cast<uint64_t>(hasGroundMaterial));
    if (hasGroundMaterial && linearSpeed.z > 3.0f && gearedDrive.burnoutPhase == CSceneVehicleCarBurnoutPhase_Inactive) {
        gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_TimedSpin;
        gearedDrive.burnoutStartTick = tick;
    }
    pLegacy(out, *this);
    cbEmit("TryEnterForwardBurnout", in, out);
}

void CSceneVehicleCar::UpdateGearDirection(const GmVec3 &linearSpeed) {
    Words in, out;
    pLegacy(in, *this);
    pv(in, linearSpeed);
    gearedDrive.burnoutDirection = linearSpeed.z < 0.0f ? -1.0f : 1.0f;
    pLegacy(out, *this);
    cbEmit("UpdateGearDirection", in, out);
}

int CSceneVehicleCar::AdvanceBurnoutPhases(const CSceneVehicleCarTuning *tuning, u32 tick) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pu(in, tick);
    if (gearedDrive.burnoutPhase == CSceneVehicleCarBurnoutPhase_TimedSpin && tick - gearedDrive.burnoutStartTick > 100u) {
        gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_ExitFade;
        gearedDrive.burnoutExitStartTick = tick;
    }
    int result = gearedDrive.burnoutPhase != CSceneVehicleCarBurnoutPhase_Inactive ? 1 : 0;
    pLegacy(out, *this);
    pu(out, static_cast<uint64_t>(result));
    cbEmit("AdvanceBurnoutPhases", in, out);
    return result;
}

void CSceneVehicleCar::CaptureBurnoutReferenceFrame() {
    Words in, out;
    pLegacy(in, *this);
    gearedDrive.burnoutCenter = gearedDrive.frameIso.translation;
    gearedDrive.burnoutContactNormal = gearedDrive.frameIso.rotation.basisY;
    pLegacy(out, *this);
    cbEmit("CaptureBurnoutReferenceFrame", in, out);
}

int CSceneVehicleCar::AllWheelsContactMaterial(EPlugSurfaceMaterialId materialId) {
    Words in, out;
    pLegacy(in, *this);
    pu(in, static_cast<uint64_t>(materialId));
    int result = 1;
    for (const auto &w : wheels) if (!w.realTimeState.contactPresent) result = 0;
    pLegacy(out, *this);
    pu(out, static_cast<uint64_t>(result));
    cbEmit("AllWheelsContactMaterial", in, out);
    return result;
}

void CSceneVehicleCar::ApplyCircularBurnoutForces(const CSceneVehicleCarTuning *tuning, const GmVec3 &currentForce,
                                                  const GmVec3 &linearSpeed, const GmVec3 &angularSpeed,
                                                  float visualSteerYaw, int hasGroundMaterial, int waterActive) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pv(in, currentForce);
    pv(in, linearSpeed);
    pv(in, angularSpeed);
    pf(in, visualSteerYaw);
    pu(in, static_cast<uint64_t>(hasGroundMaterial));
    pu(in, static_cast<uint64_t>(waterActive));
    forceAccumulators.force = {forceAccumulators.force.x + currentForce.x * 0.1f,
                               forceAccumulators.force.y + currentForce.y * 0.1f,
                               forceAccumulators.force.z + currentForce.z * 0.1f};
    if (linearSpeed.z > 20.0f) gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_ExitFade;
    gearedDrive.burnoutDirection = gearedDrive.burnoutDirection + angularSpeed.y * 0.1f;
    pLegacy(out, *this);
    cbEmit("ApplyCircularBurnoutForces", in, out);
}

CSceneVehicleCar::GearedWheelSideForceResult CSceneVehicleCar::ComputeGearedWheelSideForce(
    const CSceneVehicleCarTuning *tuning, SSimulationWheel &wheel,
    const CSceneVehicleMaterial::SBlendableVals &materialVals, const GmVec3 &linearSpeed,
    const GmVec3 &angularSpeed, float steerRamp, float dt) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pu(in, static_cast<u32>(&wheel - wheels.data()));
    pf(in, materialVals.x); pf(in, materialVals.y); pf(in, materialVals.z); pf(in, materialVals.w);
    pv(in, linearSpeed);
    pv(in, angularSpeed);
    pf(in, steerRamp);
    pf(in, dt);
    float req = linearSpeed.x * 0.5f * steerRamp + angularSpeed.y * 0.25f;
    float lim = materialVals.w * (std::fabs(linearSpeed.z) + 0.5f);
    bool slipped = std::fabs(req) > lim;
    wheel.realTimeState.slipping = slipped;
    GearedWheelSideForceResult res;
    res.force = req * dt;
    res.sideLimit = lim;
    res.sideRequested = std::fabs(req);
    res.slipped = slipped;
    pLegacy(out, *this);
    pf(out, res.force);
    pf(out, res.sideLimit);
    pf(out, res.sideRequested);
    pu(out, slipped ? 1u : 0u);
    cbEmit("ComputeGearedWheelSideForce", in, out);
    return res;
}

void CSceneVehicleCar::UpdateSlipMemory(u32 tick, int slipSeen) {
    Words in, out;
    pLegacy(in, *this);
    pu(in, tick);
    pu(in, static_cast<uint64_t>(slipSeen));
    if (slipSeen) slipMemory.lastTick = tick;
    pLegacy(out, *this);
    cbEmit("UpdateSlipMemory", in, out);
}

CSceneVehicleCar::OpposingLongitudinalResult CSceneVehicleCar::ComputeOpposingLongitudinalForce(
    const CSceneVehicleCarTuning *tuning, const CSceneVehicleMaterial::SBlendableVals &materialVals,
    const GmVec3 &linearSpeed, float driveForce, float frameY, u32 tick, int slipFlag) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pf(in, materialVals.x); pf(in, materialVals.y); pf(in, materialVals.z); pf(in, materialVals.w);
    pv(in, linearSpeed);
    pf(in, driveForce);
    pf(in, frameY);
    pu(in, tick);
    pu(in, static_cast<uint64_t>(slipFlag));
    OpposingLongitudinalResult res;
    res.force = driveForce * 0.3f + frameY - static_cast<float>(slipFlag) * 0.1f;
    res.slipped = slipFlag != 0 && tick % 3u == 0u;
    pLegacy(out, *this);
    pf(out, res.force);
    pu(out, res.slipped ? 1u : 0u);
    cbEmit("ComputeOpposingLongitudinalForce", in, out);
    return res;
}

float CSceneVehicleCar::ComputeGearedDriveForce(const CSceneVehicleCarTuning *tuning,
                                                const CSceneVehicleMaterial::SBlendableVals &materialVals,
                                                const GmVec3 &linearSpeed, u32 tick, int waterActive,
                                                float slipAccelMix) {
    (void)tuning;
    Words in, out;
    pLegacy(in, *this);
    pf(in, materialVals.x); pf(in, materialVals.y); pf(in, materialVals.z); pf(in, materialVals.w);
    pv(in, linearSpeed);
    pu(in, tick);
    pu(in, static_cast<uint64_t>(waterActive));
    pf(in, slipAccelMix);
    float v = linearSpeed.z * slipAccelMix * materialVals.y + static_cast<float>(waterActive);
    pLegacy(out, *this);
    pf(out, v);
    cbEmit("ComputeGearedDriveForce", in, out);
    return v;
}

float CSceneVehicleCarTuning::GearedSteerAssistRamp(const GmVec3 &linearSpeed) const {
    Words args, out;
    pv(args, linearSpeed);
    float v = 1.0f - std::fabs(linearSpeed.z) * 0.01f;
    if (v < 0.0f) v = 0.0f;
    pf(out, v);
    cbEmitRaw("GearedSteerAssistRamp", args, out);
    return v;
}

const CSceneVehicleTuning &CSceneVehicle::GetVehicleTuning(void) { return *Tunings()->ActiveTuning(); }

// The body centre of mass comes from the hms item's solid (the C++ chain HmsItem()->Solid()->
// Physical().Parameters().localCenterOfMass): HmsItem is plain storage, Solid logs the callee.
alignas(16) static unsigned char g_solidBuf[4096];
static unsigned long g_tickRef = 0;

CHmsItem *CSceneMobil::HmsItem(void) const {
    return reinterpret_cast<CHmsItem *>(g_hmsBuf);
}

CPlugSolid *CHmsItem::Solid(void) const {
    CPlugSolid *s = reinterpret_cast<CPlugSolid *>(g_solidBuf);
    Words in, out;
    pLegacy(in, *g_car);
    GmVec3 com = {g_car->gearedDrive.burnoutCenter.x * 0.5f, 0.25f, g_car->gearedDrive.burnoutCenter.z};
    s->Physical().Parameters().localCenterOfMass = com;
    pLegacy(out, *g_car);
    pv(out, com);
    cbEmit("bodyCenterOfMass", in, out);
    return s;
}

// CMwCmdBufferCore::Current()->Timer().GetTickTime(): the case's tick.
alignas(16) static unsigned char g_cmdBuf2[512];
alignas(16) static unsigned char g_timerBuf[512];
CMwCmdBufferCore *CMwCmdBufferCore::Current(void) {
    return reinterpret_cast<CMwCmdBufferCore *>(g_cmdBuf2);
}
CMwTimerAdapter &CMwCmdBufferCore::Timer(void) {
    return *reinterpret_cast<CMwTimerAdapter *>(g_timerBuf);
}
const unsigned long &CMwTimerAdapter::GetTickTime(void) const {
    Words in, out;
    pLegacy(in, *g_car);
    pLegacy(out, *g_car);
    pu(out, g_tick);
    cbEmit("tickTime", in, out);
    g_tickRef = g_tick;
    return g_tickRef;
}

// ---- driver -----------------------------------------------------------------------------------
static uint64_t nameSeed(const char *name) {
    uint64_t h = 1469598103934665603ull;
    for (const char *p = name; *p; ++p) h = (h ^ static_cast<unsigned char>(*p)) * 1099511628211ull;
    return h;
}

static void emitCase(const char *name, const Words &in, const Words &out) {
    std::printf("%s", name);
    for (uint64_t x : in) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf(" ;");
    for (uint64_t x : out) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf("\n");
}

int main(int argc, char **argv) {
    int n = argc > 1 ? std::atoi(argv[1]) : 300;
    const struct { const char *name; int which; } tests[] = {{"M3", 3}, {"M4", 4}, {"M5", 5}, {"M6", 6}};
    for (const auto &tc : tests) {
        Rng r(nameSeed(tc.name));
        for (int i = 0; i < n; ++i) {
            Words in, out;
            g_cb.clear();
            g_cbSeen.clear();
            caseEntry(tc.which, r, in, out);
            for (const auto &s : g_cb) std::printf("%s\n", s.c_str());
            emitCase(tc.name, in, out);
        }
    }
    return 0;
}
