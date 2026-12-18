// Differential vectors for the vehicle tuning / powertrain / vehicle-math module:
// scene_vehicle_car_tuning.cpp, scene_vehicle_car_powertrain.cpp, scene_vehicle_math.cpp,
// scene_vehicle_material.cpp, scene_vehicle_struct.cpp and engine/core/func_keys_real.cpp.
// The module sources are #included below, so the real code is what runs. Only the callees that
// live in other modules are replaced by the stand-ins at the end of this file; the Lean port takes
// the same stand-ins as parameters (Core/Engine/Vehicle/CarTypes.lean, VehicleCallees).
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers)
// Floats are raw bits. Curves: bound flag, then (interp, count, (x, value)*). Tunings: see encT.
// Usage: vehtune_vectors [N]   (N cases for cheap functions, N/10 for tuning-sized inputs)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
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
#include "engine/physics/dynamics/hms_item.h"
#include "engine/scene/scene_mobil.h"
#undef protected
#undef private

// Module sources under test.
#include "engine/core/func_keys_real.cpp"
#include "engine/scene/scene_vehicle_math.cpp"
#include "engine/scene/scene_vehicle_material.cpp"
#include "engine/scene/scene_vehicle_struct.cpp"
#include "engine/scene/scene_vehicle_car_tuning.cpp"
#include "engine/scene/scene_vehicle_car_powertrain.cpp"

// ---- stand-ins for callees outside this module (mirrored in CarTypes.lean / Tests) -------------
// WheelUpdateSpeedFromVehicleSpeed: wheelAngularSpeed = speed * 0.5f + dt.
void CSceneVehicleCar::WheelUpdateSpeedFromVehicleSpeed(SSimulationWheel &wheel,
                                                        float vehicleForwardSpeed, float dt) {
    wheel.realTimeState.wheelAngularSpeed = vehicleForwardSpeed * 0.5f + dt;
}
// WheelIntegrate: wheelSpinAngle -= dt.
void CSceneVehicleCar::WheelIntegrate(SSimulationWheel &wheel, float dt) {
    wheel.realTimeState.wheelSpinAngle = wheel.realTimeState.wheelSpinAngle - dt;
}
// SRealTimeState::Integrate: spin += angularSpeed * dt; currentVisualSteerAngle = target.
void CSceneVehicleCar::SSimulationWheel::SRealTimeState::Integrate(float dt) {
    wheelSpinAngle = wheelSpinAngle + wheelAngularSpeed * dt;
    currentVisualSteerAngle = targetVisualSteerAngle;
}
// RefreshCollisionTree: no-op in this module.
void CSceneVehicleCar::RefreshCollisionTree() {}
// WheelAt / WheelGetCount: the wheel array of the car.
CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) {
    return wheels[wheelIndex];
}
const CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) const {
    return wheels[wheelIndex];
}
unsigned long CSceneVehicleCar::WheelGetCount(void) const { return wheels.size(); }

// HmsItem()->GetLinearSpeed(out): the physics item's linear speed is a generator global.
static GmVec3 g_linearSpeed{};
static unsigned char g_dummyItem[64];
CHmsItem *CSceneMobil::HmsItem(void) const { return reinterpret_cast<CHmsItem *>(g_dummyItem); }
void CHmsItem::GetLinearSpeed(GmVec3 &out) const { out = g_linearSpeed; }

// ---- helpers ----------------------------------------------------------------------------------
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

// Tuning set by SetActiveTuning and returned from Tunings()->ActiveTuning().
static CSceneVehicleTunings g_tunings;

// ---- car state -------------------------------------------------------------------------------
// The car object is built without running the vehicle constructors (out of this module).
static CSceneVehicleCar *makeCar(Rng &r, int wheelCount) {
    // Built with the stand-in constructor and never destroyed (the destructor chain is not
    // part of this module); the objects are leaked on purpose.
    CSceneVehicleCar *car = new CSceneVehicleCar();
    car->wheels.clear();
    car->wheels.resize(wheelCount);
    for (auto &w : car->wheels) {
        w.axle = r.chance(40) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
        w.realTimeState.contactPresent = r.chance(40);
        w.realTimeState.visualRotation.basisX = {rv(r), rv(r), rv(r)};
        w.realTimeState.visualRotation.basisY = {rv(r), rv(r), rv(r)};
        w.realTimeState.visualRotation.basisZ = {rv(r), rv(r), rv(r)};
        w.realTimeState.currentVisualSteerAngle = rv(r);
        w.realTimeState.targetVisualSteerAngle = rv(r);
        w.realTimeState.wheelSpinAngle = rv(r);
        w.realTimeState.wheelAngularSpeed = rv(r);
    }
    auto &c = car->controls;
    c.lowSpeedGateA = r.chance(15) ? 0.0f : r.uf(0.0f, 1.0f);
    c.lowSpeedGateB = r.chance(15) ? 0.0f : r.uf(0.0f, 1.0f);
    c.steeringControl = r.uf(-1.0f, 1.0f);
    c.specialContactResponseGate = rv(r);
    c.currentSteering = r.uf(-1.0f, 1.0f);
    c.forcedLowSpeedFriction = r.chance(15);
    c.specialContactResponseMode = static_cast<CSceneVehicleCarSpecialContactMode>(r.ui(0, 3));
    c.noGroundFrictionGuard = r.chance(30);
    auto &e = car->engine;
    e.engineInputMax = r.chance(20) ? 0.8f : (r.chance(15) ? r.uf(0.0f, 0.05f) : r.uf(0.0f, 1.0f));
    e.lowSpeedFeedbackGateScale = rv(r);
    e.lowSpeedFeedbackFrictionScale = rv(r);
    e.lowSpeedFeedbackForce = rv(r);
    e.engineInputMemory = r.chance(15) ? r.uf(900.0f, 1200.0f) : r.uf(-0.5f, 1.5f);
    e.targetTransmissionInput = rv(r);
    e.slipRpmScale = r.chance(30) ? 1.0f : r.uf(0.5f, 1.3f);
    e.shiftCooldown = r.chance(40) ? 0.0f : r.uf(-0.01f, 0.1f);
    e.useLowSpeedGateB = r.chance(30);
    e.gearIndex = r.chance(25) ? 0 : r.ui(0, 5);
    auto &g = car->gearedDrive;
    g.engineState = static_cast<CSceneVehicleCarEngineControlState>(r.ui(0, 4));
    g.burnoutPhase = static_cast<CSceneVehicleCarBurnoutPhase>(r.ui(0, 3));
    g.wheelSpeedOverrideActive = r.chance(20);
    g.inputWindowExceeded = r.chance(30);
    g.shiftDirection = static_cast<CSceneVehicleCarShiftDirection>(r.ui(0, 1));
    g.localSpeed = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    auto &sm = car->slipMemory;
    sm.active = r.chance(50);
    sm.lastTick = static_cast<u32>(r.next());
    sm.startTick = static_cast<u32>(r.next());
    sm.elapsedTicks = static_cast<u32>(r.next());
    sm.steeringMemoryTick = static_cast<u32>(r.next());
    sm.steeringMemorySlip = r.chance(50);
    auto &in = car->integration;
    in.updateWheelVisuals = r.chance(80);
    in.integrateWheels = r.chance(80);
    in.integrateEngine = r.chance(80);
    in.zeroHorizontalSpeed = r.chance(20);
    in.speedBlocked = r.chance(20);
    in.speedBlockedSecondary = r.chance(20);
    return car;
}

// Encodings of the car state, in the order read by Tests/VehTuneVectors.lean.
static void pWheel(Words &w, const CSceneVehicleCar::SSimulationWheel &s) {
    pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
    pb(w, s.realTimeState.contactPresent);
    pm(w, s.realTimeState.visualRotation);
    pf(w, s.realTimeState.currentVisualSteerAngle);
    pf(w, s.realTimeState.targetVisualSteerAngle);
    pf(w, s.realTimeState.wheelSpinAngle);
    pf(w, s.realTimeState.wheelAngularSpeed);
}
static void pCar(Words &w, const CSceneVehicleCar &c) {
    pu(w, c.wheels.size());
    for (const auto &s : c.wheels) pWheel(w, s);
    pFloats(w, {c.controls.lowSpeedGateA, c.controls.lowSpeedGateB, c.controls.steeringControl,
                c.controls.specialContactResponseGate, c.controls.currentSteering});
    pb(w, c.controls.forcedLowSpeedFriction);
    pu(w, static_cast<uint64_t>(c.controls.specialContactResponseMode));
    pb(w, c.controls.noGroundFrictionGuard);
    pFloats(w, {c.engine.engineInputMax, c.engine.lowSpeedFeedbackGateScale,
                c.engine.lowSpeedFeedbackFrictionScale, c.engine.lowSpeedFeedbackForce,
                c.engine.engineInputMemory, c.engine.targetTransmissionInput,
                c.engine.slipRpmScale, c.engine.shiftCooldown});
    pb(w, c.engine.useLowSpeedGateB);
    pu(w, static_cast<uint64_t>(c.engine.gearIndex));
    pu(w, static_cast<uint64_t>(c.gearedDrive.engineState));
    pu(w, static_cast<uint64_t>(c.gearedDrive.burnoutPhase));
    pb(w, c.gearedDrive.inputWindowExceeded);
    pu(w, static_cast<uint64_t>(c.gearedDrive.shiftDirection));
    pv(w, c.gearedDrive.localSpeed);
    pb(w, c.slipMemory.active);
    pu(w, c.slipMemory.lastTick);
    pu(w, c.slipMemory.startTick);
    pu(w, c.slipMemory.elapsedTicks);
    pu(w, c.slipMemory.steeringMemoryTick);
    pb(w, c.slipMemory.steeringMemorySlip);
    pb(w, c.integration.updateWheelVisuals);
    pb(w, c.integration.integrateWheels);
    pb(w, c.integration.integrateEngine);
    pb(w, c.integration.zeroHorizontalSpeed);
    pb(w, c.integration.speedBlocked);
    pb(w, c.integration.speedBlockedSecondary);
}

// ---- emission --------------------------------------------------------------------------------
static void emit(const char *name, const Words &in, const Words &out) {
    std::printf("%s", name);
    for (uint64_t x : in) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf(" ;");
    for (uint64_t x : out) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf("\n");
}

// Each test: `n` cases; `seed` is derived from the name and the case index.
using TestFn = void (*)(Rng &r, Words &in, Words &out);

static uint64_t nameSeed(const char *name) {
    uint64_t h = 1469598103934665603ull;
    for (const char *p = name; *p; ++p) h = (h ^ static_cast<unsigned char>(*p)) * 1099511628211ull;
    return h;
}

// ---- tests: vehicle math ----------------------------------------------------------------------
static GmVec3 rvec(Rng &r) { return {rv(r), rv(r), rv(r)}; }
static void tSmooth(Rng &r, Words &in, Words &out) {
    float cur = rv(r), tgt = rv(r), mx = r.chance(10) ? -0.5f : rpos(r) * 3.0f;
    pFloats(in, {cur, tgt, mx});
    pf(out, SmoothValue(cur, tgt, mx));
}
static void tZero(Rng &, Words &, Words &out) { pv(out, SceneVehicleMath::Zero()); }
static void tAccum(Rng &r, Words &in, Words &out) {
    GmVec3 acc = rvec(r), v = rvec(r);
    pv(in, acc); pv(in, v);
    GmVec3 a = acc;
    SceneVehicleMath::Accumulate(a, v);
    pv(out, a);
}
static void tLsq(Rng &r, Words &in, Words &out) { GmVec3 v = rvec(r); pv(in, v); pf(out, SceneVehicleMath::LengthSquared(v)); }
static void tLsqYxz(Rng &r, Words &in, Words &out) { GmVec3 v = rvec(r); pv(in, v); pf(out, SceneVehicleMath::LengthSquaredYXZ(v)); }
static void tDot(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pf(out, SceneVehicleMath::Dot(a, b)); }
static void tDotXyz(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pf(out, SceneVehicleMath::DotXYZ(a, b)); }
static void tDotYxz(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pf(out, SceneVehicleMath::DotYXZ(a, b)); }
static void tScale(Rng &r, Words &in, Words &out) { GmVec3 v = rvec(r); float s = rv(r); pv(in, v); pf(in, s); pv(out, SceneVehicleMath::Scale(v, s)); }
static void tAdd(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pv(out, SceneVehicleMath::Add(a, b)); }
static void tSub(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pv(out, SceneVehicleMath::Subtract(a, b)); }
static void tCross(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pv(out, SceneVehicleMath::Cross(a, b)); }
static void tNormOr(Rng &r, Words &in, Words &out) {
    GmVec3 v = rvec(r), s = rvec(r); float m = r.chance(50) ? 1e-10f : rpos(r);
    pv(in, v); pv(in, s); pf(in, m);
    pv(out, SceneVehicleMath::NormalizeOr(v, s, m));
}
static void tNormLong(Rng &r, Words &in, Words &out) {
    GmVec3 v = rvec(r); float m = r.chance(50) ? 1e-10f : rpos(r);
    pv(in, v); pf(in, m);
    pv(out, SceneVehicleMath::NormalizeIfLongEnough(v, m));
}
static void tAngle(Rng &r, Words &in, Words &out) { GmVec3 a = rvec(r), b = rvec(r); pv(in, a); pv(in, b); pf(out, SceneVehicleMath::Angle(a, b)); }
static void tSubProd(Rng &r, Words &in, Words &out) {
    float a = rv(r), b = rv(r), c = rv(r), d = rv(r);
    pFloats(in, {a, b, c, d}); pf(out, SceneVehicleMath::SubtractProducts(a, b, c, d));
}
static void tRecip(Rng &r, Words &in, Words &out) { float v = rv(r); pf(in, v); pf(out, SceneVehicleMath::Reciprocal(v)); }
static void tVertC(Rng &r, Words &in, Words &out) { GmVec3 v = rvec(r); pv(in, v); pf(out, SceneVehicleMath::VerticalComponent(v)); }
static void tZeroSc(Rng &r, Words &in, Words &out) { float v = rv(r); pf(in, v); pf(out, SceneVehicleMath::ZeroScaled(v)); }
static void tDirSpr(Rng &r, Words &in, Words &out) {
    float a = rv(r), b = rv(r), c = rv(r), d = rv(r);
    pFloats(in, {a, b, c, d}); pf(out, SceneVehicleMath::DirectSpringForce(a, b, c, d));
}
static void tFollowF(Rng &r, Words &in, Words &out) {
    float a = rv(r), b = rv(r), c = rv(r), d = rv(r), e = rv(r);
    pFloats(in, {a, b, c, d, e}); pf(out, SceneVehicleMath::FollowAbsorbForce(a, b, c, d, e));
}
static void tFollowT(Rng &r, Words &in, Words &out) {
    float a = rv(r), b = rv(r), c = rv(r), d = rv(r);
    pFloats(in, {a, b, c, d}); pf(out, SceneVehicleMath::FollowAbsorbTarget(a, b, c, d));
}

// ---- tests: func keys (CFuncKeysReal) ---------------------------------------------------------
// Builds a curve with 0..12 random sorted keys; `queryKey` picks a query on or near a key.
static CFuncKeysReal randomKeys(Rng &r, Words &in, float &x) {
    CFuncKeysReal c;
    int n = r.ui(0, 12);
    std::vector<CFuncKeysReal::Key> keys;
    for (int i = 0; i < n; ++i) {
        float kx = (i > 0 && r.chance(20)) ? keys.back().x : r.uf(-200.0f, 1100.0f);
        keys.push_back({kx, r.uf(-2.0f, 2.0f)});
    }
    std::stable_sort(keys.begin(), keys.end(),
                     [](const CFuncKeysReal::Key &a, const CFuncKeysReal::Key &b) { return a.x < b.x; });
    CFuncKeysReal::ERealInterp interp = r.chance(50) ? CFuncKeysReal::Constant : CFuncKeysReal::Linear;
    c.SetKeys(keys, interp);
    pKeys(in, c);
    int q = r.ui(0, 99);
    if (n > 0 && q < 40) x = keys[r.ui(0, n - 1)].x;             // at a key
    else if (n > 0 && q < 60) x = keys[r.ui(0, n - 1)].x + 1e-5f;  // just above a key
    else if (n > 0 && q < 70) x = keys[r.ui(0, n - 1)].x - 1e-5f;  // just below a key
    else if (q < 75) x = std::numeric_limits<float>::quiet_NaN();  // NaN query
    else x = r.uf(-300.0f, 1200.0f);                              // inside, or outside the range
    return c;
}
static void tFkValue(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long ki = r.chance(80) ? 0ul : static_cast<unsigned long>(r.ui(0, 3));
    pf(in, x); pu(in, ki);
    float v = 0.0f;
    c.GetValue(x, v, ki);
    pf(out, v); pu(out, ki);
}
static void tFkValuePtr(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long ki = r.chance(80) ? 0ul : static_cast<unsigned long>(r.ui(0, 3));
    pf(in, x); pu(in, ki);
    float v = c.GetValue(x, &ki);
    pf(out, v); pu(out, ki);
}
static void tFkPrev(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long n = c.KeyCount();
    unsigned long ki = r.chance(10) ? InvalidEngineIndex : static_cast<unsigned long>(r.ui(0, static_cast<int>(n) + 2));
    pf(in, x); pu(in, ki);
    c.GetPreviousKey(x, ki);
    pu(out, ki);
}
static void tFkBound(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long n = c.KeyCount();
    unsigned long ki = r.chance(10) ? InvalidEngineIndex : static_cast<unsigned long>(r.ui(0, static_cast<int>(n) + 2));
    int fwd = r.chance(50) ? 1 : 0;
    pf(in, x); pu(in, ki); pb(in, fwd != 0);
    unsigned long nki = 0ul;
    c.GetBoundingIndices(x, ki, nki, fwd);
    pu(out, ki); pu(out, nki);
}
static void tFkBlend(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long n = c.KeyCount();
    unsigned long ki = static_cast<unsigned long>(r.ui(0, static_cast<int>(n) + 1));
    float blend = rv(r);
    int fwd = r.chance(50) ? 1 : 0;
    pf(in, x); pu(in, ki); pf(in, blend); pb(in, fwd != 0);
    unsigned long nki = 0ul;
    int ok = c.ComputeBlendCoef(x, ki, nki, blend, fwd);
    pb(out, ok != 0); pu(out, ki); pu(out, nki); pf(out, blend);
}
static void tFkReal(Rng &r, Words &in, Words &out) {
    float x = 0.0f;
    CFuncKeysReal c = randomKeys(r, in, x);
    unsigned long n = c.KeyCount();
    unsigned long ki = static_cast<unsigned long>(r.ui(0, static_cast<int>(n) + 1));
    unsigned long nki = static_cast<unsigned long>(r.ui(0, static_cast<int>(n) + 1));
    float blend = rv(r);
    CFuncKeysReal::ERealInterp interp = r.chance(50) ? CFuncKeysReal::Constant : CFuncKeysReal::Linear;
    int fwd = r.chance(50) ? 1 : 0;
    pf(in, x); pu(in, ki); pu(in, nki); pf(in, blend); pu(in, interp == CFuncKeysReal::Constant ? 1u : 0u); pb(in, fwd != 0);
    float o = 0.0f;
    c.GetRealAt(x, o, ki, nki, blend, interp, fwd);
    pf(out, o); pu(out, ki); pu(out, nki); pf(out, blend);
}

// ---- tests: material --------------------------------------------------------------------------
static void pMaterial(Words &w, const CSceneVehicleMaterial &m) {
    pFloats(w, {m.blendableVals.x, m.blendableVals.y, m.blendableVals.z, m.blendableVals.w});
    pu(w, m.fakeContactBitmap ? 1u : 0u);
    pFloats(w, {m.fakeContactPeriodX, m.fakeContactPeriodZ, m.fakeContactSpeedScale,
                m.fakeContactDepthMax, m.feedbackSpeedDivisor, m.feedbackScale});
    pu(w, m.materialNaturalId);
}
static void randomMaterial(CSceneVehicleMaterial &m, Rng &r) {
    m.blendableVals = {rv(r), rv(r), rv(r), rv(r)};
    m.fakeContactBitmap = r.chance(50) ? reinterpret_cast<CPlugBitmap *>(static_cast<uintptr_t>(0x1000)) : nullptr;
    m.fakeContactPeriodX = rv(r);
    m.fakeContactPeriodZ = rv(r);
    m.fakeContactSpeedScale = rv(r);
    m.fakeContactDepthMax = rv(r);
    m.feedbackSpeedDivisor = rv(r);
    m.feedbackScale = rv(r);
    m.materialNaturalId = static_cast<u32>(r.ui(0, 40));
}
static void tMatConfig(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterial m;
    randomMaterial(m, r);
    pMaterial(in, m);
    CSceneVehicleMaterial::SBlendableVals bv{rv(r), rv(r), rv(r), rv(r)};
    float a = rv(r), b = rv(r), c = rv(r), d = rv(r), e = rv(r), f = rv(r);
    u32 nat = static_cast<u32>(r.ui(0, 40));
    pFloats(in, {bv.x, bv.y, bv.z, bv.w, a, b, c, d, e, f}); pu(in, nat);
    m.Configure(bv, a, b, c, d, e, f, nat);
    pMaterial(out, m);
}
static void tMatAttach(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterial m;
    randomMaterial(m, r);
    pMaterial(in, m);
    bool present = r.chance(60);
    pu(in, present ? 1u : 0u);
    m.AttachFakeContactBitmap(present ? reinterpret_cast<CPlugBitmap *>(static_cast<uintptr_t>(0x2000)) : nullptr);
    pMaterial(out, m);
}
static void pContainer(Words &w, const CSceneVehicleMaterialContainer &c) {
    pu(w, c.materials.size());
    for (const auto &m : c.materials) pMaterial(w, *m);
}
static void randomContainer(CSceneVehicleMaterialContainer &c, Rng &r, int n) {
    c.Clear();
    for (int i = 0; i < n; ++i) randomMaterial(c.AddMaterial(), r);
}
static void tMatClear(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterialContainer c;
    randomContainer(c, r, r.ui(0, 5));
    pContainer(in, c);
    c.Clear();
    pContainer(out, c);
}
static void tMatAdd(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterialContainer c;
    randomContainer(c, r, r.ui(0, 5));
    pContainer(in, c);
    CSceneVehicleMaterial &added = c.AddMaterial();
    u32 index = static_cast<u32>(c.materials.size() - 1);
    pContainer(out, c);
    pu(out, index);
    pMaterial(out, added);
}
static void tMatCount(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterialContainer c;
    randomContainer(c, r, r.ui(0, 6));
    pContainer(in, c);
    pu(out, c.MaterialCount());
}
static void tMatAt(Rng &r, Words &in, Words &out) {
    CSceneVehicleMaterialContainer c;
    int n = r.ui(1, 6);
    randomContainer(c, r, n);
    pContainer(in, c);
    u32 index = static_cast<u32>(r.ui(0, n - 1));
    pu(in, index);
    pMaterial(out, *c.MaterialAt(index));
}

// ---- tests: struct (CSceneVehicleStruct) ------------------------------------------------------
static void pStructWheel(Words &w, const CSceneVehicleStruct::SSimulationWheel &s) {
    // surfaceId: 0 invalid, n + 1 numbered
    u32 number = 0;
    if (s.surfaceId.Id().TryGetNumber(number)) pu(w, number + 1u);
    else pu(w, 0u);
    pb(w, s.killsLateralSpeedOnContact);
    pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
}
static void randomStructWheel(CSceneVehicleStruct::SSimulationWheel &s, Rng &r) {
    if (r.chance(60)) s.surfaceId.id_.SetNumber(static_cast<u32>(r.ui(0, 999)));
    else s.surfaceId.Reset();
    s.killsLateralSpeedOnContact = r.chance(50);
    s.axle = r.chance(50) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
}
static void pStruct(Words &w, const CSceneVehicleStruct &s) {
    pu(w, s.simulationWheels.size());
    for (const auto &x : s.simulationWheels) pStructWheel(w, x);
    pSlot(w, s.feedbackRamp1Curve);
    pSlot(w, s.feedbackRamp0Curve);
    pSlot(w, s.default30To100Curve);
}
static void randomStruct(CSceneVehicleStruct &s, Rng &r, int n) {
    s.ResetSimulationState();
    s.SetSimulationWheelCount(n);
    for (u32 i = 0; i < static_cast<u32>(n); ++i) randomStructWheel(s.SimulationWheelAt(i), r);
}
static void tStructWheelReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleStruct::SSimulationWheel s;
    randomStructWheel(s, r);
    pStructWheel(in, s);
    s.Reset();
    pStructWheel(out, s);
}
static void tStructSetCount(Rng &r, Words &in, Words &out) {
    CSceneVehicleStruct s;
    randomStruct(s, r, r.ui(0, 4));
    pStruct(in, s);
    u32 count = static_cast<u32>(r.ui(0, 6));
    pu(in, count);
    s.SetSimulationWheelCount(count);
    pStruct(out, s);
}
static void tStructAt(Rng &r, Words &in, Words &out) {
    CSceneVehicleStruct s;
    int n = r.ui(1, 5);
    randomStruct(s, r, n);
    pStruct(in, s);
    u32 index = static_cast<u32>(r.ui(0, n - 1));
    pu(in, index);
    pStructWheel(out, s.SimulationWheelAt(index));
}
static void tStructReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleStruct s;
    randomStruct(s, r, r.ui(0, 4));
    pStruct(in, s);
    s.ResetSimulationState();
    pStruct(out, s);
}
static void tStructBind(Rng &r, Words &in, Words &out) {
    CSceneVehicleStruct s;
    randomStruct(s, r, r.ui(0, 3));
    CSceneVehicleTuningCurve a, b, c;
    bindCurve(a, r, -200.0f, 1100.0f, -2.0f, 2.0f);
    bindCurve(b, r, -200.0f, 1100.0f, -2.0f, 2.0f);
    CSceneVehicleTuningCurve none;
    bool useC = r.chance(70);
    (void)none;
    if (useC) bindCurve(c, r, -200.0f, 1100.0f, -2.0f, 2.0f);
    pStruct(in, s);
    pSlot(in, a);
    pSlot(in, b);
    pSlot(in, useC ? c : none);
    s.BindFeedbackCurves(a, b, useC ? c : none);
    pStruct(out, s);
    pKeys(out, s.FeedbackRamp1Curve());
    pKeys(out, s.FeedbackRamp0Curve());
}

// ---- tests: tuning ----------------------------------------------------------------------------
static void tTuneDefaults(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    CSceneVehicleCarTuning d; // ctor = ResetToDefaults
    pT(out, d);
}
static void tTuneReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    t.ResetToDefaults();
    pT(out, t);
}
static void tTuneInit(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    t.M6InitRpmDelta();
    pT(out, t);
}
static void tTuneCheck(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    t.M6CheckRpmWantedConstistensy();
    pT(out, t);
}
static void tTuneCreateDefault(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    t.CreateDefaultData();
    pT(out, t);
}
static void tTuneNod(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    t.OnNodLoaded();
    pT(out, t);
}
// Speed-scaled and plain curve getters: input tuning + argument, output value.
template <int Which>
static void tGetter(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    float speed = r.chance(10) ? rv(r) : r.uf(-50.0f, 300.0f);
    pf(in, speed);
    float v = 0.0f;
    switch (Which) {
    case 0: v = t.GetMaxSideFrictionFromSpeed(speed); break;
    case 1: v = t.GetRolloverLateralFromSpeed(speed); break;
    case 2: v = t.GetSteerDriveTorqueFromSpeed(speed); break;
    case 3: v = t.GetWaterFrictionFromSpeed(speed); break;
    case 4: v = t.M4GetSteerRadiusFromSpeed(speed); break;
    case 5: v = t.M4GetMaxFrictionForceFromSpeed(speed); break;
    case 6: v = t.M5GetAccelFromSpeed(speed); break;
    case 7: v = t.M5GetSlippingAccelFromSpeed(speed); break;
    case 8: v = t.M5GetSteerSlowDownFromSpeed(speed); break;
    case 9: v = t.M5GetLateralContactSlowDownFromSpeed(speed); break;
    case 10: v = t.M6GetRearGearAccelFromSpeed(speed); break;
    case 11: v = t.M6GetBurnoutRadiusFromSpeed(speed); break;
    case 12: v = t.M6GetBurnoutRolloverFromSpeed(speed); break;
    case 13: v = t.M6GetDonutRolloverFromSpeed(speed); break;
    case 14: v = t.M6GetRolloverLateralFromSpeedRatio(speed); break;
    default: break;
    }
    pf(out, v);
}
// Linear getters: they change the curve mode of the tuning, so the tuning is an output too.
template <int Which>
static void tLinear(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    float speed = r.chance(10) ? rv(r) : r.uf(-50.0f, 300.0f);
    pf(in, speed);
    float v = 0.0f;
    if (Which == 0) v = t.GetAccelFromSpeed(speed);
    else if (Which == 1) v = t.GetLateralContactSlowDownFromSpeed(speed);
    else v = t.GetSteerSlowDownFromSpeed(speed);
    pf(out, v);
    pT(out, t);
}
static void tRolloverCoef(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    float angle = r.uf(-1.0f, 3.0f);
    pf(in, angle);
    pf(out, t.GetRolloverLateralCoefFromAngle(angle));
}
static void tModulation(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    float d = r.chance(10) ? t.suspension.damperModulationMinAbsorb : r.uf(-1.0f, 2.0f);
    pf(in, d);
    pf(out, t.M6GetModulationFromDamperAbsorbVal(d));
}
static void tLatBurnout(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    float radius = r.uf(-10.0f, 90.0f);
    pf(in, radius);
    pf(out, t.M6GetLateralSpeedFromBurnoutRadius(radius));
}
static void tGear(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    int gear = r.ui(0, 5);
    pu(in, static_cast<uint64_t>(gear));
    pf(out, t.GearRatio(gear));
    pf(out, t.UpshiftThreshold(gear));
    pf(out, t.DownshiftThreshold(gear));
    pf(out, t.TargetInputBias(gear));
}

// ---- tests: powertrain ------------------------------------------------------------------------
static void tAirborne(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    pCar(in, *car);
    pu(out, static_cast<uint64_t>(car->AreAllWheelsAirborne()));
}
static void tClamp(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    pCar(in, *car);
    car->ClampEngineInput();
    pCar(out, *car);
}
static void tWeighted(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, 0);
    pCar(in, *car);
    pf(out, car->TransmissionWeightedSpeed());
}
static void tLegacy(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    float input = rv(r), dt = r.uf(0.0f, 0.05f);
    int blocked = r.chance(30) ? 1 : 0;
    pFloats(in, {input, dt}); pb(in, blocked != 0);
    car->IntegrateLegacyEngine(&t, input, dt, blocked);
    pCar(out, *car);
}
static void tDirectional(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    car->gearedDrive.localSpeed.z = r.uf(-5.0f, 6.0f);
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    float dt = r.uf(0.0f, 0.05f);
    int inputActive = r.chance(70) ? 1 : 0;
    auto state = r.chance(50) ? CSceneVehicleCarEngineControlState_ForwardTransition
                              : CSceneVehicleCarEngineControlState_ReverseTransition;
    pFloats(in, {dt}); pb(in, inputActive != 0); pu(in, static_cast<uint64_t>(state));
    car->UpdateDirectionalTransitionInput(&t, dt, inputActive, state);
    pCar(out, *car);
}
static void tTransitions(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    car->gearedDrive.localSpeed.z = r.uf(-4.0f, 5.0f);
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    int inputActive = r.chance(70) ? 1 : 0;
    int burnout = r.chance(30) ? 1 : 0;
    pb(in, inputActive != 0); pb(in, burnout != 0);
    car->UpdateTransmissionTransitions(&t, inputActive, burnout);
    pCar(out, *car);
}
static void tGeared(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    car->gearedDrive.localSpeed.z = r.uf(-5.0f, 6.0f);
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    float dt = r.uf(0.0f, 0.05f);
    int inputActive = r.chance(70) ? 1 : 0;
    int blocked = r.chance(20) ? 1 : 0;
    pf(in, dt); pb(in, inputActive != 0); pb(in, blocked != 0);
    car->IntegrateGearedEngine(&t, dt, inputActive, blocked);
    pCar(out, *car);
}
static void tEngineInt(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 4));
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    float input = r.chance(20) ? 0.0f : rv(r), dt = r.uf(0.0f, 0.05f);
    pFloats(in, {input, dt});
    g_tunings.SetActiveTuning(t);
    car->tuningContainer = &g_tunings;
    car->EngineIntegrate(input, dt);
    pCar(out, *car);
}
static void tWheelVisual(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, 1);
    if (r.chance(70)) car->wheels[0].axle = VehicleWheelAxle::Front;
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    auto &w = car->wheels[0];
    GmMat3 rest;
    rest.basisX = {rv(r), rv(r), rv(r)};
    rest.basisY = {rv(r), rv(r), rv(r)};
    rest.basisZ = {rv(r), rv(r), rv(r)};
    GmIso4 pose;
    pose.rotation = rest;
    w.surfaceHandler.SetRestPose(pose);
    pm(in, rest);
    float vfs = r.chance(10) ? rv(r) : r.uf(-50.0f, 300.0f), dt = r.uf(0.0f, 0.05f), vsd = r.chance(10) ? 0.0f : r.uf(0.5f, 60.0f);
    pFloats(in, {vfs, dt, vsd});
    car->UpdateWheelVisualState(w, &t, vfs, dt, vsd);
    pWheel(out, w);
}
static void tSteer(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, 0);
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    float dt = r.uf(0.0f, 0.05f);
    pf(in, dt);
    car->UpdateCurrentSteering(&t, dt);
    pCar(out, *car);
}
static void tIntegrateVehicle(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCar(r, r.ui(0, 3));
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    pT(in, t);
    pCar(in, *car);
    GmVec3 linear = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    g_linearSpeed = linear;
    pv(in, linear);
    float dt = r.uf(0.0f, 0.05f);
    pf(in, dt);
    for (auto &w : car->wheels) {
        GmIso4 pose;
        pose.rotation.basisX = {rv(r), rv(r), rv(r)};
        pose.rotation.basisY = {rv(r), rv(r), rv(r)};
        pose.rotation.basisZ = {rv(r), rv(r), rv(r)};
        w.surfaceHandler.SetRestPose(pose);
        pm(in, w.surfaceHandler.RestRotation());
    }
    g_tunings.SetActiveTuning(t);
    car->tuningContainer = &g_tunings;
    car->IntegrateVehicle(dt);
    pCar(out, *car);
}

// Test table: name, function, and the number of cases relative to N.
struct Entry { const char *name; TestFn fn; int divisor; };

static const Entry kTests[] = {
    {"SMOOTH", tSmooth, 1}, {"SVZERO", tZero, 1}, {"ACCUM", tAccum, 1}, {"LSQ", tLsq, 1},
    {"LSQYXZ", tLsqYxz, 1}, {"DOT", tDot, 1}, {"DOTXYZ", tDotXyz, 1}, {"DOTYXZ", tDotYxz, 1},
    {"VSCALE", tScale, 1}, {"VADD", tAdd, 1}, {"VSUB", tSub, 1}, {"VCROSS", tCross, 1},
    {"NORMOR", tNormOr, 1}, {"NORMLONG", tNormLong, 1}, {"VANGLE", tAngle, 1},
    {"SUBPROD", tSubProd, 1}, {"RECIP", tRecip, 1}, {"VERTC", tVertC, 1}, {"ZEROSC", tZeroSc, 1},
    {"DIRSPR", tDirSpr, 1}, {"FOLLOWF", tFollowF, 1}, {"FOLLOWT", tFollowT, 1},
    {"FKVAL", tFkValue, 1}, {"FKVALP", tFkValuePtr, 1}, {"FKBOUND", tFkBound, 1},
    {"FKPREV", tFkPrev, 1},
    {"FKBLEND", tFkBlend, 1}, {"FKREAL", tFkReal, 1},
    {"MCFG", tMatConfig, 1}, {"MATT", tMatAttach, 1}, {"MCLR", tMatClear, 1}, {"MADD", tMatAdd, 1},
    {"MCNT", tMatCount, 1}, {"MAT", tMatAt, 1},
    {"SWRESET", tStructWheelReset, 1}, {"SWCNT", tStructSetCount, 1}, {"SWAT", tStructAt, 1},
    {"SRST", tStructReset, 1}, {"SBIND", tStructBind, 1},
    {"TDEF", tTuneDefaults, 10}, {"TRST", tTuneReset, 10}, {"TINIT", tTuneInit, 10},
    {"TCHK", tTuneCheck, 10}, {"TNOD", tTuneNod, 10}, {"TCDD", tTuneCreateDefault, 10},
    {"TMAXSIDE", tGetter<0>, 10}, {"TROLL", tGetter<1>, 10}, {"TSDRIVE", tGetter<2>, 10},
    {"TWATER", tGetter<3>, 10}, {"TM4STEER", tGetter<4>, 10}, {"TM4MAXF", tGetter<5>, 10},
    {"TM5ACCEL", tGetter<6>, 10}, {"TM5SLIP", tGetter<7>, 10}, {"TM5SLOW", tGetter<8>, 10},
    {"TM5LAT", tGetter<9>, 10}, {"TM6REAR", tGetter<10>, 10}, {"TM6BRAD", tGetter<11>, 10},
    {"TM6BROLL", tGetter<12>, 10}, {"TM6DONUT", tGetter<13>, 10}, {"TM6RATIO", tGetter<14>, 10},
    {"TLINACC", tLinear<0>, 10}, {"TLINLAT", tLinear<1>, 10}, {"TLINSLOW", tLinear<2>, 10},
    {"TROLLCOEF", tRolloverCoef, 10}, {"TMODUL", tModulation, 10}, {"TLATBR", tLatBurnout, 10},
    {"TGEAR", tGear, 10},
    {"PAIR", tAirborne, 10}, {"PCLAMP", tClamp, 10}, {"PTWS", tWeighted, 10}, {"PLEG", tLegacy, 10},
    {"PDIR", tDirectional, 10}, {"PTRANS", tTransitions, 10}, {"PGEAR", tGeared, 10},
    {"PENG", tEngineInt, 10}, {"PWVIS", tWheelVisual, 10}, {"PSTEER", tSteer, 10},
    {"PINTV", tIntegrateVehicle, 10},
};

int main(int argc, char **argv) {
    long n = argc > 1 ? std::atol(argv[1]) : 2000;
    for (const Entry &e : kTests) {
        long count = n / e.divisor;
        if (count < 1) count = 1;
        for (long i = 0; i < count; ++i) {
            Rng r(nameSeed(e.name) ^ (static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ull));
            g_pool.clear();
            Words in, out;
            e.fn(r, in, out);
            emit(e.name, in, out);
        }
    }
    return 0;
}
