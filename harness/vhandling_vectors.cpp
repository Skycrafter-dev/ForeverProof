// Differential vectors for the geared-drive / burnout module (scene_vehicle_car_handling.cpp) and the
// CSceneVehicleCar core module (scene_vehicle_car.cpp). Both module sources are #included below, so the
// real code is what runs. Callees owned by other modules are the stand-ins at the end of the stand-in
// section; Tests/VHandlingVectors.lean uses the same stand-ins (CarCallees / CarEnv in Handling.lean).
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers, floats as bits)
// Usage: vhandling_vectors [N]   (N cases for cheap functions, N/10 for tuning-sized inputs)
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
#include "engine/physics/dynamics/hms_dyna.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/scene/scene_mobil.h"
#undef protected
#undef private

// Module sources under test (and the module's own support sources).
#include "engine/core/func_keys_real.cpp"
#include "engine/scene/scene_vehicle_math.cpp"
#include "engine/scene/scene_vehicle_car_tuning.cpp"
#include "engine/scene/scene_vehicle_car_handling.cpp"
#include "engine/scene/scene_vehicle_car.cpp"

// ---- globals driven by the generator ----------------------------------------------------------
static GmVec3 g_bodyCenter{};
static bool g_hasSolid = true;
static bool g_hasDyna = false;
static float g_blend = 0.5f;
static GmIso4 g_corpusIso{};
static CSceneVehicleTunings g_tunings;
static CSceneVehicleCarTuning g_tuneObj;
alignas(16) static unsigned char g_solidBuf[sizeof(CPlugSolid)];  // zeroed; the solid is not constructed
static CPlugSolid &solidRef() { return *reinterpret_cast<CPlugSolid *>(g_solidBuf); }
static bool g_angSet = false;
static float g_angVal = 0.0f;
static CSceneVehicleMaterial g_mats[8];
static CSceneVehicleMaterialContainer g_matContainer;
static CSceneVehicleCarWheelSurfaceObserver *g_observers[4];
alignas(16) static unsigned char g_dummyItem[sizeof(CHmsItem)];
alignas(16) static unsigned char g_dummyDyna[sizeof(CHmsDyna)];

// Wheel-surface observer: preserves the vehicle dynamics for even ids.
struct FakeObserver : CSceneVehicleCarWheelSurfaceObserver {
    int id = 0;
    bool PreservesVehicleDynamics(void) const noexcept override { return id % 2 == 0; }
    void OnWheelSurfaceUpdated(CSceneVehicleCar &, CSceneVehicleCar::SSimulationWheel &) override {}
};
// Corpus 0 of the body: its location is the generator's g_corpusIso.
struct FakeCorpus : CHmsCorpus {
    const GmIso4 *GetLocation(void) const override { return &g_corpusIso; }
};
static FakeCorpus g_fakeCorpus;

// ---- stand-ins for callees outside the two modules (mirrored in Tests/VHandlingVectors.lean) ----
// AddVehicleCentralForce(f): force += f.
void CSceneVehicleCar::AddVehicleCentralForce(const GmVec3 &force) {
    forceAccumulators.force = SceneVehicleMath::Add(forceAccumulators.force, force);
}
// AddVehicleTorque(t): impulse += t.
void CSceneVehicleCar::AddVehicleTorque(const GmVec3 &torque) {
    forceAccumulators.impulse = SceneVehicleMath::Add(forceAccumulators.impulse, torque);
}
// WheelAddForceToVehicle(wheel, f): force += f * wheel.wheelAngularSpeed.
void CSceneVehicleCar::WheelAddForceToVehicle(SSimulationWheel &wheel, const GmVec3 &force) {
    forceAccumulators.force = SceneVehicleMath::Add(
        forceAccumulators.force, SceneVehicleMath::Scale(force, wheel.realTimeState.wheelAngularSpeed));
}
// WheelReset(wheel): slipping = true, wheelSpinAngle = 0.25.
void CSceneVehicleCar::WheelReset(SSimulationWheel &wheel) {
    wheel.realTimeState.slipping = true;
    wheel.realTimeState.wheelSpinAngle = 0.25f;
}
// ComputeForces(dt): impulse.z += dt * 2.
void CSceneVehicleCar::ComputeForces(float dt) {
    forceAccumulators.impulse.z = forceAccumulators.impulse.z + dt * 2.0f;
}
// AfterContacts(): lastComputeForcesTick += 1.
void CSceneVehicleCar::AfterContacts(void) { lastComputeForcesTick = lastComputeForcesTick + 1u; }
// GetRouletteCurrentBoostFactor(): 0.5 + progressRatio * 0.25.
float CSceneVehicleCar::GetRouletteCurrentBoostFactor(void) const {
    return 0.5f + turbo.progressRatio * 0.25f;
}
// UpdateParamsFromTuning(): specialContactResponseGate += 0.125.
void CSceneVehicleCar::UpdateParamsFromTuning(void) {
    controls.specialContactResponseGate = controls.specialContactResponseGate + 0.125f;
}
// WheelGetCount(): the wheel array size.
unsigned long CSceneVehicleCar::WheelGetCount(void) const { return wheels.size(); }

// CSceneVehicle (base module): the base part of VehicleReset / OnEnterScene / VehicleUpdateAsync.
void CSceneVehicle::VehicleReset(void) {
    water.splashPending = false;
    updateAsync = true;
}
void CSceneVehicle::OnEnterScene(void) { water.splashPending = true; }
void CSceneVehicle::VehicleUpdateAsync(void) { water.splashLocalSpeed.y = water.splashLocalSpeed.y + 1.0f; }
u32 CSceneVehicle::VehicleEventValue(EVehicleEvent event) const {
    return event == EVehicleEvent_None ? 1u : 7u;
}
float CSceneVehicle::VehicleStateComputeBlendVal(void) { return g_blend; }
CSceneVehicle::RuntimeClone CSceneVehicle::CaptureRuntimeClone(void) const noexcept {
    RuntimeClone clone;
    clone.updateAsync = updateAsync;
    clone.networked = networked;
    clone.predictionDelayTicks = predictionDelayTicks;
    clone.asyncPeriodSeconds = asyncPeriodSeconds;
    return clone;
}
void CSceneVehicle::RestoreRuntimeClone(const RuntimeClone &clone) noexcept {
    updateAsync = clone.updateAsync;
    networked = clone.networked;
    predictionDelayTicks = clone.predictionDelayTicks;
    asyncPeriodSeconds = clone.asyncPeriodSeconds;
}
// SVehicleState (base): reset, set, set-blend of the base state.
void CSceneVehicle::SVehicleState::VehicleStateReset(void) {
    forwardSpeed = 0.0f;
    sideSpeed = 0.0f;
    steeringControl = 0.0f;
    lowSpeedGateA = 0.0f;
    lowSpeedGateB = 0.0f;
    turboActive = 0u;
    turboProgressRatio = 0.0f;
    wheelSpeedOverrideActive = 0u;
    surfaceFeedbackAccumulator = 0.0f;
    localLinearSpeed = {};
    vehicleEvent0Value = 1u;
    waterSplashEventCounter = 1u;
}
void CSceneVehicle::SVehicleState::VehicleStateSet(const SVehicleState &rhs) {
    forwardSpeed = rhs.forwardSpeed;
    sideSpeed = rhs.sideSpeed;
    corpusIso = rhs.corpusIso;
    localLinearSpeed = rhs.localLinearSpeed;
    turboActive = rhs.turboActive;
    lowSpeedGateA = rhs.lowSpeedGateA;
    lowSpeedGateB = rhs.lowSpeedGateB;
    steeringControl = rhs.steeringControl;
}
void CSceneVehicle::SVehicleState::VehicleStateSetBlend(const SVehicleState &from,
                                                        const SVehicleState &to, float blend) {
    forwardSpeed = from.forwardSpeed * (1.0f - blend) + to.forwardSpeed * blend;
    steeringControl = to.steeringControl;
    corpusIso = to.corpusIso;
    localLinearSpeed = from.localLinearSpeed;
    vehicleEvent0Value = to.vehicleEvent0Value;
    lowSpeedGateA = from.lowSpeedGateA * (1.0f - blend) + to.lowSpeedGateA * blend;
}

// Material container: 8 fixed materials; index is taken modulo 8. MaterialRemapAt(i) = (3i+1) % 5.
CSceneVehicleMaterial *CSceneVehicleMaterialContainer::MaterialAt(u32 index) const {
    return const_cast<CSceneVehicleMaterial *>(&g_mats[index % 8]);
}
CSceneVehicleMaterialRemapIndex &CSceneVehicle::MaterialRemapAt(u32 materialId) {
    static CSceneVehicleMaterialRemapIndex tmp;
    tmp = static_cast<CSceneVehicleMaterialRemapIndex>((materialId * 3u + 1u) % 5u);
    return tmp;
}

// Hms item stand-ins: the body's solid, corpus 0 and the first dyna.
CHmsItem *CSceneMobil::HmsItem(void) const {
    return g_hasSolid ? reinterpret_cast<CHmsItem *>(g_dummyItem) : nullptr;
}
CPlugSolid *CHmsItem::Solid(void) const {
    solidRef().Physical().Parameters().localCenterOfMass = g_bodyCenter;
    return &solidRef();
}
CHmsCorpus *CHmsItem::CorpusAt(u32) const { return &g_fakeCorpus; }
CHmsDyna *CHmsItem::FirstDyna(void) const {
    return g_hasDyna ? reinterpret_cast<CHmsDyna *>(g_dummyDyna) : nullptr;
}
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

// ---- encoders: the word order is the one read by Tests/VHandlingVectors.lean ------------------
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

// The whole car state (every field the module reads or writes, except CMwId / CHmsCorpusId members
// that the module copies and never changes). Lean: rCarFull / oCarFull.
static void pCarFull(Words &w, const CSceneVehicleCar &c) {
    pb(w, c.updateAsync); pb(w, c.networked); pu(w, c.predictionDelayTicks); pf(w, c.asyncPeriodSeconds);
    pv(w, c.water.boxLocal.center); pv(w, c.water.boxLocal.halfExtents);
    pb(w, c.water.splashPending); pv(w, c.water.splashLocalSpeed);
    pu(w, c.wheels.size());
    for (const auto &s : c.wheels) pWheel(w, s);
    pu(w, c.wheelSurfaceObserver == nullptr ? 0u : static_cast<uint64_t>(
        std::find(g_observers, g_observers + 4, c.wheelSurfaceObserver) - g_observers + 1));
    pControls(w, c.controls);
    pFeedback(w, c.feedback);
    pf(w, c.linearSpeedCap);
    pIntegration(w, c.integration);
    pVSC(w, c.frameHistory.physicsPrevious);
    pVSC(w, c.frameHistory.physicsCurrent);
    pVSC(w, c.frameHistory.asyncCurrent);
    pVSC(w, c.frameHistory.asyncPrevious);
    pEngine(w, c.engine);
    pf(w, c.reverseGearSpeedThreshold);
    pTurbo(w, c.turbo);
    pAir(w, c.airControl);
    pContacts(w, c.contacts);
    pRadius(w, c.radiusSteering);
    pSlip(w, c.slipMemory);
    pGeared(w, c.gearedDrive);
    pu(w, c.lastComputeForcesTick);
    for (const auto &p : c.dynaParts) pSpr(w, p.spring);
    pAccum(w, c.forceAccumulators);
}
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

// ---- random states ----------------------------------------------------------------------------
static float sr(Rng &r, float lo, float hi) { return r.chance(4) ? 0.0f : r.uf(lo, hi); }
static GmVec3 sv(Rng &r, float lo, float hi) { return {sr(r, lo, hi), sr(r, lo, hi), sr(r, lo, hi)}; }
static GmVec3 upish(Rng &r) { return {sr(r, -0.2f, 0.2f), 1.0f + sr(r, -0.2f, 0.2f), sr(r, -0.2f, 0.2f)}; }
static GmMat3 sm(Rng &r) {
    GmMat3 m;
    m.basisX = sv(r, -1.0f, 1.0f);
    m.basisY = sv(r, -1.0f, 1.0f);
    m.basisZ = sv(r, -1.0f, 1.0f);
    return m;
}
static GmIso4 si(Rng &r) {
    GmIso4 i;
    i.rotation = sm(r);
    i.translation = sv(r, -2.0f, 2.0f);
    return i;
}
static void randomWS(Rng &r, CSceneVehicleCar::SSimulationWheel::SState &s) {
    s.damperAbsorb = sr(r, -1.0f, 2.0f);
    s.wheelSpinAngle = sr(r, -4.0f, 4.0f);
    s.currentVisualSteerAngle = sr(r, -0.6f, 0.6f);
    s.contactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    s.contactPresent = r.chance(60);
    s.slipping = r.chance(40);
    s.worldSurfacePoint = sv(r, -3.0f, 3.0f);
    s.localSurfacePoint = sv(r, -1.0f, 1.0f);
    s.visualRotation = sm(r);
    s.rejectedNormalContact = r.chance(20);
    s.rejectedNormalContactPoint = sv(r, -1.0f, 1.0f);
}
static void randomWheel(Rng &r, CSceneVehicleCar::SSimulationWheel &w) {
    w.killsLateralSpeedOnContact = r.chance(30);
    w.axle = r.chance(40) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
    w.rollingRadius = r.chance(10) ? 0.0f : r.uf(0.2f, 0.6f);
    w.surfaceHandler.currentIso = si(r);
    w.surfaceHandler.restIso = si(r);
    w.forceApplicationPoint = sv(r, -1.0f, 1.0f);
    auto &t = w.realTimeState;
    t.damperAbsorb = sr(r, -1.0f, 2.0f);
    t.damperVelocity = sr(r, -2.0f, 2.0f);
    t.maxReplacementY = sr(r, -0.3f, 0.3f);
    t.visualRotation = sm(r);
    t.contactFrame = sm(r);
    t.latestContactPoint = sv(r, -2.0f, 2.0f);
    t.wheelAngularSpeed = sr(r, -20.0f, 40.0f);
    t.contactPresent = r.chance(65);
    t.contactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    t.slipping = r.chance(30);
    t.peerZAxisInCarLocal = sv(r, -1.0f, 1.0f);
    t.contactNormalSampleCount = static_cast<u32>(r.ui(0, 5));
    t.accumulatedContactNormal = r.chance(75) ? upish(r) : sv(r, -1.0f, 1.0f);
    t.wheelSpinAngle = sr(r, -4.0f, 4.0f);
    t.currentVisualSteerAngle = sr(r, -0.6f, 0.6f);
    t.targetVisualSteerAngle = sr(r, -0.6f, 0.6f);
    t.rejectedNormalContact = r.chance(20);
    t.rejectedNormalContactPoint = sv(r, -1.0f, 1.0f);
    randomWS(r, w.previousPhysicsState);
    randomWS(r, w.currentPhysicsState);
    randomWS(r, w.previousAsyncState);
    randomWS(r, w.asyncState);
}
static void randomVS(Rng &r, CSceneVehicle::SVehicleState &s) {
    s.forwardSpeed = sr(r, -5.0f, 40.0f);
    s.sideSpeed = sr(r, -3.0f, 3.0f);
    s.steeringControl = sr(r, -1.0f, 1.0f);
    s.lowSpeedGateA = r.chance(30) ? 0.1f : sr(r, -0.3f, 1.3f);
    s.lowSpeedGateB = r.chance(30) ? 0.1f : sr(r, -0.3f, 1.3f);
    s.turboActive = static_cast<u32>(r.ui(0, 1));
    s.turboProgressRatio = sr(r, 0.0f, 1.0f);
    s.wheelSpeedOverrideActive = static_cast<u32>(r.ui(0, 1));
    s.surfaceFeedbackAccumulator = sr(r, -1.0f, 1.0f);
    s.feedbackSideSpringValue = sr(r, -1.0f, 1.0f);
    s.feedbackForwardSpringValue = sr(r, -1.0f, 1.0f);
    s.feedbackRamp1 = sr(r, 0.0f, 1.0f);
    s.feedbackRamp0 = sr(r, 0.0f, 1.0f);
    s.corpusIso = si(r);
    s.vehicleEvent0Value = static_cast<u32>(r.ui(0, 2));
    s.waterSplashEventCounter = static_cast<u32>(r.ui(0, 2));
    s.localLinearSpeed = sv(r, -4.0f, 4.0f);
    s.materialFeedbackSpeed = sr(r, 0.0f, 30.0f);
    s.materialFeedbackIntensity = sr(r, 0.0f, 1.0f);
}
static void randomVSC(Rng &r, CSceneVehicleCar::SVehicleCarState &s) {
    randomVS(r, s);
    s.engineInputMemory = sr(r, -0.5f, 1.5f);
    s.airControlRefreshMemory = r.chance(40);
    s.engineControlState = static_cast<CSceneVehicleCarEngineControlState>(r.ui(0, 4));
    s.shiftDirection = static_cast<CSceneVehicleCarShiftDirection>(r.ui(0, 1));
    s.hasWheelContact = r.chance(50);
    s.hasBodyContact = r.chance(30);
    s.bodyContactVerticalAngle = sr(r, -1.0f, 1.0f);
    s.bodyContactZPositive = r.chance(50);
    s.bodyContactHorizontalAngle = sr(r, -1.0f, 1.0f);
    s.noGroundFrictionGuard = r.chance(30);
}
// Random car with `n` wheels, every encoded field set. Burnout phases and ticks are biased so that
// the phase transitions are reached.
static void randomCarFull(Rng &r, CSceneVehicleCar &c, int n) {
    c.updateAsync = r.chance(85);
    c.networked = r.chance(40);
    c.predictionDelayTicks = static_cast<u32>(r.ui(0, 3));
    c.asyncPeriodSeconds = r.chance(30) ? 0.0f : r.uf(0.0f, 0.05f);
    c.water.boxLocal.center = sv(r, -3.0f, 3.0f);
    c.water.boxLocal.halfExtents = {r.uf(0.0f, 2.0f), r.uf(0.0f, 2.0f), r.uf(0.0f, 2.0f)};
    c.water.splashPending = r.chance(30);
    c.water.splashLocalSpeed = sv(r, -2.0f, 2.0f);
    c.wheels.clear();
    c.wheels.resize(n);
    for (auto &w : c.wheels) randomWheel(r, w);
    c.wheelSurfaceObserver = r.chance(40) ? nullptr : g_observers[r.ui(0, 3)];
    auto &k = c.controls;
    k.lowSpeedGateA = r.chance(30) ? 0.1f : sr(r, -0.3f, 1.3f);
    k.lowSpeedGateB = r.chance(30) ? 0.1f : sr(r, -0.3f, 1.3f);
    k.steeringControl = sr(r, -1.0f, 1.0f);
    k.specialContactResponseGate = sr(r, -1.0f, 1.0f);
    k.currentSteering = sr(r, -1.0f, 1.0f);
    k.forcedLowSpeedFriction = r.chance(12);
    k.specialContactResponseMode = static_cast<CSceneVehicleCarSpecialContactMode>(r.ui(0, 3));
    k.noGroundFrictionGuard = r.chance(30);
    auto &f = c.feedback;
    f.forwardSpring.stiffness = 150.0f; f.forwardSpring.damping = 8.0f;
    f.sideSpring.stiffness = 150.0f; f.sideSpring.damping = 8.0f;
    f.forwardSpring.value = sr(r, -1.0f, 1.0f); f.forwardSpring.target = sr(r, -1.0f, 1.0f);
    f.forwardSpring.velocity = sr(r, -2.0f, 2.0f);
    f.sideSpring.value = sr(r, -1.0f, 1.0f); f.sideSpring.target = sr(r, -1.0f, 1.0f);
    f.sideSpring.velocity = sr(r, -2.0f, 2.0f);
    f.ramp0 = sr(r, 0.0f, 1.0f); f.ramp1 = sr(r, 0.0f, 1.0f);
    f.springDriveLimit = 10.0f; f.springVelocityLimit = 15.0f; f.springValueLimit = 1.0f;
    f.surfaceAccumulator = sr(r, -1.0f, 1.0f);
    c.linearSpeedCap = r.uf(100.0f, 300.0f);
    auto &in = c.integration;
    in.updateWheelVisuals = r.chance(80); in.integrateWheels = r.chance(80);
    in.integrateEngine = r.chance(80); in.zeroHorizontalSpeed = r.chance(20);
    in.speedBlocked = r.chance(20); in.speedBlockedSecondary = r.chance(20);
    randomVSC(r, c.frameHistory.physicsPrevious);
    randomVSC(r, c.frameHistory.physicsCurrent);
    randomVSC(r, c.frameHistory.asyncCurrent);
    randomVSC(r, c.frameHistory.asyncPrevious);
    auto &e = c.engine;
    e.engineInputMax = r.chance(20) ? 0.8f : r.uf(0.0f, 1.0f);
    e.lowSpeedFeedbackGateScale = sr(r, -1.0f, 1.0f);
    e.lowSpeedFeedbackFrictionScale = sr(r, -1.0f, 1.0f);
    e.lowSpeedFeedbackForce = sr(r, -1.0f, 1.0f);
    e.engineInputMemory = r.chance(15) ? r.uf(900.0f, 1200.0f) : r.uf(-0.5f, 1.5f);
    e.targetTransmissionInput = sr(r, -1.0f, 1.0f);
    e.slipRpmScale = r.chance(30) ? 1.0f : r.uf(0.5f, 1.3f);
    e.shiftCooldown = r.chance(40) ? 0.0f : r.uf(-0.01f, 0.1f);
    e.useLowSpeedGateB = r.chance(30);
    e.gearIndex = r.chance(25) ? 0 : r.ui(0, 5);
    c.reverseGearSpeedThreshold = r.chance(30) ? 0.0f : r.uf(-2.0f, 2.0f);
    auto &tb = c.turbo;
    tb.rouletteTickOrigin = static_cast<u32>(r.next());
    tb.progressRatio = sr(r, 0.0f, 1.0f);
    tb.impulseScale = sr(r, 0.0f, 2.0f);
    tb.startTick = static_cast<u32>(r.ui(0, 200));
    tb.endTick = static_cast<u32>(r.ui(0, 400));
    tb.type = static_cast<CSceneVehicleCar::ETurboType>(r.ui(0, 2));
    tb.type2Phase = sr(r, 0.0f, 1.0f);
    auto &ac = c.airControl;
    ac.refreshMemory = r.chance(40); ac.memoryTick = static_cast<u32>(r.ui(0, 300));
    ac.memoryAngular = sv(r, -1.0f, 1.0f);
    auto &ct = c.contacts;
    ct.bodyImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.lastBodyContactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    ct.lastWheelContactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    ct.bodyContactPresent = r.chance(15);
    ct.lateralSlowDownContactActive = r.chance(15);
    ct.lateralSlowDownLastTick = static_cast<u32>(r.ui(0, 300));
    ct.specialContactImpulseCooldownUntil = static_cast<u32>(r.ui(0, 300));
    ct.frontWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.rearWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.peakRearWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.peakFrontWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.peakBodyImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    ct.peakWheelImpactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    ct.peakBodyImpactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 4));
    ct.frontWheelImpactBucket = sr(r, 0.0f, 1.0f);
    ct.rearWheelImpactBucket = sr(r, 0.0f, 1.0f);
    ct.bodyImpactBucket = sr(r, 0.0f, 1.0f);
    ct.wheelContactCount = static_cast<u32>(r.ui(0, 4));
    ct.bodyContactCount = static_cast<u32>(r.ui(0, 2));
    ct.bodyContactPointSum = sv(r, -2.0f, 2.0f);
    ct.bodyContactNormalSum = sv(r, -2.0f, 2.0f);
    auto &rs = c.radiusSteering;
    rs.steerAngle = sr(r, -1.0f, 1.0f);
    rs.previousSteerSign = r.chance(50) ? 1.0f : -1.0f;
    rs.phase = static_cast<CSceneVehicleCarRadiusSteeringPhase>(r.ui(0, 2));
    auto &sm2 = c.slipMemory;
    sm2.active = r.chance(50);
    sm2.lastTick = static_cast<u32>(r.ui(0, 300));
    sm2.startTick = static_cast<u32>(r.ui(0, 300));
    sm2.elapsedTicks = static_cast<u32>(r.ui(0, 300));
    sm2.steeringMemoryTick = static_cast<u32>(r.ui(0, 300));
    sm2.steeringMemorySlip = r.chance(50);
    auto &g = c.gearedDrive;
    g.engineState = static_cast<CSceneVehicleCarEngineControlState>(r.ui(0, 4));
    g.burnoutPhase = static_cast<CSceneVehicleCarBurnoutPhase>(r.ui(0, 3));
    g.wheelSpeedOverrideActive = r.chance(30);
    g.frameIso = si(r);
    g.scaledCurrentForce = sv(r, -2.0f, 2.0f);
    g.burnoutCenter = sv(r, -3.0f, 3.0f);
    g.burnoutBaseRadius = r.uf(0.5f, 4.0f);
    g.burnoutTargetRadius = r.uf(0.5f, 4.0f);
    g.burnoutStartTick = static_cast<u32>(r.ui(0, 300));
    g.burnoutExitStartTick = static_cast<u32>(r.ui(0, 300));
    g.burnoutContactNormal = r.chance(75) ? upish(r) : sv(r, -1.0f, 1.0f);
    g.burnoutDirection = r.chance(50) ? 1.0f : -1.0f;
    g.localSpeed = sv(r, -2.0f, 2.0f);
    g.activeSteerSlowDownScale = sr(r, 0.0f, 2.0f);
    g.wheelDriveSpeedInhibited = r.chance(20);
    g.inputWindowExceeded = r.chance(30);
    g.shiftDirection = static_cast<CSceneVehicleCarShiftDirection>(r.ui(0, 1));
    g.wheelLongitudinalSpan = r.uf(0.5f, 2.5f);
    c.lastComputeForcesTick = static_cast<u32>(r.ui(0, 300));
    for (auto &p : c.dynaParts) {
        p.spring.stiffness = 120.0f; p.spring.damping = 3.0f;
        p.spring.value = sr(r, -1.0f, 1.0f); p.spring.target = sr(r, -1.0f, 1.0f);
        p.spring.velocity = sr(r, -1.0f, 1.0f);
    }
    c.forceAccumulators.force = sv(r, -2.0f, 2.0f);
    c.forceAccumulators.impulse = sv(r, -2.0f, 2.0f);
}
// Tick: mostly small, some close to the burnout starts so that durations are crossed.
static uint32_t tickOf(Rng &r) { return static_cast<uint32_t>(r.ui(0, 320)); }
static GmVec3 bodyOf(Rng &r) { return sv(r, -1.0f, 1.0f); }
static CSceneVehicleCarTuning g_activeTune;
static CSceneVehicleCar *g_scratch = nullptr;
static CSceneVehicleCar *g_dummyCar = nullptr;

// Tuning from the generator of vehtune (randomTuning) is in the copied section above.
// Tuning with bounded burnout durations (the phases end within the tick range).
static void tuneFor(Rng &r, CSceneVehicleCarTuning &t) {
    randomTuning(t, r);
    t.gearedDrive.burnout.durationTicks = static_cast<u32>(r.ui(1, 120));
    t.gearedDrive.burnout.exitDurationTicks = static_cast<u32>(r.ui(1, 60));
}

// ---- test cases -------------------------------------------------------------------------------
using CaseFn = void (*)(Rng &r, Words &in, Words &out);

static void cGetMat(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    c->materialContainer = &g_matContainer;
    int k = r.ui(0, 3);
    pCarFull(in, *c); pu(in, k);
    const auto &m = *c->GetWheelMaterial(c->wheels[k]);
    pu(out, m.materialNaturalId);
    pf(out, m.blendableVals.x); pf(out, m.blendableVals.y); pf(out, m.blendableVals.z); pf(out, m.blendableVals.w);
}
static void cAllCont(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(1, 4));
    int mid = r.ui(0, 3);
    if (r.chance(40)) for (auto &w : c->wheels) { w.realTimeState.contactPresent = true; w.realTimeState.contactMaterial = static_cast<EPlugSurfaceMaterialId>(mid); }
    pCarFull(in, *c); pu(in, mid);
    pu(out, c->AllWheelsContactMaterial(static_cast<EPlugSurfaceMaterialId>(mid)));
}
static void cCapFrame(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    g_corpusIso = si(r);
    pCarFull(in, *c); pIso(in, g_corpusIso);
    c->CaptureBurnoutReferenceFrame();
    pCarFull(out, *c);
}
static void cAdvPh(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    c->gearedDrive.burnoutStartTick = tick - static_cast<uint32_t>(r.ui(0, 150));
    c->gearedDrive.burnoutExitStartTick = tick - static_cast<uint32_t>(r.ui(0, 90));
    pT(in, t); pCarFull(in, *c); pu(in, tick);
    int slip = c->AdvanceBurnoutPhases(&t, tick);
    pu(out, static_cast<uint64_t>(slip)); pCarFull(out, *c);
}
static void cCanDirt(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    if (r.chance(50)) c->controls.lowSpeedGateB = sr(r, 0.05f, 0.15f);
    pCarFull(in, *c);
    pu(out, c->CanApplyDirtSlideForces());
}
static void cDirt(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 lin = sv(r, -4.0f, 4.0f), unit = sv(r, -1.0f, 1.0f);
    pT(in, t); pCarFull(in, *c); pv(in, lin); pv(in, unit);
    auto d = c->BuildDirtSlideForces(&t, lin, unit);
    pv(out, d.front); pv(out, d.rear);
}
static void cBPhase(Rng &r, Words &in, Words &out) {
    uint32_t e = static_cast<uint32_t>(r.ui(0, 400)), dur = static_cast<uint32_t>(r.ui(1, 300));
    pu(in, e); pu(in, dur);
    pf(out, CSceneVehicleCar::BurnoutPhase(e, dur));
}
static void cBDrive(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    c->gearedDrive.burnoutStartTick = tick - static_cast<uint32_t>(r.ui(0, 150));
    c->gearedDrive.burnoutExitStartTick = tick - static_cast<uint32_t>(r.ui(0, 90));
    pT(in, t); pCarFull(in, *c); pu(in, tick);
    pf(out, c->BurnoutDriveFade(&t, tick));
}
static void cBSide(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    c->gearedDrive.burnoutStartTick = tick - static_cast<uint32_t>(r.ui(0, 150));
    pT(in, t); pCarFull(in, *c); pu(in, tick);
    pf(out, c->BurnoutSideForceFade(&t, tick));
}
static void cBExit(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    c->gearedDrive.burnoutExitStartTick = tick - static_cast<uint32_t>(r.ui(0, 90));
    pT(in, t); pCarFull(in, *c); pu(in, tick);
    pf(out, c->BurnoutExitAcceleration(&t, tick));
}
static void cUpdGear(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 lin = sv(r, -4.0f, 4.0f);
    if (r.chance(50)) lin.x = sr(r, -2.5f, 2.5f);
    if (r.chance(35)) {  // both gates low and a reverse speed: the reverse-gear branch
        c->controls.lowSpeedGateA = sr(r, -0.2f, 0.09f);
        c->controls.lowSpeedGateB = sr(r, -0.2f, 0.09f);
        lin.z = r.uf(-4.0f, -2.0f);
        c->gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_Inactive;
    }
    pT(in, t); pCarFull(in, *c); pv(in, lin);
    c->UpdateGearDirection(lin);
    pCarFull(out, *c);
}
static void cBSeed(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 body = bodyOf(r);
    pCarFull(in, *c); pv(in, body);
    pv(out, c->BuildBurnoutRadiusSeed(body));
}
static void cEntCirc(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 body = bodyOf(r), lin = sv(r, -0.5f, 3.0f);
    if (r.chance(50)) lin.z = r.uf(0.5f, 2.5f);
    float yaw = r.chance(8) ? 0.0f : r.uf(-1.2f, 1.2f);
    pT(in, t); pCarFull(in, *c); pv(in, body); pv(in, lin); pf(in, yaw);
    g_bodyCenter = body;
    c->EnterCircularBurnout(&t, lin, yaw);
    pCarFull(out, *c);
}
static void cTFwd(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 body = bodyOf(r), lin = sv(r, -0.5f, 3.0f);
    lin.z = r.chance(70) ? r.uf(0.0f, 2.0f) : lin.z;
    float yaw = r.chance(8) ? 0.0f : r.uf(-1.2f, 1.2f);
    float frameY = r.chance(50) ? r.uf(0.7f, 1.0f) : r.uf(0.0f, 1.0f);
    uint32_t tick = tickOf(r);
    int hg = r.chance(85) ? 1 : 0;
    pT(in, t); pCarFull(in, *c); pv(in, body); pv(in, lin); pf(in, yaw); pf(in, frameY); pu(in, tick); pu(in, hg);
    g_bodyCenter = body;
    c->TryEnterForwardBurnout(&t, lin, yaw, frameY, tick, hg);
    pCarFull(out, *c);
}
static void cTRev(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    GmVec3 lin = sv(r, -3.0f, 1.0f);
    float drive = sr(r, -3.0f, 3.0f), frameY = r.chance(60) ? r.uf(0.7f, 1.0f) : r.uf(0.0f, 1.0f);
    uint32_t tick = tickOf(r);
    pT(in, t); pCarFull(in, *c); pv(in, lin); pf(in, drive); pf(in, frameY); pu(in, tick);
    c->TryEnterReverseBurnout(&t, lin, drive, frameY, tick);
    pCarFull(out, *c);
}
static void cCirc(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    if (r.chance(70)) c->gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_CircularDrift;
    GmVec3 body = bodyOf(r);
    GmVec3 cf = sv(r, -2.0f, 2.0f), lin = sv(r, -0.5f, 3.0f), ang = sv(r, -2.0f, 2.0f);
    if (r.chance(60)) lin.z = r.uf(0.3f, 2.5f);
    if (r.chance(50)) ang.y = r.uf(-3.0f, 3.0f);
    float yaw = r.chance(6) ? 0.0f : r.uf(-1.0f, 1.0f);
    if (r.chance(60)) c->gearedDrive.burnoutDirection = yaw < 0.0f ? -1.0f : 1.0f;
    int hg = r.chance(90) ? 1 : 0, wa = r.chance(8) ? 1 : 0;
    if (r.chance(60)) c->gearedDrive.burnoutCenter = c->gearedDrive.frameIso.translation;
    pT(in, t); pCarFull(in, *c); pv(in, body); pv(in, cf); pv(in, lin); pv(in, ang); pf(in, yaw);
    pu(in, hg); pu(in, wa);
    g_bodyCenter = body;
    c->ApplyCircularBurnoutForces(&t, cf, lin, ang, yaw, hg, wa);
    pCarFull(out, *c);
}
static void cSideF(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    int k = r.ui(0, 3);
    CSceneVehicleMaterial::SBlendableVals mv{sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f)};
    GmVec3 lin = sv(r, -2.0f, 2.0f), ang = sv(r, -2.0f, 2.0f);
    float ramp = r.uf(0.0f, 1.0f), dt = r.uf(0.001f, 0.03f);
    pT(in, t); pCarFull(in, *c); pu(in, k);
    pf(in, mv.x); pf(in, mv.y); pf(in, mv.z); pf(in, mv.w);
    pv(in, lin); pv(in, ang); pf(in, ramp); pf(in, dt);
    auto res = c->ComputeGearedWheelSideForce(&t, c->wheels[k], mv, lin, ang, ramp, dt);
    pf(out, res.force); pf(out, res.sideLimit); pf(out, res.sideRequested); pb(out, res.slipped);
    pCarFull(out, *c);
}
static void cRamp(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    GmVec3 lin = sv(r, -3.0f, 3.0f);
    if (r.chance(40)) lin = {0.0f, 0.0f, r.uf(-0.5f, 0.5f)};
    pT(in, t); pv(in, lin);
    pf(out, t.GearedSteerAssistRamp(lin));
}
static void cSlipMem(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    int slip = r.chance(60) ? 1 : 0;
    pCarFull(in, *c); pu(in, tick); pu(in, slip);
    c->UpdateSlipMemory(tick, slip);
    pCarFull(out, *c);
}
static void cSlipBlend(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint32_t tick = tickOf(r);
    if (r.chance(60)) c->slipMemory.lastTick = tick;
    float limit = r.chance(15) ? 0.0f : r.uf(0.0f, 2.0f), req = r.uf(-0.5f, 4.0f);
    pT(in, t); pCarFull(in, *c); pu(in, tick); pf(in, limit); pf(in, req);
    pf(out, c->ComputeSlipAccelerationBlend(&t, tick, limit, req));
}
static void cSlipScale(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pT(in, t); pCarFull(in, *c);
    pf(out, c->ComputeSlippingWheelDriveScale(&t));
}
static void cMarkAll(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    c->MarkAllWheelsSlipping();
    pCarFull(out, *c);
}
static void cOppose(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    CSceneVehicleMaterial::SBlendableVals mv{sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f)};
    GmVec3 lin = r.chance(50) ? sv(r, -0.5f, 3.0f) : sv(r, -3.0f, 0.5f);
    float drive = sr(r, -3.0f, 3.0f), frameY = r.chance(60) ? r.uf(0.7f, 1.0f) : r.uf(0.0f, 1.0f);
    uint32_t tick = tickOf(r);
    int slipFlag = r.chance(40) ? 1 : 0;
    pT(in, t); pCarFull(in, *c); pf(in, mv.x); pf(in, mv.y); pf(in, mv.z); pf(in, mv.w);
    pv(in, lin); pf(in, drive); pf(in, frameY); pu(in, tick); pu(in, slipFlag);
    auto res = c->ComputeOpposingLongitudinalForce(&t, mv, lin, drive, frameY, tick, slipFlag);
    pf(out, res.force); pb(out, res.slipped); pCarFull(out, *c);
}
static void cGDrive(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    CSceneVehicleMaterial::SBlendableVals mv{sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f), sr(r, 0.0f, 1.5f)};
    GmVec3 lin = sv(r, -3.0f, 3.0f);
    uint32_t tick = tickOf(r);
    int wa = r.chance(20) ? 1 : 0;
    float mix = r.chance(20) ? 0.0f : r.uf(0.0f, 1.0f);
    if (r.chance(30)) c->gearedDrive.burnoutPhase = CSceneVehicleCarBurnoutPhase_ExitFade;
    c->gearedDrive.burnoutExitStartTick = tick - static_cast<uint32_t>(r.ui(0, 60));
    pT(in, t); pCarFull(in, *c); pf(in, mv.x); pf(in, mv.y); pf(in, mv.z); pf(in, mv.w);
    pv(in, lin); pu(in, tick); pu(in, wa); pf(in, mix);
    pf(out, c->ComputeGearedDriveForce(&t, mv, lin, tick, wa, mix));
}
static void cCarCtor(Rng &r, Words &in, Words &out) {
    (void)r; (void)in;
    g_hasSolid = true; g_hasDyna = false;
    CSceneVehicleCar *c = new CSceneVehicleCar();
    pCarFull(out, *c);
}
static void cVReq(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    int hasTuning = r.chance(80) ? 1 : 0, hasSolid = r.chance(85) ? 1 : 0, hasDyna = r.chance(50) ? 1 : 0;
    pCarFull(in, *c); pu(in, hasTuning); pu(in, hasSolid); pu(in, hasDyna); pT(in, t);
    g_hasSolid = hasSolid != 0; g_hasDyna = hasDyna != 0;
    g_activeTune = t;
    g_tunings.SetActiveTuning(g_activeTune);
    c->tuningContainer = hasTuning ? &g_tunings : nullptr;
    solidRef().Physical().Parameters().vehicleContactFeedbackScale = -7.0f;
    solidRef().Physical().Parameters().linearFluidFriction = -8.0f;
    c->VehicleReset();
    float s = solidRef().Physical().Parameters().vehicleContactFeedbackScale;
    float f = solidRef().Physical().Parameters().linearFluidFriction;
    bool written = s != -7.0f || f != -8.0f;
    pCarFull(out, *c);
    pu(out, written ? 1u : 0u);
    if (written) { pf(out, s); pf(out, f); } else { pf(out, 0.0f); pf(out, 0.0f); }
}
static void cOnEnter(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    int hasTuning = r.chance(85) ? 1 : 0, hasDyna = r.chance(70) ? 1 : 0;
    pCarFull(in, *c); pu(in, hasTuning); pu(in, hasDyna); pT(in, t);
    g_hasSolid = true; g_hasDyna = hasDyna != 0;
    g_activeTune = t;
    g_tunings.SetActiveTuning(g_activeTune);
    c->tuningContainer = hasTuning ? &g_tunings : nullptr;
    std::memset(g_dummyDyna, 0, sizeof g_dummyDyna);
    c->OnEnterScene();
    pCarFull(out, *c);
    const auto &lim = reinterpret_cast<CHmsDyna *>(g_dummyDyna)->AngularSpeedLimit();
    pu(out, lim.has_value() ? 1u : 0u);
    pf(out, lim.has_value() ? *lim : 0.0f);
}
static void cVBlock(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    int mode = r.ui(0, 2), v = r.ui(0, 1);
    pCarFull(in, *c); pu(in, mode); pu(in, v);
    if (mode == 0) c->VehicleBlockSpeedSet(v);
    else if (mode == 1) c->VehicleBlockSpeed2Set(v);
    else c->VehicleFreeWheelingSet(v);
    pCarFull(out, *c);
}
static void cVUpd(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    float blend = r.chance(20) ? (r.chance(50) ? 0.0f : 1.0f) : r.uf(-0.3f, 1.3f);
    pCarFull(in, *c); pf(in, blend);
    g_blend = blend;
    c->VehicleUpdateAsync();
    pCarFull(out, *c);
}
static void cCompAsync(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    float blend = r.chance(20) ? (r.chance(50) ? 0.0f : 1.0f) : r.uf(-0.3f, 1.3f);
    pCarFull(in, *c); pf(in, blend);
    g_blend = blend;
    c->ComputeAsyncState();
    pCarFull(out, *c);
}
static void cCond(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    auto s = c->ConditionState();
    pv(out, s.localSpeed); pb(out, s.freeWheeling); pb(out, s.lateralContact); pb(out, s.sliding);
    pu(out, static_cast<uint64_t>(static_cast<uint32_t>(s.gear)));
    pf(out, s.rpm); pf(out, s.turningRate); pu(out, s.turboType); pf(out, s.turboBoostFactor);
    for (int i = 0; i < 4; ++i) pb(out, s.wheelGroundContact[i]);
    for (int i = 0; i < 4; ++i) pb(out, s.wheelSliding[i]);
    for (int i = 0; i < 4; ++i) pu(out, s.wheelSurface[i]);
}
static void cBegin(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    c->BeginRaceSimulation();
    pCarFull(out, *c);
}
static void cCInput(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    auto ci = c->ControlInput();
    pf(out, ci.lowSpeedGateA); pf(out, ci.lowSpeedGateB); pf(out, ci.steering);
}
static void cApplyCi(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    CSceneVehicleCar::SControlInput ci;
    ci.lowSpeedGateA = sr(r, -0.3f, 1.3f); ci.lowSpeedGateB = sr(r, -0.3f, 1.3f); ci.steering = sr(r, -1.0f, 1.0f);
    pCarFull(in, *c); pf(in, ci.lowSpeedGateA); pf(in, ci.lowSpeedGateB); pf(in, ci.steering);
    c->ApplyControlInput(ci);
    pCarFull(out, *c);
}
static void cCfgLim(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    float mx = r.uf(50.0f, 300.0f), rv2 = r.uf(-3.0f, 3.0f);
    pCarFull(in, *c); pf(in, mx); pf(in, rv2);
    c->ConfigureSimulationLimits(mx, rv2);
    pCarFull(out, *c);
}
static void cSpawn(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    GmIso4 iso = si(r);
    pCarFull(in, *c); pIso(in, iso);
    c->EstablishRaceSpawnFrame(iso);
    pCarFull(out, *c);
}
static void cActive(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    int hasTuning = r.chance(70) ? 1 : 0;
    pCarFull(in, *c); pu(in, hasTuning); pT(in, t);
    g_activeTune = t;
    g_tunings.SetActiveTuning(g_activeTune);
    c->tuningContainer = hasTuning ? &g_tunings : nullptr;
    pu(out, c->ActiveTuningOrNull() != nullptr ? 1u : 0u);
}
static void cVcReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SVehicleCarState s;
    randomVSC(r, s);
    pVSC(in, s);
    s.Reset();
    pVSC(out, s);
}
static void cVcSet(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SVehicleCarState a, b;
    randomVSC(r, a); randomVSC(r, b);
    pVSC(in, a); pVSC(in, b);
    a.Set(b);
    pVSC(out, a);
}
static void cVcBlend(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SVehicleCarState a, b, d;
    randomVSC(r, a); randomVSC(r, b); randomVSC(r, d);
    float blend = r.uf(-0.2f, 1.2f);
    pVSC(in, a); pVSC(in, b); pVSC(in, d); pf(in, blend);
    a.SetBlend(b, d, blend);
    pVSC(out, a);
}
static void cAsyncGet(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    pCarFull(in, *c);
    pVS(out, c->VehicleStateAsyncGet());
    pVS(out, c->VehicleStatePrevAsyncGet());
}
static void cWsReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SSimulationWheel::SState s;
    randomWS(r, s);
    pWS(in, s);
    s.Reset();
    pWS(out, s);
}
static void cWsSet(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SSimulationWheel::SState a, b, res;
    randomWS(r, a); randomWS(r, b);
    float blend = r.uf(-0.2f, 1.2f);
    pWS(in, a); pWS(in, b); pf(in, blend);
    res.SetBlend(a, b, blend);
    pWS(out, res);
}
static void cOrder(Rng &r, Words &in, Words &out) {
    float a = sr(r, -20.0f, 20.0f), b = sr(r, -20.0f, 20.0f);
    float p = r.chance(50) ? 1608.4954f : r.uf(0.5f, 10.0f);
    pf(in, a); pf(in, b); pf(in, p);
    OrderWindowedValues(a, b, p);
    pf(out, a); pf(out, b);
}
static void cPts(Rng &r, Words &in, Words &out) {
    GmVec3 a = sv(r, -2.0f, 2.0f), b = sv(r, -2.0f, 2.0f), o{};
    pv(in, a); pv(in, b);
    g_scratch->BuildPointImpulseTorqueSeed(o, a, b);
    pv(out, o);
}
static void cWcom(Rng &r, Words &in, Words &out) {
    GmVec3 a = sv(r, -2.0f, 2.0f), b = sv(r, -2.0f, 2.0f), o{};
    pv(in, a); pv(in, b);
    g_scratch->BuildWorldComToImpulsePoint(o, a, b);
    pv(out, o);
}
static void cScaleAdd(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t; tuneFor(r, t);
    CHmsDyna::CHmsStateDyna st;
    st.angularSpeed = sv(r, -3.0f, 3.0f);
    GmVec3 d = sv(r, -2.0f, 2.0f);
    pv(in, st.angularSpeed); pv(in, d); pT(in, t);
    g_scratch->ScaleAndAddPointImpulseAngularDelta(st, d, t);
    pv(out, st.angularSpeed); pv(out, d);
}
static void cRtReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SSimulationWheel::SRealTimeState t;
    CSceneVehicleCar::SSimulationWheel w;
    randomWheel(r, w);
    t = w.realTimeState;
    pRTS(in, t);
    t.ResetSimulationState();
    pRTS(out, t);
}
static void cWReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SSimulationWheel w;
    randomWheel(r, w);
    pWheel(in, w);
    w.ResetSimulationState();
    pWheel(out, w);
}
static void cClrStamp(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SSimulationWheel w;
    randomWheel(r, w);
    pWheel(in, w);
    w.ClearContactCarryStamp();
    pWheel(out, w);
}
static void cEngReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 1);
    pEngine(in, c->engine);
    c->engine.Reset();
    pEngine(out, c->engine);
}
static void cDynReset(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar::SDynaPart p;
    p.spring.value = sr(r, -1.0f, 1.0f); p.spring.target = sr(r, -1.0f, 1.0f);
    p.spring.velocity = sr(r, -1.0f, 1.0f);
    pSpr(in, p.spring);
    p.Reset();
    pSpr(out, p.spring);
}
static void cClone(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    auto k = c->CaptureRuntimeClone();
    pCloneFull(out, k);
}
static void cCanRestore(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    CSceneVehicleCar *o = new CSceneVehicleCar();
    randomCarFull(r, *o, r.chance(60) ? c->wheels.size() : r.ui(0, 4));
    auto k = o->CaptureRuntimeClone();
    pCarFull(in, *c); pCloneFull(in, k);
    pu(out, c->CanRestoreRuntimeClone(k));
}
static void cRestore(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    CSceneVehicleCar *o = new CSceneVehicleCar();
    randomCarFull(r, *o, 4);
    auto k = o->CaptureRuntimeClone();
    pCarFull(in, *c); pCloneFull(in, k);
    c->RestoreRuntimeClone(k);
    pCarFull(out, *c);
}
static void cTurboOrig(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, 4);
    uint64_t tick = r.next();
    pCarFull(in, *c); pu(in, tick);
    c->SetTurboRouletteTickOrigin(static_cast<unsigned long>(tick));
    pCarFull(out, *c);
}
static void cHmsForces(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    float dt = r.uf(0.001f, 0.05f);
    pCarFull(in, *c); pf(in, dt);
    c->HmsComputeForces(dt);
    pCarFull(out, *c);
}
static void cHmsAfter(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    c->HmsAfterContacts();
    pCarFull(out, *c);
}
static void cSetWheels(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    int n = r.ui(0, 6);
    pCarFull(in, *c); pu(in, n);
    c->SetWheelCount(n);
    pCarFull(out, *c);
}
static void cBindObs(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    int id = r.ui(0, 3);
    pCarFull(in, *c); pu(in, id);
    c->BindWheelSurfaceObserver(*g_observers[id]);
    pu(out, c->WheelSurfaceObserverPreservesDynamics() ? 1u : 0u);
    pCarFull(out, *c);
}
static void cClrObs(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *c = new CSceneVehicleCar();
    randomCarFull(r, *c, r.ui(0, 4));
    pCarFull(in, *c);
    c->ClearWheelSurfaceObserver();
    pu(out, c->WheelSurfaceObserverPreservesDynamics() ? 1u : 0u);
    pCarFull(out, *c);
}

struct Entry { const char *name; int divisor; CaseFn fn; };
static const Entry kTests[] = {
    {"GETMAT", 1, cGetMat}, {"ALLCONT", 1, cAllCont}, {"CAPFRAME", 1, cCapFrame},
    {"ADVPH", 1, cAdvPh}, {"CANDIRT", 1, cCanDirt}, {"DIRTF", 1, cDirt},
    {"BPHASE", 1, cBPhase}, {"BDRIVE", 1, cBDrive}, {"BSIDE", 1, cBSide}, {"BEXIT", 1, cBExit},
    {"UPDGEAR", 1, cUpdGear}, {"BSEED", 1, cBSeed}, {"ENTCIRC", 1, cEntCirc}, {"TFWD", 1, cTFwd},
    {"TREV", 1, cTRev}, {"CIRCF", 1, cCirc}, {"SIDEF", 1, cSideF}, {"RAMP", 1, cRamp},
    {"SLIPMEM", 1, cSlipMem}, {"SLIPBLEND", 1, cSlipBlend}, {"SLIPSCALE", 1, cSlipScale},
    {"MARKALL", 1, cMarkAll}, {"OPPOSE", 1, cOppose}, {"GDRIVE", 1, cGDrive},
    {"CARCTOR", 1000, cCarCtor}, {"VREQ", 1, cVReq}, {"ONENTER", 1, cOnEnter},
    {"VBLOCK", 1, cVBlock}, {"VUPD", 1, cVUpd}, {"COMPASYNC", 1, cCompAsync}, {"COND", 1, cCond},
    {"BEGIN", 1, cBegin}, {"CINPUT", 1, cCInput}, {"APPLYCI", 1, cApplyCi}, {"CFGLIM", 1, cCfgLim},
    {"SPAWN", 1, cSpawn}, {"ACTIVE", 1, cActive}, {"VCRESET", 1, cVcReset}, {"VCSET", 1, cVcSet},
    {"VCBLEND", 1, cVcBlend}, {"ASYNCGET", 1, cAsyncGet}, {"WSRESET", 1, cWsReset},
    {"WSSET", 1, cWsSet}, {"ORDER", 1, cOrder}, {"PTS", 1, cPts}, {"WCOM", 1, cWcom},
    {"SCALEADD", 1, cScaleAdd}, {"RTRESET", 1, cRtReset}, {"WRESET", 1, cWReset},
    {"CLRSTAMP", 1, cClrStamp}, {"ENGRESET", 1, cEngReset}, {"DYNRESET", 1, cDynReset},
    {"CLONE", 1, cClone}, {"CANRESTORE", 1, cCanRestore}, {"RESTORE", 1, cRestore},
    {"TURBOORIG", 1, cTurboOrig}, {"HMSFRC", 1, cHmsForces}, {"HMSAFT", 1, cHmsAfter},
    {"SETWHL", 1, cSetWheels}, {"BINDOBS", 1, cBindObs}, {"CLROBS", 1, cClrObs},
};

static void emit(const char *name, const Words &in, const Words &out) {
    std::printf("%s", name);
    for (uint64_t x : in) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf(" ;");
    for (uint64_t x : out) std::printf(" %llx", static_cast<unsigned long long>(x));
    std::printf("\n");
}

static uint64_t nameSeed(const char *name) {
    uint64_t h = 1469598103934665603ull;
    for (const char *p = name; *p; ++p) h = (h ^ static_cast<unsigned char>(*p)) * 1099511628211ull;
    return h;
}

int main(int argc, char **argv) {
    long n = argc > 1 ? std::atol(argv[1]) : 2000;
    for (int i = 0; i < 8; ++i) {
        static const float X[8] = {0.25f, 0.5f, 0.75f, 1.0f, 1.25f, 1.5f, 1.75f, 2.0f};
        static const float Y[8] = {0.5f, 0.625f, 0.75f, 0.875f, 1.0f, 1.125f, 1.25f, 1.375f};
        static const float Z[8] = {1.5f, 1.375f, 1.25f, 1.125f, 1.0f, 0.875f, 0.75f, 0.625f};
        static const float W[8] = {0.75f, 0.8125f, 0.875f, 0.9375f, 1.0f, 1.0625f, 1.125f, 1.1875f};
        g_mats[i].blendableVals = {X[i], Y[i], Z[i], W[i]};
        g_mats[i].materialNaturalId = static_cast<u32>(i);
    }
    static FakeObserver obs[4];
    for (int i = 0; i < 4; ++i) { obs[i].id = i; g_observers[i] = &obs[i]; }
    g_scratch = new CSceneVehicleCar();
    for (const Entry &e : kTests) {
        long count = n / e.divisor;
        if (count < 1) count = 1;
        for (long i = 0; i < count; ++i) {
            Rng r(nameSeed(e.name) ^ (static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ull));
            g_pool.clear();
            std::memset(g_dummyDyna, 0, sizeof g_dummyDyna);
            Words in, out;
            e.fn(r, in, out);
            emit(e.name, in, out);
        }
    }
    return 0;
}
