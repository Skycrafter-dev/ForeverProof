// Differential vectors for the contact feedback / turbo / water / force pipeline module:
// ForeverValidator's scene_vehicle_car_feedback.cpp. The module source is #included below, so the
// real code is what runs. Callees owned by other modules (wheels, scene_vehicle, the legacy force
// models, the dynamics item, the collision water zone) are the stand-ins at the end of the
// stand-in section; the Lean port takes the same stand-ins as the FeedbackCallees record
// (Core/Engine/Vehicle/Feedback.lean, Tests/VFeedbackVectors.lean).
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers)
// Floats are raw bits. Curves: interp (0 linear, 1 constant), count, (x, value)*.
// Usage: vfeedback_vectors [N]   (N cases for cheap functions, N/10 for the pipeline)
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

// Module sources under test (the feedback module) and the support sources it needs.
#include "engine/core/func_keys_real.cpp"
#include "engine/scene/scene_vehicle_math.cpp"
#include "engine/scene/scene_vehicle_material.cpp"
#include "engine/scene/scene_vehicle_struct.cpp"
#include "engine/scene/scene_vehicle_car_tuning.cpp"
#include "engine/scene/scene_vehicle_car_feedback.cpp"

// ---- stand-ins: wheel and item state ---------------------------------------------------------
// Wheel array accessors (scene_vehicle_car_wheels.cpp in the real build).
CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) {
    return wheels[wheelIndex];
}
const CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) const {
    return wheels[wheelIndex];
}
unsigned long CSceneVehicleCar::WheelGetCount(void) const { return wheels.size(); }

// The physics item (CHmsItem) is a generator global; its corpus and solid are static objects.
struct StandInItem {
    GmVec3 linearSpeed{}, angularSpeed{}, force{}, torque{};
    GmIso4 localIso{}, iso{};
    float solidFeedbackScale = 0.0f, solidLinearFluidFriction = 0.0f;
};
static StandInItem g_item;
static float g_waterSurface = 0.0f;
static bool g_waterAccept = false;
static bool g_hasWaterZone = false;
static CHmsCorpus g_corpus;
static unsigned char g_zoneBuf[sizeof(CHmsZone)] alignas(16) = {};
static unsigned char g_solidBuf[sizeof(CPlugSolid)] alignas(16) = {};
static unsigned char g_waterBuf[sizeof(CSceneVehicleWaterZone)] alignas(16) = {};
static u32 g_tickTime = 0;

CHmsItem *CSceneMobil::HmsItem(void) const { return reinterpret_cast<CHmsItem *>(&g_item); }
void CHmsItem::GetLinearSpeed(GmVec3 &out) const { out = g_item.linearSpeed; }
void CHmsItem::SetLinearSpeed(const GmVec3 &speed) { g_item.linearSpeed = speed; }
void CHmsItem::GetAngularSpeed(GmVec3 &out) const { out = g_item.angularSpeed; }
void CHmsItem::GetForce(GmVec3 &out) { out = g_item.force; }
void CHmsItem::SetForce(const GmVec3 &force) { g_item.force = force; }
void CHmsItem::SetTorque(const GmVec3 &torque) { g_item.torque = torque; }
void CHmsItem::AddForce(const GmVec3 &force) {
    g_item.force.x = g_item.force.x + force.x;
    g_item.force.y = g_item.force.y + force.y;
    g_item.force.z = g_item.force.z + force.z;
}
void CHmsItem::AddTorque(const GmVec3 &torque) {
    g_item.torque.x = g_item.torque.x + torque.x;
    g_item.torque.y = g_item.torque.y + torque.y;
    g_item.torque.z = g_item.torque.z + torque.z;
}
CHmsCorpus *CHmsItem::CorpusAt(u32) const {
    g_corpus.localIso = g_item.localIso;
    return &g_corpus;
}
const CHmsZone *CHmsItem::GetZone(unsigned long) {
    return reinterpret_cast<const CHmsZone *>(g_zoneBuf);
}
const CSceneVehicleWaterZone *CHmsZone::WaterZone(void) const {
    if (!g_hasWaterZone) return nullptr;
    CSceneVehicleWaterZone *zone = reinterpret_cast<CSceneVehicleWaterZone *>(g_waterBuf);
    zone->surfaceHeight = g_waterSurface;
    return zone;
}
CPlugSolid *CHmsItem::Solid(void) const { return reinterpret_cast<CPlugSolid *>(g_solidBuf); }
void CHmsItem::RefreshCorpusesFromSolid(void) {}
CHmsCorpus::CHmsCorpus(void) {}
CHmsCorpus::~CHmsCorpus(void) {}
const GmIso4 *CHmsCorpus::GetLocation(void) const { return &g_item.iso; }
bool CSceneVehicleWaterZone::AcceptsRegion(const GmVec2 &sample, float lowerY, float upperY) const {
    (void)sample; (void)lowerY; (void)upperY;
    return g_waterAccept;
}

// Scene vehicle members (scene_vehicle.cpp in the real build).
static u32 g_remapSlot = 0;
CSceneVehicleMaterialRemapIndex &CSceneVehicle::MaterialRemapAt(u32 materialId) {
    g_remapSlot = (materialId * 3u + 1u) % 8u;
    return g_remapSlot;
}
u32 CSceneVehicle::VehicleEventValue(EVehicleEvent event) const {
    return event == EVehicleEvent_None ? 5u : 7u;
}
void CSceneVehicle::WaterSplash(const GmVec3 &localSpeed) {
    water.splashPending = true;
    water.splashLocalSpeed = localSpeed;
}

// Wheels module (scene_vehicle_car_wheels.cpp).
int CSceneVehicleCar::IsGroundContact() {
    for (u32 i = 0; i < WheelGetCount(); i++) {
        if (WheelAt(i).realTimeState.contactPresent) return 1;
    }
    return 0;
}
int CSceneVehicleCar::IsAllWheelGroundContactId(uint8_t) {
    // Stand-in: every wheel is in contact (the material id is not used here).
    if (WheelGetCount() == 0) return 0;
    for (u32 i = 0; i < WheelGetCount(); i++) {
        if (!WheelAt(i).realTimeState.contactPresent) return 0;
    }
    return 1;
}
int CSceneVehicleCar::IsGroundContactId(uint8_t materialId, GmVec3 &outPeerAxis,
                                        unsigned long &outPeerCorpusId) {
    for (u32 i = 0; i < WheelGetCount(); i++) {
        CSceneVehicleCar::SSimulationWheel &wheel = WheelAt(i);
        if (wheel.realTimeState.contactPresent &&
            wheel.realTimeState.contactMaterial == static_cast<EPlugSurfaceMaterialId>(materialId)) {
            outPeerAxis = wheel.realTimeState.peerZAxisInCarLocal;
            outPeerCorpusId = wheel.realTimeState.peerCorpusId.Value();
            return 1;
        }
    }
    return 0;
}
void CSceneVehicleCar::AddVehicleCentralForce(const GmVec3 &force) {
    g_item.force.x = g_item.force.x + force.x;
    g_item.force.y = g_item.force.y + force.y;
    g_item.force.z = g_item.force.z + force.z;
    forceAccumulators.force.x = forceAccumulators.force.x + force.x;
    forceAccumulators.force.y = force.y + forceAccumulators.force.y;
    forceAccumulators.force.z = force.z + forceAccumulators.force.z;
}
void CSceneVehicleCar::AddVehicleTorque(const GmVec3 &torque) {
    g_item.torque.x = g_item.torque.x + torque.x;
    g_item.torque.y = g_item.torque.y + torque.y;
    g_item.torque.z = g_item.torque.z + torque.z;
}
void CSceneVehicleCar::SetVehicleLinearSpeed(const GmVec3 &speed) { g_item.linearSpeed = speed; }
void CSceneVehicleCar::SetVehicleAngularSpeed(const GmVec3 &speed) { g_item.angularSpeed = speed; }
void CSceneVehicleCar::AddVehicleImpulse(const GmVec3 &impulse) {
    g_item.linearSpeed.x = g_item.linearSpeed.x + impulse.x;
    g_item.linearSpeed.y = g_item.linearSpeed.y + impulse.y;
    g_item.linearSpeed.z = g_item.linearSpeed.z + impulse.z;
    forceAccumulators.impulse.x = forceAccumulators.impulse.x + impulse.x;
    forceAccumulators.impulse.y = impulse.y + forceAccumulators.impulse.y;
    forceAccumulators.impulse.z = impulse.z + forceAccumulators.impulse.z;
}
void CSceneVehicleCar::SSimulationWheel::ClearContactCarryStamp() {}
void CSceneVehicleCar::CreateFakeContacts() {}
void CSceneVehicleCar::IntegrateVehicle(float dt) {
    g_item.force.y = g_item.force.y + dt;
}
void CSceneVehicleCar::OtherVehicleForces(void) {
    g_item.torque.z = g_item.torque.z + 0.25f;
}
float CSceneVehicleCar::GetRouletteValue01(unsigned long tickDelta, unsigned long period) {
    u32 remainder = static_cast<u32>(tickDelta % period);
    return Binary32::FromUnsignedInteger(remainder) / Binary32::FromUnsignedInteger(static_cast<u32>(period));
}
float CSceneVehicleCar::GetRouletteBoostFactorFromValue01(float value) { return value + 1.0f; }

// Legacy force models (scene_vehicle_car_legacy_models.cpp): stand-in bodies that touch the
// request outputs, the item force and the tuning-independent state.
void CSceneVehicleCar::ComputeForcesModel3(float dt, const GmVec3 &currentForce, float slopeAdherenceA,
        float slopeAdherenceB, const GmVec3 &linearSpeed, const GmVec3 &angularSpeed,
        float visualSteerYaw, int hasGroundMaterial, CSceneVehicleMaterial::SBlendableVals *materialVals,
        int &outSlipFlag, float &surfaceFeedback) {
    (void)currentForce; (void)slopeAdherenceA; (void)slopeAdherenceB; (void)linearSpeed; (void)angularSpeed;
    materialVals->x = materialVals->x + 0.25f;
    outSlipFlag = hasGroundMaterial != 0 ? 2 : 1;
    surfaceFeedback = dt * 2.0f + surfaceFeedback;
    AddVehicleCentralForce(GmVec3{dt, visualSteerYaw, 3.0f});
}
void CSceneVehicleCar::ComputeForcesModel4(float dt, const GmVec3 &currentForce, float slopeAdherenceA,
        float slopeAdherenceB, const GmVec3 &linearSpeed, const GmVec3 &angularSpeed,
        float visualSteerYaw, int hasGroundMaterial, CSceneVehicleMaterial::SBlendableVals *materialVals,
        int &outSlipFlag, float &surfaceFeedback) {
    ComputeForcesModel3(dt, currentForce, slopeAdherenceA, slopeAdherenceB, linearSpeed, angularSpeed,
                        visualSteerYaw, hasGroundMaterial, materialVals, outSlipFlag, surfaceFeedback);
    AddVehicleCentralForce(GmVec3{0.0f, 0.0f, 4.0f});
}
void CSceneVehicleCar::ComputeForcesModel5(float dt, const GmVec3 &currentForce, float slopeAdherenceA,
        float slopeAdherenceB, const GmVec3 &linearSpeed, const GmVec3 &angularSpeed,
        float visualSteerYaw, int hasGroundMaterial, CSceneVehicleMaterial::SBlendableVals *materialVals,
        int &outSlipFlag, float &surfaceFeedback) {
    ComputeForcesModel3(dt, currentForce, slopeAdherenceA, slopeAdherenceB, linearSpeed, angularSpeed,
                        visualSteerYaw, hasGroundMaterial, materialVals, outSlipFlag, surfaceFeedback);
    AddVehicleCentralForce(GmVec3{0.0f, 5.0f, 0.0f});
}
void CSceneVehicleCar::ComputeForcesModel6(float dt, const GmVec3 &currentForce, float slopeAdherenceA,
        float slopeAdherenceB, const GmVec3 &linearSpeed, const GmVec3 &angularSpeed,
        float visualSteerYaw, int hasGroundMaterial, CSceneVehicleMaterial::SBlendableVals *materialVals,
        int &outSlipFlag, float &surfaceFeedback) {
    ComputeForcesModel3(dt, currentForce, slopeAdherenceA, slopeAdherenceB, linearSpeed, angularSpeed,
                        visualSteerYaw, hasGroundMaterial, materialVals, outSlipFlag, surfaceFeedback);
    AddVehicleCentralForce(GmVec3{6.0f, 0.0f, 0.0f});
}

// Constructors and destructors of the vehicle class chain (bodies are the defaults).
CSceneVehicleCar::CSceneVehicleCar(void) {}
CSceneVehicleCar::SSimulationWheel::SSimulationWheel(void) {}
CSceneVehicleCar::SSimulationWheel::~SSimulationWheel(void) {}
CSceneVehicle::CSceneVehicle(void) {}
CSceneVehicle::SSurfaceHandler::SSurfaceHandler(void) {}
CSceneVehicleCar::SEngine::SEngine(void) {}
CSceneVehicleCar::SDynaPart::SDynaPart(void) {}
CSceneVehicleCar::SDynaPart::~SDynaPart(void) {}
CSceneMobil::CSceneMobil(void) {}
CSceneObject::CSceneObject(void) {}
CSceneVehicleCar::~CSceneVehicleCar(void) {}
CSceneVehicle::~CSceneVehicle(void) {}
CSceneMobil::~CSceneMobil(void) {}
CSceneObject::~CSceneObject(void) {}
SSurfaceId::SSurfaceId(void) { Reset(); }
void SSurfaceId::Reset(void) { id_.SetInvalid(); }
const CMwId &SSurfaceId::Id(void) const { return id_; }
class CSceneMobilCallbackBinding {
 public:
  ~CSceneMobilCallbackBinding() {}
};


// Core stand-ins: the command buffer timer (GetTickTime reads the generator tick) and the
// vehicle state copy used by AfterContacts.
unsigned long CSceneVehicleCar::s_TurboRoulettePeriodMs = 1000ul;
static unsigned char g_cmdBuf[sizeof(CMwCmdBufferCore)] alignas(16) = {};
static unsigned char g_timerBuf[sizeof(CMwTimerAdapter)] alignas(16) = {};
CMwCmdBufferCore *CMwCmdBufferCore::Current(void) { return reinterpret_cast<CMwCmdBufferCore *>(g_cmdBuf); }
CMwTimerAdapter &CMwCmdBufferCore::Timer(void) { return *reinterpret_cast<CMwTimerAdapter *>(g_timerBuf); }
const unsigned long &CMwTimerAdapter::GetTickTime(void) const {
    static unsigned long tick = 0;
    tick = g_tickTime;
    return tick;
}
void CSceneVehicleCar::SVehicleCarState::Set(const SVehicleCarState &rhs) { *this = rhs; }
void CHmsItem::SetAngularSpeed(const GmVec3 &speed) { g_item.angularSpeed = speed; }

// Tuning set by SetActiveTuning and returned from Tunings()->ActiveTuning().
static CSceneVehicleTunings g_tunings;

// ---- helpers ---------------------------------------------------------------------------------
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
static void pContainer(Words &w, const CSceneVehicleMaterialContainer &c) {
    pu(w, c.materials.size());
    for (const auto &m : c.materials) pMaterial(w, *m);
}
static void randomContainer(CSceneVehicleMaterialContainer &c, Rng &r, int n) {
    c.Clear();
    for (int i = 0; i < n; ++i) randomMaterial(c.AddMaterial(), r);
}

// ---- car and item encodings (read in order by Tests/VFeedbackVectors.lean) ----------------------
static void pI(Words &w, const GmIso4 &t) { pm(w, t.rotation); pv(w, t.translation); }
static void pSpring(Words &w, const GmSpring<float> &s) {
    pFloats(w, {s.stiffness, s.damping, s.value, s.target, s.velocity});
}
static void pVCS(Words &w, const CSceneVehicleCar::SVehicleCarState &f) {
    pFloats(w, {f.forwardSpeed, f.sideSpeed, f.steeringControl, f.lowSpeedGateA, f.lowSpeedGateB});
    pu(w, f.turboActive);
    pf(w, f.turboProgressRatio);
    pu(w, f.wheelSpeedOverrideActive);
    pFloats(w, {f.surfaceFeedbackAccumulator, f.feedbackSideSpringValue, f.feedbackForwardSpringValue,
                f.feedbackRamp1, f.feedbackRamp0});
    pI(w, f.corpusIso);
    pu(w, f.vehicleEvent0Value);
    pu(w, f.waterSplashEventCounter);
    pv(w, f.localLinearSpeed);
    pFloats(w, {f.materialFeedbackSpeed, f.materialFeedbackIntensity});
    pf(w, f.engineInputMemory);
    pb(w, f.airControlRefreshMemory);
    pu(w, static_cast<u32>(f.engineControlState));
    pu(w, static_cast<u32>(f.shiftDirection));
    pb(w, f.hasWheelContact);
    pb(w, f.hasBodyContact);
    pf(w, f.bodyContactVerticalAngle);
    pb(w, f.bodyContactZPositive);
    pf(w, f.bodyContactHorizontalAngle);
    pb(w, f.noGroundFrictionGuard);
}
static void pWState(Words &w, const CSceneVehicleCar::SSimulationWheel::SState &s) {
    pFloats(w, {s.damperAbsorb, s.wheelSpinAngle, s.currentVisualSteerAngle});
    pu(w, static_cast<u32>(s.contactMaterial));
    pb(w, s.contactPresent);
    pb(w, s.slipping);
    pv(w, s.worldSurfacePoint);
    pv(w, s.localSurfacePoint);
    pm(w, s.visualRotation);
    pb(w, s.rejectedNormalContact);
    pv(w, s.rejectedNormalContactPoint);
}
static void pWheelF(Words &w, const CSceneVehicleCar::SSimulationWheel &s) {
    pu(w, s.axle == VehicleWheelAxle::Front ? 1u : 0u);
    pb(w, s.killsLateralSpeedOnContact);
    pf(w, s.rollingRadius);
    pI(w, s.surfaceHandler.currentIso);
    const auto &r = s.realTimeState;
    pf(w, r.damperAbsorb);
    pm(w, r.visualRotation);
    pv(w, r.latestContactPoint);
    pf(w, r.wheelAngularSpeed);
    pb(w, r.contactPresent);
    pu(w, static_cast<u32>(r.contactMaterial));
    pb(w, r.slipping);
    pv(w, r.peerZAxisInCarLocal);
    pu(w, r.peerCorpusId.Value());
    pu(w, r.contactNormalSampleCount);
    pv(w, r.accumulatedContactNormal);
    pf(w, r.wheelSpinAngle);
    pf(w, r.currentVisualSteerAngle);
    pf(w, r.targetVisualSteerAngle);
    pb(w, r.rejectedNormalContact);
    pv(w, r.rejectedNormalContactPoint);
    pWState(w, s.previousPhysicsState);
    pWState(w, s.currentPhysicsState);
}
static void pCarF(Words &w, const CSceneVehicleCar &c) {
    pu(w, c.wheels.size());
    for (const auto &s : c.wheels) pWheelF(w, s);
    pFloats(w, {c.controls.lowSpeedGateA, c.controls.lowSpeedGateB, c.controls.steeringControl,
                c.controls.specialContactResponseGate, c.controls.currentSteering});
    pb(w, c.controls.forcedLowSpeedFriction);
    pu(w, static_cast<u32>(c.controls.specialContactResponseMode));
    pb(w, c.controls.noGroundFrictionGuard);
    pSpring(w, c.feedback.forwardSpring);
    pSpring(w, c.feedback.sideSpring);
    pFloats(w, {c.feedback.ramp0, c.feedback.ramp1, c.feedback.springDriveLimit,
                c.feedback.springVelocityLimit, c.feedback.springValueLimit,
                c.feedback.surfaceAccumulator});
    pf(w, c.linearSpeedCap);
    pb(w, c.integration.updateWheelVisuals);
    pb(w, c.integration.integrateWheels);
    pb(w, c.integration.integrateEngine);
    pb(w, c.integration.zeroHorizontalSpeed);
    pb(w, c.integration.speedBlocked);
    pb(w, c.integration.speedBlockedSecondary);
    pVCS(w, c.frameHistory.physicsPrevious);
    pVCS(w, c.frameHistory.physicsCurrent);
    pFloats(w, {c.engine.engineInputMax, c.engine.lowSpeedFeedbackGateScale,
                c.engine.lowSpeedFeedbackFrictionScale, c.engine.lowSpeedFeedbackForce,
                c.engine.engineInputMemory, c.engine.targetTransmissionInput,
                c.engine.slipRpmScale, c.engine.shiftCooldown});
    pb(w, c.engine.useLowSpeedGateB);
    pu(w, static_cast<u32>(c.engine.gearIndex));
    pf(w, c.reverseGearSpeedThreshold);
    pu(w, c.turbo.rouletteTickOrigin);
    pf(w, c.turbo.progressRatio);
    pf(w, c.turbo.impulseScale);
    pu(w, c.turbo.startTick);
    pu(w, c.turbo.endTick);
    pu(w, static_cast<u32>(c.turbo.type));
    pu(w, c.turbo.sourceCorpusId.Value());
    pf(w, c.turbo.type2Phase);
    pb(w, c.airControl.refreshMemory);
    pu(w, c.airControl.memoryTick);
    pv(w, c.airControl.memoryAngular);
    const auto &k = c.contacts;
    pu(w, static_cast<u32>(k.bodyImpactState));
    pu(w, static_cast<u32>(k.lastBodyContactMaterial));
    pu(w, static_cast<u32>(k.lastWheelContactMaterial));
    pb(w, k.bodyContactPresent);
    pb(w, k.lateralSlowDownContactActive);
    pu(w, k.lateralSlowDownLastTick);
    pu(w, k.specialContactImpulseCooldownUntil);
    pu(w, static_cast<u32>(k.frontWheelImpactState));
    pu(w, static_cast<u32>(k.rearWheelImpactState));
    pu(w, static_cast<u32>(k.peakRearWheelImpactState));
    pu(w, static_cast<u32>(k.peakFrontWheelImpactState));
    pu(w, static_cast<u32>(k.peakBodyImpactState));
    pu(w, static_cast<u32>(k.peakWheelImpactMaterial));
    pu(w, static_cast<u32>(k.peakBodyImpactMaterial));
    pFloats(w, {k.frontWheelImpactBucket, k.rearWheelImpactBucket, k.bodyImpactBucket});
    pu(w, k.wheelContactCount);
    pu(w, k.bodyContactCount);
    pv(w, k.bodyContactPointSum);
    pv(w, k.bodyContactNormalSum);
    pb(w, c.slipMemory.active);
    pu(w, c.slipMemory.lastTick);
    pu(w, c.slipMemory.startTick);
    pu(w, c.slipMemory.elapsedTicks);
    pu(w, c.slipMemory.steeringMemoryTick);
    pb(w, c.slipMemory.steeringMemorySlip);
    pu(w, static_cast<u32>(c.gearedDrive.engineState));
    pu(w, static_cast<u32>(c.gearedDrive.burnoutPhase));
    pb(w, c.gearedDrive.wheelSpeedOverrideActive);
    pv(w, c.gearedDrive.scaledCurrentForce);
    pv(w, c.gearedDrive.localSpeed);
    pb(w, c.gearedDrive.inputWindowExceeded);
    pu(w, static_cast<u32>(c.gearedDrive.shiftDirection));
    pu(w, c.lastComputeForcesTick);
    pv(w, c.forceAccumulators.force);
    pv(w, c.forceAccumulators.impulse);
    const auto &wat = c.WaterState();
    pv(w, wat.boxLocal.center);
    pv(w, wat.boxLocal.halfExtents);
    pb(w, wat.splashPending);
    pv(w, wat.splashLocalSpeed);
}
static void pItemF(Words &w) {
    pv(w, g_item.linearSpeed);
    pv(w, g_item.angularSpeed);
    pv(w, g_item.force);
    pv(w, g_item.torque);
    pI(w, g_item.localIso);
    pI(w, g_item.iso);
    CPlugSolid *solid = reinterpret_cast<CPlugSolid *>(g_solidBuf);
    pFloats(w, {solid->Physical().Parameters().vehicleContactFeedbackScale,
                solid->Physical().Parameters().linearFluidFriction});
}
static void pWorld(Words &w, const CSceneVehicleCar &c) { pCarF(w, c); pItemF(w); }
static void pSpringOut(Words &w, const GmSpring<float> &s) { pSpring(w, s); }

// ---- random car and item ---------------------------------------------------------------------
static void randomState(CSceneVehicleCar::SSimulationWheel::SState &s, Rng &r) {
    s.damperAbsorb = rv(r);
    s.wheelSpinAngle = rv(r);
    s.currentVisualSteerAngle = rv(r);
    s.contactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
    s.contactPresent = r.chance(50);
    s.slipping = r.chance(40);
    s.worldSurfacePoint = {rv(r), rv(r), rv(r)};
    s.localSurfacePoint = {rv(r), rv(r), rv(r)};
    s.visualRotation.basisX = {rv(r), rv(r), rv(r)};
    s.visualRotation.basisY = {rv(r), rv(r), rv(r)};
    s.visualRotation.basisZ = {rv(r), rv(r), rv(r)};
    s.rejectedNormalContact = r.chance(30);
    s.rejectedNormalContactPoint = {rv(r), rv(r), rv(r)};
}
static GmIso4 randomIso(Rng &r) {
    GmIso4 t;
    t.rotation.basisX = {rv(r), rv(r), rv(r)};
    t.rotation.basisY = {rv(r), rv(r), rv(r)};
    t.rotation.basisZ = {rv(r), rv(r), rv(r)};
    t.translation = {rv(r), rv(r), rv(r)};
    return t;
}
static void randomVCS(CSceneVehicleCar::SVehicleCarState &f, Rng &r) {
    f.forwardSpeed = rv(r);
    f.sideSpeed = rv(r);
    f.steeringControl = rv(r);
    f.lowSpeedGateA = rv(r);
    f.lowSpeedGateB = rv(r);
    f.turboActive = r.ui(0, 1);
    f.turboProgressRatio = rv(r);
    f.wheelSpeedOverrideActive = r.ui(0, 1);
    f.surfaceFeedbackAccumulator = rv(r);
    f.feedbackSideSpringValue = rv(r);
    f.feedbackForwardSpringValue = rv(r);
    f.feedbackRamp1 = rv(r);
    f.feedbackRamp0 = rv(r);
    f.corpusIso = randomIso(r);
    f.vehicleEvent0Value = static_cast<u32>(r.ui(0, 9));
    f.waterSplashEventCounter = static_cast<u32>(r.ui(0, 9));
    f.localLinearSpeed = {rv(r), rv(r), rv(r)};
    f.materialFeedbackSpeed = rv(r);
    f.materialFeedbackIntensity = rv(r);
    f.engineInputMemory = rv(r);
    f.airControlRefreshMemory = r.chance(30);
    f.engineControlState = static_cast<CSceneVehicleCarEngineControlState>(r.ui(0, 4));
    f.shiftDirection = static_cast<CSceneVehicleCarShiftDirection>(r.ui(0, 1));
    f.hasWheelContact = r.chance(50);
    f.hasBodyContact = r.chance(50);
    f.bodyContactVerticalAngle = rv(r);
    f.bodyContactZPositive = r.chance(50);
    f.bodyContactHorizontalAngle = rv(r);
    f.noGroundFrictionGuard = r.chance(30);
}
static void randomSpring(GmSpring<float> &s, Rng &r) {
    s.stiffness = rv(r);
    s.damping = rv(r);
    s.value = rv(r);
    s.target = rv(r);
    s.velocity = rv(r);
}
static float rpositive(Rng &r) { return r.uf(0.1f, 20.0f); }
static CSceneVehicleCar *makeCarF(Rng &r, int wheelCount) {
    CSceneVehicleCar *car = new CSceneVehicleCar();
    car->tuningContainer = &g_tunings;
    car->wheels.clear();
    car->wheels.resize(wheelCount);
    for (auto &w : car->wheels) {
        w.axle = r.chance(40) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
        w.killsLateralSpeedOnContact = r.chance(40);
        w.rollingRadius = r.uf(0.1f, 1.0f);
        w.surfaceHandler.currentIso = randomIso(r);
        auto &t = w.realTimeState;
        t.damperAbsorb = rv(r);
        t.visualRotation.basisX = {rv(r), rv(r), rv(r)};
        t.visualRotation.basisY = {rv(r), rv(r), rv(r)};
        t.visualRotation.basisZ = {rv(r), rv(r), rv(r)};
        t.latestContactPoint = {rv(r), rv(r), rv(r)};
        t.wheelAngularSpeed = rv(r);
        t.contactPresent = r.chance(50);
        t.contactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
        t.slipping = r.chance(40);
        t.peerZAxisInCarLocal = {rv(r), rv(r), rv(r)};
        t.peerCorpusId = CHmsCorpusId::FromValue(static_cast<u32>(r.ui(0, 60)));
        t.contactNormalSampleCount = static_cast<u32>(r.ui(0, 4));
        t.accumulatedContactNormal = {rv(r), rv(r), rv(r)};
        t.wheelSpinAngle = rv(r);
        t.currentVisualSteerAngle = rv(r);
        t.targetVisualSteerAngle = rv(r);
        t.rejectedNormalContact = r.chance(30);
        t.rejectedNormalContactPoint = {rv(r), rv(r), rv(r)};
        randomState(w.previousPhysicsState, r);
        randomState(w.currentPhysicsState, r);
    }
    auto &c = car->controls;
    c.lowSpeedGateA = r.chance(15) ? 0.0f : r.uf(0.0f, 1.0f);
    c.lowSpeedGateB = r.chance(15) ? 0.0f : r.uf(0.0f, 1.0f);
    c.steeringControl = r.uf(-1.0f, 1.0f);
    c.specialContactResponseGate = r.chance(30) ? 0.0f : rv(r);
    c.currentSteering = r.uf(-1.0f, 1.0f);
    c.forcedLowSpeedFriction = r.chance(20);
    c.specialContactResponseMode = static_cast<CSceneVehicleCarSpecialContactMode>(r.ui(0, 3));
    c.noGroundFrictionGuard = r.chance(30);
    randomSpring(car->feedback.forwardSpring, r);
    randomSpring(car->feedback.sideSpring, r);
    car->feedback.ramp0 = r.uf(0.0f, 1.0f);
    car->feedback.ramp1 = r.uf(0.0f, 1.0f);
    car->feedback.springDriveLimit = rpositive(r);
    car->feedback.springVelocityLimit = rpositive(r);
    car->feedback.springValueLimit = rpositive(r);
    car->feedback.surfaceAccumulator = r.uf(0.0f, 1.0f);
    car->linearSpeedCap = r.chance(30) ? 1.0f : r.uf(0.0f, 300.0f);
    auto &in = car->integration;
    in.updateWheelVisuals = r.chance(80);
    in.integrateWheels = r.chance(85);
    in.integrateEngine = r.chance(80);
    in.zeroHorizontalSpeed = r.chance(15);
    in.speedBlocked = r.chance(10);
    in.speedBlockedSecondary = r.chance(10);
    randomVCS(car->frameHistory.physicsPrevious, r);
    randomVCS(car->frameHistory.physicsCurrent, r);
    auto &e = car->engine;
    e.engineInputMax = r.chance(20) ? 0.8f : r.uf(0.0f, 1.0f);
    e.lowSpeedFeedbackGateScale = rv(r);
    e.lowSpeedFeedbackFrictionScale = rv(r);
    e.lowSpeedFeedbackForce = rv(r);
    e.engineInputMemory = r.chance(15) ? r.uf(900.0f, 1200.0f) : r.uf(-0.5f, 1.5f);
    e.targetTransmissionInput = rv(r);
    e.slipRpmScale = r.chance(30) ? 1.0f : r.uf(0.5f, 1.3f);
    e.shiftCooldown = r.chance(40) ? 0.0f : r.uf(-0.01f, 0.1f);
    e.useLowSpeedGateB = r.chance(30);
    e.gearIndex = r.ui(0, 5);
    car->reverseGearSpeedThreshold = rv(r);
    auto &tu = car->turbo;
    tu.rouletteTickOrigin = static_cast<u32>(r.next());
    tu.progressRatio = rv(r);
    tu.impulseScale = rv(r);
    tu.startTick = r.chance(20) ? 0u : static_cast<u32>(r.ui(0, 100000));
    tu.endTick = r.chance(20) ? 0u : static_cast<u32>(r.ui(0, 100000));
    tu.type = static_cast<CSceneVehicleCar::ETurboType>(r.ui(0, 2));
    tu.sourceCorpusId = CHmsCorpusId::FromValue(static_cast<u32>(r.ui(0, 60)));
    tu.type2Phase = rv(r);
    car->airControl.refreshMemory = r.chance(30);
    car->airControl.memoryTick = r.chance(20) ? 0u : static_cast<u32>(r.ui(0, 100000));
    car->airControl.memoryAngular = {rv(r), rv(r), rv(r)};
    auto &k = car->contacts;
    k.bodyImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.lastBodyContactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
    k.lastWheelContactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
    k.bodyContactPresent = r.chance(50);
    k.lateralSlowDownContactActive = r.chance(40);
    k.lateralSlowDownLastTick = r.chance(30) ? static_cast<u32>(r.ui(0, 100000)) : static_cast<u32>(r.ui(0, 100));
    k.specialContactImpulseCooldownUntil = static_cast<u32>(r.ui(0, 300));
    k.frontWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.rearWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.peakRearWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.peakFrontWheelImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.peakBodyImpactState = static_cast<CSceneVehicleCarImpactState>(r.ui(0, 2));
    k.peakWheelImpactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
    k.peakBodyImpactMaterial = static_cast<EPlugSurfaceMaterialId>(r.ui(0, 10));
    k.frontWheelImpactBucket = rv(r);
    k.rearWheelImpactBucket = rv(r);
    k.bodyImpactBucket = rv(r);
    k.wheelContactCount = static_cast<u32>(r.ui(0, 4));
    k.bodyContactCount = static_cast<u32>(r.ui(0, 4));
    k.bodyContactPointSum = {rv(r), rv(r), rv(r)};
    k.bodyContactNormalSum = {rv(r), rv(r), rv(r)};
    auto &sm = car->slipMemory;
    sm.active = r.chance(50);
    sm.lastTick = static_cast<u32>(r.ui(0, 100000));
    sm.startTick = static_cast<u32>(r.ui(0, 100000));
    sm.elapsedTicks = static_cast<u32>(r.ui(0, 100000));
    sm.steeringMemoryTick = static_cast<u32>(r.ui(0, 100000));
    sm.steeringMemorySlip = r.chance(50);
    auto &g = car->gearedDrive;
    g.engineState = static_cast<CSceneVehicleCarEngineControlState>(r.ui(0, 4));
    g.burnoutPhase = static_cast<CSceneVehicleCarBurnoutPhase>(r.ui(0, 3));
    g.wheelSpeedOverrideActive = r.chance(20);
    g.scaledCurrentForce = {rv(r), rv(r), rv(r)};
    g.localSpeed = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    g.inputWindowExceeded = r.chance(30);
    g.shiftDirection = static_cast<CSceneVehicleCarShiftDirection>(r.ui(0, 1));
    car->lastComputeForcesTick = static_cast<u32>(r.ui(0, 100000));
    car->forceAccumulators.force = {rv(r), rv(r), rv(r)};
    car->forceAccumulators.impulse = {rv(r), rv(r), rv(r)};
    car->WaterState().boxLocal.center = {rv(r), rv(r), rv(r)};
    car->WaterState().boxLocal.halfExtents = {rv(r), rv(r), rv(r)};
    car->WaterState().splashPending = r.chance(30);
    car->WaterState().splashLocalSpeed = {rv(r), rv(r), rv(r)};
    return car;
}
static void randomItem(Rng &r) {
    g_item.linearSpeed = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    g_item.angularSpeed = {rv(r), rv(r), rv(r)};
    g_item.force = {rv(r), rv(r), rv(r)};
    g_item.torque = {rv(r), rv(r), rv(r)};
    g_item.localIso = randomIso(r);
    g_item.iso = randomIso(r);
    CPlugSolid *solid = reinterpret_cast<CPlugSolid *>(g_solidBuf);
    solid->Physical().Parameters().vehicleContactFeedbackScale = rv(r);
    solid->Physical().Parameters().linearFluidFriction = rv(r);
}
// The per-case material container (eight materials) and the feedback ramp curves.
static CSceneVehicleMaterialContainer g_container;
static CSceneVehicleStruct g_struct;
static void setupCase(Rng &r, Words &in, CSceneVehicleCar *car, bool ramps) {
    randomContainer(g_container, r, 8);
    car->materialContainer = &g_container;
    car->tuningContainer = &g_tunings;
    randomItem(r);
    g_hasWaterZone = r.chance(70);
    g_waterSurface = r.chance(20) ? 0.0f : r.uf(-1.0f, 3.0f);
    g_waterAccept = r.chance(60);
    g_tickTime = static_cast<u32>(r.ui(0, 100000));
    CSceneVehicleTuningCurve a, b, none;
    bindCurve(a, r, -200.0f, 1100.0f, -2.0f, 2.0f);
    bindCurve(b, r, -200.0f, 1100.0f, -2.0f, 2.0f);
    g_struct.BindFeedbackCurves(a, b, none);
    car->vehicleStruct = std::ref(g_struct);
    if (ramps) {
        pKeys(in, g_struct.FeedbackRamp1Curve());
        pKeys(in, g_struct.FeedbackRamp0Curve());
    }
}
static void pContainerF(Words &w) {
    pu(w, g_container.materials.size());
    for (const auto &m : g_container.materials) pMaterial(w, *m);
}
static void setupTuning(Rng &r, Words &in, CSceneVehicleCarTuning &t) {
    randomTuning(t, r);
    pT(in, t);
    g_tunings.SetActiveTuning(t);
}
static CSceneVehicleCarTuning g_tuning;

// ---- tests -----------------------------------------------------------------------------------
static void tBodySnap(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 3));
    pCarF(in, *car);
    car->UpdateBodyContactSnapshot();
    pCarF(out, *car);
}
static void tResetAcc(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 3));
    pCarF(in, *car);
    car->ResetContactAccumulators();
    pCarF(out, *car);
}
static void tWheelSnap(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(1, 4));
    randomItem(r);
    pWorld(in, *car);
    car->UpdateWheelSnapshot(car->wheels[0]);
    pCarF(out, *car);
}
static void tMatFeedback(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 3));
    setupCase(r, in, car, false);
    pContainerF(in);
    pCarF(in, *car);
    car->UpdateMaterialFeedback();
    pCarF(out, *car);
}
static void tAfterContacts(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 3));
    setupCase(r, in, car, false);
    pContainerF(in);
    pWorld(in, *car);
    car->AfterContacts();
    pCarF(out, *car);
}
static void tVehGroundMat(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 4));
    setupCase(r, in, car, false);
    pContainerF(in);
    pCarF(in, *car);
    CSceneVehicleMaterial::SBlendableVals v{1.0f, 1.0f, 1.0f, 1.0f};
    int has = 0;
    v = {1.0f, 1.0f, 1.0f, 1.0f};
    car->ComputeVehicleGroundMaterialVals(v, has);
    pFloats(out, {v.x, v.y, v.z, v.w});
    pu(out, static_cast<u32>(has));
}
static void tSlopeAdh(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    GmVec3 normal = {rv(r), rv(r), rv(r)};
    float a = r.uf(-1.0f, 1.0f), b = r.uf(-1.0f, 1.0f);
    pv(in, normal);
    pFloats(in, {a, b});
    CSceneVehicleCar *car = makeCarF(r, 0);
    car->GetSlopeAdherence(normal, a, b);
    pFloats(out, {a, b});
}
static void tVisualYaw(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    GmVec3 ls = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    pv(in, ls);
    float yaw = car->ComputeVisualSteerYaw(&t, ls);
    pf(out, yaw);
}
static void tDynaParams(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 3));
    setupCase(r, in, car, false);
    pWorld(in, *car);
    bool ground = r.chance(50);
    pb(in, ground);
    car->UpdateDynaParamsForGroundContact(&t, ground ? 1 : 0);
    pItemF(out);
}
static void tScanSide(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 4));
    pCarF(in, *car);
    int side = 0;
    int any = car->ScanWheelSideSpeedKillContacts(side);
    pu(out, static_cast<u32>(any));
    pu(out, static_cast<u32>(side));
}
static void tLowSpeedFb(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    bool any = r.chance(60);
    pb(in, any);
    car->UpdateLowSpeedFeedback(&t, any ? 1 : 0);
    pCarF(out, *car);
}
static void tKillSide(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    randomTuning(t, r);
    if (r.chance(70)) t.gearedDrive.lateralForceScale = -r.uf(0.0f, 2.0f);
    pT(in, t);
    g_tunings.SetActiveTuning(t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    bool side = r.chance(60);
    pb(in, side);
    GmVec3 ls = {rv(r), rv(r), rv(r)};
    pv(in, ls);
    car->KillSideSpeedForTaggedContact(&t, side ? 1 : 0, ls);
    pv(out, ls);
    pCarF(out, *car);
    pItemF(out);
}
static void tSpecialContact(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmVec3 cf = {rv(r), rv(r), rv(r)};
    u32 tick = static_cast<u32>(r.ui(0, 400));
    bool ground = r.chance(60);
    pv(in, cf);
    pu(in, tick);
    pb(in, ground);
    car->ApplySpecialContactResponse(&t, cf, tick, ground ? 1 : 0);
    pCarF(out, *car);
    pItemF(out);
}
static void tImpactStates(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    car->UpdateImpactStates(&t);
    pCarF(out, *car);
}
static void tTurboContacts(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 4));
    setupCase(r, in, car, false);
    pWorld(in, *car);
    u32 tick = static_cast<u32>(r.ui(0, 100000));
    pu(in, tick);
    car->ProcessTurboContacts(&t, tick);
    pCarF(out, *car);
    pItemF(out);
}
static void tUpdateTurbo(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    u32 tick = static_cast<u32>(r.ui(0, 100000));
    pu(in, tick);
    car->UpdateTurbo(tick);
    pCarF(out, *car);
}
static void tEnableTurbo(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    u32 tick = static_cast<u32>(r.ui(0, 100000));
    u32 duration = static_cast<u32>(r.ui(0, 3000));
    float impulse = rv(r);
    u32 nextType = static_cast<u32>(r.ui(0, 2));
    u32 source = static_cast<u32>(r.ui(0, 5));
    pu(in, tick);
    pu(in, duration);
    pf(in, impulse);
    pu(in, nextType);
    pu(in, source);
    car->EnableTurbo(tick, duration, impulse, static_cast<CSceneVehicleCar::ETurboType>(nextType), source);
    pCarF(out, *car);
}
static void tSpringAxis(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, 0);
    pCarF(in, *car);
    GmSpring<float> spring;
    randomSpring(spring, r);
    float dt = r.uf(0.0f, 0.05f), sf = rv(r), si = rv(r);
    bool invert = r.chance(50);
    pSpring(in, spring);
    pf(in, dt);
    pf(in, sf);
    pf(in, si);
    pb(in, invert);
    car->UpdateFeedbackSpringAxis(spring, dt, sf, si, invert ? 1 : 0);
    pSpringOut(out, spring);
}
static void tFeedbackTail(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 4));
    setupCase(r, in, car, true);
    pWorld(in, *car);
    float dt = r.uf(0.0f, 0.05f);
    GmVec3 ls = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    GmVec3 sfo = {rv(r), rv(r), rv(r)}, sio = {rv(r), rv(r), rv(r)};
    float surf = r.uf(0.0f, 1.0f);
    pf(in, dt);
    pv(in, ls);
    pv(in, sfo);
    pv(in, sio);
    pf(in, surf);
    car->UpdateFeedbackTail(&t, dt, ls, sfo, sio, surf);
    pWorld(out, *car);
}
static void tClampLs(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmVec3 ls = {rv(r), rv(r), rv(r)};
    if (r.chance(30)) ls = {r.uf(100.0f, 900.0f), 0.0f, r.uf(100.0f, 900.0f)};
    pv(in, ls);
    car->ClampLinearSpeed(ls);
    pv(out, ls);
    pItemF(out);
}
static void tAirCtl(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmVec3 ang = {rv(r), rv(r), rv(r)};
    u32 tick = static_cast<u32>(r.ui(0, 100000));
    bool ground = r.chance(50), reset = r.chance(20);
    pv(in, ang);
    pu(in, tick);
    pb(in, ground);
    pb(in, reset);
    car->ComputeAirControl(ang, tick, ground ? 1 : 0, reset ? 1 : 0);
    pCarF(out, *car);
    pItemF(out);
}
static void tWaterSplash(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmIso4 iso = randomIso(r);
    GmVec3 ls = {rv(r), rv(r), rv(r)};
    float ci = r.uf(-1.0f, 3.0f);
    pI(in, iso);
    pv(in, ls);
    pf(in, ci);
    car->ApplyWaterSplashImpulse(t, iso, ls, ci);
    pCarF(out, *car);
    pItemF(out);
}
static void tWaterForces(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmVec3 f = {rv(r), rv(r), rv(r)};
    pv(in, f);
    pb(in, g_hasWaterZone);
    pf(in, g_waterSurface);
    pb(in, g_waterAccept);
    int ret = car->ApplyWaterForces(f);
    pu(out, static_cast<u32>(ret));
    pCarF(out, *car);
    pItemF(out);
}
static void tFriction(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    GmVec3 speed = {rv(r), rv(r), r.uf(-50.0f, 300.0f)};
    pv(in, speed);
    pu(in, g_tickTime);
    car->ApplyFrictionForces(speed);
    pCarF(out, *car);
    pItemF(out);
    pT(out, t);
}
static void tSetZero(Rng &r, Words &in, Words &out) {
    CSceneVehicleCar *car = makeCarF(r, 0);
    setupCase(r, in, car, false);
    pWorld(in, *car);
    car->SetZeroDynamics();
    pItemF(out);
}
static void tComputeForces(Rng &r, Words &in, Words &out) {
    CSceneVehicleCarTuning t;
    setupTuning(r, in, t);
    CSceneVehicleCar *car = makeCarF(r, r.ui(0, 4));
    setupCase(r, in, car, true);
    pContainerF(in);
    pWorld(in, *car);
    float dt = r.uf(0.0f, 0.05f);
    pf(in, dt);
    pu(in, g_tickTime);
    car->ComputeForces(dt);
    pCarF(out, *car);
    pItemF(out);
    pT(out, t);
}

// Test table: name, function, and the number of cases relative to N.
struct Entry { const char *name; TestFn fn; int divisor; };

static const Entry kTests[] = {
    {"FBBODY", tBodySnap, 1}, {"FBRESET", tResetAcc, 1}, {"FBWHEEL", tWheelSnap, 1},
    {"FBMAT", tMatFeedback, 1}, {"FBAFTER", tAfterContacts, 1}, {"FBGMAT", tVehGroundMat, 1},
    {"FBSLOPE", tSlopeAdh, 1}, {"FBYAW", tVisualYaw, 1}, {"FBDYNA", tDynaParams, 1},
    {"FBSCAN", tScanSide, 1}, {"FBLOWSPD", tLowSpeedFb, 1}, {"FBKILL", tKillSide, 1},
    {"FBSPECIAL", tSpecialContact, 1}, {"FBIMPACT", tImpactStates, 1},
    {"FBTURBOC", tTurboContacts, 1}, {"FBTURBOU", tUpdateTurbo, 1}, {"FBTURBOE", tEnableTurbo, 1},
    {"FBSPRING", tSpringAxis, 1}, {"FBTAIL", tFeedbackTail, 1}, {"FBCLAMP", tClampLs, 1},
    {"FBAIR", tAirCtl, 1}, {"FBSPLASH", tWaterSplash, 1}, {"FBWATER", tWaterForces, 1},
    {"FBFRIC", tFriction, 1}, {"FBZERO", tSetZero, 1}, {"FBFORCES", tComputeForces, 1},
};

int main(int argc, char **argv) {
    long n = argc > 1 ? std::atol(argv[1]) : 300;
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
