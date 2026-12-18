// Prints the default-constructed values of the vehicle types ported to Lean
// (Core/Engine/Vehicle/CarTypes.lean, SceneTypes.lean): one line per scalar member,
// "<name> <value>", floats as raw binary32 bits, bools/ints/enums as integers.
// Pointers, references and CMwId/handles are not printed (the Lean side models them as ids).
// The constructor bodies that live in other .cpp files are copied verbatim below.
#include <cstdio>
#include <cstring>
#include <cstdint>
#define private public
#define protected public
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle.h"
#include "engine/scene/scene_mobil.h"
#include "engine/scene/plug_solid.h"
#undef protected
#undef private
using S = CSceneVehicleCar;
// scene_mobil.cpp defines this type; unique_ptr needs it complete.
class CSceneMobilCallbackBinding {
 public:
  ~CSceneMobilCallbackBinding() {}
};

// ---- constructor bodies copied from scene_vehicle_car.cpp / scene_vehicle.cpp / scene_vehicle_car_wheels.cpp
S::SEngine::SEngine(void)
    : engineInputMax(11000.0f), lowSpeedFeedbackGateScale(1.0f),
      lowSpeedFeedbackFrictionScale(0.0f), lowSpeedFeedbackForce(0.0f),
      engineInputMemory(0.0f), targetTransmissionInput(0.0f),
      slipRpmScale(1.0f), shiftCooldown(0.0f), useLowSpeedGateB(0u),
      gearIndex(1) {}
S::SDynaPart::SDynaPart(void) : id(), spring() {
  spring.stiffness = 120.0f;
  spring.damping = 3.0f;
  spring.ClearVals();
}
S::SDynaPart::~SDynaPart(void) = default;
void S::SSimulationWheel::SRealTimeState::ResetSimulationState(void) {
  damperAbsorb = 0.0f; damperVelocity = 0.0f; maxReplacementY = 0.0f;
  visualRotation.SetIdentity(); contactFrame.SetIdentity();
  latestContactPoint = {}; wheelAngularSpeed = 0.0f; contactPresent = false;
  contactMaterial = EPlugSurfaceMaterialId_Concrete; slipping = false;
  peerZAxisInCarLocal = {}; peerCorpusId = {}; contactNormalSampleCount = 0u;
  accumulatedContactNormal = {}; wheelSpinAngle = 0.0f; currentVisualSteerAngle = 0.0f;
  targetVisualSteerAngle = 0.0f; rejectedNormalContact = false; rejectedNormalContactPoint = {};
}
void S::SSimulationWheel::ResetSimulationState(void) {
  killsLateralSpeedOnContact = false; axle = VehicleWheelAxle::Rear; rollingRadius = 1.0f;
  surfaceHandler = CSceneVehicle::SSurfaceHandler{}; forceApplicationPoint = {};
  realTimeState.ResetSimulationState(); previousPhysicsState = {};
  currentPhysicsState = {}; previousAsyncState = {}; asyncState = {};
}
S::SSimulationWheel::SSimulationWheel(void) { ResetSimulationState(); }
S::SSimulationWheel::~SSimulationWheel(void) = default;
CSceneVehicle::SSurfaceHandler::SSurfaceHandler(void) {
  tree = nullptr; restIso.SetIdentity(); currentIso.SetIdentity();
}
CSceneVehicle::CSceneVehicle(void) {
  vehicleEvents[EVehicleEvent_None] = {false, 1u};
  vehicleEvents[EVehicleEvent_WaterSplash] = {false, 1u};
}
CSceneVehicle::~CSceneVehicle(void) = default;
CSceneMobil::CSceneMobil(void) {}
CSceneMobil::~CSceneMobil(void) {}
CSceneObject::CSceneObject(void) {}
CSceneObject::~CSceneObject(void) {}
// Car constructor: member-initializer list and body, without the VehicleReset() call.
S::CSceneVehicleCar(void)
    : vehicleStruct{}, turboSoundSource{}, wheels{}, controls{}, feedback{},
      linearSpeedCap(277.77777f), integration{}, frameHistory{}, engine{},
      reverseGearSpeedThreshold(10.0f), turbo{}, airControl{}, contacts{},
      radiusSteering{}, slipMemory{}, gearedDrive{}, lastComputeForcesTick(0u),
      dynaParts{}, forceAccumulators{} {
  controls.specialContactResponseMode = CSceneVehicleCarSpecialContactMode_ImpulseFromForce;
  feedback.forwardSpring.stiffness = 150.0f;
  feedback.forwardSpring.damping = 8.0f;
  feedback.forwardSpring.ClearVals();
  feedback.sideSpring.stiffness = 150.0f;
  feedback.sideSpring.damping = 8.0f;
  feedback.sideSpring.ClearVals();
  feedback.springDriveLimit = 10.0f;
  feedback.springVelocityLimit = 15.0f;
  feedback.springValueLimit = 1.0f;
  gearedDrive.burnoutBaseRadius = 1.0f;
  gearedDrive.burnoutTargetRadius = 2.0f;
  gearedDrive.activeSteerSlowDownScale = 1.0f;
  gearedDrive.wheelLongitudinalSpan = 1.0f;
}
S::~CSceneVehicleCar(void) {}

// ---- printing
static void P(const char *n, float v) { uint32_t b; std::memcpy(&b, &v, 4); std::printf("%s %u\n", n, b); }
static void P(const char *n, bool v) { std::printf("%s %d\n", n, v ? 1 : 0); }
static void P(const char *n, unsigned v) { std::printf("%s %u\n", n, v); }
static void P(const char *n, int v) { std::printf("%s %d\n", n, v); }
static void P(const char *n, unsigned long v) { std::printf("%s %lu\n", n, v); }
static void PV(const std::string &p, const GmVec3 &v) { P((p + ".x").c_str(), v.x); P((p + ".y").c_str(), v.y); P((p + ".z").c_str(), v.z); }
static void PM(const std::string &p, const GmMat3 &m) { PV(p + ".basisX", m.basisX); PV(p + ".basisY", m.basisY); PV(p + ".basisZ", m.basisZ); }
static void PI(const std::string &p, const GmIso4 &i) { PM(p + ".rotation", i.rotation); PV(p + ".translation", i.translation); }
static void PS(const std::string &p, const GmSpring<float> &s) {
  P((p + ".stiffness").c_str(), s.stiffness); P((p + ".damping").c_str(), s.damping);
  P((p + ".value").c_str(), s.value); P((p + ".target").c_str(), s.target); P((p + ".velocity").c_str(), s.velocity);
}
static void PRT(const std::string &p, const S::SSimulationWheel::SRealTimeState &r) {
  P((p + ".damperAbsorb").c_str(), r.damperAbsorb); P((p + ".damperVelocity").c_str(), r.damperVelocity);
  P((p + ".maxReplacementY").c_str(), r.maxReplacementY); PM(p + ".visualRotation", r.visualRotation);
  PM(p + ".contactFrame", r.contactFrame); PV(p + ".latestContactPoint", r.latestContactPoint);
  P((p + ".wheelAngularSpeed").c_str(), r.wheelAngularSpeed); P((p + ".contactPresent").c_str(), r.contactPresent);
  P((p + ".contactMaterial").c_str(), (unsigned)r.contactMaterial); P((p + ".slipping").c_str(), r.slipping);
  PV(p + ".peerZAxisInCarLocal", r.peerZAxisInCarLocal);
  P((p + ".peerCorpusId.value").c_str(), 0u);
  P((p + ".contactNormalSampleCount").c_str(), r.contactNormalSampleCount);
  PV(p + ".accumulatedContactNormal", r.accumulatedContactNormal);
  P((p + ".wheelSpinAngle").c_str(), r.wheelSpinAngle); P((p + ".currentVisualSteerAngle").c_str(), r.currentVisualSteerAngle);
  P((p + ".targetVisualSteerAngle").c_str(), r.targetVisualSteerAngle);
  P((p + ".rejectedNormalContact").c_str(), r.rejectedNormalContact);
  PV(p + ".rejectedNormalContactPoint", r.rejectedNormalContactPoint);
}
static void PWS(const std::string &p, const S::SSimulationWheel::SState &s) {
  P((p + ".damperAbsorb").c_str(), s.damperAbsorb); P((p + ".wheelSpinAngle").c_str(), s.wheelSpinAngle);
  P((p + ".currentVisualSteerAngle").c_str(), s.currentVisualSteerAngle);
  P((p + ".contactMaterial").c_str(), (unsigned)s.contactMaterial); P((p + ".contactPresent").c_str(), s.contactPresent);
  P((p + ".slipping").c_str(), s.slipping); PV(p + ".worldSurfacePoint", s.worldSurfacePoint);
  PV(p + ".localSurfacePoint", s.localSurfacePoint); PM(p + ".visualRotation", s.visualRotation);
  P((p + ".rejectedNormalContact").c_str(), s.rejectedNormalContact);
  PV(p + ".rejectedNormalContactPoint", s.rejectedNormalContactPoint);
}
static void PVS(const std::string &p, const CSceneVehicle::SVehicleState &v) {
  P((p + ".forwardSpeed").c_str(), v.forwardSpeed); P((p + ".sideSpeed").c_str(), v.sideSpeed);
  P((p + ".steeringControl").c_str(), v.steeringControl); P((p + ".lowSpeedGateA").c_str(), v.lowSpeedGateA);
  P((p + ".lowSpeedGateB").c_str(), v.lowSpeedGateB); P((p + ".turboActive").c_str(), v.turboActive);
  P((p + ".turboProgressRatio").c_str(), v.turboProgressRatio);
  P((p + ".wheelSpeedOverrideActive").c_str(), v.wheelSpeedOverrideActive);
  P((p + ".surfaceFeedbackAccumulator").c_str(), v.surfaceFeedbackAccumulator);
  P((p + ".feedbackSideSpringValue").c_str(), v.feedbackSideSpringValue);
  P((p + ".feedbackForwardSpringValue").c_str(), v.feedbackForwardSpringValue);
  P((p + ".feedbackRamp1").c_str(), v.feedbackRamp1); P((p + ".feedbackRamp0").c_str(), v.feedbackRamp0);
  PI(p + ".corpusIso", v.corpusIso); P((p + ".vehicleEvent0Value").c_str(), v.vehicleEvent0Value);
  P((p + ".waterSplashEventCounter").c_str(), v.waterSplashEventCounter);
  PV(p + ".localLinearSpeed", v.localLinearSpeed);
  P((p + ".materialFeedbackSpeed").c_str(), v.materialFeedbackSpeed);
  P((p + ".materialFeedbackIntensity").c_str(), v.materialFeedbackIntensity);
}
static void PVCS(const std::string &p, const S::SVehicleCarState &v) {
  PVS(p + ".base", v);
  P((p + ".engineInputMemory").c_str(), v.engineInputMemory);
  P((p + ".airControlRefreshMemory").c_str(), v.airControlRefreshMemory);
  P((p + ".engineControlState").c_str(), (unsigned)v.engineControlState);
  P((p + ".shiftDirection").c_str(), (unsigned)v.shiftDirection);
  P((p + ".hasWheelContact").c_str(), v.hasWheelContact); P((p + ".hasBodyContact").c_str(), v.hasBodyContact);
  P((p + ".bodyContactVerticalAngle").c_str(), v.bodyContactVerticalAngle);
  P((p + ".bodyContactZPositive").c_str(), v.bodyContactZPositive);
  P((p + ".bodyContactHorizontalAngle").c_str(), v.bodyContactHorizontalAngle);
  P((p + ".noGroundFrictionGuard").c_str(), v.noGroundFrictionGuard);
}
static void PCtl(const std::string &p, const S::SControls &c) {
  P((p + ".lowSpeedGateA").c_str(), c.lowSpeedGateA); P((p + ".lowSpeedGateB").c_str(), c.lowSpeedGateB);
  P((p + ".steeringControl").c_str(), c.steeringControl);
  P((p + ".specialContactResponseGate").c_str(), c.specialContactResponseGate);
  P((p + ".currentSteering").c_str(), c.currentSteering);
  P((p + ".forcedLowSpeedFriction").c_str(), c.forcedLowSpeedFriction);
  P((p + ".specialContactResponseMode").c_str(), (unsigned)c.specialContactResponseMode);
  P((p + ".noGroundFrictionGuard").c_str(), c.noGroundFrictionGuard);
}
static void PEng(const std::string &p, const S::SEngine &e) {
  P((p + ".engineInputMax").c_str(), e.engineInputMax);
  P((p + ".lowSpeedFeedbackGateScale").c_str(), e.lowSpeedFeedbackGateScale);
  P((p + ".lowSpeedFeedbackFrictionScale").c_str(), e.lowSpeedFeedbackFrictionScale);
  P((p + ".lowSpeedFeedbackForce").c_str(), e.lowSpeedFeedbackForce);
  P((p + ".engineInputMemory").c_str(), e.engineInputMemory);
  P((p + ".targetTransmissionInput").c_str(), e.targetTransmissionInput);
  P((p + ".slipRpmScale").c_str(), e.slipRpmScale); P((p + ".shiftCooldown").c_str(), e.shiftCooldown);
  P((p + ".useLowSpeedGateB").c_str(), e.useLowSpeedGateB); P((p + ".gearIndex").c_str(), e.gearIndex);
}
static void PGD(const std::string &p, const S::SGearedDriveState &g) {
  P((p + ".engineState").c_str(), (unsigned)g.engineState); P((p + ".burnoutPhase").c_str(), (unsigned)g.burnoutPhase);
  P((p + ".wheelSpeedOverrideActive").c_str(), g.wheelSpeedOverrideActive);
  PI(p + ".frameIso", g.frameIso); PV(p + ".scaledCurrentForce", g.scaledCurrentForce);
  PV(p + ".burnoutCenter", g.burnoutCenter); P((p + ".burnoutBaseRadius").c_str(), g.burnoutBaseRadius);
  P((p + ".burnoutTargetRadius").c_str(), g.burnoutTargetRadius);
  P((p + ".burnoutStartTick").c_str(), g.burnoutStartTick); P((p + ".burnoutExitStartTick").c_str(), g.burnoutExitStartTick);
  PV(p + ".burnoutContactNormal", g.burnoutContactNormal); P((p + ".burnoutDirection").c_str(), g.burnoutDirection);
  PV(p + ".localSpeed", g.localSpeed); P((p + ".activeSteerSlowDownScale").c_str(), g.activeSteerSlowDownScale);
  P((p + ".wheelDriveSpeedInhibited").c_str(), g.wheelDriveSpeedInhibited);
  P((p + ".inputWindowExceeded").c_str(), g.inputWindowExceeded); P((p + ".shiftDirection").c_str(), (unsigned)g.shiftDirection);
  P((p + ".wheelLongitudinalSpan").c_str(), g.wheelLongitudinalSpan);
}
static void PSlip(const std::string &p, const S::SSlipMemoryState &s) {
  P((p + ".active").c_str(), s.active); P((p + ".lastTick").c_str(), s.lastTick); P((p + ".startTick").c_str(), s.startTick);
  P((p + ".elapsedTicks").c_str(), s.elapsedTicks); P((p + ".steeringMemoryTick").c_str(), s.steeringMemoryTick);
  P((p + ".steeringMemorySlip").c_str(), s.steeringMemorySlip);
}
static void PInt(const std::string &p, const S::SIntegration &i) {
  P((p + ".updateWheelVisuals").c_str(), i.updateWheelVisuals); P((p + ".integrateWheels").c_str(), i.integrateWheels);
  P((p + ".integrateEngine").c_str(), i.integrateEngine); P((p + ".zeroHorizontalSpeed").c_str(), i.zeroHorizontalSpeed);
  P((p + ".speedBlocked").c_str(), i.speedBlocked); P((p + ".speedBlockedSecondary").c_str(), i.speedBlockedSecondary);
}
static void PFb(const std::string &p, const S::SFeedback &f) {
  PS(p + ".forwardSpring", f.forwardSpring); PS(p + ".sideSpring", f.sideSpring);
  P((p + ".ramp0").c_str(), f.ramp0); P((p + ".ramp1").c_str(), f.ramp1);
  P((p + ".springDriveLimit").c_str(), f.springDriveLimit); P((p + ".springVelocityLimit").c_str(), f.springVelocityLimit);
  P((p + ".springValueLimit").c_str(), f.springValueLimit); P((p + ".surfaceAccumulator").c_str(), f.surfaceAccumulator);
}
static void PTurbo(const std::string &p, const S::STurbo &t) {
  P((p + ".rouletteTickOrigin").c_str(), t.rouletteTickOrigin); P((p + ".progressRatio").c_str(), t.progressRatio);
  P((p + ".impulseScale").c_str(), t.impulseScale); P((p + ".startTick").c_str(), t.startTick);
  P((p + ".endTick").c_str(), t.endTick); P((p + ".type").c_str(), (unsigned)t.type);
  P((p + ".type2Phase").c_str(), t.type2Phase);
}
static void PAir(const std::string &p, const S::SAirControl &a) {
  P((p + ".refreshMemory").c_str(), a.refreshMemory); P((p + ".memoryTick").c_str(), a.memoryTick);
  PV(p + ".memoryAngular", a.memoryAngular);
}
static void PCon(const std::string &p, const S::SContacts &c) {
  P((p + ".bodyImpactState").c_str(), (unsigned)c.bodyImpactState);
  P((p + ".lastBodyContactMaterial").c_str(), (unsigned)c.lastBodyContactMaterial);
  P((p + ".lastWheelContactMaterial").c_str(), (unsigned)c.lastWheelContactMaterial);
  P((p + ".bodyContactPresent").c_str(), c.bodyContactPresent);
  P((p + ".lateralSlowDownContactActive").c_str(), c.lateralSlowDownContactActive);
  P((p + ".lateralSlowDownLastTick").c_str(), c.lateralSlowDownLastTick);
  P((p + ".specialContactImpulseCooldownUntil").c_str(), c.specialContactImpulseCooldownUntil);
  P((p + ".frontWheelImpactState").c_str(), (unsigned)c.frontWheelImpactState);
  P((p + ".rearWheelImpactState").c_str(), (unsigned)c.rearWheelImpactState);
  P((p + ".peakRearWheelImpactState").c_str(), (unsigned)c.peakRearWheelImpactState);
  P((p + ".peakFrontWheelImpactState").c_str(), (unsigned)c.peakFrontWheelImpactState);
  P((p + ".peakBodyImpactState").c_str(), (unsigned)c.peakBodyImpactState);
  P((p + ".peakWheelImpactMaterial").c_str(), (unsigned)c.peakWheelImpactMaterial);
  P((p + ".peakBodyImpactMaterial").c_str(), (unsigned)c.peakBodyImpactMaterial);
  P((p + ".frontWheelImpactBucket").c_str(), c.frontWheelImpactBucket);
  P((p + ".rearWheelImpactBucket").c_str(), c.rearWheelImpactBucket);
  P((p + ".bodyImpactBucket").c_str(), c.bodyImpactBucket);
  P((p + ".wheelContactCount").c_str(), c.wheelContactCount); P((p + ".bodyContactCount").c_str(), c.bodyContactCount);
  PV(p + ".bodyContactPointSum", c.bodyContactPointSum); PV(p + ".bodyContactNormalSum", c.bodyContactNormalSum);
}
static void PRad(const std::string &p, const S::SRadiusSteeringState &r) {
  P((p + ".steerAngle").c_str(), r.steerAngle); P((p + ".previousSteerSign").c_str(), r.previousSteerSign);
  P((p + ".phase").c_str(), (unsigned)r.phase);
}
static void PWheel(const std::string &p, const S::SSimulationWheel &w) {
  P((p + ".killsLateralSpeedOnContact").c_str(), w.killsLateralSpeedOnContact);
  P((p + ".axle").c_str(), (unsigned)w.axle); P((p + ".rollingRadius").c_str(), w.rollingRadius);
  PV(p + ".forceApplicationPoint", w.forceApplicationPoint);
  PRT(p + ".realTimeState", w.realTimeState);
  PWS(p + ".previousPhysicsState", w.previousPhysicsState); PWS(p + ".currentPhysicsState", w.currentPhysicsState);
  PWS(p + ".previousAsyncState", w.previousAsyncState); PWS(p + ".asyncState", w.asyncState);
}
static void PFH(const std::string &p, const S::SFrameHistory &f) {
  PVCS(p + ".physicsPrevious", f.physicsPrevious); PVCS(p + ".physicsCurrent", f.physicsCurrent);
  PVCS(p + ".asyncCurrent", f.asyncCurrent); PVCS(p + ".asyncPrevious", f.asyncPrevious);
}
static void PForce(const std::string &p, const S::SForceAccumulators &f) { PV(p + ".force", f.force); PV(p + ".impulse", f.impulse); }
static void PDyna(const std::string &p, const S::SDynaPart &d) { PS(p + ".spring", d.spring); }
static void PVehicle(const std::string &p, const CSceneVehicle &v) {
  for (unsigned i = 0; i < 2; ++i) {
    std::string q = p + ".vehicleEvents." + std::to_string(i);
    P((q + ".initialized").c_str(), v.vehicleEvents[i].initialized); P((q + ".value").c_str(), v.vehicleEvents[i].value);
  }
  P((p + ".water.splashPending").c_str(), v.water.splashPending);
  PV(p + ".water.splashLocalSpeed", v.water.splashLocalSpeed);
  P((p + ".updateAsync").c_str(), v.updateAsync); P((p + ".networked").c_str(), v.networked);
  P((p + ".predictionDelayTicks").c_str(), v.predictionDelayTicks);
  P((p + ".asyncPeriodSeconds").c_str(), v.asyncPeriodSeconds);
}
static void PMobil(const std::string &p, const CSceneMobil &m) {
  P((p + ".replayMotionChangesLocations").c_str(), m.replayMotionChangesLocations);
  P((p + ".replayCollisionUsesInitialTransform").c_str(), m.replayCollisionUsesInitialTransform);
  P((p + ".absorbContactEnabled").c_str(), m.absorbContactEnabled);
  P((p + ".physicsUpdatesEnabled").c_str(), m.physicsUpdatesEnabled);
}

int main() {
  S car;
  std::printf("# CarState\n");
  PVehicle("CarState.vehicle", car);
  PMobil("CarState.mobil", car);
  P("CarState.wheels.size", (unsigned)car.wheels.size());
  PCtl("CarState.controls", car.controls);
  PFb("CarState.feedback", car.feedback);
  P("CarState.linearSpeedCap", car.linearSpeedCap);
  PInt("CarState.integration", car.integration);
  PFH("CarState.frameHistory", car.frameHistory);
  PEng("CarState.engine", car.engine);
  P("CarState.reverseGearSpeedThreshold", car.reverseGearSpeedThreshold);
  PTurbo("CarState.turbo", car.turbo);
  PAir("CarState.airControl", car.airControl);
  PCon("CarState.contacts", car.contacts);
  PRad("CarState.radiusSteering", car.radiusSteering);
  PSlip("CarState.slipMemory", car.slipMemory);
  PGD("CarState.gearedDrive", car.gearedDrive);
  P("CarState.lastComputeForcesTick", car.lastComputeForcesTick);
  for (unsigned i = 0; i < 4; ++i) PDyna("CarState.dynaParts." + std::to_string(i), car.dynaParts[i]);
  PForce("CarState.forceAccumulators", car.forceAccumulators);

  std::printf("# standalone\n");
  PCtl("Controls", S::SControls{});
  PEng("EngineState", S::SEngine{});
  PGD("GearedDriveState", S::SGearedDriveState{});
  PSlip("SlipMemoryState", S::SSlipMemoryState{});
  PInt("IntegrationFlags", S::SIntegration{});
  PFb("FeedbackState", S::SFeedback{});
  PTurbo("TurboState", S::STurbo{});
  PAir("AirControlState", S::SAirControl{});
  PCon("ContactsState", S::SContacts{});
  PRad("RadiusSteeringState", S::SRadiusSteeringState{});
  PForce("ForceAccumulators", S::SForceAccumulators{});
  PRT("RealTimeState", S::SSimulationWheel::SRealTimeState{});
  PWS("WheelState", S::SSimulationWheel::SState{});
  PWheel("SimulationWheel", S::SSimulationWheel{});
  PVS("VehicleState", CSceneVehicle::SVehicleState{});
  PVCS("VehicleCarState", S::SVehicleCarState{});
  PFH("FrameHistory", S::SFrameHistory{});
  PDyna("DynaPart", S::SDynaPart{});
  PMobil("SceneMobil", CSceneMobil{});
  return 0;
}
