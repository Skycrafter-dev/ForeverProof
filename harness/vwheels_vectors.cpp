// Differential vectors for ForeverValidator scene_vehicle_car_wheels.cpp. The real source is
// #included below. Callees of other modules (item, trees, bitmaps, materials, physical object,
// tuning container) are stand-ins defined here; the Lean replay in Tests/VWheelsVectors.lean
// implements the same formulas (see the callee record WheelCallees in Vehicle/Wheels.lean).
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers, floats as bits)
// Usage: vwheels_vectors [N]
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#define private public
#define protected public
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle.h"
#include "engine/scene/scene_vehicle_struct.h"
#include "engine/scene/scene_vehicle_material.h"
#include "engine/scene/scene_vehicle_math.h"
#include "engine/scene/scene_vehicle_car_tuning.h"
#include "engine/scene/scene_mobil.h"
#include "engine/physics/dynamics/hms_item.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/physics/dynamics/hms_dyna.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/plug_surface.h"
#include "engine/physics/geometry/plug_surface_material_library.h"
#include "engine/rendering/plug_tree.h"
#include "engine/rendering/plug_bitmap.h"
#include "engine/resources/plug_file_img.h"
#include "engine/scene/plug_solid.h"
#include "engine/scene/plug_physical_object.h"
#undef protected
#undef private

#include "engine/scene/scene_vehicle_car_wheels.cpp"
#include "engine/scene/scene_vehicle_math.cpp"

// Constructors and destructors of the other-module classes whose objects are static here.
CHmsCorpus::CHmsCorpus(void) {}
CPlug::CPlug(void) {}
CPlug::~CPlug(void) {}
CPlugTree::CPlugTree(void) {}
CPlugTree::~CPlugTree(void) {}
CHmsCorpus::~CHmsCorpus(void) {}
CSceneVehicleStruct::SSimulationWheel::SSimulationWheel(void) {}
// Material remap: a plain array lookup (scene_vehicle.cpp).
CSceneVehicleMaterialRemapIndex &CSceneVehicle::MaterialRemapAt(u32 materialId) { return materialRemap[materialId]; }
const CSceneVehicleMaterialRemapIndex &CSceneVehicle::MaterialRemapAt(u32 materialId) const { return materialRemap[materialId]; }

// Reset bodies (scene_vehicle_car.cpp) that the default constructor of a wheel runs.
void CSceneVehicleCar::SSimulationWheel::SRealTimeState::ResetSimulationState(void) {
  damperAbsorb = 0.0f;
  damperVelocity = 0.0f;
  maxReplacementY = 0.0f;
  visualRotation.SetIdentity();
  contactFrame.SetIdentity();
  latestContactPoint = {};
  wheelAngularSpeed = 0.0f;
  contactPresent = false;
  contactMaterial = EPlugSurfaceMaterialId_Concrete;
  slipping = false;
  peerZAxisInCarLocal = {};
  peerCorpusId = {};
  contactNormalSampleCount = 0u;
  accumulatedContactNormal = {};
  wheelSpinAngle = 0.0f;
  currentVisualSteerAngle = 0.0f;
  targetVisualSteerAngle = 0.0f;
  rejectedNormalContact = false;
  rejectedNormalContactPoint = {};
}
void CSceneVehicleCar::SSimulationWheel::ResetSimulationState(void) {
  killsLateralSpeedOnContact = false;
  axle = VehicleWheelAxle::Rear;
  rollingRadius = 1.0f;
  surfaceHandler = CSceneVehicle::SSurfaceHandler{};
  forceApplicationPoint = {};
  realTimeState.ResetSimulationState();
  previousPhysicsState = {};
  currentPhysicsState = {};
  previousAsyncState = {};
  asyncState = {};
}
// ---- stand-ins for car methods defined in other files (bodies copied from their sources) ------
void CSceneVehicleCar::BuildPointImpulseTorqueSeed(GmVec3 &outTorqueSeed, const GmVec3 &worldComToPoint,
                                                   const GmVec3 &worldImpulse) {
  outTorqueSeed.x = worldComToPoint.y * worldImpulse.z - worldComToPoint.z * worldImpulse.y;
  outTorqueSeed.y = worldComToPoint.z * worldImpulse.x - worldImpulse.z * worldComToPoint.x;
  outTorqueSeed.z = worldImpulse.y * worldComToPoint.x - worldComToPoint.y * worldImpulse.x;
}
void CSceneVehicleCar::BuildWorldComToImpulsePoint(GmVec3 &outWorldComToPoint, const GmVec3 &worldPoint,
                                                   const GmVec3 &worldCom) {
  outWorldComToPoint.x = worldPoint.x - worldCom.x;
  outWorldComToPoint.y = worldPoint.y - worldCom.y;
  outWorldComToPoint.z = worldPoint.z - worldCom.z;
}
void CSceneVehicleCar::ScaleAndAddPointImpulseAngularDelta(CHmsDyna::CHmsStateDyna &state,
                                                           GmVec3 &pointImpulseAngularDelta,
                                                           const CSceneVehicleCarTuning &tuning) {
  float angularScale = tuning.contactResponse.pointImpulseAngularScale;
  pointImpulseAngularDelta.x = angularScale * pointImpulseAngularDelta.x;
  pointImpulseAngularDelta.y = angularScale * pointImpulseAngularDelta.y;
  pointImpulseAngularDelta.z = angularScale * pointImpulseAngularDelta.z;
  pointImpulseAngularDelta.y = (tuning.contactResponse.pointImpulseAngularYScale * pointImpulseAngularDelta.y);
  state.angularSpeed.x = state.angularSpeed.x + pointImpulseAngularDelta.x;
  state.angularSpeed.y = state.angularSpeed.y + pointImpulseAngularDelta.y;
  state.angularSpeed.z = state.angularSpeed.z + pointImpulseAngularDelta.z;
}
void CSceneVehicleCar::SetWheelCount(u32 wheelCount) { wheels.resize(wheelCount); }
void CSceneVehicleCar::SSimulationWheel::SState::Reset(void) {
  damperAbsorb = 0.0f;
  wheelSpinAngle = 0.0f;
  currentVisualSteerAngle = 0.0f;
  contactPresent = false;
  slipping = false;
  worldSurfacePoint = {};
  localSurfacePoint = {};
  visualRotation.SetIdentity();
  rejectedNormalContact = false;
  rejectedNormalContactPoint = {};
}
CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) { return wheels[wheelIndex]; }
const CSceneVehicleCar::SSimulationWheel &CSceneVehicleCar::WheelAt(u32 wheelIndex) const { return wheels[wheelIndex]; }

// ---- world: fake objects addressed by fake pointers (ids are recovered from the pointers) -------
static uint32_t g_seed = 0;
static int64_t gval(int64_t k) { return ((k * 37 + 11) % 201) - 100; }
static float gf(int64_t k) { return static_cast<float>(gval(k)) / 8.0f; }
static GmIso4 isoOf(int64_t k) {
  GmIso4 iso;
  iso.SetIdentity();
  iso.translation = {gf(k), gf(k + 1), gf(k + 2)};
  return iso;
}
static GmIso4 thisToRootOf(int64_t k) {
  GmIso4 iso;
  iso.SetIdentity();
  iso.translation = {gf(k + 5), gf(k + 6), gf(k + 7)};
  return iso;
}
struct Call {
  int tag;
  GmVec3 a, b;
  GmIso4 iso;
  uint64_t n0, n1, n2;
};
static std::vector<Call> g_calls;

// Trees are objects of a CPlugTree subclass (its virtual UpdateBoundingBox is overridden here);
// a tree id is the index in g_trees.
struct FakeTree : CPlugTree {
  int UpdateBoundingBox(int) override;
};
static FakeTree g_trees[6];
int FakeTree::UpdateBoundingBox(int) {
  Call c{7, {}, {}, {}, 0, 0, 0};
  c.n0 = static_cast<uint64_t>(this - g_trees);
  g_calls.push_back(c);
  return 0;
}
static CPlugTree *treePtr(uint64_t id) { return &g_trees[id]; }
static uint64_t treeIdOf(const CPlugTree *t) {
  return static_cast<uint64_t>(reinterpret_cast<const unsigned char *>(t) - reinterpret_cast<const unsigned char *>(g_trees)) / sizeof(FakeTree);
}
// Plug id -> tree: none when (n + seed) % 4 == 0, else tree (n + seed) % 3.
static CPlugTree *plugFromNumber(uint32_t n) {
  if ((n + g_seed) % 4 == 0) return nullptr;
  return treePtr((n + g_seed) % 3);
}
static bool surfacePresent(uint64_t id) { return (id + g_seed) % 5 != 0; }
static bool geomFlag(uint64_t id) { return (id + g_seed) % 5 != 2; }
static float geomRadius(uint64_t id) {
  float v = gf(static_cast<int64_t>(id + g_seed) + 3);
  return v * v + 0.5f;
}
static uint32_t materialCountOf(uint64_t id) { return 1 + static_cast<uint32_t>((id + g_seed) % 3); }
// Surfaces are addressed by fake pointers into a raw buffer (never constructed).
alignas(16) static unsigned char g_surfBuf[3 * sizeof(CPlugSurface)];
static CPlugSurface *surfAt(uint64_t id) { return reinterpret_cast<CPlugSurface *>(g_surfBuf + id * sizeof(CPlugSurface)); }
static uint64_t surfId(const CPlugSurface *p) {
  return static_cast<uint64_t>(reinterpret_cast<const unsigned char *>(p) - g_surfBuf) / sizeof(CPlugSurface);
}
using WheelState = CSceneVehicleCar::SSimulationWheel::SState;
using RealTimeStateT = CSceneVehicleCar::SSimulationWheel::SRealTimeState;
using ContactsState = CSceneVehicleCar::SContacts;
static GmIso4 g_treeLocal[3];
static GmIso4 g_treeRoot[3];
GmSurf::GmSurf(void) {}
GmSurf::~GmSurf(void) {}
GmSurfSphere::GmSurfSphere(void) {}

struct FakeGmSurf : GmSurfSphere {
  uint64_t id = 0;
  int GetRollingRadius(float &outRadius) const override {
    outRadius = geomRadius(id);
    return geomFlag(id) ? 1 : 0;
  }
};
static FakeGmSurf g_geom[3];

// Physics item: solid, corpus 0 (a fake CHmsCorpus whose GetLocation is overridden), dynamics.
static GmVec3 g_linearSpeed;
alignas(16) static unsigned char g_solidBuf[sizeof(CPlugSolid)];
static CPlugSolid *g_solid = reinterpret_cast<CPlugSolid *>(g_solidBuf);
static CPlugTree *g_collisionTree = nullptr;
alignas(16) static unsigned char g_dynaBuf[sizeof(CHmsDyna)];
static CHmsDyna *g_dynaObj = reinterpret_cast<CHmsDyna *>(g_dynaBuf);
static bool g_dynaPresent = true;
static GmIso4 g_corpusIso;
static GmIso4 g_peerIso;
static uint32_t g_peerId = 0;
struct FakeCorpus : CHmsCorpus {
  bool isPeer = false;
  const GmIso4 *GetLocation(void) const override { return isPeer ? &g_peerIso : &g_corpusIso; }
};
static FakeCorpus g_corpusObj;
static FakeCorpus g_peerObj;
alignas(16) static unsigned char g_itemBuf[sizeof(CHmsItem)];
static CHmsItem *g_item = reinterpret_cast<CHmsItem *>(g_itemBuf);

CHmsItem *CSceneMobil::HmsItem(void) const { return g_item; }
CPlugSolid *CHmsItem::Solid(void) const { return g_solid; }
CHmsCorpus *CHmsItem::CorpusAt(u32 index) const { return index == 0 ? &g_corpusObj : nullptr; }
void CHmsItem::GetLinearSpeed(GmVec3 &out) const { out = g_linearSpeed; }
void CHmsItem::SetLinearSpeed(const GmVec3 &speed) { Call c{4, speed, {}, {}, 0, 0, 0}; g_calls.push_back(c); }
void CHmsItem::SetAngularSpeed(const GmVec3 &speed) { Call c{5, speed, {}, {}, 0, 0, 0}; g_calls.push_back(c); }
void CHmsItem::AddForce(const GmVec3 &force, const GmVec3 &point) { Call c{0, force, point, {}, 0, 0, 0}; g_calls.push_back(c); }
void CHmsItem::AddForce(const GmVec3 &force) { Call c{1, force, {}, {}, 0, 0, 0}; g_calls.push_back(c); }
void CHmsItem::AddTorque(const GmVec3 &torque) { Call c{2, torque, {}, {}, 0, 0, 0}; g_calls.push_back(c); }
void CHmsItem::AddImpulse(const GmVec3 &impulse) { Call c{3, impulse, {}, {}, 0, 0, 0}; g_calls.push_back(c); }
CPlugTree *CPlugSolid::CollisionTree(void) const { return g_collisionTree; }
CPlugTree *CPlugSolid::GetPlugFromId(const CMwId &id) const {
  u32 n = 0;
  if (!id.TryGetNumber(n)) return nullptr;
  return plugFromNumber(n);
}

// Plug tree and surface accessors (the tree id is the fake pointer).
const GmIso4 &CPlugTree::LocalIso(void) const { return g_treeLocal[treeIdOf(this)]; }
void CPlugTree::GetThisToRootTransfo(GmIso4 &out, int, CPlugTree *) const { out = g_treeRoot[treeIdOf(this)]; }
void CPlugTree::SetLocation(const GmIso4 &location) {
  Call c{6, {}, {}, location, 0, 0, 0};
  c.n0 = treeIdOf(this);
  g_calls.push_back(c);
}
CPlugSurface *CPlugTree::Surface(void) const {
  uint64_t id = treeIdOf(this);
  return surfacePresent(id) ? surfAt(id) : nullptr;
}
const GmSurf *CPlugSurface::Geometry(void) const {
  uint64_t id = surfId(this);
  g_geom[id].id = id;
  return &g_geom[id];
}
u32 CPlugSurface::MaterialCount(void) const { return materialCountOf(surfId(this)); }
int CPlugSurface::SetMaterialAt(u32 localIndex, CPlugMaterial *material) {
  Call c{8, {}, {}, {}, 0, 0, 0};
  c.n0 = surfId(this);
  c.n1 = localIndex;
  c.n2 = (reinterpret_cast<uintptr_t>(material) - 0x8000) / 16;
  g_calls.push_back(c);
  return 0;
}
CPlugSurfaceMaterialLibrary g_materialLibrary;
CPlugMaterial *CPlugSurfaceMaterialLibrary::Default(EPlugSurfaceMaterialId id) {
  return reinterpret_cast<CPlugMaterial *>(static_cast<uintptr_t>(0x8000 + 16 * static_cast<uint64_t>(id)));
}
CPlugSurfaceMaterialLibrary &PlugSurfaceMaterials() { return g_materialLibrary; }

// Vehicle materials: MaterialAt(index) is the fake material with index-derived values.
// Materials and the tuning are raw storage (never constructed); only the fields used are set.
alignas(16) static unsigned char g_matBuf[5 * sizeof(CSceneVehicleMaterial)];
static CSceneVehicleMaterial *matAt(uint64_t i) { return reinterpret_cast<CSceneVehicleMaterial *>(g_matBuf + i * sizeof(CSceneVehicleMaterial)); }
static CSceneVehicleMaterialContainer *g_container = reinterpret_cast<CSceneVehicleMaterialContainer *>(0x7000);
CSceneVehicleMaterial *CSceneVehicleMaterialContainer::MaterialAt(u32 index) const { return matAt(index); }
static CSceneVehicleTunings *g_tunings = reinterpret_cast<CSceneVehicleTunings *>(0x6000);
alignas(16) static unsigned char g_tuningBuf[sizeof(CSceneVehicleCarTuning)];
static CSceneVehicleCarTuning &g_tuning = *reinterpret_cast<CSceneVehicleCarTuning *>(g_tuningBuf);
CSceneVehicleCarTuning *CSceneVehicleTunings::ActiveTuning(void) const { return &g_tuning; }

// Bitmaps: fake bitmap handle h is the pointer 0x5000 + 16 * h; its image is 0x9000 + 16 * h.
static bool bitmapOk(uint64_t h) { return (h + g_seed) % 5 != 0; }
CPlugFileImg *CPlugBitmap::Image(void) const {
  uint64_t h = (reinterpret_cast<uintptr_t>(this) - 0x5000) / 16;
  return reinterpret_cast<CPlugFileImg *>(static_cast<uintptr_t>(0x9000 + 16 * h));
}
int CPlugBitmap::ReGenerate(void) { return bitmapOk((reinterpret_cast<uintptr_t>(this) - 0x5000) / 16) ? 1 : 0; }
int CPlugFileImg::IsInSystemMemory(void) const {
  uint64_t h = (reinterpret_cast<uintptr_t>(this) - 0x9000) / 16;
  return bitmapOk(h) ? 1 : 0;
}
unsigned long CPlugFileImg::Width(void) const {
  uint64_t h = (reinterpret_cast<uintptr_t>(this) - 0x9000) / 16;
  return 2 + (h + g_seed) % 5;
}
unsigned long CPlugFileImg::Height(void) const {
  uint64_t h = (reinterpret_cast<uintptr_t>(this) - 0x9000) / 16;
  return 3 + (h + g_seed) % 4;
}
static uint8_t g_pixelOut;
unsigned char *CPlugFileImg::GetPixel(unsigned long x, unsigned long y) const {
  uint64_t h = (reinterpret_cast<uintptr_t>(this) - 0x9000) / 16;
  g_pixelOut = static_cast<uint8_t>((x * 31 + y * 17 + h * 7 + g_seed) % 256);
  return &g_pixelOut;
}

// Physical object: SetComPos and SetInertiaMatrixBox set the parameters of the solid.
void CPlugPhysicalObject::SetComPos(const GmVec3 &localCenterOfMass) {
  parameters_.localCenterOfMass = localCenterOfMass;
}
void CPlugPhysicalObject::SetInertiaMatrixBox(float mass, const GmVec3 &size) {
  parameters_.impulseInertia.basisX = {mass * size.x, 0.0f, 0.0f};
  parameters_.impulseInertia.basisY = {0.0f, mass * size.y, 0.0f};
  parameters_.impulseInertia.basisZ = {0.0f, 0.0f, mass * size.z};
}


// Vehicle struct definition (wheels are a static vector).
static std::vector<CSceneVehicleStruct::SSimulationWheel> g_structWheels;
alignas(16) static unsigned char g_structBuf[sizeof(CSceneVehicleStruct)];
const std::vector<CSceneVehicleStruct::SSimulationWheel> &CSceneVehicleStruct::SimulationWheels(void) const {
  return g_structWheels;
}

static CSceneVehicleCar g_car;

// ---- random generation -------------------------------------------------------------------------
struct Rng {
  uint64_t s;
  explicit Rng(uint64_t seed) : s(seed) {}
  uint64_t next() {
    uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  float uf(float lo, float hi) { return lo + (hi - lo) * static_cast<float>(next() >> 40) / 16777216.0f; }
  int ui(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<uint64_t>(hi - lo + 1)); }
  bool chance(int percent) { return ui(0, 99) < percent; }
};
using Words = std::vector<uint64_t>;
static uint64_t fb(float f) { uint32_t b; std::memcpy(&b, &f, sizeof b); return b; }
static void pf(Words &w, float f) { w.push_back(fb(f)); }
static void pu(Words &w, uint64_t v) { w.push_back(v); }
static void pb(Words &w, bool b) { w.push_back(b ? 1u : 0u); }
static void pv(Words &w, const GmVec3 &v) { pf(w, v.x); pf(w, v.y); pf(w, v.z); }
static void pm(Words &w, const GmMat3 &m) { pv(w, m.basisX); pv(w, m.basisY); pv(w, m.basisZ); }
static void pi(Words &w, const GmIso4 &i) { pm(w, i.rotation); pv(w, i.translation); }

static float rv(Rng &r) {
  int k = r.ui(0, 99);
  if (k < 6) return 0.0f;
  if (k < 8) return -0.0f;
  if (k < 12) return 1.0f;
  if (k < 14) return -1.0f;
  return r.uf(-5.0f, 60.0f);
}
static GmVec3 rvec(Rng &r) { return {rv(r), rv(r), rv(r)}; }
static GmMat3 rmat(Rng &r) { return {rvec(r), rvec(r), rvec(r)}; }
static GmIso4 riso(Rng &r) { GmIso4 i; i.rotation = rmat(r); i.translation = rvec(r); return i; }

static void randWheelState(Rng &r, WheelState &ws) {
  ws.damperAbsorb = rv(r);
  ws.wheelSpinAngle = rv(r);
  ws.currentVisualSteerAngle = rv(r);
  ws.contactMaterial = static_cast<decltype(ws.contactMaterial)>(r.ui(0, 30));
  ws.contactPresent = r.chance(50);
  ws.slipping = r.chance(30);
  ws.worldSurfacePoint = rvec(r);
  ws.localSurfacePoint = rvec(r);
  ws.visualRotation = rmat(r);
  ws.rejectedNormalContact = r.chance(30);
  ws.rejectedNormalContactPoint = rvec(r);
}
static void randWheel(Rng &r, CSceneVehicleCar::SSimulationWheel &w) {
  w.killsLateralSpeedOnContact = r.chance(50);
  w.axle = r.chance(50) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
  w.rollingRadius = r.uf(0.3f, 2.0f);
  int t = r.ui(0, 4);
  w.surfaceHandler.tree = t >= 3 ? nullptr : treePtr(static_cast<uint64_t>(t));
  w.surfaceHandler.restIso = riso(r);
  w.surfaceHandler.currentIso = riso(r);
  w.forceApplicationPoint = rvec(r);
  auto &rt = w.realTimeState;
  rt.damperAbsorb = rv(r);
  rt.damperVelocity = rv(r);
  rt.maxReplacementY = rv(r);
  rt.visualRotation = rmat(r);
  rt.contactFrame = rmat(r);
  rt.latestContactPoint = rvec(r);
  rt.wheelAngularSpeed = rv(r);
  rt.contactPresent = r.chance(60);
  rt.contactMaterial = static_cast<decltype(rt.contactMaterial)>(r.ui(0, 30));
  rt.slipping = r.chance(30);
  rt.peerZAxisInCarLocal = rvec(r);
  rt.peerCorpusId = CHmsCorpusId::FromValue(static_cast<uint32_t>(r.ui(0, 20)));
  rt.contactNormalSampleCount = static_cast<uint32_t>(r.ui(0, 5));
  rt.accumulatedContactNormal = rvec(r);
  rt.wheelSpinAngle = rv(r);
  rt.currentVisualSteerAngle = rv(r);
  rt.targetVisualSteerAngle = rv(r);
  rt.rejectedNormalContact = r.chance(30);
  rt.rejectedNormalContactPoint = rvec(r);
  randWheelState(r, w.previousPhysicsState);
  randWheelState(r, w.currentPhysicsState);
  randWheelState(r, w.previousAsyncState);
  randWheelState(r, w.asyncState);
}
static void randTuning(Rng &r, CSceneVehicleCarTuning &t) {
  auto &cr = t.contactResponse;
  t.wheelForceMode = static_cast<decltype(t.wheelForceMode)>(r.ui(0, 2));
  t.handlingModel = r.chance(50) ? CSceneVehicleCarHandlingModel_GearedDrive : CSceneVehicleCarHandlingModel_Standard;
  t.engineSpeedNorm = r.uf(0.5f, 60.0f);
  t.suspension.wheelSpringCoef = rv(r);
  t.suspension.wheelDamperCoef = rv(r);
  t.suspension.damperModulationMaxAbsorb = rv(r);
  t.suspension.wheelRestDamperAbsorb = rv(r);
  t.suspension.wheelStaticSpringScale = rv(r);
  t.suspension.wheelAbsorbFollowCoef = rv(r);
  cr.bodyContactTangentLimitOther = r.uf(0.0f, 2.0f);
  cr.bodyContactTangentLimitMetal = r.uf(0.0f, 2.0f);
  cr.bodyContactImpulseMetal = rv(r);
  cr.bodyContactImpulseOther = rv(r);
  cr.wheelContactImpulseMetal = rv(r);
  cr.wheelContactImpulseOther = rv(r);
  cr.pointImpulseAngularScale = rv(r);
  cr.pointImpulseAngularYScale = rv(r);
  cr.pointImpulseAngularSpeedMax = r.uf(0.5f, 40.0f);
  cr.pointImpulseLinearSpeedGrowthLimitSq = r.uf(0.0f, 300.0f);
  cr.singleMaterial = static_cast<decltype(cr.singleMaterial)>(r.ui(0, 30));
  auto &ba = t.bodyAirResponse;
  ba.solidPhysicalMass = r.uf(1.0f, 40.0f);
  ba.solidInertiaMass = r.uf(1.0f, 40.0f);
  ba.solidInertiaBoxSize = rvec(r);
  ba.solidCenterZHalfExtentScale = rv(r);
  ba.solidCenterYOffset = rv(r);
  ba.solidPhysicalResponseCoefB = rv(r);
  ba.groundedSolidFeedback1 = rv(r);
  t.steering.slowDownScale = rv(r);
  t.gearedDrive.input.engineInputMaximum = rv(r);
  t.gearedDrive.burnout.wheelAngularSpeedOverride = rv(r);
}
static void encTuning(Words &w, const CSceneVehicleCarTuning &t) {
  pu(w, static_cast<uint64_t>(t.wheelForceMode == CSceneVehicleCarWheelForceMode_DirectSpring ? 0
                              : t.wheelForceMode == CSceneVehicleCarWheelForceMode_FollowAbsorb ? 1 : 2));
  pu(w, t.handlingModel == CSceneVehicleCarHandlingModel_GearedDrive ? 4 : 0);
  pf(w, t.suspension.wheelSpringCoef);
  pf(w, t.suspension.wheelDamperCoef);
  pf(w, t.suspension.damperModulationMaxAbsorb);
  pf(w, t.suspension.wheelRestDamperAbsorb);
  pf(w, t.suspension.wheelStaticSpringScale);
  pf(w, t.suspension.wheelAbsorbFollowCoef);
  const auto &cr = t.contactResponse;
  pf(w, cr.bodyContactTangentLimitOther);
  pf(w, cr.bodyContactTangentLimitMetal);
  pf(w, cr.bodyContactImpulseMetal);
  pf(w, cr.bodyContactImpulseOther);
  pf(w, cr.wheelContactImpulseMetal);
  pf(w, cr.wheelContactImpulseOther);
  pf(w, cr.pointImpulseAngularScale);
  pf(w, cr.pointImpulseAngularYScale);
  pf(w, cr.pointImpulseAngularSpeedMax);
  pf(w, cr.pointImpulseLinearSpeedGrowthLimitSq);
  pu(w, static_cast<uint64_t>(cr.singleMaterial));
  const auto &ba = t.bodyAirResponse;
  pf(w, ba.solidPhysicalMass);
  pf(w, ba.solidInertiaMass);
  pv(w, ba.solidInertiaBoxSize);
  pf(w, ba.solidCenterZHalfExtentScale);
  pf(w, ba.solidCenterYOffset);
  pf(w, ba.solidPhysicalResponseCoefB);
  pf(w, ba.groundedSolidFeedback1);
  pf(w, t.steering.slowDownScale);
  pf(w, t.engineSpeedNorm);
  pf(w, t.gearedDrive.input.engineInputMaximum);
  pf(w, t.gearedDrive.burnout.wheelAngularSpeedOverride);
}

// ---- world generation and encoders -------------------------------------------------------------
static void encRT(Words &w, const RealTimeStateT &rt) {
  pf(w, rt.damperAbsorb);
  pf(w, rt.damperVelocity);
  pf(w, rt.maxReplacementY);
  pm(w, rt.visualRotation);
  pm(w, rt.contactFrame);
  pv(w, rt.latestContactPoint);
  pf(w, rt.wheelAngularSpeed);
  pb(w, rt.contactPresent);
  pu(w, rt.contactMaterial);
  pb(w, rt.slipping);
  pv(w, rt.peerZAxisInCarLocal);
  pu(w, rt.peerCorpusId.Value());
  pu(w, rt.contactNormalSampleCount);
  pv(w, rt.accumulatedContactNormal);
  pf(w, rt.wheelSpinAngle);
  pf(w, rt.currentVisualSteerAngle);
  pf(w, rt.targetVisualSteerAngle);
  pb(w, rt.rejectedNormalContact);
  pv(w, rt.rejectedNormalContactPoint);
}
static void encWS(Words &w, const WheelState &s) {
  pf(w, s.damperAbsorb);
  pf(w, s.wheelSpinAngle);
  pf(w, s.currentVisualSteerAngle);
  pu(w, s.contactMaterial);
  pb(w, s.contactPresent);
  pb(w, s.slipping);
  pv(w, s.worldSurfacePoint);
  pv(w, s.localSurfacePoint);
  pm(w, s.visualRotation);
  pb(w, s.rejectedNormalContact);
  pv(w, s.rejectedNormalContactPoint);
}
static void encSH(Words &w, const CSceneVehicle::SSurfaceHandler &h) {
  pb(w, h.tree != nullptr);
  if (h.tree) pu(w, treeIdOf(h.tree));
  pi(w, h.restIso);
  pi(w, h.currentIso);
}
static void encWheel(Words &w, const CSceneVehicleCar::SSimulationWheel &s) {
  pb(w, s.killsLateralSpeedOnContact);
  pu(w, s.axle == VehicleWheelAxle::Front ? 1 : 0);
  pf(w, s.rollingRadius);
  encSH(w, s.surfaceHandler);
  pv(w, s.forceApplicationPoint);
  encRT(w, s.realTimeState);
  encWS(w, s.previousPhysicsState);
  encWS(w, s.currentPhysicsState);
  encWS(w, s.previousAsyncState);
  encWS(w, s.asyncState);
}
static void encContacts(Words &w, const ContactsState &c) {
  pu(w, static_cast<uint64_t>(c.bodyImpactState));
  pu(w, c.lastBodyContactMaterial);
  pu(w, c.lastWheelContactMaterial);
  pb(w, c.bodyContactPresent);
  pb(w, c.lateralSlowDownContactActive);
  pu(w, c.lateralSlowDownLastTick);
  pu(w, c.specialContactImpulseCooldownUntil);
  pu(w, static_cast<uint64_t>(c.frontWheelImpactState));
  pu(w, static_cast<uint64_t>(c.rearWheelImpactState));
  pu(w, static_cast<uint64_t>(c.peakRearWheelImpactState));
  pu(w, static_cast<uint64_t>(c.peakFrontWheelImpactState));
  pu(w, static_cast<uint64_t>(c.peakBodyImpactState));
  pu(w, c.peakWheelImpactMaterial);
  pu(w, c.peakBodyImpactMaterial);
  pf(w, c.frontWheelImpactBucket);
  pf(w, c.rearWheelImpactBucket);
  pf(w, c.bodyImpactBucket);
  pu(w, c.wheelContactCount);
  pu(w, c.bodyContactCount);
  pv(w, c.bodyContactPointSum);
  pv(w, c.bodyContactNormalSum);
}
// The car part shared by the input and the output: wheels, contacts, air control, accumulators,
// the item's solid, collision tree, location, dynamics and linear speed.
static void encCore(Words &w) {
  pu(w, g_car.wheels.size());
  for (const auto &wh : g_car.wheels) encWheel(w, wh);
  encContacts(w, g_car.contacts);
  pb(w, g_car.airControl.refreshMemory);
  pu(w, g_car.airControl.memoryTick);
  pv(w, g_car.airControl.memoryAngular);
  pv(w, g_car.forceAccumulators.force);
  pv(w, g_car.forceAccumulators.impulse);
  const auto &P = g_solid->Physical().Parameters();
  pf(w, P.mass);
  pm(w, P.impulseInertia);
  pf(w, P.linearFluidFriction);
  pf(w, P.physicalResponseCoefA);
  pf(w, P.physicalResponseCoefB);
  pf(w, P.vehicleContactFeedbackScale);
  pv(w, P.localCenterOfMass);
  pb(w, g_collisionTree != nullptr);
  if (g_collisionTree) pu(w, treeIdOf(g_collisionTree));
  pi(w, g_corpusIso);
  pb(w, g_dynaPresent);
  if (g_dynaPresent) {
    const auto &st = g_dynaObj->CurrentState();
    pm(w, st.rotation);
    pv(w, st.position);
    pv(w, st.linearSpeed);
    pv(w, st.angularSpeed);
    pm(w, st.inverseInertiaWorld);
    pf(w, g_dynaObj->Parameters().mass);
    pv(w, g_dynaObj->Parameters().localCenterOfMass);
  }
  pv(w, g_linearSpeed);
}
static void encCalls(Words &w) {
  pu(w, g_calls.size());
  for (const auto &c : g_calls) {
    pu(w, static_cast<uint64_t>(c.tag));
    switch (c.tag) {
      case 0: pv(w, c.a); pv(w, c.b); break;
      case 1: case 2: case 3: case 4: case 5: pv(w, c.a); break;
      case 6: pu(w, c.n0); pi(w, c.iso); break;
      case 7: pu(w, c.n0); break;
      case 8: pu(w, c.n0); pu(w, c.n1); pu(w, c.n2); break;
    }
  }
}
// Controls and gear flags, read by the car code and not returned.
static void encControlsIn(Words &w) {
  pf(w, g_car.controls.lowSpeedGateA);
  pf(w, g_car.controls.lowSpeedGateB);
  pb(w, g_car.controls.forcedLowSpeedFriction);
  pb(w, g_car.gearedDrive.wheelSpeedOverrideActive);
  pb(w, g_car.gearedDrive.wheelDriveSpeedInhibited);
  pf(w, g_car.turbo.type2Phase);
}
static void encContactIn(Words &w, const CHmsPhysicalContact &c) {
  pb(w, c.contactTree != nullptr);
  if (c.contactTree) pu(w, treeIdOf(c.contactTree));
  pu(w, static_cast<uint64_t>(c.peerMaterial));
  pv(w, c.localImpulseNormal);
  pv(w, c.localContactPoint);
  pv(w, c.localRelativeSpeed);
  pv(w, c.replacement);
  pb(w, c.accepted);
  pb(w, c.peer != nullptr);
  if (c.peer) {
    pi(w, *c.peer->GetLocation());
    pu(w, g_peerId);
  }
}
static void encContactOut(Words &w, const CHmsPhysicalContact &c) {
  pb(w, c.accepted);
  pv(w, c.replacement);
}
static CHmsPhysicalContact genContact(Rng &r) {
  CHmsPhysicalContact c{};
  c.contactTree = r.chance(70) ? treePtr(static_cast<uint64_t>(r.ui(0, 2))) : nullptr;
  c.peerMaterial = static_cast<decltype(c.peerMaterial)>(r.ui(0, 30));
  c.localImpulseNormal = rvec(r);
  c.localContactPoint = rvec(r);
  c.localRelativeSpeed = rvec(r);
  c.replacement = rvec(r);
  c.accepted = r.chance(50);
  c.peer = r.chance(70) ? &g_peerObj : nullptr;
  if (c.peer) {
    g_peerIso = riso(r);
    g_peerId = static_cast<uint32_t>(r.ui(0, 20));
    g_peerObj.isPeer = true;
    g_peerObj.SetDynamics(nullptr);
    g_peerObj.collisionManagerId = CHmsCorpusId::FromValue(g_peerId);
  }
  return c;
}

// Random car state: wheels, contacts, accumulators, item and controls. Tree/material formulas
// use g_seed (set first); the seed is kept off multiples of 5 so that tree 0 has a surface.
static void genWorld(Rng &r, int minWheels) {
  g_seed = static_cast<uint32_t>(r.ui(0, 1000));
  if (g_seed % 5 == 0) g_seed += 1;
  g_calls.clear();
  for (int t = 0; t < 3; ++t) {
    g_treeLocal[t] = isoOf(t * 7 + static_cast<int64_t>(g_seed));
    g_treeRoot[t] = thisToRootOf(t * 7 + static_cast<int64_t>(g_seed));
  }
  int n = r.ui(minWheels, 4);
  g_car.wheels.assign(static_cast<size_t>(n), CSceneVehicleCar::SSimulationWheel());
  for (auto &wh : g_car.wheels) randWheel(r, wh);
  ContactsState &c = g_car.contacts;
  c.bodyImpactState = static_cast<decltype(c.bodyImpactState)>(r.ui(0, 2));
  c.lastBodyContactMaterial = static_cast<decltype(c.lastBodyContactMaterial)>(r.ui(0, 30));
  c.lastWheelContactMaterial = static_cast<decltype(c.lastWheelContactMaterial)>(r.ui(0, 30));
  c.bodyContactPresent = r.chance(50);
  c.lateralSlowDownContactActive = r.chance(50);
  c.lateralSlowDownLastTick = static_cast<uint32_t>(r.ui(0, 100));
  c.specialContactImpulseCooldownUntil = static_cast<uint32_t>(r.ui(0, 100));
  c.frontWheelImpactState = static_cast<decltype(c.frontWheelImpactState)>(r.ui(0, 2));
  c.rearWheelImpactState = static_cast<decltype(c.rearWheelImpactState)>(r.ui(0, 2));
  c.peakRearWheelImpactState = static_cast<decltype(c.peakRearWheelImpactState)>(r.ui(0, 2));
  c.peakFrontWheelImpactState = static_cast<decltype(c.peakFrontWheelImpactState)>(r.ui(0, 2));
  c.peakBodyImpactState = static_cast<decltype(c.peakBodyImpactState)>(r.ui(0, 2));
  c.peakWheelImpactMaterial = static_cast<decltype(c.peakWheelImpactMaterial)>(r.ui(0, 30));
  c.peakBodyImpactMaterial = static_cast<decltype(c.peakBodyImpactMaterial)>(r.ui(0, 30));
  c.frontWheelImpactBucket = rv(r);
  c.rearWheelImpactBucket = rv(r);
  c.bodyImpactBucket = rv(r);
  c.wheelContactCount = static_cast<uint32_t>(r.ui(0, 9));
  c.bodyContactCount = static_cast<uint32_t>(r.ui(0, 9));
  c.bodyContactPointSum = rvec(r);
  c.bodyContactNormalSum = rvec(r);
  g_car.airControl.refreshMemory = r.chance(50);
  g_car.airControl.memoryTick = static_cast<uint32_t>(r.ui(0, 100));
  g_car.airControl.memoryAngular = rvec(r);
  g_car.forceAccumulators.force = rvec(r);
  g_car.forceAccumulators.impulse = rvec(r);
  g_car.controls.lowSpeedGateA = r.uf(-1.0f, 2.0f);
  g_car.controls.lowSpeedGateB = r.chance(40) ? r.uf(0.0f, 1.5f) : r.uf(-1.0f, 0.0f);
  g_car.controls.forcedLowSpeedFriction = r.chance(30);
  g_car.gearedDrive.wheelSpeedOverrideActive = r.chance(40);
  g_car.gearedDrive.wheelDriveSpeedInhibited = r.chance(30);
  g_car.turbo.type2Phase = r.uf(0.0f, 1.0f);
  // Item: solid parameters, collision tree, location and dynamics.
  auto &P = g_solid->Physical().Parameters();
  P.mass = r.uf(1.0f, 40.0f);
  P.impulseInertia = rmat(r);
  P.linearFluidFriction = rv(r);
  P.physicalResponseCoefA = rv(r);
  P.physicalResponseCoefB = rv(r);
  P.vehicleContactFeedbackScale = rv(r);
  P.localCenterOfMass = rvec(r);
  g_collisionTree = r.chance(80) ? treePtr(5) : nullptr;
  g_corpusIso = riso(r);
  g_dynaPresent = r.chance(85);
  if (g_dynaPresent) {
    auto &st = g_dynaObj->CurrentState();
    st.rotation = rmat(r);
    st.position = rvec(r);
    st.linearSpeed = rvec(r);
    st.angularSpeed = rvec(r);
    st.inverseInertiaWorld = rmat(r);
    g_dynaObj->Parameters().mass = r.uf(1.0f, 40.0f);
    g_dynaObj->Parameters().localCenterOfMass = rvec(r);
  }
  g_corpusObj.SetDynamics(g_dynaPresent ? g_dynaObj : nullptr);
  g_linearSpeed = rvec(r);
  // Vehicle wiring: remap, tuning container, material container, no observer.
  g_car.materialRemap.assign(31, 0);
  for (int i = 0; i < 31; ++i) g_car.materialRemap[static_cast<size_t>(i)] = static_cast<uint32_t>((i * 7 + static_cast<int>(g_seed)) % 5);
  g_car.tuningContainer = g_tunings;
  g_car.materialContainer = g_container;
  g_car.wheelSurfaceObserver = nullptr;
  randTuning(r, g_tuning);
  for (int idx = 0; idx < 5; ++idx) {
    CSceneVehicleMaterial &m = *matAt(idx);
    int64_t h = (idx + static_cast<int64_t>(g_seed)) % 7;
    m.fakeContactBitmap = ((idx + g_seed) % 4 == 0) ? nullptr : reinterpret_cast<CPlugBitmap *>(static_cast<uintptr_t>(0x5000 + 16 * h));
    m.fakeContactPeriodX = 1.0f + std::fabs(gf(idx + 11));
    m.fakeContactPeriodZ = 1.0f + std::fabs(gf(idx + 12));
    m.fakeContactSpeedScale = gf(idx + 13);
    m.fakeContactDepthMax = gf(idx + 14);
  }
}
// Encoded inputs of a car case: seed, core, controls, tuning.
static void encodeCarInputs(Words &in) {
  pu(in, g_seed);
  encCore(in);
  encControlsIn(in);
  encTuning(in, g_tuning);
}
static void finishCarOutput(Words &out) {
  encCore(out);
  encCalls(out);
}
static void encOpt(Words &w, bool present, uint64_t v) { pb(w, present); if (present) pu(w, v); }
static void randSurfaceId(Rng &r, Words &in) {
  bool present = r.chance(80);
  encOpt(in, present, static_cast<uint64_t>(r.ui(0, 30)));
}
static CMwId idFrom(bool present, uint64_t v) {
  CMwId id;
  if (present) id.SetNumber(static_cast<u32>(v));
  else id.SetInvalid();
  return id;
}

using CaseFn = void (*)(Rng &, Words &, Words &);
struct Case { const char *name; CaseFn fn; };

// Car cases: input = seed, core, controls, tuning, extras; output = core, calls, extra outputs.
#define CAR_CASE(NAME, MINW, ...) \
  {NAME, [](Rng &r, Words &in, Words &out) { genWorld(r, MINW); __VA_ARGS__ }},

static const std::vector<Case> kCases = {
  {"GetRouletteValue01", [](Rng &r, Words &in, Words &out) {
     uint64_t tick = r.next() % 1000000000ull;
     uint64_t period = static_cast<uint64_t>(r.ui(1, 5000));
     pu(in, tick); pu(in, period);
     pf(out, g_car.GetRouletteValue01(tick, period));
   }},
  {"GetRouletteBoostFactorFromValue01", [](Rng &r, Words &in, Words &out) {
     float v = rv(r); pf(in, v);
     pf(out, g_car.GetRouletteBoostFactorFromValue01(v));
   }},
  {"GetRouletteCurrentBoostFactor", [](Rng &r, Words &in, Words &out) {
     float v = rv(r); pf(in, v);
     g_car.turbo.type2Phase = v;
     pf(out, g_car.GetRouletteCurrentBoostFactor());
   }},
  {"ComputeImpulse", [](Rng &r, Words &in, Words &out) {
     float mass = r.uf(1.0f, 40.0f); GmMat3 inertia = rmat(r); float rest = rv(r);
     GmVec3 speed = rvec(r), normal = rvec(r), lever = rvec(r);
     pf(in, mass); pm(in, inertia); pf(in, rest); pv(in, speed); pv(in, normal); pv(in, lever);
     GmVec3 o;
     SDynaMath::ComputeImpulse(mass, inertia, rest, speed, normal, lever, o);
     pv(out, o);
   }},
  {"BuildLinearSpeedAfterPointImpulse", [](Rng &r, Words &in, Words &out) {
     GmVec3 lin = rvec(r), w = rvec(r); float inv = r.uf(0.0f, 2.0f);
     pv(in, lin); pv(in, w); pf(in, inv);
     CHmsDyna::CHmsStateDyna st{};
     st.linearSpeed = lin;
     pv(out, g_car.BuildLinearSpeedAfterPointImpulse(st, w, inv));
   }},
  {"RejectPointImpulseLinearSpeedGrowth", [](Rng &r, Words &in, Words &out) {
     genWorld(r, 0);
     GmVec3 lin = rvec(r), cand = rvec(r);
     pv(in, lin); pv(in, cand);
     encTuning(in, g_tuning);
     CHmsDyna::CHmsStateDyna st{};
     st.linearSpeed = lin;
     pu(out, g_car.RejectPointImpulseLinearSpeedGrowth(st, cand, g_tuning));
   }},
  {"ClampAngularSpeedAfterPointImpulse", [](Rng &r, Words &in, Words &out) {
     genWorld(r, 0);
     GmVec3 a = rvec(r);
     pv(in, a);
     encTuning(in, g_tuning);
     CHmsDyna::CHmsStateDyna st{};
     st.angularSpeed = a;
     g_car.ClampAngularSpeedAfterPointImpulse(st, g_tuning);
     pv(out, st.angularSpeed);
   }},
  CAR_CASE("OtherVehicleForces", 0, { encodeCarInputs(in); g_car.OtherVehicleForces(); finishCarOutput(out); })
  CAR_CASE("OtherUpdateAsync", 0, { encodeCarInputs(in); g_car.OtherUpdateAsync(); finishCarOutput(out); })
  CAR_CASE("OtherVehiclePhysics", 0, { encodeCarInputs(in); g_car.OtherVehiclePhysics(); finishCarOutput(out); })
  CAR_CASE("ComputeAndApplyContactImpulse", 0, {
     encodeCarInputs(in);
     float rest = rv(r); GmVec3 speed = rvec(r), normal = rvec(r), point = rvec(r);
     pf(in, rest); pv(in, speed); pv(in, normal); pv(in, point);
     g_car.ComputeAndApplyContactImpulse(rest, speed, normal, point);
     finishCarOutput(out);
   })
  CAR_CASE("AddVehicleForce", 0, {
     encodeCarInputs(in);
     GmVec3 f = rvec(r), p = rvec(r); pv(in, f); pv(in, p);
     g_car.AddVehicleForce(f, p);
     finishCarOutput(out);
   })
  CAR_CASE("AddVehicleCentralForce", 0, {
     encodeCarInputs(in);
     GmVec3 f = rvec(r); pv(in, f);
     g_car.AddVehicleCentralForce(f);
     finishCarOutput(out);
   })
  CAR_CASE("AddVehicleTorque", 0, {
     encodeCarInputs(in);
     GmVec3 t = rvec(r); pv(in, t);
     g_car.AddVehicleTorque(t);
     finishCarOutput(out);
   })
  CAR_CASE("SetVehicleLinearSpeed", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r); pv(in, v);
     g_car.SetVehicleLinearSpeed(v);
     finishCarOutput(out);
   })
  CAR_CASE("SetVehicleAngularSpeed", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r); pv(in, v);
     g_car.SetVehicleAngularSpeed(v);
     finishCarOutput(out);
   })
  CAR_CASE("AccumulateCentralImpulse", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r); pv(in, v);
     g_car.AccumulateCentralImpulse(v);
     finishCarOutput(out);
   })
  CAR_CASE("AccumulatePointImpulse", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r); pv(in, v);
     g_car.AccumulatePointImpulse(v);
     finishCarOutput(out);
   })
  CAR_CASE("AddVehicleImpulse1", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r); pv(in, v);
     g_car.AddVehicleImpulse(v);
     finishCarOutput(out);
   })
  CAR_CASE("AddVehicleImpulse2", 0, {
     encodeCarInputs(in);
     GmVec3 v = rvec(r), p = rvec(r); pv(in, v); pv(in, p);
     g_car.AddVehicleImpulse(v, p);
     finishCarOutput(out);
   })
  CAR_CASE("GetWheelFromSurfaceTree", 0, {
     encodeCarInputs(in);
     bool present = r.chance(70);
     uint64_t t = static_cast<uint64_t>(r.ui(0, 2));
     encOpt(in, present, t);
     finishCarOutput(out);
     pu(out, g_car.GetWheelFromSurfaceTree(present ? treePtr(t) : nullptr));
   })
  CAR_CASE("IsGroundContact", 0, { encodeCarInputs(in); finishCarOutput(out); pu(out, g_car.IsGroundContact()); })
  CAR_CASE("GetMaxSpeed", 0, { encodeCarInputs(in); finishCarOutput(out); pf(out, g_car.GetMaxSpeed()); })
  CAR_CASE("WheelGetCount", 0, { encodeCarInputs(in); finishCarOutput(out); pu(out, g_car.WheelGetCount()); })
  CAR_CASE("WheelIsSliding", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     finishCarOutput(out); pu(out, g_car.WheelIsSliding(i));
   })
  CAR_CASE("WheelGetContactMaterial", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     finishCarOutput(out); pu(out, g_car.WheelGetContactMaterial(i));
   })
  CAR_CASE("WheelGetAsyncGroundContactPos", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     finishCarOutput(out); pv(out, g_car.WheelGetAsyncGroundContactPos(i));
   })
  CAR_CASE("IsAllWheelGroundContactId", 0, {
     encodeCarInputs(in);
     int m = r.ui(0, 30); pu(in, m);
     finishCarOutput(out); pu(out, g_car.IsAllWheelGroundContactId(static_cast<uint8_t>(m)));
   })
  CAR_CASE("IsGroundContactId", 0, {
     encodeCarInputs(in);
     int m = r.ui(0, 30); pu(in, m);
     GmVec3 axis{}; unsigned long peer = 0;
     int ok = g_car.IsGroundContactId(static_cast<uint8_t>(m), axis, peer);
     finishCarOutput(out);
     pu(out, ok);
     if (ok) { pv(out, axis); pu(out, peer); }
   })
  CAR_CASE("WheelAddForceToVehicle", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     g_car.WheelAddForceToVehicle(g_car.wheels[static_cast<size_t>(i)], GmVec3{});
     finishCarOutput(out);
   })
  CAR_CASE("WheelAbsorbContact", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     CHmsPhysicalContact c = genContact(r);
     encContactIn(in, c);
     g_car.WheelAbsorbContact(g_car.wheels[static_cast<size_t>(i)], c);
     finishCarOutput(out); encContactOut(out, c);
   })
  CAR_CASE("AbsorbContact", 0, {
     encodeCarInputs(in);
     CHmsPhysicalContact c = genContact(r);
     encContactIn(in, c);
     g_car.AbsorbContact(c);
     finishCarOutput(out); encContactOut(out, c);
   })
  CAR_CASE("CreateFakeContacts", 0, { encodeCarInputs(in); g_car.CreateFakeContacts(); finishCarOutput(out); })
  CAR_CASE("RefreshCollisionTree", 0, {
     g_collisionTree = treePtr(5);
     encodeCarInputs(in);
     g_car.RefreshCollisionTree();
     finishCarOutput(out);
   })
  {"SSurfaceHandlerInit", [](Rng &r, Words &in, Words &out) {
     g_seed = static_cast<uint32_t>(r.ui(0, 1000));
     if (g_seed % 5 == 0) g_seed += 1;
     for (int t = 0; t < 3; ++t) {
       g_treeLocal[t] = isoOf(t * 7 + static_cast<int64_t>(g_seed));
       g_treeRoot[t] = thisToRootOf(t * 7 + static_cast<int64_t>(g_seed));
     }
     pu(in, g_seed);
     bool present = r.chance(80);
     uint64_t n = static_cast<uint64_t>(r.ui(0, 30));
     encOpt(in, present, n);
     SSurfaceId sid;
     sid.id_ = idFrom(present, n);
     CSceneVehicle::SSurfaceHandler h;
     h.Init(*g_solid, sid);
     encSH(out, h);
   }},
  {"SSurfaceHandlerUpdateSurface", [](Rng &r, Words &in, Words &out) {
     genWorld(r, 0);
     encodeCarInputs(in);
     CSceneVehicle::SSurfaceHandler h;
     bool present = r.chance(70);
     h.tree = present ? treePtr(static_cast<uint64_t>(r.ui(0, 2))) : nullptr;
     h.restIso = riso(r);
     h.currentIso = riso(r);
     encSH(in, h);
     h.UpdateSurface();
     finishCarOutput(out);
   }},
  {"SSurfaceHandlerReset", [](Rng &r, Words &in, Words &out) {
     g_seed = static_cast<uint32_t>(r.ui(0, 1000));
     pu(in, g_seed);
     CSceneVehicle::SSurfaceHandler h;
     bool present = r.chance(70);
     h.tree = present ? treePtr(static_cast<uint64_t>(r.ui(0, 2))) : nullptr;
     h.restIso = riso(r);
     h.currentIso = riso(r);
     encSH(in, h);
     h.Reset();
     encSH(out, h);
   }},
  {"SSurfaceHandlerCtor", [](Rng &, Words &, Words &out) {
     CSceneVehicle::SSurfaceHandler h;
     encSH(out, h);
   }},
  {"CopyRestSurfaceIso", [](Rng &r, Words &in, Words &out) {
     CSceneVehicleCar::SSimulationWheel w;
     randWheel(r, w);
     encWheel(in, w);
     w.CopyRestSurfaceIso();
     encWheel(out, w);
   }},
  {"OffsetCurrentSurfaceY", [](Rng &r, Words &in, Words &out) {
     CSceneVehicleCar::SSimulationWheel w;
     randWheel(r, w);
     float y = rv(r);
     encWheel(in, w); pf(in, y);
     w.OffsetCurrentSurfaceY(y);
     encWheel(out, w);
   }},
  CAR_CASE("WheelUpdateSpeedFromVehicleSpeed", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1);
     float speed = rv(r); float dt = r.uf(0.005f, 0.05f);
     pu(in, i); pf(in, speed); pf(in, dt);
     g_car.WheelUpdateSpeedFromVehicleSpeed(g_car.wheels[static_cast<size_t>(i)], speed, dt);
     finishCarOutput(out);
   })
  {"SRealTimeStateIntegrate", [](Rng &r, Words &in, Words &out) {
     CSceneVehicleCar::SSimulationWheel w;
     randWheel(r, w);
     float dt = r.uf(0.005f, 0.05f);
     encRT(in, w.realTimeState); pf(in, dt);
     w.realTimeState.Integrate(dt);
     encRT(out, w.realTimeState);
   }},
  CAR_CASE("WheelReset", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     g_car.WheelReset(g_car.wheels[static_cast<size_t>(i)]);
     finishCarOutput(out);
   })
  CAR_CASE("WheelIntegrate", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1);
     float dt = r.uf(0.005f, 0.05f);
     pu(in, i); pf(in, dt);
     g_car.WheelIntegrate(g_car.wheels[static_cast<size_t>(i)], dt);
     finishCarOutput(out);
   })
  CAR_CASE("ApplySingleMaterialRefFromTuning", 1, {
     encodeCarInputs(in);
     int i = r.ui(0, static_cast<int>(g_car.wheels.size()) - 1); pu(in, i);
     g_car.wheels[static_cast<size_t>(i)].surfaceHandler.tree = treePtr(0);
     g_tuning.contactResponse.singleMaterial = static_cast<decltype(g_tuning.contactResponse.singleMaterial)>(r.ui(0, 40));
     // The inputs above were encoded before the tree and material were set: encode again.
     in.clear(); encodeCarInputs(in); pu(in, i);
     g_car.wheels[static_cast<size_t>(i)].surfaceHandler.tree = treePtr(0);
     g_car.wheels[static_cast<size_t>(i)].ApplySingleMaterialRefFromTuning(g_tuning);
     finishCarOutput(out);
   })
  CAR_CASE("UpdateParamsFromTuning", 0, {
     encodeCarInputs(in);
     g_car.UpdateParamsFromTuning();
     finishCarOutput(out);
   })
  {"GetSurfaceTreeRollingRadius", [](Rng &r, Words &in, Words &out) {
     genWorld(r, 0);
     pu(in, g_seed);
     bool present = r.chance(80);
     uint64_t t = static_cast<uint64_t>(r.ui(0, 2));
     encOpt(in, present, t);
     CSceneVehicleCar::SSimulationWheel w;
     w.surfaceHandler.tree = present ? treePtr(t) : nullptr;
     float radius = 0.0f;
     int ok = w.GetSurfaceTreeRollingRadius(radius);
     pu(out, ok ? 1 : 0);
     pf(out, radius);
   }},
  {"VehicleInitFromSolid", [](Rng &r, Words &in, Words &out) {
     genWorld(r, 0);
     bool hasDef = r.chance(85);
     encodeCarInputs(in);
     pb(in, hasDef);
     g_structWheels.clear();
     if (hasDef) {
       int n = r.ui(0, 4);
       pu(in, static_cast<uint64_t>(n));
       for (int i = 0; i < n; ++i) {
         CSceneVehicleStruct::SSimulationWheel sw;
         sw.killsLateralSpeedOnContact = r.chance(50);
         sw.axle = r.chance(50) ? VehicleWheelAxle::Front : VehicleWheelAxle::Rear;
         bool hasId = r.chance(80);
         uint64_t id = static_cast<uint64_t>(r.ui(0, 30));
         sw.surfaceId.id_ = idFrom(hasId, id);
         pb(in, sw.killsLateralSpeedOnContact);
         pu(in, sw.axle == VehicleWheelAxle::Front ? 1 : 0);
         encOpt(in, hasId, id);
         g_structWheels.push_back(sw);
       }
       g_car.vehicleStruct.emplace(*reinterpret_cast<CSceneVehicleStruct *>(g_structBuf));
     } else {
       g_car.vehicleStruct.reset();
     }
     g_car.VehicleInitFromSolid();
     finishCarOutput(out);
   }},
};

int main(int argc, char **argv) {
  long n = argc > 1 ? std::atol(argv[1]) : 300;
  for (const Case &c : kCases) {
    long count = n;
    for (long i = 0; i < count; ++i) {
      Rng r(static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ull ^ std::hash<std::string>{}(c.name));
      Words in, out;
      c.fn(r, in, out);
      std::printf("%s", c.name);
      for (uint64_t v : in) std::printf(" %llx", static_cast<unsigned long long>(v));
      std::printf(" ;");
      for (uint64_t v : out) std::printf(" %llx", static_cast<unsigned long long>(v));
      std::printf("\n");
    }
  }
  return 0;
}
