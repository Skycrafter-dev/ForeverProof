// Differential vectors for the dynamics object layer: hms_item.cpp, hms_corpus_registry.cpp,
// hms_item_corpuses.cpp, hms_item_collision_properties.cpp, hms_corpus_callbacks.cpp,
// hms_corpus_water.cpp, hms_poc.cpp and compute_corpus_forces.cpp. The module sources are
// #included below, so the real code is what runs; only the external code is mocked.
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers)
// Input words: the whole object heap (encWorld without trace), then the case arguments.
// Output words: the whole heap after the call (encWorld with the trace), then the results.
// Option pointers are encoded as 0 (null) or index+1. Floats are raw bits.
//
// External code (outside physics/dynamics) is replaced by the mocks at the end of this file.
// Their semantics are the Lean model in Core/Engine/Dynamics/World.lean; every call is
// logged to the trace in the encoding of `Ev` in Tests/Dyna2Vectors.lean.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <limits>

#define private public
#define protected public
#include "engine/physics/dynamics/hms_item.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/physics/dynamics/hms_dyna.h"
#include "engine/physics/dynamics/hms_force_field.h"
#include "engine/physics/dynamics/hms_corpus_registry.h"
#include "engine/physics/dynamics/hms_poc.h"
#include "engine/physics/world/hms_zone.h"
#include "engine/scene/plug_solid.h"
#include "engine/scene/scene_mobil.h"
#include "engine/rendering/plug_tree.h"
#include "engine/rendering/plug_shader.h"
#include "engine/rendering/plug_visual.h"

// The module sources under test.
#include "engine/physics/dynamics/hms_item.cpp"
#include "engine/physics/dynamics/compute_corpus_forces.cpp"
#include "engine/physics/dynamics/hms_corpus_registry.cpp"
#include "engine/physics/dynamics/hms_corpus_water.cpp"
#include "engine/physics/dynamics/hms_item_collision_properties.cpp"
#include "engine/physics/dynamics/hms_item_corpuses.cpp"
#include "engine/physics/dynamics/hms_corpus_callbacks.cpp"
#include "engine/physics/dynamics/hms_poc.cpp"
#undef protected
#undef private

using ST = CHmsDyna::CHmsStateDyna;
using ET = CHmsDyna::EDynamicType;
using Words = std::vector<uint64_t>;

// ---- object tables (the heap) -----------------------------------------------------------
static std::vector<Words> G_trace;
static std::vector<CHmsItem *> G_items;
static std::vector<CHmsCorpus *> G_corpus;
static std::vector<CHmsZoneDynamic *> G_zdyn;
static std::vector<CHmsZone *> G_zones;            // same objects, upcast
static std::vector<CHmsForceField *> G_fields;
static std::vector<int> G_fieldKind;               // 0 base, 1 uniform, 2 ball
static std::vector<CHmsItem::CCallback *> G_cbs;
static std::vector<int> G_cbKind;                  // GetType(): 0, 1, 2, or 3 (neither)
static std::vector<CPlugSolid *> G_solids;

// Fake addresses for pointers that the dynamics code only compares or hands to the mocks.
static const uintptr_t kOwnerBase = 0x800000, kContactBase = 0x700000, kTreeBase = 0x300000,
                       kShaderBase = 0x200000, kVisualBase = 0x400000, kRootBase = 0x600000,
                       kBitmapBase = 0x900000;

// Water-query candidates (the shader/tree iteration of WaterGetPlaneEqInZone).
struct WaterCand {
  int shaderPresent, treePresent, visualPresent;
  uint32_t flags;
  int hasBitmap;
  GmIso4 treeToRoot;
  float boundingCenterY;
};
static int G_rootPresent = 0;
static std::vector<WaterCand> G_water;
static std::vector<GmBoxAligned> G_boxes;
static size_t G_waterIdx = 0;

template <class T>
static long idxOf(const std::vector<T *> &v, const void *p) {
  for (size_t k = 0; k < v.size(); ++k)
    if ((const void *)v[k] == p) return (long)k;
  return -1;
}
static uint32_t fbits(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
static void logEv(Words e) { G_trace.push_back(std::move(e)); }
static uint64_t cid(const CHmsCorpus *c) { return (uint64_t)idxOf(G_corpus, c); }
static uint64_t zid(const CHmsZone *z) { return (uint64_t)idxOf(G_zones, z); }
static uint64_t fid(const CHmsForceField *f) { return (uint64_t)idxOf(G_fields, f); }
static uint64_t iid(const CHmsItem *i) { return (uint64_t)idxOf(G_items, i); }

// ---- encoding ---------------------------------------------------------------------------
struct Enc {
  Words w;
  void u(uint64_t x) { w.push_back(x); }
  void f(float x) { w.push_back(fbits(x)); }
  void b(bool x) { w.push_back(x ? 1 : 0); }
  void v3(const GmVec3 &a) { f(a.x); f(a.y); f(a.z); }
  void v4(const GmVec4 &a) { f(a.x); f(a.y); f(a.z); f(a.w); }
  void m3(const GmMat3 &m) { v3(m.basisX); v3(m.basisY); v3(m.basisZ); }
  void iso(const GmIso4 &t) { m3(t.rotation); v3(t.translation); }
  void quat(const GmQuat &q) { f(q.w); f(q.x); f(q.y); f(q.z); }
  void optId(long k) { u(k < 0 ? 0 : (uint64_t)k + 1); }
  void append(const Words &o) { w.insert(w.end(), o.begin(), o.end()); }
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

static void encState(Enc &e, const ST &s) {
  e.quat(s.rotationQuat);
  e.m3(s.rotation);
  e.v3(s.position);
  e.v3(s.linearSpeed);
  e.v3(s.linearCorrectionSpeed);
  e.v3(s.angularSpeed);
  e.v3(s.force);
  e.v3(s.torque);
  e.m3(s.inverseInertiaWorld);
  e.b(s.tweakedLinearSpeedValid);
  e.v3(s.tweakedLinearSpeed);
}

static void encDyna(Enc &e, const CHmsDyna &d) {
  e.b(d.maxAngularSpeed.has_value());
  e.f(d.maxAngularSpeed.has_value() ? *d.maxAngularSpeed : 0.0f);
  const CHmsDynaParams &p = d.dynaParams;
  e.f(p.mass);
  e.m3(p.bodyInertiaLike);
  e.f(p.linearDampingScale);
  e.f(p.angularDampingScale);
  e.f(p.maxStepDistance);
  e.f(p.forceScale);
  e.v3(p.localCenterOfMass);
  encState(e, d.tempState);
  encState(e, d.writeState);
  encState(e, d.currentState);
  e.u(d.pendingCollisionReplacements_.size());
  for (const GmVec3 &v : d.pendingCollisionReplacements_) e.v3(v);
  e.b(d.isDynamicActive);
  e.u((uint32_t)d.dynamicType);
}

// After ~CHmsItem the vectors are destroyed and cannot be read; the destructor leaves a known state.
static long G_dtorItem = -1;
static bool G_dtorHadPortals = false;

static void encItem(Enc &e, const CHmsItem *it) {
  if (idxOf(G_items, it) == G_dtorItem && G_dtorItem >= 0) {
    encProps(e, it->properties);
    e.optId(-1);
    e.b(G_dtorHadPortals);
    e.u(0);
    e.optId(-1);
    e.optId(-1);
    e.optId(-1);
    e.optId(-1);
    return;
  }
  encProps(e, it->properties);
  e.optId(it->solid.Get() ? idxOf(G_solids, it->solid.Get()) : -1);
  e.b(!it->portals.empty());
  e.u(it->corpuses.size());
  for (CHmsCorpus *c : it->corpuses) e.u(cid(c));
  e.optId(it->sceneMobilOwner ? (long)(((uintptr_t)it->sceneMobilOwner - kOwnerBase) / 16) : -1);
  e.optId(it->computeForcesCallback ? idxOf(G_cbs, it->computeForcesCallback) : -1);
  e.optId(it->afterContactsCallback ? idxOf(G_cbs, it->afterContactsCallback) : -1);
  e.optId(it->absorbContactCallback ? idxOf(G_cbs, it->absorbContactCallback) : -1);
}

static void encField(Enc &e, const CHmsForceField *f, int kind) {
  e.optId(f->zone_ ? idxOf(G_zones, f->zone_) : -1);
  e.u((uint64_t)kind);
  if (kind == 1) {
    auto *u = static_cast<const CHmsForceFieldUniform *>(f);
    e.b(u->hasValue);
    e.v3(u->value);
  } else if (kind == 2) {
    auto *b = static_cast<const CHmsForceFieldBall *>(f);
    e.v3(b->center);
    e.f(b->radius);
    e.f(b->strength);
    e.v3(b->bounds.center);
    e.v3(b->bounds.halfExtents);
  }
}

// Writes the whole heap. The trace is only part of the output.
static void encWorld(Enc &e, bool withTrace) {
  e.u(G_items.size());
  for (CHmsItem *it : G_items) encItem(e, it);
  e.u(G_corpus.size());
  for (CHmsCorpus *c : G_corpus) {
    e.iso(c->localIso);
    e.optId(c->item ? idxOf(G_items, c->item) : -1);
    e.b(c->dyna != nullptr);
    if (c->dyna) encDyna(e, *c->dyna);
    e.optId(c->zone_ ? idxOf(G_zones, c->zone_) : -1);
    e.iso(c->queriedLocation);
  }
  e.u(G_zones.size());
  for (CHmsZoneDynamic *z : G_zdyn) {
    e.u(z->forceFields_.size());
    for (CHmsForceField *f : z->forceFields_) e.u(fid(f));
    e.f(z->linearDampingCoef_);
    e.f(z->angularDampingCoef_);
  }
  e.u(G_fields.size());
  for (size_t k = 0; k < G_fields.size(); ++k) encField(e, G_fields[k], G_fieldKind[k]);
  e.u(G_cbs.size());
  for (int k : G_cbKind) e.u((uint64_t)k);
  e.u(G_solids.size());
  for (CPlugSolid *s : G_solids) {
    const CPlugPhysicalParameters &p = s->Physical().Parameters();
    e.f(p.mass);
    e.m3(p.impulseInertia);
    e.f(p.linearFluidFriction);
    e.f(p.physicalResponseCoefA);
    e.f(p.physicalResponseCoefB);
    e.f(p.vehicleContactFeedbackScale);
    e.v3(p.localCenterOfMass);
  }
  if (withTrace) {
    e.u(G_trace.size());
    for (const Words &ev : G_trace) for (uint64_t x : ev) e.u(x);
  }
}

static void encStore(Enc &e, const CHmsCorpusCategoryStore &s) {
  for (const auto &cat : s.categories_) {
    e.u(cat.size());
    for (CHmsCorpus *c : cat) e.u(cid(c));
  }
}

// ---- random values ----------------------------------------------------------------------
static std::mt19937_64 rng(20261217);
static double u01() { std::uniform_real_distribution<double> u(-1, 1); return u(rng); }
static float rf() {
  switch (rng() % 8) {
    case 0: return (float)(u01() * 1000);
    case 1: return (float)(u01() * 1e-3);
    case 2: return 0.0f;
    case 3: return (float)(u01() * 2);
    case 4: { uint32_t b = 0x80000000u; float f; std::memcpy(&f, &b, 4); return f; }
    default: return (float)u01();
  }
}
static GmVec3 rv() { return {rf(), rf(), rf()}; }
static GmVec3 rvs(float s) { GmVec3 v = rv(); return {v.x * s, v.y * s, v.z * s}; }
static GmQuat runitq() {
  GmQuat q{(float)u01(), (float)u01(), (float)u01(), (float)u01()};
  float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (l < 1e-3f) return {1, 0, 0, 0};
  return {q.w / l, q.x / l, q.y / l, q.z / l};
}
static GmMat3 matq(const GmQuat &q) { GmMat3 m; m.Set(q); return m; }
static GmMat3 rrot() { return matq(runitq()); }
static GmIso4 riso() { GmIso4 t; t.rotation = matq(runitq()); t.translation = rv(); return t; }
static float rdt() { return 0.01f / (float)(1 + rng() % 10); }
static ST rstate() {
  ST s{};
  GmQuat q = runitq();
  s.rotationQuat = q;
  s.rotation = matq(q);
  s.position = rv();
  s.linearSpeed = (rng() % 3 == 0) ? rvs(1e-3f) : (rng() % 4 == 0 ? rvs(100.0f) : rv());
  s.linearCorrectionSpeed = rv();
  s.angularSpeed = (rng() % 3 == 0) ? rvs(1e-6f) : rvs(3.0f);
  s.force = rv();
  s.torque = rv();
  s.inverseInertiaWorld = rrot();
  s.tweakedLinearSpeedValid = rng() % 2;
  s.tweakedLinearSpeed = rv();
  return s;
}
static CHmsDynaParams rparams() {
  CHmsDynaParams p;
  p.mass = (float)(0.2 + 20 * (u01() + 1));
  p.bodyInertiaLike = rng() % 4 == 0 ? GmMat3{rv(), rv(), rv()} : rrot();
  p.linearDampingScale = rf();
  p.angularDampingScale = rf();
  p.maxStepDistance = (float)(0.01 + (u01() + 1));
  p.forceScale = rf();
  p.localCenterOfMass = rvs(0.5f);
  return p;
}
static CHmsDyna *rdyna() {
  CHmsDyna *d = new CHmsDyna();
  if (rng() % 3 == 0) d->maxAngularSpeed = std::optional<float>(std::fabs(rf()) + 0.5f);
  else d->maxAngularSpeed.reset();
  d->dynaParams = rparams();
  d->tempState = rstate();
  d->writeState = rstate();
  d->currentState = rstate();
  d->pendingCollisionReplacements_.clear();
  size_t n = rng() % 4;
  for (size_t k = 0; k < n; ++k) d->pendingCollisionReplacements_.push_back(rv());
  d->isDynamicActive = rng() % 2;
  d->dynamicType = (ET)(rng() % 3);
  return d;
}
static CHmsItem::Properties rprops() {
  CHmsItem::Properties p;
  p.contactInterest = (CHmsItem::EContactInterest)(rng() % 4);
  static const uint32_t groups[] = {0, 3, 4, 7};
  p.collisionGroup = (CHmsItem::ECollisionGroup)groups[rng() % 4];
  p.dynamicType = (CHmsItem::EDynamicType)(rng() % 4);
  p.active = rng() % 4 != 0;
  p.collisionStatic = rng() % 3 == 0;
  p.kinematicOnly = rng() % 4 == 0;
  p.forcePointDynamicCollisionResponse = rng() % 3 == 0;
  p.visionStatic = rng() % 3 == 0;
  p.background = rng() % 5 == 0;
  p.zombie = rng() % 5 == 0;
  p.occluderForLightMap = rng() % 3 == 0;
  p.shadowTexCastedEnabled = rng() % 4 != 0;
  p.shadowFakeEnabled = rng() % 4 != 0;
  p.lightLensFlareEnabled = rng() % 4 != 0;
  p.lightEmitter = rng() % 3 == 0;
  p.shadowTexCastedCount = (uint8_t)(rng() % 4);
  p.shadowCasterGroupMask = rng() % 5 == 0 ? 0u : (uint32_t)(rng() & 0x1fff);
  p.shadowReceiverGroupMask = (uint32_t)rng();
  return p;
}
static uint32_t rEnable() {
  switch (rng() % 4) {
    case 0: return 0;
    case 1: return 1;
    case 2: return 0xffffffffu;   // int -1
    default: return (uint32_t)(rng() % 3);
  }
}
static void encPropsArg(Enc &e, const CHmsItem::Properties &p) { encProps(e, p); }

// ---- world construction -----------------------------------------------------------------
static void clearHeap() {
  G_dtorItem = -1;
  G_trace.clear();
  G_items.clear();
  G_corpus.clear();
  G_zdyn.clear();
  G_zones.clear();
  G_fields.clear();
  G_fieldKind.clear();
  G_cbs.clear();
  G_cbKind.clear();
  G_solids.clear();
}

struct CbCompute : CHmsItem::CCallbackComputeForces {
  long id = 0;
  void ComputeForces(CHmsItem *item, float dt) override {
    logEv({9, (uint64_t)id, iid(item), fbits(dt)});
  }
};
struct CbAfter : CHmsItem::CCallbackAfterContacts {
  long id = 0;
  void AfterContacts(CHmsItem *item) override { logEv({10, (uint64_t)id, iid(item)}); }
};
struct CbAbsorb : CHmsItem::CCallbackAbsorbContact {
  long id = 0;
  void AbsorbContact(CHmsItem *item, CHmsPhysicalContact &contact) override {
    logEv({11, (uint64_t)id, iid(item),
           (uint64_t)(((uintptr_t)&contact - kContactBase) / 16)});
  }
};
struct CbOther : CHmsItem::CCallback {
  long id = 0;
  CHmsItem::ECallback GetType(void) const override { return CHmsItem::ECallback_Count; }
};

// Builds a random heap. Sizes are small so that the vectors stay readable.
static void buildHeap(size_t nItems, size_t nCorpus, size_t nZones, size_t nFields, size_t nCbs,
                      size_t nSolids) {
  clearHeap();
  for (size_t s = 0; s < nSolids; ++s) {
    CPlugSolid *solid = static_cast<CPlugSolid *>(std::calloc(1, sizeof(CPlugSolid)));
    CPlugPhysicalParameters &p = solid->Physical().Parameters();
    p.mass = (float)(0.5 + (u01() + 1) * 10);
    p.impulseInertia = rng() % 3 == 0 ? GmMat3{rv(), rv(), rv()} : rrot();
    p.linearFluidFriction = rf();
    p.physicalResponseCoefA = rf();
    p.physicalResponseCoefB = rf();
    p.vehicleContactFeedbackScale = rf();
    p.localCenterOfMass = rvs(0.5f);
    G_solids.push_back(solid);
  }
  for (size_t k = 0; k < nCbs; ++k) {
    int kind = (int)(rng() % 4);
    CHmsItem::CCallback *cb = nullptr;
    if (kind == 0) { auto *o = new CbCompute(); o->id = (long)k; cb = o; }
    else if (kind == 1) { auto *o = new CbAfter(); o->id = (long)k; cb = o; }
    else if (kind == 2) { auto *o = new CbAbsorb(); o->id = (long)k; cb = o; }
    else { auto *o = new CbOther(); o->id = (long)k; cb = o; }
    G_cbs.push_back(cb);
    G_cbKind.push_back(kind);
  }
  for (size_t z = 0; z < nZones; ++z) {
    CHmsZoneDynamic *zone = new CHmsZoneDynamic();
    if (rng() % 2) zone->linearDampingCoef_ = rf();
    if (rng() % 2) zone->angularDampingCoef_ = rf();
    G_zdyn.push_back(zone);
    G_zones.push_back(zone);
  }
  for (size_t k = 0; k < nFields; ++k) {
    int kind = (int)(rng() % 3);
    if (kind == 0) {
      G_fields.push_back(new CHmsForceField());
    } else if (kind == 1) {
      auto *u = new CHmsForceFieldUniform();
      u->hasValue = rng() % 3 != 0;
      u->value = rv();
      G_fields.push_back(u);
    } else {
      auto *b = new CHmsForceFieldBall();
      b->center = rv();
      b->radius = (float)(0.1 + (u01() + 1) * 3);
      b->strength = rf();
      b->bounds.center = rv();
      b->bounds.halfExtents = rv();
      G_fields.push_back(b);
    }
    G_fieldKind.push_back(kind);
  }
  for (size_t c = 0; c < nCorpus; ++c) {
    CHmsCorpus *corpus = new CHmsCorpus();
    corpus->localIso = riso();
    corpus->queriedLocation = riso();
    corpus->dyna = (rng() % 10 < 7) ? rdyna() : nullptr;
    corpus->zone_ = (nZones && rng() % 4 != 0) ? G_zones[rng() % nZones] : nullptr;
    G_corpus.push_back(corpus);
  }
  for (size_t k = 0; k < nItems; ++k) {
    CHmsItem *it = new CHmsItem();
    it->properties = rprops();
    if (nSolids && rng() % 3 != 0) it->solid.MwSetNod(G_solids[rng() % nSolids]);
    if (rng() % 3 == 0) it->portals.push_back(reinterpret_cast<CHmsPortal *>(0x1000));
    if (rng() % 3 == 0)
      it->sceneMobilOwner = reinterpret_cast<CSceneMobil *>(kOwnerBase + 16 * (rng() % 3));
    G_items.push_back(it);
  }
  // Callback slots only hold callbacks of the matching dynamic type.
  auto pickCb = [&](int want) -> CHmsItem::CCallback * {
    std::vector<CHmsItem::CCallback *> ok;
    for (size_t k = 0; k < G_cbs.size(); ++k) if (G_cbKind[k] == want) ok.push_back(G_cbs[k]);
    if (ok.empty() || rng() % 3 == 0) return nullptr;
    return ok[rng() % ok.size()];
  };
  for (CHmsItem *it : G_items) {
    it->computeForcesCallback = static_cast<CHmsItem::CCallbackComputeForces *>(pickCb(0));
    it->afterContactsCallback = static_cast<CHmsItem::CCallbackAfterContacts *>(pickCb(1));
    it->absorbContactCallback = static_cast<CHmsItem::CCallbackAbsorbContact *>(pickCb(2));
  }
  // Ownership: each corpus belongs to at most one item, and the item lists are consistent.
  for (size_t c = 0; c < G_corpus.size() && !G_items.empty(); ++c) {
    if (rng() % 5 == 0) continue;
    CHmsItem *owner = G_items[rng() % G_items.size()];
    G_corpus[c]->item = owner;
    owner->corpuses.push_back(G_corpus[c]);
  }
  for (CHmsItem *it : G_items) {
    if (!G_corpus.empty() && rng() % 3 == 0)
      it->corpuses.push_back(G_corpus[rng() % G_corpus.size()]);
  }
  for (CHmsItem *it : G_items) {
    // Remove duplicates that the random assignment could not produce (kept unique).
    std::vector<CHmsCorpus *> uniq;
    for (CHmsCorpus *c : it->corpuses) if (std::find(uniq.begin(), uniq.end(), c) == uniq.end()) uniq.push_back(c);
    it->corpuses = uniq;
  }
  // Zone membership of force fields, and of corpuses.
  for (size_t f = 0; f < G_fields.size(); ++f) {
    if (nZones && rng() % 2) {
      CHmsZone *z = G_zones[rng() % nZones];
      G_fields[f]->zone_ = z;
      if (rng() % 4 != 0) z->forceFields_.push_back(G_fields[f]);
    }
  }
}

// ---- mocks: external code outside physics/dynamics -----------------------------------
CMwNod::~CMwNod(void) {}
void CMwNod::SetIdName(const char *) {}
void CMwNod::MwIsKilled(CMwNod *) {}
void CMwNod::OnNodLoaded(void) {}
unsigned long CMwNod::MwAddRef(void) { return 0; }
unsigned long CMwNod::MwRelease(void) { return 0; }

CHmsCorpus::CHmsCorpus(void) {}
CHmsCorpus::~CHmsCorpus(void) {}
// Verbatim body of CHmsCorpus::GetLocation (engine/physics/collision/collision_body_geometry.cpp).
const GmIso4 *CHmsCorpus::GetLocation(void) const {
    if (this->dyna != 0) {
        queriedLocation.Set(
                dyna->WriteState().rotation,
                dyna->WriteState().position);
        return &queriedLocation;
    }
    return &this->localIso;
}
CPlugTree *CHmsCorpus::CollisionTree(void) const {
  return G_rootPresent ? reinterpret_cast<CPlugTree *>(kRootBase) : nullptr;
}
CHmsZone *CHmsCorpus::OwningZone(void) const { return zone_; }
// DetachFromWorld: same effects as replay_vehicle_body.cpp (zone_->RemoveCorpus, then SetItem(nullptr),
// which removes the corpus from its item). The collision-manager part is not modelled.
void CHmsCorpus::DetachFromWorld(void) {
  logEv({8, cid(this)});
  if (zone_ != nullptr) zone_->RemoveCorpus(this);
  if (item != nullptr) item->RemoveCorpus(this);
  item = nullptr;
}

CHmsZone::CHmsZone(void) {}
CHmsZone::~CHmsZone(void) {}
CHmsCollisionManagerSZone *CHmsZone::GetCollisionZone(void) { return nullptr; }
void CHmsZone::ChangeCorpusCategory(CHmsCorpus &corpus, EHmsCorpusCat newCategory) {
  logEv({2, zid(this), cid(&corpus), (uint64_t)newCategory});
}
void CHmsZone::CorpusChangeLightEmitter(CHmsCorpus *corpus, int enabled) {
  logEv({3, zid(this), cid(corpus), (uint64_t)(uint32_t)enabled});
}
void CHmsZone::AddField(CHmsForceField *field) {
  logEv({4, zid(this), fid(field)});
  if (field->zone_ != nullptr && field->zone_ != this) field->zone_->RemoveField(field);
  if (std::find(forceFields_.begin(), forceFields_.end(), field) == forceFields_.end())
    forceFields_.push_back(field);
  field->zone_ = this;
}
void CHmsZone::RemoveField(CHmsForceField *field) {
  logEv({5, zid(this), fid(field)});
  auto found = std::find(forceFields_.begin(), forceFields_.end(), field);
  if (found != forceFields_.end()) {
    *found = forceFields_.back();
    forceFields_.pop_back();
  }
  if (field->zone_ == this) field->zone_ = nullptr;
}
void CHmsZone::AddCorpus(CHmsCorpus *corpus) {
  logEv({0, zid(this), cid(corpus)});
  if (corpus == nullptr || corpus->item == nullptr) return;
  if (corpus->zone_ == this) return;
  if (corpus->zone_ != nullptr && corpus->zone_ != this) corpus->zone_->RemoveCorpus(corpus);
  corpus->zone_ = this;
}
void CHmsZone::RemoveCorpus(CHmsCorpus *corpus) {
  logEv({1, zid(this), cid(corpus)});
  if (corpus == nullptr) return;
  if (corpus->zone_ == this) corpus->zone_ = nullptr;
}
bool CHmsZone::AppendWaterPlaneEq(const GmVec4 &plane) {
  logEv({6, zid(this), fbits(plane.x), fbits(plane.y), fbits(plane.z), fbits(plane.w)});
  return true;
}
CHmsZoneDynamic::CHmsZoneDynamic(void) {}
CHmsZoneDynamic::~CHmsZoneDynamic(void) {}
CHmsCollisionManagerSZone *CHmsZoneDynamic::GetCollisionZone(void) { return nullptr; }
void CHmsZoneDynamic::AddCorpus(CHmsCorpus *corpus) { CHmsZone::AddCorpus(corpus); }
void CHmsZoneDynamic::RemoveCorpus(CHmsCorpus *corpus) { CHmsZone::RemoveCorpus(corpus); }

void CSceneMobil::OnPhysicsItemDestroyed(CHmsItem &item) {
  logEv({7, (uint64_t)(((uintptr_t)this - kOwnerBase) / 16), iid(&item)});
}

CHmsZoneElem::CHmsZoneElem(void) {}
CHmsZoneElem::~CHmsZoneElem(void) {}
const GmIso4 *CHmsZoneElem::GetLocation(void) const { return nullptr; }
static GmCollision G_dummyCollision;   // never read: the zone collision buffer is not used here
GmCollision &CHmsCollisionBuffer::GetCollision(unsigned long) { return G_dummyCollision; }
GmCollision &CHmsCollisionBuffer::AddCollision(void) { return G_dummyCollision; }
unsigned long CHmsCollisionBuffer::GetCurrentCount(void) { return 0; }
CHmsCollisionBuffer::CHmsCollisionBuffer(void) {}
CHmsCollisionBuffer::~CHmsCollisionBuffer(void) {}
CHmsPoc::CHmsPoc(void) {}
CHmsPoc::~CHmsPoc(void) {}
const GmIso4 *CHmsPoc::GetLocation(void) const { return nullptr; }
void CHmsPoc::SetLocation(const GmIso4 &) {}
void CHmsPoc::SetZone(CHmsZone *, const GmIso4 &) {}
void CHmsPoc::SwitchOn(void) {}
void CHmsPoc::SwitchOff(void) {}

CPlugTree::CIteratorShader::CIteratorShader(CPlugTree *, CPlugTree::CIteratorTree::EMode) {}
bool CPlugTree::CIteratorTree::HasNext(void) const { return G_waterIdx < G_water.size(); }
CPlugShader *CPlugTree::CIteratorShader::GetNextShader(CPlugTree **outTree) {
  size_t k = G_waterIdx++;
  const WaterCand &c = G_water[k];
  *outTree = c.treePresent ? reinterpret_cast<CPlugTree *>(kTreeBase + 16 * k) : nullptr;
  return c.shaderPresent ? reinterpret_cast<CPlugShader *>(kShaderBase + 16 * k) : nullptr;
}
void CPlugTree::GetThisToRootTransfo(GmIso4 &out, int, CPlugTree *) const {
  out = G_water[((uintptr_t)this - kTreeBase) / 16].treeToRoot;
}
CPlugVisual *CPlugTree::Visual(void) const {
  size_t k = ((uintptr_t)this - kTreeBase) / 16;
  return G_water[k].visualPresent ? reinterpret_cast<CPlugVisual *>(kVisualBase + 16 * k) : nullptr;
}
u32 CPlugShader::ArchiveFlags(void) const {
  return G_water[((uintptr_t)this - kShaderBase) / 16].flags;
}
CPlugBitmapRender *CPlugShader::FindBitmapRenderByClassId(unsigned long, CPlugBitmap **,
                                                          CPlugBitmapAddress **) {
  size_t k = ((uintptr_t)this - kShaderBase) / 16;
  return G_water[k].hasBitmap ? reinterpret_cast<CPlugBitmapRender *>(kBitmapBase) : nullptr;
}
const GmBoxAligned &CPlugVisual::BoundingBox(void) const {
  return G_boxes[((uintptr_t)this - kVisualBase) / 16];
}

CHmsDyna::CHmsDyna(void) = default;
CHmsDyna::~CHmsDyna(void) = default;

// ---- cases ---------------------------------------------------------------------------------
static long pickItem() { return (long)(rng() % G_items.size()); }
static long pickCorpus() { return (long)(rng() % G_corpus.size()); }
static long optOf(size_t n, int pctNone) {  // random index or -1
  if (n == 0 || (int)(rng() % 100) < pctNone) return -1;
  return (long)(rng() % n);
}

// Each case: returns false when the random state does not allow the call (the case is skipped).
static bool doCase(const std::string &name, Enc &in, Enc &res) {
  if (name == "ICTOR") {
    CHmsItem fresh;
    encItem(res, &fresh);
    return true;
  }
  if (name == "IDTOR") {
    long i = pickItem();
    in.u(i);
    CHmsItem *it = G_items[i];
    bool hadPortals = !it->portals.empty();
    it->~CHmsItem();
    G_dtorItem = i;
    G_dtorHadPortals = hadPortals;
    return true;
  }
  if (name == "ICALLBACKSET") {
    long i = pickItem();
    uint64_t type = rng() % 4;
    long cb = optOf(G_cbs.size(), 30);
    in.u(i); in.u(type); in.optId(cb);
    G_items[i]->CallbackSet((CHmsItem::ECallback)type, cb < 0 ? nullptr : G_cbs[cb]);
    return true;
  }
  if (name == "ICALLBACKGET") {
    long i = pickItem();
    uint64_t type = rng() % 4;
    in.u(i); in.u(type);
    res.optId(idxOf(G_cbs, G_items[i]->CallbackGet((CHmsItem::ECallback)type)));
    return true;
  }
  if (name == "IRUNCOMPUTE") {
    long i = pickItem();
    float dt = rdt();
    in.u(i); in.f(dt);
    G_items[i]->RunComputeForcesCallback(dt);
    return true;
  }
  if (name == "IRUNAFTER") {
    long i = pickItem();
    in.u(i);
    G_items[i]->RunAfterContactsCallback();
    return true;
  }
  if (name == "IWANTSABSORB") {
    long i = pickItem();
    in.u(i);
    res.b(G_items[i]->WantsAbsorbContactCallback() != 0);
    return true;
  }
  if (name == "IRUNABSORB") {
    long i = pickItem();
    long k = optOf(3, 20);
    in.u(i); in.optId(k);
    CHmsPhysicalContact *contact = k < 0 ? nullptr : reinterpret_cast<CHmsPhysicalContact *>(kContactBase + 16 * (uintptr_t)k);
    res.b(G_items[i]->RunAbsorbContactCallback(contact) != 0);
    return true;
  }
  // Simple setters: item index, then one scalar argument.
  struct SetterU32 { const char *name; void (*fn)(CHmsItem *, uint32_t); };
  static const SetterU32 setters[] = {
      {"ISETCONTACT", [](CHmsItem *it, uint32_t v) { it->SetContactInterest((CHmsItem::EContactInterest)(v % 4)); }},
      {"ISETCOLLSTATIC", [](CHmsItem *it, uint32_t v) { it->SetIsCollisionStatic((int)v); }},
      {"ISETKINEMATIC", [](CHmsItem *it, uint32_t v) { it->SetIsKinematicOnly((int)v); }},
      {"ISETFORCEPOINT", [](CHmsItem *it, uint32_t v) { it->SetIsForcePointDynamicCollisionResponse((int)v); }},
      {"ISETVISIONSTATIC", [](CHmsItem *it, uint32_t v) { it->SetIsVisionStatic((int)v); }},
      {"ISETSHADOWFAKE", [](CHmsItem *it, uint32_t v) { it->SetShadowFakeEnable((int)v); }},
      {"ISETLENSFLARE", [](CHmsItem *it, uint32_t v) { it->SetLightLensFlareEnable((int)v); }},
      {"ISETOCCLUDER", [](CHmsItem *it, uint32_t v) { it->SetOccluderForLightMap((int)v); }},
      {"ISETDYNTYPE", [](CHmsItem *it, uint32_t v) { it->SetDynamicType((CHmsItem::EDynamicType)(v % 4)); }},
      {"ISETBACKGROUND", [](CHmsItem *it, uint32_t v) { it->SetIsBackground((int)v); }},
      {"ISETLIGHTEMITTER", [](CHmsItem *it, uint32_t v) { it->SetLightEmitter((int)v); }},
      {"IVISIBLEID", [](CHmsItem *it, uint32_t v) { SPlugVisibleId id; id.value = v; it->VisibleIdSet(id); }},
  };
  for (const SetterU32 &s : setters) {
    if (name == s.name) {
      long i = pickItem();
      uint32_t v = (name == "ISETCONTACT" || name == "ISETDYNTYPE") ? (uint32_t)(rng() % 4) : rEnable();
      if (name == "IVISIBLEID") v = (uint32_t)rng();
      in.u(i); in.u(v);
      s.fn(G_items[i], v);
      return true;
    }
  }
  if (name == "ISETSHADOWCASTER" || name == "ISETSHADOWRECV") {
    long i = pickItem();
    uint64_t mask = rng() % 4 == 0 ? 0 : (rng() & 0x1ffffffffull);
    if (rng() % 3 == 0) mask &= ~0xfffull;
    in.u(i); in.u(mask);
    if (name == "ISETSHADOWCASTER") G_items[i]->SetShadowCasterGroupMask(mask);
    else G_items[i]->SetShadowReceiverGroupMask(mask);
    return true;
  }
  if (name == "ISETCOUNTSHADOW") {
    long i = pickItem();
    uint8_t count = (uint8_t)(rng() % 3);
    uint32_t en = rEnable();
    in.u(i); in.u(count); in.u(en);
    G_items[i]->SetCountShadowTexCasted(count, (int)en);
    return true;
  }
  if (name == "ISETCOLLGROUP") {
    long i = pickItem();
    static const uint32_t groups[] = {0, 3, 4, 7};
    uint32_t g = groups[rng() % 4];
    in.u(i); in.u(g);
    G_items[i]->SetCollisionGroup((CHmsItem::ECollisionGroup)g);
    return true;
  }
  if (name == "IGETCORPUSCAT") {
    long i = pickItem();
    in.u(i);
    res.u((uint64_t)G_items[i]->GetCorpusCat());
    return true;
  }
  if (name == "IUPDATECAT") {
    long i = pickItem();
    in.u(i);
    G_items[i]->UpdateCorpusCat();
    return true;
  }
  if (name == "ISETSOLID") {
    long i = pickItem();
    long k = optOf(G_solids.size(), 25);
    in.u(i); in.optId(k);
    G_items[i]->SetSolid(k < 0 ? nullptr : G_solids[k]);
    return true;
  }
  if (name == "ISOLID") {
    long i = pickItem();
    in.u(i);
    res.optId(G_items[i]->Solid() ? idxOf(G_solids, G_items[i]->Solid()) : -1);
    return true;
  }
  if (name == "IREFRESHSOLID") {
    long i = pickItem();
    in.u(i);
    G_items[i]->RefreshCorpusesFromSolid();
    return true;
  }
  if (name == "ICORPUSAT" || name == "ICORPUSCOUNT" || name == "IHASPORTALS") {
    long i = pickItem();
    in.u(i);
    CHmsItem *it = G_items[i];
    if (name == "ICORPUSCOUNT") { res.u(it->CorpusCount()); return true; }
    if (name == "IHASPORTALS") { res.b(it->HasPortals()); return true; }
    if (it->corpuses.empty()) return false;
    size_t idx = rng() % it->corpuses.size();
    in.u(idx);
    res.u(cid(it->CorpusAt((u32)idx)));
    return true;
  }
  if (name == "IGETCORPUS" || name == "IGETCORPUSINDEX") {
    long i = pickItem();
    long z = optOf(G_zones.size(), 20);
    in.u(i); in.optId(z);
    CHmsZone *zp = z < 0 ? nullptr : G_zones[z];
    if (name == "IGETCORPUS") {
      res.optId(idxOf(G_corpus, G_items[i]->GetCorpus(zp)));
    } else {
      unsigned long idx = G_items[i]->GetCorpusIndex(zp);
      res.optId(idx == InvalidEngineIndex ? -1 : (long)idx);
    }
    return true;
  }
  if (name == "ISETLOCATION") {
    long i = pickItem();
    CHmsItem *it = G_items[i];
    if (it->corpuses.empty()) return false;
    CHmsCorpus *pick = it->corpuses[rng() % it->corpuses.size()];
    CHmsZone *zp = pick->zone_;
    GmIso4 loc = riso();
    long zi = zp ? idxOf(G_zones, zp) : -1;
    in.u(i); in.iso(loc); in.optId(zi);
    it->SetLocation(loc, zp);
    return true;
  }
  if (name == "IGETZONE") {
    long i = pickItem();
    CHmsItem *it = G_items[i];
    if (it->corpuses.empty()) return false;
    size_t idx = rng() % it->corpuses.size();
    in.u(i); in.u(idx);
    res.optId(idxOf(G_zones, it->GetZone(idx)));
    return true;
  }
  if (name == "IGETLINEAR" || name == "IGETANGULAR" || name == "IGETFORCE") {
    long i = pickItem();
    in.u(i);
    GmVec3 out = rv();   // the old value is not an input
    if (name == "IGETLINEAR") G_items[i]->GetLinearSpeed(out);
    else if (name == "IGETANGULAR") G_items[i]->GetAngularSpeed(out);
    else G_items[i]->GetForce(out);
    res.v3(out);
    return true;
  }
  // Vector setters and adders on an item: item index then vectors.
  struct SetterV { const char *name; int nvec; void (*fn)(CHmsItem *, const GmVec3 *); };
  static const SetterV vsetters[] = {
      {"ISETLINEAR", 1, [](CHmsItem *it, const GmVec3 *v) { it->SetLinearSpeed(v[0]); }},
      {"ISETANGULAR", 1, [](CHmsItem *it, const GmVec3 *v) { it->SetAngularSpeed(v[0]); }},
      {"ISETFORCE", 1, [](CHmsItem *it, const GmVec3 *v) { it->SetForce(v[0]); }},
      {"ISETTORQUE", 1, [](CHmsItem *it, const GmVec3 *v) { it->SetTorque(v[0]); }},
      {"IADDFORCE", 1, [](CHmsItem *it, const GmVec3 *v) { it->AddForce(v[0]); }},
      {"IADDTORQUE", 1, [](CHmsItem *it, const GmVec3 *v) { it->AddTorque(v[0]); }},
      {"IADDFORCEPT", 2, [](CHmsItem *it, const GmVec3 *v) { it->AddForce(v[0], v[1]); }},
      {"IADDIMPULSEPT", 2, [](CHmsItem *it, const GmVec3 *v) { it->AddImpulse(v[0], v[1]); }},
      {"IADDIMPULSE", 1, [](CHmsItem *it, const GmVec3 *v) { it->AddImpulse(v[0]); }},
  };
  for (const SetterV &s : vsetters) {
    if (name == s.name) {
      long i = pickItem();
      GmVec3 vs[2];
      in.u(i);
      for (int k = 0; k < s.nvec; ++k) { vs[k] = rvs(k == 0 ? 2.0f : 0.5f); in.v3(vs[k]); }
      s.fn(G_items[i], vs);
      return true;
    }
  }
  if (name == "ISETPROPS") {
    long i = pickItem();
    CHmsItem::Properties p = rprops();
    in.u(i);
    encPropsArg(in, p);
    G_items[i]->SetProperties(p);
    return true;
  }
  if (name == "IGETPROPS") {
    long i = pickItem();
    in.u(i);
    encProps(res, G_items[i]->GetProperties());
    return true;
  }
  if (name == "IAPPLYDEFAULTS") {
    long i = pickItem();
    in.u(i);
    G_items[i]->ApplyBlockMobilDefaults();
    return true;
  }
  if (name == "ISETOWNER") {
    long i = pickItem();
    long k = optOf(3, 30);
    in.u(i); in.optId(k);
    G_items[i]->SetSceneMobilOwner(k < 0 ? nullptr : reinterpret_cast<CSceneMobil *>(kOwnerBase + 16 * (uintptr_t)k));
    return true;
  }
  if (name == "IGETOWNER") {
    long i = pickItem();
    in.u(i);
    CSceneMobil *o = G_items[i]->SceneMobilOwner();
    res.optId(o ? (long)(((uintptr_t)o - kOwnerBase) / 16) : -1);
    return true;
  }
  if (name == "IADDCORPUS" || name == "IREMOVECORPUS") {
    long i = pickItem();
    long c = optOf(G_corpus.size(), 20);
    in.u(i); in.optId(c);
    CHmsCorpus *cp = c < 0 ? nullptr : G_corpus[c];
    if (name == "IADDCORPUS") G_items[i]->AddCorpus(cp);
    else G_items[i]->RemoveCorpus(cp);
    return true;
  }
  if (name == "IZOMBIE" || name == "ICOLLRESP" || name == "ICONTACTRESP" || name == "IREQLOCAL") {
    long i = pickItem();
    in.u(i);
    CHmsItem *it = G_items[i];
    if (name == "IZOMBIE") res.b(it->IsZombieCorpus() != 0);
    else if (name == "ICOLLRESP") res.u(it->CollisionGroupForCollisionResponse());
    else if (name == "ICONTACTRESP") res.u(it->ContactInterestForCollisionResponse());
    else res.b(it->RequestsLocalContactPayloadForCollisionResponse() != 0);
    return true;
  }
  if (name == "IFIRSTDYNA") {
    long i = pickItem();
    in.u(i);
    CHmsDyna *d = G_items[i]->FirstDyna();
    res.b(d != nullptr);
    if (d) encDyna(res, *d);
    return true;
  }
  // Corpus methods.
  if (name == "CSETLOC" || name == "CSETTRANS" || name == "CROTATE" || name == "CREFRESH" ||
      name == "COWNER" || name == "CEXCL" || name == "CNOTIFY" || name == "CDETACH") {
    long c = pickCorpus();
    CHmsCorpus *cp = G_corpus[c];
    in.u(c);
    if (name == "CSETLOC") { GmIso4 t = riso(); in.iso(t); cp->SetLocation(t); }
    else if (name == "CSETTRANS") { GmVec3 t = rv(); in.v3(t); cp->SetTranslation(t); }
    else if (name == "CROTATE") { GmMat3 m = rrot(); in.m3(m); cp->RotateOf(m); }
    else if (name == "CREFRESH") cp->RefreshFromSolid();
    else if (name == "COWNER") { float dt = rdt(); in.f(dt); cp->ComputeOwnerForces(dt); }
    else if (name == "CEXCL") { if (!cp->item) return false; res.b(cp->IsExcludedFromInitialForcePass() != 0); }
    else if (name == "CNOTIFY") { if (!cp->item) return false; cp->NotifyOwnerAfterContacts(); }
    else cp->DetachFromWorld();
    return true;
  }
  if (name == "CWATER" || name == "CZWATER") {
    long c = pickCorpus();
    CHmsCorpus *cp = G_corpus[c];
    in.u(c);
    G_rootPresent = (int)(rng() % 4 != 0);
    in.u((uint64_t)G_rootPresent);
    size_t n = rng() % 4;
    in.u(n);
    G_water.clear();
    G_boxes.clear();
    for (size_t k = 0; k < n; ++k) {
      WaterCand w{};
      w.shaderPresent = rng() % 5 != 0;
      w.treePresent = rng() % 5 != 0;
      w.visualPresent = rng() % 5 != 0;
      w.flags = rng() % 2 ? (0x00800000u | (uint32_t)(rng() & 0x003fffffu)) : (uint32_t)rng();
      w.hasBitmap = rng() % 3 != 0;
      w.treeToRoot = riso();
      w.boundingCenterY = rf();
      G_water.push_back(w);
      GmBoxAligned box{};
      box.center.y = w.boundingCenterY;
      G_boxes.push_back(box);
      in.u((uint64_t)w.shaderPresent); in.u((uint64_t)w.treePresent); in.u((uint64_t)w.visualPresent);
      in.u(w.flags); in.u((uint64_t)w.hasBitmap); in.iso(w.treeToRoot); in.f(w.boundingCenterY);
    }
    G_waterIdx = 0;
    if (name == "CWATER") {
      GmVec4 plane{rf(), rf(), rf(), rf()};
      in.v4(plane);
      int r = cp->WaterGetPlaneEqInZone(plane);
      res.u((uint64_t)r);
      res.v4(plane);
    } else {
      Zone_UpdateWaterHeights(cp);
    }
    G_rootPresent = 0;
    return true;
  }
  if (name == "ZRESET") {
    long z = (long)(rng() % G_zdyn.size());
    float lin = rf(), ang = rf();
    in.u(z); in.f(lin); in.f(ang);
    G_zdyn[z]->ResetForceFields(lin, ang);
    return true;
  }
  if (name == "ZCOMPUTE") {
    long z = (long)(rng() % G_zdyn.size());
    long c = pickCorpus();
    if (!G_corpus[c]->item) return false;
    float dt = rdt();
    in.u(z); in.u(c); in.f(dt);
    G_zdyn[z]->ComputeCorpusForces(G_corpus[c], dt);
    return true;
  }
  // Force fields.
  if (name == "FCTOR_BASE" || name == "FCTOR_UNI" || name == "FCTOR_BALL") {
    if (name == "FCTOR_BASE") {
      CHmsForceField f;
      encField(res, &f, 0);
    } else if (name == "FCTOR_UNI") {
      CHmsForceFieldUniform f;
      encField(res, &f, 1);
    } else {
      CHmsForceFieldBall f;
      encField(res, &f, 2);
    }
    return true;
  }
  if (name == "FSETZONE" || name == "FOWNER" || name == "FDTOR" || name == "FGETVALUE" ||
      name == "FUNICONFIG" || name == "FBALLCONFIG" || name == "FBALLBOUNDS") {
    if (G_fields.empty()) return false;
    long f = (long)(rng() % G_fields.size());
    if (rng() % 2 == 0) {
      std::vector<long> cand;
      for (size_t k = 0; k < G_fields.size(); ++k)
        if (G_fields[k]->zone_ != nullptr || G_fieldKind[k] == 2) cand.push_back((long)k);
      if (!cand.empty()) f = cand[rng() % cand.size()];
    }
    int kind = G_fieldKind[f];
    if ((name == "FUNICONFIG") && kind != 1) return false;
    if ((name == "FBALLCONFIG" || name == "FBALLBOUNDS") && kind != 2) return false;
    in.u(f);
    CHmsForceField *fp = G_fields[f];
    if (name == "FSETZONE") {
      long z = optOf(G_zones.size(), 20);
      GmIso4 loc = riso();
      in.optId(z); in.iso(loc);
      fp->SetZone(z < 0 ? nullptr : G_zones[z], loc);
    } else if (name == "FOWNER") {
      res.optId(idxOf(G_zones, fp->OwningZone()));
    } else if (name == "FDTOR") {
      fp->~CHmsForceField();
    } else if (name == "FGETVALUE") {
      GmVec3 pos = rv();
      if (kind == 2 && rng() % 3 == 0) pos = static_cast<CHmsForceFieldBall *>(fp)->center;
      in.v3(pos);
      GmVec3 out = rv();
      int r = fp->GetValue(pos, out);
      res.b(r != 0);
      if (r) res.v3(out);
    } else if (name == "FUNICONFIG") {
      bool hv = rng() % 3 != 0;
      GmVec3 v = rv();
      in.u(hv); in.v3(v);
      static_cast<CHmsForceFieldUniform *>(fp)->Configure(hv, v);
    } else if (name == "FBALLCONFIG") {
      GmVec3 c = rv();
      float r = rf(), s = rf();
      in.v3(c); in.f(r); in.f(s);
      static_cast<CHmsForceFieldBall *>(fp)->Configure(c, r, s);
    } else {
      static_cast<CHmsForceFieldBall *>(fp)->ComputeBoundingBox();
    }
    return true;
  }
  // Registry: a store over the heap's corpora.
  if (name == "RCLEAR" || name == "RCHANGE" || name == "RADD" || name == "RFIND" ||
      name == "RREMOVE" || name == "RFIRST") {
    CHmsCorpusCategoryStore s;
    std::vector<size_t> ids(G_corpus.size());
    for (size_t k = 0; k < ids.size(); ++k) ids[k] = k;
    std::shuffle(ids.begin(), ids.end(), rng);
    size_t used = rng() % (ids.size() + 1);
    for (size_t k = 0; k < used; ++k) {
      size_t cat = rng() % 5;
      s.categories_[cat].push_back(G_corpus[ids[k]]);
    }
    encStore(in, s);
    if (name == "RCLEAR") {
      s.Clear();
      encStore(res, s);
    } else if (name == "RCHANGE") {
      std::vector<std::pair<size_t, size_t>> els;
      for (size_t c = 0; c < 5; ++c)
        for (size_t k = 0; k < s.categories_[c].size(); ++k) els.push_back({c, k});
      if (els.empty()) return false;
      auto e = els[rng() % els.size()];
      uint64_t target = rng() % 5;
      in.u(e.first); in.u(e.second); in.u(target);
      auto m = s.ChangeCategory(CHmsCorpusCategoryStore::Membership{(EHmsCorpusCat)e.first, (unsigned long)e.second},
                                (EHmsCorpusCat)target);
      encStore(res, s);
      res.u((uint64_t)m.category); res.u((uint64_t)m.index);
    } else if (name == "RADD") {
      uint64_t cat = rng() % 5;
      size_t corpus = rng() % G_corpus.size();
      in.u(corpus); in.u(cat);
      auto m = s.Add(*G_corpus[corpus], (EHmsCorpusCat)cat);
      encStore(res, s);
      res.u((uint64_t)m.category); res.u((uint64_t)m.index);
    } else if (name == "RFIND") {
      size_t corpus = rng() % G_corpus.size();
      in.u(corpus);
      auto m = s.Find(*G_corpus[corpus]);
      res.b(m.has_value());
      if (m) { res.u((uint64_t)m->category); res.u((uint64_t)m->index); }
    } else if (name == "RREMOVE") {
      size_t corpus = rng() % G_corpus.size();
      in.u(corpus);
      bool r = s.Remove(*G_corpus[corpus]);
      encStore(res, s);
      res.b(r);
    } else if (name == "RFIRST") {
      res.optId(idxOf(G_corpus, s.FirstOrNull()));
    } else {
      return false;
    }
    return true;
  }
  if (name == "RCORPUSID") {
    uint32_t v = (uint32_t)(rng() % 3 == 0 ? 0 : rng());
    in.u(v);
    CHmsCorpusId id = CHmsCorpusId::FromValue(v);
    res.u(id.Value());
    res.b(id.IsAssigned());
    res.u(CHmsCorpusId::FromRegistrationOrder(v).Value());
    return true;
  }
  if (name == "PCTOR") {
    CHmsSoundSource *s = new CHmsSoundSource();
    res.optId(-1);
    res.f(s->volume); res.f(s->pitch); res.f(s->pan); res.b(s->playing);
    return true;
  }
  if (name == "PRESET") {
    CHmsSoundSource *s = new CHmsSoundSource();
    s->volume = rf(); s->pitch = rf(); s->pan = rf(); s->playing = rng() % 2;
    in.f(s->volume); in.f(s->pitch); in.f(s->pan); in.b(s->playing);
    s->ResetSoundParams();
    res.optId(-1);
    res.f(s->volume); res.f(s->pitch); res.f(s->pan); res.b(s->playing);
    return true;
  }
  if (name == "PHANDLER" || name == "PSIDE") {
    CHmsItem::SHmsCollisionGroupPair p{};
    static const uint32_t groups[] = {0, 3, 4, 7};
    p.groupA = groups[rng() % 4];
    p.groupB = groups[rng() % 4];
    p.solveImpulse = rng() % 2;
    p.contactHandlerForGroupA = rng() % 2;
    p.contactHandlerForGroupB = rng() % 2;
    in.u(p.groupA); in.u(p.groupB); in.b(p.solveImpulse);
    in.b(p.contactHandlerForGroupA); in.b(p.contactHandlerForGroupB);
    if (name == "PHANDLER") {
      uint64_t side = rng() % 2;
      in.u(side);
      res.b(p.ContactHandlerEnabledForResponse((CHmsCollisionContactSide)side));
    } else {
      uint32_t g = groups[rng() % 4];
      in.u(g);
      res.u((uint64_t)p.ContactSideForCollisionResponse(g));
    }
    return true;
  }
  if (name == "POPP") {
    uint64_t side = rng() % 2;
    in.u(side);
    res.u((uint64_t)CHmsItem::SHmsCollisionGroupPair::OppositeContactSideForCollisionResponse((CHmsCollisionContactSide)side));
    return true;
  }
  std::fprintf(stderr, "unknown case %s\n", name.c_str());
  std::exit(2);
}

static const char *kCases[] = {
    "ICTOR", "IDTOR", "ICALLBACKSET", "ICALLBACKGET", "IRUNCOMPUTE", "IRUNAFTER", "IWANTSABSORB",
    "IRUNABSORB", "ISETCONTACT", "ISETCOLLSTATIC", "ISETKINEMATIC", "ISETFORCEPOINT",
    "ISETVISIONSTATIC", "ISETSHADOWCASTER", "ISETSHADOWRECV", "ISETSHADOWFAKE", "ISETLENSFLARE",
    "ISETOCCLUDER", "ISETCOUNTSHADOW", "ISETCOLLGROUP", "ISETDYNTYPE", "ISETBACKGROUND",
    "ISETLIGHTEMITTER", "IVISIBLEID", "IGETCORPUSCAT", "IUPDATECAT", "ISETSOLID", "ISOLID",
    "IREFRESHSOLID", "ICORPUSAT", "ICORPUSCOUNT", "IHASPORTALS", "IGETCORPUS", "IGETCORPUSINDEX",
    "ISETLOCATION", "IGETZONE", "IGETLINEAR", "IGETANGULAR", "IGETFORCE", "ISETLINEAR",
    "ISETANGULAR", "ISETFORCE", "ISETTORQUE", "IADDFORCE", "IADDTORQUE", "IADDFORCEPT",
    "IADDIMPULSEPT", "IADDIMPULSE", "ISETPROPS", "IGETPROPS", "IAPPLYDEFAULTS", "ISETOWNER",
    "IGETOWNER", "IADDCORPUS", "IREMOVECORPUS", "IZOMBIE", "ICOLLRESP", "ICONTACTRESP", "IREQLOCAL",
    "IFIRSTDYNA", "CSETLOC", "CSETTRANS", "CROTATE", "CREFRESH", "COWNER", "CEXCL", "CNOTIFY",
    "CDETACH", "CWATER", "CZWATER", "ZRESET", "ZCOMPUTE", "FCTOR_BASE", "FCTOR_UNI", "FCTOR_BALL",
    "FSETZONE", "FOWNER", "FDTOR", "FGETVALUE", "FUNICONFIG", "FBALLCONFIG", "FBALLBOUNDS",
    "RCLEAR", "RCHANGE", "RADD", "RFIND", "RREMOVE", "RFIRST", "RCORPUSID", "PCTOR", "PRESET",
    "PHANDLER", "PSIDE", "POPP"};

int main(int argc, char **argv) {
  long total = argc > 1 ? std::atol(argv[1]) : 2000;
  if (argc > 2) rng.seed((uint64_t)std::atoll(argv[2]));
  const size_t nCases = sizeof(kCases) / sizeof(kCases[0]);
  long emitted = 0;
  for (long n = 0; emitted < total; ++n) {
    const std::string name = kCases[(size_t)n % nCases];
    // Heap sizes: at least one item and one corpus; zones, fields, callbacks and solids are optional.
    buildHeap(1 + rng() % 3, 1 + rng() % 4, 1 + rng() % 2, rng() % 4, rng() % 4, rng() % 3);
    Enc in;
    encWorld(in, false);
    G_trace.clear();
    Enc res;
    if (!doCase(name, in, res)) continue;
    Enc out;
    encWorld(out, true);
    out.append(res.w);
    std::printf("%s", name.c_str());
    for (uint64_t x : in.w) std::printf(" %llx", (unsigned long long)x);
    std::printf(" ;");
    for (uint64_t x : out.w) std::printf(" %llx", (unsigned long long)x);
    std::printf("\n");
    ++emitted;
  }
  return 0;
}
