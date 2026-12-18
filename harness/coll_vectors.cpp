// Differential vectors for the collision module: engine/physics/collision/*.cpp and
// engine/physics/world/{physics_step,hms_zone_element,hms_zone_lifecycle,hms_zone_registration}.cpp.
//
// The module sources are #included below, so the real code runs (private and protected members are
// public in this generator only). Dependency sources (dynamics, geometry, core math, command buffer)
// are linked as separate objects, and harness/coll_stubs.cpp supplies the out-of-scope definitions.
//
// Each line: <name> <input words...> ; <output words...>   (hex unsigned integers; floats as bits)
// Input words: the whole collision heap (encWorld, trace empty), then the case arguments.
// Output words: the whole heap after the call (encWorld with the trace), then the results.
// Every section is written even when empty, so the Lean reader is uniform. See Tests/CollVectors.lean.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <new>
#include <optional>
#include <random>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>
#include <limits>

#define private public
#define protected public
#include "engine/core/binary32_math.h"
#include "engine/core/cmw_nod.h"
#include "engine/core/gm_types.h"
#include "engine/core/mw_cmd_buffer_core.h"
#include "engine/physics/collision/gm_collision_buffer.h"
#include "engine/physics/collision/hms_collision.h"
#include "engine/physics/collision/hms_collision_manager.h"
#include "engine/physics/collision/hms_collision_types.h"
#include "engine/physics/collision/collision_pair_schedule.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/physics/dynamics/hms_dyna.h"
#include "engine/physics/dynamics/hms_item.h"
#include "engine/physics/dynamics/hms_force_field.h"
#include "engine/physics/geometry/geometry_helpers.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/gmsurf_collision.h"
#include "engine/physics/geometry/physics_tolerances.h"
#include "engine/physics/geometry/plug_surface.h"
#include "engine/physics/world/hms_zone.h"
#include "engine/rendering/plug_tree.h"
#include "engine/scene/plug_solid.h"
#include "engine/game/surface_material.h"

// The module sources under test (one translation unit, so their file-local helpers are reachable).
#include "engine/physics/collision/collision_body_geometry.cpp"
#include "engine/physics/collision/collision_buffer.cpp"
#include "engine/physics/collision/collision_contact_payload.cpp"
#include "engine/physics/collision/collision_contact_routing.cpp"
#include "engine/physics/collision/collision_detection.cpp"
#include "engine/physics/collision/collision_groups.cpp"
#include "engine/physics/collision/collision_response.cpp"
#include "engine/physics/collision/collision_sorting.cpp"
#include "engine/physics/collision/collision_zone.cpp"
#include "engine/physics/collision/solve_impulse.cpp"
#include "engine/physics/world/hms_zone_element.cpp"
#include "engine/physics/world/hms_zone_lifecycle.cpp"
#include "engine/physics/world/hms_zone_registration.cpp"
#include "engine/physics/world/physics_step.cpp"
#undef protected
#undef private

using Words = std::vector<uint64_t>;

// ---- heap tables -------------------------------------------------------------------------------
// Objects are leaked on purpose: every case builds a fresh scene and the process is short-lived.
struct Heap {
  std::vector<CHmsItem *> items;
  std::vector<CHmsCorpus *> corpuses;
  std::vector<CHmsZoneDynamic *> zones;             // dynamic zones (the zones of this heap)
  std::vector<CPlugSolid *> solids;
  std::vector<CPlugTree *> trees;
  std::vector<CHmsCollisionManager::SZone *> collZones;
  std::vector<CHmsCollisionBuffer *> extraBuffers;  // buffers the test drives directly
  std::vector<CHmsForceField *> fields;             // force fields (kinds below)
  std::vector<int> fieldKinds;                      // 0 base, 1 uniform, 2 ball
  std::vector<CHmsItem::CCallback *> callbacks;
  std::vector<int> callbackKinds;                   // GetType() as in harness/coll_vectors.cpp: 0..3
  std::vector<Words> trace;
  std::vector<Words> snaps;                        // observer snapshots (see SnapObserver)
};
static Heap H;
static std::vector<CHmsCollisionBuffer *> G_buffers;  // registry: index = buffer id (creation order)
// Destroyed objects: their slot is written as the marker word (their memory is gone).
static long G_markZone = -1, G_markColl = -1;
static const uint64_t kMarker = 0xDEADBEEFu;

template <class T>
static long idxOf(const std::vector<T *> &v, const void *p) {
  for (size_t k = 0; k < v.size(); ++k)
    if ((const void *)v[k] == p) return (long)k;
  return -1;
}
static long treeId(const CPlugTree *t) { return t ? idxOf(H.trees, t) : -1; }
static long corpusId(const CHmsCorpus *c) { return c ? idxOf(H.corpuses, c) : -1; }
static long itemId(const CHmsItem *i) { return i ? idxOf(H.items, i) : -1; }
static long zoneId(const CHmsZoneDynamic *z) { return z ? idxOf(H.zones, z) : -1; }
static long fieldId(const CHmsForceField *f) { return f ? idxOf(H.fields, f) : -1; }
static long zoneIdBase(const CHmsZone *z) {
  for (size_t k = 0; k < H.zones.size(); ++k)
    if ((const CHmsZone *)H.zones[k] == z) return (long)k;
  return -1;
}
static long collZoneId(const CHmsCollisionManager::SZone *z) { return z ? idxOf(H.collZones, z) : -1; }
static long solidId(const CPlugSolid *s) { return s ? idxOf(H.solids, s) : -1; }
static long cbId(const CHmsItem::CCallback *c) { return c ? idxOf(H.callbacks, c) : -1; }
static long bufferId(const CHmsCollisionBuffer *b) { return b ? idxOf(G_buffers, b) : -1; }
static long pairId(const CHmsItem::SHmsCollisionGroupPair *p) {
  // Index into the default table (k_defaultCollisionGroupPairs), or -1.
  if (!p) return -1;
  u32 count = 0;
  const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
  for (u32 k = 0; k < count; ++k)
    if (p == &table[k]) return (long)k;
  return -1;
}

static uint32_t fbits(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }

// ---- encoding -----------------------------------------------------------------------------------
struct Enc {
  Words w;
  // A heap id that is missing from its registry is encoded as -1: never a valid word here.
  void u(uint64_t x) { if (x == UINT64_MAX) std::abort(); w.push_back(x); }
  void f(float x) { w.push_back(fbits(x)); }
  void b(bool x) { w.push_back(x ? 1 : 0); }
  void v3(const GmVec3 &a) { f(a.x); f(a.y); f(a.z); }
  void v4(const GmVec4 &a) { f(a.x); f(a.y); f(a.z); f(a.w); }
  void v2(const GmVec2 &a) { f(a.x); f(a.y); }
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

// Mesh and surface payloads: the layout of Tests/Geom2Vectors.lean (wTri, wCell, wMesh, wSurf).
static void encGmSurf(Enc &e, const GmSurf *s) {
  if (auto p = dynamic_cast<const GmSurfSphere *>(s)) {
    e.u(0); e.u(s->material.Index()); e.f(p->radius);
  } else if (auto p = dynamic_cast<const GmSurfEllipsoid *>(s)) {
    e.u(1); e.u(s->material.Index()); e.v3(p->radii);
  } else if (auto p = dynamic_cast<const GmSurfBox *>(s)) {
    e.u(2); e.u(s->material.Index()); e.v3(p->center); e.v3(p->halfExtents);
  } else if (auto p = dynamic_cast<const GmSurfPolygon *>(s)) {
    e.u(3); e.u(s->material.Index());
    e.u(p->vertexCount);
    for (int i = 0; i < 4; i++) e.v3(p->vertices[i]);
    e.v3(p->normal);
    e.b(p->backSide);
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
      e.u(c.SubtreeEntryCount());
      e.box(c.Bounds());
      e.b(c.ContainsTriangle());
      e.u(c.ContainsTriangle() ? c.TriangleIndex() : 0u);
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
  e.v3(c.separation);
  e.v3(c.impulseNormal);
  e.v3(c.contactPoint);
  e.u(c.localMaterialA.Index());
  e.u(c.localMaterialB.Index());
  e.u((uint32_t)c.materialA);
  e.u((uint32_t)c.materialB);
  e.b(c.sphereMergePrimary);
  e.v3(c.extraNegated);
  e.opt(corpusId(c.CorpusA()));
  e.opt(treeId(c.TreeA()));
  e.opt(corpusId(c.CorpusB()));
  e.opt(treeId(c.TreeB()));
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

// Contact id of a sphere contact: its position in the owned-contact list of its zone (-1 if none).
static long ownedPos(const SHmsSphereBufferContact *c) {
  for (auto *cz : H.collZones)
    for (size_t k = 0; k < cz->ownedSphereContacts.size(); ++k)
      if (cz->ownedSphereContacts[k].contact.get() == c) return (long)k;
  return -1;
}

static void encCollZone(Enc &e, const CHmsCollisionManager::SZone &cz) {
  for (u32 g = 0; g < CHmsCollisionManager_GroupCount; ++g) {
    const CHmsCollisionManager::SGroup &gr = cz.groups[g];
    std::vector<long> all;
    for (CHmsCorpus *c : gr.allCorpuses) all.push_back(corpusId(c));
    e.list(all);
    e.u(gr.movingCorpuses.size());
    for (const auto &m : gr.movingCorpuses) {
      e.u((uint64_t)corpusId(m.corpus));
      e.f(m.linearSpeedSquared);
    }
    e.u(gr.againstGroups.size());
    for (const auto &ag : gr.againstGroups) {
      e.opt(groupIndexOf(&cz, ag.targetGroup));
      e.opt(pairId(ag.collisionGroupPair));
      e.u(ag.collisionSchedule.pairs_.size());
      for (const auto &p : ag.collisionSchedule.pairs_) {
        e.u((uint64_t)corpusId(p.source));
        e.u((uint64_t)corpusId(p.target));
        e.b(p.enabled);
      }
    }
    e.u(gr.staticTrees.GetCount());
    for (u32 k = 0; k < gr.staticTrees.GetCount(); ++k) encCell(e, gr.staticTrees[k]);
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
  const CSceneVehicleWaterZone &wz = cz.waterZone;
  e.b(wz.enabled);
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
  e.opt(-1);  // sceneMobilOwner: not part of the collision heap
  e.opt(cbId(it->computeForcesCallback));
  e.opt(cbId(it->afterContactsCallback));
  e.opt(cbId(it->absorbContactCallback));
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

// Force field: zone (base pointer), kind, payload (the layout of Tests/CollVectors.lean oField).
static void encField(Enc &e, const CHmsForceField *f, int kind) {
  e.opt(zoneIdBase(f->zone_));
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
    e.box(b->bounds);
  }
}

// Whole collision heap. Sections are always written (empty when unused), in this order:
// items, corpuses, zones, solids (physical parameters), solid trees, trees, collision zones,
// buffers, callback kinds, trace (output only).
// Sphere contacts created by the modules during a call get the next buffer ids, in creation order
// (the owned-contact list of each zone is append-only), as the Lean port appends them.
static void registerSphereContacts() {
  for (auto *cz : H.collZones)
    for (const auto &o : cz->ownedSphereContacts)
      if (bufferId(o.contact.get()) < 0) G_buffers.push_back(o.contact.get());
}

static void encWorld(Enc &e, bool withTrace) {
  registerSphereContacts();
  e.u(H.items.size());
  for (CHmsItem *it : H.items) encItem(e, it);
  e.u(H.corpuses.size());
  for (CHmsCorpus *c : H.corpuses) encCorpus(e, c);
  e.u(H.zones.size());
  for (size_t k = 0; k < H.zones.size(); ++k) {
    if ((long)k == G_markZone) e.u(kMarker); else encZone(e, H.zones[k]);
  }
  e.u(H.fields.size());
  for (size_t k = 0; k < H.fields.size(); ++k) encField(e, H.fields[k], H.fieldKinds[k]);
  e.u(H.solids.size());
  for (CPlugSolid *s : H.solids) {
    const CPlugPhysicalParameters &p = s->Physical().Parameters();
    e.f(p.mass);
    e.m3(p.impulseInertia);
    e.f(p.linearFluidFriction);
    e.f(p.physicalResponseCoefA);
    e.f(p.physicalResponseCoefB);
    e.f(p.vehicleContactFeedbackScale);
    e.v3(p.localCenterOfMass);
  }
  e.u(H.solids.size());
  for (CPlugSolid *s : H.solids) e.opt(treeId(s->CollisionTree()));
  e.u(H.trees.size());
  for (CPlugTree *t : H.trees) encTree(e, t);
  e.u(H.collZones.size());
  for (size_t k = 0; k < H.collZones.size(); ++k) {
    if ((long)k == G_markColl) e.u(kMarker); else encCollZone(e, *H.collZones[k]);
  }
  e.u(G_buffers.size());
  for (CHmsCollisionBuffer *b : G_buffers) encBuffer(e, *b);
  e.u(H.callbackKinds.size());
  for (int k : H.callbackKinds) e.u((uint64_t)k);
  if (withTrace) {
    e.u(H.trace.size());
    for (const Words &ev : H.trace) for (uint64_t x : ev) e.u(x);
    e.u(H.snaps.size());
    for (const Words &sn : H.snaps) for (uint64_t x : sn) e.u(x);
  }
}

static void encSchedule(Enc &e, const CollisionPairSchedule &sched) {
  e.u(sched.pairs_.size());
  for (const auto &p : sched.pairs_) {
    e.u((uint64_t)corpusId(p.source));
    e.u((uint64_t)corpusId(p.target));
    e.b(p.enabled);
  }
}

// ---- random inputs -----------------------------------------------------------------------------
static std::mt19937_64 rng(20261217);
static double U(double a, double b) { std::uniform_real_distribution<double> d(a, b); return d(rng); }
static float rf() {
  switch (rng() % 10) {
    case 0: return 0.0f;
    case 1: return -0.0f;
    case 2: return (float)U(-1e-3, 1e-3);
    case 3: return (float)U(-1000, 1000);
    default: return (float)U(-2, 2);
  }
}
static GmVec3 rv() { return {rf(), rf(), rf()}; }
static GmVec3 rvs(float s) { return {(float)U(-s, s), (float)U(-s, s), (float)U(-s, s)}; }
static GmQuat runitq() {
  GmQuat q{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)};
  float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (l < 1e-3f) return {1, 0, 0, 0};
  return {q.w / l, q.x / l, q.y / l, q.z / l};
}
static GmMat3 matq(const GmQuat &q) { GmMat3 m; m.Set(q); return m; }
static GmMat3 rrot() { return matq(runitq()); }
static GmIso4 riso(float s) {
  GmIso4 t;
  t.rotation = rrot();
  if (rng() % 4 == 0) t.rotation.SetIdentity();
  t.translation = rvs(s);
  return t;
}
static GmLocalMaterialIndex lmat() { return GmLocalMaterialIndex::FromIndex((uint16_t)(rng() % 5)); }
static EPlugSurfaceMaterialId rmatId() { return (EPlugSurfaceMaterialId)(rng() % 31); }
static GmVec3 runit() {
  GmVec3 v{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)};
  float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  if (l < 1e-3f) return {0, 1, 0};
  return {v.x / l, v.y / l, v.z / l};
}

// Surface factories (the shapes of Tests/Geom2Vectors.lean: sphere, ellipsoid, box, polygon, meshes).
static GmSurfMesh *mkStripMesh(int nx, int ny, float cell) {
  std::vector<GmVec3> verts;
  float slope = (float)U(-0.6, 0.6);
  for (int j = 0; j <= ny; j++)
    for (int i = 0; i <= nx; i++)
      verts.push_back({i * cell, slope * i * cell + (float)U(-0.02, 0.02), j * cell});
  std::vector<GmSurfMeshTriangle> tris;
  auto vid = [&](int i, int j) { return (uint32_t)(j * (nx + 1) + i); };
  for (int j = 0; j < ny; j++)
    for (int i = 0; i < nx; i++) {
      GmSurfMeshTriangle a, b;
      a.vertexIndex = {vid(i, j), vid(i + 1, j), vid(i, j + 1)};
      b.vertexIndex = {vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)};
      a.material = lmat(); b.material = lmat();
      tris.push_back(a); tris.push_back(b);
    }
  GmSurfMesh *m = new GmSurfMesh();
  m->SetGeometry(verts, tris, {}, GmSurfMesh::PlaneSource::Generated);
  return m;
}
static GmSurfMesh *mkBoxesMesh() {
  std::vector<GmVec3> verts;
  std::vector<GmSurfMeshTriangle> tris;
  int boxes = 1 + (int)(rng() % 3);
  for (int b = 0; b < boxes; b++) {
    GmVec3 c = rvs(1.0f);
    float h = (float)U(0.2, 0.8);
    uint32_t base = (uint32_t)verts.size();
    for (int k = 0; k < 8; k++)
      verts.push_back({c.x + ((k & 1) ? h : -h), c.y + ((k & 2) ? h : -h), c.z + ((k & 4) ? h : -h)});
    const int faces[12][3] = {{0,2,1},{1,2,3},{4,5,6},{5,7,6},{0,1,4},{1,5,4},
                              {2,6,3},{3,6,7},{0,4,2},{2,4,6},{1,3,5},{3,7,5}};
    for (auto &f : faces) {
      GmSurfMeshTriangle t;
      t.vertexIndex = {base + f[0], base + f[1], base + f[2]};
      t.material = lmat();
      tris.push_back(t);
    }
  }
  GmSurfMesh *m = new GmSurfMesh();
  m->SetGeometry(verts, tris, {}, GmSurfMesh::PlaneSource::Generated);
  return m;
}
static GmSurfPolygon *mkPolygon(int count, float scale) {
  GmSurfPolygon *p = new GmSurfPolygon((uint8_t)count);
  GmVec3 c = rvs(0.5f);
  GmVec3 e1 = runit();
  GmVec3 e2 = {e1.y, -e1.x, 0.0f};
  if (std::sqrt(e2.x * e2.x + e2.y * e2.y) < 1e-3f) e2 = {0, e1.z, -e1.y};
  float l2 = std::sqrt(e2.x * e2.x + e2.y * e2.y + e2.z * e2.z);
  e2 = {e2.x / l2, e2.y / l2, e2.z / l2};
  double phase = U(0, 6.28);
  for (int k = 0; k < count; k++) {
    double a = phase + 6.283185307 * k / count + U(-0.2, 0.2);
    double r = scale * U(0.6, 1.0);
    p->vertices[k] = {c.x + (float)(r * (std::cos(a) * e1.x + std::sin(a) * e2.x)),
                      c.y + (float)(r * (std::cos(a) * e1.y + std::sin(a) * e2.y)),
                      c.z + (float)(r * (std::cos(a) * e1.z + std::sin(a) * e2.z))};
  }
  for (int k = count; k < 4; k++) p->vertices[k] = rvs(1.0f);
  p->backSide = (rng() % 3) == 0;
  p->material = lmat();
  p->ComputeNormalFromVertices();
  return p;
}
// Kind 0 sphere, 1 ellipsoid, 2 box, 3 polygon, 4 strip mesh, 5 boxes mesh.
static std::unique_ptr<GmSurf> mkSurf(int kind) {
  switch (kind) {
    case 0: {
      auto *s = new GmSurfSphere();
      s->radius = (float)U(0.1, 1.2);
      s->material = lmat();
      return std::unique_ptr<GmSurf>(s);
    }
    case 1: {
      auto *s = new GmSurfEllipsoid();
      s->radii = {(float)U(0.1, 1.2), (float)U(0.1, 1.2), (float)U(0.1, 1.2)};
      s->material = lmat();
      return std::unique_ptr<GmSurf>(s);
    }
    case 2: {
      auto *s = new GmSurfBox();
      s->center = rvs(0.5f);
      s->halfExtents = {(float)U(0.1, 1.2), (float)U(0.1, 1.2), (float)U(0.1, 1.2)};
      s->material = lmat();
      return std::unique_ptr<GmSurf>(s);
    }
    case 3: return std::unique_ptr<GmSurf>(mkPolygon(3 + (int)(rng() % 2), (float)U(0.2, 1.5)));
    case 4: return std::unique_ptr<GmSurf>(mkStripMesh(2 + rng() % 3, 1 + rng() % 3, (float)U(0.4, 1.0)));
    default: return std::unique_ptr<GmSurf>(mkBoxesMesh());
  }
}

// ---- world construction ------------------------------------------------------------------------
static void resetHeap() {
  H = Heap();
  G_buffers.clear();
  G_markZone = -1;
  G_markColl = -1;
}

// Adds a buffer object to the registry (the id is its position). Returns the object.
static CHmsCollisionBuffer *newBuffer() {
  auto *b = new CHmsCollisionBuffer();
  G_buffers.push_back(b);
  return b;
}

// ---- external callbacks (mocks, logged to the trace) -----------------------------------------------
// The item callbacks are user code. Their effect is the trace event only (no contact change), the
// Lean model of the same convention (Dynamics/Item.lean and Collision/Contacts.lean).
struct CbCompute : CHmsItem::CCallbackComputeForces {
  long id = 0;
  void ComputeForces(CHmsItem *item, float dt) override {
    H.trace.push_back({9, (uint64_t)id, (uint64_t)itemId(item), fbits(dt)});
  }
};
struct CbAfter : CHmsItem::CCallbackAfterContacts {
  long id = 0;
  void AfterContacts(CHmsItem *item) override { H.trace.push_back({10, (uint64_t)id, (uint64_t)itemId(item)}); }
};
struct CbAbsorb : CHmsItem::CCallbackAbsorbContact {
  long id = 0;
  void AbsorbContact(CHmsItem *item, CHmsPhysicalContact &contact) override {
    (void)contact;
    H.trace.push_back({11, (uint64_t)id, (uint64_t)itemId(item), 0});
  }
};
struct CbOther : CHmsItem::CCallback {
  CHmsItem::ECallback GetType(void) const override { return CHmsItem::ECallback_Count; }
};

// Substep observer: records the heap (encWorld without trace) at each call, in call order.
// Snapshot layout: before (1/0), corpus id, dt bits, word count, the words.
struct SnapObserver : CHmsCollisionSubstepObserver {
  void record(uint64_t before, CHmsCorpus &corpus, float dt) {
    Enc e;
    encWorld(e, false);
    Words snap = {before, (uint64_t)corpusId(&corpus), fbits(dt), (uint64_t)e.w.size()};
    snap.insert(snap.end(), e.w.begin(), e.w.end());
    H.snaps.push_back(snap);
  }
  void BeforeCollisionSubstep(CHmsCorpus &corpus, float dt) override { record(1, corpus, dt); }
  void AfterCollisionSubstep(CHmsCorpus &corpus, float dt) override { record(0, corpus, dt); }
};

// ---- scene construction -----------------------------------------------------------------------
static CHmsItem::Properties randProps(bool isStatic, uint32_t group) {
  CHmsItem::Properties p;
  p.collisionGroup = (CHmsItem::ECollisionGroup)group;
  p.dynamicType = (CHmsItem::EDynamicType)(rng() % 3);
  p.collisionStatic = isStatic;
  p.contactInterest = (CHmsItem::EContactInterest)(rng() % 4);  // > 1 requests the local payload
  p.lightEmitter = rng() % 4 == 0;
  p.zombie = !isStatic && rng() % 6 == 0;
  p.active = true;
  p.forcePointDynamicCollisionResponse = rng() % 4 == 0;
  p.kinematicOnly = rng() % 6 == 0;
  return p;
}

static CHmsDyna *randDyna() {
  CHmsDyna *d = new CHmsDyna();
  d->dynaParams.mass = (float)(0.5 + U(0, 20));
  d->dynaParams.bodyInertiaLike = rrot();
  d->dynaParams.linearDampingScale = (float)U(0.0, 1.0);
  d->dynaParams.angularDampingScale = (float)U(0.0, 1.0);
  d->dynaParams.maxStepDistance = (float)U(0.05, 0.5);
  d->dynaParams.forceScale = 1.0f;
  d->dynaParams.localCenterOfMass = rvs(0.3f);
  auto st = [&]() {
    CHmsDyna::CHmsStateDyna s{};
    GmQuat q = runitq();
    s.rotationQuat = q;
    s.rotation = matq(q);
    s.position = rvs(1.5f);
    s.linearSpeed = rvs(4.0f);
    s.linearCorrectionSpeed = {0, 0, 0};
    s.angularSpeed = rvs(1.0f);
    s.force = rvs(0.5f);
    s.torque = {0, 0, 0};
    s.inverseInertiaWorld = rrot();
    s.tweakedLinearSpeedValid = false;
    s.tweakedLinearSpeed = {0, 0, 0};
    return s;
  };
  d->tempState = st();
  d->writeState = st();
  d->currentState = st();
  d->dynamicType = (CHmsDyna::EDynamicType)(rng() % 3);
  d->isDynamicActive = rng() % 5 != 0;
  d->maxAngularSpeed.reset();
  return d;
}

// Tree with a surface of the given shape; an optional child tree (a second shape, offset).
static CPlugTree *randTree(int kind, bool withChild, GmBoxAligned *boxOut) {
  auto *t = new CPlugTree();
  t->state_.collisionEnabled = rng() % 8 != 0;
  t->state_.usesLocation = rng() % 2 == 0;
  t->localIso = riso(0.4f);
  CPlugSurface *s = new CPlugSurface();
  auto *g = new CPlugSurfaceGeom();
  g->SetGmSurf(mkSurf(kind));
  s->SetGeometry(g);
  s->SetMaterialCount(5);
  for (u32 i = 0; i < 5; ++i) {
    auto *m = new CPlugMaterial();
    m->SetSurfaceMaterialId(rmatId());
    s->SetMaterialAt(i, m);
  }
  t->surface.MwSetNod(s);
  t->box = g->Bounds();
  if (boxOut) *boxOut = t->box;
  H.trees.push_back(t);
  if (withChild) {
    auto *c = new CPlugTree();
    c->state_.collisionEnabled = rng() % 6 != 0;
    c->state_.usesLocation = true;
    c->localIso = riso(0.3f);
    if (rng() % 4 == 0) {  // a group node: no surface (the modules' null-surface branches)
      H.trees.push_back(c);
      t->children.emplace_back(c);
      return t;
    }
    CPlugSurface *cs = new CPlugSurface();
    auto *cg = new CPlugSurfaceGeom();
    cg->SetGmSurf(mkSurf((int)(rng() % 6)));
    cs->SetGeometry(cg);
    cs->SetMaterialCount(5);
    for (u32 i = 0; i < 5; ++i) {
      auto *m = new CPlugMaterial();
      m->SetSurfaceMaterialId(rmatId());
      cs->SetMaterialAt(i, m);
    }
    c->surface.MwSetNod(cs);
    c->box = cg->Bounds();
    H.trees.push_back(c);
    t->children.emplace_back(c);
  }
  return t;
}

// A scene: one collision zone, one dynamic zone, `bodies` moving corpora and `statics` static
// corpora (mesh floors or shapes). Groups are drawn from the five collision groups.
struct SceneSpec {
  int bodies = 2;
  int statics = 1;
  bool children = false;
};

static CHmsCollisionManager *G_manager = nullptr;
static CHmsZoneDynamic *G_zone = nullptr;
static CHmsCollisionManager::SZone *G_cz = nullptr;

static void buildScene(const SceneSpec &spec) {
  resetHeap();
  G_manager = new CHmsCollisionManager();
  G_cz = new CHmsCollisionManager::SZone(0, G_manager);
  H.collZones.push_back(G_cz);
  G_zone = new CHmsZoneDynamic();
  H.zones.push_back(G_zone);
  G_zone->SetCollisionManagerZone(*G_cz);
  // Force fields (uniform, ball or base) attached to the zone, in attach order.
  int nFields = (int)(rng() % 3);
  for (int k = 0; k < nFields; ++k) {
    int kind = (int)(rng() % 3);
    CHmsForceField *f = nullptr;
    if (kind == 0) {
      f = new CHmsForceField();
    } else if (kind == 1) {
      auto *u = new CHmsForceFieldUniform();
      u->hasValue = rng() % 3 != 0;
      u->value = {0.0f, (float)U(-12, -2), 0.0f};
      f = u;
    } else {
      auto *b = new CHmsForceFieldBall();
      b->center = rvs(2.0f);
      b->radius = (float)U(0.3, 3.0);
      b->strength = (float)U(-1, 1);
      b->bounds.center = rvs(2.0f);
      b->bounds.halfExtents = {(float)U(0.5, 3), (float)U(0.5, 3), (float)U(0.5, 3)};
      f = b;
    }
    H.fields.push_back(f);
    H.fieldKinds.push_back(kind);
    G_zone->AddField(f);
  }
  // The zone's own buffer is registered first (id order: extra buffers, then zone buffer).
  G_buffers.push_back(&G_zone->collisionBuffer_);
  // Callback kinds: every item gets a compute callback and an absorb callback.
  std::vector<CHmsCorpus *> corpora;
  auto makeBody = [&](bool isStatic, uint32_t group, int kind) {
    CHmsItem *item = new CHmsItem();
    H.items.push_back(item);
    item->SetProperties(randProps(isStatic, group));
    if (rng() % 5 == 0) item->portals.push_back(nullptr);  // HasPortals(): the portal list is not empty
    CPlugSolid *solid = new CPlugSolid();
    CPlugPhysicalParameters &pp = solid->Physical().Parameters();
    pp.mass = (float)(0.5 + U(0, 10));
    pp.impulseInertia = rrot();
    pp.linearFluidFriction = (float)U(0, 0.5);
    pp.physicalResponseCoefA = (float)U(0, 1);
    pp.physicalResponseCoefB = (float)U(0, 1);
    pp.vehicleContactFeedbackScale = (float)U(0, 1);
    pp.localCenterOfMass = rvs(0.2f);
    H.solids.push_back(solid);
    GmBoxAligned box{};
    CPlugTree *root = randTree(kind, spec.children && rng() % 2 == 0, &box);
    solid->SetTree(root, 0);
    item->SetSolid(solid);
    CHmsCorpus *corpus = new CHmsCorpus();
    H.corpuses.push_back(corpus);
    corpus->SetItem(item);
    corpus->localIso = riso(1.0f);
    corpus->queriedLocation = riso(1.0f);
    // Moving items without a body (dyna == 0) are part of the scenes too.
    if (!isStatic && rng() % 5 != 0) corpus->SetDynamics(randDyna());
    // Callbacks: compute-forces (kind 0) for most bodies, absorb (kind 2) for most items.
    if (rng() % 5 != 0) {
      auto *cc = new CbCompute();
      cc->id = (long)H.callbacks.size();
      H.callbacks.push_back(cc);
      H.callbackKinds.push_back(0);
      item->computeForcesCallback = cc;
    }
    if (rng() % 4 != 0) {
      auto *ca = new CbAbsorb();
      ca->id = (long)H.callbacks.size();
      H.callbacks.push_back(ca);
      H.callbackKinds.push_back(2);
      item->absorbContactCallback = ca;
    }
    G_zone->AddCorpus(corpus);
    corpora.push_back(corpus);
    return corpus;
  };
  for (int k = 0; k < spec.bodies; ++k) {
    // Group 0 bodies are outside the collision groups; they take the initial force pass only.
    uint32_t group = rng() % 4 == 0 ? 0u : (uint32_t)(1 + rng() % 5);
    makeBody(false, group, (int)(rng() % 6));
  }
  for (int k = 0; k < spec.statics; ++k) {
    uint32_t group = (uint32_t)(1 + rng() % 5);
    makeBody(true, group, 4 + (int)(rng() % 2));
  }
  G_cz->UpdateStaticCollisionTrees();
}

// ---- cases ----------------------------------------------------------------------------------------
static void emit(const std::string &name, const Enc &in, const Enc &out) {
  std::printf("%s", name.c_str());
  for (auto x : in.w) std::printf(" %llx", (unsigned long long)x);
  std::printf(" ;");
  for (auto x : out.w) std::printf(" %llx", (unsigned long long)x);
  std::printf("\n");
}

// Random contact with the ties and special values the sort compares.
static SHmsPhysicalCollision randCollision(int tieMode) {
  SHmsPhysicalCollision c;
  c.separation = rv(); c.impulseNormal = rv(); c.contactPoint = rv();
  c.localMaterialA = lmat(); c.localMaterialB = lmat();
  c.materialA = rmatId(); c.materialB = rmatId();
  c.sphereMergePrimary = (rng() % 3) == 0;
  c.extraNegated = rv();
  if (tieMode == 1) {          // equal keys in most coordinates
    c.contactPoint = {0, 0, (float)(rng() % 3)};
    c.impulseNormal = {1, 0, 0};
    c.separation = {0, 0, 0};
  } else if (tieMode == 2 && rng() % 8 == 0) {   // NaN contact point
    c.contactPoint.y = std::numeric_limits<float>::quiet_NaN();
  }
  return c;
}

static void caseBufferSort(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    CHmsCollisionBuffer *buf = newBuffer();
    int count = (int)(rng() % 40);
    int mode = (int)(rng() % 3);
    for (int k = 0; k < count; ++k) buf->collisions.push_back(randCollision(mode));
    Enc in;
    encWorld(in, false);
    in.u((uint64_t)bufferId(buf));
    H.trace.clear();
    buf->SortForCollisionResponse();
    Enc out;
    encWorld(out, true);
    emit("CHmsCollisionBuffer.SortForCollisionResponse", in, out);
  }
}

static void caseCompareSort(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    SHmsPhysicalCollision a = randCollision((int)(rng() % 3));
    SHmsPhysicalCollision b = randCollision((int)(rng() % 3));
    if (rng() % 4 == 0) b = a;
    Enc in;
    encWorld(in, false);
    encPhysCollision(in, a);
    encPhysCollision(in, b);
    int r = a.CompareForCollisionResponseSort(b);
    Enc out;
    out.u((uint32_t)(int32_t)r);
    emit("SHmsPhysicalCollision.CompareForCollisionResponseSort", in, out);
  }
}

static void caseNegate(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    SHmsPhysicalCollision a = randCollision(0);
    Enc in;
    encWorld(in, false);
    encPhysCollision(in, a);
    a.NegateContactGeometryForBodyB();
    Enc out;
    encPhysCollision(out, a);
    emit("SHmsPhysicalCollision.NegateContactGeometryForBodyB", in, out);
  }
}



// ---- group B: buffers, bodies, contact payloads, solve-impulse, response ------------------------
// Output rule: the heap (encWorld with trace) is written only by operations that can change it or
// that record into it (callbacks, query-location writes); pure reads write only their results.
static void encContact(Enc &e, const CHmsPhysicalContact *c) {
  e.b(c != nullptr);
  if (!c) return;
  e.opt(corpusId(c->self));
  e.opt(treeId(c->contactTree));
  e.u((uint32_t)c->ownMaterial);
  e.v3(c->localImpulseNormal);
  e.v3(c->localContactPoint);
  e.v3(c->localRelativeSpeed);
  e.v3(c->replacement);
  e.b(c->accepted);
  e.opt(corpusId(c->peer));
  e.opt(treeId(c->peerCollisionTree));
  e.u((uint32_t)c->peerMaterial);
}

// Random contact referencing scene objects (corpora and trees are bound by id).
static CHmsPhysicalContact randContact() {
  CHmsPhysicalContact c;
  c.self = H.corpuses[rng() % H.corpuses.size()];
  c.peer = H.corpuses[rng() % H.corpuses.size()];
  c.contactTree = H.trees[rng() % H.trees.size()];
  c.peerCollisionTree = H.trees[rng() % H.trees.size()];
  c.ownMaterial = rmatId();
  c.localImpulseNormal = rv();
  c.localContactPoint = rv();
  c.localRelativeSpeed = rv();
  c.replacement = rv();
  c.accepted = rng() % 2;
  c.peerMaterial = rmatId();
  return c;
}

// A collision between two scene corpora (their trees and a random group pair).
static SHmsPhysicalCollision randSceneCollision() {
  SHmsPhysicalCollision c = randCollision((int)(rng() % 3));
  CHmsCorpus *a = H.corpuses[rng() % H.corpuses.size()];
  CHmsCorpus *b = H.corpuses[rng() % H.corpuses.size()];
  u32 count = 0;
  const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
  c.BindCollisionActors(a, a->CollisionTree(), b, b->CollisionTree(), &table[rng() % count]);
  return c;
}

static void caseBufferOps(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    CHmsCollisionBuffer *buf = newBuffer();
    for (int k = 0; k < (int)(rng() % 6); ++k) buf->collisions.push_back(randCollision((int)(rng() % 3)));
    newBuffer();
    long idx = (long)(rng() % 7);
    SHmsPhysicalCollision col = randCollision(0);
    Enc in;
    encWorld(in, false);
    in.u((uint64_t)bufferId(buf));
    in.u((uint64_t)idx);
    encPhysCollision(in, col);
    Enc out;
    H.trace.clear();
    std::string name;
    switch (rng() % 7) {
      case 0:
        name = "CHmsCollisionBuffer.Reset";
        buf->Reset(static_cast<u32>(rng() % 100));
        encWorld(out, true);
        break;
      case 1:
        name = "CHmsCollisionBuffer.Clear";
        buf->Clear();
        encWorld(out, true);
        break;
      case 2:
        name = "CHmsCollisionBuffer.AddPhysicalCollision";
        buf->AddPhysicalCollision(col);
        encWorld(out, true);
        break;
      case 3:
        name = "CHmsCollisionBuffer.AddPhysicalCollision()";
        buf->AddPhysicalCollision();
        encWorld(out, true);
        out.u(buf->PhysicalCollisionCount() - 1);
        break;
      case 4:
        name = "CHmsCollisionBuffer.PhysicalCollisionAtOrNull";
        {
          const CHmsCollisionBuffer &cbuf = *buf;
          (void)buf->PhysicalCollisionAtOrNull((u32)idx);  // the non-const accessor (no output)
          const SHmsPhysicalCollision *p = cbuf.PhysicalCollisionAtOrNull((u32)idx);
          out.b(p != nullptr);
          if (p) encPhysCollision(out, *p);
        }
        break;
      case 5:
        name = "CHmsCollisionBuffer.PhysicalCollisionCount";
        out.u(buf->PhysicalCollisionCount());
        break;
      default:
        name = "CHmsCollisionBuffer.GetCollision/GetCurrentCount";
        {
          CGmCollisionBuffer &base = *buf;
          out.u(base.GetCurrentCount());
          if (idx < (long)buf->collisions.size()) {
            GmCollision &g = base.GetCollision((unsigned long)idx);
            out.v3(g.separation); out.v3(g.impulseNormal); out.v3(g.contactPoint);
            out.u(g.localMaterialA.Index()); out.u(g.localMaterialB.Index());
            out.u((uint32_t)g.materialA); out.u((uint32_t)g.materialB);
            out.b(g.sphereMergePrimary); out.v3(g.extraNegated);
          }
        }
        break;
    }
    emit(name, in, out);
  }
}

static void caseMerge(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    CHmsCollisionBuffer *target = newBuffer();
    for (int k = 0; k < (int)(rng() % 6); ++k) target->collisions.push_back(randCollision((int)(rng() % 3)));
    auto *sphere = new SHmsSphereBufferContact();
    newBuffer();
    G_buffers.push_back(sphere);
    for (int k = 0; k < (int)(rng() % 8); ++k) sphere->collisions.push_back(randCollision((int)(rng() % 3)));
    sphere->queuedForMerge = rng() % 2;
    Enc in;
    encWorld(in, false);
    in.u((uint64_t)bufferId(target));
    in.u((uint64_t)bufferId(sphere));
    in.b(sphere->queuedForMerge);
    H.trace.clear();
    sphere->MergeAndAddToCollisions(*target);
    Enc out;
    encWorld(out, true);
    out.b(sphere->queuedForMerge);
    emit("SHmsSphereBufferContact.MergeAndAddToCollisions", in, out);
  }
}

static void caseBindActors(int n) {
  for (int i = 0; i < n; ++i) {
    buildScene({2, 1, true});
    SHmsPhysicalCollision c = randCollision(0);
    long ca = (long)(rng() % H.corpuses.size());
    long cb = (long)(rng() % H.corpuses.size());
    long ta = (long)(rng() % H.trees.size());
    long tb = (long)(rng() % H.trees.size());
    u32 count = 0;
    const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
    long pk = rng() % 6 == 0 ? -1 : (long)(rng() % count);
    Enc in;
    encWorld(in, false);
    encPhysCollision(in, c);
    in.u((uint64_t)ca); in.u((uint64_t)ta); in.u((uint64_t)cb); in.u((uint64_t)tb); in.opt(pk);
    c.BindCollisionActors(H.corpuses[ca], H.trees[ta], H.corpuses[cb], H.trees[tb], pk < 0 ? nullptr : &table[pk]);
    Enc out;
    encPhysCollision(out, c);
    emit("SHmsPhysicalCollision.BindCollisionActors", in, out);
  }
}

// Body accessors (collision_body_geometry.cpp) on the scene's corpora and trees.
static void caseBody(int n) {
  for (int i = 0; i < n; ++i) {
    buildScene({2, 1, true});
    int op = (int)(rng() % 10);
    long ci = (long)(rng() % H.corpuses.size());
    long ti = (long)(rng() % H.trees.size());
    CHmsCorpus *c = H.corpuses[ci];
    CPlugTree *t = H.trees[ti];
    GmIso4 parent = riso(1.0f);
    Enc in;
    encWorld(in, false);
    in.u((uint64_t)ci);
    in.u((uint64_t)ti);
    in.iso(parent);
    Enc out;
    std::string name;
    H.trace.clear();
    switch (op) {
      case 0: name = "CHmsItem.CollisionGroup"; out.u(c->Item()->CollisionGroup()); break;
      case 1: name = "CHmsItem.HasStaticCollisionTree"; out.u(c->Item()->HasStaticCollisionTree()); break;
      case 2: name = "CHmsCorpus.GetLocation"; out.iso(*c->GetLocation()); encWorld(out, true); break;
      case 3: name = "CHmsCorpus.LocationIso"; out.iso(*c->LocationIso()); encWorld(out, true); break;
      case 4: name = "CHmsCorpus.VirtualLocationIso"; out.iso(*c->VirtualLocationIso()); encWorld(out, true); break;
      case 5: name = "CHmsCorpus.CollisionTree"; out.opt(treeId(c->CollisionTree())); break;
      case 6:
        name = "CPlugTree.HasWorldBox/AllowsSurfaceCollision/HasLocalTransform";
        out.u(t->HasWorldBox()); out.u(t->AllowsSurfaceCollision()); out.u(t->HasLocalTransform());
        break;
      case 7:
        name = "CPlugTree.Box/LocalIso";
        out.box(t->Box()); out.iso(t->LocalIso());
        break;
      case 8:
        name = "CPlugTree.Surface";
        out.b(t->Surface() != nullptr);
        if (t->Surface()) encPlugSurface(out, *t->Surface());
        break;
      default:
        name = "CPlugTree.ComposeCollisionIso/GetTransformedCollisionBox";
        {
          GmIso4 iso;
          t->ComposeCollisionIso(parent, iso);
          out.iso(iso);
          GmBoxAligned ob;
          t->GetTransformedCollisionBox(parent, ob);
          out.box(ob);
        }
        break;
    }
    emit(name, in, out);
  }
}

// Contact payloads and the absorb path (collision_contact_payload.cpp).
static void caseContacts(int n) {
  for (int i = 0; i < n; ++i) {
    buildScene({2, 1, true});
    int op = (int)(rng() % 8);
    SHmsPhysicalCollision c = randSceneCollision();
    CHmsCorpus *a = c.CorpusA();
    Enc in;
    encWorld(in, false);
    encPhysCollision(in, c);
    Enc out;
    std::string name;
    H.trace.clear();
    switch (op) {
      case 0: name = "CHmsCorpus.LocationForCollisionResponse"; out.iso(a->LocationForCollisionResponse()); break;
      case 1: name = "CHmsCorpus.TranslationForCollisionResponse"; out.v3(a->TranslationForCollisionResponse()); break;
      case 2: name = "CHmsCorpus.LocalImpulseNormalForCollisionResponse";
        out.v3(a->LocalImpulseNormalForCollisionResponse(&c, nullptr)); break;
      case 3: name = "CHmsCorpus.LocalContactPointForCollisionResponse";
        out.v3(a->LocalContactPointForCollisionResponse(&c, nullptr)); break;
      case 4: name = "CHmsPhysicalContact.InitForCollisionAResponse";
        { CHmsPhysicalContact ct; ct.InitForCollisionAResponse(&c); encContact(out, &ct); } break;
      case 5: name = "CHmsPhysicalContact.InitForCollisionBResponse";
        { CHmsPhysicalContact ct; ct.InitForCollisionBResponse(&c); encContact(out, &ct); } break;
      case 6: name = "CHmsCorpus.WantsAbsorbContactForCollisionResponse";
        out.u(a->WantsAbsorbContactForCollisionResponse()); break;
      default: name = "CHmsCorpus.RunAbsorbContactForCollisionResponse";
        {
          CHmsPhysicalContact ct;
          ct.InitForCollisionAResponse(&c);
          out.u(a->RunAbsorbContactForCollisionResponse(&ct));
          encWorld(out, true);
          encContact(out, &ct);
        }
        break;
    }
    emit(name, in, out);
  }
}


// ---- group C: solve impulse and response (solve_impulse.cpp, collision_response.cpp) ----------
static void encContactOpt(Enc &e, const CHmsPhysicalContact *c) { encContact(e, c); }

static void caseSplitClamp(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    if (rng() % 2) {
      // Split: the masses, the collision separation.
      float ma = (float)U(0.1, 20.0), mb = (float)U(0.1, 20.0);
      if (rng() % 5 == 0) mb = ma;
      SHmsPhysicalCollision c = randCollision(0);
      Enc in;
      encWorld(in, false);
      in.f(ma); in.f(mb);
      encPhysCollision(in, c);
      GmVec3 ra = GmVec3::Zero(), rb = GmVec3::Zero();
      SplitEqualPriorityReplacement(&c, ma, mb, &ra, &rb);
      Enc out;
      out.v3(ra); out.v3(rb);
      emit("SplitEqualPriorityReplacement", in, out);
    } else {
      // Clamp: the speed, a normal (sometimes degenerate), the friction product.
      GmVec3 speed = rv();
      GmVec3 normal = rng() % 6 == 0 ? GmVec3{0, 0, 0} : runit();
      float fr = (float)U(0.0, 2.0);
      Enc in;
      encWorld(in, false);
      in.v3(speed); in.v3(normal); in.f(fr);
      GmVec3 out3 = ClampTangentSpeedForSolveImpulse(speed, normal, fr);
      Enc out;
      out.v3(out3);
      emit("ClampTangentSpeedForSolveImpulse", in, out);
    }
  }
}

static void caseSolveOps(int n) {
  for (int i = 0; i < n; ++i) {
    buildScene({3, 1, true});
    int op = (int)(rng() % 9);
    if (std::getenv("COLL_OP")) op = std::atoi(std::getenv("COLL_OP"));
    long ci = (long)(rng() % H.corpuses.size());
    CHmsCorpus *c = H.corpuses[ci];
    SHmsPhysicalCollision col = randSceneCollision();
    // Objects the case creates must exist before the input heap is written.
    CHmsCollisionBuffer *respBuf = nullptr;
    if (op == 8) {
      respBuf = newBuffer();
      int cnt = std::getenv("COLL_ONE") ? 1 : (int)(rng() % 5);
      for (int k = 0; k < cnt; ++k) respBuf->collisions.push_back(randSceneCollision());
    }
    Enc in;
    encWorld(in, false);
    Enc out;
    std::string name;
    H.trace.clear();
    switch (op) {
      case 0:
        name = "CHmsItem.DynamicTypeForSolveImpulse";
        in.u((uint64_t)ci);
        out.u(c->Item()->DynamicTypeForSolveImpulse());
        break;
      case 1:
        name = "CHmsCorpus.UsesLinearImpulseOnlyForSolveImpulse";
        in.u((uint64_t)ci);
        out.u(c->UsesLinearImpulseOnlyForSolveImpulse());
        break;
      case 2:
        name = "CHmsCorpus.LocationForSolveImpulse";
        in.u((uint64_t)ci);
        out.iso(c->LocationForSolveImpulse());
        break;
      case 3: {
        name = "CHmsCorpus.CollisionPointVelocityForSolveImpulse";
        GmVec3 point = rv();
        in.u((uint64_t)ci); in.v3(point);
        out.v3(c->CollisionPointVelocityForSolveImpulse(point));
        break;
      }
      case 4: {
        name = "CHmsCorpus.RunContactHandlerAndApplyReplacementForSolveImpulse";
        CHmsPhysicalContact ct = randContact();
        bool present = rng() % 5 != 0;
        GmVec3 wr = rv(), rs = rv();
        int side = (int)(rng() % 2);
        in.u((uint64_t)ci);
        encContact(in, present ? &ct : nullptr);
        in.v3(wr); in.v3(rs); in.u((uint64_t)side);
        CHmsPhysicalContact *cp = present ? &ct : nullptr;
        c->RunContactHandlerAndApplyReplacementForSolveImpulse(cp, &wr, &rs, side);
        encContact(out, cp);
        out.v3(wr); out.v3(rs);
        encWorld(out, true);
        break;
      }
      case 5: {
        name = "SHmsDyna.AngularEffectiveMassTermForSolveImpulse";
        // Bodies carry a dyna; statics do not.
        long bi = -1;
        for (long k = 0; k < (long)H.corpuses.size(); ++k) if (H.corpuses[k]->Dynamics()) { bi = k; break; }
        if (bi < 0) { --i; continue; }
        CHmsCorpus *b = H.corpuses[bi];
        GmVec3 unit = runit();
        bool sideB = rng() % 2;
        in.u((uint64_t)bi);
        encPhysCollision(in, col);
        in.v3(unit); in.u(sideB);
        float v = b->Dynamics()->AngularEffectiveMassTermForSolveImpulse(&col, unit, sideB);
        out.f(v);
        break;
      }
      case 6: {
        name = "CHmsCorpus.ApplyImpulseForSolveImpulse";
        GmVec3 speed = rv();
        float rest = (float)U(0, 1.5), fric = (float)U(0, 2);
        bool sideB = rng() % 2;
        in.u((uint64_t)ci);
        encPhysCollision(in, col);
        in.v3(speed); in.f(rest); in.f(fric); in.u(sideB);
        c->ApplyImpulseForSolveImpulse(c->Dynamics(), &col, speed, rest, fric, sideB);
        encWorld(out, true);
        break;
      }
      case 7: {
        name = "CHmsZoneDynamic.SolveImpulse";
        CHmsPhysicalContact ca = randContact();
        CHmsPhysicalContact cb = randContact();
        bool hasA = rng() % 4 != 0, hasB = rng() % 4 != 0;
        encPhysCollision(in, col);
        encContact(in, hasA ? &ca : nullptr);
        encContact(in, hasB ? &cb : nullptr);
        G_zone->SolveImpulse(col, hasA ? &ca : nullptr, hasB ? &cb : nullptr);
        encWorld(out, true);
        encContact(out, hasA ? &ca : nullptr);
        encContact(out, hasB ? &cb : nullptr);
        break;
      }
      default: {
        name = "CHmsZoneDynamic.ComputeCollisionResponse";
        in.u((uint64_t)bufferId(respBuf));
        G_zone->ComputeCollisionResponse(*respBuf);
        encWorld(out, true);
        break;
      }
    }
    emit(name, in, out);
  }
}


// ---- whole-step tests: CHmsZoneDynamic::PhysicsStep2 over several consecutive steps ------------
// Every substep is observed (the observer snapshots the whole heap before and after it).
static CMwCmdBufferCore *G_core = nullptr;
static SnapObserver G_snap;

static void casePhysicsStep(int n) {
  if (!G_core) {
    G_core = new CMwCmdBufferCore();
    G_core->InstallAsCurrent();
  }
  for (int i = 0; i < n; ++i) {
    SceneSpec spec;
    spec.bodies = 1 + (int)(rng() % 3);
    spec.statics = 1 + (int)(rng() % 2);
    spec.children = rng() % 2 == 0;
    buildScene(spec);
    // Speeds up to ~25 m/s give several substeps per step with the small step distances below.
    for (CHmsCorpus *c : H.corpuses) {
      if (c->Dynamics()) {
        float scale = (float)U(0.0, 12.0);
        c->Dynamics()->currentState.linearSpeed = rvs(scale);
        c->Dynamics()->writeState.linearSpeed = c->Dynamics()->currentState.linearSpeed;
        c->Dynamics()->tempState.linearSpeed = c->Dynamics()->currentState.linearSpeed;
        c->Dynamics()->dynaParams.maxStepDistance = (float)U(0.15, 0.6);
      }
    }
    uint32_t period = (uint32_t)(10 + rng() % 24);
    if (rng() % 8 == 0) period = 0x80000000u | (uint32_t)(rng() & 0xffff);  // negative as int32
    int steps = 1 + (int)(rng() % 6);
    G_core->SetSimulationTime(period, 0);
    // A negative period (int32) gives a negative step: the substep count wraps and is capped at 1000.
    // Those cases record the final heap only (their substeps would be a snapshot each).
    bool observed = !(period & 0x80000000u);
    G_zone->SetCollisionSubstepObserver(observed ? &G_snap : nullptr);
    Enc in;
    encWorld(in, false);
    in.u(period);
    in.u((uint64_t)steps);
    in.u(observed ? 1 : 0);
    H.trace.clear();
    H.snaps.clear();
    for (int k = 0; k < steps; ++k) G_zone->PhysicsStep2();
    G_zone->SetCollisionSubstepObserver(nullptr);
    Enc out;
    encWorld(out, true);
    emit("CHmsZoneDynamic.PhysicsStep2", in, out);
  }
}


// ---- group D: groups, zone, detection, routing (collision_groups/zone/detection/contact_routing) -
// Every operation runs on the scene's collision zone (zone 0). The active pointers are random scene
// objects, set before the heap is written, so the calls read them from the input heap.
static void setupActives(bool staticTarget) {
  G_cz->activeCollisionBuffer = G_buffers[rng() % G_buffers.size()];
  G_cz->activeCorpusA = H.corpuses[rng() % H.corpuses.size()];
  G_cz->activeCorpusB = H.corpuses[rng() % H.corpuses.size()];
  u32 count = 0;
  const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
  G_cz->activeCollisionGroupPair = rng() % 4 == 0 ? nullptr : &table[rng() % count];
  G_cz->activeStaticTargetGroup =
      staticTarget ? &G_cz->groups[rng() % CHmsCollisionManager_GroupCount] : nullptr;
}

// A tree with a surface (the surface operations need one); -1 if none is found.
static long pickTreeWithSurface() {
  for (int tries = 0; tries < 32; ++tries) {
    long t = (long)(rng() % H.trees.size());
    if (H.trees[t]->Surface()) return t;
  }
  return -1;
}
// A tree that has children (the recursive detection walks); a random tree if none has.
static long pickTreeWithChildren() {
  std::vector<long> with;
  for (size_t k = 0; k < H.trees.size(); ++k)
    if (!H.trees[k]->children.empty()) with.push_back((long)k);
  if (with.empty()) return (long)(rng() % H.trees.size());
  return with[rng() % with.size()];
}
// A corpus of a collision group (group 0 corpora are outside the groups); -1 if none.
static long pickGroupedCorpus() {
  for (int tries = 0; tries < 32; ++tries) {
    long c = (long)(rng() % H.corpuses.size());
    if (H.corpuses[c]->Item() && H.corpuses[c]->Item()->CollisionGroup() != 0) return c;
  }
  return -1;
}

static void caseZoneOp(int op) {
  resetHeap();
  SceneSpec spec;
  spec.bodies = 2 + (int)(rng() % 2);
  spec.statics = 1 + (int)(rng() % 2);
  spec.children = rng() % 2 == 0;
  buildScene(spec);
  // A second dynamic zone (attach and detach) that is not bound at the start.
  H.zones.push_back(new CHmsZoneDynamic());
  G_buffers.push_back(&H.zones.back()->collisionBuffer_);
  // Sphere contacts exist before the input is written for the ops that take one.
  CPlugTree *preTree = nullptr;
  if (op == 32) {
    preTree = H.trees[rng() % H.trees.size()];
    G_cz->EnsureTreeSphereContact(preTree);
  }
  if (op == 33 || op == 34) {
    CPlugTree *tq = H.trees[rng() % H.trees.size()];
    G_cz->EnsureTreeSphereContact(tq);
    for (auto &o : G_cz->ownedSphereContacts)
      if (o.tree == tq) G_cz->AddSphereContactOnce(o.contact.get());
  }
  setupActives(op == 30);
  if (op == 40) { /* no actives needed */ }
  CHmsCollisionBuffer *extraBuf = op == 26 ? newBuffer() : nullptr;  // created before the input heap
  Enc in;
  encWorld(in, false);
  Enc out;
  std::string name;
  H.trace.clear();
  bool skipCase = false;
  auto wr = [&]() { registerSphereContacts(); };
  auto pickG = [&]() { return (int)(rng() % CHmsCollisionManager_GroupCount); };
  auto pickCorpus = [&]() { return (long)(rng() % H.corpuses.size()); };
  auto pickTree = [&]() { return (long)(rng() % H.trees.size()); };
  switch (op) {
    case 0: case 1: case 2: case 3: case 4: case 5: case 8: case 9: {
      static const char *names[] = {
          "CHmsCollisionManager::SGroup::RegisterCollisionPairsFor",
          "CHmsCollisionManager::SGroup::UnregisterCollisionPairsFor",
          "CHmsCollisionManager::SGroup::AddNonStaticCorpus",
          "CHmsCollisionManager::SGroup::AddCorpus",
          "CHmsCollisionManager::SGroup::RemoveNonStaticCorpus",
          "CHmsCollisionManager::SGroup::RemoveCorpus", "", "",
          "CHmsCollisionManager::SGroup::ComputeNonStaticCorpusInfos",
          "CHmsCollisionManager::SGroup::ComputeIsToPerformCollisions"};
      name = names[op];
      int g = pickG();
      long c = pickCorpus();
      in.u(g); in.u((uint64_t)c);
      auto &grp = G_cz->groups[g];
      CHmsCorpus *corpus = H.corpuses[c];
      switch (op) {
        case 0: grp.RegisterCollisionPairsFor(*corpus); break;
        case 1: grp.UnregisterCollisionPairsFor(*corpus); break;
        case 2: grp.AddNonStaticCorpus(corpus); break;
        case 3: grp.AddCorpus(corpus); break;
        case 4: grp.RemoveNonStaticCorpus(corpus); break;
        case 5: grp.RemoveCorpus(corpus); break;
        case 8: grp.ComputeNonStaticCorpusInfos(); break;
        default: grp.ComputeIsToPerformCollisions(); break;
      }
      encWorld(out, true);
      break;
    }
    case 6: {
      name = "CHmsCollisionManager::SGroup::ClearAllStatic";
      int g = pickG();
      in.u(g);
      G_cz->groups[g].ClearAllStatic();
      encWorld(out, true);
      break;
    }
    case 7: {
      name = "CHmsCollisionManager::SGroup::UpdateStaticCollisionTrees";
      int g = pickG();
      in.u(g);
      G_cz->groups[g].UpdateStaticCollisionTrees(1);
      encWorld(out, true);
      break;
    }
    case 10: {
      name = "CHmsCollisionManager::SGroup::AddStaticSurfacesFromTree";
      int g = pickG();
      long c = pickCorpus();
      long t = pickTree();
      GmIso4 parent = riso(1.0f);
      in.u(g); in.u((uint64_t)c); in.u((uint64_t)t); in.iso(parent);
      std::vector<CHmsCollisionManager::SColOctreeCell> recs;
      G_cz->groups[g].AddStaticSurfacesFromTree(H.corpuses[c], H.trees[t], parent, recs);
      out.u(recs.size());
      for (const auto &r : recs) encCell(out, r);
      break;
    }
    case 11: {
      name = "CHmsCollisionManager::SGroup::FindAgainstGroupTargeting";
      int g = pickG();
      int target = pickG();
      in.u(g); in.u(target);
      const CHmsCollisionManager::SGroup &cg = G_cz->groups[g];
      const auto *ag = cg.FindAgainstGroupTargeting(&G_cz->groups[target]);
      long idx = -1;
      if (ag) idx = (long)(ag - cg.againstGroups.data());
      out.opt(idx);
      break;
    }
    case 12: {
      name = "CHmsCollisionManager::SGroup::counts";
      int g = pickG();
      in.u(g);
      auto &grp = G_cz->groups[g];
      out.u(grp.AllCorpusCount()); out.u(grp.NonStaticCorpusCount());
      out.u(grp.AgainstGroupCount()); out.u(grp.StaticTreeCount());
      out.b(grp.HasAgainstGroups()); out.b(grp.IsDisabled());
      const CHmsCollisionManager::SGroup &cgrp = grp;
      for (u32 k = 0; k < cgrp.AgainstGroupCount(); ++k) {
        const auto &ag = cgrp.AgainstGroupAt(k);
        out.opt(groupIndexOf(G_cz, ag.TargetGroup()));
        out.opt(pairId(ag.CollisionGroupPair()));
        out.u(ag.TargetGroupNonStaticCorpusCount());
        out.b(ag.HasStaticTargetTrees());
      }
      if (grp.NonStaticCorpusCount() > 0) out.opt(corpusId(grp.NonStaticCorpusAt(0)));
      // The non-const accessor (reads only).
      for (u32 k = 0; k < grp.AgainstGroupCount(); ++k) out.u(grp.AgainstGroupAt(k).HasStaticTargetTrees());
      break;
    }
    case 13: case 14: case 15: case 16: case 17: {
      bool twice = op == 14 && rng() % 3 == 0;
      static const char *znames[] = {"CHmsCollisionManager::SZone::AddCorpus",
                                     "CHmsCollisionManager::SZone::RemoveCorpus",
                                     "CHmsCollisionManager::SZone::UpdateStaticCollisionTrees",
                                     "CHmsCollisionManager::SZone::PrepareCollisions",
                                     "CHmsCollisionManager::SZone::Reset"};
      name = znames[op - 13];
      long c = pickCorpus();
      in.u((uint64_t)c);
      in.u(twice ? 1 : 0);
      switch (op) {
        case 13: G_cz->AddCorpus(H.corpuses[c]); break;
        case 14: G_cz->RemoveCorpus(H.corpuses[c]); if (twice) G_cz->RemoveCorpus(H.corpuses[c]); break;
        case 15: G_cz->UpdateStaticCollisionTrees(); break;
        case 16: G_cz->PrepareCollisions(); break;
        default: G_cz->Reset(); break;
      }
      encWorld(out, true);
      break;
    }
    case 18: case 19: {
      name = op == 18 ? "CHmsCollisionManager::SZone::AttachDynamicZone"
                      : "CHmsCollisionManager::SZone::DetachDynamicZone";
      long z = (long)(rng() % H.zones.size());
      in.u((uint64_t)z);
      if (op == 18) G_cz->AttachDynamicZone(*H.zones[z]);
      else G_cz->DetachDynamicZone(*H.zones[z]);
      encWorld(out, true);
      break;
    }
    case 20: {
      name = "CHmsCollisionManager::SZone::IntersectSegment3";
      // The query is aimed at a group that has a static cell or a moving body, most of the time;
      // the segment then points down onto it.
      int group = (int)(rng() % 7);
      GmVec3 start = rv(), delta = rvs(3.0f);
      if (rng() % 4 != 0) {
        int gg = (int)(rng() % CHmsCollisionManager_GroupCount);
        auto &gr = G_cz->groups[gg];
        if (gr.staticTrees.GetCount() > 0 && rng() % 2) {
          const GmBoxAligned &bb = gr.staticTrees[0].Bounds();
          start = {bb.center.x + (float)U(-1, 1) * bb.halfExtents.x, bb.center.y + bb.halfExtents.y + 2.0f,
                   bb.center.z + (float)U(-1, 1) * bb.halfExtents.z};
          delta = {-rf() * 0.2f, -4.0f, -rf() * 0.2f};
          group = gg + 1;
        } else if (!gr.movingCorpuses.empty()) {
          const GmIso4 *loc = gr.movingCorpuses[0].corpus->LocationIso();
          start = {loc->translation.x + rf() * 0.3f, loc->translation.y + 2.0f, loc->translation.z};
          delta = {0.0f, -4.0f, 0.0f};
          group = gg + 1;
        }
      }
      in.u((uint64_t)group); in.v3(start); in.v3(delta);
      float ratio = 0;
      EPlugSurfaceMaterialId mat = EPlugSurfaceMaterialId_Concrete;
      bool hit = G_cz->IntersectSegment3((CHmsItem::ECollisionGroup)group, start, delta, ratio, mat);
      out.b(hit); out.f(ratio); out.u((uint32_t)mat);
      break;
    }
    case 21: {
      name = "CHmsCollisionManager::SZone::GroupAtOrNull";
      int k = (int)(rng() % 7);
      in.u((uint64_t)k);
      const CHmsCollisionManager::SZone &cz = *G_cz;
      out.opt(cz.GroupAtOrNull(k) ? (long)k : -1);
      break;
    }
    case 22: {
      name = "CHmsCollisionManager::SZone::InitGroupHeaders";
      G_cz->InitGroupHeaders();
      encWorld(out, true);
      break;
    }
    case 23: {
      name = "CHmsCollisionManager::SZone::AppendDefaultAgainstGroups";
      out.u(G_cz->AppendDefaultAgainstGroups());
      encWorld(out, true);
      break;
    }
    case 24: {
      name = "CHmsCollisionManager::SZone::SZone";
      unsigned long zid = rng() % 7;
      in.u(zid);
      auto *fresh = new CHmsCollisionManager::SZone(zid, G_manager);
      encCollZone(out, *fresh);
      break;
    }
    case 25: {
      name = "CHmsCollisionManager::SZone::DetectCollisionBetween";
      long a = pickCorpus(), b = pickCorpus();
      in.u((uint64_t)a); in.u((uint64_t)b);
      G_cz->DetectCollisionBetween(H.corpuses[a], H.corpuses[b]);
      encWorld(out, true);
      break;
    }
    case 26: {
      name = "CHmsCollisionManager::SZone::DetectCollisionsCorpus";
      long c = pickGroupedCorpus();
      if (c < 0) { skipCase = true; break; }
      in.u((uint64_t)bufferId(extraBuf)); in.u((uint64_t)c);
      G_cz->DetectCollisionsCorpus(*extraBuf, H.corpuses[c]);
      registerSphereContacts();
      encWorld(out, true);
      break;
    }
    case 27: case 28: case 29: {
      name = op == 27 ? "CHmsCollisionManager::SZone::ComputeCollisionTree1RootOnly"
             : op == 28 ? "CHmsCollisionManager::SZone::ComputeCollisionTree2RootOnly"
                        : "CHmsCollisionManager::SZone::ComputeCollision";
      long ta = rng() % 2 ? pickTreeWithChildren() : pickTree();
      long tb = rng() % 2 ? pickTreeWithChildren() : pickTree();
      GmIso4 ia = riso(1.0f), ib = riso(1.0f);
      if (rng() % 2 == 0) ib = ia;  // identical placements: the boxes always overlap
      if (rng() % 3 != 0) {  // overlapping boxes
        GmVec3 o = rvs(0.5f);
        ib.translation = {ia.translation.x + o.x, ia.translation.y + o.y, ia.translation.z + o.z};
      }
      GmBoxAligned box = H.trees[ta]->Box();
      in.u((uint64_t)ta); in.iso(ia); in.u((uint64_t)tb); in.iso(ib);
      if (op != 29) in.box(box);
      CHmsCollisionManager::SZone::SPlugTreeLocatedPair pair{H.trees[ta], &ia, H.trees[tb], &ib};
      int ret = op == 27 ? G_cz->ComputeCollisionTree1RootOnly(pair, box)
              : op == 28 ? G_cz->ComputeCollisionTree2RootOnly(pair, box)
                         : G_cz->ComputeCollision(pair);
      registerSphereContacts();
      encWorld(out, true);
      out.b(ret != 0);
      break;
    }
    case 30: {
      name = "CHmsCollisionManager::SZone::DetectCollisionBetweenTreeAndStaticCollisionTree";
      long t = pickTree();
      GmIso4 iso = riso(1.0f);
      in.iso(iso); in.u((uint64_t)t);
      G_cz->DetectCollisionBetweenTreeAndStaticCollisionTree(iso, *H.trees[t]);
      registerSphereContacts();
      encWorld(out, true);
      break;
    }
    case 31: {
      name = "CHmsCollisionManager::SZone::ComputeSurfaceCollisionAndTag";
      long ta = pickTreeWithSurface(), tb = pickTreeWithSurface();
      if (ta < 0 || tb < 0) { skipCase = true; break; }
      GmIso4 ia = riso(1.0f), ib = riso(1.0f);
      in.u((uint64_t)ta); in.iso(ia); in.u((uint64_t)tb); in.iso(ib);
      int ret = G_cz->ComputeSurfaceCollisionAndTag(H.trees[ta], &ia, H.trees[ta]->Surface(),
                                                    H.trees[tb], &ib, H.trees[tb]->Surface());
      registerSphereContacts();
      encWorld(out, true);
      out.b(ret != 0);
      break;
    }
    case 32: {
      name = "CollRouting.EnsureTreeSphereContact";
      long t = rng() % 2 ? (long)std::distance(H.trees.begin(), std::find(H.trees.begin(), H.trees.end(), preTree))
                         : pickTree();
      in.u((uint64_t)t);
      if (rng() % 2) G_cz->sphereContactCache = {};  // the lookup then finds the owned contact
      auto *sc = G_cz->EnsureTreeSphereContact(H.trees[t]);
      registerSphereContacts();
      encWorld(out, true);
      out.u((uint64_t)ownedPos(sc));
      break;
    }
    case 33: {
      name = "CollRouting.AddSphereContactOnce";
      size_t k = rng() % G_cz->ownedSphereContacts.size();
      in.u((uint64_t)k);
      G_cz->AddSphereContactOnce(G_cz->ownedSphereContacts[k].contact.get());
      encWorld(out, true);
      break;
    }
    case 34: {
      name = "CollRouting.MergeQueuedSphereContacts";
      long b = (long)(rng() % G_buffers.size());
      in.u((uint64_t)b);
      G_cz->MergeQueuedSphereContacts(*G_buffers[b]);
      encWorld(out, true);
      break;
    }
    case 35: {
      name = "CollRouting.BeginReplayStaticCollisionPass";
      long b = (long)(rng() % G_buffers.size());
      long sc = pickCorpus();
      bool nullSource = rng() % 4 == 0;
      in.u((uint64_t)b); in.opt(nullSource ? -1 : sc);
      G_cz->BeginReplayStaticCollisionPass(G_buffers[b], nullSource ? nullptr : H.corpuses[sc]);
      encWorld(out, true);
      break;
    }
    case 36: {
      name = "CollRouting.SelectReplayStaticCollisionTarget";
      int g = pickG();
      size_t ai = rng() % G_cz->groups[g].againstGroups.size();
      in.u(g); in.u(ai);
      G_cz->SelectReplayStaticCollisionTarget(G_cz->groups[g].againstGroups[ai]);
      encWorld(out, true);
      break;
    }
    case 37: {
      name = "CollRouting.ChooseCollisionOutputBuffer";
      long t = pickTreeWithSurface();
      if (t < 0) { skipCase = true; break; }
      in.u((uint64_t)t);
      SHmsSphereBufferContact *sphere = nullptr;
      CHmsCollisionBuffer *b = G_cz->ChooseCollisionOutputBuffer(H.trees[t], H.trees[t]->Surface(), &sphere);
      registerSphereContacts();
      encWorld(out, true);
      out.u((uint64_t)bufferId(b));
      out.opt(sphere ? ownedPos(sphere) : -1);
      break;
    }
    case 38: {
      name = "CollRouting.TagNewCollisions";
      long b = (long)(rng() % G_buffers.size());
      long first = (long)(rng() % 3);
      long ta = pickTree(), tb = pickTree();
      in.u((uint64_t)b); in.u((uint64_t)first); in.u((uint64_t)ta); in.u((uint64_t)tb);
      G_cz->TagNewCollisions(G_buffers[b], (u32)first, H.trees[ta], H.trees[tb]);
      encWorld(out, true);
      break;
    }
    case 39: {
      name = "CollRouting.TagNewStaticCollisions";
      // A group cell that holds a surface; the moving tree and buffer are random.
      int g = -1;
      long k = -1;
      for (int tries = 0; tries < 64 && k < 0; ++tries) {
        int gg = pickG();
        for (u32 q = 0; q < G_cz->groups[gg].staticTrees.GetCount(); ++q)
          if (G_cz->groups[gg].staticTrees[q].ContainsSurface()) { g = gg; k = (long)q; break; }
      }
      if (k < 0) { skipCase = true; break; }
      long b = (long)(rng() % G_buffers.size());
      long first = (long)(rng() % 3);
      long t = pickTree();
      in.u((uint64_t)b); in.u((uint64_t)first); in.u((uint64_t)t); in.u((uint64_t)g); in.u((uint64_t)k);
      G_cz->TagNewStaticCollisions(G_buffers[b], (u32)first, H.trees[t],
                                   &G_cz->groups[g].staticTrees[k]);
      encWorld(out, true);
      break;
    }
    case 41: {
      name = "CHmsCollisionManager::SGroup::SAgainstGroup::Reset";
      int g = pickG();
      size_t ai = rng() % G_cz->groups[g].againstGroups.size();
      int g2 = pickG();
      size_t ai2 = rng() % G_cz->groups[g2].againstGroups.size();
      long c = pickCorpus();
      in.u(g); in.u(ai); in.u(g2); in.u(ai2); in.u((uint64_t)c);
      G_cz->groups[g].againstGroups[ai].Reset();
      G_cz->groups[g2].againstGroups[ai2].Reset();
      // With targets cleared, registering and removing the corpus takes the null-target paths.
      for (int k = 0; k < CHmsCollisionManager_GroupCount; ++k) G_cz->groups[k].RegisterCollisionPairsFor(*H.corpuses[c]);
      for (int k = 0; k < CHmsCollisionManager_GroupCount; ++k) G_cz->groups[k].UnregisterCollisionPairsFor(*H.corpuses[c]);
      encWorld(out, true);
      break;
    }
    case 40: {
      name = "CHmsCollisionManager::SZone::GroupForReplayStaticRole";
      int role = rng() % 2 ? (int)CHmsReplayStaticCollisionGroupRole::StaticSource
                           : (int)CHmsReplayStaticCollisionGroupRole::MapBaseGroundTarget;
      if (rng() % 4 == 0) role = (int)(rng() % 7);
      in.u((uint64_t)role);
      const CHmsCollisionManager::SZone &cz = *G_cz;
      const auto *g = cz.GroupForReplayStaticRole((CHmsReplayStaticCollisionGroupRole)role);
      out.opt(groupIndexOf(G_cz, g));
      break;
    }
    default: break;
  }
  (void)wr;
  if (!skipCase) emit(name, in, out);
}


// ---- group E: zone registration, zone lifecycle accessors, CHmsPoc (hms_zone_registration,
// hms_zone_lifecycle, hms_zone_element) -----------------------------------------------------------
static void caseRegOp(int op) {
  resetHeap();
  SceneSpec spec;
  spec.bodies = 2 + (int)(rng() % 2);
  spec.statics = 1 + (int)(rng() % 2);
  spec.children = rng() % 2 == 0;
  buildScene(spec);
  H.zones.push_back(new CHmsZoneDynamic());                       // zone 1: not bound at start
  G_buffers.push_back(&H.zones.back()->collisionBuffer_);
  H.collZones.push_back(new CHmsCollisionManager::SZone(7, G_manager));  // collision zone 1
  // The zone of the operation: zone 0 is bound, zone 1 is not.
  int zi = (int)(rng() % 2);
  CHmsZoneDynamic *zone = H.zones[zi];
  CHmsZone *base = zone;
  long cz = (long)(rng() % 2);
  long corpusIx = (long)(rng() % H.corpuses.size());
  CHmsCorpus *corpus = H.corpuses[corpusIx];
  // Categories: the operation needs a non-empty category in the zone (CorpusChangeCat).
  int catWithMembers = -1;
  for (size_t k = 0; k < zone->corpusesByCategory_.categories_.size(); ++k)
    if (!zone->corpusesByCategory_.categories_[k].empty()) { catWithMembers = (int)k; break; }
  if (op == 0 && catWithMembers < 0) return;
  // Poc objects are standalone (not in the heap): their state is part of the input words.
  bool isPoc = op >= 20 && op <= 26;
  CHmsPoc poc;
  GmIso4 pocIso = riso(1.0f);
  GmVec3 pocSpeed = rv();
  bool pocOn = rng() % 2;
  CHmsZone *pocZone = rng() % 3 == 0 ? nullptr : base;
  if (isPoc) {
    poc.zone = pocZone;
    poc.location = pocIso;
    poc.speed = pocSpeed;
    poc.isOn = pocOn;
  }
  if (op == 27) {
    // SetCollisionManagerZone on a zone that is bound to collision zone 0 and holds no corpus:
    // the zone is detached from zone 0 and attached to collision zone 1.
    CHmsZoneDynamic *empty = new CHmsZoneDynamic();
    H.zones.push_back(empty);
    G_buffers.push_back(&empty->collisionBuffer_);
    empty->SetCollisionManagerZone(*H.collZones[0]);
    zi = (int)H.zones.size() - 1;
    zone = empty;
    base = empty;
    cz = 1;
  }
  // Water planes already in the zone (the duplicate test of AppendWaterPlaneEq).
  if (rng() % 2) {
    int planes = 1 + (int)(rng() % 2);
    for (int k = 0; k < planes; ++k)
      base->AppendWaterPlaneEq({(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-2, 2)});
  }
  GmVec4 plane{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-2, 2)};
  if (rng() % 2 && !zone->waterPlaneEqs_.empty()) plane = zone->waterPlaneEqs_[0];  // near-duplicate
  long fieldIx = H.fields.empty() ? -1 : (long)(rng() % H.fields.size());
  Enc in;
  encWorld(in, false);
  Enc out;
  std::string name;
  H.trace.clear();
  if (isPoc) {
    in.opt(zoneIdBase(pocZone));
    in.iso(pocIso);
    in.v3(pocSpeed);
    in.b(pocOn);
  }
  switch (op) {
    case 0: {
      name = "CHmsZone.CorpusChangeCat";
      // A category with members; the index is inside it; the new category is another one.
      int oldCat = catWithMembers;
      size_t idx = rng() % zone->corpusesByCategory_.categories_[oldCat].size();
      int newCat = (oldCat + 1 + (int)(rng() % 4)) % (int)zone->corpusesByCategory_.categories_.size();
      in.u(zi); in.u(idx); in.u(oldCat); in.u(newCat);
      zone->CorpusChangeCat(idx, (EHmsCorpusCat)oldCat, (EHmsCorpusCat)newCat);
      encWorld(out, true);
      break;
    }
    case 1: {
      name = "CHmsZone.ChangeCorpusCategory";
      int newCat = (int)(rng() % zone->corpusesByCategory_.categories_.size());
      in.u(zi); in.u((uint64_t)corpusIx); in.u(newCat);
      zone->ChangeCorpusCategory(*corpus, (EHmsCorpusCat)newCat);
      encWorld(out, true);
      break;
    }
    case 2: case 3: {
      name = op == 2 ? "CHmsZone.CorpusChangeBuild" : "CHmsZone.CorpusChangeLightEmitter";
      int enabled = (int)(rng() % 2);
      in.u(zi); in.u((uint64_t)corpusIx); in.u((uint64_t)enabled);
      if (op == 2) zone->CorpusChangeBuild(corpus, enabled);
      else zone->CorpusChangeLightEmitter(corpus, enabled);
      encWorld(out, true);
      break;
    }
    case 4: case 5: {
      name = op == 4 ? "CHmsZone.AddField" : "CHmsZone.RemoveField";
      if (fieldIx < 0) return;
      in.u(zi); in.u((uint64_t)fieldIx);
      if (op == 4) zone->AddField(H.fields[fieldIx]);
      else zone->RemoveField(H.fields[fieldIx]);
      encWorld(out, true);
      break;
    }
    case 6: {
      name = "CHmsZoneDynamic.AddCorpus";
      in.u(zi); in.u((uint64_t)corpusIx);
      zone->AddCorpus(corpus);
      encWorld(out, true);
      break;
    }
    case 7: {
      name = "CHmsZone.AddCorpus";
      in.u(zi); in.u((uint64_t)corpusIx);
      base->CHmsZone::AddCorpus(corpus);
      encWorld(out, true);
      break;
    }
    case 8: {
      name = "CHmsZone.RemoveCorpus";
      in.u(zi); in.u((uint64_t)corpusIx);
      base->CHmsZone::RemoveCorpus(corpus);
      encWorld(out, true);
      break;
    }
    case 9: {
      name = "CHmsZoneDynamic.RemoveCorpus";
      in.u(zi); in.u((uint64_t)corpusIx);
      zone->RemoveCorpus(corpus);
      encWorld(out, true);
      break;
    }
    case 10: {
      name = "CHmsZoneDynamic.ResetSimulationState";
      in.u(zi);
      zone->ResetSimulationState();
      encWorld(out, true);
      break;
    }
    case 11: case 27: {
      name = "CHmsZoneDynamic.SetCollisionManagerZone";
      in.u(zi); in.u((uint64_t)cz);
      zone->SetCollisionManagerZone(*H.collZones[cz]);
      encWorld(out, true);
      break;
    }
    case 12: {
      name = "CHmsZone.AppendWaterPlaneEq";
      in.u(zi); in.v4(plane);
      bool ok = base->AppendWaterPlaneEq(plane);
      encWorld(out, true);
      out.b(ok);
      break;
    }
    case 13: {
      name = "CHmsZone.WaterPlaneEqCount/WaterPlaneEqAt";
      size_t k = rng() % 3;
      in.u(zi); in.u(k);
      out.u(base->WaterPlaneEqCount());
      const GmVec4 *p = base->WaterPlaneEqAt(k);
      out.b(p != nullptr);
      if (p) out.v4(*p);
      break;
    }
    case 16: {
      name = "CHmsZoneDynamic.GetCollisionZone";
      in.u(zi);
      out.opt(collZoneId(zone->GetCollisionZone()));
      break;
    }
    case 17: {
      name = "CHmsZone.WaterZone";
      in.u(zi);
      const CHmsZone *cbase = base;
      const CSceneVehicleWaterZone *w = cbase->WaterZone();
      out.b(w != nullptr);
      if (w) out.b(w->enabled);
      break;
    }
    case 18: {
      name = "CHmsZoneDynamic.BindCollisionManager";
      in.u(zi); in.u((uint64_t)cz);
      zone->BindCollisionManager(*H.collZones[cz]);
      encWorld(out, true);
      break;
    }
    case 19: {
      name = "CHmsZoneDynamic.UnbindCollisionManager";
      in.u(zi); in.u((uint64_t)cz);
      zone->UnbindCollisionManager(*H.collZones[cz]);
      encWorld(out, true);
      break;
    }
    case 20: {
      name = "CHmsPoc.GetLocation";
      const GmIso4 *l = poc.GetLocation();
      out.opt(l ? 0 : -1);
      if (l) out.iso(*l);
      break;
    }
    case 21: {
      name = "CHmsPoc.SetLocation";
      GmIso4 nl = riso(2.0f);
      in.iso(nl);
      poc.SetLocation(nl);
      break;
    }
    case 22: {
      name = "CHmsPoc.SetZone";
      GmIso4 nl = riso(2.0f);
      CHmsZone *nz = rng() % 2 ? base : nullptr;
      in.opt(zoneIdBase(nz)); in.iso(nl);
      poc.SetZone(nz, nl);
      break;
    }
    case 23: {
      name = "CHmsPoc.SwitchOn";
      poc.SwitchOn();
      break;
    }
    case 24: {
      name = "CHmsPoc.SwitchOff";
      poc.SwitchOff();
      break;
    }
    case 25: {
      name = "CHmsPoc.ctor";
      CHmsPoc fresh;
      out.opt(-1);
      out.iso(*fresh.GetLocation());
      out.v3(fresh.speed);
      out.b(fresh.isOn);
      break;
    }
    case 26: {
      name = "CHmsZoneElem.GetLocation";
      CHmsZoneElem elem;
      out.b(elem.GetLocation() != nullptr);
      break;
    }
    default: break;
  }
  if (isPoc) {
    // The poc state after the operation is part of the output.
    out.opt(zoneIdBase(poc.zone));
    out.iso(poc.location);
    out.v3(poc.speed);
    out.b(poc.isOn);
  }
  (void)fieldIx;
  emit(name, in, out);
}


// ---- group W: water zone (collision_zone.cpp, CSceneVehicleWaterZone) -----------------------------
static void encWater(Enc &e, const CSceneVehicleWaterZone &wz) {
  e.b(wz.enabled);
  e.f(wz.waterMap.cellSize_.x); e.f(wz.waterMap.cellSize_.y);
  e.f(wz.waterMap.origin_.x); e.f(wz.waterMap.origin_.y);
  e.u(wz.waterMap.dimensions_.x); e.u(wz.waterMap.dimensions_.y);
  e.u((uint32_t)wz.waterMap.outsideValue_);
  e.u(wz.waterMap.cells_.size());
  for (unsigned char c : wz.waterMap.cells_) e.u(c);
  e.f(wz.surfaceHeight);
  e.f(wz.secondaryCullHeight);
}

// Random occupancy grid; sometimes inconsistent (exercises the Disable path of Configure).
static WaterOccupancyGrid randOccupancy(bool *consistent) {
  WaterOccupancyGrid g;
  g.cellSize = {(float)U(0.5, 4.0), (float)U(0.5, 4.0)};
  g.origin = {(float)U(-4, 4), (float)U(-4, 4)};
  g.dimensions = {(uint32_t)(1 + rng() % 5), (uint32_t)(1 + rng() % 4)};
  g.outside = (WaterOccupancy)(rng() % 2);
  size_t n = (size_t)g.dimensions.x * g.dimensions.y;
  size_t cellsN = rng() % 6 == 0 ? n + 1 : (rng() % 6 == 0 && n > 1 ? n - 1 : n);
  for (size_t k = 0; k < cellsN; ++k) g.cells.push_back((WaterOccupancy)(rng() % 2));
  *consistent = true;
  if (rng() % 2) {
    // Plane map: planes and per-cell plane indices (in range or not).
    int planes = (int)(rng() % 4);
    for (int k = 0; k < planes; ++k) g.planes.push_back({(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-2, 2)});
    g.outsidePlaneIndex = (uint8_t)(rng() % (planes + 2));
    for (size_t k = 0; k < cellsN; ++k) g.planeIndices.push_back((uint8_t)(rng() % (planes + 2)));
    if (rng() % 6 == 0 && !g.planeIndices.empty()) g.planeIndices.pop_back();  // size mismatch
  }
  return g;
}

static void encOccupancy(Enc &e, const WaterOccupancyGrid &g) {
  e.v2(g.cellSize); e.v2(g.origin);
  e.u(g.dimensions.x); e.u(g.dimensions.y);
  e.u(g.outside == WaterOccupancy::Water ? 1 : 0);
  e.u(g.cells.size());
  for (WaterOccupancy c : g.cells) e.u(c == WaterOccupancy::Water ? 1 : 0);
  e.u(g.outsidePlaneIndex);
  e.u(g.planeIndices.size());
  for (uint8_t p : g.planeIndices) e.u(p);
  e.u(g.planes.size());
  for (const GmVec4 &p : g.planes) e.v4(p);
}

static void caseWater(int op) {
  resetHeap();
  if (op == 5) buildScene({1, 1, false});   // the zone-level case needs a collision zone in the heap
  bool consistent = true;
  WaterOccupancyGrid occ = randOccupancy(&consistent);
  float surf = (float)U(-2, 2), cull = (float)U(-1, 3);
  GmVec2 sample{(float)U(-5, 5), (float)U(-5, 5)};
  float lower = (float)U(-3, 1), upper = (float)U(-1, 3);
  CSceneVehicleWaterZone wz;
  Enc in;
  encWorld(in, false);
  std::string name;
  Enc out;
  switch (op) {
    case 0: {
      name = "CSceneVehicleWaterZone.ctor";
      encWater(out, wz);
      break;
    }
    case 1: {
      name = "CSceneVehicleWaterZone.Configure";
      encOccupancy(in, occ); in.f(surf); in.f(cull);
      wz.Configure(occ, surf, cull);
      encWater(out, wz);
      break;
    }
    case 2: {
      name = "CSceneVehicleWaterZone.Disable";
      encOccupancy(in, occ); in.f(surf); in.f(cull);
      wz.Configure(occ, surf, cull);
      wz.Disable();
      encWater(out, wz);
      break;
    }
    case 3: {
      name = "CSceneVehicleWaterZone.AcceptsRegion";
      encOccupancy(in, occ); in.f(surf); in.f(cull);
      in.v2(sample); in.f(lower); in.f(upper);
      wz.Configure(occ, surf, cull);
      out.b(wz.AcceptsRegion(sample, lower, upper));
      break;
    }
    case 4: {
      name = "CSceneVehicleWaterZone.SurfaceHeight";
      encOccupancy(in, occ); in.f(surf); in.f(cull);
      wz.Configure(occ, surf, cull);
      out.f(wz.SurfaceHeight());
      break;
    }
    default: {
      name = "CHmsCollisionManager::SZone::ConfigureWater";
      // Zone-level Configure: the zone's water zone, then the full water state (after the heap).
      encOccupancy(in, occ); in.f(surf); in.f(cull);
      G_cz->ConfigureWater(occ, surf, cull);
      encWorld(out, false);
      encWater(out, G_cz->waterZone);
      break;
    }
  }
  emit(name, in, out);
}

// ---- group F: pure helpers (collision_pair_schedule.h, collision_groups.cpp, collision_response) --
static void caseHelpers(int op) {
  resetHeap();
  switch (op) {
    case 0: {
      // CollisionPairSchedule: Include / RemoveSource / RemoveTarget / SetEnabled / IsEnabled / Clear.
      buildScene({3, 0, false});
      CollisionPairSchedule sched;
      int n = (int)(rng() % 6);
      for (int k = 0; k < n; ++k)
        sched.pairs_.push_back({H.corpuses[rng() % H.corpuses.size()], H.corpuses[rng() % H.corpuses.size()], rng() % 2 == 0});
      Enc in;
      encWorld(in, false);
      encSchedule(in, sched);
      int which = (int)(rng() % 6);
      CHmsCorpus *s = H.corpuses[rng() % H.corpuses.size()];
      CHmsCorpus *t = H.corpuses[rng() % H.corpuses.size()];
      bool en = rng() % 2;
      in.u((uint64_t)which); in.u((uint64_t)corpusId(s)); in.u((uint64_t)corpusId(t)); in.u(en);
      Enc out;
      switch (which) {
        case 0: sched.Include(*s, *t); break;
        case 1: sched.RemoveSource(*s); break;
        case 2: sched.RemoveTarget(*t); break;
        case 3: sched.SetEnabled(*s, *t, en); break;
        case 4: out.b(sched.IsEnabled(*s, *t)); break;
        default: sched.Clear(); break;
      }
      encSchedule(out, sched);
      emit("CollisionPairSchedule", in, out);
      break;
    }
    case 1: {
      GmBoxAligned box;
      box.center = rv();
      box.halfExtents = {rf(), rf(), rf()};
      if (rng() % 3 == 0) box.halfExtents.y = box.halfExtents.x;  // ties
      Enc in; in.v3(box.center); in.v3(box.halfExtents);
      Enc out; out.u((uint32_t)box.LongestAxis());
      emit("GmBoxAligned.LongestAxis", in, out);
      break;
    }
    case 2: {
      // The default group pairs and their count.
      Enc in; in.u(0);
      Enc out;
      u32 count = 0;
      const CHmsItem::SHmsCollisionGroupPair *table = CHmsItem::DefaultCollisionGroupPairs(&count);
      out.u(count);
      for (u32 k = 0; k < count; ++k) {
        out.u(table[k].groupA); out.u(table[k].groupB);
        out.b(table[k].solveImpulse); out.b(table[k].contactHandlerForGroupA); out.b(table[k].contactHandlerForGroupB);
      }
      emit("CHmsItem.DefaultCollisionGroupPairs", in, out);
      break;
    }
    default: {
      // Response without arguments: the zone's own buffer (collisionBuffer_).
      buildScene({2, 1, true});
      int cnt = (int)(rng() % 4);
      G_zone->collisionBuffer_.Clear();
      for (int k = 0; k < cnt; ++k) G_zone->collisionBuffer_.collisions.push_back(randSceneCollision());
      Enc in;
      encWorld(in, false);
      H.trace.clear();
      G_zone->ComputeCollisionResponse();
      Enc out;
      encWorld(out, true);
      emit("CHmsZoneDynamic.ComputeCollisionResponse()", in, out);
      break;
    }
  }
}



// ---- group X: destructors (~CHmsZoneDynamic, ~SZone) ----------------------------------------------
static void caseDtor(int op) {
  resetHeap();
  SceneSpec spec;
  spec.bodies = 2 + (int)(rng() % 2);
  spec.statics = 1;
  spec.children = false;
  buildScene(spec);
  Enc in;
  Enc out;
  std::string name;
  if (op == 0) {
    // ~CHmsZoneDynamic: corpora removed, detached from the bound collision zone, fields dropped.
    name = "CHmsZoneDynamic.~CHmsZoneDynamic";
    CHmsZoneDynamic *z = new CHmsZoneDynamic();
    H.zones.push_back(z);
    G_buffers.push_back(&z->collisionBuffer_);
    z->SetCollisionManagerZone(*G_cz);
    for (int k = 0; k < 2; ++k) {
      CHmsCorpus *c = H.corpuses[rng() % H.corpuses.size()];
      z->AddCorpus(c);
    }
    for (int k = 0; k < 1 + (int)(rng() % 2); ++k) {
      CHmsForceField *f = new CHmsForceField();
      H.fields.push_back(f);
      H.fieldKinds.push_back(0);
      z->AddField(f);
    }
    encWorld(in, false);
    in.u((uint64_t)H.zones.size() - 1);
    H.trace.clear();
    G_markZone = (long)H.zones.size() - 1;
    delete z;
    encWorld(out, true);
  } else {
    // ~SZone: the registered corpora lose their registration; the bound zones are unbound.
    name = "CHmsCollisionManager::SZone.~SZone";
    auto *cz = new CHmsCollisionManager::SZone(9, G_manager);
    H.collZones.push_back(cz);
    CHmsZoneDynamic *z = H.zones[0];
    (void)z;
    for (int k = 0; k < 2; ++k) cz->AddCorpus(H.corpuses[rng() % H.corpuses.size()]);
    encWorld(in, false);
    in.u((uint64_t)H.collZones.size() - 1);
    H.trace.clear();
    G_markColl = (long)H.collZones.size() - 1;
    delete cz;
    encWorld(out, true);
  }
  emit(name, in, out);
}


// SHmsPhysicalContact::SetLocalRelativeSpeedForCollisionResponse (collision_contact_payload.cpp).
static void caseSetRelSpeed(int n) {
  for (int i = 0; i < n; ++i) {
    buildScene({2, 1, true});
    CHmsPhysicalContact ct = randContact();
    CHmsCorpus *c = H.corpuses[rng() % H.corpuses.size()];
    long ci = corpusId(c);
    GmVec3 rel = rv();
    Enc in;
    encWorld(in, false);
    encContact(in, &ct);
    in.u((uint64_t)ci); in.v3(rel);
    ct.SetLocalRelativeSpeedForCollisionResponse(c, rel);
    Enc out;
    encContact(out, &ct);
    emit("CHmsPhysicalContact.SetLocalRelativeSpeedForCollisionResponse", in, out);
  }
}

// CHmsZone::GetCollisionZone of a base-class zone (returns null).
static void caseBaseZone(int n) {
  for (int i = 0; i < n; ++i) {
    resetHeap();
    CHmsZone *base = new CHmsZone();
    Enc in;
    encWorld(in, false);
    Enc out;
    out.b(base->GetCollisionZone() != nullptr);
    emit("CHmsZone.GetCollisionZone", in, out);
  }
}

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 20;
  const char *only = argc > 2 ? argv[2] : nullptr;
  auto want = [&](const char *name) { return !only || std::strcmp(only, name) == 0; };
  if (want("sort")) caseBufferSort(n);
  if (want("compare")) caseCompareSort(n);
  if (want("negate")) caseNegate(n);
  if (want("bufops")) caseBufferOps(n);
  if (want("merge")) caseMerge(n);
  if (want("bind")) caseBindActors(n);
  if (want("body")) caseBody(n);
  if (want("contacts")) caseContacts(n);
  if (want("splitclamp")) caseSplitClamp(n);
  if (want("solve")) caseSolveOps(n);
  if (want("step")) casePhysicsStep(std::max(4, n / 4));
  if (want("zone")) {
    // COLL_ZOP=<op> runs one zone operation only (for isolating a failure).
    int forced = std::getenv("COLL_ZOP") ? std::atoi(std::getenv("COLL_ZOP")) : -1;
    for (int i = 0; i < 3 * std::max(n, 42); ++i) caseZoneOp(forced >= 0 ? forced : i % 42);
  }
  if (want("reg")) for (int i = 0; i < 2 * std::max(n, 28); ++i) caseRegOp(i % 28);
  if (want("water")) for (int i = 0; i < n; ++i) caseWater(i % 6);
  if (want("helpers")) for (int i = 0; i < n; ++i) caseHelpers(i % 4);
  if (want("dtor")) for (int i = 0; i < n; ++i) caseDtor(i % 2);
  if (want("setrel")) caseSetRelSpeed(n);
  if (want("basezone")) caseBaseZone(n);
  return 0;
}
