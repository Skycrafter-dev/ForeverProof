// Out-of-lane definitions for the collision generator (harness/coll_vectors.cpp).
//
// Three kinds of content:
//  1. Registration accessors of CHmsCorpus, copied verbatim from
//     ForeverValidator simulation/runtime/replay_vehicle_body.cpp (the replay runtime owns
//     these bodies; the collision lane calls them through the corpus registration).
//  2. CPlugTree / CPlugSolid / CPlugPhysicalObject members. The rendering and scene lanes
//     (plug_tree*.cpp, plug_solid.cpp) pull in the whole fid/shader/visual system, so only the
//     members the collision code reads are real: flags (state_), the children vector, the
//     collision tree pointer and the physical parameters. Every other virtual of CPlugTree is
//     present for the vtable and aborts if called, so an unexpected call fails loudly.
//  3. Water-visual and optimized-CPU members: they are reached only by Zone_UpdateWaterHeights
//     (the water candidate iterators report no candidates) and by the optimized-CPU backend
//     (out of scope, see COLL_STATUS.md). Both abort when called.
#include <cstdlib>
#include <memory>
#include <vector>

#define private public
#define protected public
#include "engine/core/cmw_nod.h"
#include "engine/core/mw_id.h"
#include "engine/rendering/plug.h"
#include "engine/rendering/plug_tree.h"
#include "engine/rendering/plug_shader.h"
#include "engine/rendering/plug_visual.h"
#include "engine/scene/plug_solid.h"
#include "engine/scene/plug_physical_object.h"
#include "engine/scene/scene_mobil.h"
#include "engine/physics/dynamics/hms_corpus.h"
#include "engine/physics/dynamics/hms_item.h"
#include "engine/physics/collision/hms_collision_manager.h"
#include "engine/physics/world/hms_zone.h"
#undef protected
#undef private

// ---- 1. CHmsCorpus registration (verbatim from replay_vehicle_body.cpp) ---------------------

CHmsCorpus::CHmsCorpus(void) = default;

CHmsCorpus::~CHmsCorpus(void) {
    DetachFromWorld();
}

void CHmsCorpus::SetItem(CHmsItem *newItem) {
    if (item == newItem) {
        return;
    }
    if (item != nullptr) {
        item->RemoveCorpus(this);
    }
    item = newItem;
    if (item != nullptr) {
        item->AddCorpus(this);
    }
}

void CHmsCorpus::DetachFromWorld(void) {
    if (zone_ != nullptr) {
        zone_->RemoveCorpus(this);
    }
    if (collisionManagerZone != nullptr) {
        collisionManagerZone->RemoveCorpus(this);
    }
    SetItem(nullptr);
}

CHmsZone *CHmsCorpus::OwningZone(void) const {
    return zone_;
}

void CHmsCorpus::BindCollisionManagerRegistration(
        CHmsCollisionManagerSZone &managerZone,
        CHmsCollisionManagerSGroup *managerGroup,
        CHmsCorpusId id) {
    collisionManagerZone = &managerZone;
    collisionManagerGroup = managerGroup;
    collisionManagerId = id;
}

void CHmsCorpus::ClearCollisionManagerRegistration(
        const CHmsCollisionManagerSZone &managerZone) {
    if (collisionManagerZone != &managerZone) {
        return;
    }
    collisionManagerZone = nullptr;
    collisionManagerGroup = nullptr;
    collisionManagerId = {};
}

CHmsCollisionManagerSZone *
CHmsCorpus::RegisteredCollisionManagerZone(void) const {
    return collisionManagerZone;
}

CHmsCollisionManagerSGroup *
CHmsCorpus::RegisteredCollisionManagerGroup(void) const {
    return collisionManagerGroup;
}

// ---- 2. CPlugTree / CPlugSolid / CPlugPhysicalObject ------------------------------------------

CPlugTree::CPlugTree(void) {
    localIso.SetIdentity();
}

CPlugTree::~CPlugTree(void) = default;

const CPlugTree::SFlags &CPlugTree::State(void) const {
    return state_;
}

void CPlugTree::ApplyLoadedState(const SFlags &state) {
    state_ = state;
}

bool CPlugTree::UsesLocation(void) const {
    return state_.usesLocation;
}

unsigned long CPlugTree::GetChildCount(void) const {
    return static_cast<unsigned long>(children.size());
}

CPlugTree *CPlugTree::GetChild(unsigned long index) const {
    return index < children.size() ? children[index].get() : nullptr;
}

#define COLL_STUB_ABORT(...) __VA_ARGS__ { std::abort(); }
COLL_STUB_ABORT(CPlugTree *CPlugTree::GetChildToRenderMip(void) const)
COLL_STUB_ABORT(CPlugTree *CPlugTree::GetLastChild(void) const)
COLL_STUB_ABORT(const CMwId *CPlugTree::MwGetId(void) const)
COLL_STUB_ABORT(CPlugTree *CPlugTree::GetPlugFromId(const CMwId &id))
COLL_STUB_ABORT(CPlugTree *CPlugTree::GetPlugFromModelId(const CMwId &modelId))
COLL_STUB_ABORT(void CPlugTree::DeleteAllChilds(void))
COLL_STUB_ABORT(void CPlugTree::DeleteChildPtr(CPlugTree *child))
COLL_STUB_ABORT(void CPlugTree::SetChild(CPlugTree *child, unsigned long index))
COLL_STUB_ABORT(CPlugTree *CPlugTree::DetachChildPtr(CPlugTree *child))
COLL_STUB_ABORT(CPlugTree *CPlugTree::DetachChild(unsigned long index))
COLL_STUB_ABORT(void CPlugTree::DeleteChild(unsigned long index))
COLL_STUB_ABORT(void CPlugTree::AddChild(CPlugTree *child))
COLL_STUB_ABORT(unsigned long CPlugTree::GetChildIndex(CPlugTree *child))
COLL_STUB_ABORT(void CPlugTree::DeleteAllVolatileChilds(void))
COLL_STUB_ABORT(unsigned long CPlugTree::GetRecursiveVertexCount(int requireVisible, int lastVisualMipOnly) const)
COLL_STUB_ABORT(void CPlugTree::Generate(int flags))
COLL_STUB_ABORT(void CPlugTree::ApplyFidParameters(const CSystemFidParameters *currentParameters, CSystemFidParameters *outParameters, CFastBuffer<CMwNod::SManuallyLoadedFid> &manuallyLoadedFids))
COLL_STUB_ABORT(void CPlugTree::CopyFromModel(const CPlugTree *source, int deepCopy))
COLL_STUB_ABORT(void CPlugTree::DisconnectThisFromModel(int duplicatePolicy, unsigned long disconnectMask))
COLL_STUB_ABORT(CPlugTree *CPlugTree::InternalRecursiveCreate(CPlugTreeCloneFactory cloneFactory, int includeResolvable, CPlugTree *outRoot) const)
COLL_STUB_ABORT(int CPlugTree::UpdateBoundingBox(int flags))
COLL_STUB_ABORT(void CPlugTree::GetOptimizedGroups(CFastBuffer<SPlugTreeOptimGroup *> &groups, const SPlugTreeOptimCriteria &criteria, const SPlugTreeOptimTravel &travel))
COLL_STUB_ABORT(void CPlugTree::GenerateOptimizedTree(CPlugTree *&outTree, const SPlugTreeOptimCriteria &criteria))
COLL_STUB_ABORT(int CPlugTree::GetDecorationBoundingBox(int flags, GmBoxAligned &out) const)
COLL_STUB_ABORT(CPlugVisual *CPlugTree::Visual(void) const)
COLL_STUB_ABORT(void CPlugTree::GetThisToRootTransfo(GmIso4 &out, int includeLocal, CPlugTree *stopAt) const)
#undef COLL_STUB_ABORT

// Water shader iteration: no shader is reported, so Zone_UpdateWaterHeights finds no provider.
CPlugTree::CIteratorTree::CIteratorTree(CPlugTree *tree, EMode mode) {
    (void)tree;
    (void)mode;
}
bool CPlugTree::CIteratorTree::HasNext(void) const { return false; }
CPlugTree::CIteratorShader::CIteratorShader(CPlugTree *tree, CPlugTree::CIteratorTree::EMode mode)
    : CIteratorTree(tree, mode) {}
CPlugShader *CPlugTree::CIteratorShader::GetNextShader(CPlugTree **outTree) {
    (void)outTree;
    return nullptr;
}

CPlug::CPlug(void) = default;
CPlug::~CPlug(void) = default;

CPlugSolid::CPlugSolid(void) = default;
CPlugSolid::~CPlugSolid(void) = default;
CPlugTree *CPlugSolid::CollisionTree(void) const {
    return collisionTree_.get();
}
void CPlugSolid::SetTree(CPlugTree *tree, int refreshFlags) {
    (void)refreshFlags;
    collisionTree_.reset(tree);
}
void CPlugSolid::CreateDefaultData(void) { std::abort(); }


CHmsDyna::CHmsDyna(void) = default;
CHmsDyna::~CHmsDyna(void) = default;
CPlugMaterial::CPlugMaterial() {}
CPlugMaterial::~CPlugMaterial(void) {}
CPlugMaterial::SDeviceMat::~SDeviceMat(void) {}

// ---- 3. Water visuals and optimized CPU --------------------------------------------------------

bool CPlugVisual::HasRenderableGeometry(void) const { std::abort(); }
const GmBoxAligned &CPlugVisual::BoundingBox(void) const { std::abort(); }
CPlugBitmapRender *CPlugShader::FindBitmapRenderByClassId(unsigned long, CPlugBitmap **, CPlugBitmapAddress **) { std::abort(); }
u32 CPlugShader::ArchiveFlags(void) const { std::abort(); }

void CSceneMobil::OnPhysicsItemDestroyed(CHmsItem &item) { (void)item; }

void CHmsCollisionManager::SZone::DetectCollisionsCorpusOptimizedCpu(
        CHmsCollisionBuffer &collisionBuffer, CHmsCorpus *corpus) {
    (void)collisionBuffer;
    (void)corpus;
    std::abort();
}

void GmCollision_Ellipsoid_Mesh_OptimizedCpu(const LocatedGmSurf &a, const LocatedGmSurf &b, CGmCollisionBuffer &out) {
    (void)a;
    (void)b;
    (void)out;
    std::abort();
}
