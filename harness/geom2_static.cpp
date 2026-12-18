// Differential vectors for the static collision octree (static_collision_octree.cpp).
// Its own translation unit: its anonymous-namespace helpers share names with the mesh
// octree's (mesh_octree.cpp is in geom2_vectors.cpp). Prints the same line format.
// Keep the input order identical to Tests/Geom2Vectors.lean (StaticOctree section).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <bitset>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#define private public
#include "engine/core/binary32_math.h"
#include "engine/core/gm_types.h"
#include "engine/physics/geometry/geometry_helpers.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/gm_octree.h"
#include "engine/physics/collision/hms_collision_manager.h"
#include "engine/physics/geometry/static_collision_octree.cpp"

using Cell = CHmsCollisionManager::SColOctreeCell;

static std::mt19937_64 rng(9191);
static double U(double a, double b) { std::uniform_real_distribution<double> d(a, b); return d(rng); }
static uint32_t bits(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
static float rf() {
    switch (rng() % 10) {
    case 0: return 0.0f;
    case 1: return -0.0f;
    case 2: return (float)U(-1e-3, 1e-3);
    case 3: return (float)U(-1000, 1000);
    default: return (float)U(-2, 2);
    }
}
static GmVec3 rvs(float s) { return {(float)U(-s, s), (float)U(-s, s), (float)U(-s, s)}; }
static GmBoxAligned rbox(float s) {
    GmBoxAligned b;
    b.center = rvs(s);
    b.halfExtents = {(float)U(0.0, s), (float)U(0.0, s), (float)U(0.0, s)};
    if (rng() % 12 == 0) b.halfExtents.y = -1.0f;
    return b;
}
static GmIso4 riso(float s) {
    GmIso4 t;
    GmQuat q{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)};
    float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (l > 1e-3f) { q.w /= l; q.x /= l; q.y /= l; q.z /= l; } else { q.w = 1; q.x = q.y = q.z = 0; }
    t.rotation.Set(q);
    t.translation = rvs(s);
    return t;
}

// Opaque payload pointers: ids 1..200 map to distinct addresses in three pools.
alignas(64) static unsigned char surfPool[256 * 64];
alignas(64) static unsigned char treePool[256 * 64];
alignas(64) static unsigned char corpusPool[256 * 64];
static uint32_t idOf(const void *p, const unsigned char *pool) {
    return (uint32_t)(((const unsigned char *)p - pool) / 64);
}

struct Line { std::string name; std::vector<uint32_t> in, out; };
static void w(std::vector<uint32_t> &o, uint32_t u) { o.push_back(u); }
static void w(std::vector<uint32_t> &o, float f) { o.push_back(bits(f)); }
static void w(std::vector<uint32_t> &o, bool b) { o.push_back(b ? 1u : 0u); }
static void w(std::vector<uint32_t> &o, const GmVec3 &v) { w(o, v.x); w(o, v.y); w(o, v.z); }
static void w(std::vector<uint32_t> &o, const GmMat3 &m) { w(o, m.basisX); w(o, m.basisY); w(o, m.basisZ); }
static void w(std::vector<uint32_t> &o, const GmIso4 &t) { w(o, t.rotation); w(o, t.translation); }
static void w(std::vector<uint32_t> &o, const GmBoxAligned &b) { w(o, b.center); w(o, b.halfExtents); }
// Static cell: subtree count, bounds, has-surface flag, payload (location, surface, tree, corpus).
static void wCell(std::vector<uint32_t> &o, const Cell &c) {
    w(o, (uint32_t)c.SubtreeEntryCount());
    w(o, c.Bounds());
    bool has = c.ContainsSurface();
    w(o, has);
    if (has) {
        const auto &s = c.SurfaceData();
        w(o, s.location);
        w(o, idOf(s.surface, surfPool));
        w(o, idOf(s.tree, treePool));
        w(o, idOf(s.corpus, corpusPool));
    }
}
static void wCells(std::vector<uint32_t> &o, const std::vector<Cell> &c) {
    w(o, (uint32_t)c.size());
    for (const auto &x : c) wCell(o, x);
}
static void emit(const Line &l) {
    printf("%s", l.name.c_str());
    for (auto x : l.in) printf(" %08x", x);
    printf(" ;");
    for (auto x : l.out) printf(" %08x", x);
    printf("\n");
}
#define CASE(NAME) for (int i = 0; i < n; i++) { Line L; L.name = NAME; auto &IN = L.in; auto &OUT = L.out; (void)IN; (void)OUT;
#define END emit(L); }

// A surface cell with random ids (1..200) for its pointers.
static Cell randSurfaceCell(uint32_t tag) {
    (void)tag;
    uint32_t a = 1 + rng() % 200, b = 1 + rng() % 200, c = 1 + rng() % 200;
    GmIso4 loc = riso(1.0f);
    return Cell::Surface(rbox(1.5f), loc,
                         *reinterpret_cast<CPlugSurface *>(surfPool + 64 * a),
                         *reinterpret_cast<CPlugTree *>(treePool + 64 * b),
                         *reinterpret_cast<CHmsCorpus *>(corpusPool + 64 * c));
}
static std::vector<Cell> randSources(int k) {
    std::vector<Cell> out;
    for (int i = 0; i < k; i++) out.push_back(randSurfaceCell((uint32_t)i));
    return out;
}
static std::vector<Cell> randInitCells(int k) {
    std::vector<Cell> out;
    for (int i = 0; i < k; i++) {
        Cell c = Cell::Branch(rbox(1.0f));
        c.SetSubtreeEntryCount((uint32_t)(1 + rng() % 4));
        out.push_back(c);
    }
    return out;
}

int geom2StaticMain(int argc, char **argv) {
    const int N = argc > 1 ? std::atoi(argv[1]) : 2000;
    const int H = std::max(1, N / 10);
    { int n = H * 2;
      CASE("StaticOctree.BuildOctreeRecurse")
        auto init = randInitCells(1 + (int)(rng() % 2));   // the root always exists (Build appends it)
        auto src = randSources((int)(rng() % 9));
        wCells(IN, init); wCells(IN, src);
        GmOctree<Cell> oct; oct.entries_ = init;
        u32 cnt = oct.BuildOctreeRecurse(src);
        w(OUT, cnt); wCells(OUT, oct.entries_);
      END }
    { int n = H * 2;
      CASE("StaticOctree.BuildBintreeRecurse")
        auto init = randInitCells(1 + (int)(rng() % 2));   // the root always exists (Build appends it)
        auto src = randSources((int)(rng() % 12));
        u32 depth = (u32)(rng() % 3), maxDepth = (u32)(rng() % 6), minLeaf = (u32)(rng() % 4);
        float vt = (rng() % 3 == 0) ? (float)U(0.0, 1.0) : 0.0f;
        wCells(IN, init); wCells(IN, src);
        w(IN, depth); w(IN, maxDepth); w(IN, minLeaf); w(IN, vt);
        GmOctree<Cell> oct; oct.entries_ = init;
        u32 cnt = oct.BuildBintreeRecurse(src, depth, maxDepth, minLeaf, vt);
        w(OUT, cnt); wCells(OUT, oct.entries_);
      END }
    { int n = H * 2;
      CASE("StaticOctree.Build")
        bool bin = (rng() % 3) != 0;
        u32 maxDepth = (u32)(rng() % 5), minLeaf = (u32)(rng() % 4);
        float vt = (rng() % 3 == 0) ? (float)U(0.0, 1.0) : 0.0f;
        auto src = randSources((int)(rng() % 12));
        w(IN, bin); w(IN, maxDepth); w(IN, minLeaf); w(IN, vt);
        wCells(IN, src);
        GmOctree<Cell> oct;
        oct.Build(src, bin ? 1 : 0, maxDepth, minLeaf, vt);
        wCells(OUT, oct.entries_);
      END }
    { int n = N;
      CASE("SColOctreeCell.Branch")
        GmBoxAligned b = rbox(1.0f);
        w(IN, b);
        wCell(OUT, Cell::Branch(b));
      END }
    { int n = N;
      CASE("SColOctreeCell.Surface")
        GmBoxAligned b = rbox(1.0f); GmIso4 loc = riso(1.0f);
        uint32_t a = 1 + rng() % 200, t = 1 + rng() % 200, c = 1 + rng() % 200;
        w(IN, b); w(IN, loc); w(IN, a); w(IN, t); w(IN, c);
        wCell(OUT, Cell::Surface(b, loc, *reinterpret_cast<CPlugSurface *>(surfPool + 64 * a),
                                 *reinterpret_cast<CPlugTree *>(treePool + 64 * t),
                                 *reinterpret_cast<CHmsCorpus *>(corpusPool + 64 * c)));
      END }
    { int n = N;
      CASE("SColOctreeCell.Accessors")
        Cell c = (rng() % 2) ? randSurfaceCell(0) : Cell::Branch(rbox(1.0f));
        wCell(IN, c);
        w(OUT, c.Bounds());
        w(OUT, (uint32_t)c.SubtreeEntryCount());
        w(OUT, c.ContainsSurface());
      END }
  return 0;
}
