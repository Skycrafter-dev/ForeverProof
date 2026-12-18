// Differential vectors for the mesh / surface / plug-surface geometry module (geom2).
// Each line: <name> <input words...> ; <output words...>   (hex; floats as raw bits)
//
// The module sources (mesh_octree.cpp, mesh_collision_queries.cpp,
// surface_mesh_invariants.cpp, surface_shape_dispatch.cpp, plug_surface*.cpp) are
// #included so that their file-local helpers are reachable. The static octree
// (static_collision_octree.cpp) has its own translation unit: its helper names
// clash with the mesh octree's. `private`/`protected` are made public for this
// generator only.
// Keep the input order identical to Tests/Geom2Vectors.lean.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <new>
#include <optional>
#include <random>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>
#include <bitset>

#define private public
#define protected public
#include "engine/core/binary32_math.h"
#include "engine/core/gm_types.h"
#include "engine/physics/collision/gm_collision_buffer.h"
#include "engine/physics/geometry/geometry_helpers.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/gmsurf_collision.h"
#include "engine/physics/geometry/gmsurf_mesh_pair_query.h"
#include "engine/physics/geometry/physics_tolerances.h"
#include "engine/physics/geometry/plug_surface.h"
#include "engine/physics/geometry/plug_surface_material_library.h"
#include "engine/game/surface_material.h"
#include "engine/physics/geometry/mesh_octree.cpp"
#include "engine/physics/geometry/mesh_collision_queries.cpp"
#include "engine/physics/geometry/surface_mesh_invariants.cpp"
#include "engine/physics/geometry/surface_shape_dispatch.cpp"
#include "engine/physics/geometry/plug_surface.cpp"
#include "engine/physics/geometry/plug_surface_geometry.cpp"
#include "engine/physics/geometry/plug_surface_collision.cpp"
#include "engine/physics/geometry/plug_surface_material.cpp"
#include "engine/physics/geometry/plug_surface_material_library.cpp"

// ---- support bodies from outside the module (see harness/build_geom2.sh) ----
// GmBoxAligned::LongestAxis (engine/physics/collision/collision_groups.cpp), copied unchanged.
GmAxis GmBoxAligned::LongestAxis(void) const {
    GmAxis axis = GmAxis::X;
    float longest = halfExtents.x;
    if (halfExtents.y > longest) {
        axis = GmAxis::Y;
        longest = halfExtents.y;
    }
    if (halfExtents.z > longest) {
        axis = GmAxis::Z;
    }
    return axis;
}

// GmCollision_Ellipsoid_Mesh_OptimizedCpu lives in simulation/backends/optimized_cpu (outside
// this module). The plug glue is tested with this substitute, and the Lean side is given the
// ellipsoid query of the module (GmCollision_Ellipsoid_Mesh) in the same position.
int GmCollision_Ellipsoid_Mesh_OptimizedCpu(const LocatedGmSurf &e, const LocatedGmSurf &m,
                                            CGmCollisionBuffer &b) {
    return GmCollision_Ellipsoid_Mesh(e, m, b);
}

// ---- random inputs -------------------------------------------------------
static std::mt19937_64 rng(7171);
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
static GmVec3 rv() { return {rf(), rf(), rf()}; }
static GmVec3 rvs(float s) { return {(float)U(-s, s), (float)U(-s, s), (float)U(-s, s)}; }
static GmVec3 runit() {
    GmVec3 v{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)};
    float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (l < 1e-3f) return {0, 1, 0};
    return {v.x / l, v.y / l, v.z / l};
}
static GmMat3 rrot() {
    GmQuat q{(float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)};
    float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (l > 1e-3f) { q.w /= l; q.x /= l; q.y /= l; q.z /= l; } else { q.w = 1; q.x = q.y = q.z = 0; }
    GmMat3 m; m.Set(q); return m;
}
static GmIso4 riso(float s) {
    GmIso4 t;
    t.rotation = rrot();
    if (rng() % 4 == 0) t.rotation.SetIdentity();
    t.translation = rvs(s);
    return t;
}
static GmLocalMaterialIndex lmat() { return GmLocalMaterialIndex::FromIndex((uint16_t)(rng() % 5)); }
static EPlugSurfaceMaterialId rmatId() { return (EPlugSurfaceMaterialId)(rng() % 31); }
static GmBoxAligned rbox(float s) {
    GmBoxAligned b;
    b.center = rvs(s);
    b.halfExtents = {(float)U(0.0, s), (float)U(0.0, s), (float)U(0.0, s)};
    if (rng() % 12 == 0) {                          // invalid extent: exercises validation
        float *axis[3] = {&b.halfExtents.x, &b.halfExtents.y, &b.halfExtents.z};
        *axis[rng() % 3] = -1.0f;
    }
    return b;
}

// ---- output --------------------------------------------------------------
struct Line { std::string name; std::vector<uint32_t> in, out; };
static void w(std::vector<uint32_t> &o, uint32_t u) { o.push_back(u); }
static void w(std::vector<uint32_t> &o, int v) { o.push_back((uint32_t)v); }
static void w(std::vector<uint32_t> &o, float f) { o.push_back(bits(f)); }
static void w(std::vector<uint32_t> &o, bool b) { o.push_back(b ? 1u : 0u); }
static void w(std::vector<uint32_t> &o, const GmVec3 &v) { w(o, v.x); w(o, v.y); w(o, v.z); }
static void w(std::vector<uint32_t> &o, const GmMat3 &m) { w(o, m.basisX); w(o, m.basisY); w(o, m.basisZ); }
static void w(std::vector<uint32_t> &o, const GmIso4 &t) { w(o, t.rotation); w(o, t.translation); }
static void w(std::vector<uint32_t> &o, const GmBoxAligned &b) { w(o, b.center); w(o, b.halfExtents); }
static void w(std::vector<uint32_t> &o, GmLocalMaterialIndex m) { w(o, (uint32_t)m.Index()); }
static void w(std::vector<uint32_t> &o, GmAxis a) { w(o, (uint32_t)a); }
static void wTri(std::vector<uint32_t> &o, const GmSurfMeshTriangle &t) {
    w(o, t.normal); w(o, t.planeDistance);
    w(o, (uint32_t)t.vertexIndex[0]); w(o, (uint32_t)t.vertexIndex[1]); w(o, (uint32_t)t.vertexIndex[2]);
    w(o, t.material);
}
static void wCell(std::vector<uint32_t> &o, const GmMeshOctreeCell &c) {
    w(o, (uint32_t)c.SubtreeEntryCount());
    w(o, c.Bounds());
    bool leaf = c.ContainsTriangle();
    w(o, leaf);
    w(o, leaf ? (uint32_t)c.TriangleIndex() : 0u);
}
static void wPoly(std::vector<uint32_t> &o, const GmSurfPolygon &p) {
    w(o, (uint32_t)p.vertexCount);
    for (int i = 0; i < 4; i++) w(o, p.vertices[i]);
    w(o, p.normal); w(o, p.backSide);
}
static void wMesh(std::vector<uint32_t> &o, const GmSurfMesh &m) {
    w(o, (uint32_t)m.vertices.size());
    for (const auto &v : m.vertices) w(o, v);
    w(o, (uint32_t)m.triangles.size());
    for (const auto &t : m.triangles) wTri(o, t);
    w(o, (uint32_t)m.octreeCells.size());
    for (const auto &c : m.octreeCells) wCell(o, c);
}
// Surface kinds: 0 sphere, 1 ellipsoid, 2 box, 3 polygon, 4 mesh. Then material, payload.
static void wSurf(std::vector<uint32_t> &o, const GmSurf *s) {
    if (auto p = dynamic_cast<const GmSurfSphere *>(s)) { w(o, 0u); w(o, s->material); w(o, p->radius); return; }
    if (auto p = dynamic_cast<const GmSurfEllipsoid *>(s)) { w(o, 1u); w(o, s->material); w(o, p->radii); return; }
    if (auto p = dynamic_cast<const GmSurfBox *>(s)) { w(o, 2u); w(o, s->material); w(o, p->center); w(o, p->halfExtents); return; }
    if (auto p = dynamic_cast<const GmSurfPolygon *>(s)) { w(o, 3u); w(o, s->material); wPoly(o, *p); return; }
    auto p = dynamic_cast<const GmSurfMesh *>(s);
    w(o, 4u); w(o, s->material); wMesh(o, *p);
}
static void wOptSurf(std::vector<uint32_t> &o, const GmSurf *s) {
    w(o, s != nullptr);
    if (s) wSurf(o, s);
}
// Located surface: surface, iso, enabled.
struct LocIn {
    std::unique_ptr<GmSurf> surf;
    GmIso4 iso;
    bool enabled = true;
    LocatedGmSurf view() const {
        LocatedGmSurf l;
        l.surf = surf.get(); l.iso = &iso; l.enabled = enabled;
        return l;
    }
};
static void wLoc(std::vector<uint32_t> &o, const LocIn &l) {
    wSurf(o, l.surf.get());
    w(o, l.iso);
    w(o, l.enabled);
}
// Contact buffer.
struct VecBuf : CGmCollisionBuffer {
    std::vector<GmCollision> v;
    GmCollision &GetCollision(unsigned long index) override { return v[index]; }
    GmCollision &AddCollision(void) override { v.emplace_back(); return v.back(); }
    unsigned long GetCurrentCount(void) override { return v.size(); }
};
static void wCol(std::vector<uint32_t> &o, const GmCollision &c) {
    w(o, c.separation); w(o, c.impulseNormal); w(o, c.contactPoint);
    w(o, c.localMaterialA); w(o, c.localMaterialB);
    w(o, (uint32_t)c.materialA); w(o, (uint32_t)c.materialB);
    w(o, c.sphereMergePrimary);
    w(o, c.extraNegated);
}
static void wBuf(std::vector<uint32_t> &o, const std::vector<GmCollision> &v) {
    w(o, (uint32_t)v.size());
    for (const auto &c : v) wCol(o, c);
}
static void randBuf(std::vector<GmCollision> &v, int k) {
    for (int i = 0; i < k; i++) {
        GmCollision c;
        c.separation = rv(); c.impulseNormal = rv(); c.contactPoint = rv();
        c.localMaterialA = lmat(); c.localMaterialB = lmat();
        c.materialA = rmatId(); c.materialB = rmatId();
        c.sphereMergePrimary = (rng() % 2) == 0;
        c.extraNegated = rv();
        v.push_back(c);
    }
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

// ---- static parts of the mesh octree (cells, sources) ---------------------
static SMeshOctreeCell randTriCell(uint32_t idx) {
    return SMeshOctreeCell::Triangle(rbox(1.5f), idx);
}
static void wCells(std::vector<uint32_t> &o, const std::vector<SMeshOctreeCell> &c) {
    w(o, (uint32_t)c.size());
    for (const auto &x : c) wCell(o, x);
}
static std::vector<SMeshOctreeCell> randSources(int k) {
    std::vector<SMeshOctreeCell> out;
    for (int i = 0; i < k; i++) out.push_back(randTriCell((uint32_t)i));
    return out;
}
static std::vector<SMeshOctreeCell> randInitCells(int k) {
    std::vector<SMeshOctreeCell> out;
    for (int i = 0; i < k; i++) {
        SMeshOctreeCell c = SMeshOctreeCell::Branch(rbox(1.0f));
        c.SetSubtreeEntryCount((uint32_t)(1 + rng() % 4));
        out.push_back(c);
    }
    return out;
}

// ---- mesh and surface generators ------------------------------------------
// Random triangle soup, built through SetGeometry (planes and octree generated).
static GmSurfMesh *mkSoupMesh(int nv, int nt, float scale) {
    std::vector<GmVec3> verts;
    for (int i = 0; i < nv; i++) verts.push_back(rvs(scale));
    std::vector<GmSurfMeshTriangle> tris;
    for (int t = 0; t < nt; t++) {
        GmSurfMeshTriangle tr;
        tr.vertexIndex = {(uint32_t)(rng() % nv), (uint32_t)(rng() % nv), (uint32_t)(rng() % nv)};
        tr.material = lmat();
        tris.push_back(tr);
    }
    GmSurfMesh *m = new GmSurfMesh();
    m->SetGeometry(verts, tris, {}, GmSurfMesh::PlaneSource::Generated);
    return m;
}
// Slope-like quad strip: an nx by ny height grid, two triangles per quad.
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
// A mesh with random shape kind (0 soup, 1 strip, 2 boxes as 12-triangle cubes).
static GmSurfMesh *mkMesh(int kind) {
    if (kind == 1) return mkStripMesh(2 + rng() % 4, 1 + rng() % 4, (float)U(0.3, 1.0));
    if (kind == 2) {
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
    return mkSoupMesh(3 + rng() % 12, 1 + rng() % 16, (float)U(0.5, 2.0));
}
// Random polygon with 3 or 4 vertices (planar, around a random centre).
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
    for (int k = count; k < 4; k++) p->vertices[k] = rv();
    p->backSide = (rng() % 3) == 0;
    p->material = lmat();
    p->ComputeNormalFromVertices();
    return p;
}
// Random surface of a kind (0 sphere, 1 ellipsoid, 2 box, 3 polygon, 4 mesh).
static std::unique_ptr<GmSurf> mkSurf(int kind) {
    switch (kind) {
    case 0: {
        auto *s = new GmSurfSphere();
        s->radius = (float)U(0.05, 1.5);
        s->material = lmat();
        return std::unique_ptr<GmSurf>(s);
    }
    case 1: {
        auto *s = new GmSurfEllipsoid();
        s->radii = {(float)U(0.1, 1.5), (float)U(0.1, 1.5), (float)U(0.1, 1.5)};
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
    default: return std::unique_ptr<GmSurf>(mkMesh((int)(rng() % 3)));
    }
}
// Located surface with a random placement (rotation mostly, enabled mostly).
static LocIn randLoc(int kind, float spread) {
    LocIn l;
    l.surf = mkSurf(kind);
    l.iso = riso(spread);
    l.enabled = (rng() % 8) != 0;
    return l;
}

// ---- plug surface states ----------------------------------------------------
static void wGeom(std::vector<uint32_t> &o, const CPlugSurfaceGeom &g) {
    w(o, g.HasDefaultData());
    w(o, g.Bounds());
    wOptSurf(o, g.Surface());
}
static void wPlug(std::vector<uint32_t> &o, const CPlugSurface &s) {
    w(o, s.geom != nullptr);
    if (s.geom != nullptr) wGeom(o, *s.geom.Get());
    w(o, (uint32_t)s.materials.size());
    for (const auto &m : s.materials) {
        w(o, m.Get() != nullptr);
        w(o, (uint32_t)(m.Get() ? m.Get()->SurfaceMaterialId() : (EPlugSurfaceMaterialId)0));
    }
}
// A geometry node with an optional surface (the surface is moved in).
static CMwNodRef<CPlugSurfaceGeom> randGeom(bool withSurf, int kind) {
    auto *g = new CPlugSurfaceGeom();
    if (rng() % 5 == 0) g->SetHasDefaultData(false);
    if (withSurf) g->SetGmSurf(mkSurf(kind));
    else g->SetGmSurf(nullptr);
    if (rng() % 6 == 0) g->SetGmSurf(nullptr);
    return CMwNodRef<CPlugSurfaceGeom>(g);
}
static CPlugMaterial *mkMaterial(EPlugSurfaceMaterialId id) {
    auto *m = new CPlugMaterial();
    m->SetSurfaceMaterialId(id);
    return m;
}
// A random plug surface: geometry present or not, materials with random ids.
static void randPlug(CPlugSurface &s, bool allMaterialsPresent, int matCount) {
    if (rng() % 5 != 0) {
        int kind = (int)(rng() % 5);
        s.SetGeometry(randGeom(rng() % 6 != 0, kind).Get());
        // keep the node alive for the whole process
    }
    s.SetMaterialCount((u32)matCount);
    for (int i = 0; i < matCount; i++) {
        if (!allMaterialsPresent && rng() % 4 == 0) continue;
        s.SetMaterialAt((u32)i, mkMaterial(rmatId()));
    }
}

// Located pair: two plug surfaces with isos.
static void wFirstSecond(std::vector<uint32_t> &o, const CPlugSurface &a, const GmIso4 &ia,
                         const CPlugSurface &b, const GmIso4 &ib) {
    wPlug(o, a); w(o, ia); wPlug(o, b); w(o, ib);
}

// ---- state builders for plug tests ----------------------------------------
// A geometry node with explicit state (flags, bounds and optional surface moved in).
static CPlugSurfaceGeom *mkGeomState(bool hd, GmBoxAligned box, std::unique_ptr<GmSurf> surf) {
    auto *g = new CPlugSurfaceGeom();
    g->hasDefaultData_ = hd;
    g->bounds_ = box;
    g->gmSurf.reset(surf.release());
    return g;
}
// A plug surface built from a state: optional geometry node, materials (id or null).
static CPlugSurface mkPlugState(CPlugSurfaceGeom *geom, const std::vector<int> &matIds) {
    CPlugSurface s;
    if (geom) s.SetGeometry(geom);
    s.SetMaterialCount((u32)matIds.size());
    for (size_t i = 0; i < matIds.size(); i++)
        if (matIds[i] >= 0) s.SetMaterialAt((u32)i, mkMaterial((EPlugSurfaceMaterialId)matIds[i]));
    return s;
}
// Random plug state; `valid` keeps every material present and inside the 5-entry range
// that the random local-material indices use.
static CPlugSurface randPlugState(bool valid) {
    CPlugSurfaceGeom *geom = nullptr;
    if (valid || rng() % 5 != 0) {
        auto surf = mkSurf((int)(rng() % 5));
        bool hd = (rng() % 5) != 0;
        GmBoxAligned box = rbox(1.0f);
        geom = mkGeomState(hd, box, nullptr);
        if (rng() % 4 != 0) geom->SetGmSurf(std::move(surf));
    }
    std::vector<int> ids;
    int count = valid ? 5 : (int)(rng() % 7);
    for (int i = 0; i < count; i++) {
        if (!valid && rng() % 4 == 0) ids.push_back(-1);
        else ids.push_back((int)rmatId());
    }
    return mkPlugState(geom, ids);
}
static void wGeomState(std::vector<uint32_t> &o, const CPlugSurfaceGeom *g) {
    w(o, g != nullptr);
    if (g) wGeom(o, *g);
}

// The static collision octree vectors live in geom2_static.cpp (separate translation unit).
int geom2StaticMain(int argc, char **argv);

int main(int argc, char **argv) {
    const int N = argc > 1 ? std::atoi(argv[1]) : 2000;       // cheap cases
    const int H = std::max(1, N / 10);                         // mesh and collision cases

    // ===== BoxAligned helpers (gm_bounds.cpp, collision_groups.cpp) =====
    { int n = N;
      CASE("GmBoxAligned.TestInter")
        GmBoxAligned a = rbox(1.5f), b = rbox(1.5f);
        w(IN, a); w(IN, b);
        w(OUT, a.TestInter(b) != 0);
      END }
    { int n = N;
      CASE("GmBoxAligned.Union")
        GmBoxAligned a = rbox(1.5f), b = rbox(1.5f);
        w(IN, a); w(IN, b);
        GmBoxAligned r = a; r.Union(b);
        w(OUT, r);
      END }
    { int n = N;
      CASE("GmBoxAligned.Mult")
        GmBoxAligned a = rbox(1.5f); GmIso4 t = riso(1.0f);
        w(IN, a); w(IN, t);
        GmBoxAligned r = a; r.Mult(t);
        w(OUT, r);
      END }
    { int n = N;
      CASE("GmBoxAligned.LongestAxis")
        GmBoxAligned a = rbox(1.5f);
        w(IN, a);
        w(OUT, a.LongestAxis());
      END }

    // ===== GmOctree<SMeshOctreeCell> (mesh_octree.cpp) =====
    { int n = N;
      CASE("GmOctree.BuildOctreeRecurse")
        auto init = randInitCells((int)(rng() % 3));
        auto src = randSources((int)(rng() % 9));
        wCells(IN, init); wCells(IN, src);
        GmMeshOctree oct; oct.cells = init;
        u32 cnt = oct.BuildOctreeRecurse((u32)src.size(), src.data());
        w(OUT, cnt); wCells(OUT, oct.cells);
      END }
    { int n = H * 2;
      CASE("GmOctree.BuildBintreeRecurse")
        auto init = randInitCells((int)(rng() % 3));
        auto src = randSources((int)(rng() % 12));
        u32 depth = (u32)(rng() % 3), maxDepth = (u32)(rng() % 6), minLeaf = (u32)(rng() % 4);
        float vt = (rng() % 3 == 0) ? (float)U(0.0, 1.0) : 0.0f;
        wCells(IN, init); wCells(IN, src);
        w(IN, depth); w(IN, maxDepth); w(IN, minLeaf); w(IN, vt);
        GmMeshOctree oct; oct.cells = init;
        u32 cnt = oct.BuildBintreeRecurse((u32)src.size(), src.data(), depth, maxDepth, minLeaf, vt);
        w(OUT, cnt); wCells(OUT, oct.cells);
      END }
    { int n = H * 2;
      CASE("GmOctree.Build")
        bool bin = (rng() % 3) != 0;
        u32 maxDepth = (u32)(rng() % 5), minLeaf = (u32)(rng() % 4);
        float vt = (rng() % 3 == 0) ? (float)U(0.0, 1.0) : 0.0f;
        auto src = randSources((int)(rng() % 12));
        w(IN, bin); w(IN, maxDepth); w(IN, minLeaf); w(IN, vt);
        wCells(IN, src);
        GmMeshOctree oct;
        oct.Build((u32)src.size(), src.data(), bin ? 1 : 0, maxDepth, minLeaf, vt);
        wCells(OUT, oct.cells);
      END }
    { int n = N;
      CASE("GmOctree.Cells")
        auto cells = randInitCells((int)(rng() % 4));
        wCells(IN, cells);
        GmMeshOctree oct; oct.cells = cells;
        wCells(OUT, oct.Cells());
      END }
    { int n = N;
      CASE("GmOctree.TakeCells")
        auto cells = randInitCells((int)(rng() % 4));
        wCells(IN, cells);
        GmMeshOctree oct; oct.cells = cells;
        auto taken = oct.TakeCells();
        wCells(OUT, taken);
      END }
    { int n = N;
      CASE("SMeshOctreeCell.Branch")
        GmBoxAligned b = rbox(1.0f);
        w(IN, b);
        wCell(OUT, SMeshOctreeCell::Branch(b));
      END }
    { int n = N;
      CASE("SMeshOctreeCell.Triangle")
        GmBoxAligned b = rbox(1.0f); u32 idx = (u32)(rng() % 9);
        w(IN, b); w(IN, idx);
        wCell(OUT, SMeshOctreeCell::Triangle(b, idx));
      END }
    { int n = N;
      CASE("SMeshOctreeCell.SetBounds")
        SMeshOctreeCell c = (rng() % 2) ? randTriCell((u32)(rng() % 5)) : SMeshOctreeCell::Branch(rbox(1.0f));
        GmBoxAligned b = rbox(1.0f);
        wCell(IN, c); w(IN, b);
        c.SetBounds(b);
        wCell(OUT, c);
      END }
    { int n = N;
      CASE("SMeshOctreeCell.SetSubtreeEntryCount")
        SMeshOctreeCell c = (rng() % 2) ? randTriCell((u32)(rng() % 5)) : SMeshOctreeCell::Branch(rbox(1.0f));
        u32 count = (u32)(rng() % 9);
        wCell(IN, c); w(IN, count);
        c.SetSubtreeEntryCount(count);
        wCell(OUT, c);
      END }
    { int n = N;
      CASE("SMeshOctreeCell.Accessors")
        SMeshOctreeCell c = (rng() % 2) ? randTriCell((u32)(rng() % 5)) : SMeshOctreeCell::Branch(rbox(1.0f));
        wCell(IN, c);
        w(OUT, c.Bounds());
        w(OUT, c.ContainsTriangle());
        w(OUT, c.ContainsTriangle() ? (u32)c.TriangleIndex() : 0u);
        w(OUT, (u32)c.SubtreeEntryCount());
      END }

    // ===== mesh queries (mesh_collision_queries.cpp) =====
    { int n = H;
      CASE("SSphereMeshCollide.EmitFeatureCollision")
        GmVec3 center = rvs(1.0f); float radius = (float)U(0.05, 1.2);
        GmLocalMaterialIndex matA = lmat(), matB = lmat();
        GmVec3 triN = runit(); GmVec3 feature = rvs(1.5f);
        float minDistSq = (rng() % 2) ? PhysicsTolerance::SurfaceDirectionLengthSquared : PhysicsTolerance::CollisionDistance;
        bool require = (rng() % 2) == 0;
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 3));
        w(IN, center); w(IN, radius); w(IN, matA); w(IN, triN); w(IN, matB);
        w(IN, feature); w(IN, minDistSq); w(IN, require);
        wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        SSphereMeshCollide ctx = {&vb, center, radius, matA, triN, matB};
        int hit = ctx.EmitFeatureCollision(feature, minDistSq, require);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("SSphereMeshCollide.EmitEndpointBCollision")
        GmVec3 center = rvs(1.0f); float radius = (float)U(0.05, 1.2);
        GmLocalMaterialIndex matA = lmat(), matB = lmat();
        GmVec3 triN = runit(); GmVec3 feature = rvs(1.5f);
        float minDistance = (rng() % 2) ? PhysicsTolerance::SurfaceDirectionLengthSquared : PhysicsTolerance::CollisionDistance;
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 3));
        w(IN, center); w(IN, radius); w(IN, matA); w(IN, triN); w(IN, matB);
        w(IN, feature); w(IN, minDistance);
        wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        SSphereMeshCollide ctx = {&vb, center, radius, matA, triN, matB};
        int hit = ctx.EmitEndpointBCollision(feature, minDistance);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("SSphereMeshCollide.CollideTriangle")
        GmVec3 center = rvs(1.0f); float radius = (float)U(0.05, 1.5);
        GmLocalMaterialIndex matA = lmat(), matB = lmat();
        GmVec3 triN = runit();
        GmVec3 v[3] = {rvs(1.2f), rvs(1.2f), rvs(1.2f)};
        if (rng() % 3 == 0) { // near-plane triangle so that the contact branches are reached
            GmVec3 base = center.z > 0 ? GmVec3{center.x, center.y, center.z - 0.5f} : center;
            for (auto &p : v) { p = {base.x + (float)U(-1.2, 1.2), base.y + (float)U(-1.2, 1.2), base.z - (float)U(-0.2, 0.2)}; }
        }
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 3));
        w(IN, center); w(IN, radius); w(IN, matA); w(IN, triN); w(IN, matB);
        w(IN, v[0]); w(IN, v[1]); w(IN, v[2]);
        wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        SSphereMeshCollide ctx = {&vb, center, radius, matA, triN, matB};
        int hit = ctx.CollideTriangle(v);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = N;
      CASE("TransformMeshCollisionsToWorldForGmSurf")
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 4));
        u32 firstNew = (u32)(pre.empty() ? 0 : rng() % (pre.size() + 1));
        GmIso4 iso = riso(1.0f);
        wBuf(IN, pre); w(IN, firstNew); w(IN, iso);
        VecBuf vb; vb.v = pre;
        TransformMeshCollisionsToWorldForGmSurf(vb, firstNew, iso);
        wBuf(OUT, vb.v);
      END }
    { int n = N;
      CASE("TransformEllipsoidMeshCollisionsToWorldForGmSurf")
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 4));
        u32 firstNew = (u32)(pre.empty() ? 0 : rng() % (pre.size() + 1));
        GmIso4 a = riso(1.0f), b = riso(1.0f);
        wBuf(IN, pre); w(IN, firstNew); w(IN, a); w(IN, b);
        VecBuf vb; vb.v = pre;
        TransformEllipsoidMeshCollisionsToWorldForGmSurf(vb, firstNew, a, b);
        wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("GmCollision_Sphere_Mesh")
        LocIn s = randLoc(0, 1.5f);
        LocIn m = randLoc(4, 1.2f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wLoc(IN, s); wLoc(IN, m); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int hit = GmCollision_Sphere_Mesh(s.view(), m.view(), vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("GmCollision_Sphere_Mesh_OptimizedCpu")
        LocIn s = randLoc(0, 1.5f);
        LocIn m = randLoc(4, 1.2f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wLoc(IN, s); wLoc(IN, m); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int hit = GmCollision_Sphere_Mesh_OptimizedCpu(s.view(), m.view(), vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("GmCollision_Ellipsoid_Mesh")
        LocIn e = randLoc(1, 1.5f);
        LocIn m = randLoc(4, 1.2f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wLoc(IN, e); wLoc(IN, m); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int hit = GmCollision_Ellipsoid_Mesh(e.view(), m.view(), vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("GmCollision_Box_Mesh")
        LocIn b = randLoc(2, 1.5f);
        LocIn m = randLoc(4, 1.2f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wLoc(IN, b); wLoc(IN, m); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int hit = GmCollision_Box_Mesh(b.view(), m.view(), vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = N;
      CASE("OptimizedCpuBoundsIntersect")
        GmBoxAligned q = rbox(1.5f), c = rbox(1.5f);
        w(IN, q); w(IN, c);
        w(OUT, OptimizedCpuBoundsIntersect(q, c));
      END }

    // ===== surface dispatch (surface_shape_dispatch.cpp, GmCollision::Neg) =====
    { int n = N;
      CASE("GmCollision.Neg")
        std::vector<GmCollision> one; randBuf(one, 1);
        wCol(IN, one[0]);
        GmCollision c = one[0]; c.Neg();
        wCol(OUT, c);
      END }
    { int n = N;
      CASE("FinishReversedCollision")
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 4));
        u32 firstNew = (u32)(pre.empty() ? 0 : rng() % (pre.size() + 1));
        bool collided = (rng() % 2) == 0;
        w(IN, firstNew); w(IN, collided); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int r = FinishReversedCollision(firstNew, collided ? 1 : 0, vb);
        w(OUT, r != 0); wBuf(OUT, vb.v);
      END }
    { int n = N;
      CASE("GmSurfSphere.GetSphereBoundingBox")
        GmSurfSphere s; s.radius = (float)U(0.0, 2.0);
        w(IN, s.radius);
        GmBoxAligned out = rbox(1.0f);
        s.GetSphereBoundingBox(out);
        w(OUT, out);
      END }
    { int n = N;
      CASE("GmSurfEllipsoid.GetEllipsoidBoundingBox")
        GmSurfEllipsoid s; s.radii = rv();
        w(IN, s.radii);
        GmBoxAligned out = rbox(1.0f);
        s.GetEllipsoidBoundingBox(out);
        w(OUT, out);
      END }
    { int n = H;
      CASE("GmSurf.GetBoundingBox")
        auto s = mkSurf((int)(rng() % 5));
        GmBoxAligned old = rbox(1.0f);
        wSurf(IN, s.get()); w(IN, old);
        GmBoxAligned out = old;
        s->GetBoundingBox(out);
        w(OUT, out);
      END }
    { int n = N;
      CASE("GmSurf.UsesSphereContactBuffer")
        auto s = mkSurf((int)(rng() % 4));
        wSurf(IN, s.get());
        w(OUT, s->UsesSphereContactBuffer());
      END }
    { int n = N;
      CASE("GmSurf.GetRollingRadius")
        auto s = mkSurf((int)(rng() % 4));
        float old = (float)U(-3, 3);
        wSurf(IN, s.get()); w(IN, old);
        float out = old;
        int r = s->GetRollingRadius(out);
        w(OUT, r != 0); w(OUT, out);
      END }
    { int n = H;
      CASE("GmSurfMesh.GetMeshBoundingBox")
        GmSurfMesh m;
        auto vs = std::vector<GmVec3>(); int nv = (int)(rng() % 6);
        for (int i = 0; i < nv; i++) vs.push_back(rv());
        std::vector<GmSurfMeshTriangle> ts; int nt = (int)(rng() % 4);
        for (int t = 0; t < nt && nv > 0; t++) { GmSurfMeshTriangle tr; tr.vertexIndex = {(uint32_t)(rng()%nv),(uint32_t)(rng()%nv),(uint32_t)(rng()%nv)}; ts.push_back(tr); }
        std::vector<SMeshOctreeCell> cs = (rng() % 2) ? randInitCells((int)(rng() % 3)) : std::vector<SMeshOctreeCell>{};
        m.vertices = vs; m.triangles = ts; m.octreeCells = cs;
        wMesh(IN, m);
        GmBoxAligned out = rbox(1.0f);
        m.GetMeshBoundingBox(out);
        w(OUT, out);
      END }
    { int n = H;
      CASE("GmSurf.ComputeCollision")
        LocIn a = randLoc((int)(rng() % 5), 1.5f);
        LocIn b = randLoc((int)(rng() % 5), 1.5f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wLoc(IN, a); wLoc(IN, b); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        int hit = GmSurf::ComputeCollision(a.view(), b.view(), vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }

    // ===== mesh invariants (surface_mesh_invariants.cpp) =====
    { int n = H;
      CASE("GmSurfMesh.SetGeometry")
        // self mesh (state before the call), new vertices/triangles/cells, plane source
        GmSurfMesh self;
        int kind = (int)(rng() % 3);
        std::unique_ptr<GmSurfMesh> base(mkMesh(kind));
        self.vertices = base->vertices; self.triangles = base->triangles; self.octreeCells = base->octreeCells;
        std::vector<GmVec3> verts = base->vertices;
        std::vector<GmSurfMeshTriangle> tris = base->triangles;
        std::vector<SMeshOctreeCell> cells = base->octreeCells;
        int mode = (int)(rng() % 6);
        if (mode == 0) { // a stored octree with one corrupted cell
            if (!cells.empty()) cells[rng() % cells.size()].SetSubtreeEntryCount((u32)(rng() % 5));
        } else if (mode == 1) { // out-of-range vertex index: must be rejected
            if (!tris.empty()) tris[0].vertexIndex[0] = (uint32_t)(verts.size() + rng() % 3);
        } else if (mode == 2) { // no stored octree: the builder runs
            cells.clear();
        } else if (mode == 3) { // empty geometry
            verts.clear(); tris.clear(); cells.clear();
        }
        u32 planeSource = (u32)(rng() % 2);
        wMesh(IN, self);
        w(IN, (u32)verts.size()); for (auto &v : verts) w(IN, v);
        w(IN, (u32)tris.size()); for (auto &t : tris) wTri(IN, t);
        w(IN, (u32)cells.size()); for (auto &c : cells) wCell(IN, c);
        w(IN, planeSource);
        bool ok = self.SetGeometry(verts, tris, cells,
                                   planeSource == 0 ? GmSurfMesh::PlaneSource::Generated
                                                    : GmSurfMesh::PlaneSource::Archived);
        w(OUT, ok); wMesh(OUT, self);
      END }
    { int n = H;
      CASE("GmSurfMesh.BuildOctree")
        GmSurfMesh m;
        std::unique_ptr<GmSurfMesh> base(mkMesh((int)(rng() % 3)));
        m.vertices = base->vertices; m.triangles = base->triangles; m.octreeCells = {};
        if (rng() % 4 == 0) m.triangles.clear();
        wMesh(IN, m);
        m.BuildOctree();
        wMesh(OUT, m);
      END }
    { int n = H;
      CASE("GmSurfMesh.ClearGeometry")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        wMesh(IN, *m);
        m->ClearGeometry();
        wMesh(OUT, *m);
      END }
    { int n = H;
      CASE("GmSurfMesh.RefreshDerivedGeometry")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        // perturb the planes and the octree so that the refresh has work to do
        for (auto &t : m->triangles) t.normal = rv();
        if (!m->octreeCells.empty()) m->octreeCells.pop_back();
        wMesh(IN, *m);
        m->RefreshDerivedGeometry();
        wMesh(OUT, *m);
      END }
    { int n = H;
      CASE("GmSurfMesh.TranslateVerticesAbove")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        float thr = (float)U(-1, 1), delta = (float)U(-0.5, 0.5);
        wMesh(IN, *m); w(IN, thr); w(IN, delta);
        m->TranslateVerticesAbove(thr, delta);
        wMesh(OUT, *m);
      END }
    { int n = H;
      CASE("GmSurfMesh.TransformByNOMat")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        GmIso4 t = riso(1.0f);
        wMesh(IN, *m); w(IN, t);
        m->TransformByNOMat(t);
        wMesh(OUT, *m);
      END }
    { int n = H;
      CASE("ValidateOctreeNode")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        std::vector<SMeshOctreeCell> cells = m->octreeCells;
        int mode = (int)(rng() % 8);
        if (!cells.empty()) {
            size_t k = rng() % cells.size();
            if (mode == 1) cells[k].SetSubtreeEntryCount((u32)(rng() % 6));        // counts, incl. 0
            if (mode == 2) {                                                       // bounds of a leaf, maybe invalid
                std::vector<size_t> leaves;   // direct children of the root (reached from node 0)
                for (size_t c = 1; c < cells[0].SubtreeEntryCount() && c < cells.size(); c += cells[c].SubtreeEntryCount())
                    if (cells[c].ContainsTriangle()) leaves.push_back(c);
                if (!leaves.empty()) {
                    GmBoxAligned bb = rbox(1.0f);
                    if (rng() % 2 == 0) {                 // tiny box at the root centre: inside its parent, misses the corners
                        bb.center = cells[0].Bounds().center;
                        bb.halfExtents = {1e-4f, 1e-4f, 1e-4f};
                    }
                    if (rng() % 3 == 0) bb.halfExtents.x = std::nanf("");
                    cells[leaves[rng() % leaves.size()]].SetBounds(bb);
                }
            }
            if (mode == 3 && cells[k].ContainsTriangle())                          // index out of range
                cells[k] = SMeshOctreeCell::Triangle(cells[k].Bounds(), (u32)(m->triangles.size() + rng() % 2));
            if (mode == 4 && cells[k].ContainsTriangle())                          // duplicate triangle
                cells[k] = SMeshOctreeCell::Triangle(cells[k].Bounds(), 0u);
            if (mode == 5 && !cells[0].ContainsTriangle())                         // root branch with one entry
                cells[0].SetSubtreeEntryCount(1u);
            if (mode == 6 && cells[k].ContainsTriangle())                          // leaf with a count
                cells[k].SetSubtreeEntryCount((u32)(2 + rng() % 3));
        }
        size_t nodeCount = cells.size();
        u32 nodeIndex = (u32)(nodeCount == 0 || rng() % 4 == 0 ? 0 : rng() % (nodeCount + 1));
        if (mode == 2) nodeIndex = 0;
        u32 containingEnd = (u32)(nodeCount == 0 ? 1 : rng() % (nodeCount + 3));   // may exceed cells.size()
        std::vector<bool> refs(m->triangles.size());
        for (size_t i = 0; i < refs.size(); i++) refs[i] = (rng() % 4) == 0;
        wCells(IN, cells);
        w(IN, (u32)m->vertices.size()); for (auto &v : m->vertices) w(IN, v);
        w(IN, (u32)m->triangles.size()); for (auto &t : m->triangles) wTri(IN, t);
        w(IN, nodeIndex); w(IN, containingEnd);
        w(IN, (u32)refs.size()); for (bool b : refs) w(IN, b);
        bool ok = ValidateOctreeNode(cells, m->vertices, m->triangles, nodeIndex, containingEnd, refs);
        w(OUT, ok);
        w(OUT, (u32)refs.size()); for (bool b : refs) w(OUT, b);
      END }
    { int n = H;
      CASE("ValidateArchivedOctree")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        std::vector<SMeshOctreeCell> cells = m->octreeCells;
        std::vector<GmSurfMeshTriangle> tris = m->triangles;
        int mode = (int)(rng() % 10);
        if (!cells.empty() && mode == 0) cells[rng() % cells.size()].SetSubtreeEntryCount((u32)(rng() % 6));
        if (mode == 1) cells.clear();
        if (mode == 2) tris.clear();                                  // no triangles: cells must be empty
        if (mode == 3 && !cells.empty()) cells[0] = randTriCell(0);   // root is a leaf
        if (mode == 4 && !cells.empty()) cells[0].SetSubtreeEntryCount((u32)(cells.size() + 1));
        if (mode == 5) { GmSurfMeshTriangle extra = tris.empty() ? GmSurfMeshTriangle() : tris[0]; tris.push_back(extra); }
        wCells(IN, cells);
        w(IN, (u32)m->vertices.size()); for (auto &v : m->vertices) w(IN, v);
        w(IN, (u32)tris.size()); for (auto &t : tris) wTri(IN, t);
        w(OUT, ValidateArchivedOctree(cells, m->vertices, tris));
      END }
    { int n = N;
      CASE("ValidateTriangleIndices")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        std::vector<GmSurfMeshTriangle> tris = m->triangles;
        if (!tris.empty() && rng() % 3 == 0) tris[rng() % tris.size()].vertexIndex[1] = (uint32_t)(m->vertices.size() + rng() % 2);
        w(IN, (u32)m->vertices.size()); for (auto &v : m->vertices) w(IN, v);
        w(IN, (u32)tris.size()); for (auto &t : tris) wTri(IN, t);
        w(OUT, ValidateTriangleIndices(m->vertices, tris));
      END }
    { int n = N;
      CASE("HasValidBounds")
        GmBoxAligned b = rbox(1.0f);
        if (rng() % 3 == 0) {                       // one non-finite component
            float *comp[6] = {&b.center.x, &b.center.y, &b.center.z,
                              &b.halfExtents.x, &b.halfExtents.y, &b.halfExtents.z};
            *comp[rng() % 6] = (rng() % 2) ? std::nanf("") : INFINITY;
        }
        w(IN, b);
        w(OUT, HasValidBounds(b));
      END }
    { int n = N;
      CASE("BoundsContainsPoint")
        GmBoxAligned b = rbox(1.0f); GmVec3 p = rvs(1.5f);
        w(IN, b); w(IN, p);
        w(OUT, BoundsContainsPoint(b, p));
      END }
    { int n = N;
      CASE("BoundsContainsBounds")
        GmBoxAligned outer = rbox(1.0f), inner = rbox(1.0f);
        w(IN, outer); w(IN, inner);
        w(OUT, BoundsContainsBounds(outer, inner));
      END }
    { int n = H;
      CASE("BuildTriangleCell")
        std::unique_ptr<GmSurfMesh> m(mkMesh((int)(rng() % 3)));
        u32 idx = (u32)(rng() % m->triangles.size());
        w(IN, (u32)m->vertices.size()); for (auto &v : m->vertices) w(IN, v);
        w(IN, (u32)m->triangles.size()); for (auto &t : m->triangles) wTri(IN, t);
        w(IN, idx);
        wCell(OUT, BuildTriangleCell(m.get(), &m->triangles[idx], idx));
      END }

    // ===== plug surface material data and library (plug_surface_material*.cpp) =====
    { int n = N;
      CASE("PlugSurfaceMaterialData.ForMaterial")
        u32 id = (u32)(rng() % 34);
        w(IN, id);
        auto d = CPlugSurfaceMaterialData::ForMaterial((EPlugSurfaceMaterialId)id);
        w(OUT, d.frictionCoef); w(OUT, d.restitutionCoef);
      END }
    { int n = N;
      CASE("PlugSurfaceMaterialData.GetRestitutionCoefWith")
        u32 a = (u32)(rng() % 34), b = (u32)(rng() % 34);
        w(IN, a); w(IN, b);
        auto da = CPlugSurfaceMaterialData::ForMaterial((EPlugSurfaceMaterialId)a);
        auto db = CPlugSurfaceMaterialData::ForMaterial((EPlugSurfaceMaterialId)b);
        w(OUT, da.GetRestitutionCoefWith(db));
      END }
    { int n = N;
      CASE("CPlugSurfaceMaterialLibrary.Default")
        u32 id = (u32)(rng() % 36);
        w(IN, id);
        CPlugMaterial *m = PlugSurfaceMaterials().Default(id);
        w(OUT, m != nullptr);
        w(OUT, (u32)(m ? (u32)m->SurfaceMaterialId() : 0u));
      END }

    { int n = N;
      CASE("CPlugSurfaceMaterialLibrary.DefaultEnum")
        EPlugSurfaceMaterialId id = (EPlugSurfaceMaterialId)(rng() % 36);
        w(IN, (u32)id);
        CPlugMaterial *m = PlugSurfaceMaterials().Default(id);
        w(OUT, m != nullptr);
        w(OUT, (u32)(m ? (u32)m->SurfaceMaterialId() : 0u));
      END }
    // ===== CPlugSurfaceGeom (plug_surface_geometry.cpp) =====
    { int n = H;
      CASE("CPlugSurfaceGeom.CreateDefaultData")
        auto surf = (rng() % 2) ? mkSurf((int)(rng() % 5)) : nullptr;
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), nullptr);
        g->gmSurf.reset(surf.release());
        wGeom(IN, *g);
        g->CreateDefaultData();
        wGeom(OUT, *g);
      END }
    { int n = H;
      CASE("CPlugSurfaceGeom.SetGmSurf")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), nullptr);
        wGeom(IN, *g);
        auto surf = (rng() % 5 == 0) ? std::unique_ptr<GmSurf>() : mkSurf((int)(rng() % 5));
        wOptSurf(IN, surf.get());
        g->SetGmSurf(std::move(surf));
        wGeom(OUT, *g);
      END }
    { int n = H;
      CASE("CPlugSurfaceGeom.ComputeBoundingBox")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), mkSurf((int)(rng() % 5)));
        wGeom(IN, *g);
        g->ComputeBoundingBox();
        wGeom(OUT, *g);
      END }
    { int n = H;
      CASE("CPlugSurfaceGeom.TranslateMeshVerticesAbove")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), mkSurf((int)(rng() % 5)));
        float thr = (float)U(-1, 1), delta = (float)U(-0.5, 0.5);
        wGeom(IN, *g); w(IN, thr); w(IN, delta);
        g->TranslateMeshVerticesAbove(thr, delta);
        wGeom(OUT, *g);
      END }
    { int n = H;
      CASE("CPlugSurfaceGeom.TransformByNOMat")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), mkSurf((int)(rng() % 5)));
        GmIso4 t = riso(1.0f);
        wGeom(IN, *g); w(IN, t);
        g->TransformByNOMat(t);
        wGeom(OUT, *g);
      END }
    { int n = N;
      CASE("CPlugSurfaceGeom.Surface")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), (rng() % 3) ? mkSurf((int)(rng() % 5)) : nullptr);
        wGeom(IN, *g);
        wOptSurf(OUT, g->Surface());
      END }
    { int n = N;
      CASE("CPlugSurfaceGeom.HasDefaultData")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), nullptr);
        wGeom(IN, *g);
        w(OUT, g->HasDefaultData());
      END }
    { int n = N;
      CASE("CPlugSurfaceGeom.SetHasDefaultData")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), nullptr);
        bool value = (rng() % 2) == 0;
        wGeom(IN, *g); w(IN, value);
        g->SetHasDefaultData(value);
        wGeom(OUT, *g);
      END }
    { int n = N;
      CASE("CPlugSurfaceGeom.Bounds")
        CPlugSurfaceGeom *g = mkGeomState((rng() % 2) == 0, rbox(1.0f), nullptr);
        wGeom(IN, *g);
        w(OUT, g->Bounds());
      END }

    // ===== CPlugSurface (plug_surface.cpp, plug_surface_collision.cpp) =====
    { int n = H;
      CASE("CPlugSurface.SetGeometry")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        bool hasG = (rng() % 4) != 0;
        CPlugSurfaceGeom *g = hasG ? mkGeomState((rng() % 2) == 0, rbox(1.0f), mkSurf((int)(rng() % 5))) : nullptr;
        wGeomState(IN, g);
        p.SetGeometry(g);
        wPlug(OUT, p);
      END }
    { int n = H;
      CASE("CPlugSurface.GeometryNode")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        wGeomState(OUT, p.GeometryNode());
      END }
    { int n = H;
      CASE("CPlugSurface.Geometry")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        wOptSurf(OUT, p.Geometry());
      END }
    { int n = H;
      CASE("CPlugSurface.CloneMeshSurface")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        auto c = p.CloneMeshSurface();
        w(OUT, c != nullptr);
        if (c) wPlug(OUT, *c);
      END }
    { int n = N;
      CASE("CPlugSurface.SetMaterialCount")
        CPlugSurface p = randPlugState(false);
        u32 count = (u32)(rng() % 7);
        wPlug(IN, p); w(IN, count);
        p.SetMaterialCount(count);
        wPlug(OUT, p);
      END }
    { int n = N;
      CASE("CPlugSurface.ClearMaterials")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        p.ClearMaterials();
        wPlug(OUT, p);
      END }
    { int n = N;
      CASE("CPlugSurface.AttachSingleMaterial")
        CPlugSurface p = randPlugState(false);
        EPlugSurfaceMaterialId id = rmatId();
        wPlug(IN, p); w(IN, (u32)id);
        p.AttachSingleMaterial(*mkMaterial(id));
        wPlug(OUT, p);
      END }
    { int n = N;
      CASE("CPlugSurface.SetMaterialAt")
        CPlugSurface p = randPlugState(false);
        u32 index = (u32)(rng() % (p.materials.size() + 2));
        bool present = (rng() % 4) != 0;
        EPlugSurfaceMaterialId id = rmatId();
        wPlug(IN, p); w(IN, index); w(IN, present); w(IN, (u32)id);
        int ok = p.SetMaterialAt(index, present ? mkMaterial(id) : nullptr);
        w(OUT, ok != 0); wPlug(OUT, p);
      END }
    { int n = H;
      CASE("CPlugSurface.TranslateMeshVerticesAbove")
        CPlugSurface p = randPlugState(false);
        float thr = (float)U(-1, 1), delta = (float)U(-0.5, 0.5);
        wPlug(IN, p); w(IN, thr); w(IN, delta);
        p.TranslateMeshVerticesAbove(thr, delta);
        wPlug(OUT, p);
      END }
    { int n = N;
      CASE("CPlugSurface.UsesSphereContactBuffer")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        w(OUT, p.UsesSphereContactBuffer());
      END }
    { int n = N;
      CASE("CPlugSurface.GeomBox")
        CPlugSurface p = randPlugState(true);
        wPlug(IN, p);
        w(OUT, p.GeomBox());
      END }
    { int n = N;
      CASE("CPlugSurface.MaterialCount")
        CPlugSurface p = randPlugState(false);
        wPlug(IN, p);
        w(OUT, p.MaterialCount());
      END }
    { int n = N;
      CASE("CPlugSurface.MaterialAt")
        CPlugSurface p = randPlugState(true);
        u32 index = (u32)(rng() % p.MaterialCount());
        wPlug(IN, p); w(IN, index);
        CPlugMaterial *m = p.MaterialAt(index);
        w(OUT, m != nullptr); w(OUT, (u32)(m ? (u32)m->SurfaceMaterialId() : 0u));
      END }
    { int n = N;
      CASE("CPlugSurface.SingleMaterial")
        CPlugSurface p = randPlugState(false);
        if (rng() % 3 == 0) { p.ClearMaterials(); p.AttachSingleMaterial(*mkMaterial(rmatId())); }
        wPlug(IN, p);
        CPlugMaterial *m = p.SingleMaterial();
        w(OUT, m != nullptr); w(OUT, (u32)(m ? (u32)m->SurfaceMaterialId() : 0u));
      END }
    { int n = N;
      CASE("CPlugSurface.AllowsStaticCollisionRecordAppend")
        CPlugSurface p = randPlugState(true);
        wPlug(IN, p);
        w(OUT, p.AllowsStaticCollisionRecordAppend());
      END }
    { int n = N;
      CASE("CPlugSurface.SurfaceMaterialIdFromLocalIndex")
        CPlugSurface p = randPlugState(true);
        u32 index = (u32)(rng() % p.MaterialCount());
        wPlug(IN, p); w(IN, index);
        w(OUT, (u32)p.SurfaceMaterialIdFromLocalIndex(GmLocalMaterialIndex::FromIndex((uint16_t)index)));
      END }
    { int n = H;
      CASE("CPlugSurface.ComputeCollision")
        CPlugSurface a = randPlugState(true), b = randPlugState(true);
        GmIso4 ia = riso(1.5f), ib = riso(1.5f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wFirstSecond(IN, a, ia, b, ib); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        SPlugSurfaceLocatedPair pair(a, ia, b, ib);
        int hit = CPlugSurface::ComputeCollision(pair, vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
    { int n = H;
      CASE("CPlugSurface.ComputeCollisionOptimizedCpu")
        CPlugSurface a = randPlugState(true), b = randPlugState(true);
        GmIso4 ia = riso(1.5f), ib = riso(1.5f);
        std::vector<GmCollision> pre; randBuf(pre, (int)(rng() % 2));
        wFirstSecond(IN, a, ia, b, ib); wBuf(IN, pre);
        VecBuf vb; vb.v = pre;
        SPlugSurfaceLocatedPair pair(a, ia, b, ib);
        int hit = CPlugSurface::ComputeCollisionOptimizedCpu(pair, vb);
        w(OUT, hit != 0); wBuf(OUT, vb.v);
      END }
  return geom2StaticMain(argc, argv);
}
