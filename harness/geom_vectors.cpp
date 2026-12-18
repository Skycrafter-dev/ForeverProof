// Differential vectors for the geometry-intersection module.
// Each line: <name> <input words...> ; <output words...>   (hex; floats as raw bits)
// Mirrors ForeverValidator's surface_geometry_primitives.cpp,
// gmsurf_shape_intersections.cpp and gmsurf_triangle_intersection.cpp.
//
// The three FV .cpp files are compiled INTO this translation unit (see
// harness/build_geom.sh): that gives access to their file-local helpers
// (surfCollisionAbsFloat, SSpherePolygonCollide, TriTriInterval, ...). The
// helper of the same name in the two files is renamed by macro, and
// `private` is made public so the mesh's private members can be set exactly.
// Keep the input order identical to Tests/GeomVectors.lean.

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

#define private public
#include "engine/core/binary32_math.h"
#include "engine/core/gm_types.h"
#include "engine/physics/collision/gm_collision_buffer.h"
#include "engine/physics/geometry/geometry_helpers.h"
#include "engine/physics/geometry/gm_surface.h"
#include "engine/physics/geometry/gmsurf_collision.h"
#include "engine/physics/geometry/gmsurf_mesh_pair_query.h"
#include "engine/physics/geometry/physics_tolerances.h"
#define surfCollisionAbsFloat surfCollisionAbsFloat_prim
#include "engine/physics/geometry/surface_geometry_primitives.cpp"
#undef surfCollisionAbsFloat
#define surfCollisionAbsFloat surfCollisionAbsFloat_tri
#include "engine/physics/geometry/gmsurf_triangle_intersection.cpp"
#undef surfCollisionAbsFloat
#include "engine/physics/geometry/gmsurf_shape_intersections.cpp"
#undef private

// ---- verbatim support bodies (out of scope, see harness/build_geom.sh) ----
// Copied unchanged from ForeverValidator; their source files pull in the whole
// plug-surface / collision-group system, which these vectors do not test.
// LocatedGmSurf::Surface   (engine/physics/geometry/plug_surface_collision.cpp)
const GmSurf &LocatedGmSurf::Surface(void) const {
    return *surf;
}
// GmCollision::Neg         (engine/physics/geometry/plug_surface_collision.cpp)
void GmCollision::Neg(void) {
    impulseNormal.x = -impulseNormal.x;
    impulseNormal.y = -impulseNormal.y;
    impulseNormal.z = -impulseNormal.z;

    const GmLocalMaterialIndex oldLocalMaterialA = localMaterialA;
    separation.x = -separation.x;
    localMaterialA = localMaterialB;
    localMaterialB = oldLocalMaterialA;
    separation.y = -separation.y;
    separation.z = -separation.z;

    extraNegated.x = -extraNegated.x;
    extraNegated.y = -extraNegated.y;
    extraNegated.z = -extraNegated.z;
}
// GmBoxAligned::LongestAxis (engine/physics/collision/collision_groups.cpp)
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

// ---- random inputs -------------------------------------------------------
static std::mt19937_64 rng(4343);
static double U(double a, double b) { std::uniform_real_distribution<double> d(a, b); return d(rng); }
static uint32_t bits(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
static float fl(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }

static float rf() {
    switch (rng() % 10) {
    case 0: return 0.0f;
    case 1: return fl(0x80000000u);                 // -0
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
// Placement: identity rotation sometimes, otherwise random; translation scale s.
static GmIso4 riso(float s) {
    GmIso4 t;
    t.rotation = (rng() % 4 == 0) ? GmMat3::Zero() : rrot();
    if (rng() % 4 == 0) t.rotation.SetIdentity();
    t.translation = rvs(s);
    return t;
}
static GmLocalMaterialIndex lmat() { return GmLocalMaterialIndex::FromIndex((uint16_t)(rng() % 5)); }

// ---- output --------------------------------------------------------------
struct Line { std::string name; std::vector<uint32_t> in, out; };
static void w(std::vector<uint32_t> &o, float f) { o.push_back(bits(f)); }
static void w(std::vector<uint32_t> &o, uint32_t u) { o.push_back(u); }
static void w(std::vector<uint32_t> &o, bool b) { o.push_back(b ? 1u : 0u); }
static void w(std::vector<uint32_t> &o, const GmVec3 &v) { w(o, v.x); w(o, v.y); w(o, v.z); }
static void w(std::vector<uint32_t> &o, const GmMat3 &m) { w(o, m.basisX); w(o, m.basisY); w(o, m.basisZ); }
static void w(std::vector<uint32_t> &o, const GmIso4 &t) { w(o, t.rotation); w(o, t.translation); }
static void w(std::vector<uint32_t> &o, GmLocalMaterialIndex m) { w(o, (uint32_t)m.Index()); }
static void w(std::vector<uint32_t> &o, const GmBoxAligned &b) { w(o, b.center); w(o, b.halfExtents); }
static void wTri(std::vector<uint32_t> &o, const GmSurfMeshTriangle &t) {
    w(o, t.normal); w(o, t.planeDistance);
    w(o, t.vertexIndex[0]); w(o, t.vertexIndex[1]); w(o, t.vertexIndex[2]);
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
// Surface kinds: 0 sphere, 1 ellipsoid, 2 box, 3 polygon, 4 mesh.
static void wSurf(std::vector<uint32_t> &o, const GmSurf *s) {
    if (auto p = dynamic_cast<const GmSurfSphere *>(s)) { w(o, 0u); w(o, s->material); w(o, p->radius); return; }
    if (auto p = dynamic_cast<const GmSurfEllipsoid *>(s)) { w(o, 1u); w(o, s->material); w(o, p->radii); return; }
    if (auto p = dynamic_cast<const GmSurfBox *>(s)) { w(o, 2u); w(o, s->material); w(o, p->center); w(o, p->halfExtents); return; }
    if (auto p = dynamic_cast<const GmSurfPolygon *>(s)) { w(o, 3u); w(o, s->material); wPoly(o, *p); return; }
    auto p = dynamic_cast<const GmSurfMesh *>(s);
    w(o, 4u); w(o, s->material); wMesh(o, *p);
}
static void emit(const Line &l) {
    printf("%s", l.name.c_str());
    for (auto x : l.in) printf(" %08x", x);
    printf(" ;");
    for (auto x : l.out) printf(" %08x", x);
    printf("\n");
}

// A located surface owned by the harness. `view()` gives the C++ LocatedGmSurf.
struct LocIn {
    GmSurf *surf = nullptr;
    GmIso4 iso;
    bool enabled = true;
    LocatedGmSurf view() const {
        LocatedGmSurf l;
        l.surf = surf; l.iso = &iso; l.enabled = enabled;
        return l;
    }
};
static void wLoc(std::vector<uint32_t> &o, const LocIn &l) {
    wSurf(o, l.surf);
    w(o, l.iso);
    w(o, l.enabled);
}

// Contact buffer: a CGmCollisionBuffer over a vector of contacts.
struct VecBuf : CGmCollisionBuffer {
    std::vector<GmCollision> v;
    GmCollision &GetCollision(unsigned long index) override { return v[index]; }
    GmCollision &AddCollision(void) override { v.emplace_back(); return v.back(); }
    unsigned long GetCurrentCount(void) override { return v.size(); }
};
static void wCol(std::vector<uint32_t> &o, const GmCollision &c) {
    w(o, c.separation); w(o, c.impulseNormal); w(o, c.contactPoint);
    w(o, c.localMaterialA); w(o, c.localMaterialB); w(o, c.extraNegated);
}
static void wBuf(std::vector<uint32_t> &o, const VecBuf &b) {
    w(o, (uint32_t)b.v.size());
    for (const auto &c : b.v) wCol(o, c);
}
// Random contact buffer with k entries (k chosen by the caller).
static void randBuf(VecBuf &b, int k) {
    for (int i = 0; i < k; i++) {
        GmCollision c;
        c.separation = rv(); c.impulseNormal = rv(); c.contactPoint = rv();
        c.localMaterialA = lmat(); c.localMaterialB = lmat(); c.extraNegated = rv();
        b.v.push_back(c);
    }
}
static void wBufIn(std::vector<uint32_t> &o, const VecBuf &b) { wBuf(o, b); }

#define CASE(NAME) for (int i = 0; i < n; i++) { Line L; L.name = NAME; auto &IN = L.in; auto &OUT = L.out; (void)IN; (void)OUT;
#define END emit(L); }

// Stats printed to stderr: how often the result was 1 (hit) per case name.
static std::vector<std::pair<std::string, std::pair<int, int>>> stats;
static void stat(const char *name, int hit) {
    for (auto &s : stats) if (s.first == name) { s.second.first++; s.second.second += hit; return; }
    stats.push_back({name, {1, hit}});
}

// ---- geometry generators -------------------------------------------------
// Random planar polygon with 3 or 4 vertices. Vertices beyond the count are
// random garbage (the C++ never reads them).
static void randPolygonVerts(int count, GmVec3 v[4], float scale) {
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
        v[k] = {c.x + (float)(r * (std::cos(a) * e1.x + std::sin(a) * e2.x)),
                c.y + (float)(r * (std::cos(a) * e1.y + std::sin(a) * e2.y)),
                c.z + (float)(r * (std::cos(a) * e1.z + std::sin(a) * e2.z))};
    }
    for (int k = count; k < 4; k++) v[k] = rv();
}
static GmSurfPolygon *mkPolygon(int count, float scale, bool backSide) {
    GmSurfPolygon *p = new GmSurfPolygon((uint8_t)count);
    GmVec3 v[4];
    randPolygonVerts(count, v, scale);
    for (int k = 0; k < 4; k++) p->vertices[k] = v[k];
    p->backSide = backSide;
    p->material = lmat();
    p->ComputeNormalFromVertices();
    return p;
}
static GmSurfSphere *mkSphere(float r) {
    GmSurfSphere *s = new GmSurfSphere();
    s->radius = r; s->material = lmat();
    return s;
}
static GmSurfEllipsoid *mkEllipsoid(GmVec3 radii) {
    GmSurfEllipsoid *s = new GmSurfEllipsoid();
    s->radii = radii; s->material = lmat();
    return s;
}
static GmSurfBox *mkBox(GmVec3 center, GmVec3 half) {
    GmSurfBox *s = new GmSurfBox();
    s->center = center; s->halfExtents = half; s->material = lmat();
    return s;
}
// Mesh patch on an ellipsoid-like grid (nu x nv quads, 2 triangles each).
static GmSurfMesh *mkMeshGrid(int nu, int nv, GmVec3 radii, bool soup) {
    GmSurfMesh *m = new GmSurfMesh();
    m->material = lmat();
    if (soup) {
        int nvert = 4 + (int)(rng() % 12);
        for (int k = 0; k < nvert; k++) m->vertices.push_back(rvs(radii.x));
        int ntri = 1 + (int)(rng() % 10);
        for (int t = 0; t < ntri; t++) {
            GmSurfMeshTriangle tri;
            tri.vertexIndex = {(uint32_t)(rng() % nvert), (uint32_t)(rng() % nvert), (uint32_t)(rng() % nvert)};
            int kind = (int)(rng() % 6);
            if (kind == 0) {            // degenerate: repeated vertex
                tri.vertexIndex[2] = tri.vertexIndex[0];
            } else if (kind == 1) {     // nearly collinear: three points on one line
                GmVec3 a = rvs(1.0f), d = runit();
                float s1 = (float)U(0.2, 1.5), s2 = (float)U(0.2, 1.5);
                uint32_t base = (uint32_t)m->vertices.size();
                m->vertices.push_back(a);
                m->vertices.push_back({a.x + d.x * s1, a.y + d.y * s1, a.z + d.z * s1});
                m->vertices.push_back({a.x + d.x * s2 + 1e-7f, a.y + d.y * s2, a.z + d.z * s2});
                tri.vertexIndex = {base, base + 1, base + 2};
            }
            tri.material = lmat();
            m->triangles.push_back(tri);
        }
    } else {
        for (int i = 0; i <= nu; i++) {
            for (int j = 0; j <= nv; j++) {
                double a = 0.2 + 2.7 * i / nu, b = 2 * 3.14159265 * j / nv;
                float jit = 1.0f + (float)U(-0.03, 0.03);
                m->vertices.push_back({(float)(radii.x * std::sin(a) * std::cos(b)) * jit,
                                       (float)(radii.y * std::sin(a) * std::sin(b)) * jit,
                                       (float)(radii.z * std::cos(a)) * jit});
            }
        }
        for (int i = 0; i < nu; i++) {
            for (int j = 0; j < nv; j++) {
                uint32_t v00 = (uint32_t)(i * (nv + 1) + j), v01 = v00 + 1;
                uint32_t v10 = (uint32_t)((i + 1) * (nv + 1) + j), v11 = v10 + 1;
                GmSurfMeshTriangle t1, t2;
                t1.vertexIndex = {v00, v10, v11}; t2.vertexIndex = {v00, v11, v01};
                t1.material = lmat(); t2.material = lmat();
                m->triangles.push_back(t1);
                m->triangles.push_back(t2);
            }
        }
    }
    m->RecomputeAllPlanes();
    m->BuildOctree();
    return m;
}

// A random realistic pair of meshes positioned so they often meet.
static void randMeshPair(GmSurfMesh *&ma, GmSurfMesh *&mb, GmIso4 &isoA, GmIso4 &isoB) {
    int nu = 1, nv = 2 + (int)(rng() % 2);   // small patches keep the Lean replay under a minute
    GmVec3 ra{(float)U(0.3, 1.2), (float)U(0.3, 1.2), (float)U(0.3, 1.2)};
    bool soupA = rng() % 6 == 0, soupB = rng() % 6 == 0;
    ma = mkMeshGrid(nu, nv, ra, soupA);
    GmVec3 rb{(float)U(0.3, 1.2), (float)U(0.3, 1.2), (float)U(0.3, 1.2)};
    mb = mkMeshGrid(nu, nv, rb, soupB);
    isoA = riso(0.5f);
    isoB = riso(0.5f);
    isoB.translation = {isoA.translation.x + (float)U(-0.9, 0.9),
                        isoA.translation.y + (float)U(-0.9, 0.9),
                        isoA.translation.z + (float)U(-0.9, 0.9)};
}

// Random octree-cell index for a mesh (valid index).
static uint32_t cellIdx(const GmSurfMesh *m) {
    if (m->OctreeCellCount() == 0) return 0;
    return (uint32_t)(rng() % m->OctreeCellCount());
}

int main(int argc, char **argv) {
    int n = argc > 1 ? atoi(argv[1]) : 2000;

    // ---- GmBoxAligned segment tests (surface_geometry_primitives.cpp) ----
    CASE("GmBoxAligned.TestInterSegmentMiddleVector") {
        GmBoxAligned b{rvs(1.0f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmVec3 middle = (i % 3 == 0) ? b.center : rvs(1.5f);
        GmVec3 delta = (i % 4 == 0) ? GmVec3{0, 0, 0} : rvs(1.0f);
        w(IN, b); w(IN, middle); w(IN, delta);
        bool r = b.TestInterSegmentMiddleVector(middle, delta);
        stat("GmBoxAligned.TestInterSegmentMiddleVector", r);
        w(OUT, r);
    } END
    CASE("GmBoxAligned.TestInterSegment") {
        GmBoxAligned b{rvs(1.0f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmVec3 start = rvs(2.0f), stop = (i % 2) ? start : rvs(2.0f);
        w(IN, b); w(IN, start); w(IN, stop);
        bool r = b.TestInterSegment(start, stop);
        stat("GmBoxAligned.TestInterSegment", r);
        w(OUT, r);
    } END
    CASE("GmSurf.ClipSegment3") {
        // Half the cases have a null pointer; the surface is a sphere, mesh,
        // box, ellipsoid or polygon (only sphere/mesh answer).
        bool hasSurf = (i % 9) != 0, hasIso = (i % 11) != 0;
        LocIn L0;
        int kind = (int)(rng() % 5);
        if (kind == 0) L0.surf = mkSphere((float)U(0.05, 1.0));
        else if (kind == 1) L0.surf = mkEllipsoid(rvs(1.0f));
        else if (kind == 2) L0.surf = mkBox(rvs(0.5f), {0.5f, 0.5f, 0.5f});
        else if (kind == 3) L0.surf = mkPolygon(3, 1.0f, rng() % 2);
        else L0.surf = mkMeshGrid(2, 2, {0.8f, 0.8f, 0.8f}, false);
        L0.iso = riso(1.0f);
        w(IN, hasSurf); w(IN, hasIso);
        wSurf(IN, L0.surf);
        w(IN, L0.iso);
        // Aim the segment at the placement so sphere and mesh hits are frequent;
        // every 7th case is a zero-length segment.
        GmVec3 target = L0.iso.translation;
        GmVec3 off = rvs(3.0f);
        GmVec3 start{target.x + off.x, target.y + off.y, target.z + off.z};
        float stretch = (float)U(0.5, 1.5);
        GmVec3 delta{(target.x - start.x) * stretch, (target.y - start.y) * stretch,
                     (target.z - start.z) * stretch};
        if (i % 3 == 0) { GmVec3 jit = rvs(0.2f); delta = {delta.x + jit.x, delta.y + jit.y, delta.z + jit.z}; }
        if (i % 7 == 0) delta = {0.0f, 0.0f, 0.0f};
        float ratio0 = rf(); GmLocalMaterialIndex mat0 = lmat();
        w(IN, start); w(IN, delta); w(IN, ratio0); w(IN, mat0);
        LocatedGmSurf view;
        view.surf = hasSurf ? L0.surf : nullptr;
        view.iso = hasIso ? &L0.iso : nullptr;
        view.enabled = true;
        float ratio = ratio0; GmLocalMaterialIndex mat = mat0;
        bool r = GmSurf::ClipSegment3(view, start, delta, ratio, mat);
        stat("GmSurf.ClipSegment3", r);
        w(OUT, r); w(OUT, ratio); w(OUT, mat);
    } END
    CASE("GmSurfPolygon.ComputeNormalFromVertices") {
        GmSurfPolygon p((uint8_t)(3 + (i % 2)));
        GmVec3 v[4];
        randPolygonVerts(p.vertexCount, v, 1.0f);
        if (i % 5 == 0) { v[1] = v[0]; } // degenerate
        for (int k = 0; k < 4; k++) p.vertices[k] = v[k];
        p.normal = rv(); p.backSide = rng() % 2;
        w(IN, (uint32_t)p.vertexCount);
        for (int k = 0; k < 4; k++) w(IN, p.vertices[k]);
        w(IN, p.normal); w(IN, p.backSide);
        p.ComputeNormalFromVertices();
        w(OUT, p.normal);
        stat("GmSurfPolygon.ComputeNormalFromVertices", 1);
    } END
    CASE("GmBoxAligned.ClampScalarForGmSurf") {
        float v = rf(), lo = rf(), hi = rf();
        if (i % 3 == 0) { lo = -std::fabs(hi); }
        w(IN, v); w(IN, lo); w(IN, hi);
        float r = GmBoxAligned::ClampScalarForGmSurf(v, lo, hi);
        w(OUT, r);
    } END
    CASE("surfCollisionAbsFloat.primitives") {
        float v = rf(); w(IN, v); w(OUT, surfCollisionAbsFloat_prim(v));
    } END
    CASE("surfCollisionAbsFloat.triangle") {
        float v = rf(); w(IN, v); w(OUT, surfCollisionAbsFloat_tri(v));
    } END
    CASE("GmIso4.TranslationForGmSurf") {
        GmIso4 t = riso(1.0f); w(IN, t);
        w(OUT, t.TranslationForGmSurf());
    } END
    CASE("GmIso4.TransformPointForGmSurf") {
        GmIso4 t = riso(1.0f); GmVec3 p = rv(); w(IN, t); w(IN, p);
        w(OUT, t.TransformPointForGmSurf(p));
    } END
    CASE("GmIso4.SetMultPointForGmSurf") {
        GmIso4 t = riso(1.0f); GmVec3 p = rv(); w(IN, t); w(IN, p);
        w(OUT, t.SetMultPointForGmSurf(p));
    } END
    CASE("GmIso4.InverseRotateTranslatedPointForGmSurf") {
        GmIso4 t = riso(1.0f); GmVec3 p = rv(); w(IN, t); w(IN, p);
        w(OUT, t.InverseRotateTranslatedPointForGmSurf(p));
    } END

    // LocatedGmSurf accessors (one surface kind per case, matching the C++ cast).
    CASE("LocatedGmSurf.SphereRadius") {
        LocIn l; l.surf = mkSphere((float)U(0.0, 2.0)); l.iso = riso(1.0f); l.enabled = rng() % 2;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.SphereRadius());
    } END
    CASE("LocatedGmSurf.LocalMaterial") {
        LocIn l; int k = (int)(rng() % 3);
        l.surf = k == 0 ? (GmSurf *)mkSphere(1.0f) : k == 1 ? (GmSurf *)mkBox(rvs(1), rvs(1)) : (GmSurf *)mkEllipsoid(rvs(1));
        l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.LocalMaterial());
    } END
    CASE("LocatedGmSurf.BoxCenter") {
        LocIn l; l.surf = mkBox(rvs(1), rvs(1)); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.BoxCenter());
    } END
    CASE("LocatedGmSurf.BoxHalfExtents") {
        LocIn l; l.surf = mkBox(rvs(1), rvs(1)); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.BoxHalfExtents());
    } END
    CASE("LocatedGmSurf.EllipsoidBoundRadius") {
        LocIn l; GmVec3 r = rvs(2.0f); if (i % 4 == 0) r.y = r.x; if (i % 5 == 0) r.z = r.y;
        l.surf = mkEllipsoid(r); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.EllipsoidBoundRadius());
    } END
    CASE("LocatedGmSurf.EllipsoidRadii") {
        LocIn l; l.surf = mkEllipsoid(rvs(2.0f)); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); w(OUT, L2.EllipsoidRadii());
    } END
    CASE("LocatedGmSurf.Polygon") {
        LocIn l; l.surf = mkPolygon(3 + (int)(i % 2), 1.0f, rng() % 2); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); wPoly(OUT, *L2.Polygon());
    } END
    CASE("LocatedGmSurf.Mesh") {
        LocIn l; l.surf = mkMeshGrid(1 + (int)(i % 2), 2, {1, 1, 1}, i % 3 == 0); l.iso = riso(1.0f); l.enabled = true;
        wLoc(IN, l); auto L2 = l.view(); wMesh(OUT, *L2.Mesh());
    } END

    // GmSurfMesh accessors and planes.
    CASE("GmSurfMesh.VertexCount") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        w(OUT, m->VertexCount());
    } END
    CASE("GmSurfMesh.TriangleCount") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        w(OUT, m->TriangleCount());
    } END
    CASE("GmSurfMesh.OctreeCellCount") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        w(OUT, m->OctreeCellCount());
    } END
    CASE("GmSurfMesh.Vertex") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        uint32_t k = (uint32_t)(rng() % m->VertexCount()); w(IN, k);
        w(OUT, m->Vertex(k));
    } END
    CASE("GmSurfMesh.Triangle") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        uint32_t k = (uint32_t)(rng() % m->TriangleCount()); w(IN, k);
        wTri(OUT, m->Triangle(k));
    } END
    CASE("GmSurfMesh.OctreeCell") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        uint32_t k = (uint32_t)(rng() % m->OctreeCellCount()); w(IN, k);
        wCell(OUT, m->OctreeCell(k));
    } END
    CASE("GmSurfMesh.MutableVertex") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        uint32_t k = (uint32_t)(rng() % m->VertexCount()); GmVec3 v = rv(); w(IN, k); w(IN, v);
        m->MutableVertex(k) = v;
        wMesh(OUT, *m);
    } END
    CASE("GmSurfMesh.MutableTriangle") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 2); wSurf(IN, m);
        uint32_t k = (uint32_t)(rng() % m->TriangleCount());
        GmSurfMeshTriangle t = m->Triangle(k);
        t.normal = rv(); t.planeDistance = rf(); t.material = lmat();
        w(IN, k); wTri(IN, t);
        m->MutableTriangle(k) = t;
        wMesh(OUT, *m);
    } END
    CASE("GmSurfMesh.RecomputeAllPlanes") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 3 == 0); wSurf(IN, m);
        // Perturb vertices so the stored planes are stale and must be recomputed.
        for (auto &v : m->vertices) if (rng() % 2) v = rvs(1.5f);
        IN.clear(); wSurf(IN, m);
        m->RecomputeAllPlanes();
        wMesh(OUT, *m);
    } END
    CASE("GmSurfMesh.ComputePlane") {
        GmSurfMesh *m = mkMeshGrid(2, 2, {1, 1, 1}, i % 3 == 0);
        for (auto &v : m->vertices) if (rng() % 2) v = rvs(1.5f);
        uint32_t k = (uint32_t)(rng() % m->TriangleCount());
        wSurf(IN, m); w(IN, k);
        m->ComputePlane(k);
        wMesh(OUT, *m);
    } END
    CASE("GmSurfMesh.ClipSegment3") {
        GmVec3 mradii{(float)U(0.3, 1.5), (float)U(0.3, 1.5), (float)U(0.3, 1.5)};
        GmSurfMesh *m = mkMeshGrid(2, 2, mradii, i % 4 == 0);
        GmVec3 start = rvs(2.0f), delta = rvs(2.0f);
        float ratio0 = rf(); GmLocalMaterialIndex mat0 = lmat();
        // Bias the segment to pass through the patch.
        if (i % 2) { start = rvs(3.0f); float k = (float)U(0.5, 1.5); delta = {-start.x * k, -start.y * k, -start.z * k}; }
        if (i % 3 == 1) {
            // Aim along a triangle's stored normal through its centroid (hits, including
            // nearly degenerate triangles that exercise the barycentric rejection).
            const GmSurfMeshTriangle &t = m->Triangle((uint32_t)(rng() % m->TriangleCount()));
            GmVec3 c{0, 0, 0};
            for (int v = 0; v < 3; v++) { GmVec3 p = m->Vertex(t.vertexIndex[v]); c.x += p.x / 3; c.y += p.y / 3; c.z += p.z / 3; }
            float l = std::sqrt(t.normal.x * t.normal.x + t.normal.y * t.normal.y + t.normal.z * t.normal.z);
            GmVec3 nn = l > 0 ? GmVec3{t.normal.x / l, t.normal.y / l, t.normal.z / l} : runit();
            float sc = (float)U(0.3, 2.0);
            start = {c.x + nn.x * sc, c.y + nn.y * sc, c.z + nn.z * sc};
            delta = {-nn.x * sc * 2, -nn.y * sc * 2, -nn.z * sc * 2};
        }
        if (i % 9 == 0) delta = {0.0f, 0.0f, 0.0f};
        wSurf(IN, m); w(IN, start); w(IN, delta); w(IN, ratio0); w(IN, mat0);
        float ratio = ratio0; GmLocalMaterialIndex mat = mat0;
        bool r = m->ClipSegment3(start, delta, ratio, mat);
        stat("GmSurfMesh.ClipSegment3", r);
        w(OUT, r); w(OUT, ratio); w(OUT, mat);
    } END

    CASE("GmBoxAligned.FromCenterHalfExtents") {
        GmVec3 c = rv(), h = rv(); w(IN, c); w(IN, h);
        GmBoxAligned b = GmBoxAligned::FromCenterHalfExtents(c, h); w(OUT, b);
    } END
    CASE("GmBoxAligned.Center") {
        GmBoxAligned b{rv(), rv()}; w(IN, b); w(OUT, b.Center());
    } END
    CASE("GmBoxAligned.HalfExtents") {
        GmBoxAligned b{rv(), rv()}; w(IN, b); w(OUT, b.HalfExtents());
    } END
    CASE("GmBoxAligned.OverlapsOrientedRelativeTo") {
        // Boxes placed so that many pairs overlap; the iso maps rhs into this.
        GmBoxAligned a{rvs(0.5f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmBoxAligned b{rvs(1.0f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmIso4 rhsToSelf = riso(1.5f);
        GmMat3 absM{};
        absM.basisX = {fabsf(rhsToSelf.rotation.basisX.x), fabsf(rhsToSelf.rotation.basisX.y), fabsf(rhsToSelf.rotation.basisX.z)};
        absM.basisY = {fabsf(rhsToSelf.rotation.basisY.x), fabsf(rhsToSelf.rotation.basisY.y), fabsf(rhsToSelf.rotation.basisY.z)};
        absM.basisZ = {fabsf(rhsToSelf.rotation.basisZ.x), fabsf(rhsToSelf.rotation.basisZ.y), fabsf(rhsToSelf.rotation.basisZ.z)};
        if (i % 3 == 0) { // exact-ish overlap, near the separating-axis limit
            absM = rrot(); absM.basisX = {fabsf(absM.basisX.x), fabsf(absM.basisX.y), fabsf(absM.basisX.z)};
            absM.basisY = {fabsf(absM.basisY.x), fabsf(absM.basisY.y), fabsf(absM.basisY.z)};
            absM.basisZ = {fabsf(absM.basisZ.x), fabsf(absM.basisZ.y), fabsf(absM.basisZ.z)};
        }
        w(IN, a); w(IN, b); w(IN, rhsToSelf); w(IN, absM);
        bool r = a.OverlapsOrientedRelativeTo(b, rhsToSelf, absM);
        stat("GmBoxAligned.OverlapsOrientedRelativeTo", r);
        w(OUT, r);
    } END
    CASE("GmCollision.FinalizePolygonCollisionForGmSurf") {
        GmCollision c;
        c.separation = rv(); c.impulseNormal = rv(); c.contactPoint = rv();
        c.localMaterialA = lmat(); c.localMaterialB = lmat(); c.extraNegated = rv();
        LocIn p; p.surf = mkPolygon(3, 1.0f, false); p.iso = riso(1.0f); p.enabled = rng() % 4 != 0;
        bool tr = rng() % 2;
        wCol(IN, c); wLoc(IN, p); w(IN, tr);
        c.FinalizePolygonCollisionForGmSurf(p.view(), tr ? 1 : 0);
        wCol(OUT, c);
    } END
    CASE("GmCollision.FinishPolygonMaterialsForGmSurf") {
        GmCollision c;
        c.separation = rv(); c.impulseNormal = rv(); c.contactPoint = rv();
        c.localMaterialA = lmat(); c.localMaterialB = lmat(); c.extraNegated = rv();
        LocIn s; s.surf = mkSphere(1.0f); s.iso = riso(1.0f); s.enabled = true;
        LocIn p; p.surf = mkPolygon(3, 1.0f, false); p.iso = riso(1.0f); p.enabled = true;
        wCol(IN, c); wLoc(IN, s); wLoc(IN, p);
        c.FinishPolygonMaterialsForGmSurf(s.view(), p.view());
        wCol(OUT, c);
    } END
    CASE("GmIso4.ScaleRowsForGmSurf") {
        GmIso4 t = riso(1.0f); GmVec3 s = rv(); w(IN, t); w(IN, s);
        t.ScaleRowsForGmSurf(s);
        w(OUT, t);
    } END
    CASE("GmBoxAligned.TriangleAxisOverlapsForGmSurf") {
        GmBoxAligned b{rvs(0.5f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmVec3 v0 = rvs(1.5f), v1 = rvs(1.5f), v2 = rvs(1.5f);
        GmVec3 axis = (i % 2) ? runit() : rv();
        w(IN, b); w(IN, v0); w(IN, v1); w(IN, v2); w(IN, axis);
        int r = b.TriangleAxisOverlapsForGmSurf(v0, v1, v2, axis);
        stat("GmBoxAligned.TriangleAxisOverlapsForGmSurf", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("GmBoxAligned.TrianglePlaneOverlapsForGmSurf") {
        GmBoxAligned b{rvs(0.5f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmVec3 v0 = rvs(1.5f); GmVec3 normal = (i % 2) ? runit() : rv();
        if (i % 5 == 0) normal.x = 0.0f;
        w(IN, b); w(IN, v0); w(IN, normal);
        int r = b.TrianglePlaneOverlapsForGmSurf(v0, normal);
        stat("GmBoxAligned.TrianglePlaneOverlapsForGmSurf", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("GmBoxAligned.OverlapsTriangleInLocalSpaceForGmSurf") {
        GmBoxAligned b{rvs(0.3f), {(float)U(0.05, 1.0), (float)U(0.05, 1.0), (float)U(0.05, 1.0)}};
        GmVec3 v0 = rvs(1.5f), v1 = rvs(1.5f), v2 = rvs(1.5f);
        w(IN, b); w(IN, v0); w(IN, v1); w(IN, v2);
        int r = b.OverlapsTriangleInLocalSpaceForGmSurf(v0, v1, v2);
        stat("GmBoxAligned.OverlapsTriangleInLocalSpaceForGmSurf", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("GmBoxAligned.SatAxisOverlapsForGmSurf") {
        float d = rf(), r = rf(); if (i % 2) r = std::fabs(d) * (float)U(0.5, 1.5);
        w(IN, d); w(IN, r);
        int res = GmBoxAligned::SatAxisOverlapsForGmSurf(d, r);
        w(OUT, (uint32_t)res);
    } END

    // ---- shape intersections (gmsurf_shape_intersections.cpp) ----
    CASE("SSpherePolygonCollide.EmitFeatureCollision") {
        LocIn s; s.surf = mkSphere((float)U(0.1, 1.0)); s.iso = riso(1.0f); s.enabled = true;
        LocIn p; p.surf = mkPolygon(3 + (int)(i % 2), 1.0f, false); p.iso = riso(1.0f); p.enabled = rng() % 4 != 0;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        GmVec3 center = rvs(1.0f), feature = rvs(1.5f); bool reject = rng() % 2;
        wLoc(IN, s); wLoc(IN, p); wBufIn(IN, buf); w(IN, center); w(IN, feature); w(IN, reject);
        LocatedGmSurf sv = s.view(), pv = p.view();
        SSpherePolygonCollide ctx{};
        ctx.sphere = &sv; ctx.polygon = &pv; ctx.poly = pv.Polygon();
        ctx.sphereCenterLocal = center;
        ctx.collisionBuffer = &buf;
        int r = ctx.EmitFeatureCollision(feature, reject ? 1 : 0);
        stat("SSpherePolygonCollide.EmitFeatureCollision", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_NotHandled") {
        LocIn a, b; a.surf = mkSphere(1.0f); a.iso = riso(1); b.surf = mkBox(rv(), rv()); b.iso = riso(1);
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, a); wLoc(IN, b); wBufIn(IN, buf);
        int r = GmCollision_NotHandled(a.view(), b.view(), buf);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Sphere_Sphere") {
        LocIn a, b;
        a.surf = mkSphere((float)U(0.05, 1.0)); b.surf = mkSphere((float)U(0.05, 1.0));
        a.iso = riso(0.5f); b.iso = riso(0.5f);
        if (i % 2) b.iso.translation = {a.iso.translation.x + (float)U(-1.5, 1.5), a.iso.translation.y + (float)U(-1.5, 1.5), a.iso.translation.z + (float)U(-1.5, 1.5)};
        if (i % 5 == 0) b.iso.translation = a.iso.translation;
        a.enabled = b.enabled = true;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, a); wLoc(IN, b); wBufIn(IN, buf);
        int r = GmCollision_Sphere_Sphere(a.view(), b.view(), buf);
        stat("GmCollision_Sphere_Sphere", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Sphere_Ellipsoid") {
        LocIn s, e;
        s.surf = mkSphere((float)U(0.05, 1.0)); e.surf = mkEllipsoid({(float)U(0.2, 1.2), (float)U(0.2, 1.2), (float)U(0.2, 1.2)});
        s.iso = riso(0.5f); e.iso = riso(0.5f);
        if (i % 2) e.iso.translation = {s.iso.translation.x + (float)U(-1.5, 1.5), s.iso.translation.y + (float)U(-1.5, 1.5), s.iso.translation.z + (float)U(-1.5, 1.5)};
        if (i % 7 == 0) e.iso.translation = s.iso.translation;
        s.enabled = e.enabled = true;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, s); wLoc(IN, e); wBufIn(IN, buf);
        int r = GmCollision_Sphere_Ellipsoid(s.view(), e.view(), buf);
        stat("GmCollision_Sphere_Ellipsoid", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Sphere_Box") {
        LocIn s, b;
        float radius = (float)U(0.05, 1.0);
        GmVec3 bc = rvs(0.3f), bh{(float)U(0.1, 1.0), (float)U(0.1, 1.0), (float)U(0.1, 1.0)};
        s.surf = mkSphere(radius);
        b.surf = mkBox(bc, bh);
        b.iso = riso(0.5f);
        // Sphere centre in box-local coordinates: inside the slab on two axes,
        // and just outside a face on the third (so every face branch is reached).
        int face = (int)(i % 4);
        GmVec3 q{bc.x + (float)U(-1.2, 1.2) * bh.x, bc.y + (float)U(-1.2, 1.2) * bh.y,
                 bc.z + (float)U(-1.2, 1.2) * bh.z};
        if (face == 0) q.x = bc.x + (rng() % 2 ? 1 : -1) * (bh.x + (float)U(-0.6, 0.6) * radius * 2);
        if (face == 1) q.y = bc.y + (rng() % 2 ? 1 : -1) * (bh.y + (float)U(-0.6, 0.6) * radius * 2);
        if (face == 2) q.z = bc.z + (rng() % 2 ? 1 : -1) * (bh.z + (float)U(-0.6, 0.6) * radius * 2);
        GmVec3 world = q;
        world.Mult(b.iso.rotation);
        s.iso = b.iso;
        s.iso.translation = world.AddForCollision(b.iso.translation);
        if (i % 300 == 299) s.iso.translation.x = fl(0x7fc00000u);   // quiet NaN centre
        s.enabled = b.enabled = true;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, s); wLoc(IN, b); wBufIn(IN, buf);
        int r = GmCollision_Sphere_Box(s.view(), b.view(), buf);
        stat("GmCollision_Sphere_Box", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Box_Box") {
        LocIn a, b;
        a.surf = mkBox(rvs(0.3f), {(float)U(0.1, 1.0), (float)U(0.1, 1.0), (float)U(0.1, 1.0)});
        b.surf = mkBox(rvs(0.3f), {(float)U(0.1, 1.0), (float)U(0.1, 1.0), (float)U(0.1, 1.0)});
        a.iso = riso(0.5f); b.iso = riso(0.5f);
        if (i % 2) b.iso.translation = {a.iso.translation.x + (float)U(-1.5, 1.5), a.iso.translation.y + (float)U(-1.5, 1.5), a.iso.translation.z + (float)U(-1.5, 1.5)};
        a.enabled = b.enabled = true;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, a); wLoc(IN, b); wBufIn(IN, buf);
        int r = GmCollision_Box_Box(a.view(), b.view(), buf);
        stat("GmCollision_Box_Box", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Sphere_Polygon") {
        LocIn s, p;
        int nv = 3 + (int)(i % 2);
        p.surf = mkPolygon(nv, (float)U(0.5, 1.5), rng() % 3 == 0);
        p.iso = riso(0.7f); p.enabled = rng() % 5 != 0;
        // Sphere: local point near the polygon, pushed along its normal, then placed in world.
        GmSurfPolygon *poly = (GmSurfPolygon *)p.surf;
        GmVec3 local = {(float)U(-1.2, 1.2), (float)U(-1.2, 1.2), (float)U(-0.6, 0.6)};
        GmVec3 nrm = poly->normal;
        float radius = (float)U(0.05, 1.0);
        float h = (float)U(-1.0, 1.0) * radius;
        GmVec3 center{local.x + nrm.x * h, local.y + nrm.y * h, local.z + nrm.z * h};
        if (i % 3 == 0) center = rvs(1.5f);
        if (p.enabled) center.Mult(p.iso);
        s.surf = mkSphere(radius); s.iso = riso(0.0f);
        s.iso.translation = center;
        s.enabled = rng() % 6 != 0;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, s); wLoc(IN, p); wBufIn(IN, buf);
        int r = GmCollision_Sphere_Polygon(s.view(), p.view(), buf);
        stat("GmCollision_Sphere_Polygon", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Ellipsoid_Polygon") {
        LocIn e, p;
        int nv = 3 + (int)(i % 2);
        p.surf = mkPolygon(nv, (float)U(0.5, 1.5), rng() % 3 == 0);
        p.iso = riso(0.7f); p.enabled = rng() % 5 != 0;
        GmSurfPolygon *poly = (GmSurfPolygon *)p.surf;
        GmVec3 radii{(float)U(0.2, 1.5), (float)U(0.2, 1.5), (float)U(0.2, 1.5)};
        GmVec3 local = {(float)U(-1.2, 1.2), (float)U(-1.2, 1.2), (float)U(-0.6, 0.6)};
        float h = (float)U(-1.0, 1.0) * radii.x;
        GmVec3 center{local.x + poly->normal.x * h, local.y + poly->normal.y * h, local.z + poly->normal.z * h};
        if (i % 3 == 0) center = rvs(1.5f);
        if (p.enabled) center.Mult(p.iso);
        e.surf = mkEllipsoid(radii); e.iso = riso(0.0f);
        e.iso.translation = center;
        e.enabled = rng() % 6 != 0;
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wLoc(IN, e); wLoc(IN, p); wBufIn(IN, buf);
        int r = GmCollision_Ellipsoid_Polygon(e.view(), p.view(), buf);
        stat("GmCollision_Ellipsoid_Polygon", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END

    // ---- triangle intersection (gmsurf_triangle_intersection.cpp) ----
    auto randSigned = [](void) -> float {
        switch (rng() % 8) {
        case 0: return 0.0f;
        case 1: return fl(0x80000000u);
        case 2: return (float)U(-1e-6, 1e-6);
        default: return (float)U(-1.5, 1.5);
        }
    };
    CASE("TriTriInterval.BuildNoDiv") {
        float c0 = rf(), c1 = rf(), c2 = rf();
        float s0 = randSigned(), s1 = randSigned(), s2 = randSigned();
        if (i % 5 == 0) { s0 = 0.0f; }
        if (i % 7 == 0) { s0 = 0.0f; s1 = 0.0f; }
        if (i % 11 == 0) { s0 = 0.0f; s1 = 0.0f; s2 = 0.0f; }
        w(IN, c0); w(IN, c1); w(IN, c2); w(IN, s0); w(IN, s1); w(IN, s2);
        TriTriInterval t = TriTriInterval::BuildNoDiv(c0, c1, c2, s0, s1, s2);
        stat("TriTriInterval.BuildNoDiv", t.coplanar);
        w(OUT, t.base); w(OUT, t.delta0); w(OUT, t.delta1); w(OUT, t.scale0); w(OUT, t.scale1); w(OUT, (uint32_t)t.coplanar);
    } END
    CASE("TriTriInterval.OverlapsScaled") {
        auto randInterval = [&]() {
            TriTriInterval t;
            t.base = rf(); t.delta0 = rf(); t.delta1 = rf(); t.scale0 = randSigned(); t.scale1 = randSigned();
            t.coplanar = 0;
            return t;
        };
        TriTriInterval a = randInterval(), b = randInterval();
        if (i % 2) { b = a; b.base += (float)U(-0.1, 0.1); }
        auto wI = [](std::vector<uint32_t> &o, const TriTriInterval &t) {
            w(o, t.base); w(o, t.delta0); w(o, t.delta1); w(o, t.scale0); w(o, t.scale1); w(o, (uint32_t)t.coplanar);
        };
        wI(IN, a); wI(IN, b);
        int r = a.OverlapsScaled(b);
        stat("TriTriInterval.OverlapsScaled", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("CoplanarTriTriProjection.FromNormal") {
        GmVec3 normal = rv();
        if (i % 4 == 0) { normal.x = normal.y; }   // ties
        if (i % 6 == 0) { normal.y = normal.z; }
        w(IN, normal);
        CoplanarTriTriProjection p = CoplanarTriTriProjection::FromNormal(normal);
        w(OUT, (uint32_t)p.axisU); w(OUT, (uint32_t)p.axisV);
    } END
    CASE("CoplanarTriTriProjection.ProjectU") {
        GmVec3 v = rv(); uint32_t au = (uint32_t)(rng() % 3), av = (uint32_t)(rng() % 3);
        CoplanarTriTriProjection p{(GmAxis)au, (GmAxis)av};
        w(IN, au); w(IN, av); w(IN, v);
        w(OUT, p.ProjectU(v));
    } END
    CASE("CoplanarTriTriProjection.ProjectV") {
        GmVec3 v = rv(); uint32_t au = (uint32_t)(rng() % 3), av = (uint32_t)(rng() % 3);
        CoplanarTriTriProjection p{(GmAxis)au, (GmAxis)av};
        w(IN, au); w(IN, av); w(IN, v);
        w(OUT, p.ProjectV(v));
    } END
    CASE("CoplanarTriTriProjection.EdgeEdgeIntersectsInclusive") {
        uint32_t au = (uint32_t)(rng() % 3), av = (uint32_t)(rng() % 3);
        CoplanarTriTriProjection p{(GmAxis)au, (GmAxis)av};
        GmVec3 a0 = rvs(1.0f), a1 = rvs(1.0f), b0 = rvs(1.0f), b1 = rvs(1.0f);
        if (i % 3 == 0) { b0 = a0; }
        if (i % 5 == 0) { b1 = {a1.x * 0.5f + a0.x * 0.5f, a1.y * 0.5f + a0.y * 0.5f, a1.z * 0.5f + a0.z * 0.5f}; }
        w(IN, au); w(IN, av); w(IN, a0); w(IN, a1); w(IN, b0); w(IN, b1);
        int r = p.EdgeEdgeIntersectsInclusive(a0, a1, b0, b1);
        stat("CoplanarTriTriProjection.EdgeEdgeIntersectsInclusive", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("CoplanarTriTriProjection.EdgeSignedArea") {
        uint32_t au = (uint32_t)(rng() % 3), av = (uint32_t)(rng() % 3);
        CoplanarTriTriProjection p{(GmAxis)au, (GmAxis)av};
        GmVec3 s = rvs(1.0f), e = rvs(1.0f), q = rvs(1.0f);
        w(IN, au); w(IN, av); w(IN, s); w(IN, e); w(IN, q);
        w(OUT, p.EdgeSignedArea(s, e, q));
    } END
    CASE("CoplanarTriTriProjection.PointStrictlyInsideTri") {
        uint32_t au = (uint32_t)(rng() % 3), av = (uint32_t)(rng() % 3);
        CoplanarTriTriProjection p{(GmAxis)au, (GmAxis)av};
        GmVec3 q = rvs(1.0f), t0 = rvs(1.0f), t1 = rvs(1.0f), t2 = rvs(1.0f);
        w(IN, au); w(IN, av); w(IN, q); w(IN, t0); w(IN, t1); w(IN, t2);
        int r = p.PointStrictlyInsideTri(q, t0, t1, t2);
        stat("CoplanarTriTriProjection.PointStrictlyInsideTri", r);
        w(OUT, (uint32_t)r);
    } END
    CASE("GmCoplanarTriTri") {
        // Mostly coplanar triangles in a random plane.
        GmVec3 nrm = runit();
        GmVec3 e1{nrm.y, -nrm.x, 0.0f};
        if (std::fabs(e1.x) + std::fabs(e1.y) < 1e-3f) e1 = {1, 0, 0};
        GmVec3 e2{nrm.x * nrm.z, nrm.y * nrm.z, -(nrm.x * nrm.x + nrm.y * nrm.y)};
        auto onPlane = [&]() { float a = (float)U(-1, 1), b = (float)U(-1, 1); return GmVec3{a * e1.x + b * e2.x, a * e1.y + b * e2.y, a * e1.z + b * e2.z}; };
        GmVec3 tA[3], tB[3];
        for (auto &v : tA) v = onPlane();
        for (auto &v : tB) v = (i % 2) ? onPlane() : rvs(1.0f);
        if (i % 4 == 0) { tB[0] = tA[0]; tB[1] = tA[1]; }
        w(IN, nrm);
        for (auto &v : tA) w(IN, v);
        for (auto &v : tB) w(IN, v);
        int r = GmCoplanarTriTri(nrm, tA[0], tA[1], tA[2], tB[0], tB[1], tB[2]);
        stat("GmCoplanarTriTri", r);
        w(OUT, (uint32_t)r);
    } END

    // SMeshMeshCollide members and mesh-pair traversal.
    CASE("SMeshMeshCollide.EmitCollision") {
        GmSurfMesh *ma, *mb; GmIso4 isoA, isoB; randMeshPair(ma, mb, isoA, isoB);
        GmIso4 bToA = riso(1.0f);
        uint32_t ka = (uint32_t)(rng() % ma->TriangleCount()), kb = (uint32_t)(rng() % mb->TriangleCount());
        GmSurfMeshTriangle ta = ma->Triangle(ka), tb = mb->Triangle(kb);
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wSurf(IN, ma); w(IN, isoA); w(IN, bToA); wTri(IN, ta); wTri(IN, tb); wBufIn(IN, buf);
        SMeshMeshCollide ctx{};
        ctx.meshA = ma; ctx.meshB = mb; ctx.collisionBuffer = &buf; ctx.isoA = &isoA; ctx.bToA = bToA;
        ctx.EmitCollision(ta, tb);
        wBuf(OUT, buf);
    } END
    CASE("SMeshMeshCollide.TriTri") {
        GmSurfMesh *ma, *mb; GmIso4 isoA, isoB; randMeshPair(ma, mb, isoA, isoB);
        GmIso4 bToA = isoB; bToA.MultInverse(isoA);
        GmMat3 absM{};
        absM.basisX = {fabsf(bToA.rotation.basisX.x), fabsf(bToA.rotation.basisX.y), fabsf(bToA.rotation.basisX.z)};
        absM.basisY = {fabsf(bToA.rotation.basisY.x), fabsf(bToA.rotation.basisY.y), fabsf(bToA.rotation.basisY.z)};
        absM.basisZ = {fabsf(bToA.rotation.basisZ.x), fabsf(bToA.rotation.basisZ.y), fabsf(bToA.rotation.basisZ.z)};
        uint32_t ka = (uint32_t)(rng() % ma->TriangleCount());
        // Among a few random B triangles, take the one whose centroid (in A) is nearest.
        auto centroidInA = [&](const GmSurfMesh *m, uint32_t k, const GmIso4 *toA) {
            const GmSurfMeshTriangle &t = m->Triangle(k);
            GmVec3 c{0, 0, 0};
            for (int v = 0; v < 3; v++) { GmVec3 p = m->Vertex(t.vertexIndex[v]); c.x += p.x / 3; c.y += p.y / 3; c.z += p.z / 3; }
            if (toA) c.Mult(*toA);
            return c;
        };
        GmVec3 centA = centroidInA(ma, ka, nullptr);
        uint32_t kb = (uint32_t)(rng() % mb->TriangleCount());
        float best = 1e30f;
        for (int cand = 0; cand < 12; cand++) {
            uint32_t k = (uint32_t)(rng() % mb->TriangleCount());
            GmVec3 cb = centroidInA(mb, k, &bToA);
            float d = (cb.x - centA.x) * (cb.x - centA.x) + (cb.y - centA.y) * (cb.y - centA.y) + (cb.z - centA.z) * (cb.z - centA.z);
            if (d < best) { best = d; kb = k; }
        }
        VecBuf buf; randBuf(buf, (int)(rng() % 3));
        wSurf(IN, ma); wSurf(IN, mb); w(IN, isoA); w(IN, bToA); w(IN, absM); wBufIn(IN, buf);
        w(IN, ka); w(IN, kb);
        SMeshMeshCollide ctx{};
        ctx.meshA = ma; ctx.meshB = mb; ctx.collisionBuffer = &buf; ctx.isoA = &isoA; ctx.bToA = bToA; ctx.absBToARotation = absM;
        // Leaf cells carrying the triangle indices (bounds are not read by TriTri).
        GmMeshOctreeCell ca = SMeshOctreeCell::Triangle(GmBoxAligned{}, ka);
        GmMeshOctreeCell cb = SMeshOctreeCell::Triangle(GmBoxAligned{}, kb);
        int r = ctx.TriTri(ca, cb);
        stat("SMeshMeshCollide.TriTri", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END
    CASE("SMeshMeshCollide.TreeTree") {
        GmSurfMesh *ma, *mb; GmIso4 isoA, isoB; randMeshPair(ma, mb, isoA, isoB);
        GmIso4 bToA = isoB; bToA.MultInverse(isoA);
        GmMat3 absM{};
        absM.basisX = {fabsf(bToA.rotation.basisX.x), fabsf(bToA.rotation.basisX.y), fabsf(bToA.rotation.basisX.z)};
        absM.basisY = {fabsf(bToA.rotation.basisY.x), fabsf(bToA.rotation.basisY.y), fabsf(bToA.rotation.basisY.z)};
        absM.basisZ = {fabsf(bToA.rotation.basisZ.x), fabsf(bToA.rotation.basisZ.y), fabsf(bToA.rotation.basisZ.z)};
        VecBuf buf; randBuf(buf, (int)(rng() % 2));
        uint32_t ia = i % 4 == 0 ? cellIdx(ma) : 0u, ib = i % 4 == 0 ? cellIdx(mb) : 0u;
        wSurf(IN, ma); wSurf(IN, mb); w(IN, isoA); w(IN, bToA); w(IN, absM); wBufIn(IN, buf);
        w(IN, ia); w(IN, ib);
        SMeshMeshCollide ctx{};
        ctx.meshA = ma; ctx.meshB = mb; ctx.collisionBuffer = &buf; ctx.isoA = &isoA; ctx.bToA = bToA; ctx.absBToARotation = absM;
        ctx.TreeTree(ia, ib);
        stat("SMeshMeshCollide.TreeTree", ctx.hit);
        w(OUT, (uint32_t)ctx.hit); wBuf(OUT, buf);
    } END
    CASE("GmCollision_Mesh_Mesh") {
        GmSurfMesh *ma, *mb; GmIso4 isoA, isoB; randMeshPair(ma, mb, isoA, isoB);
        LocIn a, b;
        a.surf = ma; a.iso = isoA; a.enabled = true;
        b.surf = mb; b.iso = isoB; b.enabled = true;
        VecBuf buf; randBuf(buf, (int)(rng() % 2));
        wLoc(IN, a); wLoc(IN, b); wBufIn(IN, buf);
        int r = GmCollision_Mesh_Mesh(a.view(), b.view(), buf);
        stat("GmCollision_Mesh_Mesh", r);
        w(OUT, (uint32_t)r); wBuf(OUT, buf);
    } END

    for (auto &s : stats) {
        fprintf(stderr, "%-58s vectors=%d hit=%.1f%%\n", s.first.c_str(), s.second.first,
                s.second.first ? 100.0 * s.second.second / s.second.first : 0.0);
    }
    return 0;
}
