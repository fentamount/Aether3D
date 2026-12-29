#include "aether/geometry/BMesh.hpp"
#include "aether/geometry/MeshCleanupOps.hpp"
#include "aether/geometry/Triangulation.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <vector>

using namespace aether::geometry;

// The bundled gtest shim does not abort on ASSERT_*, so guard explicitly.
#define REQUIRE(x)        \
    do {                  \
        const bool ok_ = static_cast<bool>(x); \
        EXPECT_TRUE(ok_); \
        if (!ok_) return; \
    } while (false)

namespace {

BMFace* face(BMesh& m, std::initializer_list<BMVert*> vs) {
    std::vector<BMVert*> v(vs);
    return m.addFace(v);
}

std::vector<BMLoop*> loops(const BMFace* f) {
    std::vector<BMLoop*> out;
    BMLoop* l = f->loop;
    for (uint32_t i = 0; i < f->degree; ++i, l = l->next) out.push_back(l);
    return out;
}

// Two UV layers derived from position, so interpolated values are predictable.
void planarUv(BMesh& m) {
    for (BMFace* f : m.faces())
        for (BMLoop* l : loops(f)) {
            const glm::dvec3 p = l->vert->co;
            l->uv = {glm::dvec2(p.x + p.z, p.y + p.z), glm::dvec2(2.0 * p.x, 2.0 * p.y)};
        }
}

std::vector<FaceHandle> allFaces(const BMesh& m) {
    std::vector<FaceHandle> out;
    for (BMFace* f : m.faces()) out.push_back(m.handle(f));
    return out;
}

std::vector<VertHandle> allVerts(const BMesh& m) {
    std::vector<VertHandle> out;
    for (BMVert* v : m.vertices()) out.push_back(m.handle(v));
    return out;
}

void buildCube(BMesh& m, BMVert* (&v)[8]) {
    const double p[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                            {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    for (int i = 0; i < 8; ++i) v[i] = m.addVertex({p[i][0], p[i][1], p[i][2]});
    face(m, {v[0], v[3], v[2], v[1]});
    face(m, {v[4], v[5], v[6], v[7]});
    face(m, {v[0], v[1], v[5], v[4]});
    face(m, {v[1], v[2], v[6], v[5]});
    face(m, {v[2], v[3], v[7], v[6]});
    face(m, {v[3], v[0], v[4], v[7]});
}

double signedVolume(const BMesh& m) {
    double sum = 0.0;
    for (BMFace* f : m.faces()) {
        const auto ls = loops(f);
        for (std::size_t i = 1; i + 1 < ls.size(); ++i)
            sum += glm::dot(ls[0]->vert->co,
                            glm::cross(ls[i]->vert->co, ls[i + 1]->vert->co));
    }
    return sum / 6.0;
}

bool allUvFinite(const BMesh& m, std::size_t layers) {
    for (BMFace* f : m.faces())
        for (BMLoop* l : loops(f)) {
            if (l->uv.size() != layers) return false;
            for (const auto& uv : l->uv)
                if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
        }
    return true;
}

bool cleanTopology(const BMesh& m) {
    const TopologyReport r = m.validateTopology();
    return r.is_valid && !r.broken_radial_cycles && !r.broken_disk_cycles && !r.degenerate_edges &&
           !r.degenerate_faces && !r.winding_conflicts && !r.non_manifold_edges && !r.wire_edges;
}

// Two triangles sharing edge a-b; c is above, d below.
struct TrianglePair {
    BMesh m;
    BMVert *a, *b, *c, *d;
    TrianglePair(glm::dvec3 pa, glm::dvec3 pb, glm::dvec3 pc, glm::dvec3 pd) {
        a = m.addVertex(pa);
        b = m.addVertex(pb);
        c = m.addVertex(pc);
        d = m.addVertex(pd);
        face(m, {a, b, c});
        face(m, {b, a, d});
    }
    BMEdge* shared() { return m.resolve(m.findEdge(m.handle(a), m.handle(b))); }
};

}  // namespace

TEST(Poke, CubeAllFacesWithOffsetPreservesManifoldAndUV) {
    BMesh m;
    BMVert* v[8];
    buildCube(m, v);
    planarUv(m);
    for (int i = 0; i < 8; ++i) v[i]->weights = {static_cast<float>(i)};
    const double volumeBefore = signedVolume(m);
    const auto revision = m.revision();
    PokeOptions options;
    options.offset = 0.25f;
    const OpResult r = ModelingOps::pokeFaces(m, allFaces(m), options);
    REQUIRE(r.ok);
    EXPECT_EQ(r.createdVertices, 6u);
    EXPECT_EQ(r.createdFaces, 24u);
    EXPECT_EQ(r.removedFaces, 6u);
    EXPECT_EQ(m.vertices().size(), 14u);
    EXPECT_EQ(m.edges().size(), 36u);
    EXPECT_EQ(m.faces().size(), 24u);
    EXPECT_TRUE(cleanTopology(m));
    EXPECT_EQ(m.validateTopology().manifold_edges, 36u);
    EXPECT_TRUE(m.revision() > revision);
    // 1 + 6 pyramids of base 1 and height 0.25.
    EXPECT_NEAR(volumeBefore, 1.0, 1e-9);
    EXPECT_NEAR(signedVolume(m), 1.5, 1e-9);
    EXPECT_TRUE(allUvFinite(m, 2u));
    // The bottom center is vertex index 8 (faces are processed in id order).
    EXPECT_NEAR(m.vertices()[8]->co.z, -0.25, 1e-9);
    REQUIRE(m.vertices()[8]->weights.size() == 1u);
    EXPECT_NEAR(m.vertices()[8]->weights[0], 1.5f, 1e-6f);
    DirtyMeshCache cache;
    const auto& gpu = cache.update(m);
    EXPECT_EQ(gpu.indices.size(), 72u);
    for (const auto& gv : gpu.vertices)
        EXPECT_TRUE(std::isfinite(gv.position.x + gv.position.y + gv.position.z));
}

TEST(Poke, PentagonNgonProducesFiveTriangles) {
    BMesh m;
    auto* a = m.addVertex({0, 0, 0});
    auto* b = m.addVertex({2, 0, 0});
    auto* c = m.addVertex({3, 1, 0});
    auto* d = m.addVertex({1.5, 2, 0});
    auto* e = m.addVertex({0, 1, 0});
    BMFace* f = face(m, {a, b, c, d, e});
    planarUv(m);
    const OpResult r = ModelingOps::pokeFaces(m, {m.handle(f), m.handle(f)});  // deduplicated
    REQUIRE(r.ok);
    EXPECT_EQ(m.faces().size(), 5u);
    for (BMFace* t : m.faces()) EXPECT_EQ(t->degree, 3u);
    EXPECT_TRUE(cleanTopology(m));
    EXPECT_EQ(m.validateTopology().boundary_edges, 5u);
    BMVert* center = m.vertices().back();
    EXPECT_NEAR(center->co.x, 1.3, 1e-9);
    EXPECT_NEAR(center->co.y, 0.8, 1e-9);
    int centerLoops = 0;
    for (BMFace* t : m.faces())
        for (BMLoop* l : loops(t))
            if (l->vert == center) {
                ++centerLoops;
                REQUIRE(l->uv.size() == 2u);
                EXPECT_NEAR(l->uv[0].x, 1.3, 1e-9);
                EXPECT_NEAR(l->uv[0].y, 0.8, 1e-9);
                EXPECT_NEAR(l->uv[1].x, 2.6, 1e-9);
            }
    EXPECT_EQ(centerLoops, 5);
}

TEST(Poke, RelativeOffsetBoundsCenterAndStaleRejection) {
    BMesh m;
    auto* a = m.addVertex({0, 0, 0});
    auto* b = m.addVertex({4, 0, 0});
    auto* c = m.addVertex({0, 2, 0});
    BMFace* f = face(m, {a, b, c});
    const FaceHandle h = m.handle(f);
    PokeOptions options;
    options.centerMode = PokeCenterMode::BoundsCenter;
    options.offset = 1.0f;
    options.relativeOffset = true;
    REQUIRE(ModelingOps::pokeFaces(m, {h}, options).ok);
    const glm::dvec3 co = m.vertices().back()->co;
    EXPECT_NEAR(co.x, 2.0, 1e-9);
    EXPECT_NEAR(co.y, 1.0, 1e-9);
    EXPECT_NEAR(co.z, (std::sqrt(5.0) + std::sqrt(5.0) + std::sqrt(4.0 + 1.0)) / 3.0, 1e-6);
    const auto revision = m.revision();
    EXPECT_FALSE(ModelingOps::pokeFaces(m, {h}).ok);
    EXPECT_FALSE(ModelingOps::pokeFaces(m, {}).ok);
    EXPECT_EQ(m.revision(), revision);
}

TEST(Poke, ZeroAreaFaceRollsBackWholeBatch) {
    BMesh m;
    auto* a = m.addVertex({0, 0, 0});
    auto* b = m.addVertex({1, 0, 0});
    auto* c = m.addVertex({0, 1, 0});
    auto* d = m.addVertex({5, 0, 0});
    auto* e = m.addVertex({6, 0, 0});
    auto* g = m.addVertex({7, 0, 0});
    BMFace* good = face(m, {a, b, c});
    BMFace* flat = face(m, {d, e, g});
    const FaceHandle goodHandle = m.handle(good);
    const auto revision = m.revision();
    EXPECT_FALSE(ModelingOps::pokeFaces(m, {goodHandle, m.handle(flat)}).ok);
    EXPECT_EQ(m.revision(), revision);
    EXPECT_EQ(m.faces().size(), 2u);
    EXPECT_EQ(m.vertices().size(), 6u);
    EXPECT_TRUE(m.isAlive(goodHandle));
}

TEST(TrisToQuads, RestoresTriangulatedCubeToSixQuads) {
    BMesh m;
    BMVert* v[8];
    buildCube(m, v);
    planarUv(m);
    for (const FaceHandle h : allFaces(m)) {
        const auto ls = loops(m.resolve(h));
        std::vector<BMVert*> q;
        std::vector<std::vector<glm::dvec2>> uv;
        for (BMLoop* l : ls) {
            q.push_back(l->vert);
            uv.push_back(l->uv);
        }
        REQUIRE(m.killFace(h));
        for (const auto& tri : {std::vector<int>{0, 1, 2}, std::vector<int>{0, 2, 3}}) {
            BMFace* t = face(m, {q[tri[0]], q[tri[1]], q[tri[2]]});
            const auto tl = loops(t);
            for (int i = 0; i < 3; ++i) tl[i]->uv = uv[tri[i]];
        }
    }
    REQUIRE(m.faces().size() == 12u);
    const OpResult r = ModelingOps::trisToQuads(m, allFaces(m));
    REQUIRE(r.ok);
    EXPECT_EQ(r.createdFaces, 6u);
    EXPECT_EQ(r.removedFaces, 12u);
    EXPECT_EQ(m.faces().size(), 6u);
    for (BMFace* f : m.faces()) EXPECT_EQ(f->degree, 4u);
    EXPECT_EQ(m.edges().size(), 12u);
    EXPECT_EQ(m.vertices().size(), 8u);
    EXPECT_TRUE(cleanTopology(m));
    EXPECT_EQ(m.validateTopology().manifold_edges, 12u);
    EXPECT_NEAR(signedVolume(m), 1.0, 1e-9);
    EXPECT_TRUE(allUvFinite(m, 2u));
    for (BMFace* f : m.faces())
        for (BMLoop* l : loops(f)) {
            const glm::dvec3 p = l->vert->co;
            EXPECT_NEAR(l->uv[0].x, p.x + p.z, 1e-12);
            EXPECT_NEAR(l->uv[0].y, p.y + p.z, 1e-12);
        }
}

TEST(TrisToQuads, RespectsSeamAndAngleThresholds) {
    TrianglePair seam({0, 0, 0}, {1, 0, 0}, {0.5, 0.5, 0}, {0.5, -0.5, 0});
    seam.shared()->seam = true;
    const auto revision = seam.m.revision();
    OpResult r = ModelingOps::trisToQuads(seam.m, allFaces(seam.m));
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(r.createdFaces, 0u);
    EXPECT_EQ(seam.m.faces().size(), 2u);
    EXPECT_EQ(seam.m.revision(), revision);
    TrisToQuadsOptions ignoreSeam;
    ignoreSeam.compareSeam = false;
    r = ModelingOps::trisToQuads(seam.m, allFaces(seam.m), ignoreSeam);
    EXPECT_EQ(r.createdFaces, 1u);
    EXPECT_EQ(seam.m.faces().size(), 1u);
    EXPECT_TRUE(cleanTopology(seam.m));

    TrianglePair bent({0, 0, 0}, {1, 0, 0}, {0.5, 0.5, 0}, {0.5, 0, 0.5});
    r = ModelingOps::trisToQuads(bent.m, allFaces(bent.m));
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(r.createdFaces, 0u);
    EXPECT_EQ(bent.m.faces().size(), 2u);
}

TEST(TrisToQuads, RejectsConcaveDartPair) {
    // The quad a, d, b, c has a reflex corner at b.
    TrianglePair dart({0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {2, -1, 0});
    TrisToQuadsOptions loose;
    loose.maxShapeAngleRadians = 3.14f;  // only convexity can reject it
    const auto revision = dart.m.revision();
    const OpResult r = ModelingOps::trisToQuads(dart.m, allFaces(dart.m), loose);
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(r.createdFaces, 0u);
    EXPECT_EQ(dart.m.faces().size(), 2u);
    EXPECT_EQ(dart.m.revision(), revision);
    EXPECT_TRUE(cleanTopology(dart.m));
}

TEST(TrisToQuads, UvSeamBlocksJoinAndTinyMeshStillJoins) {
    TrianglePair pair({0, 0, 0}, {1e-4, 0, 0}, {5e-5, 5e-5, 0}, {5e-5, -5e-5, 0});
    planarUv(pair.m);
    for (BMLoop* l : loops(pair.m.faces()[1])) l->uv[1].x += 0.5;
    OpResult r = ModelingOps::trisToQuads(pair.m, allFaces(pair.m));
    EXPECT_EQ(r.createdFaces, 0u);
    TrisToQuadsOptions ignoreUv;
    ignoreUv.compareUVs = false;
    r = ModelingOps::trisToQuads(pair.m, allFaces(pair.m), ignoreUv);
    EXPECT_EQ(r.createdFaces, 1u);
}

TEST(MergeByDistance, WeldsSplitOpenQuadsIntoManifoldSheet) {
    BMesh m;
    auto* a = m.addVertex({0, 0, 0});
    auto* b = m.addVertex({1, 0, 0});
    auto* c = m.addVertex({1, 1, 0});
    auto* d = m.addVertex({0, 1, 0});
    auto* e = m.addVertex({1.00001, 0, 0});
    auto* f = m.addVertex({2, 0, 0});
    auto* g = m.addVertex({2, 1, 0});
    auto* h = m.addVertex({1.00001, 1, 0});
    face(m, {a, b, c, d});
    face(m, {e, f, g, h});
    planarUv(m);
    b->weights = {0.0f};
    e->weights = {1.0f};
    m.resolve(m.findEdge(m.handle(h), m.handle(e)))->seam = true;
    MergeByDistanceOptions options;
    options.distance = 1e-3f;
    const MergeResult r = ModelingOps::mergeByDistance(m, allVerts(m), options);
    REQUIRE(r.ok);
    EXPECT_EQ(r.mergedVertices, 2u);
    EXPECT_EQ(r.removedEdges, 1u);
    EXPECT_EQ(r.removedFaces, 0u);
    EXPECT_EQ(m.vertices().size(), 6u);
    EXPECT_EQ(m.edges().size(), 7u);
    EXPECT_EQ(m.faces().size(), 2u);
    EXPECT_TRUE(cleanTopology(m));
    EXPECT_EQ(m.validateTopology().manifold_edges, 1u);
    EXPECT_EQ(m.validateTopology().boundary_edges, 6u);
    EXPECT_NEAR(b->co.x, 1.000005, 1e-9);
    REQUIRE(b->weights.size() == 1u);
    EXPECT_NEAR(b->weights[0], 0.5f, 1e-6f);
    const BMEdge* weld = m.resolve(m.findEdge(m.handle(b), m.handle(c)));
    REQUIRE(weld != nullptr);
    EXPECT_TRUE(weld->seam);  // carried over from the removed edge
    EXPECT_TRUE(allUvFinite(m, 2u));
}

TEST(MergeByDistance, CollapsesTinySliverFaceAndCleansDegenerate) {
    BMesh m;
    BMVert* v[8];
    buildCube(m, v);
    planarUv(m);
    // Shorten edge 2-6 to 0.002.
    v[6]->co = glm::dvec3(1, 1, 0.002);
    MergeByDistanceOptions options;
    options.distance = 0.01f;
    const MergeResult r = ModelingOps::mergeByDistance(m, allVerts(m), options);
    REQUIRE(r.ok);
    EXPECT_EQ(r.mergedVertices, 1u);
    EXPECT_EQ(m.vertices().size(), 7u);
    EXPECT_EQ(m.edges().size(), 11u);
    EXPECT_EQ(m.faces().size(), 6u);
    EXPECT_TRUE(cleanTopology(m));
    EXPECT_EQ(m.validateTopology().manifold_edges, 11u);
    EXPECT_TRUE(allUvFinite(m, 2u));

    // A sliver quad whose two ends both collapse disappears entirely.
    BMesh s;
    auto* a = s.addVertex({0, 0, 0});
    auto* b = s.addVertex({1, 0, 0});
    auto* c = s.addVertex({1, 1, 0});
    auto* d = s.addVertex({0, 1, 0});
    auto* e = s.addVertex({1.002, 0, 0});
    auto* f = s.addVertex({1.002, 1, 0});
    auto* g = s.addVertex({2, 0, 0});
    auto* h = s.addVertex({2, 1, 0});
    face(s, {a, b, c, d});
    face(s, {b, e, f, c});  // sliver
    face(s, {e, g, h, f});
    const MergeResult sr = ModelingOps::mergeByDistance(s, allVerts(s), options);
    REQUIRE(sr.ok);
    EXPECT_EQ(sr.mergedVertices, 2u);
    EXPECT_EQ(sr.removedFaces, 1u);
    EXPECT_EQ(sr.removedEdges, 3u);
    EXPECT_EQ(s.faces().size(), 2u);
    EXPECT_EQ(s.edges().size(), 7u);
    EXPECT_TRUE(cleanTopology(s));
}

TEST(MergeByDistance, PreservesUnselectedAndNoOpOnZeroMatches) {
    BMesh m;
    auto a = m.createVertex({0, 0, 0});
    auto b = m.createVertex({0.001, 0, 0});
    auto c = m.createVertex({0.002, 0, 0});
    MergeByDistanceOptions options;
    options.distance = 1e-4f;
    const auto revision = m.revision();
    MergeResult r = ModelingOps::mergeByDistance(m, allVerts(m), options);
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(r.mergedVertices, 0u);
    EXPECT_EQ(m.revision(), revision);

    options.distance = 0.01f;
    r = ModelingOps::mergeByDistance(m, {a, b}, options);
    EXPECT_EQ(r.mergedVertices, 1u);
    EXPECT_TRUE(m.isAlive(a));
    EXPECT_FALSE(m.isAlive(b));
    EXPECT_TRUE(m.isAlive(c));
    EXPECT_NEAR(m.resolve(c)->co.x, 0.002, 1e-12);

    const auto before = m.revision();
    EXPECT_FALSE(ModelingOps::mergeByDistance(m, {a, b}, options).ok);  // b is stale
    options.distance = -1.0f;
    EXPECT_FALSE(ModelingOps::mergeByDistance(m, {a, c}, options).ok);
    EXPECT_EQ(m.revision(), before);
}

TEST(MergeByDistance, UnselectedTargetsKeepPositionAndStaySeparate) {
    BMesh m;
    auto left = m.createVertex({0, 0, 0});
    auto middle = m.createVertex({0.008, 0, 0});
    auto right = m.createVertex({0.017, 0, 0});
    MergeByDistanceOptions options;
    options.distance = 0.01f;
    options.unselectedTargets = true;
    const MergeResult r = ModelingOps::mergeByDistance(m, {middle}, options);
    EXPECT_EQ(r.mergedVertices, 1u);
    EXPECT_TRUE(m.isAlive(left));
    EXPECT_TRUE(m.isAlive(right));
    EXPECT_FALSE(m.isAlive(middle));
    EXPECT_NEAR(m.resolve(left)->co.x, 0.0, 1e-12);  // nearest target, not moved
}

TEST(MergeByDistance, DuplicatePinchedAndWireGeometry) {
    MergeByDistanceOptions options;
    options.distance = 0.01f;

    // Two coincident triangles with the same orientation keep only one.
    BMesh d;
    auto* a = d.addVertex({0, 0, 0});
    auto* b = d.addVertex({1, 0, 0});
    auto* c = d.addVertex({0, 1, 0});
    face(d, {a, b, c});
    face(d, {d.addVertex({0, 0, 0.001}), d.addVertex({1, 0, 0.001}),
             d.addVertex({0, 1, 0.001})});
    MergeResult r = ModelingOps::mergeByDistance(d, allVerts(d), options);
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(r.removedFaces, 1u);
    EXPECT_EQ(d.faces().size(), 1u);
    EXPECT_EQ(d.edges().size(), 3u);

    // A bow-tie created by welding opposite corners splits into two triangles.
    BMesh p;
    auto* p0 = p.addVertex({0, 0, 0});
    auto* p1 = p.addVertex({-1, -1, 0});
    auto* p2 = p.addVertex({-1, 1, 0});
    auto* p3 = p.addVertex({0.001, 0, 0});
    auto* p4 = p.addVertex({1, 1, 0});
    auto* p5 = p.addVertex({1, -1, 0});
    face(p, {p0, p2, p1, p3, p5, p4});
    r = ModelingOps::mergeByDistance(p, allVerts(p), options);
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(p.faces().size(), 2u);
    for (BMFace* f : p.faces()) EXPECT_EQ(f->degree, 3u);
    EXPECT_TRUE(cleanTopology(p));

    // A loose wire is rewired to the merged vertex, not dropped.
    BMesh w;
    auto w0 = w.createVertex({0, 0, 0});
    auto w1 = w.createVertex({0.001, 0, 0});
    auto w2 = w.createVertex({1, 0, 0});
    auto wire = w.createEdge(w1, w2);
    w.resolve(wire)->crease = 0.5f;
    r = ModelingOps::mergeByDistance(w, {w0, w1}, options);
    EXPECT_TRUE(r.ok);
    EXPECT_EQ(w.edges().size(), 1u);
    const EdgeHandle moved = w.findEdge(w0, w2);
    REQUIRE(w.isAlive(moved));
    EXPECT_NEAR(w.resolve(moved)->crease, 0.5f, 1e-6f);
}
