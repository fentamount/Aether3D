#include "aether/geometry/BMesh.hpp"
#include "aether/geometry/InsetExtrudeOps.hpp"
#include "aether/geometry/Triangulation.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <vector>

using namespace aether::geometry;

// The bundled gtest shim does not abort on ASSERT_*, so guard explicitly.
#define REQUIRE(x)                              \
    do {                                        \
        const bool ok_ = static_cast<bool>(x); \
        EXPECT_TRUE(ok_);                       \
        if (!ok_) return;                       \
    } while (false)

namespace {

std::vector<BMLoop*> loopsOf(const BMFace* f) {
    std::vector<BMLoop*> out;
    BMLoop* l = f->loop;
    for (uint32_t i = 0; i < f->degree; ++i, l = l->next) out.push_back(l);
    return out;
}

FaceHandle add(BMesh& m, const std::vector<BMVert*>& v) { return m.handle(m.addFace(v)); }

// Unit cube; faces: 0 bottom, 1 top, 2 front (y=0), 3 right, 4 back, 5 left.
std::vector<FaceHandle> cube(BMesh& m) {
    std::vector<BMVert*> v;
    for (int z = 0; z < 2; ++z) {
        v.push_back(m.addVertex({0, 0, double(z)}));
        v.push_back(m.addVertex({1, 0, double(z)}));
        v.push_back(m.addVertex({1, 1, double(z)}));
        v.push_back(m.addVertex({0, 1, double(z)}));
    }
    return {add(m, {v[0], v[3], v[2], v[1]}), add(m, {v[4], v[5], v[6], v[7]}),
            add(m, {v[0], v[1], v[5], v[4]}), add(m, {v[1], v[2], v[6], v[5]}),
            add(m, {v[2], v[3], v[7], v[6]}), add(m, {v[3], v[0], v[4], v[7]})};
}

// n x n unit quads in z = 0 facing +Z; face (x, y) is at index y * n + x.
std::vector<FaceHandle> grid(BMesh& m, int n) {
    std::vector<BMVert*> v;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x) v.push_back(m.addVertex({double(x), double(y), 0}));
    std::vector<FaceHandle> out;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const std::size_t a = static_cast<std::size_t>(y * (n + 1) + x);
            const std::size_t up = static_cast<std::size_t>(n + 1);
            out.push_back(add(m, {v[a], v[a + 1], v[a + up + 1], v[a + up]}));
        }
    return out;
}

// Two layers that are affine in position.
void planarUv(BMesh& m) {
    for (BMFace* f : m.faces())
        for (BMLoop* l : loopsOf(f)) {
            const glm::dvec3 p = l->vert->co;
            l->uv = {glm::dvec2(p.x + p.z, p.y + p.z), glm::dvec2(2.0 * p.x, 2.0 * p.y)};
        }
}

bool uvFinite(const BMesh& m, std::size_t layers) {
    for (BMFace* f : m.faces())
        for (BMLoop* l : loopsOf(f)) {
            if (l->uv.size() != layers) return false;
            for (const auto& uv : l->uv)
                if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
        }
    return true;
}

bool clean(const BMesh& m) {
    const TopologyReport r = m.validateTopology();
    return r.is_valid && !r.broken_radial_cycles && !r.broken_disk_cycles && !r.degenerate_edges &&
           !r.degenerate_faces && !r.winding_conflicts && !r.non_manifold_edges && !r.wire_edges;
}
bool closedManifold(const BMesh& m) { return clean(m) && m.validateTopology().boundary_edges == 0; }

bool counts(const BMesh& m, std::size_t v, std::size_t e, std::size_t f) {
    return m.vertices().size() == v && m.edges().size() == e && m.faces().size() == f;
}

double signedVolume(const BMesh& m) {
    double sum = 0.0;
    for (BMFace* f : m.faces()) {
        const auto ls = loopsOf(f);
        for (std::size_t i = 1; i + 1 < ls.size(); ++i)
            sum += glm::dot(ls[0]->vert->co, glm::cross(ls[i]->vert->co, ls[i + 1]->vert->co));
    }
    return sum / 6.0;
}

bool gpuComplete(const BMesh& m) {
    DirtyMeshCache cache;
    std::size_t expected = 0;
    for (BMFace* f : m.faces()) expected += 3 * (f->degree - 2);
    return cache.update(m).indices.size() == expected;
}

bool allNormalsUp(const BMesh& m) {
    for (BMFace* f : m.faces())
        if (!(f->normal.z > 0.999)) return false;
    return true;
}

ExtrudeOptions extrude(ExtrudeMode mode, float distance) {
    ExtrudeOptions o;
    o.mode = mode;
    o.distance = distance;
    return o;
}

InsetOptions inset(float thickness, float depth = 0.0f) {
    InsetOptions o;
    o.thickness = thickness;
    o.depth = depth;
    return o;
}

}  // namespace

TEST(Extrude, RegionSingleFaceOnCube) {
    BMesh m;
    const auto f = cube(m);
    planarUv(m);
    const auto rev = m.revision();
    const auto res = ModelingOps::extrudeFaces(m, {f[1], f[1]}, extrude(ExtrudeMode::Region, 1.0f));
    REQUIRE(res.ok);
    EXPECT_EQ(res.capFaces.size(), 1u);
    EXPECT_EQ(res.sideFaces.size(), 4u);
    EXPECT_EQ(res.createdVertices, 4u);
    EXPECT_TRUE(counts(m, 12, 20, 10));
    EXPECT_TRUE(closedManifold(m));
    EXPECT_NEAR(signedVolume(m), 2.0, 1e-12);
    EXPECT_TRUE(uvFinite(m, 2));
    EXPECT_TRUE(gpuComplete(m));
    EXPECT_NE(m.revision(), rev);
}

TEST(Extrude, RegionMultiFaceAdjacentIsland) {
    for (const ExtrudeMode mode : {ExtrudeMode::Region, ExtrudeMode::AlongNormals}) {
        BMesh m;
        const auto f = cube(m);
        planarUv(m);
        const auto res = ModelingOps::extrudeFaces(m, {f[1], f[2]}, extrude(mode, 0.5f));
        REQUIRE(res.ok);
        EXPECT_EQ(res.sideFaces.size(), 6u);  // no wall on the shared edge
        EXPECT_TRUE(counts(m, 14, 24, 12));
        EXPECT_TRUE(closedManifold(m));
        EXPECT_TRUE(signedVolume(m) > 1.0);
        EXPECT_TRUE(uvFinite(m, 2));
        EXPECT_TRUE(gpuComplete(m));
    }
}

TEST(Extrude, IndividualAdjacentFacesCreatesSplitWalls) {
    BMesh m;
    const auto f = cube(m);
    const BMLoop* l = m.resolve(f[1])->loop;  // edge (4,5) is shared with the front face
    const VertHandle a = m.handle(l->vert), b = m.handle(l->next->vert);
    const auto res =
        ModelingOps::extrudeFaces(m, {f[1], f[2]}, extrude(ExtrudeMode::Individual, 0.5f));
    REQUIRE(res.ok);
    EXPECT_EQ(res.sideFaces.size(), 8u);
    EXPECT_TRUE(counts(m, 16, 28, 14));
    const BMEdge* shared = m.resolve(m.findEdge(a, b));
    REQUIRE(shared);
    EXPECT_EQ(shared->radialCount, 2u);
    EXPECT_TRUE(closedManifold(m));
    EXPECT_NEAR(signedVolume(m), 2.0, 1e-12);
    EXPECT_TRUE(gpuComplete(m));
}

TEST(Extrude, OpenQuadSheetClosesIntoWatertightPrism) {
    for (const float distance : {1.0f, -1.0f}) {
        for (const ExtrudeMode mode : {ExtrudeMode::Region, ExtrudeMode::Individual}) {
            BMesh m;
            const auto f = grid(m, 1);
            const auto res = ModelingOps::extrudeFaces(m, f, extrude(mode, distance));
            REQUIRE(res.ok);
            EXPECT_TRUE(counts(m, 8, 12, 6));
            EXPECT_TRUE(closedManifold(m));
            EXPECT_NEAR(signedVolume(m), 1.0, 1e-12);  // outward for both directions
            EXPECT_TRUE(gpuComplete(m));
        }
    }
}

TEST(Extrude, ClosedShellAndOpenWithoutClosing) {
    BMesh shell;
    const auto f = cube(shell);
    EXPECT_FALSE(ModelingOps::extrudeFaces(shell, f, extrude(ExtrudeMode::Region, 0.5f)).ok);
    EXPECT_TRUE(counts(shell, 8, 12, 6));
    REQUIRE(ModelingOps::extrudeFaces(shell, f, extrude(ExtrudeMode::AlongNormals, 0.5f)).ok);
    EXPECT_TRUE(counts(shell, 16, 24, 12));
    EXPECT_EQ(shell.validateTopology().connected_components, 2u);
    EXPECT_TRUE(closedManifold(shell));

    BMesh sheet;
    const auto g = grid(sheet, 2);
    ExtrudeOptions o = extrude(ExtrudeMode::Region, 1.0f);
    o.closeOpenSheet = false;
    REQUIRE(ModelingOps::extrudeFaces(sheet, g, o).ok);
    EXPECT_TRUE(counts(sheet, 17, 28, 12));  // interior vertex and edges are not left behind
    EXPECT_TRUE(clean(sheet));
    EXPECT_EQ(sheet.validateTopology().boundary_edges, 8u);
}

TEST(Extrude, InvalidInputRollsBack) {
    BMesh m;
    const auto f = cube(m);
    const auto rev = m.revision();
    ExtrudeOptions parallel = extrude(ExtrudeMode::Region, 1.0f);
    parallel.useCustomDirection = true;
    parallel.direction = glm::vec3(1.0f, 0.0f, 0.0f);  // flat side walls
    EXPECT_FALSE(ModelingOps::extrudeFaces(m, {f[1]}, parallel).ok);
    EXPECT_FALSE(ModelingOps::extrudeFaces(m, {f[1]}, extrude(ExtrudeMode::Region, 0.0f)).ok);
    EXPECT_FALSE(ModelingOps::extrudeFaces(m, {}, extrude(ExtrudeMode::Region, 1.0f)).ok);
    EXPECT_FALSE(
        ModelingOps::extrudeFaces(m, {f[1], FaceHandle::invalid()}, extrude(ExtrudeMode::Region, 1.0f))
            .ok);
    EXPECT_EQ(m.revision(), rev);
    EXPECT_TRUE(counts(m, 8, 12, 6));
    for (const FaceHandle h : f) EXPECT_TRUE(m.isAlive(h));
}

TEST(Inset, IndividualCubeAllFacesWithDepth) {
    BMesh m;
    const auto f = cube(m);
    planarUv(m);
    for (BMVert* v : m.vertices()) v->weights = {static_cast<float>(v->co.x)};
    InsetOptions o = inset(0.2f, 0.1f);
    o.individual = true;
    const auto res = ModelingOps::insetFaces(m, f, o);
    REQUIRE(res.ok);
    EXPECT_EQ(res.insetFaces.size(), 6u);
    EXPECT_EQ(res.rimFaces.size(), 24u);
    EXPECT_NEAR(res.effectiveClampScale, 1.0f, 1e-6f);
    EXPECT_TRUE(counts(m, 32, 60, 30));
    EXPECT_TRUE(closedManifold(m));
    EXPECT_TRUE(uvFinite(m, 2));
    for (BMFace* face : m.faces())
        for (BMLoop* l : loopsOf(face)) {
            EXPECT_TRUE(l->uv[0].x >= -1e-12 && l->uv[0].x <= 2.0 + 1e-12);
            EXPECT_TRUE(l->uv[1].y >= -1e-12 && l->uv[1].y <= 2.0 + 1e-12);
        }
    for (BMVert* v : m.vertices())
        EXPECT_TRUE(v->weights.size() == 1 && v->weights[0] >= 0.0f && v->weights[0] <= 1.0f);
    EXPECT_TRUE(gpuComplete(m));
}

TEST(Inset, RegionAdjacentFacesSharesInteriorEdge) {
    BMesh m;
    const auto f = grid(m, 3);
    planarUv(m);
    const auto res = ModelingOps::insetFaces(m, {f[3], f[4]}, inset(0.15f, 0.05f));
    REQUIRE(res.ok);
    EXPECT_EQ(res.insetFaces.size(), 2u);
    EXPECT_EQ(res.rimFaces.size(), 6u);
    EXPECT_TRUE(counts(m, 22, 36, 15));
    std::size_t shared = 0;
    for (BMLoop* l : loopsOf(m.resolve(res.insetFaces[0]))) {
        BMLoop* r = l->edge->radial;
        for (uint32_t i = 0; i < l->edge->radialCount; ++i, r = r->radialNext)
            if (r->face == m.resolve(res.insetFaces[1])) ++shared;
    }
    EXPECT_EQ(shared, 1u);
    EXPECT_TRUE(clean(m));
    EXPECT_EQ(m.validateTopology().boundary_edges, 12u);
    EXPECT_TRUE(uvFinite(m, 2));
    // Extrapolated planar UVs stay exactly planar in the second layer.
    for (BMFace* face : m.faces())
        for (BMLoop* l : loopsOf(face)) {
            EXPECT_NEAR(l->uv[1].x, 2.0 * l->vert->co.x, 1e-9);
            EXPECT_NEAR(l->uv[1].y, 2.0 * l->vert->co.y, 1e-9);
        }
    EXPECT_TRUE(gpuComplete(m));
}

TEST(Inset, OpenMeshUseBoundaryTrueVsFalse) {
    for (const bool useBoundary : {true, false}) {
        BMesh m;
        const auto f = grid(m, 2);
        InsetOptions o = inset(0.2f);
        o.useBoundary = useBoundary;
        const auto res = ModelingOps::insetFaces(m, {f[0]}, o);
        REQUIRE(res.ok);
        EXPECT_EQ(res.rimFaces.size(), useBoundary ? 4u : 2u);
        EXPECT_EQ(m.vertices().size(), useBoundary ? 13u : 12u);
        EXPECT_EQ(m.faces().size(), useBoundary ? 8u : 6u);
        EXPECT_TRUE(clean(m));
        EXPECT_EQ(m.validateTopology().boundary_edges, useBoundary ? 8u : 10u);
        EXPECT_TRUE(allNormalsUp(m));
        if (!useBoundary) {  // new vertices on the outline stay on it
            std::size_t slid = 0;
            for (BMVert* v : m.vertices())
                if ((std::abs(v->co.x - 0.8) < 1e-6 && std::abs(v->co.y) < 1e-12) ||
                    (std::abs(v->co.y - 0.8) < 1e-6 && std::abs(v->co.x) < 1e-12))
                    ++slid;
            EXPECT_EQ(slid, 2u);
        }
        EXPECT_TRUE(gpuComplete(m));
    }
}

TEST(Inset, ClampPreventsInversionOnExtremeThickness) {
    for (const bool individual : {true, false}) {
        BMesh m;
        const auto f = cube(m);
        InsetOptions o = inset(10.0f);
        o.individual = individual;
        const auto res = ModelingOps::insetFaces(m, {f[1]}, o);
        REQUIRE(res.ok);
        EXPECT_TRUE(res.effectiveClampScale < 0.5f);
        EXPECT_TRUE(counts(m, 12, 20, 10));
        EXPECT_TRUE(closedManifold(m));
        for (BMFace* face : m.faces()) {  // every normal still points away from the center
            const glm::dvec3 p = face->loop->vert->co;
            EXPECT_TRUE(glm::dot(face->normal, p - glm::dvec3(0.5, 0.5, 0.5)) > 0.0);
        }
        EXPECT_NEAR(signedVolume(m), 1.0, 1e-9);
        EXPECT_TRUE(gpuComplete(m));
    }
    for (const bool individual : {true, false}) {  // without clamp the same request is refused
        BMesh m;
        const auto f = cube(m);
        const auto rev = m.revision();
        InsetOptions o = inset(10.0f);
        o.individual = individual;
        o.clamp = false;
        EXPECT_FALSE(ModelingOps::insetFaces(m, {f[1]}, o).ok);
        EXPECT_EQ(m.revision(), rev);
        EXPECT_TRUE(counts(m, 8, 12, 6));
    }
}

TEST(Inset, OutsetCenterFaceOnGridAndCubeFace) {
    {
        BMesh m;
        const auto f = grid(m, 3);
        planarUv(m);
        const auto boundary = m.validateTopology().boundary_edges;
        InsetOptions o = inset(0.15f);
        o.outset = true;
        const auto res = ModelingOps::insetFaces(m, {f[4]}, o);
        REQUIRE(res.ok);
        EXPECT_EQ(res.rimFaces.size(), 4u);
        EXPECT_TRUE(m.isAlive(f[4]));
        EXPECT_TRUE(counts(m, 20, 32, 13));
        EXPECT_TRUE(clean(m));
        EXPECT_EQ(m.validateTopology().boundary_edges, boundary);
        EXPECT_TRUE(allNormalsUp(m));
        for (BMFace* face : m.faces())
            for (BMLoop* l : loopsOf(face)) {
                EXPECT_NEAR(l->uv[1].x, 2.0 * l->vert->co.x, 1e-9);
                EXPECT_NEAR(l->uv[1].y, 2.0 * l->vert->co.y, 1e-9);
            }
        EXPECT_TRUE(gpuComplete(m));
    }
    {
        BMesh m;
        const auto f = cube(m);
        InsetOptions o = inset(0.2f);
        o.outset = true;
        const auto res = ModelingOps::insetFaces(m, {f[1]}, o);
        REQUIRE(res.ok);
        EXPECT_TRUE(counts(m, 12, 20, 10));
        EXPECT_TRUE(closedManifold(m));
        EXPECT_NEAR(signedVolume(m), 1.0, 1e-9);
        EXPECT_TRUE(gpuComplete(m));
    }
}

TEST(Inset, OutsetOnOpenBoundaryRejectsAndRollsBackCleanly) {
    BMesh m;
    const auto f = grid(m, 2);
    const auto rev = m.revision();
    std::vector<glm::dvec3> positions;
    for (BMVert* v : m.vertices()) positions.push_back(v->co);
    InsetOptions o = inset(0.15f);
    o.outset = true;
    const auto res = ModelingOps::insetFaces(m, {f[0]}, o);
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.message.empty());
    o.individual = true;
    EXPECT_FALSE(ModelingOps::insetFaces(m, {f[0]}, o).ok);
    EXPECT_EQ(m.revision(), rev);
    REQUIRE(counts(m, 9, 12, 4));
    for (const FaceHandle h : f) EXPECT_TRUE(m.isAlive(h));
    const auto verts = m.vertices();
    for (std::size_t i = 0; i < verts.size(); ++i)
        EXPECT_NEAR(glm::length(verts[i]->co - positions[i]), 0.0, 0.0);
}

TEST(Inset, ZeroNoopDepthOnlyAndSeamCarried) {
    BMesh m;
    const auto f = cube(m);
    const auto rev = m.revision();
    EXPECT_TRUE(ModelingOps::insetFaces(m, f, inset(0.0f)).ok);
    EXPECT_EQ(m.revision(), rev);
    // A whole closed shell has no boundary: only depth applies, normals refreshed.
    REQUIRE(ModelingOps::insetFaces(m, f, inset(0.1f, 0.1f)).ok);
    EXPECT_TRUE(counts(m, 8, 12, 6));
    EXPECT_TRUE(signedVolume(m) > 1.0);
    EXPECT_NE(m.revision(), rev);

    BMesh g;
    const auto q = grid(g, 3);
    const auto vs = g.vertices();  // (2,1)-(2,2) is shared by faces 4 and 5
    BMEdge* e = g.resolve(g.findEdge(g.handle(vs[6]), g.handle(vs[10])));
    REQUIRE(e);
    e->seam = true;
    REQUIRE(ModelingOps::insetFaces(g, {q[4], q[5]}, inset(0.1f)).ok);
    std::size_t seams = 0;
    for (BMEdge* edge : g.edges()) seams += edge->seam ? 1u : 0u;
    EXPECT_EQ(seams, 1u);
}

TEST(Inset, OutsetAcrossCubeEdgeStaysOnNeighbourFaces) {
    BMesh m;
    const auto f = cube(m);
    InsetOptions o = inset(0.2f);
    o.outset = true;
    REQUIRE(ModelingOps::insetFaces(m, {f[1], f[2]}, o).ok);
    EXPECT_TRUE(closedManifold(m));
    EXPECT_NEAR(signedVolume(m), 1.0, 1e-9);  // every new vertex lies on the cube surface
    EXPECT_TRUE(gpuComplete(m));
}

TEST(Inset, ConcaveFaceClampStaysSimple) {
    for (const bool individual : {true, false}) {
        BMesh m;
        std::vector<BMVert*> v;
        const double p[6][2] = {{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 3}, {0, 3}};
        for (const auto& c : p) v.push_back(m.addVertex({c[0], c[1], 0}));
        const FaceHandle l = add(m, v);
        InsetOptions o = inset(5.0f);
        o.individual = individual;
        const auto res = ModelingOps::insetFaces(m, {l}, o);
        REQUIRE(res.ok);
        EXPECT_TRUE(res.effectiveClampScale < 0.5f);
        EXPECT_TRUE(clean(m));
        EXPECT_TRUE(allNormalsUp(m));
        double area = 0.0;  // caps and rims tile the original L exactly
        for (BMFace* face : m.faces())
            for (BMLoop* loop : loopsOf(face))
                area += 0.5 * (loop->vert->co.x * loop->next->vert->co.y -
                               loop->next->vert->co.x * loop->vert->co.y);
        EXPECT_NEAR(area, 5.0, 1e-9);
        EXPECT_TRUE(gpuComplete(m));
    }
}
