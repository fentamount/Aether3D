#include "aether/geometry/KnifeOps.hpp"
#include "aether/geometry/LoopCutBridgeSpinOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

using namespace aether::geometry;
using namespace aether::geometry::ModelingOps;

#define REQUIRE(x) do { const bool ok_ = static_cast<bool>(x); EXPECT_TRUE(ok_); if (!ok_) return; } while (false)

namespace {

constexpr double kPi = 3.14159265358979323846;

FaceHandle add(BMesh& mesh, const std::vector<BMVert*>& vertices) {
    return mesh.handle(mesh.addFace(vertices));
}

struct CubeData {
    std::array<BMVert*, 8> vertices{};
    std::vector<FaceHandle> faces;
};

CubeData cube(BMesh& mesh) {
    CubeData data;
    for (int z = 0; z < 2; ++z) {
        data.vertices[static_cast<std::size_t>(z * 4)] = mesh.addVertex({0.0, 0.0, static_cast<double>(z)});
        data.vertices[static_cast<std::size_t>(z * 4 + 1)] = mesh.addVertex({1.0, 0.0, static_cast<double>(z)});
        data.vertices[static_cast<std::size_t>(z * 4 + 2)] = mesh.addVertex({1.0, 1.0, static_cast<double>(z)});
        data.vertices[static_cast<std::size_t>(z * 4 + 3)] = mesh.addVertex({0.0, 1.0, static_cast<double>(z)});
    }
    auto& v = data.vertices;
    data.faces = {add(mesh, {v[0], v[3], v[2], v[1]}), add(mesh, {v[4], v[5], v[6], v[7]}),
                  add(mesh, {v[0], v[1], v[5], v[4]}), add(mesh, {v[1], v[2], v[6], v[5]}),
                  add(mesh, {v[2], v[3], v[7], v[6]}), add(mesh, {v[3], v[0], v[4], v[7]})};
    return data;
}

std::vector<FaceHandle> grid(BMesh& mesh, int n) {
    std::vector<BMVert*> vertices;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x)
            vertices.push_back(mesh.addVertex({static_cast<double>(x), static_cast<double>(y), 0.0}));
    std::vector<FaceHandle> faces;
    const std::size_t row = static_cast<std::size_t>(n + 1);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const std::size_t a = static_cast<std::size_t>(y) * row + static_cast<std::size_t>(x);
            faces.push_back(add(mesh, {vertices[a], vertices[a + 1U], vertices[a + row + 1U], vertices[a + row]}));
        }
    return faces;
}

std::vector<BMLoop*> loopsOf(BMFace* face) {
    std::vector<BMLoop*> loops;
    if (!face || !face->loop) return loops;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) loops.push_back(loop);
    return loops;
}

BMEdge* edgeBetween(BMesh& mesh, BMVert* a, BMVert* b) {
    return mesh.resolve(mesh.findEdge(mesh.handle(a), mesh.handle(b)));
}

KnifeHit vertexHit(BMesh& mesh, BMVert* vertex) {
    KnifeHit hit;
    hit.kind = KnifeHitKind::Vertex;
    hit.vert = mesh.handle(vertex);
    hit.position = glm::vec3(vertex->co);
    return hit;
}

KnifeHit edgeHit(BMesh& mesh, BMEdge* edge, double t) {
    KnifeHit hit;
    hit.kind = KnifeHitKind::Edge;
    hit.edge = mesh.handle(edge);
    hit.edgeParam = static_cast<float>(t);
    hit.position = glm::vec3(edge->v0->co * (1.0 - t) + edge->v1->co * t);
    return hit;
}

KnifeHit faceHit(BMesh& mesh, FaceHandle face, const glm::vec3& position) {
    KnifeHit hit;
    hit.kind = KnifeHitKind::Face;
    hit.face = face;
    hit.position = position;
    (void)mesh;
    return hit;
}

void setPlanarUv(BMesh& mesh) {
    for (BMFace* face : mesh.faces()) {
        for (BMLoop* loop : loopsOf(face)) {
            const glm::dvec3 p = loop->vert->co;
            loop->uv = {glm::dvec2(p.x, p.y), glm::dvec2(p.x + p.z, p.y + p.z)};
        }
    }
}

bool finiteUvs(const BMesh& mesh) {
    for (BMFace* face : mesh.faces())
        for (BMLoop* loop : loopsOf(face))
            for (const glm::dvec2& uv : loop->uv)
                if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
    return true;
}

bool clean(const BMesh& mesh) {
    const TopologyReport report = mesh.validateTopology();
    return report.is_valid && report.broken_radial_cycles == 0 && report.broken_disk_cycles == 0 &&
           report.degenerate_edges == 0 && report.degenerate_faces == 0 &&
           report.winding_conflicts == 0 && report.non_manifold_edges == 0 && report.wire_edges == 0;
}

bool closedManifold(const BMesh& mesh) {
    return clean(mesh) && mesh.validateTopology().boundary_edges == 0;
}

std::size_t euler(const BMesh& mesh) {
    return mesh.vertices().size() - mesh.edges().size() + mesh.faces().size();
}

double signedVolume(const BMesh& mesh) {
    double volume = 0.0;
    for (BMFace* face : mesh.faces()) {
        const auto loops = loopsOf(face);
        for (std::size_t i = 1; i + 1U < loops.size(); ++i)
            volume += glm::dot(loops[0]->vert->co,
                               glm::cross(loops[i]->vert->co, loops[i + 1U]->vert->co)) / 6.0;
    }
    return volume;
}

bool gpuComplete(const BMesh& mesh) {
    DirtyMeshCache cache;
    std::size_t expected = 0;
    for (BMFace* face : mesh.faces()) expected += 3U * static_cast<std::size_t>(face->degree - 2U);
    return cache.update(mesh).indices.size() == expected;
}

std::vector<FaceHandle> makeTorus(BMesh& mesh) {
    const double majorRadius = 2.0;
    const double minorRadius = 0.5;
    BMVert* a = mesh.addVertex({majorRadius - minorRadius, 0.0, -minorRadius});
    BMVert* b = mesh.addVertex({majorRadius + minorRadius, 0.0, -minorRadius});
    BMVert* c = mesh.addVertex({majorRadius + minorRadius, 0.0, minorRadius});
    BMVert* d = mesh.addVertex({majorRadius - minorRadius, 0.0, minorRadius});
    FaceHandle profile = add(mesh, {a, b, c, d});
    SpinSelection selection;
    selection.faces = {profile};
    SpinOptions options;
    options.steps = 16;
    options.angleRadians = static_cast<float>(2.0 * kPi);
    const SpinResult spun = spinGeometry(mesh, selection, options);
    if (!spun.ok) return {};
    std::vector<FaceHandle> handles;
    for (BMFace* face : mesh.faces()) handles.push_back(mesh.handle(face));
    return handles;
}

}  // namespace

TEST(Knife, SplitSingleQuadVertToVertDiagonal) {
    BMesh mesh;
    BMVert* v0 = mesh.addVertex({0, 0, 0});
    BMVert* v1 = mesh.addVertex({1, 0, 0});
    BMVert* v2 = mesh.addVertex({1, 1, 0});
    BMVert* v3 = mesh.addVertex({0, 1, 0});
    const FaceHandle face = add(mesh, {v0, v1, v2, v3});
    setPlanarUv(mesh);
    const KnifeResult result = knifeCutPath(mesh, {vertexHit(mesh, v0), vertexHit(mesh, v2)});
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(mesh.faces().size(), 2U);
    EXPECT_EQ(mesh.validateTopology().boundary_edges, 4U);
    EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
    EXPECT_TRUE(clean(mesh));
    EXPECT_TRUE(finiteUvs(mesh));
    EXPECT_EQ(result.cutEdges.size(), 1U);
    EXPECT_TRUE(mesh.isAlive(result.cutEdges.front()));
    EXPECT_TRUE(mesh.isAlive(face) == false);
}

TEST(Knife, SplitSingleQuadEdgeToEdgeWithInteriorBend) {
    BMesh mesh;
    BMVert* v0 = mesh.addVertex({0, 0, 0});
    BMVert* v1 = mesh.addVertex({1, 0, 0});
    BMVert* v2 = mesh.addVertex({1, 1, 0});
    BMVert* v3 = mesh.addVertex({0, 1, 0});
    (void)add(mesh, {v0, v1, v2, v3});
    for (BMVert* vertex : {v0, v1, v2, v3}) vertex->weights = {1.0f, 0.25f};
    setPlanarUv(mesh);
    BMEdge* bottom = edgeBetween(mesh, v0, v1);
    BMEdge* top = edgeBetween(mesh, v2, v3);
    REQUIRE(bottom && top);
    bottom->seam = true;
    bottom->crease = 0.75f;
    bottom->bevelWeight = 0.35f;
    top->crease = 0.25f;
    const KnifeResult result = knifeCutPath(mesh, {
        edgeHit(mesh, bottom, 0.5), faceHit(mesh, mesh.handle(mesh.faces().front()), {0.5f, 0.5f, 0.0f}),
        edgeHit(mesh, top, 0.5)});
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(mesh.faces().size(), 2U);
    EXPECT_EQ(mesh.faces()[0]->degree, 5U);
    EXPECT_EQ(mesh.faces()[1]->degree, 5U);
    EXPECT_TRUE(clean(mesh));
    EXPECT_TRUE(finiteUvs(mesh));
    EXPECT_EQ(result.splitEdges, 2U);
    EXPECT_EQ(result.cutEdges.size(), 2U);
    for (EdgeHandle handle : result.cutEdges) EXPECT_TRUE(mesh.isAlive(handle));
    BMVert* bottomCut = nullptr;
    BMVert* topCut = nullptr;
    for (VertHandle handle : result.cutVertices) {
        BMVert* vertex = mesh.resolve(handle);
        if (!vertex) continue;
        if (std::abs(vertex->co.y) < 1e-8) bottomCut = vertex;
        if (std::abs(vertex->co.y - 1.0) < 1e-8) topCut = vertex;
    }
    REQUIRE(bottomCut && topCut);
    for (BMEdge* edge : {edgeBetween(mesh, v0, bottomCut), edgeBetween(mesh, v1, bottomCut)}) {
        REQUIRE(edge);
        EXPECT_TRUE(edge->seam);
        EXPECT_NEAR(edge->crease, 0.75f, 1e-6f);
        EXPECT_NEAR(edge->bevelWeight, 0.35f, 1e-6f);
    }
    for (BMEdge* edge : {edgeBetween(mesh, v2, topCut), edgeBetween(mesh, v3, topCut)}) {
        REQUIRE(edge);
        EXPECT_NEAR(edge->crease, 0.25f, 1e-6f);
    }
    bool foundInteriorWeight = false;
    for (BMVert* vertex : mesh.vertices())
        if (std::abs(vertex->co.x - 0.5) < 1e-8 && std::abs(vertex->co.y - 0.5) < 1e-8)
            foundInteriorWeight = vertex->weights.size() == 2U && std::isfinite(vertex->weights[0]);
    EXPECT_TRUE(foundInteriorWeight);
}

TEST(Knife, MultiFaceCutAcrossCubeFacesNoTJunction) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    setPlanarUv(mesh);
    BMVert* v0 = data.vertices[0];
    BMVert* v2 = data.vertices[2];
    BMVert* v4 = data.vertices[4];
    BMVert* v5 = data.vertices[5];
    BMVert* v6 = data.vertices[6];
    BMVert* v7 = data.vertices[7];
    BMEdge* edgeFrontLeft = edgeBetween(mesh, v0, v4);
    BMEdge* edgeFrontTop = edgeBetween(mesh, v4, v5);
    BMEdge* edgeTopBack = edgeBetween(mesh, v6, v7);
    BMEdge* edgeBackRight = edgeBetween(mesh, v2, v6);
    REQUIRE(edgeFrontLeft && edgeFrontTop && edgeTopBack && edgeBackRight);
    const double volumeBefore = signedVolume(mesh);
    const KnifeResult result = knifeCutPath(mesh, {edgeHit(mesh, edgeFrontLeft, 0.5),
        edgeHit(mesh, edgeFrontTop, 0.5), edgeHit(mesh, edgeTopBack, 0.5),
        edgeHit(mesh, edgeBackRight, 0.5)});
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_NEAR(signedVolume(mesh), volumeBefore, 1e-6);
    EXPECT_TRUE(gpuComplete(mesh));
}

TEST(Knife, ClosedPolylineAcrossCubeMiddleRing) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    setPlanarUv(mesh);
    const auto& v = data.vertices;
    KnifePathOptions options;
    options.closedPath = true;
    const KnifeResult result = knifeCutPath(mesh, {
        edgeHit(mesh, edgeBetween(mesh, v[0], v[4]), 0.5),
        edgeHit(mesh, edgeBetween(mesh, v[1], v[5]), 0.5),
        edgeHit(mesh, edgeBetween(mesh, v[2], v[6]), 0.5),
        edgeHit(mesh, edgeBetween(mesh, v[3], v[7]), 0.5)}, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(mesh.vertices().size(), 12U);
    EXPECT_EQ(mesh.edges().size(), 20U);
    EXPECT_EQ(mesh.faces().size(), 10U);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_TRUE(finiteUvs(mesh));
}

TEST(Knife, SnapsNearVertexAndEdgeWithoutSlivers) {
    BMesh mesh;
    BMVert* a = mesh.addVertex({0, 0, 0});
    BMVert* b = mesh.addVertex({1, 0, 0});
    BMVert* c = mesh.addVertex({1, 1, 0});
    BMVert* d = mesh.addVertex({0, 1, 0});
    (void)add(mesh, {a, b, c, d});
    BMEdge* opposite = edgeBetween(mesh, c, d);
    REQUIRE(opposite);
    KnifeHit nearA = edgeHit(mesh, edgeBetween(mesh, a, b), 0.00001);
    KnifePathOptions options;
    options.snapEpsilon = 1e-3f;
    const KnifeResult result = knifeCutPath(mesh, {nearA, edgeHit(mesh, opposite, 0.5)}, options);
    EXPECT_TRUE(result.ok) << result.message;
    const TopologyReport report = mesh.validateTopology();
    EXPECT_EQ(report.degenerate_edges, 0U);
    EXPECT_EQ(report.degenerate_faces, 0U);
    EXPECT_TRUE(clean(mesh));
}

TEST(Knife, PartialSelectionSplicesUncutNeighborNoTJunction) {
    BMesh mesh;
    const std::vector<FaceHandle> faces = grid(mesh, 2);
    BMFace* first = mesh.resolve(faces[0]);
    REQUIRE(first);
    BMVert* a = nullptr;
    BMVert* b = nullptr;
    BMVert* c = nullptr;
    BMVert* d = nullptr;
    BMLoop* loop = first->loop;
    for (int i = 0; i < 4; ++i, loop = loop->next) {
        if (loop->vert->co.x == 0.0 && loop->vert->co.y == 0.0) a = loop->vert;
        if (loop->vert->co.x == 1.0 && loop->vert->co.y == 0.0) b = loop->vert;
        if (loop->vert->co.x == 1.0 && loop->vert->co.y == 1.0) c = loop->vert;
        if (loop->vert->co.x == 0.0 && loop->vert->co.y == 1.0) d = loop->vert;
    }
    REQUIRE(a && b && c && d);
    (void)d;
    const KnifeResult result = knifeCutPath(mesh, {
        edgeHit(mesh, edgeBetween(mesh, a, b), 0.5),
        edgeHit(mesh, edgeBetween(mesh, b, c), 0.5)});
    EXPECT_TRUE(result.ok) << result.message;
    BMFace* neighbor = nullptr;
    for (BMFace* face : mesh.faces()) {
        bool hasRightBottom = false;
        bool hasRightTop = false;
        for (BMLoop* corner : loopsOf(face)) {
            hasRightBottom = hasRightBottom || (std::abs(corner->vert->co.x - 1.0) < 1e-8 &&
                                                std::abs(corner->vert->co.y - 0.5) < 1e-8);
            hasRightTop = hasRightTop || (std::abs(corner->vert->co.x - 2.0) < 1e-8);
        }
        if (hasRightBottom && hasRightTop) neighbor = face;
    }
    REQUIRE(neighbor);
    EXPECT_EQ(neighbor->degree, 5U);
    EXPECT_TRUE(clean(mesh));
}

TEST(Bisect, CubeMidplaneKeepBoth) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    setPlanarUv(mesh);
    BisectOptions options;
    options.planeOrigin = {0.0f, 0.0f, 0.5f};
    options.planeNormal = {0.0f, 0.0f, 1.0f};
    const double volumeBefore = signedVolume(mesh);
    const BisectResult result = bisectFaces(mesh, data.faces, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(mesh.vertices().size(), 12U);
    EXPECT_EQ(mesh.edges().size(), 20U);
    EXPECT_EQ(mesh.faces().size(), 10U);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_NEAR(signedVolume(mesh), volumeBefore, 1e-6);
}

TEST(Bisect, CubeDiagonalThroughExistingVertices) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    BisectOptions options;
    options.planeOrigin = {0.0f, 0.0f, 0.0f};
    options.planeNormal = glm::normalize(glm::vec3(1.0f, -1.0f, 0.0f));
    const double volumeBefore = signedVolume(mesh);
    const BisectResult result = bisectFaces(mesh, data.faces, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_NEAR(signedVolume(mesh), volumeBefore, 1e-6);
    EXPECT_EQ(mesh.validateTopology().degenerate_edges, 0U);
}

TEST(Bisect, CubeClearOuterWithFillCutProducesHalfCube) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    setPlanarUv(mesh);
    BisectOptions options;
    options.planeOrigin = {0.0f, 0.0f, 0.5f};
    options.planeNormal = {0.0f, 0.0f, 1.0f};
    options.clearOuter = true;
    options.fillCut = true;
    const BisectResult result = bisectFaces(mesh, data.faces, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(result.capFacesCreated, 1U);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_NEAR(signedVolume(mesh), 0.5, 1e-6);
    BMFace* cap = mesh.resolve(result.capFaces.front());
    REQUIRE(cap);
    EXPECT_TRUE(cap->normal.z > 0.99);
    EXPECT_TRUE(gpuComplete(mesh));
}

TEST(Bisect, ConcaveUShapeFaceSplitsAcrossBothLegs) {
    BMesh mesh;
    std::vector<BMVert*> uShape{
        mesh.addVertex({0, 0, 0}), mesh.addVertex({3, 0, 0}),
        mesh.addVertex({3, 3, 0}), mesh.addVertex({2, 3, 0}),
        mesh.addVertex({2, 1, 0}), mesh.addVertex({1, 1, 0}),
        mesh.addVertex({1, 3, 0}), mesh.addVertex({0, 3, 0})};
    const FaceHandle face = add(mesh, uShape);
    BisectOptions options;
    options.planeOrigin = {0.0f, 2.0f, 0.0f};
    options.planeNormal = {0.0f, 1.0f, 0.0f};
    const BisectResult result = bisectFaces(mesh, {face}, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(mesh.faces().size(), 3U);
    EXPECT_TRUE(clean(mesh));
    EXPECT_TRUE(gpuComplete(mesh));
}

TEST(Bisect, TorusTwoDisjointCapLoopsWithFillCut) {
    BMesh mesh;
    const std::vector<FaceHandle> torusFaces = makeTorus(mesh);
    REQUIRE(!torusFaces.empty());
    ASSERT_TRUE(closedManifold(mesh));
    BisectOptions options;
    options.planeOrigin = {0.0f, 0.0f, 0.0f};
    options.planeNormal = {1.0f, 0.0f, 0.0f};
    options.clearOuter = true;
    options.fillCut = true;
    const BisectResult result = bisectFaces(mesh, torusFaces, options);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(result.capFacesCreated, 2U);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 2U);
    EXPECT_TRUE(signedVolume(mesh) > 0.0);
}

TEST(Knife, RejectsInvalidInputsAndRollsBackCleanly) {
    BMesh mesh;
    const CubeData data = cube(mesh);
    const auto counts = [&mesh]() {
        return std::array<std::size_t, 3>{mesh.vertices().size(), mesh.edges().size(), mesh.faces().size()};
    };
    const auto baseline = counts();
    const std::uint64_t revision = mesh.revision();
    KnifeResult tooShort = knifeCutPath(mesh, {vertexHit(mesh, data.vertices[0])});
    EXPECT_FALSE(tooShort.ok);
    EXPECT_EQ(counts(), baseline);
    EXPECT_EQ(mesh.revision(), revision);

    KnifeHit stale;
    stale.kind = KnifeHitKind::Vertex;
    stale.vert = VertHandle{999999U, 123U};
    KnifeResult staleResult = knifeCutPath(mesh, {stale, vertexHit(mesh, data.vertices[1])});
    EXPECT_FALSE(staleResult.ok);
    EXPECT_EQ(counts(), baseline);
    EXPECT_EQ(mesh.revision(), revision);

    BMesh disconnected;
    BMVert* a0 = disconnected.addVertex({0, 0, 0});
    BMVert* a1 = disconnected.addVertex({1, 0, 0});
    BMVert* a2 = disconnected.addVertex({1, 1, 0});
    BMVert* a3 = disconnected.addVertex({0, 1, 0});
    BMVert* b0 = disconnected.addVertex({3, 0, 0});
    BMVert* b1 = disconnected.addVertex({4, 0, 0});
    BMVert* b2 = disconnected.addVertex({4, 1, 0});
    BMVert* b3 = disconnected.addVertex({3, 1, 0});
    (void)add(disconnected, {a0, a1, a2, a3});
    (void)add(disconnected, {b0, b1, b2, b3});
    const auto disconnectedCounts = std::array<std::size_t, 3>{disconnected.vertices().size(),
        disconnected.edges().size(), disconnected.faces().size()};
    const std::uint64_t disconnectedRevision = disconnected.revision();
    const KnifeResult disconnectedResult = knifeCutPath(disconnected,
        {vertexHit(disconnected, a0), vertexHit(disconnected, b2)});
    EXPECT_FALSE(disconnectedResult.ok);
    EXPECT_EQ((std::array<std::size_t, 3>{disconnected.vertices().size(), disconnected.edges().size(),
                                         disconnected.faces().size()}), disconnectedCounts);
    EXPECT_EQ(disconnected.revision(), disconnectedRevision);

    BisectOptions invalid;
    invalid.planeNormal = {0.0f, 0.0f, 0.0f};
    EXPECT_FALSE(bisectFaces(mesh, data.faces, invalid).ok);
    invalid.planeNormal = {0.0f, 0.0f, 1.0f};
    invalid.clearInner = true;
    invalid.clearOuter = true;
    EXPECT_FALSE(bisectFaces(mesh, data.faces, invalid).ok);
    invalid.clearInner = false;
    invalid.clearOuter = false;
    invalid.fillCut = true;
    EXPECT_FALSE(bisectFaces(mesh, data.faces, invalid).ok);
    EXPECT_EQ(counts(), baseline);
    EXPECT_EQ(mesh.revision(), revision);
}

TEST(Knife, RandomizedFastInvariantStress) {
    std::mt19937 random(0xA37E3D4U);
    std::uniform_real_distribution<double> parameter(0.2, 0.8);
    for (int iteration = 0; iteration < 24; ++iteration) {
        BMesh mesh;
        BMVert* a = mesh.addVertex({0, 0, 0});
        BMVert* b = mesh.addVertex({1, 0, 0});
        BMVert* c = mesh.addVertex({1, 1, 0});
        BMVert* d = mesh.addVertex({0, 1, 0});
        (void)add(mesh, {a, b, c, d});
        BMEdge* lower = edgeBetween(mesh, a, b);
        BMEdge* upper = edgeBetween(mesh, c, d);
        const double t0 = parameter(random);
        const double t1 = parameter(random);
        const KnifeResult result = knifeCutPath(mesh, {edgeHit(mesh, lower, t0), edgeHit(mesh, upper, t1)});
        EXPECT_TRUE(result.ok) << result.message;
        EXPECT_TRUE(clean(mesh));
    }
}

TEST(Bisect, RandomizedFastInvariantStress) {
    std::mt19937 random(0xB15EC7U);
    std::uniform_real_distribution<float> component(-1.0f, 1.0f);
    for (int iteration = 0; iteration < 12; ++iteration) {
        glm::vec3 axis(component(random), component(random), component(random));
        if (glm::length(axis) < 0.25f) axis.z += 1.0f;
        axis = glm::normalize(axis);
        BMesh mesh;
        const CubeData data = cube(mesh);
        BisectOptions options;
        options.planeOrigin = {0.5f, 0.5f, 0.5f};
        options.planeNormal = axis;
        const BisectResult result = bisectFaces(mesh, data.faces, options);
        EXPECT_TRUE(result.ok) << result.message;
        EXPECT_TRUE(closedManifold(mesh));
        EXPECT_EQ(euler(mesh), 2U);
        EXPECT_NEAR(signedVolume(mesh), 1.0, 1e-5);
    }
}
