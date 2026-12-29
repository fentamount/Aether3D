#include "aether/geometry/LoopCutBridgeSpinOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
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

std::vector<FaceHandle> cube(BMesh& mesh, double zOffset = 0.0) {
    std::vector<BMVert*> v;
    for (int z = 0; z < 2; ++z) {
        const double zz = zOffset + static_cast<double>(z);
        v.push_back(mesh.addVertex({0.0, 0.0, zz}));
        v.push_back(mesh.addVertex({1.0, 0.0, zz}));
        v.push_back(mesh.addVertex({1.0, 1.0, zz}));
        v.push_back(mesh.addVertex({0.0, 1.0, zz}));
    }
    return {add(mesh, {v[0], v[3], v[2], v[1]}), add(mesh, {v[4], v[5], v[6], v[7]}),
            add(mesh, {v[0], v[1], v[5], v[4]}), add(mesh, {v[1], v[2], v[6], v[5]}),
            add(mesh, {v[2], v[3], v[7], v[6]}), add(mesh, {v[3], v[0], v[4], v[7]})};
}

std::vector<FaceHandle> squareGrid(BMesh& mesh, int n) {
    std::vector<BMVert*> vertices;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x)
            vertices.push_back(mesh.addVertex({static_cast<double>(x), static_cast<double>(y), 0.0}));
    std::vector<FaceHandle> faces;
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            const std::size_t a = static_cast<std::size_t>(y * (n + 1) + x);
            const std::size_t row = static_cast<std::size_t>(n + 1);
            faces.push_back(add(mesh, {vertices[a], vertices[a + 1], vertices[a + row + 1], vertices[a + row]}));
        }
    }
    return faces;
}

std::vector<EdgeHandle> faceEdges(BMesh& mesh, FaceHandle handle) {
    std::vector<EdgeHandle> out;
    BMFace* face = mesh.resolve(handle);
    if (!face || !face->loop) return out;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) out.push_back(mesh.handle(loop->edge));
    return out;
}

std::vector<BMLoop*> faceLoops(BMFace* face) {
    std::vector<BMLoop*> out;
    if (!face || !face->loop) return out;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) out.push_back(loop);
    return out;
}

std::vector<FaceHandle> polygonPrism(BMesh& mesh, int sides, double radius, double zOffset) {
    std::vector<BMVert*> bottom;
    std::vector<BMVert*> top;
    for (int i = 0; i < sides; ++i) {
        const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(sides);
        const double x = radius * std::cos(angle);
        const double y = radius * std::sin(angle);
        bottom.push_back(mesh.addVertex({x, y, zOffset}));
        top.push_back(mesh.addVertex({x, y, zOffset + 1.0}));
    }
    std::vector<BMVert*> reversedBottom = bottom;
    std::reverse(reversedBottom.begin(), reversedBottom.end());
    std::vector<FaceHandle> faces;
    faces.push_back(add(mesh, reversedBottom));
    faces.push_back(add(mesh, top));
    for (int i = 0; i < sides; ++i) {
        const std::size_t j = static_cast<std::size_t>((i + 1) % sides);
        faces.push_back(add(mesh, {bottom[static_cast<std::size_t>(i)], bottom[j], top[j], top[static_cast<std::size_t>(i)]}));
    }
    return faces;
}

std::vector<BMVert*> strip(BMesh& mesh, double zOffset, bool reverseWinding = false) {
    std::vector<BMVert*> bottom;
    std::vector<BMVert*> top;
    for (int x = 0; x <= 3; ++x) {
        bottom.push_back(mesh.addVertex({static_cast<double>(x), 0.0, zOffset}));
        top.push_back(mesh.addVertex({static_cast<double>(x), 1.0, zOffset}));
    }
    for (std::size_t i = 0; i < 3; ++i) {
        std::vector<BMVert*> face{bottom[i], bottom[i + 1], top[i + 1], top[i]};
        if (reverseWinding) std::reverse(face.begin(), face.end());
        (void)add(mesh, face);
    }
    return top;
}

bool topologyClean(const BMesh& mesh) {
    const TopologyReport report = mesh.validateTopology();
    return report.is_valid && report.broken_radial_cycles == 0 && report.broken_disk_cycles == 0 &&
           report.degenerate_edges == 0 && report.degenerate_faces == 0 &&
           report.winding_conflicts == 0 && report.non_manifold_edges == 0 && report.wire_edges == 0;
}

bool closedManifold(const BMesh& mesh) {
    const TopologyReport report = mesh.validateTopology();
    return topologyClean(mesh) && report.boundary_edges == 0;
}

std::size_t euler(const BMesh& mesh) {
    return mesh.vertices().size() - mesh.edges().size() + mesh.faces().size();
}

double signedVolume(const BMesh& mesh) {
    double volume = 0.0;
    for (BMFace* face : mesh.faces()) {
        const std::vector<BMLoop*> loops = faceLoops(face);
        for (std::size_t i = 1; i + 1 < loops.size(); ++i)
            volume += glm::dot(loops[0]->vert->co,
                               glm::cross(loops[i]->vert->co, loops[i + 1]->vert->co)) / 6.0;
    }
    return volume;
}

bool finiteUvs(const BMesh& mesh) {
    for (BMFace* face : mesh.faces())
        for (BMLoop* loop : faceLoops(face))
            for (const glm::dvec2& uv : loop->uv)
                if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
    return true;
}

bool gpuComplete(const BMesh& mesh) {
    DirtyMeshCache cache;
    std::size_t expected = 0;
    for (BMFace* face : mesh.faces()) expected += 3U * static_cast<std::size_t>(face->degree - 2U);
    return cache.update(mesh).indices.size() == expected;
}

void planarUv(BMesh& mesh) {
    for (BMFace* face : mesh.faces()) {
        for (BMLoop* loop : faceLoops(face)) {
            const glm::dvec3 p = loop->vert->co;
            loop->uv = {glm::dvec2(p.x, p.y), glm::dvec2(p.x + p.z, p.y + p.z)};
        }
    }
}

std::vector<EdgeHandle> onlyBoundaryEdges(const std::vector<EdgeHandle>& edges, BMesh& mesh) {
    std::vector<EdgeHandle> out;
    for (EdgeHandle handle : edges) {
        BMEdge* edge = mesh.resolve(handle);
        if (edge && edge->radialCount == 1) out.push_back(handle);
    }
    return out;
}

}  // namespace

TEST(LoopCut, ClosedRingOnCubeSingleAndMultiCut) {
    for (const std::uint32_t cuts : {1U, 3U}) {
        BMesh mesh;
        const std::vector<FaceHandle> faces = cube(mesh);
        planarUv(mesh);
        BMFace* seedFace = mesh.resolve(faces[2]);
        REQUIRE(seedFace);
        const EdgeHandle seed = mesh.handle(seedFace->loop->edge);
        LoopCutOptions options;
        options.cuts = cuts;
        options.slide = cuts == 1U ? 0.0f : 0.5f;
        const LoopCutResult result = loopCutAndSlide(mesh, seed, options);
        EXPECT_TRUE(result.ok) << result.message;
        if (!result.ok) return;
        EXPECT_TRUE(result.isClosedRing);
        EXPECT_EQ(result.createdVertices, 4U * cuts);
        EXPECT_EQ(result.createdFaces, 8U + 4U * (cuts - 1U));
        EXPECT_EQ(mesh.vertices().size(), cuts == 1U ? 12U : 20U);
        EXPECT_EQ(mesh.edges().size(), cuts == 1U ? 20U : 36U);
        EXPECT_EQ(mesh.faces().size(), cuts == 1U ? 10U : 18U);
        EXPECT_TRUE(topologyClean(mesh));
        EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
        EXPECT_TRUE(finiteUvs(mesh));
        EXPECT_TRUE(gpuComplete(mesh));
        EXPECT_EQ(result.cutEdges.size(), 4U * cuts);
    }
}

TEST(LoopCut, OpenRingOnSheetPreservesBoundaries) {
    BMesh mesh;
    (void)squareGrid(mesh, 2);
    BMEdge* seed = nullptr;
    for (BMEdge* edge : mesh.edges()) {
        if (edge->radialCount != 2) continue;
        const double x0 = edge->v0->co.x;
        const double x1 = edge->v1->co.x;
        if (std::abs(x0 - 1.0) < 1e-9 && std::abs(x1 - 1.0) < 1e-9) {
            seed = edge;
            break;
        }
    }
    REQUIRE(seed);
    LoopCutOptions options;
    options.cuts = 2;
    options.slide = -0.4f;
    const std::uint32_t beforeBoundary = mesh.validateTopology().boundary_edges;
    const LoopCutResult result = loopCutAndSlide(mesh, mesh.handle(seed), options);
    EXPECT_TRUE(result.ok) << result.message;
    if (!result.ok) return;
    EXPECT_FALSE(result.isClosedRing);
    EXPECT_EQ(mesh.validateTopology().boundary_edges, beforeBoundary + 2U * options.cuts);
    EXPECT_EQ(mesh.validateTopology().non_manifold_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
    EXPECT_TRUE(finiteUvs(mesh));
}

TEST(LoopCut, OpenRingSplicesAdjacentNonQuadEndCapNoTJunction) {
    BMesh mesh;
    const std::vector<FaceHandle> prism = polygonPrism(mesh, 5, 1.0, 0.0);
    planarUv(mesh);
    BMFace* side = mesh.resolve(prism[2]);
    REQUIRE(side);
    const EdgeHandle seed = mesh.handle(side->loop->edge);
    LoopCutOptions options;
    options.cuts = 2;
    const LoopCutResult result = loopCutAndSlide(mesh, seed, options);
    REQUIRE(result.ok);
    EXPECT_FALSE(result.isClosedRing);
    EXPECT_EQ(mesh.faces().size(), 9U);  // one side split into three; two cap n-gons rebuilt
    bool capHasSeven = false;
    for (BMFace* face : mesh.faces()) if (face->degree == 7) capHasSeven = true;
    EXPECT_TRUE(capHasSeven);
    EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().non_manifold_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
    EXPECT_EQ(euler(mesh), 2);
    EXPECT_TRUE(topologyClean(mesh));
}

TEST(LoopCut, PreservesSeamAndCreaseAndRejectsTriangleOnlySeed) {
    BMesh mesh;
    const std::vector<FaceHandle> faces = cube(mesh);
    BMFace* seedFace = mesh.resolve(faces[2]);
    REQUIRE(seedFace);
    BMEdge* seed = seedFace->loop->edge;
    seed->seam = true;
    seed->crease = 0.75f;
    seed->bevelWeight = 0.4f;
    LoopCutOptions options;
    options.cuts = 1;
    const LoopCutResult result = loopCutAndSlide(mesh, mesh.handle(seed), options);
    EXPECT_TRUE(result.ok) << result.message;
    if (!result.ok) return;
    std::size_t preserved = 0;
    for (BMEdge* edge : mesh.edges()) {
        if (edge->seam && std::abs(edge->crease - 0.75f) < 1e-6f &&
            std::abs(edge->bevelWeight - 0.4f) < 1e-6f) ++preserved;
    }
    EXPECT_EQ(preserved, 2U);

    BMesh triangles;
    BMVert* a = triangles.addVertex({0, 0, 0});
    BMVert* b = triangles.addVertex({1, 0, 0});
    BMVert* c = triangles.addVertex({1, 1, 0});
    BMVert* d = triangles.addVertex({0, 1, 0});
    (void)add(triangles, {a, b, c});
    (void)add(triangles, {a, c, d});
    const EdgeHandle triangleSeed = triangles.findEdge(triangles.handle(a), triangles.handle(c));
    const std::uint64_t revision = triangles.revision();
    const LoopCutResult rejected = loopCutAndSlide(triangles, triangleSeed, options);
    EXPECT_FALSE(rejected.ok);
    EXPECT_EQ(triangles.revision(), revision);
    EXPECT_EQ(triangles.faces().size(), 2U);
}

TEST(Bridge, TwoOpenCubeShellsClosedLoopWithSegmentsAndTwist) {
    for (const std::uint32_t segments : {1U, 3U}) {
        BMesh mesh;
        const std::vector<FaceHandle> first = cube(mesh, 0.0);
        const std::vector<FaceHandle> second = cube(mesh, 2.0);
        const std::vector<EdgeHandle> topBoundary = faceEdges(mesh, first[1]);
        const std::vector<EdgeHandle> bottomBoundary = faceEdges(mesh, second[0]);
        REQUIRE(mesh.killFace(first[1]));
        REQUIRE(mesh.killFace(second[0]));
        BridgeOptions options;
        options.segments = segments;
        options.twist = segments == 1U ? 0 : 1;
        options.smoothness = segments == 1U ? 0.0f : 0.5f;
        const BridgeResult result = bridgeEdgeLoops(mesh, topBoundary, bottomBoundary, options);
        REQUIRE(result.ok);
        EXPECT_TRUE(closedManifold(mesh));
        EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
        EXPECT_EQ(euler(mesh), 2);
        EXPECT_TRUE(signedVolume(mesh) > 0.0);
        EXPECT_TRUE(gpuComplete(mesh));
    }
}

TEST(Bridge, TwoOpenEdgePathsIntoManifoldRibbon) {
    BMesh mesh;
    const std::vector<BMVert*> topA = strip(mesh, 0.0, false);
    const std::vector<BMVert*> topB = strip(mesh, 2.0, true);
    std::vector<EdgeHandle> a;
    std::vector<EdgeHandle> b;
    for (std::size_t i = 0; i < 3; ++i) {
        a.push_back(mesh.findEdge(mesh.handle(topA[i]), mesh.handle(topA[i + 1])));
        b.push_back(mesh.findEdge(mesh.handle(topB[i]), mesh.handle(topB[i + 1])));
    }
    BridgeOptions options;
    options.segments = 2;
    const BridgeResult result = bridgeEdgeLoops(mesh, a, b, options);
    EXPECT_TRUE(result.ok) << result.message;
    if (!result.ok) return;
    EXPECT_EQ(mesh.validateTopology().non_manifold_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
    EXPECT_TRUE(finiteUvs(mesh));
    EXPECT_TRUE(topologyClean(mesh));
}

TEST(Bridge, UnequalVertexCountClosedLoopsRemainsWatertight) {
    BMesh mesh;
    const std::vector<FaceHandle> square = polygonPrism(mesh, 4, 1.0, 0.0);
    const std::vector<FaceHandle> hexagon = polygonPrism(mesh, 6, 1.2, 2.0);
    const std::vector<EdgeHandle> loopA = faceEdges(mesh, square[1]);
    const std::vector<EdgeHandle> loopB = faceEdges(mesh, hexagon[0]);
    const std::vector<BMLoop*> squareLoops = faceLoops(mesh.resolve(square[1]));
    const std::vector<BMLoop*> hexagonLoops = faceLoops(mesh.resolve(hexagon[0]));
    REQUIRE(squareLoops.size() == 4U);
    REQUIRE(hexagonLoops.size() == 6U);
    BMVert* deformedSquareVertex = squareLoops[1]->vert;
    BMVert* deformedHexVertex = hexagonLoops[2]->vert;
    mesh.setVertex(*deformedSquareVertex, deformedSquareVertex->co + glm::dvec3(0.31, 0.12, 0.0));
    mesh.setVertex(*deformedHexVertex, deformedHexVertex->co + glm::dvec3(-0.18, 0.27, 0.0));
    REQUIRE(mesh.killFace(square[1]));
    REQUIRE(mesh.killFace(hexagon[0]));
    BridgeOptions options;
    options.segments = 2;
    const BridgeResult result = bridgeEdgeLoops(mesh, loopA, loopB, options);
    REQUIRE(result.ok);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().non_manifold_edges, 0U);
    EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
    EXPECT_EQ(euler(mesh), 2);
}

TEST(Bridge, RejectsMismatchedOpenClosedOrNonBoundaryWithRollback) {
    BMesh mesh;
    const std::vector<FaceHandle> shell = cube(mesh);
    const std::vector<EdgeHandle> closedLoop = faceEdges(mesh, shell[1]);
    const std::vector<BMVert*> row = strip(mesh, 3.0, false);
    std::vector<EdgeHandle> openPath;
    for (std::size_t i = 0; i < 3; ++i)
        openPath.push_back(mesh.findEdge(mesh.handle(row[i]), mesh.handle(row[i + 1])));
    const std::uint64_t revision = mesh.revision();
    const BridgeResult mismatch = bridgeEdgeLoops(mesh, closedLoop, openPath);
    EXPECT_FALSE(mismatch.ok);
    EXPECT_EQ(mesh.revision(), revision);

    std::vector<EdgeHandle> interior;
    for (BMEdge* edge : mesh.edges())
        if (edge->radialCount == 2) { interior.push_back(mesh.handle(edge)); break; }
    REQUIRE(!interior.empty());
    const std::vector<EdgeHandle> validBoundary = onlyBoundaryEdges(closedLoop, mesh);
    const std::uint64_t revision2 = mesh.revision();
    const BridgeResult rejected = bridgeEdgeLoops(mesh, interior, validBoundary);
    EXPECT_FALSE(rejected.ok);
    EXPECT_EQ(mesh.revision(), revision2);

    BMesh duplicateMesh;
    const std::vector<FaceHandle> firstShell = cube(duplicateMesh, 0.0);
    const std::vector<FaceHandle> secondShell = cube(duplicateMesh, 2.0);
    const std::vector<EdgeHandle> firstBoundary = faceEdges(duplicateMesh, firstShell[1]);
    const std::vector<EdgeHandle> secondBoundary = faceEdges(duplicateMesh, secondShell[0]);
    REQUIRE(duplicateMesh.killFace(firstShell[1]));
    REQUIRE(duplicateMesh.killFace(secondShell[0]));
    const std::uint64_t revision3 = duplicateMesh.revision();
    const BridgeResult duplicate = bridgeEdgeLoops(duplicateMesh,
        {firstBoundary.front(), firstBoundary.front()}, secondBoundary);
    EXPECT_FALSE(duplicate.ok);
    EXPECT_EQ(duplicateMesh.revision(), revision3);
    EXPECT_TRUE(topologyClean(duplicateMesh));
}

TEST(Spin, ProfileLatheWithPolesFormsClosedUVSphere) {
    BMesh mesh;
    std::vector<BMVert*> profile;
    for (int i = 0; i <= 6; ++i) {
        const double theta = kPi * static_cast<double>(i) / 6.0;
        profile.push_back(mesh.addVertex({std::sin(theta), 0.0, std::cos(theta)}));
    }
    SpinSelection selection;
    for (std::size_t i = 0; i + 1 < profile.size(); ++i)
        selection.edges.push_back(mesh.createEdge(mesh.handle(profile[i]), mesh.handle(profile[i + 1])));
    SpinOptions options;
    options.steps = 12;
    options.angleRadians = static_cast<float>(2.0 * kPi);
    options.autoMerge360 = true;
    const SpinResult result = spinGeometry(mesh, selection, options);
    REQUIRE(result.ok);
    EXPECT_TRUE(result.closedRevolution);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
    EXPECT_EQ(euler(mesh), 2);
    EXPECT_TRUE(signedVolume(mesh) > 0.0);
    EXPECT_NEAR(signedVolume(mesh), 4.0 * kPi / 3.0, 0.8);
    EXPECT_TRUE(finiteUvs(mesh));
    EXPECT_TRUE(gpuComplete(mesh));
    EXPECT_EQ(mesh.vertices().size(), 2U + 5U * 12U);
}

TEST(Spin, FaceProfileFull360FormsWatertightTorus) {
    BMesh mesh;
    BMVert* a = mesh.addVertex({1.5, 0.0, -0.25});
    BMVert* b = mesh.addVertex({2.5, 0.0, -0.25});
    BMVert* c = mesh.addVertex({2.5, 0.0, 0.25});
    BMVert* d = mesh.addVertex({1.5, 0.0, 0.25});
    const FaceHandle face = add(mesh, {a, b, c, d});
    SpinSelection selection;
    selection.faces.push_back(face);
    SpinOptions options;
    options.steps = 16;
    options.angleRadians = static_cast<float>(2.0 * kPi);
    const SpinResult result = spinGeometry(mesh, selection, options);
    REQUIRE(result.ok);
    EXPECT_TRUE(result.closedRevolution);
    EXPECT_TRUE(closedManifold(mesh));
    EXPECT_EQ(euler(mesh), 0);
    EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
    EXPECT_TRUE(signedVolume(mesh) > 0.0);
    EXPECT_TRUE(finiteUvs(mesh));
}

TEST(Spin, FaceRegionPartial90DegElbowOnCubeAndSheet) {
    BMesh cubeMesh;
    const std::vector<FaceHandle> cubeFaces = cube(cubeMesh);
    SpinSelection attached;
    attached.faces.push_back(cubeFaces[2]);
    SpinOptions attachedOptions;
    attachedOptions.steps = 6;
    attachedOptions.angleRadians = static_cast<float>(kPi / 2.0);
    attachedOptions.center = glm::vec3(0.0f, 0.0f, 0.5f);
    attachedOptions.axis = glm::vec3(0.0f, 0.0f, 1.0f);
    const SpinResult attachedResult = spinGeometry(cubeMesh, attached, attachedOptions);
    EXPECT_TRUE(attachedResult.ok) << attachedResult.message;
    if (!attachedResult.ok) return;
    EXPECT_TRUE(closedManifold(cubeMesh));
    EXPECT_EQ(euler(cubeMesh), 2);
    EXPECT_EQ(cubeMesh.validateTopology().winding_conflicts, 0U);
    EXPECT_TRUE(signedVolume(cubeMesh) > 0.0);

    BMesh sheet;
    BMVert* a = sheet.addVertex({1.5, 0.0, -0.25});
    BMVert* b = sheet.addVertex({2.5, 0.0, -0.25});
    BMVert* c = sheet.addVertex({2.5, 0.0, 0.25});
    BMVert* d = sheet.addVertex({1.5, 0.0, 0.25});
    const FaceHandle profile = add(sheet, {a, b, c, d});
    SpinSelection standalone;
    standalone.faces.push_back(profile);
    SpinOptions standaloneOptions;
    standaloneOptions.steps = 4;
    standaloneOptions.angleRadians = static_cast<float>(-kPi / 2.0);
    const SpinResult standaloneResult = spinGeometry(sheet, standalone, standaloneOptions);
    EXPECT_TRUE(standaloneResult.ok) << standaloneResult.message;
    if (!standaloneResult.ok) return;
    EXPECT_TRUE(closedManifold(sheet));
    EXPECT_EQ(euler(sheet), 2);
    EXPECT_TRUE(signedVolume(sheet) > 0.0);
}


TEST(Stress, SeededRandomizedLoopCutBridgeAndSpinMaintainInvariants) {
    std::mt19937 random(0xA37E3D3U);
    std::uniform_int_distribution<int> cutCount(1, 3);
    std::uniform_int_distribution<int> segmentCount(1, 3);
    std::uniform_int_distribution<int> twistValue(0, 1);
    std::uniform_int_distribution<int> spinSteps(6, 16);
    std::uniform_int_distribution<int> faceEdge(0, 3);
    std::uniform_real_distribution<float> slideValue(-0.75f, 0.75f);
    std::uniform_real_distribution<double> radiusJitter(-0.015, 0.015);

    for (int iteration = 0; iteration < 24; ++iteration) {
        BMesh mesh;
        const std::vector<FaceHandle> faces = cube(mesh);
        const std::vector<EdgeHandle> seedEdges = faceEdges(mesh, faces[2]);
        LoopCutOptions options;
        options.cuts = static_cast<std::uint32_t>(cutCount(random));
        options.slide = slideValue(random);
        options.smoothness = 0.0f;
        const LoopCutResult result = loopCutAndSlide(
            mesh, seedEdges[static_cast<std::size_t>(faceEdge(random))], options);
        ASSERT_TRUE(result.ok) << result.message << " iteration=" << iteration;
        EXPECT_TRUE(topologyClean(mesh));
        EXPECT_EQ(mesh.validateTopology().boundary_edges, 0U);
        EXPECT_EQ(mesh.validateTopology().winding_conflicts, 0U);
        EXPECT_TRUE(gpuComplete(mesh));
    }

    for (int iteration = 0; iteration < 12; ++iteration) {
        BMesh mesh;
        const std::vector<FaceHandle> lower = cube(mesh, 0.0);
        const std::vector<FaceHandle> upper = cube(mesh, 2.0);
        const std::vector<EdgeHandle> loopA = faceEdges(mesh, lower[1]);
        const std::vector<EdgeHandle> loopB = faceEdges(mesh, upper[0]);
        ASSERT_TRUE(mesh.killFace(lower[1]));
        ASSERT_TRUE(mesh.killFace(upper[0]));
        BridgeOptions options;
        options.segments = static_cast<std::uint32_t>(segmentCount(random));
        options.twist = twistValue(random);
        const BridgeResult result = bridgeEdgeLoops(mesh, loopA, loopB, options);
        ASSERT_TRUE(result.ok) << result.message << " iteration=" << iteration;
        EXPECT_TRUE(closedManifold(mesh));
        EXPECT_EQ(euler(mesh), 2);
        EXPECT_TRUE(signedVolume(mesh) > 0.0);
        EXPECT_TRUE(finiteUvs(mesh));
    }

    for (int iteration = 0; iteration < 16; ++iteration) {
        BMesh mesh;
        std::vector<BMVert*> profile;
        for (int i = 0; i <= 6; ++i) {
            const double theta = kPi * static_cast<double>(i) / 6.0;
            const double radius = std::sin(theta) * (1.0 + radiusJitter(random));
            profile.push_back(mesh.addVertex({radius, 0.0, std::cos(theta)}));
        }
        SpinSelection selection;
        for (std::size_t i = 0; i + 1 < profile.size(); ++i)
            selection.edges.push_back(mesh.createEdge(mesh.handle(profile[i]), mesh.handle(profile[i + 1])));
        SpinOptions options;
        options.steps = static_cast<std::uint32_t>(spinSteps(random));
        options.angleRadians = static_cast<float>(2.0 * kPi);
        const SpinResult result = spinGeometry(mesh, selection, options);
        ASSERT_TRUE(result.ok) << result.message << " iteration=" << iteration;
        EXPECT_TRUE(closedManifold(mesh));
        EXPECT_EQ(euler(mesh), 2);
        EXPECT_TRUE(signedVolume(mesh) > 0.0);
        EXPECT_TRUE(finiteUvs(mesh));
        EXPECT_TRUE(gpuComplete(mesh));
    }
}

TEST(Spin, RejectsInvalidAxisOrFull360WithLessThanThreeSteps) {
    BMesh mesh;
    BMVert* a = mesh.addVertex({1, 0, 0});
    BMVert* b = mesh.addVertex({1, 0, 1});
    const EdgeHandle edge = mesh.createEdge(mesh.handle(a), mesh.handle(b));
    SpinSelection selection;
    selection.edges.push_back(edge);
    SpinOptions invalidAxis;
    invalidAxis.axis = glm::vec3(0.0f);
    const std::uint64_t revision = mesh.revision();
    EXPECT_FALSE(spinGeometry(mesh, selection, invalidAxis).ok);
    EXPECT_EQ(mesh.revision(), revision);

    SpinOptions tooFew;
    tooFew.steps = 2;
    tooFew.angleRadians = static_cast<float>(2.0 * kPi);
    EXPECT_FALSE(spinGeometry(mesh, selection, tooFew).ok);
    EXPECT_EQ(mesh.revision(), revision);
}
