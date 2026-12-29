#include "aether/geometry/ExactPredicates.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/geometry/ModelingOps.hpp"
#include "aether/geometry/MeshCleanupOps.hpp"
#include "aether/geometry/Triangulation.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <span>
#include <vector>

using namespace aether::geometry;
using namespace aether::geometry::exact;

namespace {
std::vector<BMLoop*> loopsOf(BMFace* face) {
    std::vector<BMLoop*> loops;
    if (face == nullptr || face->loop == nullptr) return loops;
    BMLoop* loop = face->loop;
    for (std::uint32_t i = 0; i < face->degree; ++i, loop = loop->next) loops.push_back(loop);
    return loops;
}

std::vector<FaceHandle> makeGrid(BMesh& mesh, int n) {
    std::vector<BMVert*> vertices;
    vertices.reserve(static_cast<std::size_t>((n + 1) * (n + 1)));
    for (int y = 0; y <= n; ++y) {
        for (int x = 0; x <= n; ++x) {
            vertices.push_back(mesh.addVertex({static_cast<double>(x), static_cast<double>(y), 0.0}));
        }
    }
    std::vector<FaceHandle> faces;
    faces.reserve(static_cast<std::size_t>(n * n));
    const std::size_t row = static_cast<std::size_t>(n + 1);
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            const std::size_t a = static_cast<std::size_t>(y) * row + static_cast<std::size_t>(x);
            BMVert* quad[]{vertices[a], vertices[a + 1U], vertices[a + row + 1U], vertices[a + row]};
            BMFace* face = mesh.addFace(std::span<BMVert* const>(quad, 4));
            faces.push_back(mesh.handle(face));
        }
    }
    return faces;
}

std::array<BMVert*, 8> addCube(BMesh& mesh, std::vector<FaceHandle>& faces) {
    std::array<BMVert*, 8> v{};
    for (int z = 0; z < 2; ++z) {
        v[static_cast<std::size_t>(z * 4)] = mesh.addVertex({0.0, 0.0, static_cast<double>(z)});
        v[static_cast<std::size_t>(z * 4 + 1)] = mesh.addVertex({1.0, 0.0, static_cast<double>(z)});
        v[static_cast<std::size_t>(z * 4 + 2)] = mesh.addVertex({1.0, 1.0, static_cast<double>(z)});
        v[static_cast<std::size_t>(z * 4 + 3)] = mesh.addVertex({0.0, 1.0, static_cast<double>(z)});
    }
    const std::array<std::array<int, 4>, 6> indices{{
        {{0, 3, 2, 1}}, {{4, 5, 6, 7}}, {{0, 1, 5, 4}},
        {{1, 2, 6, 5}}, {{2, 3, 7, 6}}, {{3, 0, 4, 7}}}};
    for (const auto& faceIndices : indices) {
        std::vector<BMVert*> face;
        for (int index : faceIndices) face.push_back(v[static_cast<std::size_t>(index)]);
        BMFace* created = mesh.addFace(face);
        faces.push_back(mesh.handle(created));
        BMLoop* loop = created->loop;
        for (std::uint32_t i = 0; i < created->degree; ++i, loop = loop->next) {
            const glm::dvec3 p = loop->vert->co;
            loop->uv = {glm::dvec2(p.x, p.y), glm::dvec2(p.y, p.z)};
        }
    }
    return v;
}

bool sameGpuOutput(const GPUIndexedMesh& a, const GPUIndexedMesh& b) {
    if (a.indices != b.indices || a.vertices.size() != b.vertices.size()) return false;
    for (std::size_t i = 0; i < a.vertices.size(); ++i) {
        const GPUVertex& lhs = a.vertices[i];
        const GPUVertex& rhs = b.vertices[i];
        if (lhs.position.x != rhs.position.x || lhs.position.y != rhs.position.y ||
            lhs.position.z != rhs.position.z || lhs.normal.x != rhs.normal.x ||
            lhs.normal.y != rhs.normal.y || lhs.normal.z != rhs.normal.z ||
            lhs.uv.x != rhs.uv.x || lhs.uv.y != rhs.uv.y) return false;
    }
    return true;
}

std::array<glm::dvec3, 3> triangle(const glm::dvec3& a, const glm::dvec3& b,
                                  const glm::dvec3& c) { return {a, b, c}; }

TriTriRelation relation(const std::array<glm::dvec3, 3>& a,
                        const std::array<glm::dvec3, 3>& b) {
    return classifyTriangleTriangle(a[0], a[1], a[2], b[0], b[1], b[2]).relation;
}

std::array<glm::dvec3, 3> cyclic(const std::array<glm::dvec3, 3>& t, int shift) {
    const std::size_t offset = static_cast<std::size_t>(shift % 3);
    return {t[offset], t[(offset + 1U) % 3U], t[(offset + 2U) % 3U]};
}

bool finite3(const glm::dvec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
}  // namespace

TEST(GpuMeshCache, FullSyncMatchesBMeshIndexedOutputOnCubeAndNgon) {
    BMesh cubeMesh;
    std::vector<FaceHandle> cubeFaces;
    (void)addCube(cubeMesh, cubeFaces);
    GpuMeshCache cache;
    const GpuCacheStats stats = cache.sync(cubeMesh);
    DirtyMeshCache full;
    EXPECT_TRUE(stats.fullRebuild);
    EXPECT_EQ(stats.totalFaces, 6U);
    EXPECT_EQ(stats.retriangulatedFaces, 6U);
    EXPECT_TRUE(sameGpuOutput(cache.meshData(), full.update(cubeMesh)));

    BMesh ngonMesh;
    BMVert* p0 = ngonMesh.addVertex({0.0, 0.0, 0.0});
    BMVert* p1 = ngonMesh.addVertex({2.0, 0.0, 0.0});
    BMVert* p2 = ngonMesh.addVertex({2.0, 2.0, 0.0});
    BMVert* p3 = ngonMesh.addVertex({1.0, 1.0, 0.0});
    BMVert* p4 = ngonMesh.addVertex({0.0, 2.0, 0.0});
    BMVert* concave[]{p0, p1, p2, p3, p4};
    BMFace* ngon = ngonMesh.addFace(std::span<BMVert* const>(concave, 5));
    BMLoop* loop = ngon->loop;
    for (std::uint32_t i = 0; i < ngon->degree; ++i, loop = loop->next) {
        loop->uv = {glm::dvec2(loop->vert->co.x, loop->vert->co.y),
                    glm::dvec2(loop->vert->co.x * 0.5, loop->vert->co.y * 0.5)};
    }
    GpuMeshCache ngonCache;
    DirtyMeshCache ngonFull;
    (void)ngonCache.sync(ngonMesh);
    EXPECT_TRUE(sameGpuOutput(ngonCache.meshData(), ngonFull.update(ngonMesh)));
    ngon->loop->uv[0].x += 0.125;
    const GpuCacheStats uvStats = ngonCache.sync(ngonMesh);
    EXPECT_EQ(uvStats.retriangulatedFaces, 1U);
    DirtyMeshCache afterUvChange;
    EXPECT_TRUE(sameGpuOutput(ngonCache.meshData(), afterUvChange.update(ngonMesh)));
}

TEST(GpuMeshCache, SingleVertexEditRetriangulatesOnlyAdjacentFaces) {
    BMesh mesh;
    (void)makeGrid(mesh, 32);
    GpuMeshCache cache;
    (void)cache.sync(mesh);
    BMVert* center = nullptr;
    for (BMVert* vertex : mesh.vertices()) {
        if (vertex->co.x == 16.0 && vertex->co.y == 16.0) { center = vertex; break; }
    }
    ASSERT_TRUE(center != nullptr);
    mesh.setVertex(*center, {16.0, 16.0, 0.25});
    const GpuCacheStats stats = cache.sync(mesh);
    EXPECT_EQ(stats.retriangulatedFaces, 4U);
    EXPECT_EQ(stats.reusedFaces, 1020U);
    EXPECT_EQ(stats.removedFaces, 0U);
    DirtyMeshCache full;
    EXPECT_TRUE(sameGpuOutput(cache.meshData(), full.update(mesh)));
}

TEST(GpuMeshCache, SyncMarkedDirtyFastPathMatchesFullSync) {
    BMesh mesh;
    const std::vector<FaceHandle> allFaces = makeGrid(mesh, 32);
    GpuMeshCache cache;
    (void)cache.sync(mesh);
    BMVert* center = nullptr;
    for (BMVert* vertex : mesh.vertices()) {
        if (vertex->co.x == 16.0 && vertex->co.y == 16.0) { center = vertex; break; }
    }
    ASSERT_TRUE(center != nullptr);
    std::vector<FaceHandle> dirty;
    for (FaceHandle faceHandle : allFaces) {
        BMFace* face = mesh.resolve(faceHandle);
        for (BMLoop* loop : loopsOf(face)) {
            if (loop->vert == center) { dirty.push_back(faceHandle); break; }
        }
    }
    ASSERT_EQ(dirty.size(), 4U);
    mesh.setVertex(*center, {16.0, 16.0, -0.5});
    const GpuCacheStats stats = cache.syncMarkedDirty(mesh, dirty);
    EXPECT_EQ(stats.retriangulatedFaces, 4U);
    EXPECT_EQ(stats.reusedFaces, 1020U);
    DirtyMeshCache full;
    EXPECT_TRUE(sameGpuOutput(cache.meshData(), full.update(mesh)));
}

TEST(GpuMeshCache, HandlesTopologyEditsHandleReuseAndTransactionRollback) {
    BMesh mesh;
    std::vector<FaceHandle> faces;
    const auto vertices = addCube(mesh, faces);
    GpuMeshCache cache;
    (void)cache.sync(mesh);

    const FaceHandle oldFace = faces.back();
    ASSERT_TRUE(mesh.killFace(oldFace));
    const std::array<VertHandle, 4> replacement{{mesh.handle(vertices[3]), mesh.handle(vertices[0]),
                                                mesh.handle(vertices[4]), mesh.handle(vertices[7])}};
    const FaceHandle replacementFace = mesh.createFace(replacement);
    ASSERT_TRUE(replacementFace);
    EXPECT_EQ(replacementFace.index, oldFace.index);
    EXPECT_NE(replacementFace.generation, oldFace.generation);
    const GpuCacheStats reuseStats = cache.sync(mesh);
    EXPECT_EQ(reuseStats.removedFaces, 1U);
    EXPECT_EQ(reuseStats.retriangulatedFaces, 1U);
    EXPECT_FALSE(cache.faceTriangleRange(oldFace).has_value());
    EXPECT_TRUE(cache.faceTriangleRange(replacementFace).has_value());

    const GPUIndexedMesh before = cache.meshData();
    {
        BMeshTransaction transaction(mesh);
        const std::vector<FaceHandle> current{replacementFace};
        (void)ModelingOps::pokeFaces(mesh, current);
        (void)cache.sync(mesh);
        // The transaction intentionally rolls back at scope exit.
    }
    (void)cache.sync(mesh);
    DirtyMeshCache full;
    EXPECT_TRUE(sameGpuOutput(cache.meshData(), full.update(mesh)));
    EXPECT_TRUE(cache.meshData().indices.size() > 0U);
    EXPECT_TRUE(before.indices.size() > 0U);

    const EdgeHandle edge = mesh.findEdge(mesh.handle(vertices[0]), mesh.handle(vertices[1]));
    if (edge) {
        (void)bevelEdges(mesh, {edge}, BevelOptions{});
        (void)cache.sync(mesh);
        DirtyMeshCache rebuild;
        EXPECT_TRUE(sameGpuOutput(cache.meshData(), rebuild.update(mesh)));
    }
}

TEST(GpuMeshCache, EmptyMeshAndInvalidateResetCleanly) {
    BMesh mesh;
    GpuMeshCache cache;
    const GpuCacheStats first = cache.sync(mesh);
    EXPECT_TRUE(first.fullRebuild);
    EXPECT_EQ(first.totalFaces, 0U);
    EXPECT_TRUE(cache.vertices().empty());
    EXPECT_TRUE(cache.indices().empty());
    cache.invalidate();
    const GpuCacheStats second = cache.sync(mesh);
    EXPECT_TRUE(second.fullRebuild);
    EXPECT_TRUE(cache.vertices().empty());
}

TEST(ExactPredicates, Orient2dNearCollinearAndDegenerateStress) {
    using detail::twoDiff;
    using detail::twoProd;
    using detail::twoSum;
    const auto sum = twoSum(1.0, 1.0e-16);
    EXPECT_EQ(sum.head, 1.0);
    EXPECT_NEAR(sum.tail, 1.0e-16, 1.0e-30);
    const auto difference = twoDiff(1.0, 1.0e-16);
    EXPECT_TRUE(difference.head > 0.0);
    const auto product = twoProd(1.0 + 2.0e-15, 1.0 - 2.0e-15);
    EXPECT_TRUE(std::isfinite(product.head));
    const detail::Expansion expanded = detail::growExpansion({1.0}, 1.0e-16);
    const detail::Expansion cancelled = detail::expansionSum(expanded, {-1.0});
    const detail::Expansion scaled = detail::scaleExpansion(cancelled, 4.0);
    const detail::Expansion compressed = detail::compressExpansion(scaled);
    EXPECT_EQ(detail::expansionSign(expanded), 1);
    EXPECT_EQ(detail::expansionSign(cancelled), 1);
    EXPECT_EQ(detail::expansionSign(scaled), 1);
    EXPECT_EQ(detail::expansionSign(compressed), 1);

    EXPECT_EQ(orient2d({0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}), Sign::Zero);
    EXPECT_EQ(orient2d({0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0 + 1.0e-15}), Sign::Positive);
    EXPECT_EQ(orient2d({1.0e6, 0.0}, {1.0e6 + 1.0, 1.0},
                       {1.0e6 + 2.0, 2.0 + 1.0e-15}), Sign::Positive);
    EXPECT_EQ(orient2d({1.0e-6, 1.0e-6}, {2.0e-6, 2.0e-6},
                       {3.0e-6, 3.0e-6 + 1.0e-16}), Sign::Positive);
    EXPECT_EQ(orient2d({1.0e-6, 1.0e-6}, {2.0e-6, 2.0e-6},
                       {3.0e-6, 3.0e-6 + 1.0e-15}), Sign::Positive);
    EXPECT_EQ(orient2d({0.0, 0.0}, {1.0, std::sqrt(2.0)},
                       {2.0, 2.0 * std::sqrt(2.0) + 1.0e-14}), Sign::Positive);

    const glm::dvec2 a{0.125, 0.25};
    const glm::dvec2 b{2.75, 3.5};
    const glm::dvec2 c{1.125, 1.375};
    EXPECT_EQ(orient2d(a, b, c), static_cast<Sign>(-static_cast<int>(orient2d(a, c, b))));
    EXPECT_EQ(orient2d(a, b, c), orient2d(b, c, a));
}

TEST(ExactPredicates, Orient3dNearCoplanarAndTetrahedronSymmetry) {
    const glm::dvec3 a{1.0e5, 1.0e5, 0.0};
    const glm::dvec3 b{1.0e5 + 4.0, 1.0e5, 4.0};
    const glm::dvec3 c{1.0e5, 1.0e5 + 3.0, 3.0};
    const glm::dvec3 d{1.0e5 + 1.0, 1.0e5 + 1.0, 2.0 + 1.0e-14};
    EXPECT_EQ(orient3d(a, b, c, d), Sign::Positive);
    EXPECT_EQ(orient3d(a, b, c,
                       {1.0e5 + 1.0, 1.0e5 + 1.0, 2.0 - 1.0e-14}), Sign::Negative);
    EXPECT_EQ(orient3d(a, b, c, {1.0e5 + 1.0, 1.0e5 + 1.0, 2.0}), Sign::Zero);
    const std::array<glm::dvec3, 4> points{a, b, c, d};
    std::array<int, 4> permutation{0, 1, 2, 3};
    const Sign baseline = orient3d(a, b, c, d);
    do {
        int inversions = 0;
        for (std::size_t i = 0; i < permutation.size(); ++i)
            for (std::size_t j = i + 1U; j < permutation.size(); ++j)
                if (permutation[i] > permutation[j]) ++inversions;
        const Sign actual = orient3d(points[static_cast<std::size_t>(permutation[0])],
                                     points[static_cast<std::size_t>(permutation[1])],
                                     points[static_cast<std::size_t>(permutation[2])],
                                     points[static_cast<std::size_t>(permutation[3])]);
        EXPECT_EQ(static_cast<int>(actual), (inversions % 2 == 0 ? 1 : -1) * static_cast<int>(baseline));
    } while (std::next_permutation(permutation.begin(), permutation.end()));
}

TEST(ExactPredicates, PointInTriangle2dInteriorEdgeVertexOutside) {
    const glm::dvec2 a{0.0, 0.0};
    const glm::dvec2 b{2.0, 0.0};
    const glm::dvec2 c{0.0, 2.0};
    EXPECT_EQ(pointInTriangle2d({0.5, 0.5}, a, b, c), Sign::Positive);
    EXPECT_EQ(pointInTriangle2d({1.0, 0.0}, a, b, c), Sign::Zero);
    EXPECT_EQ(pointInTriangle2d(a, a, b, c), Sign::Zero);
    EXPECT_EQ(pointInTriangle2d({1.0, -1.0e-15}, a, b, c), Sign::Negative);
}

TEST(ExactPredicates, SegmentsIntersect2dProperTouchCollinearDisjoint) {
    bool proper = false;
    EXPECT_TRUE(segmentsIntersect2d({0.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {2.0, 0.0}, &proper));
    EXPECT_TRUE(proper);
    EXPECT_TRUE(segmentsIntersect2d({0.0, 0.0}, {2.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, &proper));
    EXPECT_FALSE(proper);
    EXPECT_TRUE(segmentsIntersect2d({0.0, 0.0}, {1.0, 1.0}, {1.0, 1.0}, {2.0, 0.0}, &proper));
    EXPECT_FALSE(proper);
    EXPECT_TRUE(segmentsIntersect2d({0.0, 0.0}, {3.0, 0.0}, {1.0, 0.0}, {4.0, 0.0}, &proper));
    EXPECT_FALSE(proper);
    EXPECT_FALSE(segmentsIntersect2d({0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}, &proper));
    EXPECT_TRUE(segmentsIntersect2d({0.0, 0.0}, {1.0, 0.0}, {1.0 + 1.0e-14, -1.0},
                                    {1.0 + 1.0e-14, 1.0}, &proper) == false);
}

TEST(ExactPredicates, TriTriDisjointAndTransversalSegment) {
    const auto a = triangle({-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
    const auto b = triangle({0.0, -1.0, -1.0}, {0.0, 2.0, -1.0}, {0.0, 0.0, 1.0});
    const TriTriIntersection hit = classifyTriangleTriangle(a[0], a[1], a[2], b[0], b[1], b[2]);
    EXPECT_EQ(hit.relation, TriTriRelation::TransversalSegment);
    EXPECT_TRUE(hit.hasSegment);
    EXPECT_NEAR(hit.p0.x, 0.0, 1.0e-12);
    EXPECT_NEAR(hit.p1.x, 0.0, 1.0e-12);
    EXPECT_NEAR(hit.p0.z, 0.0, 1.0e-12);
    EXPECT_NEAR(hit.p1.z, 0.0, 1.0e-12);
    const TriTriIntersection swapped = classifyTriangleTriangle(b[0], b[1], b[2], a[0], a[1], a[2]);
    EXPECT_EQ(hit.relation, swapped.relation);
    EXPECT_EQ(relation(cyclic(a, 1), cyclic(b, 2)), hit.relation);
    const auto disjoint = triangle({4.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {4.0, 1.0, 0.0});
    EXPECT_EQ(relation(a, disjoint), TriTriRelation::Disjoint);
}

TEST(ExactPredicates, TriTriVertexOnPlaneAndEdgeTouching) {
    const auto base = triangle({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0});
    const auto vertexTouch = triangle({0.5, 0.5, 0.0}, {0.5, 0.5, 1.0}, {1.5, 0.5, 1.0});
    const auto touch = classifyTriangleTriangle(base[0], base[1], base[2],
                                                vertexTouch[0], vertexTouch[1], vertexTouch[2]);
    EXPECT_EQ(touch.relation, TriTriRelation::TransversalPoint);
    const auto edgeTouch = triangle({0.5, 0.5, 0.0}, {1.5, 0.5, 0.0}, {1.0, 0.5, 1.0});
    const auto edgeHit = classifyTriangleTriangle(base[0], base[1], base[2],
                                                  edgeTouch[0], edgeTouch[1], edgeTouch[2]);
    EXPECT_EQ(edgeHit.relation, TriTriRelation::TransversalSegment);
    const auto raised = triangle({0.5, 0.5, 1.0e-13}, {1.5, 0.5, 1.0e-13}, {0.5, 1.5, 1.0e-13});
    EXPECT_EQ(relation(base, raised), TriTriRelation::Disjoint);
}

TEST(ExactPredicates, TriTriCoplanarOverlapTouchAndDisjoint) {
    // All fixtures lie on x + y + z = 1 (normal proportional to (1,1,1)).
    const auto a = triangle({0.0, 0.0, 1.0}, {2.0, 0.0, -1.0}, {0.0, 2.0, -1.0});
    const auto overlap = triangle({0.5, 0.5, 0.0}, {2.5, 0.5, -2.0}, {0.5, 2.5, -2.0});
    const auto contained = triangle({0.25, 0.25, 0.5}, {0.5, 0.25, 0.25}, {0.25, 0.5, 0.25});
    const auto edgeTouch = triangle({2.0, 0.0, -1.0}, {0.0, 2.0, -1.0}, {2.0, 2.0, -3.0});
    const auto vertexTouch = triangle({2.0, 0.0, -1.0}, {3.0, 0.0, -2.0}, {3.0, -1.0, -1.0});
    const auto disjoint = triangle({3.0, 3.0, -5.0}, {4.0, 3.0, -6.0}, {3.0, 4.0, -6.0});
    EXPECT_EQ(relation(a, overlap), TriTriRelation::CoplanarOverlap);
    EXPECT_EQ(relation(a, contained), TriTriRelation::CoplanarOverlap);
    EXPECT_EQ(relation(a, edgeTouch), TriTriRelation::CoplanarTouch);
    EXPECT_EQ(relation(a, vertexTouch), TriTriRelation::CoplanarTouch);
    EXPECT_EQ(relation(a, disjoint), TriTriRelation::Disjoint);
}

TEST(ExactPredicates, TriTriNearCoplanarThinWedgeRobustness) {
    const auto a = triangle({-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {0.0, 1.0, 0.0});
    const double angle = 1.0e-8;
    const auto b = triangle({0.0, -0.5, -1.0}, {0.0, 0.5, 1.0},
                            {std::cos(angle), 0.5, 1.0 + std::sin(angle)});
    const TriTriIntersection forward = classifyTriangleTriangle(a[0], a[1], a[2], b[0], b[1], b[2]);
    const TriTriIntersection reverse = classifyTriangleTriangle(b[0], b[1], b[2], a[0], a[1], a[2]);
    EXPECT_EQ(forward.relation, reverse.relation);
    EXPECT_TRUE(finite3(forward.p0));
    EXPECT_TRUE(finite3(forward.p1));
}

TEST(ExactPredicates, RandomizedSymmetryAndConsistencyStress) {
    std::mt19937_64 rng(0xA37E3DULL);
    std::uniform_real_distribution<double> coordinate(-5.0, 5.0);
    for (int iteration = 0; iteration < 500; ++iteration) {
        std::array<glm::dvec3, 3> a{};
        std::array<glm::dvec3, 3> b{};
        for (auto& p : a) p = {coordinate(rng), coordinate(rng), coordinate(rng)};
        for (auto& p : b) p = {coordinate(rng), coordinate(rng), coordinate(rng)};
        if (iteration % 5 == 0) {
            b[0] = a[0];
            b[1] = a[1];
            b[2] = {coordinate(rng), coordinate(rng), coordinate(rng)};
        } else if (iteration % 5 == 1) {
            b = a;
        } else if (iteration % 5 == 2) {
            for (auto& p : a) { p.x = std::round(p.x); p.y = std::round(p.y); p.z = std::round(p.z); }
            for (auto& p : b) { p.x = std::round(p.x); p.y = std::round(p.y); p.z = std::round(p.z); }
        } else if (iteration % 5 == 3) {
            b[0] = a[0];
        }
        const TriTriIntersection ab = classifyTriangleTriangle(a[0], a[1], a[2], b[0], b[1], b[2]);
        const TriTriIntersection ba = classifyTriangleTriangle(b[0], b[1], b[2], a[0], a[1], a[2]);
        EXPECT_EQ(ab.relation, ba.relation);
        EXPECT_EQ(relation(cyclic(a, 1), cyclic(b, 2)), ab.relation);
        EXPECT_EQ(relation(cyclic(a, 2), cyclic(b, 1)), ab.relation);
        EXPECT_TRUE(finite3(ab.p0));
        EXPECT_TRUE(finite3(ab.p1));
    }
}
