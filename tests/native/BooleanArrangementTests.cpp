#include "aether/geometry/BooleanArrangement.hpp"
#include "aether/geometry/ExactPoint.hpp"
#include "aether/geometry/ExactPredicates.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <random>
#include <span>
#include <limits>
#include <vector>

using namespace aether::geometry;

namespace {

void makeCube(BMesh& mesh, double x0, double y0, double z0, double x1, double y1, double z1) {
    std::array<BMVert*, 8> v{
        mesh.addVertex({x0, y0, z0}), mesh.addVertex({x1, y0, z0}),
        mesh.addVertex({x1, y1, z0}), mesh.addVertex({x0, y1, z0}),
        mesh.addVertex({x0, y0, z1}), mesh.addVertex({x1, y0, z1}),
        mesh.addVertex({x1, y1, z1}), mesh.addVertex({x0, y1, z1})};
    const std::array<std::array<int, 4>, 6> faces{{
        {{0, 3, 2, 1}}, {{4, 5, 6, 7}}, {{0, 1, 5, 4}},
        {{3, 7, 6, 2}}, {{0, 4, 7, 3}}, {{1, 2, 6, 5}}}};
    for (const auto& f : faces) {
        const std::array<BMVert*, 4> face{v[f[0]], v[f[1]], v[f[2]], v[f[3]]};
        (void)mesh.addFace(std::span<BMVert* const>(face.data(), face.size()));
    }
}

using Transform = std::function<glm::dvec3(const glm::dvec3&)>;

void addPolys(BMesh& mesh, const std::vector<glm::dvec3>& points,
              const std::vector<std::vector<int>>& faces) {
    std::vector<BMVert*> v;
    for (const auto& p : points) v.push_back(mesh.addVertex(p));
    for (const auto& f : faces) {
        std::vector<BMVert*> face;
        for (int i : f) face.push_back(v[static_cast<std::size_t>(i)]);
        (void)mesh.addFace(std::span<BMVert* const>(face.data(), face.size()));
    }
}

void makeHexa(BMesh& mesh, glm::dvec3 lo, glm::dvec3 hi, const Transform& t) {
    addPolys(mesh, {t({lo.x, lo.y, lo.z}), t({hi.x, lo.y, lo.z}), t({hi.x, hi.y, lo.z}), t({lo.x, hi.y, lo.z}),
                    t({lo.x, lo.y, hi.z}), t({hi.x, lo.y, hi.z}), t({hi.x, hi.y, hi.z}), t({lo.x, hi.y, hi.z})},
             {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {3, 7, 6, 2}, {0, 4, 7, 3}, {1, 2, 6, 5}});
}

// Rotation about an axis through (0.5, 0.5, 0.5).
Transform rotation(int axis, double angle) {
    return [axis, angle](const glm::dvec3& p) {
        glm::dvec3 q = p;
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        const double du = p[u] - 0.5, dv = p[v] - 0.5;
        q[u] = 0.5 + du * std::cos(angle) - dv * std::sin(angle);
        q[v] = 0.5 + du * std::sin(angle) + dv * std::cos(angle);
        return q;
    };
}

// Centroid as an exact homogeneous point.
ExactPoint3H centroid(const ExactPoint3H& a, const ExactPoint3H& b, const ExactPoint3H& c) {
    const ExactInt bc = b.w * c.w, ac = a.w * c.w, ab = a.w * b.w;
    return ExactPoint3H(a.x * bc + b.x * ac + c.x * ab, a.y * bc + b.y * ac + c.y * ab,
                        a.z * bc + b.z * ac + c.z * ab, ExactInt(std::int64_t{3}) * a.w * bc);
}

// Checks that do not trust auditArrangement: no edge of one mesh still pierces a
// triangle of the other, and coplanar overlap is matched 1-to-1.
void expectNoMissedCuts(const ArrangementResult& arr) {
    const auto& P = arr.exactVerts;
    auto check = [&](const std::vector<SubTriangle>& xs, const std::vector<SubTriangle>& ys) {
        int pierced = 0, mismatched = 0;
        for (const auto& y : ys) {
            const auto& a = P[y.exactVertIds[0]];
            const auto& b = P[y.exactVertIds[1]];
            const auto& c = P[y.exactVertIds[2]];
            const ExactPlane plane = planeFromTriangle(a, b, c);
            const int drop = dominantAxis(plane);
            glm::dvec3 lo = arr.doubleVerts[y.exactVertIds[0]], hi = lo;
            for (auto id : y.exactVertIds) {
                lo = glm::min(lo, arr.doubleVerts[id]);
                hi = glm::max(hi, arr.doubleVerts[id]);
            }
            auto ySorted = y.exactVertIds;
            std::sort(ySorted.begin(), ySorted.end());
            for (const auto& x : xs) {
                bool apart = false;
                for (int k = 0; k < 3; ++k) {
                    const double v0 = arr.doubleVerts[x.exactVertIds[0]][k];
                    const double v1 = arr.doubleVerts[x.exactVertIds[1]][k];
                    const double v2 = arr.doubleVerts[x.exactVertIds[2]][k];
                    apart = apart || std::max({v0, v1, v2}) < lo[k] || std::min({v0, v1, v2}) > hi[k];
                }
                if (apart) continue;
                ExactSign side[3];
                for (int i = 0; i < 3; ++i) side[i] = orient3dH(a, b, c, P[x.exactVertIds[i]]);
                if (side[0] == ExactSign::Zero && side[1] == ExactSign::Zero && side[2] == ExactSign::Zero) {
                    const auto mid = centroid(P[x.exactVertIds[0]], P[x.exactVertIds[1]], P[x.exactVertIds[2]]);
                    auto xSorted = x.exactVertIds;
                    std::sort(xSorted.begin(), xSorted.end());
                    if (pointInTriangle2dH(mid, a, b, c, drop) != ExactSign::Negative && xSorted != ySorted) ++mismatched;
                    continue;
                }
                for (int i = 0; i < 3; ++i) {
                    const int j = (i + 1) % 3;
                    if (static_cast<int>(side[i]) * static_cast<int>(side[j]) >= 0) continue;
                    ExactPoint3H hit;
                    if (intersectLinePlaneH(P[x.exactVertIds[i]], P[x.exactVertIds[j]], plane, hit) &&
                        pointInTriangle2dH(hit, a, b, c, drop) != ExactSign::Negative) ++pierced;
                }
            }
        }
        EXPECT_EQ(pierced, 0);
        EXPECT_EQ(mismatched, 0);
    };
    check(arr.subTrisA, arr.subTrisB);
    check(arr.subTrisB, arr.subTrisA);
}

ArrangementResult expectConforming(const BMesh& a, const BMesh& b) {
    const auto arr = buildExactArrangement(a, b);
    EXPECT_TRUE(arr.ok) << arr.message;
    if (!arr.ok) return arr;
    const auto audit = auditArrangement(arr, a, b);
    EXPECT_TRUE(audit.ok) << audit.message;
    EXPECT_EQ(audit.tJunctionsA, 0U);
    EXPECT_EQ(audit.tJunctionsB, 0U);
    EXPECT_EQ(audit.unmatchedHalfEdgesA, 0U);
    EXPECT_EQ(audit.unmatchedHalfEdgesB, 0U);
    EXPECT_EQ(audit.zeroAreaSubTris, 0U);
    EXPECT_NEAR(audit.areaAfterA, audit.areaBeforeA, 1e-6);
    EXPECT_NEAR(audit.areaAfterB, audit.areaBeforeB, 1e-6);
    for (const auto& p : arr.doubleVerts)
        EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    expectNoMissedCuts(arr);
    return arr;
}

double matchedAreaA(const ArrangementResult& arr) {
    double area = 0.0;
    for (const auto& t : arr.subTrisA) {
        if (!t.coplanarWithOther) continue;
        const auto a = arr.doubleVerts[t.exactVertIds[0]];
        area += 0.5 * glm::length(glm::cross(arr.doubleVerts[t.exactVertIds[1]] - a,
                                             arr.doubleVerts[t.exactVertIds[2]] - a));
    }
    return area;
}

bool usesPoint(const ArrangementResult& arr, const std::vector<SubTriangle>& tris, const glm::dvec3& p) {
    for (const auto& t : tris)
        for (auto id : t.exactVertIds) {
            const auto q = arr.doubleVerts[id];
            if (q.x == p.x && q.y == p.y && q.z == p.z) return true;
        }
    return false;
}

} // namespace

TEST(ExactPoint, ExactIntArithmeticGcdAndDoubleRoundTrip) {
    const ExactInt a(std::int64_t{-1234567890123LL});
    const ExactInt b(std::uint64_t{987654321ULL});
    EXPECT_EQ((a + b) - b, a);
    EXPECT_EQ((a * b).sign(), -1);
    const auto product = a.abs() * b;
    const auto qr = ExactInt::divMod(product, b);
    EXPECT_EQ(qr.first, a.abs());
    EXPECT_TRUE(qr.second.isZero());
    EXPECT_EQ(gcd(ExactInt(std::uint64_t{84}), ExactInt(std::uint64_t{30})), ExactInt(std::uint64_t{6}));

    const ExactInt huge = ExactInt(std::uint64_t{1}).shiftLeftBits(257) + ExactInt(std::uint64_t{12345});
    const ExactInt divisor = ExactInt(std::uint64_t{1}).shiftLeftBits(131) + ExactInt(std::uint64_t{77});
    const auto hugeQr = ExactInt::divMod(huge * divisor, divisor);
    EXPECT_EQ(hugeQr.first, huge);
    EXPECT_TRUE(hugeQr.second.isZero());

    const std::array<double, 7> values{
        0.0, 1.0, -3.141592653589793, 1e12, 1e-12,
        1.0 + 1e-16, std::numeric_limits<double>::denorm_min()};
    for (double value : values) {
        ExactInt numerator;
        std::uint32_t shift = 0;
        EXPECT_TRUE(ExactInt::fromExactDouble(value, numerator, shift));
        const ExactInt denominator = ExactInt(std::uint64_t{1}).shiftLeftBits(shift);
        const double restored = ratioToDouble(numerator, denominator);
        EXPECT_EQ(restored, value);
    }
    ExactInt ignored; std::uint32_t ignoredShift = 0;
    EXPECT_FALSE(ExactInt::fromExactDouble(std::numeric_limits<double>::infinity(), ignored, ignoredShift));
}

TEST(ExactPoint, HomogeneousPredicatesAndPlaneIntersections) {
    const auto p0 = ExactPoint3H::fromDouble3({0.0, 0.0, 0.0});
    const auto p1 = ExactPoint3H::fromDouble3({1.0, 0.0, 0.0});
    const auto p2 = ExactPoint3H::fromDouble3({0.0, 1.0, 0.0});
    const auto p3 = ExactPoint3H::fromDouble3({0.0, 0.0, 1.0});
    EXPECT_EQ(orient3dH(p0, p1, p2, p3), ExactSign::Positive);
    EXPECT_EQ(orient2dH(p0, p1, p2, 2), ExactSign::Positive);

    const ExactPlane zHalf{ExactInt(std::int64_t{0}), ExactInt(std::int64_t{0}),
                           ExactInt(std::int64_t{1}), ExactInt(std::int64_t{-1})};
    ExactPoint3H hit;
    const auto low = ExactPoint3H::fromDouble3({0.25, 0.25, 0.0});
    const auto high = ExactPoint3H::fromDouble3({0.25, 0.25, 1.0});
    EXPECT_TRUE(intersectLinePlaneH(low, high, zHalf, hit));
    EXPECT_EQ(hit.toDouble3().z, 1.0);
    EXPECT_EQ(planeFromTriangle(p0, p1, p2).nz.sign(), 1);

    const ExactPlane xQuarter{ExactInt(std::int64_t{4}), ExactInt(std::int64_t{0}),
                              ExactInt(std::int64_t{0}), ExactInt(std::int64_t{-1})};
    const ExactPlane yQuarter{ExactInt(std::int64_t{0}), ExactInt(std::int64_t{4}),
                              ExactInt(std::int64_t{0}), ExactInt(std::int64_t{-1})};
    const ExactPlane zOne{ExactInt(std::int64_t{0}), ExactInt(std::int64_t{0}),
                           ExactInt(std::int64_t{1}), ExactInt(std::int64_t{-1})};
    ExactPoint3H tpi;
    EXPECT_TRUE(intersectThreePlanesH(xQuarter, yQuarter, zOne, tpi));
    EXPECT_TRUE(samePoint(hit, tpi));
    EXPECT_EQ(zHalf.nx * tpi.x + zHalf.ny * tpi.y + zHalf.nz * tpi.z + zHalf.d * tpi.w, ExactInt{});
}

TEST(ExactPoint, SegmentIntersectionLiftIsExact) {
    // Plane x + y + z = 1. The projected segments cross at (1/4, 1/4).
    const ExactPoint3H a0 = ExactPoint3H::fromDouble3({0.0, 0.0, 1.0});
    const ExactPoint3H a1 = ExactPoint3H::fromDouble3({0.5, 0.5, 0.0});
    const ExactPoint3H b0 = ExactPoint3H::fromDouble3({0.0, 0.5, 0.5});
    const ExactPoint3H b1 = ExactPoint3H::fromDouble3({0.5, 0.0, 0.5});
    const ExactPlane plane{ExactInt(std::int64_t{1}), ExactInt(std::int64_t{1}),
                           ExactInt(std::int64_t{1}), ExactInt(std::int64_t{-1})};
    ExactPoint3H hit;
    bool proper = false;
    EXPECT_TRUE(intersectSegments2dOnPlaneH(a0, a1, b0, b1, plane, 2, hit, &proper));
    EXPECT_TRUE(proper);
    EXPECT_EQ(hit.toDouble3().x, 0.25);
    EXPECT_EQ(hit.toDouble3().y, 0.25);
    EXPECT_EQ(plane.nx * hit.x + plane.ny * hit.y + plane.nz * hit.z + plane.d * hit.w,
              ExactInt{});
}

TEST(BooleanArrangement, DisjointCubesRemainUnchanged) {
    BMesh a, b;
    makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    makeCube(b, 3.0, 0.0, 0.0, 4.0, 1.0, 1.0);
    const auto arr = buildExactArrangement(a, b);
    EXPECT_TRUE(arr.ok) << arr.message;
    EXPECT_EQ(arr.stats.intersectingPairs, 0U);
    EXPECT_EQ(arr.stats.outputSubTrisA, 12U);
    EXPECT_EQ(arr.stats.outputSubTrisB, 12U);
    EXPECT_EQ(arr.stats.uniqueExactVerts, 16U);
    const auto audit = auditArrangement(arr, a, b);
    EXPECT_TRUE(audit.ok) << audit.message;
    EXPECT_EQ(audit.tJunctionsA, 0U);
    EXPECT_EQ(audit.tJunctionsB, 0U);
}

TEST(ExactPoint, OrientSymmetryAndPermutationParity) {
    const std::array<ExactPoint3H, 4> p{
        ExactPoint3H::fromDouble3({0.0, 0.0, 0.0}),
        ExactPoint3H::fromDouble3({1.0, 0.0, 0.0}),
        ExactPoint3H::fromDouble3({0.0, 1.0, 0.0}),
        ExactPoint3H::fromDouble3({0.0, 0.0, 1.0})};
    std::array<int, 4> permutation{0, 1, 2, 3};
    do {
        int inversions = 0;
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j)
                if (permutation[static_cast<std::size_t>(i)] > permutation[static_cast<std::size_t>(j)]) ++inversions;
        const ExactSign expected = (inversions % 2) ? ExactSign::Negative : ExactSign::Positive;
        EXPECT_EQ(orient3dH(p[permutation[0]], p[permutation[1]],
                            p[permutation[2]], p[permutation[3]]), expected);
    } while (std::next_permutation(permutation.begin(), permutation.end()));
    const glm::dvec3 d0(0.0, 0.0, 0.0), d1(1.0, 0.0, 0.0);
    const glm::dvec3 d2(0.0, 1.0, 0.0), d3(0.0, 0.0, 1.0);
    EXPECT_EQ(static_cast<int>(orient3dH(p[0], p[1], p[2], p[3])),
              static_cast<int>(exact::orient3d(d0, d1, d2, d3)));
    EXPECT_EQ(orient2dH(p[0], p[1], p[2], 2), ExactSign::Positive);
    EXPECT_EQ(orient2dH(p[0], p[2], p[1], 2), ExactSign::Negative);
}

TEST(ExactPoint, RatioToDoubleHandlesVeryWideOperands) {
    const ExactInt scale = ExactInt(std::uint64_t{1}).shiftLeftBits(2400);
    const ExactInt numerator = scale + scale.shiftRightBits(1);
    EXPECT_EQ(ratioToDouble(numerator, scale), 1.5);
    EXPECT_EQ(ratioToDouble(ExactInt(std::uint64_t{1}), ExactInt(std::uint64_t{3})), 1.0 / 3.0);
    EXPECT_TRUE(std::isinf(ratioToDouble(scale, ExactInt(std::uint64_t{1}))));
    EXPECT_EQ(ratioToDouble(ExactInt(std::uint64_t{1}), scale), 0.0);
}

TEST(ExactPoint, SegmentMembershipAndCoordinateOrderingAreExact) {
    const auto a = ExactPoint3H::fromDouble3({-2.0, 4.0, 8.0});
    const auto b = ExactPoint3H::fromDouble3({4.0, -2.0, 2.0});
    const auto mid = ExactPoint3H::fromDouble3({1.0, 1.0, 5.0});
    const auto outside = ExactPoint3H::fromDouble3({5.0, -3.0, 1.0});
    EXPECT_TRUE(pointOnSegment3dH(mid, a, b, true));
    EXPECT_FALSE(pointOnSegment3dH(a, a, b, true));
    EXPECT_FALSE(pointOnSegment3dH(outside, a, b, false));
    EXPECT_TRUE(compareCoord(a, b, 0) < 0);
    EXPECT_TRUE(lexCompare3d(a, b) < 0);
}

TEST(BooleanArrangement, OverlappingOffsetCubesConformingZeroTJunctions) {
    BMesh a, b;
    makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    makeCube(b, 0.5, 0.5, 0.5, 1.5, 1.5, 1.5);
    const auto arr = expectConforming(a, b);
    EXPECT_FALSE(arr.intersectionEdges.empty());
    const auto audit = auditArrangement(arr, a, b);
    EXPECT_NEAR(audit.areaAfterA, 6.0, 1e-9);
    EXPECT_NEAR(audit.areaAfterB, 6.0, 1e-9);
}

TEST(BooleanArrangement, CoplanarFlushCubesMatchOneToOne) {
    BMesh a, b;
    makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    makeCube(b, 1.0, 0.0, 0.0, 2.0, 1.0, 1.0);
    const auto arr = expectConforming(a, b);
    EXPECT_GE(arr.stats.matchingCoplanarPairs, 2U);
    for (const auto* tris : {&arr.subTrisA, &arr.subTrisB})
        for (const auto& t : *tris) {
            bool atX1 = true;
            for (auto id : t.exactVertIds) atX1 = atX1 && arr.doubleVerts[id].x == 1.0;
            EXPECT_EQ(t.coplanarWithOther, atX1);
        }
    EXPECT_NEAR(matchedAreaA(arr), 1.0, 1e-12);
}

TEST(BooleanArrangement, CoplanarNestedSquareSameNormalMatchesOneToOne) {
    for (const auto& offset : {glm::dvec2(0.5, 0.5), glm::dvec2(0.4, 0.6)}) {
        BMesh a, b;
        makeCube(a, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
        makeCube(b, offset.x, offset.y, 0.0, offset.x + 1.0, offset.y + 1.0, 1.0);
        const auto arr = expectConforming(a, b);
        EXPECT_GE(arr.stats.matchingCoplanarPairs, 2U);
        EXPECT_NEAR(matchedAreaA(arr), 1.0, 1e-9);
    }
}

TEST(BooleanArrangement, VertexTouchAndEdgeCrossProduceExactJunctions) {
    {
        BMesh a, b; // tetrahedron apex on the interior of the top face
        makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        addPolys(b, {{0.25, 0.625, 1.0}, {0.0, 0.25, 2.0}, {0.75, 0.25, 2.0}, {0.25, 1.0, 2.0}},
                 {{0, 2, 1}, {0, 3, 2}, {0, 1, 3}, {1, 2, 3}});
        const auto arr = expectConforming(a, b);
        EXPECT_TRUE(usesPoint(arr, arr.subTrisA, {0.25, 0.625, 1.0}));
    }
    {
        BMesh a, b; // box pierced by one vertical edge of the cube
        makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        makeCube(b, 0.5, 0.5, 0.25, 1.5, 1.5, 0.75);
        const auto arr = expectConforming(a, b);
        EXPECT_TRUE(usesPoint(arr, arr.subTrisA, {1.0, 1.0, 0.25}));
        EXPECT_TRUE(usesPoint(arr, arr.subTrisB, {1.0, 1.0, 0.75}));
    }
}

TEST(BooleanArrangement, ConcaveOrMultiSpikePiercingSameFace) {
    BMesh a, b;
    makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    makeCube(b, 0.125, 0.25, 0.5, 0.375, 0.75, 1.5);
    makeCube(b, 0.625, 0.25, 0.5, 0.875, 0.75, 1.5);
    const auto arr = expectConforming(a, b);
    for (const double x : {0.125, 0.375, 0.625, 0.875})
        for (const double y : {0.25, 0.75}) EXPECT_TRUE(usesPoint(arr, arr.subTrisA, {x, y, 1.0}));
}

TEST(BooleanArrangement, NearCoplanarRotatedCubeTinyAngle) {
    const double degree = std::acos(-1.0) / 180.0;
    for (const double angle : {15.0 * degree, 45.0 * degree, 1e-5})
        for (const int axis : {2, 0}) {
            BMesh a, b;
            makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            makeHexa(b, {0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}, rotation(axis, angle));
            const auto arr = expectConforming(a, b);
            EXPECT_GE(arr.stats.intersectingPairs, 1U);
        }
}

TEST(BooleanArrangement, PreservesMultiLayerUVAndWeights) {
    // Attributes are linear in position, so every interpolated corner is predictable.
    auto uv0 = [](const glm::dvec3& p) { return glm::dvec2(p.x + p.z, p.y + p.z); };
    auto uv1 = [](const glm::dvec3& p) { return glm::dvec2(0.25 * p.x, 0.5 * p.y - p.z); };
    auto weight = [](const glm::dvec3& p) { return static_cast<float>((p.x + p.y + p.z) / 6.0); };
    BMesh a, b;
    makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    makeCube(b, 0.5, 0.25, 0.375, 1.5, 1.25, 1.375);
    for (BMesh* mesh : {&a, &b}) {
        for (BMVert* v : mesh->vertices()) v->weights = {weight(v->co)};
        for (BMFace* f : mesh->faces()) {
            BMLoop* l = f->loop;
            for (std::uint32_t i = 0; i < f->degree; ++i, l = l->next) l->uv = {uv0(l->vert->co), uv1(l->vert->co)};
        }
    }
    const auto arr = expectConforming(a, b);
    EXPECT_TRUE(arr.stats.splitSourceTris > 0U);
    for (const auto* tris : {&arr.subTrisA, &arr.subTrisB})
        for (const auto& t : *tris) {
            EXPECT_EQ(t.uvPerLayer.size(), std::size_t{2});
            if (t.uvPerLayer.size() != 2) continue;
            for (std::size_t c = 0; c < 3; ++c) {
                const auto p = arr.doubleVerts[t.exactVertIds[c]];
                EXPECT_NEAR(t.uvPerLayer[0][c].x, uv0(p).x, 1e-6);
                EXPECT_NEAR(t.uvPerLayer[0][c].y, uv0(p).y, 1e-6);
                EXPECT_NEAR(t.uvPerLayer[1][c].x, uv1(p).x, 1e-6);
                EXPECT_NEAR(t.uvPerLayer[1][c].y, uv1(p).y, 1e-6);
                EXPECT_NEAR(t.weights[c], weight(p), 1e-6);
                EXPECT_TRUE(t.weights[c] >= 0.0F && t.weights[c] <= 1.0F);
            }
        }
}

TEST(BooleanArrangement, DeterministicStress20Pairs) {
    std::mt19937 rng(20261229U); // fixed seed; raw mt19937 output is portable
    auto unit = [&rng] { return static_cast<double>(rng()) / 4294967296.0; };
    auto shift = [&unit] {
        const double x = unit(), y = unit(), z = unit();
        return glm::dvec3(x - 0.5, y - 0.5, z - 0.5);
    };
    const Transform same = [](const glm::dvec3& p) { return p; };
    std::uint32_t maxBits = 0;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) {
        BMesh a, b;
        makeCube(a, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
        const glm::dvec3 d = shift();
        if (i < 4) { // offsets
            makeHexa(b, d, d + glm::dvec3(1.0, 1.0, 1.0), same);
        } else if (i < 8) { // tilted rotations
            const Transform r0 = rotation(i % 3, unit()), r1 = rotation((i + 1) % 3, unit());
            makeHexa(b, {0.1, 0.0, 0.0}, {1.1, 0.9, 1.0}, [&](const glm::dvec3& p) { return r1(r0(p)); });
        } else if (i < 11) { // thin slabs
            const double z = unit() * 0.8 + 0.1;
            makeHexa(b, {-0.25, 0.2, z}, {1.25, 0.7, z + 1e-4}, rotation(2, unit()));
        } else if (i < 14) { // octahedra
            const glm::dvec3 c = d + glm::dvec3(0.5, 0.5, 0.5);
            const double r = 0.6 + 0.3 * unit();
            addPolys(b, {c + glm::dvec3(r, 0, 0), c - glm::dvec3(r, 0, 0), c + glm::dvec3(0, r, 0),
                         c - glm::dvec3(0, r, 0), c + glm::dvec3(0, 0, r), c - glm::dvec3(0, 0, r)},
                     {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}});
        } else if (i < 17) { // triangular prisms
            const double z = d.z + 0.3;
            addPolys(b, {{d.x, d.y, z}, {d.x + 1.3, d.y + 0.2, z}, {d.x + 0.4, d.y + 1.1, z},
                         {d.x, d.y, z + 1.0}, {d.x + 1.3, d.y + 0.2, z + 1.0}, {d.x + 0.4, d.y + 1.1, z + 1.0}},
                     {{0, 2, 1}, {3, 4, 5}, {0, 1, 4, 3}, {1, 2, 5, 4}, {2, 0, 3, 5}});
        } else { // shifted coplanar boxes
            const double s = 0.25 * (i - 16);
            makeHexa(b, {s, 0.5 - s / 2, 0.0}, {s + 0.5, 1.5 - s / 2, 1.0}, same);
        }
        const auto arr = expectConforming(a, b);
        maxBits = std::max(maxBits, arr.stats.maxBitWidth);
        EXPECT_TRUE(arr.stats.intersectingPairs > 0U) << "pair " << i;
        const auto again = buildExactArrangement(a, b);
        EXPECT_TRUE(again.intersectionEdges == arr.intersectionEdges);
        EXPECT_EQ(again.subTrisA.size(), arr.subTrisA.size());
        for (std::size_t k = 0; k < std::min(again.subTrisA.size(), arr.subTrisA.size()); ++k)
            EXPECT_TRUE(again.subTrisA[k].exactVertIds == arr.subTrisA[k].exactVertIds);
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    std::cout << "[stress] pairs=20 maxBitWidth=" << maxBits << " ms=" << ms << '\n';
}
