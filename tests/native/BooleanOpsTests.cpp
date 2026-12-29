#include "aether/geometry/BooleanOps.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/geometry/LoopCutBridgeSpinOps.hpp"
#include "aether/geometry/ModelingOps.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <random>
#include <span>
#include <vector>

using namespace aether::geometry;

namespace {

using Transform = std::function<glm::dvec3(const glm::dvec3&)>;
using Op = BooleanOperation;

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

const Transform kIdentity = [](const glm::dvec3& p) { return p; };

void makeBox(BMesh& mesh, glm::dvec3 lo, glm::dvec3 hi, const Transform& t = kIdentity) {
    addPolys(mesh, {t({lo.x, lo.y, lo.z}), t({hi.x, lo.y, lo.z}), t({hi.x, hi.y, lo.z}), t({lo.x, hi.y, lo.z}),
                    t({lo.x, lo.y, hi.z}), t({hi.x, lo.y, hi.z}), t({hi.x, hi.y, hi.z}), t({lo.x, hi.y, hi.z})},
             {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {3, 7, 6, 2}, {0, 4, 7, 3}, {1, 2, 6, 5}});
}

void makeOctahedron(BMesh& mesh, glm::dvec3 c, double r) {
    addPolys(mesh, {{c.x + r, c.y, c.z}, {c.x - r, c.y, c.z}, {c.x, c.y + r, c.z},
                    {c.x, c.y - r, c.z}, {c.x, c.y, c.z + r}, {c.x, c.y, c.z - r}},
             {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}});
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

// Uses the kernel's own triangulation: bevel quads are not planar, so the
// enclosed volume depends on which diagonal is taken.
double volume(const BMesh& mesh) {
    double six = 0.0;
    for (const BMFace* f : mesh.faces()) {
        std::vector<std::array<BMVert*, 3>> tris;
        EXPECT_TRUE(triangulateFaceEarClip(*f, tris));
        for (const auto& t : tris) six += glm::dot(t[0]->co, glm::cross(t[1]->co, t[2]->co));
    }
    return six / 6.0;
}

long euler(const BMesh& mesh) {
    return static_cast<long>(mesh.vertices().size()) - static_cast<long>(mesh.edges().size()) +
           static_cast<long>(mesh.faces().size());
}

void expectSolid(const BMesh& mesh) {
    const TopologyReport r = mesh.validateTopology();
    EXPECT_TRUE(r.is_valid);
    EXPECT_EQ(r.winding_conflicts, 0U);
    EXPECT_EQ(r.boundary_edges, 0U);
    EXPECT_EQ(r.non_manifold_edges, 0U);
    EXPECT_EQ(r.wire_edges, 0U);
    EXPECT_EQ(r.degenerate_edges, 0U);
    EXPECT_EQ(r.degenerate_faces, 0U);
    GpuMeshCache cache;
    cache.sync(mesh);
    std::size_t expected = 0;
    for (const BMFace* f : mesh.faces()) expected += 3U * (f->degree - 2U);
    EXPECT_EQ(cache.indices().size(), expected);
    for (const GPUVertex& v : cache.vertices())
        EXPECT_TRUE(std::isfinite(v.position.x) && std::isfinite(v.position.y) && std::isfinite(v.position.z) &&
                    std::isfinite(v.normal.x) && std::isfinite(v.normal.y) && std::isfinite(v.normal.z));
}

// Runs one operation and checks solidity; returns the volume (0 for empty).
double run(const BMesh& a, const BMesh& b, Op op, long expectedEuler = 1000) {
    const BooleanResult r = computeBoolean(a, b, op);
    EXPECT_TRUE(r.ok) << r.message;
    if (!r.ok || r.isEmpty) return 0.0;
    expectSolid(r.mesh);
    if (expectedEuler != 1000) { EXPECT_EQ(euler(r.mesh), expectedEuler); }
    EXPECT_EQ(r.stats.outputFaces, static_cast<std::uint32_t>(r.mesh.faces().size()));
    return volume(r.mesh);
}

void expectEmpty(const BMesh& a, const BMesh& b, Op op) {
    const BooleanResult r = computeBoolean(a, b, op);
    EXPECT_TRUE(r.ok) << r.message;
    EXPECT_TRUE(r.isEmpty);
    EXPECT_EQ(r.mesh.faces().size(), std::size_t{0});
}

void expectInclusionExclusion(const BMesh& a, const BMesh& b) {
    const double u = run(a, b, Op::Union);
    const double i = run(a, b, Op::Intersection);
    const double d = run(a, b, Op::Difference);
    EXPECT_NEAR(u + i, volume(a) + volume(b), 1e-4);
    EXPECT_NEAR(d + i, volume(a), 1e-4);
}

glm::dvec2 uvA(const glm::dvec3& p) { return glm::dvec2(p.x + p.z, p.y + p.z); }
glm::dvec2 uvB(const glm::dvec3& p) { return glm::dvec2(0.25 * p.x, 0.5 * p.y - p.z); }
float weightAt(const glm::dvec3& p) { return static_cast<float>((p.x + p.y + p.z) / 6.0); }

void paint(BMesh& mesh) {
    for (BMVert* v : mesh.vertices()) v->weights = {weightAt(v->co)};
    for (BMFace* f : mesh.faces()) {
        BMLoop* l = f->loop;
        for (std::uint32_t i = 0; i < f->degree; ++i, l = l->next) l->uv = {uvA(l->vert->co), uvB(l->vert->co)};
    }
}

struct Snapshot {
    std::vector<VertHandle> verts;
    std::vector<EdgeHandle> edges;
    std::vector<FaceHandle> faces;
    std::uint64_t revision = 0;
};

Snapshot snapshot(const BMesh& mesh) {
    Snapshot s;
    for (const BMVert* v : mesh.vertices()) s.verts.push_back(mesh.handle(v));
    for (const BMEdge* e : mesh.edges()) s.edges.push_back(mesh.handle(e));
    for (const BMFace* f : mesh.faces()) s.faces.push_back(mesh.handle(f));
    s.revision = mesh.revision();
    return s;
}

template <class H>
bool sameHandles(const std::vector<H>& a, const std::vector<H>& b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](const H& x, const H& y) {
        return x.index == y.index && x.generation == y.generation;
    });
}

void expectRejected(BMesh& target, const BMesh& operand, Op op) {
    const Snapshot before = snapshot(target);
    const BooleanInPlaceResult r = applyBooleanInPlace(target, operand, op);
    EXPECT_FALSE(r.ok);
    EXPECT_FALSE(r.message.empty());
    const Snapshot after = snapshot(target);
    EXPECT_TRUE(sameHandles(before.verts, after.verts));
    EXPECT_TRUE(sameHandles(before.edges, after.edges));
    EXPECT_TRUE(sameHandles(before.faces, after.faces));
    EXPECT_EQ(before.revision, after.revision);
    const BooleanResult pure = computeBoolean(target, operand, op);
    EXPECT_FALSE(pure.ok);
    EXPECT_EQ(pure.mesh.faces().size(), std::size_t{0});
}

} // namespace

TEST(Boolean, OverlappingCubesUnionDifferenceIntersectionVolumes) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeBox(b, {0.5, 0.5, 0.5}, {1.5, 1.5, 1.5});
    EXPECT_NEAR(run(a, b, Op::Union, 2), 1.875, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Intersection, 2), 0.125, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Difference, 2), 0.875, 1e-5);
    EXPECT_NEAR(run(b, a, Op::Difference, 2), 0.875, 1e-5);
}

TEST(Boolean, DisjointCubesAllOperations) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeBox(b, {3, 0, 0}, {4, 1, 1});
    EXPECT_NEAR(run(a, b, Op::Union, 4), 2.0, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Difference, 2), 1.0, 1e-5);
    expectEmpty(a, b, Op::Intersection);
    BooleanOptions strict;
    strict.allowEmptyResult = false;
    const BooleanResult r = computeBoolean(a, b, Op::Intersection, strict);
    EXPECT_FALSE(r.ok);
    EXPECT_TRUE(r.isEmpty);
}

TEST(Boolean, NestedCubeHollowShellAndContainment) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {2, 2, 2});
    makeBox(b, {0.5, 0.5, 0.5}, {1.5, 1.5, 1.5});
    EXPECT_NEAR(run(a, b, Op::Union, 2), 8.0, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Intersection, 2), 1.0, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Difference, 4), 7.0, 1e-5);
    expectEmpty(b, a, Op::Difference);
}

TEST(Boolean, CoplanarFlushCubesTouchAtFace) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeBox(b, {1, 0, 0}, {2, 1, 1});
    EXPECT_NEAR(run(a, b, Op::Union, 2), 2.0, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Difference, 2), 1.0, 1e-5);
    expectEmpty(a, b, Op::Intersection);
}

TEST(Boolean, CoplanarNestedPocketSameNormal) {
    const std::array<std::array<glm::dvec3, 2>, 2> pockets{{
        {glm::dvec3(0.5, 0.5, 0.0), glm::dvec3(1.5, 1.5, 1.0)},
        {glm::dvec3(0.4, 0.6, 0.0), glm::dvec3(1.4, 1.6, 1.0)}}};
    for (const auto& pocket : pockets) {
        BMesh a, b;
        makeBox(a, {0, 0, 0}, {2, 2, 2});
        makeBox(b, pocket[0], pocket[1]);
        EXPECT_NEAR(run(a, b, Op::Union, 2), 8.0, 1e-5);
        EXPECT_NEAR(run(a, b, Op::Intersection, 2), 1.0, 1e-5);
        EXPECT_NEAR(run(a, b, Op::Difference, 2), 7.0, 1e-5);
        EXPECT_TRUE(computeBoolean(a, b, Op::Difference).stats.keptFromB > 0U);
    }
}

TEST(Boolean, IdenticalCubesSelfCancel) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeBox(b, {0, 0, 0}, {1, 1, 1});
    EXPECT_NEAR(run(a, b, Op::Union, 2), 1.0, 1e-5);
    EXPECT_NEAR(run(a, b, Op::Intersection, 2), 1.0, 1e-5);
    expectEmpty(a, b, Op::Difference);
}

TEST(Boolean, ThroughHoleCubeProducesGenusOneTorusTopology) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {2, 2, 2});
    makeBox(b, {0.5, 0.5, -1.0}, {1.5, 1.5, 3.0});
    EXPECT_NEAR(run(a, b, Op::Difference, 0), 6.0, 1e-5);
}

TEST(Boolean, RotatedCubeAndOctahedronInclusionExclusion) {
    const double degree = std::acos(-1.0) / 180.0;
    for (const double angle : {15.0 * degree, 45.0 * degree})
        for (const int axis : {0, 2}) {
            BMesh a, b;
            makeBox(a, {0, 0, 0}, {1, 1, 1});
            makeBox(b, {0, 0, 0}, {1, 1, 1}, rotation(axis, angle));
            expectInclusionExclusion(a, b);
        }
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeOctahedron(b, {0.9, 0.8, 0.7}, 0.6);
    expectInclusionExclusion(a, b);
}

TEST(Boolean, PreservesMultiLayerUVWeightsAndGpuCache) {
    BMesh a, b;
    makeBox(a, {0, 0, 0}, {1, 1, 1});
    makeBox(b, {0.5, 0.25, 0.375}, {1.5, 1.25, 1.375});
    paint(a);
    paint(b);
    for (const Op op : {Op::Union, Op::Difference}) {
        const BooleanResult r = computeBoolean(a, b, op);
        EXPECT_TRUE(r.ok) << r.message;
        if (!r.ok) return;
        EXPECT_TRUE(r.stats.keptFromB > 0U);
        // Attributes are linear in position, so a wrong corner swap shows up here.
        for (const BMFace* f : r.mesh.faces()) {
            const BMLoop* l = f->loop;
            for (std::uint32_t i = 0; i < f->degree; ++i, l = l->next) {
                const glm::dvec3 p = l->vert->co;
                EXPECT_EQ(l->uv.size(), std::size_t{2});
                if (l->uv.size() != 2) return;
                EXPECT_NEAR(l->uv[0].x, uvA(p).x, 1e-5);
                EXPECT_NEAR(l->uv[0].y, uvA(p).y, 1e-5);
                EXPECT_NEAR(l->uv[1].x, uvB(p).x, 1e-5);
                EXPECT_NEAR(l->uv[1].y, uvB(p).y, 1e-5);
                EXPECT_EQ(l->vert->weights.size(), std::size_t{1});
                if (l->vert->weights.size() != 1) return;
                EXPECT_NEAR(l->vert->weights[0], weightAt(p), 1e-5);
                EXPECT_TRUE(l->vert->weights[0] >= 0.0F && l->vert->weights[0] <= 1.0F);
            }
        }
        GpuMeshCache incremental;
        DirtyMeshCache full;
        incremental.sync(r.mesh);
        const GPUIndexedMesh& reference = full.update(r.mesh);
        EXPECT_TRUE(incremental.indices() == reference.indices);
        EXPECT_EQ(incremental.vertices().size(), reference.vertices.size());
        if (incremental.vertices().size() == reference.vertices.size()) {
            EXPECT_EQ(std::memcmp(incremental.vertices().data(), reference.vertices.data(),
                                  reference.vertices.size() * sizeof(GPUVertex)), 0);
        }
    }
}

TEST(Boolean, ApplyInPlaceTransactionalAndRejectsInvalidInputs) {
    BMesh target, operand;
    makeBox(target, {0, 0, 0}, {1, 1, 1});
    makeBox(operand, {0.5, 0.5, 0.5}, {1.5, 1.5, 1.5});
    paint(target);
    const std::uint64_t before = target.revision();
    const BooleanInPlaceResult applied = applyBooleanInPlace(target, operand, Op::Difference);
    EXPECT_TRUE(applied.ok) << applied.message;
    EXPECT_TRUE(target.revision() > before);
    EXPECT_NEAR(volume(target), 0.875, 1e-5);
    EXPECT_EQ(static_cast<std::uint32_t>(target.faces().size()), applied.stats.outputFaces);
    expectSolid(target);

    BMesh cube;
    makeBox(cube, {0, 0, 0}, {1, 1, 1});

    BMesh sheet;
    addPolys(sheet, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, {{0, 1, 2, 3}});
    expectRejected(sheet, cube, Op::Union);

    BMesh fin;
    addPolys(fin, {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, -1, 0}},
             {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}, {0, 1, 4}});
    expectRejected(fin, cube, Op::Union);

    BMesh inverted;
    addPolys(inverted, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}},
             {{1, 2, 3, 0}, {7, 6, 5, 4}, {4, 5, 1, 0}, {2, 6, 7, 3}, {3, 7, 4, 0}, {5, 6, 2, 1}});
    EXPECT_TRUE(volume(inverted) < 0.0);
    expectRejected(inverted, cube, Op::Union);

    BMesh edgeTouch, vertexTouch;
    makeBox(edgeTouch, {1, 1, 0}, {2, 2, 1});
    makeBox(vertexTouch, {1, 1, 1}, {2, 2, 2});
    expectRejected(cube, edgeTouch, Op::Union);
    expectRejected(cube, vertexTouch, Op::Union);

    BMesh emptied, cover;
    makeBox(emptied, {0.25, 0.25, 0.25}, {0.75, 0.75, 0.75});
    makeBox(cover, {0, 0, 0}, {1, 1, 1});
    const BooleanInPlaceResult gone = applyBooleanInPlace(emptied, cover, Op::Difference);
    EXPECT_TRUE(gone.ok) << gone.message;
    EXPECT_TRUE(gone.isEmpty);
    EXPECT_EQ(emptied.vertices().size(), std::size_t{0});
    EXPECT_EQ(emptied.faces().size(), std::size_t{0});
}

TEST(Boolean, ChainedModelingAndBooleanPipeline) {
    const double pi = std::acos(-1.0);
    BMesh torus;
    addPolys(torus, {{1.5, 0.0, -0.25}, {2.5, 0.0, -0.25}, {2.5, 0.0, 0.25}, {1.5, 0.0, 0.25}}, {{0, 1, 2, 3}});
    ModelingOps::SpinSelection selection;
    selection.faces.push_back(torus.handle(torus.faces().front()));
    ModelingOps::SpinOptions spin;
    spin.steps = 16;
    spin.angleRadians = static_cast<float>(2.0 * pi);
    const auto spun = ModelingOps::spinGeometry(torus, selection, spin);
    EXPECT_TRUE(spun.ok) << spun.message;
    if (!spun.ok) return;

    BMesh beveled;
    makeBox(beveled, {1.6, -0.45, -0.4}, {2.4, 0.35, 0.4});
    std::vector<EdgeHandle> edges;
    for (const BMEdge* e : beveled.edges()) edges.push_back(beveled.handle(e));
    BevelOptions bevel;
    bevel.width = 0.1;
    bevel.segments = 2;
    const BevelResult b = bevelEdges(beveled, edges, bevel);
    EXPECT_TRUE(b.ok()) << b.message;
    if (!b.ok()) return;

    BMesh cutter;
    makeBox(cutter, {-2.3, -0.35, -0.6}, {-1.2, 0.45, 0.6});

    const BooleanResult cut = computeBoolean(torus, cutter, Op::Difference);
    EXPECT_TRUE(cut.ok) << cut.message;
    if (!cut.ok) return;
    expectSolid(cut.mesh);
    const double common = run(torus, cutter, Op::Intersection);
    EXPECT_NEAR(volume(cut.mesh) + common, volume(torus), 1e-4);

    const BooleanResult joined = computeBoolean(cut.mesh, beveled, Op::Union);
    EXPECT_TRUE(joined.ok) << joined.message;
    if (!joined.ok) return;
    expectSolid(joined.mesh);
    const double overlap = run(cut.mesh, beveled, Op::Intersection);
    EXPECT_NEAR(volume(joined.mesh) + overlap, volume(cut.mesh) + volume(beveled), 1e-4);
    expectInclusionExclusion(beveled, cut.mesh);
}

TEST(Boolean, DeterministicStress15PairsAllThreeOps) {
    std::mt19937 rng(20261229U);
    auto unit = [&rng] { return static_cast<double>(rng()) / 4294967296.0; };
    int executed = 0;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 15; ++i) {
        BMesh a, b;
        makeBox(a, {0, 0, 0}, {1, 1, 1});
        const double x = unit(), y = unit(), z = unit();
        const glm::dvec3 d(x - 0.5, y - 0.5, z - 0.5);
        if (i < 3) { // offsets
            makeBox(b, d, d + glm::dvec3(1, 1, 1));
        } else if (i < 6) { // tilted rotations
            const double first = unit(), second = unit();
            const Transform r0 = rotation(i % 3, first), r1 = rotation((i + 1) % 3, second);
            makeBox(b, {0.1, 0.0, 0.0}, {1.1, 0.9, 1.0}, [&](const glm::dvec3& p) { return r1(r0(p)); });
        } else if (i < 8) { // thin slabs
            const double h = unit() * 0.8 + 0.1;
            const double angle = unit();
            makeBox(b, {-0.25, 0.2, h}, {1.25, 0.7, h + 1e-3}, rotation(2, angle));
        } else if (i < 10) { // octahedra
            makeOctahedron(b, d + glm::dvec3(0.5, 0.5, 0.5), 0.6 + 0.3 * unit());
        } else if (i < 12) { // triangular prisms
            const double h = d.z + 0.3;
            addPolys(b, {{d.x, d.y, h}, {d.x + 1.3, d.y + 0.2, h}, {d.x + 0.4, d.y + 1.1, h},
                         {d.x, d.y, h + 1.0}, {d.x + 1.3, d.y + 0.2, h + 1.0}, {d.x + 0.4, d.y + 1.1, h + 1.0}},
                     {{0, 2, 1}, {3, 4, 5}, {0, 1, 4, 3}, {1, 2, 5, 4}, {2, 0, 3, 5}});
        } else { // shifted coplanar boxes
            const double s = 0.25 * (i - 11);
            makeBox(b, {s, 0.5 - s / 2, 0.0}, {s + 0.5, 1.5 - s / 2, 1.0});
        }
        expectInclusionExclusion(a, b);
        executed += 3;
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    EXPECT_EQ(executed, 45);
    std::cout << "[boolean-stress] pairs=15 operations=" << executed << " ms=" << ms << '\n';
}
