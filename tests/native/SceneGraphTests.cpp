#include "aether/geometry/BooleanArrangement.hpp"
#include "aether/geometry/BooleanOps.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/SceneGraph.hpp"
#include "aether/scene/Transform.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

using namespace aether::geometry;
using namespace aether::scene;

namespace {

void makeBox(BMesh& mesh, double x0, double y0, double z0,
             double x1, double y1, double z1) {
    std::array<BMVert*, 8> vertices{
        mesh.addVertex({x0, y0, z0}), mesh.addVertex({x1, y0, z0}),
        mesh.addVertex({x1, y1, z0}), mesh.addVertex({x0, y1, z0}),
        mesh.addVertex({x0, y0, z1}), mesh.addVertex({x1, y0, z1}),
        mesh.addVertex({x1, y1, z1}), mesh.addVertex({x0, y1, z1})};
    const std::array<std::array<int, 4>, 6> faces{{
        {{0, 3, 2, 1}}, {{4, 5, 6, 7}}, {{0, 1, 5, 4}},
        {{3, 7, 6, 2}}, {{0, 4, 7, 3}}, {{1, 2, 6, 5}}}};
    for (const auto& faceIndices : faces) {
        const std::array<BMVert*, 4> face{
            vertices[static_cast<std::size_t>(faceIndices[0])],
            vertices[static_cast<std::size_t>(faceIndices[1])],
            vertices[static_cast<std::size_t>(faceIndices[2])],
            vertices[static_cast<std::size_t>(faceIndices[3])]};
        (void)mesh.addFace(std::span<BMVert* const>(face.data(), face.size()));
    }
}

BMesh makeBoxMesh(double x0 = -1.0, double y0 = -1.0, double z0 = -1.0,
                  double x1 = 1.0, double y1 = 1.0, double z1 = 1.0) {
    BMesh mesh;
    makeBox(mesh, x0, y0, z0, x1, y1, z1);
    return mesh;
}

double meshVolume(const BMesh& mesh) {
    double sixTimesVolume = 0.0;
    for (const BMFace* face : mesh.faces()) {
        std::vector<std::array<BMVert*, 3>> triangles;
        if (!triangulateFaceEarClip(*face, triangles)) return -1.0;
        for (const auto& triangle : triangles)
            sixTimesVolume += glm::dot(triangle[0]->co, glm::cross(triangle[1]->co, triangle[2]->co));
    }
    return std::abs(sixTimesVolume / 6.0);
}

void makeTessellatedBox(BMesh& mesh, int subdivisions, glm::dvec3 offset) {
    using Key = std::array<int, 3>;
    std::map<Key, BMVert*> sharedVertices;
    auto vertex = [&](Key point) {
        const auto found = sharedVertices.find(point);
        if (found != sharedVertices.end()) return found->second;
        BMVert* created = mesh.addVertex({
            static_cast<double>(point[0]) / subdivisions + offset.x,
            static_cast<double>(point[1]) / subdivisions + offset.y,
            static_cast<double>(point[2]) / subdivisions + offset.z});
        sharedVertices.emplace(point, created);
        return created;
    };
    struct Side { Key origin; Key u; Key v; };
    const std::array<Side, 6> sides{{
        {{{subdivisions, -subdivisions, -subdivisions}}, {{0, 2, 0}}, {{0, 0, 2}}},
        {{{-subdivisions, -subdivisions, -subdivisions}}, {{0, 0, 2}}, {{0, 2, 0}}},
        {{{-subdivisions, subdivisions, -subdivisions}}, {{0, 0, 2}}, {{2, 0, 0}}},
        {{{-subdivisions, -subdivisions, -subdivisions}}, {{2, 0, 0}}, {{0, 0, 2}}},
        {{{-subdivisions, -subdivisions, subdivisions}}, {{2, 0, 0}}, {{0, 2, 0}}},
        {{{-subdivisions, -subdivisions, -subdivisions}}, {{0, 2, 0}}, {{2, 0, 0}}}}};
    for (const Side& side : sides) {
        for (int i = 0; i < subdivisions; ++i) {
            for (int j = 0; j < subdivisions; ++j) {
                auto pointAt = [&](int u, int v) {
                    return Key{side.origin[0] + u * side.u[0] + v * side.v[0],
                               side.origin[1] + u * side.u[1] + v * side.v[1],
                               side.origin[2] + u * side.u[2] + v * side.v[2]};
                };
                const Key p00 = pointAt(i, j);
                const Key p10 = pointAt(i + 1, j);
                const Key p11 = pointAt(i + 1, j + 1);
                const Key p01 = pointAt(i, j + 1);
                const std::array<BMVert*, 4> face{
                    vertex(p00), vertex(p10), vertex(p11), vertex(p01)};
                (void)mesh.addFace(std::span<BMVert* const>(face.data(), face.size()));
            }
        }
    }
}

bool nearVec3(glm::vec3 a, glm::vec3 b, float epsilon = 1.0e-4f) {
    return std::abs(a.x - b.x) <= epsilon && std::abs(a.y - b.y) <= epsilon &&
           std::abs(a.z - b.z) <= epsilon;
}

}  // namespace

TEST(BMeshLifecycle, MoveAndClonePreserveAllTopologyUVsAndRevisions) {
    static_assert(std::is_move_constructible_v<BMesh> && std::is_move_assignable_v<BMesh>);
    BMesh source = makeBoxMesh();
    for (std::size_t i = 0; i < source.vertices().size(); ++i)
        source.vertices()[i]->weights = {static_cast<float>(i) * 0.25f, 1.0f - static_cast<float>(i) * 0.1f};
    for (std::size_t i = 0; i < source.edges().size(); ++i) {
        BMEdge* edge = source.edges()[i];
        edge->seam = (i % 2U) == 0U;
        edge->crease = static_cast<float>(i) * 0.1f;
        edge->bevelWeight = static_cast<float>(i) * 0.05f;
    }
    for (BMFace* face : source.faces()) {
        BMLoop* loop = face->loop;
        for (std::uint32_t corner = 0; corner < face->degree; ++corner) {
            loop->uv = {{static_cast<double>(face->id), static_cast<double>(corner)},
                        {static_cast<double>(corner) * 0.1, static_cast<double>(face->id) * 0.2}};
            loop = loop->next;
        }
    }
    const std::uint64_t sourceRevision = source.revision();
    const std::uint64_t sourceTopologyRevision = source.topologyRevision();
    BMesh clone = source.clone();
    EXPECT_EQ(clone.vertices().size(), source.vertices().size());
    EXPECT_EQ(clone.edges().size(), source.edges().size());
    EXPECT_EQ(clone.faces().size(), source.faces().size());
    EXPECT_EQ(clone.revision(), sourceRevision);
    EXPECT_EQ(clone.topologyRevision(), sourceTopologyRevision);
    for (std::size_t i = 0; i < source.vertices().size(); ++i) {
        EXPECT_NEAR(clone.vertices()[i]->co.x, source.vertices()[i]->co.x, 1.0e-12);
        EXPECT_EQ(clone.vertices()[i]->weights.size(), source.vertices()[i]->weights.size());
        EXPECT_NEAR(clone.vertices()[i]->weights[0], source.vertices()[i]->weights[0], 1.0e-6f);
    }
    for (std::size_t i = 0; i < source.edges().size(); ++i) {
        EXPECT_EQ(clone.edges()[i]->seam, source.edges()[i]->seam);
        EXPECT_NEAR(clone.edges()[i]->crease, source.edges()[i]->crease, 1.0e-6f);
        EXPECT_NEAR(clone.edges()[i]->bevelWeight, source.edges()[i]->bevelWeight, 1.0e-6f);
    }
    for (std::size_t i = 0; i < source.faces().size(); ++i) {
        const BMFace* a = source.faces()[i];
        const BMFace* b = clone.faces()[i];
        EXPECT_EQ(a->degree, b->degree);
        const BMLoop* la = a->loop;
        const BMLoop* lb = b->loop;
        for (std::uint32_t corner = 0; corner < a->degree; ++corner) {
            EXPECT_EQ(la->uv.size(), lb->uv.size());
            EXPECT_NEAR(la->uv[1].x, lb->uv[1].x, 1.0e-12);
            la = la->next;
            lb = lb->next;
        }
    }
    const double oldCloneX = clone.vertices()[0]->co.x;
    source.setVertex(*source.vertices()[0], {source.vertices()[0]->co.x + 7.0, 0.0, 0.0});
    EXPECT_NEAR(clone.vertices()[0]->co.x, oldCloneX, 1.0e-12);
    BMesh moved = std::move(clone);
    EXPECT_EQ(moved.faces().size(), source.faces().size());
    EXPECT_TRUE(moved.validateTopology().is_valid);
    BMesh assigned;
    assigned = std::move(moved);
    EXPECT_EQ(assigned.edges().size(), source.edges().size());
    EXPECT_TRUE(assigned.validateTopology().is_valid);
}

TEST(BooleanResult, IsMovableAndRetainsValidMesh) {
    static_assert(std::is_move_constructible_v<BooleanResult> && std::is_move_assignable_v<BooleanResult>);
    BMesh a = makeBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    BMesh b;
    makeBox(b, 0.5, 0.0, 0.0, 1.5, 1.0, 1.0);
    BooleanResult result = computeBoolean(a, b, BooleanOperation::Difference);
    EXPECT_TRUE(result.ok) << result.message;
    if (!result.ok) return;
    BooleanResult moved = std::move(result);
    EXPECT_TRUE(moved.mesh.validate(true).valid);
    EXPECT_NEAR(meshVolume(moved.mesh), 0.5, 1.0e-5);
    Scene scene;
    const NodeHandle meshNode = scene.createMeshNode("boolean-output", std::move(moved.mesh));
    EXPECT_TRUE(meshNode.valid());
    EXPECT_TRUE(scene.getNode(meshNode) != nullptr);
    EXPECT_TRUE(scene.getNode(meshNode)->baseMesh->validate(true).valid);
}

TEST(BooleanArrangement, BvhBroadPhaseReducesCandidatesOnHighPolyMeshes) {
    BMesh a;
    BMesh b;
    makeTessellatedBox(a, 5, {0.0, 0.0, 0.0});
    makeTessellatedBox(b, 5, {0.23, 0.11, 0.17});
    const ArrangementResult arrangement = buildExactArrangement(a, b);
    EXPECT_TRUE(arrangement.ok) << arrangement.message;
    if (!arrangement.ok) return;
    const ArrangementAudit audit = auditArrangement(arrangement, a, b);
    EXPECT_TRUE(audit.ok) << audit.message;
    const std::uint64_t quadraticPairs =
        static_cast<std::uint64_t>(arrangement.stats.inputTrisA) * arrangement.stats.inputTrisB;
    EXPECT_TRUE(static_cast<std::uint64_t>(arrangement.stats.candidatePairs) * 5U < quadraticPairs);
    std::cout << "[bvh-stats] inputA=" << arrangement.stats.inputTrisA << " inputB=" << arrangement.stats.inputTrisB
              << " candidatePairs=" << arrangement.stats.candidatePairs
              << " quadraticPairs=" << quadraticPairs << '\n';
    BooleanResult difference = computeBoolean(a, b, BooleanOperation::Difference);
    EXPECT_TRUE(difference.ok) << difference.message;
   if (difference.ok) {
        EXPECT_TRUE(difference.mesh.validate(true).valid);
    }
}

TEST(Transform, QuatCompositionAxisAngleEulerAndSlerp) {
TEST(Transform, QuatCompositionAxisAngleEulerAndSlerp) {
    const float halfPi = 1.5707963267948966f;
    const Quat qx = Quat::fromAxisAngle({1.0f, 0.0f, 0.0f}, halfPi);
    const glm::vec3 rotated = qx.rotateVec({0.0f, 1.0f, 0.0f});
    EXPECT_NEAR(rotated.y, 0.0f, 1.0e-5f);
    EXPECT_NEAR(rotated.z, 1.0f, 1.0e-5f);
    const Quat qz = Quat::fromAxisAngle({0.0f, 0.0f, 1.0f}, halfPi);
    const glm::vec3 matrixRotated = mat4TransformVector(qz.toMat4(), {1.0f, 0.0f, 0.0f});
    EXPECT_TRUE(nearVec3(qz.rotateVec({1.0f, 0.0f, 0.0f}), matrixRotated));
    const Quat euler = Quat::fromEulerXYZ({0.31f, -0.42f, 0.73f});
    const glm::vec3 eulerRoundTrip = euler.toEulerXYZ();
    EXPECT_NEAR(eulerRoundTrip.x, 0.31f, 1.0e-5f);
    EXPECT_NEAR(eulerRoundTrip.y, -0.42f, 1.0e-5f);
    EXPECT_NEAR(eulerRoundTrip.z, 0.73f, 1.0e-5f);
    const Quat q180 = Quat::fromAxisAngle({0.0f, 0.0f, 1.0f}, 2.0f * halfPi);
    const Quat halfway = slerp(Quat::identity(), q180, 0.5f);
    EXPECT_TRUE(nearVec3(halfway.rotateVec({1.0f, 0.0f, 0.0f}), {0.0f, 1.0f, 0.0f}));
    EXPECT_TRUE(nearVec3(slerp(Quat::identity(), q180, 0.0f).rotateVec({1.0f, 0.0f, 0.0f}),
                         {1.0f, 0.0f, 0.0f}));
    EXPECT_TRUE(nearVec3(slerp(Quat::identity(), q180, 1.0f).rotateVec({1.0f, 0.0f, 0.0f}),
                         {-1.0f, 0.0f, 0.0f}));
    const Quat antipodal{-qz.x, -qz.y, -qz.z, -qz.w};
    EXPECT_TRUE(nearVec3(slerp(qz, antipodal, 0.5f).rotateVec({1.0f, 0.0f, 0.0f}),
                         qz.rotateVec({1.0f, 0.0f, 0.0f})));
}

TEST(Transform, Mat4InverseHandlesTRSAndRejectsSingularScale) {
    Transform transform;
    transform.position = {3.0f, -2.0f, 5.0f};
    transform.rotation = Quat::fromEulerXYZ({0.2f, -0.7f, 1.1f});
    transform.scale = {2.0f, 0.5f, -3.0f};
    const glm::mat4 matrix = transform.toLocalMatrix();
    glm::mat4 inverse(1.0f);
    EXPECT_TRUE(mat4TryInverse(matrix, inverse));
    const glm::mat4 identity = mat4Mul(matrix, inverse);
    for (int column = 0; column < 4; ++column)
        for (int row = 0; row < 4; ++row)
            EXPECT_NEAR(mat4Get(identity, static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row)), column == row ? 1.0f : 0.0f, 1.0e-5f);
    transform.scale = {1.0f, 0.0f, 1.0f};
    EXPECT_FALSE(mat4TryInverse(transform.toLocalMatrix(), inverse));
    EXPECT_TRUE(std::isfinite(mat4Get(inverse, 0U, 0U)));
}

TEST(SceneGraph, HierarchyDirtyPropagationUpdatesOnlyAffectedSubtree) {
    Scene scene;
    const NodeHandle root = scene.createNode("root", NodeKind::Empty);
    const NodeHandle branchA = scene.createNode("branch-a", NodeKind::Empty, root);
    const NodeHandle leafA = scene.createNode("leaf-a", NodeKind::Empty, branchA);
    const NodeHandle branchB = scene.createNode("branch-b", NodeKind::Empty, root);
    const NodeHandle leafB = scene.createNode("leaf-b", NodeKind::Empty, branchB);
    EXPECT_EQ(scene.updateWorldTransforms(), 5U);
    EXPECT_TRUE(scene.setLocalPosition(branchA, {1.0f, 2.0f, 3.0f}));
    EXPECT_EQ(scene.updateWorldTransforms(), 2U);
    EXPECT_TRUE(scene.getNode(leafA)->worldDirty == false);
    EXPECT_TRUE(scene.getNode(branchB)->worldDirty == false);
    EXPECT_TRUE(scene.getNode(leafB)->worldDirty == false);
}

TEST(SceneGraph, ReparentCycleRejectionAndKeepWorldTransform) {
    Scene scene;
    const NodeHandle root = scene.createNode("root", NodeKind::Empty);
    const NodeHandle branch = scene.createNode("branch", NodeKind::Empty, root);
    const NodeHandle leaf = scene.createNode("leaf", NodeKind::Empty, branch);
    const NodeHandle other = scene.createNode("other", NodeKind::Empty, root);
    Transform tRoot;
    tRoot.position = {3.0f, -2.0f, 1.0f};
    scene.setLocalTransform(root, tRoot);
    Transform tBranch;
    tBranch.position = {1.0f, 2.0f, 0.0f};
    scene.setLocalTransform(branch, tBranch);
    Transform tLeaf;
    tLeaf.position = {0.5f, 0.25f, 2.0f};
    scene.setLocalTransform(leaf, tLeaf);
    Transform tOther;
    tOther.position = {-4.0f, 1.0f, 0.0f};
    scene.setLocalTransform(other, tOther);
    const glm::vec3 before = mat4TransformPoint(scene.worldMatrix(leaf), {0.0f, 0.0f, 0.0f});
    EXPECT_FALSE(scene.setParent(root, leaf));
    EXPECT_FALSE(scene.setParent(branch, branch));
    EXPECT_TRUE(scene.setParent(leaf, other, true));
    const glm::vec3 after = mat4TransformPoint(scene.worldMatrix(leaf), {0.0f, 0.0f, 0.0f});
    EXPECT_TRUE(nearVec3(before, after));
    EXPECT_TRUE(scene.validateHierarchy());
}

TEST(SceneGraph, DestroyRecursiveAndNonRecursiveCleansHandlesAndSelection) {
    Scene scene;
    const NodeHandle root = scene.createNode("root", NodeKind::Empty);
    const NodeHandle child = scene.createNode("child", NodeKind::Empty, root);
    const NodeHandle grandchild = scene.createNode("grandchild", NodeKind::Empty, child);
    scene.selectNode(child);
    scene.selectNode(grandchild, true);
    EXPECT_TRUE(scene.destroyNode(root, true));
    EXPECT_TRUE(scene.getNode(root) == nullptr);
    EXPECT_TRUE(scene.getNode(child) == nullptr);
    EXPECT_TRUE(scene.getNode(grandchild) == nullptr);
    EXPECT_EQ(scene.selectedNodes().size(), 0U);
    EXPECT_FALSE(scene.activeNode().valid());
    const NodeHandle reused = scene.createNode("reused", NodeKind::Empty);
    EXPECT_EQ(reused.index, root.index);
    EXPECT_NE(reused.generation, root.generation);
    const NodeHandle parent = scene.createNode("parent", NodeKind::Empty);
    const NodeHandle middle = scene.createNode("middle", NodeKind::Empty, parent);
    const NodeHandle leaf = scene.createNode("leaf", NodeKind::Empty, middle);
    EXPECT_TRUE(scene.destroyNode(middle, false));
    EXPECT_TRUE(scene.getNode(leaf) != nullptr);
    EXPECT_TRUE(scene.getNode(leaf)->parent == parent);
    EXPECT_TRUE(scene.validateHierarchy());
}

TEST(SceneGraph, WorldBoundsReflectRotationAndNonUniformScale) {
    Scene scene;
    const NodeHandle parent = scene.createNode("parent", NodeKind::Empty);
    Transform parentTransform;
    parentTransform.position = {4.0f, -1.0f, 2.0f};
    parentTransform.rotation = Quat::fromAxisAngle({0.0f, 0.0f, 1.0f}, 0.78539816339f);
    parentTransform.scale = {2.0f, 1.0f, 0.5f};
    scene.setLocalTransform(parent, parentTransform);
    const NodeHandle cube = scene.createMeshNode("unit-cube", makeBoxMesh(0, 0, 0, 1, 1, 1), parent);
    const Aabb& bounds = scene.worldBounds(cube);
    EXPECT_TRUE(bounds.valid);
    const glm::mat4 matrix = scene.worldMatrix(cube);
    for (unsigned int mask = 0; mask < 8U; ++mask) {
        const glm::vec3 corner{(mask & 1U) ? 1.0f : 0.0f,
                               (mask & 2U) ? 1.0f : 0.0f,
                               (mask & 4U) ? 1.0f : 0.0f};
        const glm::vec3 world = mat4TransformPoint(matrix, corner);
        EXPECT_TRUE(world.x >= bounds.min.x - 1.0e-5f && world.x <= bounds.max.x + 1.0e-5f);
        EXPECT_TRUE(world.y >= bounds.min.y - 1.0e-5f && world.y <= bounds.max.y + 1.0e-5f);
        EXPECT_TRUE(world.z >= bounds.min.z - 1.0e-5f && world.z <= bounds.max.z + 1.0e-5f);
    }
}

TEST(SceneGraph, WorldRaycastHitsTransformedChildAndReturnsCorrectFace) {
    Scene scene;
    const NodeHandle parent = scene.createNode("rotated-parent", NodeKind::Empty);
    Transform parentTransform;
    parentTransform.rotation = Quat::fromAxisAngle({0.0f, 0.0f, 1.0f}, 0.3f);
    parentTransform.scale = {1.1f, 1.1f, 1.0f};
    scene.setLocalTransform(parent, parentTransform);
    const NodeHandle nearCube = scene.createMeshNode("near", makeBoxMesh(), parent);
    const NodeHandle farCube = scene.createMeshNode("far", makeBoxMesh(), parent);
    scene.setLocalPosition(farCube, {0.0f, 0.0f, -3.0f});
    const SceneRaycastHit hit = scene.raycast({0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, -1.0f});
    EXPECT_TRUE(hit.hit);
    EXPECT_TRUE(hit.node == nearCube);
    EXPECT_TRUE(scene.getNode(hit.node)->baseMesh->isAlive(hit.face));
    EXPECT_NEAR(hit.worldPoint.z, 1.0f, 1.0e-4f);
    EXPECT_TRUE(glm::dot(hit.worldNormal, glm::vec3{0.0f, 0.0f, -1.0f}) < 0.0f);
}

TEST(SceneGraph, WorldRaycastRespectsVisibilitySelectabilityAndZeroScale) {
    Scene scene;
    const NodeHandle hidden = scene.createMeshNode("hidden", makeBoxMesh(), {});
    scene.getNode(hidden)->visible = false;
    const NodeHandle unselectable = scene.createMeshNode("unselectable", makeBoxMesh(), {});
    scene.setLocalPosition(unselectable, {0.0f, 0.0f, 1.5f});
    scene.getNode(unselectable)->selectable = false;
    const NodeHandle singular = scene.createMeshNode("singular", makeBoxMesh(), {});
    scene.setLocalPosition(singular, {0.0f, 0.0f, 3.0f});
    scene.setLocalScale(singular, {0.0f, 1.0f, 1.0f});
    const NodeHandle back = scene.createMeshNode("back", makeBoxMesh(), {});
    scene.setLocalPosition(back, {0.0f, 0.0f, -3.0f});
    const SceneRaycastHit hit = scene.raycast({0.0f, 0.0f, 6.0f}, {0.0f, 0.0f, -1.0f});
    EXPECT_TRUE(hit.hit);
    EXPECT_TRUE(hit.node == back);
    EXPECT_TRUE(std::isfinite(hit.distance));
    EXPECT_TRUE(std::isfinite(hit.worldNormal.x) && std::isfinite(hit.worldNormal.y) &&
                std::isfinite(hit.worldNormal.z));
}

TEST(SceneGraph, SyncNodeGpuCacheTracksMeshEditsIncrementally) {
    Scene scene;
    const NodeHandle nodeHandle = scene.createMeshNode("editable", makeBoxMesh());
    SceneNodeData* node = scene.getNode(nodeHandle);
    EXPECT_TRUE(node != nullptr);
    EXPECT_EQ(node->gpuCache.meshData().indices.size(), 36U);
    BMVert* edited = node->baseMesh->vertices()[6];
    node->baseMesh->setVertex(*edited, {2.0, edited->co.y, edited->co.z});
    const GpuCacheStats stats = scene.syncNodeGpuCache(nodeHandle);
    EXPECT_EQ(stats.retriangulatedFaces, 3U);
    EXPECT_TRUE(stats.reusedFaces >= 3U);
    const Aabb& bounds = scene.worldBounds(nodeHandle);
    EXPECT_NEAR(bounds.max.x, 2.0f, 1.0e-6f);
}

TEST(SceneGraph, SelectionManagerAdditiveToggleAndActiveNode) {
    Scene scene;
    const NodeHandle a = scene.createNode("a", NodeKind::Empty);
    const NodeHandle b = scene.createNode("b", NodeKind::Empty);
    const NodeHandle c = scene.createNode("c", NodeKind::Empty);
    scene.selectNode(a);
    EXPECT_EQ(scene.selectedNodes().size(), 1U);
    EXPECT_TRUE(scene.activeNode() == a);
    scene.selectNode(b, true);
    EXPECT_EQ(scene.selectedNodes().size(), 2U);
    EXPECT_TRUE(scene.activeNode() == b);
    scene.deselectNode(b);
    EXPECT_EQ(scene.selectedNodes().size(), 1U);
    EXPECT_TRUE(scene.activeNode() == a);
    scene.setActiveNode(c);
    EXPECT_TRUE(scene.activeNode() == c);
    EXPECT_EQ(scene.selectedNodes().size(), 2U);
    scene.clearSelection();
    EXPECT_EQ(scene.selectedNodes().size(), 0U);
    EXPECT_FALSE(scene.activeNode().valid());
    scene.selectNode(a);
    scene.selectNode(b, true);
    EXPECT_TRUE(scene.destroyNode(b));
    EXPECT_TRUE(scene.activeNode() == a);
    EXPECT_TRUE(scene.validateHierarchy());
}

TEST(SceneGraph, RandomizedHierarchyOpsStress) {
    Scene scene;
    std::mt19937 random(0xA37E3D);
    std::vector<NodeHandle> handles;
    for (int operation = 0; operation < 200; ++operation) {
        const int choice = static_cast<int>(random() % 6U);
        std::vector<NodeHandle> live = scene.nodes();
        if (choice == 0 || live.empty()) {
            NodeHandle parent{};
            if (!live.empty() && (random() & 1U) != 0U) parent = live[random() % live.size()];
            const NodeHandle created = scene.createNode("stress", NodeKind::Empty, parent);
            if (created.valid()) handles.push_back(created);
        } else {
            const NodeHandle selected = live[random() % live.size()];
            if (choice == 1) {
                NodeHandle parent{};
                if (live.size() > 1U) parent = live[random() % live.size()];
                (void)scene.setParent(selected, parent, (random() & 1U) != 0U);
            } else if (choice == 2) {
                (void)scene.setLocalPosition(selected,
                    {static_cast<float>(random() % 7U), static_cast<float>(random() % 5U),
                     static_cast<float>(random() % 3U)});
            } else if (choice == 3 && live.size() > 4U) {
                (void)scene.destroyNode(selected, (random() & 1U) != 0U);
            } else if (choice == 4) {
                scene.selectNode(selected, (random() & 1U) != 0U);
            } else {
                (void)scene.raycast({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, -1.0f});
            }
        }
        EXPECT_TRUE(scene.validateHierarchy());
    }
   if (scene.getNode(old) == nullptr) {
        EXPECT_TRUE(old.valid());
    }
    scene.clearSelection();
    EXPECT_TRUE(scene.validateHierarchy());
}