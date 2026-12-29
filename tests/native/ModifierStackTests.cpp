#include "aether/geometry/BooleanOps.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/ModifierStack.hpp"
#include "aether/scene/SceneGraph.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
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

BMesh boxMesh(double x0 = 0.0, double y0 = 0.0, double z0 = 0.0,
              double x1 = 1.0, double y1 = 1.0, double z1 = 1.0) {
    BMesh mesh;
    makeBox(mesh, x0, y0, z0, x1, y1, z1);
    return mesh;
}

double volume(const BMesh& mesh) {
    double sixVolume = 0.0;
    for (const BMFace* face : mesh.faces()) {
        std::vector<std::array<BMVert*, 3>> triangles;
        if (!triangulateFaceEarClip(*face, triangles)) return -1.0;
        for (const auto& tri : triangles)
            sixVolume += glm::dot(tri[0]->co, glm::cross(tri[1]->co, tri[2]->co));
    }
    return std::abs(sixVolume / 6.0);
}

std::int64_t euler(const BMesh& mesh) {
    return static_cast<std::int64_t>(mesh.vertices().size()) -
           static_cast<std::int64_t>(mesh.edges().size()) +
           static_cast<std::int64_t>(mesh.faces().size());
}

void assignTwoUvLayers(BMesh& mesh) {
    for (BMFace* face : mesh.faces()) {
        BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i) {
            const double x = loop->vert->co.x;
            const double y = loop->vert->co.y;
            const double z = loop->vert->co.z;
            loop->uv = {glm::dvec2(0.25 + x * 0.5, 0.25 + y * 0.5),
                        glm::dvec2(0.1 + y * 0.3, 0.2 + z * 0.4)};
            loop = loop->next;
        }
    }
}

NodeHandle addBoxNode(Scene& scene, const std::string& name,
                      double x0 = 0.0, double y0 = 0.0, double z0 = 0.0,
                      double x1 = 1.0, double y1 = 1.0, double z1 = 1.0,
                      NodeHandle parent = {}) {
    return scene.createMeshNode(name, boxMesh(x0, y0, z0, x1, y1, z1), parent);
}

}  // namespace

TEST(GpuMeshCache, ActiveUvEmissionOptInAndLayerSwitching) {
    BMesh mesh = boxMesh();
    assignTwoUvLayers(mesh);
    GpuMeshCache cache;
    cache.sync(mesh);
    for (const GPUVertex& vertex : cache.vertices()) {
        EXPECT_NEAR(vertex.uv.x, 0.0f, 1.0e-7f);
        EXPECT_NEAR(vertex.uv.y, 0.0f, 1.0e-7f);
    }
    cache.setActiveUvLayer(0U);
    EXPECT_TRUE(cache.sync(mesh).fullRebuild);
    bool foundLayer0 = false;
    for (const GPUVertex& vertex : cache.vertices()) {
        EXPECT_TRUE(std::isfinite(vertex.uv.x) && std::isfinite(vertex.uv.y));
        if (vertex.uv.x > 0.0f || vertex.uv.y > 0.0f) foundLayer0 = true;
    }
    EXPECT_TRUE(foundLayer0);
    cache.setActiveUvLayer(1U);
    cache.sync(mesh);
    bool foundLayer1 = false;
    for (const GPUVertex& vertex : cache.vertices())
        if (vertex.uv.x > 0.1f || vertex.uv.y > 0.2f) foundLayer1 = true;
    EXPECT_TRUE(foundLayer1);
    cache.setActiveUvLayer(99U);
    cache.sync(mesh);
    for (const GPUVertex& vertex : cache.vertices()) {
        EXPECT_NEAR(vertex.uv.x, 0.0f, 1.0e-7f);
        EXPECT_NEAR(vertex.uv.y, 0.0f, 1.0e-7f);
    }
}

TEST(ModifierStack, NonDestructiveBevelPreservesBaseMesh) {
    Scene scene;
    const NodeHandle cube = scene.createMeshNode("Cube", boxMesh());
    BevelModifierParams bevel;
    bevel.options.segments = 2;
    bevel.options.width = 0.15;
    EXPECT_NE(scene.addModifier(cube, "Bevel", bevel), 0U);
    NodeEvalResult result = scene.evaluateNode(cube);
    EXPECT_TRUE(result.ok) << (result.errors.empty() ? "" : result.errors.front().message);
    const BMesh* evaluated = scene.evaluatedMesh(cube);
    EXPECT_TRUE(evaluated != nullptr);
    if (evaluated != nullptr) {
        EXPECT_TRUE(evaluated->validate(true).valid);
        EXPECT_EQ(evaluated->faces().size(), 54U);
        EXPECT_TRUE(volume(*evaluated) < 1.0);
    }
    EXPECT_EQ(scene.getNode(cube)->baseMesh->faces().size(), 6U);
    EXPECT_NEAR(volume(*scene.getNode(cube)->baseMesh), 1.0, 1.0e-6);
    const std::uint64_t id = scene.modifiers(cube).front().id;
    EXPECT_TRUE(scene.setModifierEnabled(cube, id, false));
    result = scene.evaluateNode(cube);
    EXPECT_TRUE(result.ok);
    EXPECT_EQ(scene.evaluatedMesh(cube)->faces().size(), 6U);
}

TEST(ModifierStack, OrderedChainBevelThenBisectVsReorder) {
    Scene scene;
    const NodeHandle cube = scene.createMeshNode("Cube", boxMesh(-1, -1, -1, 1, 1, 1));
    BevelModifierParams bevel;
    bevel.options.width = 0.1;
    bevel.options.segments = 1;
    BisectModifierParams bisect;
    bisect.options.planeOrigin = {0.0f, 0.0f, 0.0f};
    bisect.options.planeNormal = {0.0f, 0.0f, 1.0f};
    bisect.options.clearOuter = true;
    bisect.options.fillCut = true;
    const std::uint64_t bevelId = scene.addModifier(cube, "Bevel", bevel);
    const std::uint64_t bisectId = scene.addModifier(cube, "Bisect", bisect);
    const NodeEvalResult first = scene.evaluateNode(cube);
    EXPECT_FALSE(first.hasErrors);
    const std::size_t firstFaceCount = scene.evaluatedMesh(cube)->faces().size();
    EXPECT_TRUE(scene.moveModifier(cube, bisectId, 0U));
    const NodeEvalResult second = scene.evaluateNode(cube);
    EXPECT_FALSE(second.hasErrors);
    EXPECT_NE(scene.evaluatedMesh(cube)->faces().size(), firstFaceCount);
    EXPECT_TRUE(scene.evaluatedMesh(cube)->validate(true).valid);
    EXPECT_EQ(scene.modifiers(cube).front().id, bisectId);
    EXPECT_EQ(scene.modifiers(cube).back().id, bevelId);
}

TEST(ModifierStack, NormalFilteredExtrudeAndInsetAndPoke) {
    Scene scene;
    const NodeHandle cube = scene.createMeshNode("Cube", boxMesh(-1, -1, -1, 1, 1, 1));
    ExtrudeModifierParams extrude;
    extrude.filter = FaceFilterMode::NormalDirection;
    extrude.normalTarget = {0.0f, 1.0f, 0.0f};
    extrude.minNormalDot = 0.9f;
    extrude.options.mode = ExtrudeMode::AlongNormals;
    extrude.options.distance = 0.5f;
    EXPECT_NE(scene.addModifier(cube, "Top Extrude", extrude), 0U);
    NodeEvalResult result = scene.evaluateNode(cube);
    EXPECT_FALSE(result.hasErrors);
    const BMesh* mesh = scene.evaluatedMesh(cube);
    EXPECT_EQ(mesh->vertices().size(), 12U);
    EXPECT_EQ(mesh->faces().size(), 10U);
    EXPECT_NEAR(volume(*mesh), 10.0, 1.0e-5);
    EXPECT_TRUE(mesh->validate(true).valid);

    Scene second;
    const NodeHandle cube2 = second.createMeshNode("Inset-Poke", boxMesh());
    InsetModifierParams inset;
    inset.options.thickness = 0.08f;
    PokeModifierParams poke;
    poke.options.offset = 0.01f;
    second.addModifier(cube2, "Inset", inset);
    second.addModifier(cube2, "Poke", poke);
    const NodeEvalResult result2 = second.evaluateNode(cube2);
    EXPECT_FALSE(result2.hasErrors);
    EXPECT_TRUE(second.evaluatedMesh(cube2)->validate(true).valid);
    EXPECT_EQ(second.evaluatedMesh(cube2)->validateTopology().winding_conflicts, 0U);
}

TEST(ModifierStack, LiveWorldSpaceBooleanTracksOperandTransform) {
    Scene scene;
    const NodeHandle target = addBoxNode(scene, "Target", 0, 0, 0, 2, 2, 2);
    const NodeHandle operand = addBoxNode(scene, "Cutter", 0, 0, -1, 1, 1, 3);
    scene.setLocalPosition(operand, {0.5f, 0.5f, 0.0f});
    BooleanModifierParams booleanParams;
    booleanParams.operation = BooleanOperation::Difference;
    booleanParams.operandNode = operand;
    scene.addModifier(target, "Live Difference", booleanParams);
    NodeEvalResult result = scene.evaluateNode(target);
    EXPECT_FALSE(result.hasErrors) << (result.errors.empty() ? "" : result.errors.front().message);
    const BMesh* first = scene.evaluatedMesh(target);
    EXPECT_TRUE(first->validate(true).valid);
    EXPECT_NEAR(volume(*first), 6.0, 1.0e-5);
    EXPECT_EQ(euler(*first), 0);
    const std::uint64_t targetBaseRevision = scene.getNode(target)->baseMesh->revision();
    const std::uint64_t operandBaseRevision = scene.getNode(operand)->baseMesh->revision();
    EXPECT_TRUE(scene.setLocalPosition(operand, {5.0f, 0.0f, 0.0f}));
    result = scene.evaluateNode(target);
    EXPECT_FALSE(result.hasErrors);
    EXPECT_NEAR(volume(*scene.evaluatedMesh(target)), 8.0, 1.0e-5);
    EXPECT_EQ(euler(*scene.evaluatedMesh(target)), 2);
    EXPECT_TRUE(scene.setLocalPosition(operand, {0.5f, 0.5f, 0.0f}));
    result = scene.evaluateNode(target);
    EXPECT_FALSE(result.hasErrors);
    EXPECT_NEAR(volume(*scene.evaluatedMesh(target)), 6.0, 1.0e-5);
    EXPECT_EQ(scene.getNode(target)->baseMesh->revision(), targetBaseRevision);
    EXPECT_EQ(scene.getNode(operand)->baseMesh->revision(), operandBaseRevision);
}

TEST(ModifierStack, LiveBooleanHandlesParentHierarchyAndNegativeScaleOperand) {
    Scene scene;
    const NodeHandle target = addBoxNode(scene, "Target", -2, -2, -2, 2, 2, 2);
    const NodeHandle parent = scene.createNode("Mirror Parent", NodeKind::Empty);
    scene.setLocalScale(parent, {-1.0f, 1.0f, 1.0f});
    scene.setLocalRotation(parent, Quat::fromAxisAngle({0.0f, 1.0f, 0.0f}, 0.2f));
    const NodeHandle operand = addBoxNode(scene, "Mirrored Cutter", -0.5, -0.5, -0.5, 0.5, 0.5, 0.5, parent);
    BooleanModifierParams params;
    params.operandNode = operand;
    params.operation = BooleanOperation::Difference;
    scene.addModifier(target, "Mirrored Difference", params);
    const NodeEvalResult result = scene.evaluateNode(target);
    EXPECT_FALSE(result.hasErrors) << (result.errors.empty() ? "" : result.errors.front().message);
    EXPECT_TRUE(scene.evaluatedMesh(target)->validate(true).valid);
    EXPECT_TRUE(volume(*scene.evaluatedMesh(target)) < 64.0);
}

TEST(ModifierStack, ChainedThreeNodeDagPropagationAndCaching) {
    Scene scene;
    const NodeHandle nodeA = addBoxNode(scene, "A", -2, -2, -2, 2, 2, 2);
    const NodeHandle nodeB = addBoxNode(scene, "B", -0.5, -0.5, -0.5, 0.5, 0.5, 0.5);
    const NodeHandle nodeC = addBoxNode(scene, "C", -0.25, -0.25, -0.25, 0.25, 0.25, 0.25);
    const NodeHandle independent = addBoxNode(scene, "D", 8, 8, 8, 9, 9, 9);
    BooleanModifierParams unionBC;
    unionBC.operation = BooleanOperation::Union;
    unionBC.operandNode = nodeC;
    scene.addModifier(nodeB, "B union C", unionBC);
    BooleanModifierParams differenceAB;
    differenceAB.operation = BooleanOperation::Difference;
    differenceAB.operandNode = nodeB;
    scene.addModifier(nodeA, "A difference B", differenceAB);
    PokeModifierParams poke;
    poke.options.offset = 0.0f;
    scene.addModifier(independent, "D poke", poke);
    SceneEvalStats first = scene.evaluateAllDirtyNodes();
    EXPECT_TRUE(first.evaluatedNodes >= 3U);
    SceneEvalStats second = scene.evaluateAllDirtyNodes();
    EXPECT_EQ(second.evaluatedNodes, 0U);
    EXPECT_TRUE(scene.setLocalPosition(nodeC, {2.0f, 0.0f, 0.0f}));
    SceneEvalStats third = scene.evaluateAllDirtyNodes();
    EXPECT_TRUE(third.evaluatedNodes >= 2U);
    EXPECT_TRUE(scene.evaluatedMesh(independent)->validate(false).valid);
}

TEST(ModifierStack, CycleDetectionPreventsInfiniteLoop) {
    Scene scene;
    const NodeHandle a = addBoxNode(scene, "A");
    BooleanModifierParams self; self.operandNode = a;
    scene.addModifier(a, "Self", self);
    NodeEvalResult result = scene.evaluateNode(a);
    EXPECT_TRUE(result.hasErrors);
    EXPECT_TRUE(!result.errors.empty());

    Scene two;
    const NodeHandle x = addBoxNode(two, "X");
    const NodeHandle y = addBoxNode(two, "Y", 2, 0, 0, 3, 1, 1);
    BooleanModifierParams xy; xy.operandNode = y;
    BooleanModifierParams yx; yx.operandNode = x;
    two.addModifier(x, "X uses Y", xy);
    two.addModifier(y, "Y uses X", yx);
    result = two.evaluateNode(x);
    EXPECT_TRUE(result.hasErrors);

    Scene three;
    const NodeHandle p = addBoxNode(three, "P");
    const NodeHandle q = addBoxNode(three, "Q", 2, 0, 0, 3, 1, 1);
    const NodeHandle r = addBoxNode(three, "R", 4, 0, 0, 5, 1, 1);
    BooleanModifierParams pq; pq.operandNode = q;
    BooleanModifierParams qr; qr.operandNode = r;
    BooleanModifierParams rp; rp.operandNode = p;
    three.addModifier(p, "P uses Q", pq);
    three.addModifier(q, "Q uses R", qr);
    three.addModifier(r, "R uses P", rp);
    result = three.evaluateNode(p);
    EXPECT_TRUE(result.hasErrors);
    EXPECT_TRUE(three.evaluatedMesh(p)->validate(false).valid);
}

TEST(ModifierStack, DestroyOperandNodeFailsGracefullyWithoutCrash) {
    Scene scene;
    const NodeHandle target = addBoxNode(scene, "Target");
    const NodeHandle operand = addBoxNode(scene, "Operand", 0.25, 0.25, 0.25, 0.75, 0.75, 0.75);
    BooleanModifierParams params; params.operandNode = operand;
    scene.addModifier(target, "Boolean", params);
    EXPECT_TRUE(scene.destroyNode(operand));
    const NodeEvalResult result = scene.evaluateNode(target);
    EXPECT_TRUE(result.hasErrors);
    EXPECT_TRUE(scene.evaluatedMesh(target)->validate(false).valid);
}

TEST(ModifierStack, FailSafeSkipsBrokenModifierAndContinuesStack) {
    Scene scene;
    const NodeHandle target = addBoxNode(scene, "Target", -1, -1, -1, 1, 1, 1);
    const NodeHandle operand = addBoxNode(scene, "Singular Operand", -0.25, -0.25, -0.25, 0.25, 0.25, 0.25);
    scene.setLocalScale(operand, {0.0f, 1.0f, 1.0f});
    BevelModifierParams bevel; bevel.options.width = 0.1; bevel.options.segments = 1;
    BooleanModifierParams booleanParams; booleanParams.operandNode = operand;
    PokeModifierParams poke; poke.options.offset = 0.01f;
    scene.addModifier(target, "Bevel", bevel);
    scene.addModifier(target, "Broken Boolean", booleanParams);
    scene.addModifier(target, "Poke", poke);
    const NodeEvalResult result = scene.evaluateNode(target);
    EXPECT_TRUE(result.hasErrors);
    EXPECT_EQ(result.executedModifiers, 2U);
    EXPECT_EQ(result.errors.size(), 1U);
    EXPECT_TRUE(scene.evaluatedMesh(target)->validate(true).valid);
}

TEST(ModifierStack, ApplyTopModifierAndApplyAllModifiers) {
    Scene scene;
    const NodeHandle target = scene.createMeshNode("Target", boxMesh());
    PokeModifierParams poke; poke.options.offset = 0.02f;
    InsetModifierParams inset; inset.options.thickness = 0.05f;
    const std::uint64_t pokeId = scene.addModifier(target, "Poke", poke);
    scene.addModifier(target, "Inset", inset);
    EXPECT_TRUE(scene.applyTopModifier(target));
    EXPECT_EQ(scene.getNode(target)->baseMesh->faces().size(), 24U);
    EXPECT_EQ(scene.modifiers(target).size(), 1U);
    EXPECT_NE(scene.modifiers(target).front().id, pokeId);
    EXPECT_TRUE(scene.applyAllModifiers(target));
    EXPECT_TRUE(scene.modifiers(target).empty());
    EXPECT_TRUE(scene.getNode(target)->baseMesh->validate(true).valid);

    Scene failureScene;
    const NodeHandle brokenTarget = failureScene.createMeshNode("Broken", boxMesh());
    const NodeHandle brokenOperand = addBoxNode(failureScene, "Operand");
    failureScene.setLocalScale(brokenOperand, {0.0f, 1.0f, 1.0f});
    BooleanModifierParams brokenBoolean; brokenBoolean.operandNode = brokenOperand;
    failureScene.addModifier(brokenTarget, "Broken Boolean", brokenBoolean);
    const std::uint64_t revisionBefore = failureScene.getNode(brokenTarget)->baseMesh->revision();
    EXPECT_FALSE(failureScene.applyAllModifiers(brokenTarget));
    EXPECT_EQ(failureScene.getNode(brokenTarget)->baseMesh->revision(), revisionBefore);
}

TEST(ModifierStack, RaycastAndWorldBoundsUseEvaluatedBooleanHole) {
    Scene scene;
    const NodeHandle target = addBoxNode(scene, "Target", 0, 0, 0, 2, 2, 2);
    const NodeHandle cutter = addBoxNode(scene, "Cutter", 0, 0, -1, 1, 1, 3);
    scene.setLocalPosition(cutter, {0.5f, 0.5f, 0.0f});
    scene.getNode(cutter)->selectable = false;
    BooleanModifierParams params; params.operandNode = cutter; params.operation = BooleanOperation::Difference;
    scene.addModifier(target, "Hole", params);
    const SceneRaycastHit hole = scene.raycast({1.0f, 1.0f, -5.0f}, {0.0f, 0.0f, 1.0f});
    EXPECT_FALSE(hole.hit);
    const SceneRaycastHit shell = scene.raycast({0.2f, 1.0f, -5.0f}, {0.0f, 0.0f, 1.0f});
    EXPECT_TRUE(shell.hit);
    EXPECT_EQ(shell.node, target);
    EXPECT_TRUE(scene.worldBounds(target).valid);

    ExtrudeModifierParams extrude;
    extrude.options.mode = ExtrudeMode::AlongNormals;
    extrude.options.distance = 0.5f;
    scene.removeModifier(target, scene.modifiers(target).front().id);
    scene.addModifier(target, "Extrude", extrude);
    const Aabb& bounds = scene.worldBounds(target);
    EXPECT_TRUE(bounds.valid);
}

TEST(ModifierStack, SceneGpuCacheEmitsActiveUvFromEvaluatedMesh) {
    BMesh mesh = boxMesh();
    assignTwoUvLayers(mesh);
    Scene scene;
    const NodeHandle node = scene.createMeshNode("UV Cube", std::move(mesh));
    BevelModifierParams bevel; bevel.options.width = 0.08; bevel.options.segments = 1;
    scene.addModifier(node, "Bevel", bevel);
    EXPECT_TRUE(scene.setNodeActiveUvLayer(node, 0U));
    scene.evaluateNode(node);
    const BMesh* evaluated = scene.evaluatedMesh(node);
    const GpuCacheStats stats = scene.syncNodeGpuCache(node);
    EXPECT_TRUE(stats.totalFaces == evaluated->faces().size());
    EXPECT_EQ(scene.getNode(node)->gpuCache.indices().size(),
              scene.getNode(node)->gpuCache.vertices().size());
    bool nonzeroUv = false;
    for (const GPUVertex& vertex : scene.getNode(node)->gpuCache.vertices()) {
        EXPECT_TRUE(std::isfinite(vertex.uv.x) && std::isfinite(vertex.uv.y));
        if (std::abs(vertex.uv.x) > 1.0e-6f || std::abs(vertex.uv.y) > 1.0e-6f) nonzeroUv = true;
    }
    EXPECT_TRUE(nonzeroUv);
}

TEST(ModifierStack, DeterministicDagAndModifierStress) {
    Scene scene;
    std::vector<NodeHandle> nodes;
    for (int i = 0; i < 5; ++i)
        nodes.push_back(addBoxNode(scene, "Stress" + std::to_string(i),
                                   static_cast<double>(i * 3), 0, 0,
                                   static_cast<double>(i * 3 + 1), 1, 1));
    std::mt19937 random(0xA37E3B);
    for (int step = 0; step < 60; ++step) {
        const std::size_t index = random() % nodes.size();
        NodeHandle node = nodes[index];
        if (scene.getNode(node) == nullptr) {
            nodes[index] = addBoxNode(scene, "Reborn" + std::to_string(step),
                                      static_cast<double>(step + 20), 0, 0,
                                      static_cast<double>(step + 21), 1, 1);
            node = nodes[index];
        }
        switch (random() % 6U) {
        case 0: {
            PokeModifierParams params; params.options.offset = 0.001f * static_cast<float>(step % 3);
            scene.addModifier(node, "Poke", params);
            break;
        }
        case 1:
            if (!scene.modifiers(node).empty())
                scene.setModifierEnabled(node, scene.modifiers(node).front().id,
                                          (step % 2) == 0);
            break;
        case 2:
            scene.setLocalPosition(node, {static_cast<float>(step % 7), 0.0f, 0.0f});
            break;
        case 3:
            if (!scene.modifiers(node).empty())
                scene.moveModifier(node, scene.modifiers(node).front().id,
                                   scene.modifiers(node).size() - 1U);
            break;
        case 4:
            (void)scene.evaluateNode(node);
            (void)scene.raycast({0.0f, 0.0f, -4.0f}, {0.0f, 0.0f, 1.0f});
            break;
        default:
            if (step % 13 == 0 && index > 0U) {
                scene.destroyNode(node, false);
            }
            break;
        }
        EXPECT_TRUE(scene.validateHierarchy());
        for (NodeHandle candidate : nodes) {
            const BMesh* mesh = scene.evaluatedMesh(candidate);
            if (mesh != nullptr) {
    EXPECT_TRUE(mesh->validate(false).valid);
}
        }
    }
}
