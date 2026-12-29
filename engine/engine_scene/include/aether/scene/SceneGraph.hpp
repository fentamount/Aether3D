#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "aether/geometry/BMesh.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/scene/Transform.hpp"
#include "aether/scene/ModifierStack.hpp"

namespace aether::scene {

enum class NodeKind { Empty, Mesh, Camera, Light };

struct SceneNodeData {
    NodeHandle handle{};
    std::string name;
    NodeKind kind = NodeKind::Empty;
    bool visible = true;
    bool selectable = true;
    Transform localTransform{};
    NodeHandle parent{};
    std::vector<NodeHandle> children;
    std::unique_ptr<geometry::BMesh> baseMesh;
    geometry::GpuMeshCache gpuCache;
    Aabb localBounds{};
    std::uint64_t cachedBoundsRevision = 0;
    const geometry::BMesh* cachedBoundsMesh = nullptr;
    glm::mat4 worldMatrix{1.0f};
    glm::mat4 inverseWorldMatrix{1.0f};
    bool hasValidInverse = true;
    bool worldDirty = true;
    Aabb worldBounds{};
    std::vector<ModifierEntry> modifierStack;
    std::unique_ptr<geometry::BMesh> evaluatedMesh;
    bool modifierDirty = true;
    std::uint64_t observedBaseRevision = 0;
    std::uint64_t evaluationInputStamp = 0;
    std::uint64_t evaluationRevision = 0;
    std::uint64_t nextModifierId = 1;
    std::optional<std::uint32_t> activeUvLayer{};
    NodeEvalResult evalResult{};
};

struct SceneRaycastHit {
    bool hit = false;
    NodeHandle node{};
    geometry::FaceHandle face{};
    float distance = 0.0f;
    glm::vec3 worldPoint{0.0f};
    glm::vec3 worldNormal{0.0f};
};

struct SceneEvalStats {
    std::uint32_t evaluatedNodes = 0;
    std::uint32_t cachedNodes = 0;
    std::uint32_t failedModifiers = 0;
    std::uint32_t cycleErrors = 0;
};

class Scene {
public:
    Scene() = default;
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    NodeHandle createNode(const std::string& name, NodeKind kind, NodeHandle parent = {});
    NodeHandle createMeshNode(const std::string& name, geometry::BMesh&& mesh, NodeHandle parent = {});
    bool destroyNode(NodeHandle node, bool recursive = true);

    bool setParent(NodeHandle child, NodeHandle newParent, bool keepWorldTransform = false);
    bool setLocalTransform(NodeHandle node, const Transform& transform);
    bool setLocalPosition(NodeHandle node, glm::vec3 position);
    bool setLocalRotation(NodeHandle node, Quat rotation);
    bool setLocalScale(NodeHandle node, glm::vec3 scale);

    std::uint32_t updateWorldTransforms();
    const glm::mat4& worldMatrix(NodeHandle node);
    const Aabb& worldBounds(NodeHandle node);
    geometry::GpuCacheStats syncNodeGpuCache(NodeHandle node);

    std::uint64_t addModifier(NodeHandle node, const std::string& name,
                              const ModifierParams& params, bool enabled = true);
    bool removeModifier(NodeHandle node, std::uint64_t modifierId);
    bool setModifierEnabled(NodeHandle node, std::uint64_t modifierId, bool enabled);
    bool updateModifierParams(NodeHandle node, std::uint64_t modifierId, const ModifierParams& params);
    bool moveModifier(NodeHandle node, std::uint64_t modifierId, std::size_t newIndex);
    const std::vector<ModifierEntry>& modifiers(NodeHandle node) const;
    bool applyTopModifier(NodeHandle node);
    bool applyAllModifiers(NodeHandle node);
    bool replaceBaseMesh(NodeHandle node, geometry::BMesh&& mesh);
    bool restoreModifierAt(NodeHandle node, std::size_t index, ModifierEntry entry);
    bool replaceModifierStack(NodeHandle node, const std::vector<ModifierEntry>& entries);
    bool setNodeActiveUvLayer(NodeHandle node, std::optional<std::uint32_t> layerIndex);
    std::optional<std::uint32_t> nodeActiveUvLayer(NodeHandle node) const;
    void notifyBaseMeshModified(NodeHandle node);
    NodeEvalResult evaluateNode(NodeHandle node);
    SceneEvalStats evaluateAllDirtyNodes();
    const geometry::BMesh* evaluatedMesh(NodeHandle node) const;
    const NodeEvalResult& lastEvalResult(NodeHandle node) const;

    SceneNodeData* getNode(NodeHandle node) noexcept;
    const SceneNodeData* getNode(NodeHandle node) const noexcept;
    std::vector<NodeHandle> nodes() const;

    void selectNode(NodeHandle node, bool additive = false);
    void deselectNode(NodeHandle node);
    void clearSelection() noexcept;
    void setActiveNode(NodeHandle node);
    const std::vector<NodeHandle>& selectedNodes() const noexcept { return selectedNodes_; }
    NodeHandle activeNode() const noexcept { return activeNode_; }
    bool isSelected(NodeHandle node) const noexcept;

    SceneRaycastHit raycast(const glm::vec3& rayOrigin, const glm::vec3& rayDir,
                            bool onlyVisibleAndSelectable = true);

    std::uint64_t sceneRevision() const noexcept { return sceneRevision_; }
    bool validateHierarchy() const;

private:
    struct NodeSlot {
        std::unique_ptr<SceneNodeData> data;
        std::uint32_t generation = 1;
        std::uint32_t nextFree = UINT32_MAX;
    };

    std::vector<NodeSlot> slots_;
    std::uint32_t freeHead_ = UINT32_MAX;
    std::vector<NodeHandle> selectedNodes_;
    NodeHandle activeNode_{};
    std::uint64_t sceneRevision_ = 1;

    void markDirtySubtree(NodeHandle node);
    void refreshLocalBounds(SceneNodeData& node, const geometry::BMesh& mesh);
    void markModifierDirty(NodeHandle node, bool includeSelf = true);
    void markDagDependents(NodeHandle source);
    std::uint64_t computeInputStamp(const SceneNodeData& node) const;
    std::uint32_t updateNodeRecursive(NodeHandle node, const glm::mat4& parentWorld);
    bool decomposeTransform(const glm::mat4& matrix, Transform& out) const noexcept;
    void removeSelection(NodeHandle node) noexcept;
    bool isDescendant(NodeHandle possibleDescendant, NodeHandle ancestor) const;
};

}  // namespace aether::scene
