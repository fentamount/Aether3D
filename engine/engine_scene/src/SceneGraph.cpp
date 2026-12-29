#include "aether/scene/SceneGraph.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <functional>
#include <optional>
#include <type_traits>
#include <variant>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "aether/geometry/Triangulation.hpp"

namespace aether::scene {
namespace {
constexpr std::uint32_t kInvalidIndex = UINT32_MAX;

float dot3(glm::vec3 a, glm::vec3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

glm::vec3 sub3(glm::vec3 a, glm::vec3 b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

glm::vec3 cross3(glm::vec3 a, glm::vec3 b) noexcept {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

glm::vec3 normalize3(glm::vec3 value) noexcept {
    const float lengthSquared = dot3(value, value);
    if (!(lengthSquared > 1.0e-30f) || !std::isfinite(lengthSquared)) return glm::vec3(0.0f);
    const float inverseLength = 1.0f / std::sqrt(lengthSquared);
    return {value.x * inverseLength, value.y * inverseLength, value.z * inverseLength};
}

float length3(glm::vec3 value) noexcept { return std::sqrt(dot3(value, value)); }

bool sameHandle(NodeHandle a, NodeHandle b) noexcept { return a.index == b.index && a.generation == b.generation; }

bool rayTriangle(const glm::vec3& origin, const glm::vec3& direction,
                 const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                 float& tOut, glm::vec3& normalOut) noexcept {
    const glm::vec3 edge1 = sub3(b, a);
    const glm::vec3 edge2 = sub3(c, a);
    const glm::vec3 p = cross3(direction, edge2);
    const double determinant = static_cast<double>(dot3(edge1, p));
    if (std::abs(determinant) < 1.0e-12) return false;
    const double inverseDeterminant = 1.0 / determinant;
    const glm::vec3 tVector = sub3(origin, a);
    const double u = static_cast<double>(dot3(tVector, p)) * inverseDeterminant;
    if (u < -1.0e-7 || u > 1.0 + 1.0e-7) return false;
    const glm::vec3 q = cross3(tVector, edge1);
    const double v = static_cast<double>(dot3(direction, q)) * inverseDeterminant;
    if (v < -1.0e-7 || u + v > 1.0 + 1.0e-7) return false;
    const double t = static_cast<double>(dot3(edge2, q)) * inverseDeterminant;
    if (!(t > 1.0e-7) || !std::isfinite(t) || t > std::numeric_limits<float>::max()) return false;
    tOut = static_cast<float>(t);
    normalOut = normalize3(cross3(edge1, edge2));
    return true;
}

std::uint64_t handleKey(NodeHandle handle) noexcept {
    return (static_cast<std::uint64_t>(handle.generation) << 32U) | handle.index;
}
}  // namespace

SceneNodeData* Scene::getNode(NodeHandle handle) noexcept {
    if (!handle.valid() || handle.index >= slots_.size()) return nullptr;
    NodeSlot& slot = slots_[handle.index];
    return slot.data && slot.generation == handle.generation ? slot.data.get() : nullptr;
}

const SceneNodeData* Scene::getNode(NodeHandle handle) const noexcept {
    if (!handle.valid() || handle.index >= slots_.size()) return nullptr;
    const NodeSlot& slot = slots_[handle.index];
    return slot.data && slot.generation == handle.generation ? slot.data.get() : nullptr;
}

NodeHandle Scene::createNode(const std::string& name, NodeKind kind, NodeHandle parent) {
    if (parent.valid() && getNode(parent) == nullptr) return {};
    std::uint32_t index = kInvalidIndex;
    if (freeHead_ != kInvalidIndex) {
        index = freeHead_;
        freeHead_ = slots_[index].nextFree;
        slots_[index].nextFree = kInvalidIndex;
    } else {
        if (slots_.size() >= static_cast<std::size_t>(kInvalidIndex)) return {};
        index = static_cast<std::uint32_t>(slots_.size());
        slots_.push_back({});
    }
    NodeSlot& slot = slots_[index];
    const NodeHandle handle{index, slot.generation};
    slot.data = std::make_unique<SceneNodeData>();
    slot.data->handle = handle;
    slot.data->name = name;
    slot.data->kind = kind;
    slot.data->parent = parent;
    slot.data->worldDirty = true;
    if (SceneNodeData* parentNode = getNode(parent)) parentNode->children.push_back(handle);
    ++sceneRevision_;
    return handle;
}

NodeHandle Scene::createMeshNode(const std::string& name, geometry::BMesh&& mesh, NodeHandle parent) {
    const NodeHandle handle = createNode(name, NodeKind::Mesh, parent);
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return {};
    node->baseMesh = std::make_unique<geometry::BMesh>(std::move(mesh));
    node->observedBaseRevision = node->baseMesh->revision();
    node->cachedBoundsRevision = 0;
    node->modifierDirty = true;
    syncNodeGpuCache(handle);
    return handle;
}

bool Scene::isDescendant(NodeHandle possibleDescendant, NodeHandle ancestor) const {
    const SceneNodeData* current = getNode(possibleDescendant);
    std::size_t depth = 0;
    while (current != nullptr && current->parent.valid()) {
        if (sameHandle(current->parent, ancestor)) return true;
        if (++depth > slots_.size()) return true; // Defensive cycle guard.
        current = getNode(current->parent);
    }
    return false;
}

bool Scene::decomposeTransform(const glm::mat4& matrix, Transform& out) const noexcept {
    glm::vec3 columns[3] = {
        {mat4Get(matrix, 0U, 0U), mat4Get(matrix, 0U, 1U), mat4Get(matrix, 0U, 2U)},
        {mat4Get(matrix, 1U, 0U), mat4Get(matrix, 1U, 1U), mat4Get(matrix, 1U, 2U)},
        {mat4Get(matrix, 2U, 0U), mat4Get(matrix, 2U, 1U), mat4Get(matrix, 2U, 2U)}
    };
    glm::vec3 scale{length3(columns[0]), length3(columns[1]), length3(columns[2])};
    if (!std::isfinite(scale.x) || !std::isfinite(scale.y) || !std::isfinite(scale.z)) return false;
    if (scale.x < 1.0e-12f || scale.y < 1.0e-12f || scale.z < 1.0e-12f) return false;
    const float orientation = dot3(cross3(columns[0], columns[1]), columns[2]);
    if (orientation < 0.0f) {
        scale.x = -scale.x;
        columns[0] = {-columns[0].x, -columns[0].y, -columns[0].z};
    }
    columns[0] = {columns[0].x / std::abs(scale.x), columns[0].y / std::abs(scale.x), columns[0].z / std::abs(scale.x)};
    columns[1] = {columns[1].x / scale.y, columns[1].y / scale.y, columns[1].z / scale.y};
    columns[2] = {columns[2].x / scale.z, columns[2].y / scale.z, columns[2].z / scale.z};
    if (std::abs(dot3(columns[0], columns[1])) > 1.0e-4f ||
        std::abs(dot3(columns[0], columns[2])) > 1.0e-4f ||
        std::abs(dot3(columns[1], columns[2])) > 1.0e-4f) return false;

    glm::mat4 rotationMatrix(1.0f);
    for (int column = 0; column < 3; ++column) {
        mat4Set(rotationMatrix, static_cast<std::uint32_t>(column), 0U, columns[column].x);
        mat4Set(rotationMatrix, static_cast<std::uint32_t>(column), 1U, columns[column].y);
        mat4Set(rotationMatrix, static_cast<std::uint32_t>(column), 2U, columns[column].z);
    }
    // Stable matrix-to-quaternion conversion, with column-major matrix access.
    const float m00 = mat4Get(rotationMatrix, 0U, 0U);
    const float m11 = mat4Get(rotationMatrix, 1U, 1U);
    const float m22 = mat4Get(rotationMatrix, 2U, 2U);
    Quat q;
    const float trace = m00 + m11 + m22;
    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (mat4Get(rotationMatrix, 1U, 2U) - mat4Get(rotationMatrix, 2U, 1U)) / s;
        q.y = (mat4Get(rotationMatrix, 2U, 0U) - mat4Get(rotationMatrix, 0U, 2U)) / s;
        q.z = (mat4Get(rotationMatrix, 0U, 1U) - mat4Get(rotationMatrix, 1U, 0U)) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        q.w = (mat4Get(rotationMatrix, 1U, 2U) - mat4Get(rotationMatrix, 2U, 1U)) / s;
        q.x = 0.25f * s;
        q.y = (mat4Get(rotationMatrix, 1U, 0U) + mat4Get(rotationMatrix, 0U, 1U)) / s;
        q.z = (mat4Get(rotationMatrix, 2U, 0U) + mat4Get(rotationMatrix, 0U, 2U)) / s;
    } else if (m11 > m22) {
        const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        q.w = (mat4Get(rotationMatrix, 2U, 0U) - mat4Get(rotationMatrix, 0U, 2U)) / s;
        q.x = (mat4Get(rotationMatrix, 1U, 0U) + mat4Get(rotationMatrix, 0U, 1U)) / s;
        q.y = 0.25f * s;
        q.z = (mat4Get(rotationMatrix, 2U, 1U) + mat4Get(rotationMatrix, 1U, 2U)) / s;
    } else {
        const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        q.w = (mat4Get(rotationMatrix, 0U, 1U) - mat4Get(rotationMatrix, 1U, 0U)) / s;
        q.x = (mat4Get(rotationMatrix, 2U, 0U) + mat4Get(rotationMatrix, 0U, 2U)) / s;
        q.y = (mat4Get(rotationMatrix, 2U, 1U) + mat4Get(rotationMatrix, 1U, 2U)) / s;
        q.z = 0.25f * s;
    }
    out.position = {mat4Get(matrix, 3U, 0U), mat4Get(matrix, 3U, 1U), mat4Get(matrix, 3U, 2U)};
    out.rotation = q.normalized();
    out.scale = scale;
    return true;
}

bool Scene::setParent(NodeHandle childHandle, NodeHandle newParent, bool keepWorldTransform) {
    SceneNodeData* child = getNode(childHandle);
    SceneNodeData* newParentNode = getNode(newParent);
    if (child == nullptr || (newParent.valid() && newParentNode == nullptr)) return false;
    if (sameHandle(childHandle, newParent)) return false;
    if (newParent.valid() && isDescendant(newParent, childHandle)) return false;
    if (sameHandle(child->parent, newParent)) return true;

    glm::mat4 oldWorld(1.0f);
    Transform replacement = child->localTransform;
    if (keepWorldTransform) {
        updateWorldTransforms();
        oldWorld = child->worldMatrix;
        glm::mat4 parentInverse(1.0f);
        if (newParentNode != nullptr) {
            if (!mat4TryInverse(newParentNode->worldMatrix, parentInverse)) return false;
        }
        const glm::mat4 newLocal = mat4Mul(parentInverse, oldWorld);
        if (!decomposeTransform(newLocal, replacement)) return false;
    }

    if (SceneNodeData* oldParent = getNode(child->parent)) {
        std::erase_if(oldParent->children, [&](NodeHandle value) { return sameHandle(value, childHandle); });
    }
    child->parent = newParent;
    if (newParentNode != nullptr) newParentNode->children.push_back(childHandle);
    if (keepWorldTransform) child->localTransform = replacement;
    markDirtySubtree(childHandle);
    std::vector<NodeHandle> transformAffected{childHandle};
    while (!transformAffected.empty()) {
        const NodeHandle changed = transformAffected.back();
        transformAffected.pop_back();
        SceneNodeData* changedNode = getNode(changed);
        if (changedNode == nullptr) continue;
        for (const ModifierEntry& entry : changedNode->modifierStack) {
            if (entry.enabled && std::holds_alternative<BooleanModifierParams>(entry.params) &&
                std::get<BooleanModifierParams>(entry.params).useWorldSpaceTransform) {
                markModifierDirty(changed);
                break;
            }
        }
        markDagDependents(changed);
        for (NodeHandle descendant : changedNode->children) transformAffected.push_back(descendant);
    }
    ++sceneRevision_;
    return true;
}

void Scene::markDirtySubtree(NodeHandle handle) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return;
    std::vector<NodeHandle> stack{handle};
    std::unordered_set<std::uint64_t> visited;
    while (!stack.empty()) {
        const NodeHandle currentHandle = stack.back();
        stack.pop_back();
        if (!visited.insert(handleKey(currentHandle)).second) continue;
        SceneNodeData* current = getNode(currentHandle);
        if (current == nullptr) continue;
        current->worldDirty = true;
        for (NodeHandle child : current->children) stack.push_back(child);
    }
}

bool Scene::setLocalTransform(NodeHandle handle, const Transform& transform) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    node->localTransform = transform;
    node->localTransform.rotation = transform.rotation.normalized();
    markDirtySubtree(handle);
    std::vector<NodeHandle> transformAffected{handle};
    while (!transformAffected.empty()) {
        const NodeHandle changed = transformAffected.back();
        transformAffected.pop_back();
        SceneNodeData* changedNode = getNode(changed);
        if (changedNode == nullptr) continue;
        for (const ModifierEntry& entry : changedNode->modifierStack) {
            if (entry.enabled && std::holds_alternative<BooleanModifierParams>(entry.params) &&
                std::get<BooleanModifierParams>(entry.params).useWorldSpaceTransform) {
                markModifierDirty(changed);
                break;
            }
        }
        markDagDependents(changed);
        for (NodeHandle descendant : changedNode->children) transformAffected.push_back(descendant);
    }
    ++sceneRevision_;
    return true;
}

bool Scene::setLocalPosition(NodeHandle handle, glm::vec3 position) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    Transform updated = node->localTransform;
    updated.position = position;
    return setLocalTransform(handle, updated);
}

bool Scene::setLocalRotation(NodeHandle handle, Quat rotation) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    Transform updated = node->localTransform;
    updated.rotation = rotation;
    return setLocalTransform(handle, updated);
}

bool Scene::setLocalScale(NodeHandle handle, glm::vec3 scale) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    Transform updated = node->localTransform;
    updated.scale = scale;
    return setLocalTransform(handle, updated);
}

void Scene::refreshLocalBounds(SceneNodeData& node, const geometry::BMesh& mesh) {
    if (node.cachedBoundsMesh == &mesh && node.cachedBoundsRevision == mesh.revision()) return;
    node.localBounds = {};
    for (const geometry::BMVert* vertex : mesh.vertices()) {
        if (vertex == nullptr) continue;
        node.localBounds.expand({static_cast<float>(vertex->co.x),
                                 static_cast<float>(vertex->co.y),
                                 static_cast<float>(vertex->co.z)});
    }
    node.cachedBoundsRevision = mesh.revision();
    node.cachedBoundsMesh = &mesh;
    node.worldDirty = true;
}

std::uint32_t Scene::updateNodeRecursive(NodeHandle handle, const glm::mat4& parentWorld) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return 0;
    std::uint32_t updated = 0;
    if (node->worldDirty) {
        node->worldMatrix = mat4Mul(parentWorld, node->localTransform.toLocalMatrix());
        node->hasValidInverse = mat4TryInverse(node->worldMatrix, node->inverseWorldMatrix);
        if (!node->hasValidInverse) node->inverseWorldMatrix = glm::mat4(1.0f);
        node->worldBounds = transformAabb(node->localBounds, node->worldMatrix);
        node->worldDirty = false;
        ++updated;
    }
    const glm::mat4 currentWorld = node->worldMatrix;
    const std::vector<NodeHandle> children = node->children;
    for (NodeHandle child : children) updated += updateNodeRecursive(child, currentWorld);
    return updated;
}

std::uint32_t Scene::updateWorldTransforms() {
    std::uint32_t updated = 0;
    for (std::uint32_t index = 0; index < slots_.size(); ++index) {
        const NodeSlot& slot = slots_[index];
        if (!slot.data || slot.data->parent.valid()) continue;
        updated += updateNodeRecursive(slot.data->handle, glm::mat4(1.0f));
    }
    return updated;
}

const glm::mat4& Scene::worldMatrix(NodeHandle handle) {
    static const glm::mat4 identity(1.0f);
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return identity;
    updateWorldTransforms();
    return node->worldMatrix;
}

const Aabb& Scene::worldBounds(NodeHandle handle) {
    static const Aabb invalidBounds{};
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return invalidBounds;
    (void)evaluateNode(handle);
    const geometry::BMesh* mesh = evaluatedMesh(handle);
    if (mesh == nullptr) return invalidBounds;
    refreshLocalBounds(*node, *mesh);
    updateWorldTransforms();
    return node->worldBounds;
}

geometry::GpuCacheStats Scene::syncNodeGpuCache(NodeHandle handle) {
    geometry::GpuCacheStats stats;
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return stats;
    (void)evaluateNode(handle);
    const geometry::BMesh* mesh = evaluatedMesh(handle);
    if (mesh == nullptr) return stats;
    node->gpuCache.setActiveUvLayer(node->activeUvLayer);
    stats = node->gpuCache.sync(*mesh);
    refreshLocalBounds(*node, *mesh);
    updateWorldTransforms();
    return stats;
}


void Scene::markDagDependents(NodeHandle source) {
    std::vector<NodeHandle> queue{source};
    std::unordered_set<std::uint64_t> visited;
    visited.insert(handleKey(source));
    while (!queue.empty()) {
        const NodeHandle changed = queue.back();
        queue.pop_back();
        for (const NodeSlot& slot : slots_) {
            if (!slot.data) continue;
            SceneNodeData& target = *slot.data;
            bool depends = false;
            for (const ModifierEntry& entry : target.modifierStack) {
                if (!entry.enabled || !std::holds_alternative<BooleanModifierParams>(entry.params)) continue;
                if (std::get<BooleanModifierParams>(entry.params).operandNode == changed) {
                    depends = true;
                    break;
                }
            }
            if (!depends) continue;
            target.modifierDirty = true;
            const std::uint64_t key = handleKey(target.handle);
            if (visited.insert(key).second) queue.push_back(target.handle);
        }
    }
}

void Scene::markModifierDirty(NodeHandle handle, bool includeSelf) {
    if (includeSelf) {
        SceneNodeData* node = getNode(handle);
        if (node != nullptr) node->modifierDirty = true;
    }
    markDagDependents(handle);
}

std::uint64_t Scene::computeInputStamp(const SceneNodeData& node) const {
    std::uint64_t stamp = 0xcbf29ce484222325ULL;
    auto combine = [&](std::uint64_t value) {
        stamp ^= value + 0x9e3779b97f4a7c15ULL + (stamp << 6U) + (stamp >> 2U);
    };
    combine(node.baseMesh ? node.baseMesh->revision() : 0U);
    combine(node.baseMesh ? node.baseMesh->topologyRevision() : 0U);
    combine(node.modifierStack.size());
    for (const ModifierEntry& entry : node.modifierStack) {
        combine(entry.id);
        combine(entry.enabled ? 1U : 0U);
        combine(entry.params.index());
        if (std::holds_alternative<BooleanModifierParams>(entry.params)) {
            const NodeHandle operand = std::get<BooleanModifierParams>(entry.params).operandNode;
            combine(operand.index);
            combine(operand.generation);
            const SceneNodeData* operandData = getNode(operand);
            combine(operandData ? operandData->evaluationRevision : 0U);
            if (operandData && std::get<BooleanModifierParams>(entry.params).useWorldSpaceTransform) {
                for (std::uint32_t column = 0; column < 4U; ++column)
                    for (std::uint32_t row = 0; row < 4U; ++row)
                        combine(std::bit_cast<std::uint32_t>(mat4Get(operandData->worldMatrix, column, row)));
            }
        }
    }
    return stamp;
}

std::uint64_t Scene::addModifier(NodeHandle handle, const std::string& name,
                                const ModifierParams& params, bool enabled) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || node->kind != NodeKind::Mesh || !node->baseMesh) return 0;
    const std::uint64_t id = node->nextModifierId++;
    node->modifierStack.push_back({id, name, enabled, params});
    markModifierDirty(handle);
    ++sceneRevision_;
    return id;
}

bool Scene::removeModifier(NodeHandle handle, std::uint64_t modifierId) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || node->kind != NodeKind::Mesh) return false;
    const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
        [&](const ModifierEntry& entry) { return entry.id == modifierId; });
    if (it == node->modifierStack.end()) return false;
    node->modifierStack.erase(it);
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::setModifierEnabled(NodeHandle handle, std::uint64_t modifierId, bool enabled) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
        [&](const ModifierEntry& entry) { return entry.id == modifierId; });
    if (it == node->modifierStack.end()) return false;
    if (it->enabled == enabled) return true;
    it->enabled = enabled;
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::updateModifierParams(NodeHandle handle, std::uint64_t modifierId,
                                const ModifierParams& params) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
        [&](const ModifierEntry& entry) { return entry.id == modifierId; });
    if (it == node->modifierStack.end()) return false;
    it->params = params;
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::moveModifier(NodeHandle handle, std::uint64_t modifierId, std::size_t newIndex) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || newIndex >= node->modifierStack.size()) return false;
    const auto it = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
        [&](const ModifierEntry& entry) { return entry.id == modifierId; });
    if (it == node->modifierStack.end()) return false;
    const std::size_t oldIndex = static_cast<std::size_t>(std::distance(node->modifierStack.begin(), it));
    if (oldIndex == newIndex) return true;
    ModifierEntry entry = std::move(*it);
    node->modifierStack.erase(node->modifierStack.begin() + static_cast<std::ptrdiff_t>(oldIndex));
    node->modifierStack.insert(node->modifierStack.begin() + static_cast<std::ptrdiff_t>(newIndex),
                               std::move(entry));
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

const std::vector<ModifierEntry>& Scene::modifiers(NodeHandle handle) const {
    static const std::vector<ModifierEntry> empty;
    const SceneNodeData* node = getNode(handle);
    return node == nullptr ? empty : node->modifierStack;
}

bool Scene::setNodeActiveUvLayer(NodeHandle handle, std::optional<std::uint32_t> layerIndex) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->baseMesh) return false;
    node->activeUvLayer = layerIndex;
    node->gpuCache.setActiveUvLayer(layerIndex);
    return true;
}

std::optional<std::uint32_t> Scene::nodeActiveUvLayer(NodeHandle handle) const {
    const SceneNodeData* node = getNode(handle);
    return node == nullptr ? std::nullopt : node->activeUvLayer;
}

void Scene::notifyBaseMeshModified(NodeHandle handle) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->baseMesh) return;
    node->observedBaseRevision = node->baseMesh->revision();
    node->cachedBoundsMesh = nullptr;
    markModifierDirty(handle);
    ++sceneRevision_;
}

const geometry::BMesh* Scene::evaluatedMesh(NodeHandle handle) const {
    const SceneNodeData* node = getNode(handle);
    if (node == nullptr) return nullptr;
    return node->evaluatedMesh ? node->evaluatedMesh.get() : node->baseMesh.get();
}

const NodeEvalResult& Scene::lastEvalResult(NodeHandle handle) const {
    static const NodeEvalResult empty{};
    const SceneNodeData* node = getNode(handle);
    return node == nullptr ? empty : node->evalResult;
}

NodeEvalResult Scene::evaluateNode(NodeHandle requested) {
    updateWorldTransforms();
    SceneNodeData* requestedNode = getNode(requested);
    if (requestedNode == nullptr) {
        NodeEvalResult invalid;
        invalid.hasErrors = true;
        invalid.errors.push_back({0, "Scene", "Cannot evaluate a stale node handle"});
        return invalid;
    }

    std::unordered_map<std::uint64_t, std::uint8_t> colors;
    bool cycleDetected = false;
    std::function<NodeEvalResult(NodeHandle)> evaluateRecursive;
    evaluateRecursive = [&](NodeHandle handle) -> NodeEvalResult {
        SceneNodeData* node = getNode(handle);
        if (node == nullptr) return NodeEvalResult{false, true, false, 0,
            {{0, "Dependency", "Dependency node handle is stale"}}};
        const std::uint64_t key = handleKey(handle);
        const std::uint8_t color = colors[key];
        if (color == 1U) {
            cycleDetected = true;
            return NodeEvalResult{false, true, false, 0,
                {{0, "Dependency", "Dependency cycle detected"}}};
        }
        if (color == 2U) return node->evalResult;
        colors[key] = 1U;

        std::unordered_set<std::uint64_t> cyclicModifierIds;
        for (const ModifierEntry& entry : node->modifierStack) {
            if (!entry.enabled || !std::holds_alternative<BooleanModifierParams>(entry.params)) continue;
            const NodeHandle operand = std::get<BooleanModifierParams>(entry.params).operandNode;
            if (!operand.valid() || getNode(operand) == nullptr) continue;
            if (operand == handle || colors[handleKey(operand)] == 1U) {
                cyclicModifierIds.insert(entry.id);
                cycleDetected = true;
                continue;
            }
            (void)evaluateRecursive(operand);
        }
        colors[key] = 2U;

        if (node->baseMesh && node->observedBaseRevision != node->baseMesh->revision()) {
            node->observedBaseRevision = node->baseMesh->revision();
            node->cachedBoundsMesh = nullptr;
            node->modifierDirty = true;
            markDagDependents(handle);
        }

        const std::uint64_t inputStamp = computeInputStamp(*node);
        if (!node->modifierDirty && node->evaluationInputStamp == inputStamp) {
            node->evalResult.reusedCache = true;
            return node->evalResult;
        }

        NodeEvalResult result;
        result.ok = true;
        bool hasEnabled = false;
        for (const ModifierEntry& entry : node->modifierStack)
            if (entry.enabled) { hasEnabled = true; break; }

        if (!node->baseMesh) {
            result.ok = false;
            result.hasErrors = true;
            result.errors.push_back({0, "Modifier Stack", "Mesh node has no base mesh"});
        } else if (!hasEnabled) {
            node->evaluatedMesh.reset();
        } else {
            geometry::BMesh working = node->baseMesh->clone();
            for (const ModifierEntry& entry : node->modifierStack) {
                if (!entry.enabled) continue;
                if (cyclicModifierIds.contains(entry.id)) {
                    result.hasErrors = true;
                    result.errors.push_back({entry.id, entry.name, "Dependency cycle detected"});
                    continue;
                }
                std::string error;
                if (!executeModifier(entry, working, *this, handle, error)) {
                    result.hasErrors = true;
                    result.errors.push_back({entry.id, entry.name,
                        error.empty() ? "Modifier evaluation failed" : error});
                    continue;
                }
                ++result.executedModifiers;
            }
            node->evaluatedMesh = std::make_unique<geometry::BMesh>(std::move(working));
        }
        result.ok = !result.hasErrors;
        result.reusedCache = false;
        node->evalResult = result;
        node->modifierDirty = false;
        node->evaluationInputStamp = inputStamp;
        node->observedBaseRevision = node->baseMesh ? node->baseMesh->revision() : 0U;
        ++node->evaluationRevision;
        node->cachedBoundsMesh = nullptr;
        markDagDependents(handle);
        return node->evalResult;
    };

    NodeEvalResult result = evaluateRecursive(requested);
    if (cycleDetected && !result.hasErrors) {
        result.hasErrors = true;
        result.ok = false;
        result.errors.push_back({0, "Dependency Graph", "Dependency cycle detected"});
        requestedNode->evalResult = result;
    }
    return result;
}

SceneEvalStats Scene::evaluateAllDirtyNodes() {
    updateWorldTransforms();
    std::unordered_map<std::uint64_t, std::uint64_t> revisionsBefore;
    for (NodeHandle handle : nodes()) {
        const SceneNodeData* node = getNode(handle);
        if (node != nullptr) revisionsBefore.emplace(handleKey(handle), node->evaluationRevision);
    }
    for (NodeHandle handle : nodes()) (void)evaluateNode(handle);

    SceneEvalStats stats;
    for (NodeHandle handle : nodes()) {
        const SceneNodeData* node = getNode(handle);
        if (node == nullptr) continue;
        const auto before = revisionsBefore.find(handleKey(handle));
        if (before == revisionsBefore.end() || before->second != node->evaluationRevision) ++stats.evaluatedNodes;
        else ++stats.cachedNodes;
        for (const ModifierEvalError& error : node->evalResult.errors) {
            if (error.message.find("cycle") != std::string::npos ||
                error.message.find("Cycle") != std::string::npos) ++stats.cycleErrors;
            else ++stats.failedModifiers;
        }
    }
    return stats;
}

bool Scene::applyTopModifier(NodeHandle handle) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->baseMesh || node->modifierStack.empty()) return false;
    const ModifierEntry entry = node->modifierStack.front();
    if (!entry.enabled) {
        node->modifierStack.erase(node->modifierStack.begin());
        markModifierDirty(handle);
        ++sceneRevision_;
        return true;
    }
    if (std::holds_alternative<BooleanModifierParams>(entry.params)) {
        const NodeHandle operand = std::get<BooleanModifierParams>(entry.params).operandNode;
        if (operand == handle) return false;
        if (getNode(operand) != nullptr) (void)evaluateNode(operand);
    }
    geometry::BMesh baked = node->baseMesh->clone();
    std::string error;
    if (!executeModifier(entry, baked, *this, handle, error)) return false;
    node->baseMesh = std::make_unique<geometry::BMesh>(std::move(baked));
    node->modifierStack.erase(node->modifierStack.begin());
    node->evaluatedMesh.reset();
    node->observedBaseRevision = node->baseMesh->revision();
    node->cachedBoundsMesh = nullptr;
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::replaceBaseMesh(NodeHandle handle, geometry::BMesh&& mesh) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || node->kind != NodeKind::Mesh) return false;
    node->baseMesh = std::make_unique<geometry::BMesh>(std::move(mesh));
    node->evaluatedMesh.reset();
    node->observedBaseRevision = node->baseMesh->revision();
    node->cachedBoundsMesh = nullptr;
    node->cachedBoundsRevision = 0;
    node->gpuCache.invalidate();
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::restoreModifierAt(NodeHandle handle, std::size_t index, ModifierEntry entry) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || node->kind != NodeKind::Mesh || !node->baseMesh ||
        index > node->modifierStack.size() || entry.id == 0) return false;
    const auto duplicate = std::find_if(node->modifierStack.begin(), node->modifierStack.end(),
        [&](const ModifierEntry& current) { return current.id == entry.id; });
    if (duplicate != node->modifierStack.end()) return false;
    node->modifierStack.insert(node->modifierStack.begin() + static_cast<std::ptrdiff_t>(index),
                               std::move(entry));
    node->nextModifierId = std::max(node->nextModifierId, node->modifierStack.back().id + 1U);
    for (const ModifierEntry& item : node->modifierStack)
        node->nextModifierId = std::max(node->nextModifierId, item.id + 1U);
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::replaceModifierStack(NodeHandle handle, const std::vector<ModifierEntry>& entries) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || node->kind != NodeKind::Mesh || !node->baseMesh) return false;
    node->modifierStack = entries;
    node->nextModifierId = 1;
    for (const ModifierEntry& entry : node->modifierStack)
        node->nextModifierId = std::max(node->nextModifierId, entry.id + 1U);
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

bool Scene::applyAllModifiers(NodeHandle handle) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->baseMesh) return false;
    const NodeEvalResult evaluated = evaluateNode(handle);
    if (evaluated.hasErrors || !evaluated.ok) return false;
    const geometry::BMesh* resultMesh = evaluatedMesh(handle);
    if (resultMesh == nullptr) return false;
    node->baseMesh = std::make_unique<geometry::BMesh>(resultMesh->clone());
    node->modifierStack.clear();
    node->evaluatedMesh.reset();
    node->observedBaseRevision = node->baseMesh->revision();
    node->cachedBoundsMesh = nullptr;
    markModifierDirty(handle);
    ++sceneRevision_;
    return true;
}

std::vector<NodeHandle> Scene::nodes() const {
    std::vector<NodeHandle> result;
    result.reserve(slots_.size());
    for (const NodeSlot& slot : slots_)
        if (slot.data) result.push_back(slot.data->handle);
    return result;
}

void Scene::removeSelection(NodeHandle handle) noexcept {
    std::erase_if(selectedNodes_, [&](NodeHandle value) { return sameHandle(value, handle); });
    if (sameHandle(activeNode_, handle)) activeNode_ = selectedNodes_.empty() ? NodeHandle{} : selectedNodes_.back();
}

bool Scene::destroyNode(NodeHandle handle, bool recursive) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr) return false;
    const NodeHandle oldParent = node->parent;
    markDagDependents(handle);
    if (!recursive) {
        const std::vector<NodeHandle> children = node->children;
        for (NodeHandle child : children) {
            if (!setParent(child, oldParent, true)) {
                // A singular parent cannot preserve world coordinates; reparent to root
                // rather than leaving children attached to a node that is about to die.
                if (!setParent(child, {}, false)) return false;
            }
        }
    } else {
        const std::vector<NodeHandle> children = node->children;
        for (NodeHandle child : children) destroyNode(child, true);
    }

    if (SceneNodeData* parent = getNode(oldParent))
        std::erase_if(parent->children, [&](NodeHandle value) { return sameHandle(value, handle); });
    removeSelection(handle);
    NodeSlot& slot = slots_[handle.index];
    slot.data.reset();
    ++slot.generation;
    if (slot.generation == 0) ++slot.generation;
    slot.nextFree = freeHead_;
    freeHead_ = handle.index;
    ++sceneRevision_;
    return true;
}

void Scene::selectNode(NodeHandle handle, bool additive) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->selectable) return;
    if (!additive) selectedNodes_.clear();
    if (!isSelected(handle)) selectedNodes_.push_back(handle);
    activeNode_ = handle;
}

void Scene::deselectNode(NodeHandle handle) {
    removeSelection(handle);
}

void Scene::clearSelection() noexcept {
    selectedNodes_.clear();
    activeNode_ = {};
}

void Scene::setActiveNode(NodeHandle handle) {
    SceneNodeData* node = getNode(handle);
    if (node == nullptr || !node->selectable) return;
    if (!isSelected(handle)) selectedNodes_.push_back(handle);
    activeNode_ = handle;
}

bool Scene::isSelected(NodeHandle handle) const noexcept {
    return std::any_of(selectedNodes_.begin(), selectedNodes_.end(),
        [&](NodeHandle selected) { return sameHandle(selected, handle); });
}

SceneRaycastHit Scene::raycast(const glm::vec3& rayOrigin, const glm::vec3& rayDir,
                               bool onlyVisibleAndSelectable) {
    SceneRaycastHit best;
    const float directionLength = length3(rayDir);
    if (!(directionLength > 1.0e-20f) || !std::isfinite(directionLength)) return best;
    updateWorldTransforms();
    float bestParameter = std::numeric_limits<float>::infinity();
    for (NodeHandle handle : nodes()) {
        SceneNodeData* node = getNode(handle);
        if (node == nullptr || !node->baseMesh) continue;
        if (onlyVisibleAndSelectable && (!node->visible || !node->selectable)) continue;
        (void)evaluateNode(handle);
        const geometry::BMesh* hitMesh = evaluatedMesh(handle);
        if (hitMesh == nullptr) continue;
        refreshLocalBounds(*node, *hitMesh);
        updateWorldTransforms();
        if (!node->hasValidInverse || !node->worldBounds.valid) continue;
        float boxMin = 0.0f;
        float boxMax = 0.0f;
        if (!intersectRayAabb(rayOrigin, rayDir, node->worldBounds, boxMin, boxMax)) continue;
        const glm::vec3 localOrigin = mat4TransformPoint(node->inverseWorldMatrix, rayOrigin);
        const glm::vec3 localDirection = mat4TransformVector(node->inverseWorldMatrix, rayDir);
        if (!(length3(localDirection) > 1.0e-20f)) continue;

        for (const geometry::BMFace* face : hitMesh->faces()) {
            if (face == nullptr || !face->loop) continue;
            std::vector<std::array<geometry::BMVert*, 3>> triangles;
            if (!geometry::triangulateFaceEarClip(*face, triangles)) continue;
            for (const auto& triangle : triangles) {
                const glm::vec3 a{static_cast<float>(triangle[0]->co.x),
                                  static_cast<float>(triangle[0]->co.y),
                                  static_cast<float>(triangle[0]->co.z)};
                const glm::vec3 b{static_cast<float>(triangle[1]->co.x),
                                  static_cast<float>(triangle[1]->co.y),
                                  static_cast<float>(triangle[1]->co.z)};
                const glm::vec3 c{static_cast<float>(triangle[2]->co.x),
                                  static_cast<float>(triangle[2]->co.y),
                                  static_cast<float>(triangle[2]->co.z)};
                float parameter = 0.0f;
                glm::vec3 localNormal{0.0f};
                if (!rayTriangle(localOrigin, localDirection, a, b, c, parameter, localNormal)) continue;
                if (parameter > bestParameter) continue;
                const glm::vec3 localHit{
                    localOrigin.x + localDirection.x * parameter,
                    localOrigin.y + localDirection.y * parameter,
                    localOrigin.z + localDirection.z * parameter};
                const glm::vec3 worldHit = mat4TransformPoint(node->worldMatrix, localHit);
                const glm::mat4 inverseTranspose = mat4Transpose(node->inverseWorldMatrix);
                glm::vec3 worldNormal = normalize3(mat4TransformVector(inverseTranspose, localNormal));
                if (dot3(worldNormal, rayDir) > 0.0f)
                    worldNormal = {-worldNormal.x, -worldNormal.y, -worldNormal.z};
                bestParameter = parameter;
                best.hit = true;
                best.node = handle;
                best.face = hitMesh->handle(face);
                best.worldPoint = worldHit;
                best.worldNormal = worldNormal;
                best.distance = length3(sub3(worldHit, rayOrigin));
            }
        }
    }
    return best;
}

bool Scene::validateHierarchy() const {
    std::unordered_map<std::uint64_t, std::uint32_t> childOccurrences;
    std::vector<std::uint8_t> color(slots_.size(), 0U);
    for (const NodeSlot& slot : slots_) {
        if (!slot.data) continue;
        const SceneNodeData& node = *slot.data;
        if (node.handle.index >= slots_.size() || node.handle.generation != slot.generation) return false;
        if (node.parent.valid()) {
            const SceneNodeData* parent = getNode(node.parent);
            if (parent == nullptr) return false;
            const std::size_t occurrence = static_cast<std::size_t>(std::count_if(
                parent->children.begin(), parent->children.end(),
                [&](NodeHandle child) { return sameHandle(child, node.handle); }));
            if (occurrence != 1U) return false;
        }
        std::unordered_set<std::uint64_t> localChildren;
        for (NodeHandle childHandle : node.children) {
            const SceneNodeData* child = getNode(childHandle);
            if (child == nullptr || !sameHandle(child->parent, node.handle)) return false;
            const std::uint64_t key = handleKey(childHandle);
            if (!localChildren.insert(key).second) return false;
            ++childOccurrences[key];
        }
    }
    for (const NodeSlot& slot : slots_) {
        if (!slot.data) continue;
        const std::uint32_t index = slot.data->handle.index;
        if (color[index] != 0U) continue;
        std::vector<std::pair<NodeHandle, bool>> stack{{slot.data->handle, false}};
        while (!stack.empty()) {
            const auto [handle, exiting] = stack.back();
            stack.pop_back();
            if (!handle.valid() || handle.index >= slots_.size()) return false;
            if (exiting) {
                color[handle.index] = 2U;
                continue;
            }
            if (color[handle.index] == 1U) return false;
            if (color[handle.index] == 2U) continue;
            const SceneNodeData* node = getNode(handle);
            if (node == nullptr) return false;
            color[handle.index] = 1U;
            stack.emplace_back(handle, true);
            for (NodeHandle child : node->children) stack.emplace_back(child, false);
        }
    }
    for (NodeHandle selected : selectedNodes_) if (getNode(selected) == nullptr) return false;
    if (activeNode_.valid() && getNode(activeNode_) == nullptr) return false;
    return true;
}

}  // namespace aether::scene
