#include "aether/scene/ModifierStack.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "aether/scene/SceneGraph.hpp"

namespace aether::scene {
namespace {

float dot3(const glm::vec3& a, const glm::vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

glm::vec3 normalize3(glm::vec3 v) noexcept {
    const float lengthSquared = dot3(v, v);
    if (!(lengthSquared > 1.0e-24f) || !std::isfinite(lengthSquared)) return glm::vec3(0.0f);
    const float inverseLength = 1.0f / std::sqrt(lengthSquared);
    return {v.x * inverseLength, v.y * inverseLength, v.z * inverseLength};
}

glm::vec3 faceNormal(const geometry::BMFace& face) noexcept {
    return normalize3({static_cast<float>(face.normal.x), static_cast<float>(face.normal.y),
                       static_cast<float>(face.normal.z)});
}

std::vector<geometry::FaceHandle> filteredFaces(const geometry::BMesh& mesh,
                                                 FaceFilterMode filter,
                                                 glm::vec3 target, float minimumDot) {
    std::vector<geometry::FaceHandle> result;
    const glm::vec3 normalTarget = normalize3(target);
    for (geometry::BMFace* face : mesh.faces()) {
        if (face == nullptr) continue;
        if (filter == FaceFilterMode::NormalDirection &&
            dot3(faceNormal(*face), normalTarget) < minimumDot) continue;
        result.push_back(mesh.handle(face));
    }
    return result;
}

std::vector<geometry::EdgeHandle> filteredEdges(const geometry::BMesh& mesh,
                                                 const BevelModifierParams& params) {
    std::vector<geometry::EdgeHandle> result;
    const float threshold = std::clamp(params.sharpAngleRadians, 0.0f, 3.14159265f);
    for (geometry::BMEdge* edge : mesh.edges()) {
        if (edge == nullptr || edge->radialCount != 2 || edge->radial == nullptr) continue;
        if (params.filter == EdgeFilterMode::SharpAngle) {
            const geometry::BMLoop* first = edge->radial;
            const geometry::BMLoop* second = first->radialNext;
            if (second == nullptr || second == first) continue;
            const float cosine = std::clamp(dot3(faceNormal(*first->face), faceNormal(*second->face)), -1.0f, 1.0f);
            const float angle = std::acos(cosine);
            if (angle < threshold) continue;
        }
        result.push_back(mesh.handle(edge));
    }
    return result;
}

float determinant3(const glm::mat4& matrix) noexcept {
    const float a00 = mat4Get(matrix, 0U, 0U);
    const float a01 = mat4Get(matrix, 1U, 0U);
    const float a02 = mat4Get(matrix, 2U, 0U);
    const float a10 = mat4Get(matrix, 0U, 1U);
    const float a11 = mat4Get(matrix, 1U, 1U);
    const float a12 = mat4Get(matrix, 2U, 1U);
    const float a20 = mat4Get(matrix, 0U, 2U);
    const float a21 = mat4Get(matrix, 1U, 2U);
    const float a22 = mat4Get(matrix, 2U, 2U);
    return a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) +
           a02 * (a10 * a21 - a11 * a20);
}

}  // namespace

ModifierType ModifierEntry::type() const noexcept {
    return static_cast<ModifierType>(params.index());
}

bool cloneTransformedMesh(const geometry::BMesh& source, const glm::mat4& relativeMatrix,
                          geometry::BMesh& output, std::string& error) {
    const float det = determinant3(relativeMatrix);
    if (!std::isfinite(det) || std::abs(det) < 1.0e-12f) {
        error = "World-space Boolean operand transform is singular (determinant near zero)";
        return false;
    }

    geometry::BMesh transformed = source.clone();
    const std::vector<geometry::BMVert*> vertices = transformed.vertices();
    for (geometry::BMVert* vertex : vertices) {
        if (vertex == nullptr) continue;
        const glm::vec3 local{static_cast<float>(vertex->co.x), static_cast<float>(vertex->co.y),
                              static_cast<float>(vertex->co.z)};
        const glm::vec3 world = mat4TransformPoint(relativeMatrix, local);
        if (!std::isfinite(world.x) || !std::isfinite(world.y) || !std::isfinite(world.z)) {
            error = "World-space Boolean operand transform produced a non-finite vertex";
            return false;
        }
        transformed.setVertex(*vertex, {world.x, world.y, world.z});
    }

    if (det < 0.0f) {
        std::vector<geometry::FaceHandle> faces;
        for (geometry::BMFace* face : transformed.faces()) faces.push_back(transformed.handle(face));
        for (geometry::FaceHandle handle : faces) {
            if (!transformed.flipFaceWinding(handle)) {
                error = "Failed to reverse mirrored Boolean operand winding";
                return false;
            }
        }
    }
    // recalcNormalsConsistent returns whether it had to flip any faces; false
    // is the normal success case when the transformed winding is already coherent.
    (void)transformed.recalcNormalsConsistent();
    for (geometry::BMFace* face : transformed.faces()) {
        if (face == nullptr || face->loop == nullptr) continue;
        glm::dvec3 normal{0.0};
        const geometry::BMLoop* loop = face->loop;
        for (std::uint32_t i = 0; i < face->degree; ++i) {
            const glm::dvec3& a = loop->vert->co;
            const glm::dvec3& b = loop->next->vert->co;
            normal.x += (a.y - b.y) * (a.z + b.z);
            normal.y += (a.z - b.z) * (a.x + b.x);
            normal.z += (a.x - b.x) * (a.y + b.y);
            loop = loop->next;
        }
        const double length = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
        if (!(length > 1.0e-24) || !std::isfinite(length)) {
            error = "Transformed Boolean operand contains a degenerate face";
            return false;
        }
        face->normal = {normal.x / length, normal.y / length, normal.z / length};
        transformed.markFaceDirty(*face);
    }
    const geometry::ValidationReport validation = transformed.validate(true);
    if (!validation.valid) {
        error = validation.errors.empty() ? "Transformed Boolean operand is not a valid closed manifold"
                                          : validation.errors.front();
        return false;
    }
    output = std::move(transformed);
    return true;
}

bool executeModifier(const ModifierEntry& modifier, geometry::BMesh& workingMesh,
                     Scene& scene, NodeHandle targetNode, std::string& error) {
    geometry::BMesh candidate = workingMesh.clone();
    bool success = false;
    std::string detail;

    std::visit([&](const auto& params) {
        using T = std::decay_t<decltype(params)>;
        if constexpr (std::is_same_v<T, BevelModifierParams>) {
            const auto edges = filteredEdges(candidate, params);
            if (edges.empty()) { success = true; return; }
            const geometry::BevelResult result = geometry::bevelEdges(candidate, edges, params.options);
            success = result.ok();
            detail = result.message;
        } else if constexpr (std::is_same_v<T, InsetModifierParams>) {
            const auto faces = filteredFaces(candidate, params.filter, params.normalTarget, params.minNormalDot);
            if (faces.empty()) { success = true; return; }
            const geometry::InsetResult result = geometry::ModelingOps::insetFaces(candidate, faces, params.options);
            success = result.ok;
            detail = result.message;
        } else if constexpr (std::is_same_v<T, ExtrudeModifierParams>) {
            const auto faces = filteredFaces(candidate, params.filter, params.normalTarget, params.minNormalDot);
            if (faces.empty()) { success = true; return; }
            const geometry::ExtrudeResult result = geometry::ModelingOps::extrudeFaces(candidate, faces, params.options);
            success = result.ok;
            detail = result.message;
        } else if constexpr (std::is_same_v<T, PokeModifierParams>) {
            const auto faces = filteredFaces(candidate, params.filter, params.normalTarget, params.minNormalDot);
            if (faces.empty()) { success = true; return; }
            const geometry::OpResult result = geometry::ModelingOps::pokeFaces(candidate, faces, params.options);
            success = result.ok;
            detail = result.message;
        } else if constexpr (std::is_same_v<T, BisectModifierParams>) {
            std::vector<geometry::FaceHandle> faces;
            for (geometry::BMFace* face : candidate.faces()) faces.push_back(candidate.handle(face));
            if (faces.empty()) { success = true; return; }
            const geometry::ModelingOps::BisectResult result = geometry::ModelingOps::bisectFaces(candidate, faces, params.options);
            success = result.ok;
            detail = result.message;
        } else if constexpr (std::is_same_v<T, SpinModifierParams>) {
            geometry::ModelingOps::SpinSelection selection;
            for (geometry::BMVert* vertex : candidate.vertices()) selection.vertices.push_back(candidate.handle(vertex));
            for (geometry::BMEdge* edge : candidate.edges()) selection.edges.push_back(candidate.handle(edge));
            for (geometry::BMFace* face : candidate.faces()) selection.faces.push_back(candidate.handle(face));
            if (selection.vertices.empty()) { success = true; return; }
            const geometry::ModelingOps::SpinResult result = geometry::ModelingOps::spinGeometry(candidate, selection, params.options);
            success = result.ok;
            detail = result.message;
        } else if constexpr (std::is_same_v<T, BooleanModifierParams>) {
            const SceneNodeData* operandNode = scene.getNode(params.operandNode);
            const geometry::BMesh* operandMesh = scene.evaluatedMesh(params.operandNode);
            if (operandNode == nullptr || operandMesh == nullptr) {
                detail = "Boolean operand node is stale, missing, or has no mesh";
                success = false;
                return;
            }
            geometry::BMesh operandCopy;
            if (params.useWorldSpaceTransform) {
                const glm::mat4& targetWorld = scene.worldMatrix(targetNode);
                glm::mat4 inverseTarget(1.0f);
                if (!mat4TryInverse(targetWorld, inverseTarget)) {
                    detail = "Boolean target world transform is singular";
                    success = false;
                    return;
                }
                const glm::mat4 relative = mat4Mul(inverseTarget, scene.worldMatrix(params.operandNode));
                if (!cloneTransformedMesh(*operandMesh, relative, operandCopy, detail)) {
                    success = false;
                    return;
                }
            } else {
                operandCopy = operandMesh->clone();
            }
            geometry::BooleanResult result = geometry::computeBoolean(candidate, operandCopy,
                                                                        params.operation, params.options);
            success = result.ok;
            detail = result.message;
            if (success) candidate = std::move(result.mesh);
        }
    }, modifier.params);

    if (!success) {
        error = detail.empty() ? "Modifier operation failed" : detail;
        return false;
    }
    const geometry::ValidationReport validation = candidate.validate(false);
    if (!validation.valid) {
        error = validation.errors.empty() ? "Modifier produced invalid mesh topology" : validation.errors.front();
        return false;
    }
    workingMesh = std::move(candidate);
    return true;
}

}  // namespace aether::scene
