#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "aether/scene/SceneGraph.hpp"
#include "aether/scene/ViewportCamera.hpp"

namespace aether::geometry {
using GPUMesh = GPUIndexedMesh;
}

namespace aether::scene {

struct FrustumPlane {
    glm::vec3 normal{0.0f};
    float d = 0.0f;
};
struct ViewFrustum {
    std::array<FrustumPlane, 6> planes{};
    bool valid = false;
};

ViewFrustum extractFrustumFromViewProj(const glm::mat4& viewProj, bool depthZeroToOne = true);
bool intersectsFrustum(const ViewFrustum& frustum, const Aabb& worldAabb);

struct RenderDrawItem {
    NodeHandle node{};
    glm::mat4 modelMatrix{};
    glm::mat4 normalMatrix{};
    Aabb worldBounds{};
    bool selected = false;
    bool active = false;
    bool hasModifierErrors = false;
    std::uint64_t gpuUploadKey = 0;
    const geometry::GPUMesh* gpuMesh = nullptr;
};

struct RenderFramePacket {
    glm::mat4 viewMatrix{};
    glm::mat4 projMatrix{};
    glm::mat4 viewProjMatrix{};
    glm::vec3 cameraWorldPos{0.0f};
    std::uint32_t viewportWidth = 0;
    std::uint32_t viewportHeight = 0;
    std::uint64_t sceneRevision = 0;
    std::uint32_t evaluatedDirtyNodes = 0;
    std::uint32_t syncedGpuMeshes = 0;
    std::uint32_t frustumCulledCount = 0;
    std::vector<RenderDrawItem> drawItems;
};

struct RenderExtractOptions {
    bool enableFrustumCulling = true;
    bool evaluateDirtyModifiers = true;
};

RenderFramePacket extractRenderFrame(Scene& scene, const OrbitCamera& camera,
                                     const RenderExtractOptions& options = {});

}  // namespace aether::scene
