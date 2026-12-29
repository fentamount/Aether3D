#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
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

#include "aether/editor/ViewportOverlayBuilder.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/RenderSceneBridge.hpp"
#include "aether/scene/Transform.hpp"

namespace aether::vulkan {

using MeshSlotId = std::uint64_t;

inline MeshSlotId makeMeshSlotId(scene::NodeHandle handle) noexcept {
    return (static_cast<MeshSlotId>(handle.generation) << 32U) |
           static_cast<MeshSlotId>(handle.index);
}

enum class RenderPipelineKind : std::uint8_t {
    WorkbenchOpaque,
    Grid,
    OverlayLinesDepth,
    OverlayLinesXray,
    OverlayTrianglesXray
};

enum class MeshDrawFlags : std::uint32_t {
    None = 0U,
    Selected = 1U << 0U,
    Active = 1U << 1U,
    HasModifierError = 1U << 2U,
    ShowUvChecker = 1U << 3U
};

inline constexpr MeshDrawFlags operator|(MeshDrawFlags lhs, MeshDrawFlags rhs) noexcept {
    return static_cast<MeshDrawFlags>(static_cast<std::uint32_t>(lhs) |
                                      static_cast<std::uint32_t>(rhs));
}
inline constexpr MeshDrawFlags operator&(MeshDrawFlags lhs, MeshDrawFlags rhs) noexcept {
    return static_cast<MeshDrawFlags>(static_cast<std::uint32_t>(lhs) &
                                      static_cast<std::uint32_t>(rhs));
}
inline constexpr MeshDrawFlags& operator|=(MeshDrawFlags& lhs, MeshDrawFlags rhs) noexcept {
    lhs = lhs | rhs;
    return lhs;
}
inline constexpr bool hasFlag(std::uint32_t flags, MeshDrawFlags flag) noexcept {
    return (flags & static_cast<std::uint32_t>(flag)) != 0U;
}

// std140-compatible frame block: 2 matrices followed by two vec4 values.
struct alignas(16) FrameUniformData {
    glm::mat4 viewProj{1.0f};
    glm::mat4 invViewProj{1.0f};
    glm::vec4 cameraWorldPosAndTime{0.0f, 0.0f, 0.0f, 0.0f};
    glm::vec4 viewportSizeAndInv{0.0f, 0.0f, 0.0f, 0.0f};
};

// Per-draw UBO. Kept separate from the push-constant block to remain valid on
// Vulkan 1.0/1.1 devices that expose only the guaranteed 128-byte minimum.
struct alignas(16) MeshDrawUniforms {
    glm::mat4 modelMatrix{1.0f};
    glm::mat4 normalMatrix{1.0f};
    glm::vec4 baseColor{0.72f, 0.74f, 0.78f, 1.0f};
    std::uint32_t flags = 0U;
    std::uint32_t pad0 = 0U;
    std::uint32_t pad1 = 0U;
    std::uint32_t pad2 = 0U;
};

struct alignas(16) MeshPushConstants {
    glm::mat4 modelMatrix{1.0f};
    glm::vec4 baseColor{0.72f, 0.74f, 0.78f, 1.0f};
    std::uint32_t flags = 0U;
    std::uint32_t pad0 = 0U;
    std::uint32_t pad1 = 0U;
    std::uint32_t pad2 = 0U;
};

struct alignas(16) GridPushConstants {
    glm::vec4 params{1.0f, 5.0f, 60.0f, 1.0f};
};

struct alignas(16) OverlayPushConstants {
    glm::mat4 viewProj{1.0f};
    float depthBias = 0.0f;
    float pad0 = 0.0f;
    float pad1 = 0.0f;
    float pad2 = 0.0f;
};

struct RenderFrameStats {
    std::uint64_t frameIndex = 0U;
    std::uint32_t uploadedMeshes = 0U;
    std::uint32_t reusedMeshes = 0U;
    std::uint32_t evictedMeshes = 0U;
    std::uint32_t drawCalls = 0U;
    std::uint32_t meshTriangles = 0U;
    std::uint32_t overlayLineSegments = 0U;
    std::uint32_t overlayTriangles = 0U;
    std::uint64_t liveGpuBytes = 0U;
};

static_assert(sizeof(glm::mat4) == 64U, "GLM mat4 must be tightly packed to 64 bytes");
static_assert(sizeof(glm::vec4) == 16U, "GLM vec4 must be 16 bytes");
static_assert(alignof(FrameUniformData) == 16U);
static_assert(sizeof(FrameUniformData) == 160U);
static_assert(offsetof(FrameUniformData, viewProj) == 0U);
static_assert(offsetof(FrameUniformData, invViewProj) == 64U);
static_assert(offsetof(FrameUniformData, cameraWorldPosAndTime) == 128U);
static_assert(offsetof(FrameUniformData, viewportSizeAndInv) == 144U);
static_assert(alignof(MeshDrawUniforms) == 16U);
static_assert(sizeof(MeshDrawUniforms) == 160U, "MeshDrawUniforms is a per-draw UBO, not a push constant");
static_assert(offsetof(MeshDrawUniforms, modelMatrix) == 0U);
static_assert(offsetof(MeshDrawUniforms, normalMatrix) == 64U);
static_assert(offsetof(MeshDrawUniforms, baseColor) == 128U);
static_assert(offsetof(MeshDrawUniforms, flags) == 144U);
static_assert(sizeof(MeshPushConstants) == 96U);
static_assert(sizeof(MeshPushConstants) <= 128U);
static_assert(sizeof(GridPushConstants) == 16U && sizeof(GridPushConstants) <= 128U);
static_assert(sizeof(OverlayPushConstants) == 80U && sizeof(OverlayPushConstants) <= 128U);
static_assert(sizeof(geometry::GPUVertex) == 32U);
static_assert(offsetof(geometry::GPUVertex, position) == 0U);
static_assert(offsetof(geometry::GPUVertex, normal) == 12U);
static_assert(offsetof(geometry::GPUVertex, uv) == 24U);
static_assert(sizeof(editor::OverlayVertex) == 28U);
static_assert(offsetof(editor::OverlayVertex, position) == 0U);
static_assert(offsetof(editor::OverlayVertex, color) == 12U);

}  // namespace aether::vulkan
