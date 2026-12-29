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

#include "aether/editor/EditorSession.hpp"
#include "aether/vulkan/IRenderBackend.hpp"

namespace aether::vulkan {

struct ViewportRendererConfig {
    std::uint64_t evictionGraceFrames = 120U;
    bool sortFrontToBack = true;
    bool showUvChecker = false;
};

class ViewportRenderer final {
public:
    explicit ViewportRenderer(ViewportRendererConfig config = {});

    RenderFrameStats render(const editor::ViewportRenderPacket& packet, IRenderBackend& backend);
    std::uint32_t evictUnusedNow(IRenderBackend& backend);
    void releaseAll(IRenderBackend& backend);

    const ViewportRendererConfig& config() const noexcept { return config_; }
    void setShowUvChecker(bool enabled) noexcept { config_.showUvChecker = enabled; }
    std::uint64_t frameIndex() const noexcept { return frameIndex_; }
    std::uint64_t liveMeshBytes() const noexcept;
    std::uint64_t liveGpuBytes() const noexcept { return liveMeshBytes() + liveOverlayBytes_; }
    std::size_t cachedMeshCount() const noexcept { return meshSlots_.size(); }

private:
    struct CachedMeshSlot {
        std::uint64_t gpuUploadKey = 0U;
        std::uint32_t vertexCount = 0U;
        std::uint32_t indexCount = 0U;
        std::uint64_t byteSize = 0U;
        std::uint64_t lastUsedFrame = 0U;
    };

    ViewportRendererConfig config_{};
    std::unordered_map<MeshSlotId, CachedMeshSlot> meshSlots_;
    std::unordered_set<MeshSlotId> activeSlotsThisFrame_;
    std::uint64_t frameIndex_ = 0U;
    std::uint64_t liveOverlayBytes_ = 0U;
};

}  // namespace aether::vulkan
