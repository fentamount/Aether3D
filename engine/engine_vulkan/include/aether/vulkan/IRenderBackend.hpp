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

#include "aether/vulkan/RenderTypes.hpp"

namespace aether::vulkan {

class IRenderBackend {
public:
    virtual ~IRenderBackend() = default;

    virtual bool uploadMesh(MeshSlotId slot,
                            const std::vector<geometry::GPUVertex>& vertices,
                            const std::vector<std::uint32_t>& indices) = 0;
    virtual void destroyMesh(MeshSlotId slot) = 0;
    virtual bool uploadOverlays(const editor::OverlayDrawList& overlays) = 0;
    virtual bool beginFrame(const FrameUniformData& frameUniforms) = 0;
    virtual void bindPipeline(RenderPipelineKind pipeline) = 0;
    virtual void drawMesh(MeshSlotId slot, const MeshDrawUniforms& drawData) = 0;
    virtual void drawGrid(const GridPushConstants& gridParams) = 0;
    virtual void drawOverlayLines(bool xray, std::uint32_t vertexCount) = 0;
    virtual void drawOverlayTriangles(std::uint32_t indexCount) = 0;
    virtual void endFrame() = 0;
};

}  // namespace aether::vulkan
