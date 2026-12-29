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

#include "aether/vulkan/IRenderBackend.hpp"

namespace aether::vulkan {

enum class RecordedCommandKind : std::uint8_t {
    BeginFrame,
    BindPipeline,
    DrawMesh,
    DrawGrid,
    DrawOverlayLines,
    DrawOverlayTriangles,
    EndFrame,
    UploadMesh,
    DestroyMesh,
    UploadOverlays
};

struct RecordedCommand {
    RecordedCommandKind kind = RecordedCommandKind::BeginFrame;
    RenderPipelineKind pipeline = RenderPipelineKind::WorkbenchOpaque;
    MeshSlotId slot = 0U;
    std::uint32_t count = 0U;
    bool xray = false;
    std::uint32_t flags = 0U;
};

class RecordingRenderBackend final : public IRenderBackend {
public:
    bool uploadMesh(MeshSlotId slot, const std::vector<geometry::GPUVertex>& vertices,
                    const std::vector<std::uint32_t>& indices) override;
    void destroyMesh(MeshSlotId slot) override;
    bool uploadOverlays(const editor::OverlayDrawList& overlays) override;
    bool beginFrame(const FrameUniformData& frameUniforms) override;
    void bindPipeline(RenderPipelineKind pipeline) override;
    void drawMesh(MeshSlotId slot, const MeshDrawUniforms& drawData) override;
    void drawGrid(const GridPushConstants& gridParams) override;
    void drawOverlayLines(bool xray, std::uint32_t vertexCount) override;
    void drawOverlayTriangles(std::uint32_t indexCount) override;
    void endFrame() override;

    std::size_t liveSlots() const noexcept { return meshes_.size(); }
    std::uint64_t liveMeshBytes() const noexcept;
    std::uint64_t liveOverlayBytes() const noexcept { return overlayBytes_; }
    std::uint64_t totalUploadCount() const noexcept { return uploadCount_; }
    std::uint64_t totalDestroyCount() const noexcept { return destroyCount_; }

    const std::vector<RecordedCommand>& commands() const noexcept { return commands_; }
    const std::vector<std::string>& validationErrors() const noexcept { return validationErrors_; }
    void clearCommands() { commands_.clear(); }
    void clearValidationErrors() { validationErrors_.clear(); }

private:
    struct MeshRecord {
        std::vector<geometry::GPUVertex> vertices;
        std::vector<std::uint32_t> indices;
    };
    std::unordered_map<MeshSlotId, MeshRecord> meshes_;
    std::vector<RecordedCommand> commands_;
    std::vector<std::string> validationErrors_;
    std::uint64_t overlayBytes_ = 0U;
    std::uint64_t uploadCount_ = 0U;
    std::uint64_t destroyCount_ = 0U;
    bool frameOpen_ = false;
    std::optional<RenderPipelineKind> activePipeline_;

    void error(const std::string& message);
    bool requirePipeline(RenderPipelineKind expected, const char* operation);
};

}  // namespace aether::vulkan
