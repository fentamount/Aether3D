#include "aether/vulkan/RecordingRenderBackend.hpp"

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

namespace aether::vulkan {
namespace {

bool finite(float value) { return std::isfinite(value); }
bool finiteVec2(glm::vec2 value) { return finite(value.x) && finite(value.y); }
bool finiteVec3(glm::vec3 value) { return finite(value.x) && finite(value.y) && finite(value.z); }
bool finiteVec4(glm::vec4 value) {
    return finite(value.x) && finite(value.y) && finite(value.z) && finite(value.w);
}
bool finiteMatrix(const glm::mat4& matrix) {
    for (std::uint32_t column = 0U; column < 4U; ++column)
        for (std::uint32_t row = 0U; row < 4U; ++row)
            if (!finite(scene::mat4Get(matrix, column, row))) return false;
    return true;
}

}  // namespace

void RecordingRenderBackend::error(const std::string& message) {
    validationErrors_.push_back(message);
}

bool RecordingRenderBackend::requirePipeline(RenderPipelineKind expected, const char* operation) {
    if (!frameOpen_) {
        error(std::string(operation) + " called outside a frame");
        return false;
    }
    if (!activePipeline_.has_value() || *activePipeline_ != expected) {
        error(std::string(operation) + " called without its matching active pipeline");
        return false;
    }
    return true;
}

bool RecordingRenderBackend::uploadMesh(MeshSlotId slot,
                                        const std::vector<geometry::GPUVertex>& vertices,
                                        const std::vector<std::uint32_t>& indices) {
    for (const geometry::GPUVertex& vertex : vertices) {
        if (!finiteVec3(vertex.position) || !finiteVec3(vertex.normal) || !finiteVec2(vertex.uv)) {
            error("uploadMesh received NaN/Inf vertex data");
            return false;
        }
    }
    for (const std::uint32_t index : indices) {
        if (index >= vertices.size()) {
            error("uploadMesh received an out-of-bounds mesh index");
            return false;
        }
    }
    MeshRecord record;
    record.vertices = vertices;
    record.indices = indices;
    meshes_[slot] = std::move(record);
    ++uploadCount_;
    commands_.push_back({RecordedCommandKind::UploadMesh, RenderPipelineKind::WorkbenchOpaque,
                         slot, static_cast<std::uint32_t>(indices.size()), false});
    return true;
}

void RecordingRenderBackend::destroyMesh(MeshSlotId slot) {
    if (meshes_.erase(slot) > 0U) ++destroyCount_;
    commands_.push_back({RecordedCommandKind::DestroyMesh, RenderPipelineKind::WorkbenchOpaque,
                         slot, 0U, false});
}

bool RecordingRenderBackend::uploadOverlays(const editor::OverlayDrawList& overlays) {
    const auto checkVertices = [this](const std::vector<editor::OverlayVertex>& vertices) {
        for (const auto& vertex : vertices) {
            if (!finiteVec3(vertex.position) || !finiteVec4(vertex.color)) {
                error("uploadOverlays received NaN/Inf overlay vertex data");
                return false;
            }
        }
        return true;
    };
    if (!checkVertices(overlays.depthTestedLines) || !checkVertices(overlays.xrayLines) ||
        !checkVertices(overlays.xrayTriangles)) return false;
    for (const std::uint32_t index : overlays.xrayTriangleIndices) {
        if (index >= overlays.xrayTriangles.size()) {
            error("uploadOverlays received out-of-bounds xray triangle index");
            return false;
        }
    }
    overlayBytes_ = static_cast<std::uint64_t>(overlays.depthTestedLines.size() +
                                               overlays.xrayLines.size() +
                                               overlays.xrayTriangles.size()) *
                        static_cast<std::uint64_t>(sizeof(editor::OverlayVertex)) +
                    static_cast<std::uint64_t>(overlays.xrayTriangleIndices.size()) *
                        static_cast<std::uint64_t>(sizeof(std::uint32_t));
    commands_.push_back({RecordedCommandKind::UploadOverlays, RenderPipelineKind::WorkbenchOpaque,
                         0U, static_cast<std::uint32_t>(overlays.xrayTriangleIndices.size()), false});
    return true;
}

bool RecordingRenderBackend::beginFrame(const FrameUniformData& frameUniforms) {
    if (frameOpen_) error("beginFrame called while a frame is already open");
    if (!finiteMatrix(frameUniforms.viewProj) || !finiteMatrix(frameUniforms.invViewProj) ||
        !finiteVec4(frameUniforms.cameraWorldPosAndTime) ||
        !finiteVec4(frameUniforms.viewportSizeAndInv)) {
        error("beginFrame received NaN/Inf frame uniforms");
    }
    frameOpen_ = true;
    activePipeline_.reset();
    commands_.push_back({RecordedCommandKind::BeginFrame, RenderPipelineKind::WorkbenchOpaque,
                         0U, 0U, false});
    return true;
}

void RecordingRenderBackend::bindPipeline(RenderPipelineKind pipeline) {
    if (!frameOpen_) error("bindPipeline called outside a frame");
    activePipeline_ = pipeline;
    commands_.push_back({RecordedCommandKind::BindPipeline, pipeline, 0U, 0U, false});
}

void RecordingRenderBackend::drawMesh(MeshSlotId slot, const MeshDrawUniforms& drawData) {
    if (!requirePipeline(RenderPipelineKind::WorkbenchOpaque, "drawMesh")) return;
    if (meshes_.find(slot) == meshes_.end()) {
        error("drawMesh references a mesh slot that has not been uploaded or was destroyed");
        return;
    }
    if (!finiteMatrix(drawData.modelMatrix) || !finiteMatrix(drawData.normalMatrix) ||
        !finiteVec4(drawData.baseColor)) error("drawMesh received NaN/Inf draw uniforms");
    commands_.push_back({RecordedCommandKind::DrawMesh, RenderPipelineKind::WorkbenchOpaque,
                         slot, static_cast<std::uint32_t>(meshes_[slot].indices.size()), false, drawData.flags});
}

void RecordingRenderBackend::drawGrid(const GridPushConstants& gridParams) {
    if (!requirePipeline(RenderPipelineKind::Grid, "drawGrid")) return;
    if (!finiteVec4(gridParams.params)) error("drawGrid received NaN/Inf grid parameters");
    commands_.push_back({RecordedCommandKind::DrawGrid, RenderPipelineKind::Grid, 0U, 3U, false});
}

void RecordingRenderBackend::drawOverlayLines(bool xray, std::uint32_t vertexCount) {
    const RenderPipelineKind expected = xray ? RenderPipelineKind::OverlayLinesXray
                                             : RenderPipelineKind::OverlayLinesDepth;
    if (!requirePipeline(expected, "drawOverlayLines")) return;
    commands_.push_back({RecordedCommandKind::DrawOverlayLines, expected, 0U, vertexCount, xray});
}

void RecordingRenderBackend::drawOverlayTriangles(std::uint32_t indexCount) {
    if (!requirePipeline(RenderPipelineKind::OverlayTrianglesXray, "drawOverlayTriangles")) return;
    commands_.push_back({RecordedCommandKind::DrawOverlayTriangles,
                         RenderPipelineKind::OverlayTrianglesXray, 0U, indexCount, true});
}

void RecordingRenderBackend::endFrame() {
    if (!frameOpen_) error("endFrame called without a matching beginFrame");
    commands_.push_back({RecordedCommandKind::EndFrame, RenderPipelineKind::WorkbenchOpaque,
                         0U, 0U, false});
    frameOpen_ = false;
    activePipeline_.reset();
}

std::uint64_t RecordingRenderBackend::liveMeshBytes() const noexcept {
    std::uint64_t bytes = 0U;
    for (const auto& entry : meshes_) {
        bytes += static_cast<std::uint64_t>(entry.second.vertices.size()) *
                     static_cast<std::uint64_t>(sizeof(geometry::GPUVertex)) +
                 static_cast<std::uint64_t>(entry.second.indices.size()) *
                     static_cast<std::uint64_t>(sizeof(std::uint32_t));
    }
    return bytes;
}

}  // namespace aether::vulkan
