#include "aether/vulkan/ViewportRenderer.hpp"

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

float distanceSquaredToBoundsCenter(const scene::RenderDrawItem& item, glm::vec3 camera) {
    glm::vec3 center{};
    if (item.worldBounds.valid) {
        center = glm::vec3{(item.worldBounds.min.x + item.worldBounds.max.x) * 0.5f,
                           (item.worldBounds.min.y + item.worldBounds.max.y) * 0.5f,
                           (item.worldBounds.min.z + item.worldBounds.max.z) * 0.5f};
    } else {
        center = {scene::mat4Get(item.modelMatrix, 3U, 0U),
                  scene::mat4Get(item.modelMatrix, 3U, 1U),
                  scene::mat4Get(item.modelMatrix, 3U, 2U)};
    }
    const float x = center.x - camera.x;
    const float y = center.y - camera.y;
    const float z = center.z - camera.z;
    return x * x + y * y + z * z;
}

bool finiteMatrix(const glm::mat4& matrix) {
    for (std::uint32_t column = 0U; column < 4U; ++column) {
        for (std::uint32_t row = 0U; row < 4U; ++row) {
            if (!std::isfinite(scene::mat4Get(matrix, column, row))) return false;
        }
    }
    return true;
}

}  // namespace

ViewportRenderer::ViewportRenderer(ViewportRendererConfig config) : config_(config) {}

RenderFrameStats ViewportRenderer::render(const editor::ViewportRenderPacket& packet,
                                          IRenderBackend& backend) {
    RenderFrameStats stats;
    ++frameIndex_;
    stats.frameIndex = frameIndex_;
    activeSlotsThisFrame_.clear();

    FrameUniformData frame{};
    frame.viewProj = packet.scenePacket.viewProjMatrix;
    if (!scene::mat4TryInverse(frame.viewProj, frame.invViewProj)) {
        frame.invViewProj = glm::mat4(1.0f);
    }
    frame.cameraWorldPosAndTime = glm::vec4{packet.scenePacket.cameraWorldPos.x,
                                   packet.scenePacket.cameraWorldPos.y,
                                   packet.scenePacket.cameraWorldPos.z,
                                   static_cast<float>(frameIndex_) / 60.0f};
    const float width = static_cast<float>(packet.scenePacket.viewportWidth);
    const float height = static_cast<float>(packet.scenePacket.viewportHeight);
    frame.viewportSizeAndInv = glm::vec4{width, height, width > 0.0f ? 1.0f / width : 0.0f,
                                height > 0.0f ? 1.0f / height : 0.0f};
    if (!finiteMatrix(frame.viewProj) || !finiteMatrix(frame.invViewProj)) {
        frame.viewProj = glm::mat4(1.0f);
        frame.invViewProj = glm::mat4(1.0f);
    }

    for (const scene::RenderDrawItem& item : packet.scenePacket.drawItems) {
        if (item.gpuMesh == nullptr) continue;
        const MeshSlotId slot = makeMeshSlotId(item.node);
        activeSlotsThisFrame_.insert(slot);
        const auto found = meshSlots_.find(slot);
        const bool needsUpload = found == meshSlots_.end() ||
                                 found->second.gpuUploadKey != item.gpuUploadKey;
        if (needsUpload) {
            if (!backend.uploadMesh(slot, item.gpuMesh->vertices, item.gpuMesh->indices)) continue;
            CachedMeshSlot cached;
            cached.gpuUploadKey = item.gpuUploadKey;
            cached.vertexCount = static_cast<std::uint32_t>(item.gpuMesh->vertices.size());
            cached.indexCount = static_cast<std::uint32_t>(item.gpuMesh->indices.size());
            cached.byteSize = static_cast<std::uint64_t>(item.gpuMesh->vertices.size()) *
                                  static_cast<std::uint64_t>(sizeof(geometry::GPUVertex)) +
                              static_cast<std::uint64_t>(item.gpuMesh->indices.size()) *
                                  static_cast<std::uint64_t>(sizeof(std::uint32_t));
            cached.lastUsedFrame = frameIndex_;
            meshSlots_[slot] = cached;
            ++stats.uploadedMeshes;
        } else {
            found->second.lastUsedFrame = frameIndex_;
            ++stats.reusedMeshes;
        }
    }

    for (auto iterator = meshSlots_.begin(); iterator != meshSlots_.end();) {
        const std::uint64_t age = frameIndex_ - iterator->second.lastUsedFrame;
        if (age > config_.evictionGraceFrames) {
            backend.destroyMesh(iterator->first);
            ++stats.evictedMeshes;
            iterator = meshSlots_.erase(iterator);
        } else {
            ++iterator;
        }
    }

    if (backend.uploadOverlays(packet.overlays)) {
        liveOverlayBytes_ = static_cast<std::uint64_t>(packet.overlays.depthTestedLines.size() +
                                                       packet.overlays.xrayLines.size() +
                                                       packet.overlays.xrayTriangles.size()) *
                                static_cast<std::uint64_t>(sizeof(editor::OverlayVertex)) +
                            static_cast<std::uint64_t>(packet.overlays.xrayTriangleIndices.size()) *
                                static_cast<std::uint64_t>(sizeof(std::uint32_t));
    }
    if (backend.beginFrame(frame)) {
        std::vector<const scene::RenderDrawItem*> orderedItems;
        orderedItems.reserve(packet.scenePacket.drawItems.size());
        for (const scene::RenderDrawItem& item : packet.scenePacket.drawItems) {
            if (item.gpuMesh == nullptr) continue;
            const MeshSlotId slot = makeMeshSlotId(item.node);
            if (meshSlots_.find(slot) != meshSlots_.end()) orderedItems.push_back(&item);
        }
        if (config_.sortFrontToBack) {
            std::sort(orderedItems.begin(), orderedItems.end(), [&packet](const auto* lhs, const auto* rhs) {
                const float leftDistance = distanceSquaredToBoundsCenter(*lhs, packet.scenePacket.cameraWorldPos);
                const float rightDistance = distanceSquaredToBoundsCenter(*rhs, packet.scenePacket.cameraWorldPos);
                if (leftDistance != rightDistance) return leftDistance < rightDistance;
                return makeMeshSlotId(lhs->node) < makeMeshSlotId(rhs->node);
            });
        }

        if (!orderedItems.empty()) {
            backend.bindPipeline(RenderPipelineKind::WorkbenchOpaque);
            for (const scene::RenderDrawItem* item : orderedItems) {
                MeshDrawUniforms draw;
                draw.modelMatrix = item->modelMatrix;
                draw.normalMatrix = item->normalMatrix;
                std::uint32_t flags = 0U;
                if (item->selected) flags |= static_cast<std::uint32_t>(MeshDrawFlags::Selected);
                if (item->active) flags |= static_cast<std::uint32_t>(MeshDrawFlags::Active);
                if (item->hasModifierErrors) flags |= static_cast<std::uint32_t>(MeshDrawFlags::HasModifierError);
                if (config_.showUvChecker) flags |= static_cast<std::uint32_t>(MeshDrawFlags::ShowUvChecker);
                draw.flags = flags;
                if (item->hasModifierErrors) {
                    draw.baseColor = {0.72f, 0.16f, 0.12f, 1.0f};
                } else if (item->active) {
                    draw.baseColor = {0.76f, 0.78f, 0.84f, 1.0f};
                } else if (item->selected) {
                    draw.baseColor = {0.68f, 0.72f, 0.82f, 1.0f};
                } else {
                    draw.baseColor = {0.52f, 0.56f, 0.62f, 1.0f};
                }
                backend.drawMesh(makeMeshSlotId(item->node), draw);
                ++stats.drawCalls;
                stats.meshTriangles += static_cast<std::uint32_t>(item->gpuMesh->indices.size() / 3U);
            }
        }

        if (packet.grid.visible) {
            backend.bindPipeline(RenderPipelineKind::Grid);
            GridPushConstants grid;
            grid.params = glm::vec4{std::max(packet.grid.cellSize, 0.0001f),
                           std::max(packet.grid.majorEvery, 1.0f),
                           std::max(packet.grid.fadeDistance, 0.0f), 1.0f};
            backend.drawGrid(grid);
            ++stats.drawCalls;
        }

        if (!packet.overlays.depthTestedLines.empty()) {
            backend.bindPipeline(RenderPipelineKind::OverlayLinesDepth);
            const auto count = static_cast<std::uint32_t>(packet.overlays.depthTestedLines.size());
            backend.drawOverlayLines(false, count);
            ++stats.drawCalls;
            stats.overlayLineSegments += count / 2U;
        }

        if (!packet.overlays.xrayTriangleIndices.empty()) {
            backend.bindPipeline(RenderPipelineKind::OverlayTrianglesXray);
            const auto count = static_cast<std::uint32_t>(packet.overlays.xrayTriangleIndices.size());
            backend.drawOverlayTriangles(count);
            ++stats.drawCalls;
            stats.overlayTriangles += count / 3U;
        }
        if (!packet.overlays.xrayLines.empty()) {
            backend.bindPipeline(RenderPipelineKind::OverlayLinesXray);
            const auto count = static_cast<std::uint32_t>(packet.overlays.xrayLines.size());
            backend.drawOverlayLines(true, count);
            ++stats.drawCalls;
            stats.overlayLineSegments += count / 2U;
        }
        backend.endFrame();
    }

    stats.liveGpuBytes = liveGpuBytes();
    return stats;
}

std::uint32_t ViewportRenderer::evictUnusedNow(IRenderBackend& backend) {
    std::uint32_t evicted = 0U;
    for (auto iterator = meshSlots_.begin(); iterator != meshSlots_.end();) {
        if (activeSlotsThisFrame_.find(iterator->first) == activeSlotsThisFrame_.end()) {
            backend.destroyMesh(iterator->first);
            iterator = meshSlots_.erase(iterator);
            ++evicted;
        } else {
            ++iterator;
        }
    }
    return evicted;
}

void ViewportRenderer::releaseAll(IRenderBackend& backend) {
    for (const auto& entry : meshSlots_) backend.destroyMesh(entry.first);
    meshSlots_.clear();
    activeSlotsThisFrame_.clear();
    editor::OverlayDrawList emptyOverlays;
    (void)backend.uploadOverlays(emptyOverlays);
    liveOverlayBytes_ = 0U;
}

std::uint64_t ViewportRenderer::liveMeshBytes() const noexcept {
    std::uint64_t bytes = 0U;
    for (const auto& entry : meshSlots_) bytes += entry.second.byteSize;
    return bytes;
}

}  // namespace aether::vulkan
