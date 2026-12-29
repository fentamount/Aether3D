#pragma once

#if defined(AETHER_HAS_VULKAN) || defined(__ANDROID__)

#if defined(__ANDROID__)
#include <android/asset_manager.h>
#endif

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
#include "aether/vulkan/VulkanContext.hpp"
#include "aether/vulkan/VulkanSwapchain.hpp"

namespace aether::vulkan {

class VulkanViewportBackend final : public IRenderBackend {
public:
    VulkanViewportBackend() = default;
    ~VulkanViewportBackend() override;
    VulkanViewportBackend(const VulkanViewportBackend&) = delete;
    VulkanViewportBackend& operator=(const VulkanViewportBackend&) = delete;

#if defined(__ANDROID__)
    bool initialize(VulkanContext& context, VulkanSwapchain& swapchain,
                    const std::string& spirvDirectory, std::string& error,
                    AAssetManager* assetManager);
#else
    bool initialize(VulkanContext& context, VulkanSwapchain& swapchain,
                    const std::string& spirvDirectory, std::string& error);
#endif
    void shutdown() noexcept;
    const std::string& lastError() const noexcept { return lastError_; }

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

private:
    struct Buffer {
        VkBuffer handle = VK_NULL_HANDLE;
        VmaAllocation allocation = VK_NULL_HANDLE;
        void* mapped = nullptr;
        VkDeviceSize size = 0U;
    };
    struct MeshBuffers {
        Buffer vertices;
        Buffer indices;
        std::uint32_t indexCount = 0U;
    };

    VulkanContext* context_ = nullptr;
    VulkanSwapchain* swapchain_ = nullptr;
    std::unordered_map<MeshSlotId, MeshBuffers> meshes_;
    Buffer frameUniformBuffer_;
    Buffer drawUniformBuffer_;
    Buffer depthLinesBuffer_;
    Buffer xrayLinesBuffer_;
    Buffer xrayTrianglesBuffer_;
    Buffer xrayTriangleIndicesBuffer_;
    VkDescriptorSetLayout descriptorSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorPool descriptorPool_ = VK_NULL_HANDLE;
    VkDescriptorSet descriptorSet_ = VK_NULL_HANDLE;
    VkPipelineLayout pipelineLayout_ = VK_NULL_HANDLE;
    std::array<VkPipeline, 5> pipelines_{};
    VkDeviceSize drawUniformStride_ = sizeof(MeshDrawUniforms);
    std::uint32_t drawCapacity_ = 0U;
    std::uint32_t drawIndex_ = 0U;
    std::uint32_t depthLineVertexCount_ = 0U;
    std::uint32_t xrayLineVertexCount_ = 0U;
    std::uint32_t xrayTriangleIndexCount_ = 0U;
    FrameUniformData frameUniforms_{};
    std::optional<RenderPipelineKind> activePipeline_;
    std::string shaderDirectory_;
#if defined(__ANDROID__)
    AAssetManager* assetManager_ = nullptr;  // Owned by the Java AssetManager reference in MainActivity.
#endif
    std::string lastError_;

    bool createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, Buffer& output);
    void destroyBuffer(Buffer& buffer) noexcept;
    bool writeBuffer(Buffer& buffer, const void* data, VkDeviceSize size);
    bool createDescriptorResources();
    bool updateDescriptorSet();
    bool ensureDrawCapacity();
    bool createPipelines();
    bool createPipeline(RenderPipelineKind kind, const std::string& vertexShader,
                        const std::string& fragmentShader, VkPrimitiveTopology topology,
                        bool vertexInput, bool depthTest, bool depthWrite, bool alphaBlend);
    VkShaderModule loadShader(const std::string& path);
    VkCommandBuffer commandBuffer() const noexcept;
    void bindDescriptorSet(std::uint32_t dynamicOffset);
    void pushOverlayConstants(bool xray);
};

}  // namespace aether::vulkan

#endif  // defined(AETHER_HAS_VULKAN) || defined(__ANDROID__)
