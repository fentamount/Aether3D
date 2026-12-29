#include "aether/vulkan/VulkanViewportBackend.hpp"

#if defined(AETHER_HAS_VULKAN) || defined(__ANDROID__)

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <sys/types.h>
#include <utility>
#include <vector>

#if defined(__ANDROID__)
#include <android/asset_manager.h>
#endif

namespace aether::vulkan {
namespace {

constexpr std::uint32_t kInitialDrawCapacity = 256U;

std::size_t pipelineIndex(RenderPipelineKind kind) {
    return static_cast<std::size_t>(kind);
}

VkDeviceSize alignUp(VkDeviceSize value, VkDeviceSize alignment) {
    if (alignment <= 1U) return value;
    const VkDeviceSize remainder = value % alignment;
    return remainder == 0U ? value : value + (alignment - remainder);
}

}  // namespace

VulkanViewportBackend::~VulkanViewportBackend() { shutdown(); }

bool VulkanViewportBackend::initialize(VulkanContext& context, VulkanSwapchain& swapchain,
                                       const std::string& spirvDirectory, std::string& error
#if defined(__ANDROID__)
                                       , AAssetManager* assetManager
#endif
                                       ) {
    shutdown();
    context_ = &context;
    swapchain_ = &swapchain;
    shaderDirectory_ = spirvDirectory;
#if defined(__ANDROID__)
    assetManager_ = assetManager;
#endif
    lastError_.clear();
    if (context.device() == VK_NULL_HANDLE || swapchain.renderPass() == VK_NULL_HANDLE) {
        error = "Vulkan context or swapchain is not initialized";
        shutdown();
        return false;
    }
    const VkPhysicalDeviceProperties properties = [&context]() {
        VkPhysicalDeviceProperties value{};
        vkGetPhysicalDeviceProperties(context.physicalDevice(), &value);
        return value;
    }();
    drawUniformStride_ = alignUp(sizeof(MeshDrawUniforms), properties.limits.minUniformBufferOffsetAlignment);
    drawCapacity_ = kInitialDrawCapacity;
    if (!createBuffer(sizeof(FrameUniformData), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, frameUniformBuffer_) ||
        !createBuffer(drawUniformStride_ * drawCapacity_, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                      drawUniformBuffer_) || !createDescriptorResources() || !createPipelines()) {
        error = lastError_.empty() ? "Vulkan viewport backend resource initialization failed" : lastError_;
        shutdown();
        return false;
    }
    return true;
}

bool VulkanViewportBackend::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, Buffer& output) {
    if (context_ == nullptr || size == 0U) return false;
    destroyBuffer(output);
    VkBufferCreateInfo bufferInfo{};
    bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bufferInfo.size = size;
    bufferInfo.usage = usage;
    bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VmaAllocationCreateInfo allocationInfo{};
    allocationInfo.usage = VMA_MEMORY_USAGE_AUTO;
    allocationInfo.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT |
                           VMA_ALLOCATION_CREATE_MAPPED_BIT;
    VmaAllocationInfo allocated{};
    const VkResult result = vmaCreateBuffer(context_->allocator(), &bufferInfo, &allocationInfo,
                                            &output.handle, &output.allocation, &allocated);
    if (result != VK_SUCCESS) {
        lastError_ = "vmaCreateBuffer failed: " + std::to_string(result);
        destroyBuffer(output);
        return false;
    }
    output.mapped = allocated.pMappedData;
    output.size = size;
    return output.mapped != nullptr;
}

void VulkanViewportBackend::destroyBuffer(Buffer& buffer) noexcept {
    if (context_ != nullptr && context_->allocator() != VK_NULL_HANDLE &&
        buffer.handle != VK_NULL_HANDLE && buffer.allocation != VK_NULL_HANDLE) {
        vmaDestroyBuffer(context_->allocator(), buffer.handle, buffer.allocation);
    }
    buffer = {};
}

bool VulkanViewportBackend::writeBuffer(Buffer& buffer, const void* data, VkDeviceSize size) {
    if (buffer.mapped == nullptr || data == nullptr || size > buffer.size) return false;
    std::memcpy(buffer.mapped, data, static_cast<std::size_t>(size));
    const VkResult result = vmaFlushAllocation(context_->allocator(), buffer.allocation, 0U, size);
    if (result != VK_SUCCESS) {
        lastError_ = "vmaFlushAllocation failed: " + std::to_string(result);
        return false;
    }
    return true;
}

bool VulkanViewportBackend::createDescriptorResources() {
    const std::array<VkDescriptorSetLayoutBinding, 2> bindings{{
        {0U, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U,
         VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {1U, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1U,
         VK_SHADER_STAGE_VERTEX_BIT, nullptr}
    }};
    VkDescriptorSetLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layoutInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
    layoutInfo.pBindings = bindings.data();
    VkResult result = vkCreateDescriptorSetLayout(context_->device(), &layoutInfo, nullptr,
                                                  &descriptorSetLayout_);
    if (result != VK_SUCCESS) {
        lastError_ = "vkCreateDescriptorSetLayout failed: " + std::to_string(result);
        return false;
    }
    const std::array<VkDescriptorPoolSize, 2> poolSizes{{
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1U}
    }};
    VkDescriptorPoolCreateInfo poolInfo{};
    poolInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    poolInfo.maxSets = 1U;
    poolInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
    poolInfo.pPoolSizes = poolSizes.data();
    result = vkCreateDescriptorPool(context_->device(), &poolInfo, nullptr, &descriptorPool_);
    if (result != VK_SUCCESS) {
        lastError_ = "vkCreateDescriptorPool failed: " + std::to_string(result);
        return false;
    }
    VkDescriptorSetAllocateInfo allocateInfo{};
    allocateInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    allocateInfo.descriptorPool = descriptorPool_;
    allocateInfo.descriptorSetCount = 1U;
    allocateInfo.pSetLayouts = &descriptorSetLayout_;
    result = vkAllocateDescriptorSets(context_->device(), &allocateInfo, &descriptorSet_);
    if (result != VK_SUCCESS) {
        lastError_ = "vkAllocateDescriptorSets failed: " + std::to_string(result);
        return false;
    }
    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    pushRange.offset = 0U;
    pushRange.size = sizeof(OverlayPushConstants);
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{};
    pipelineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipelineLayoutInfo.setLayoutCount = 1U;
    pipelineLayoutInfo.pSetLayouts = &descriptorSetLayout_;
    pipelineLayoutInfo.pushConstantRangeCount = 1U;
    pipelineLayoutInfo.pPushConstantRanges = &pushRange;
    result = vkCreatePipelineLayout(context_->device(), &pipelineLayoutInfo, nullptr, &pipelineLayout_);
    if (result != VK_SUCCESS) {
        lastError_ = "vkCreatePipelineLayout failed: " + std::to_string(result);
        return false;
    }
    return updateDescriptorSet();
}

bool VulkanViewportBackend::updateDescriptorSet() {
    if (descriptorSet_ == VK_NULL_HANDLE) return false;
    const VkDescriptorBufferInfo frameInfo{frameUniformBuffer_.handle, 0U, sizeof(FrameUniformData)};
    const VkDescriptorBufferInfo drawInfo{drawUniformBuffer_.handle, 0U, sizeof(MeshDrawUniforms)};
    std::array<VkWriteDescriptorSet, 2> writes{};
    writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].dstSet = descriptorSet_;
    writes[0].dstBinding = 0U;
    writes[0].descriptorCount = 1U;
    writes[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    writes[0].pBufferInfo = &frameInfo;
    writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[1].dstSet = descriptorSet_;
    writes[1].dstBinding = 1U;
    writes[1].descriptorCount = 1U;
    writes[1].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
    writes[1].pBufferInfo = &drawInfo;
    vkUpdateDescriptorSets(context_->device(), static_cast<std::uint32_t>(writes.size()),
                           writes.data(), 0U, nullptr);
    return true;
}

bool VulkanViewportBackend::ensureDrawCapacity() {
    if (drawIndex_ < drawCapacity_) return true;
    const std::uint32_t nextCapacity = drawCapacity_ > (std::numeric_limits<std::uint32_t>::max() / 2U)
                                           ? std::numeric_limits<std::uint32_t>::max()
                                           : drawCapacity_ * 2U;
    const VkDeviceSize requested = drawUniformStride_ * nextCapacity;
    if (requested > std::numeric_limits<std::uint32_t>::max()) {
        lastError_ = "Dynamic uniform buffer exceeded Vulkan's 32-bit dynamic offset range";
        return false;
    }
    Buffer replacement;
    if (!createBuffer(requested, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, replacement)) return false;
    destroyBuffer(drawUniformBuffer_);
    drawUniformBuffer_ = replacement;
    drawCapacity_ = nextCapacity;
    return updateDescriptorSet();
}

VkShaderModule VulkanViewportBackend::loadShader(const std::string& path) {
    std::vector<std::uint32_t> code;
#if defined(__ANDROID__)
    if (assetManager_ != nullptr) {
        const std::string assetPath = "shaders/" + path;
        AAsset* asset = AAssetManager_open(assetManager_, assetPath.c_str(), AASSET_MODE_BUFFER);
        if (asset == nullptr) {
            lastError_ = "SPIR-V shader asset not found in APK: " + assetPath;
            return VK_NULL_HANDLE;
        }
        const off_t assetLength = AAsset_getLength(asset);
        if (assetLength <= 0 || (assetLength % static_cast<off_t>(sizeof(std::uint32_t))) != 0) {
            lastError_ = "SPIR-V shader asset has invalid size: " + assetPath;
            AAsset_close(asset);
            return VK_NULL_HANDLE;
        }
        code.resize(static_cast<std::size_t>(assetLength) / sizeof(std::uint32_t));
        std::size_t bytesRead = 0U;
        const std::size_t totalBytes = static_cast<std::size_t>(assetLength);
        while (bytesRead < totalBytes) {
            const int chunk = AAsset_read(asset,
                reinterpret_cast<std::uint8_t*>(code.data()) + bytesRead, totalBytes - bytesRead);
            if (chunk <= 0) break;
            bytesRead += static_cast<std::size_t>(chunk);
        }
        AAsset_close(asset);
        if (bytesRead != totalBytes) {
            lastError_ = "Could not read complete SPIR-V shader asset: " + assetPath;
            return VK_NULL_HANDLE;
        }
    } else
#endif
    {
        const std::string filePath = shaderDirectory_.empty() ? path : shaderDirectory_ + "/" + path;
        std::ifstream stream(filePath, std::ios::binary);
        if (!stream) {
            lastError_ = "SPIR-V shader not found: " + filePath;
            return VK_NULL_HANDLE;
        }
        std::vector<char> bytes((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
        if (bytes.empty() || bytes.size() % sizeof(std::uint32_t) != 0U) {
            lastError_ = "SPIR-V shader has invalid size: " + filePath;
            return VK_NULL_HANDLE;
        }
        code.resize(bytes.size() / sizeof(std::uint32_t));
        std::memcpy(code.data(), bytes.data(), bytes.size());
    }
    if (code.empty()) {
        lastError_ = "SPIR-V shader is empty: " + path;
        return VK_NULL_HANDLE;
    }
    constexpr std::uint32_t kSpirvMagic = 0x07230203U;
    if (code.front() != kSpirvMagic) {
        lastError_ = "SPIR-V shader has invalid magic/header: " + path;
        return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo moduleInfo{};
    moduleInfo.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    moduleInfo.codeSize = code.size() * sizeof(std::uint32_t);
    moduleInfo.pCode = code.data();
    VkShaderModule module = VK_NULL_HANDLE;
    const VkResult result = vkCreateShaderModule(context_->device(), &moduleInfo, nullptr, &module);
    if (result != VK_SUCCESS) {
        lastError_ = "vkCreateShaderModule failed for " + path + ": " + std::to_string(result);
        return VK_NULL_HANDLE;
    }
    return module;
}

bool VulkanViewportBackend::createPipeline(RenderPipelineKind kind, const std::string& vertexShader,
                                           const std::string& fragmentShader,
                                           VkPrimitiveTopology topology, bool vertexInput,
                                           bool depthTest, bool depthWrite, bool alphaBlend) {
    const std::string extension = ".spv";
    VkShaderModule vertexModule = loadShader(vertexShader + extension);
    if (vertexModule == VK_NULL_HANDLE) return false;
    VkShaderModule fragmentModule = loadShader(fragmentShader + extension);
    if (fragmentModule == VK_NULL_HANDLE) {
        vkDestroyShaderModule(context_->device(), vertexModule, nullptr);
        return false;
    }
    std::array<VkPipelineShaderStageCreateInfo, 2> stages{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vertexModule;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = fragmentModule;
    stages[1].pName = "main";
    VkVertexInputBindingDescription vertexBinding{0U, sizeof(geometry::GPUVertex), VK_VERTEX_INPUT_RATE_VERTEX};
    const std::array<VkVertexInputAttributeDescription, 3> meshAttributes{{
        {0U, 0U, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(geometry::GPUVertex, position))},
        {1U, 0U, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(geometry::GPUVertex, normal))},
        {2U, 0U, VK_FORMAT_R32G32_SFLOAT, static_cast<std::uint32_t>(offsetof(geometry::GPUVertex, uv))}
    }};
    VkVertexInputBindingDescription overlayBinding{0U, sizeof(editor::OverlayVertex), VK_VERTEX_INPUT_RATE_VERTEX};
    const std::array<VkVertexInputAttributeDescription, 2> overlayAttributes{{
        {0U, 0U, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(editor::OverlayVertex, position))},
        {1U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(offsetof(editor::OverlayVertex, color))}
    }};
    VkPipelineVertexInputStateCreateInfo vertexInfo{};
    vertexInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    if (vertexInput) {
        if (kind == RenderPipelineKind::WorkbenchOpaque) {
            vertexInfo.vertexBindingDescriptionCount = 1U;
            vertexInfo.pVertexBindingDescriptions = &vertexBinding;
            vertexInfo.vertexAttributeDescriptionCount = static_cast<std::uint32_t>(meshAttributes.size());
            vertexInfo.pVertexAttributeDescriptions = meshAttributes.data();
        } else {
            vertexInfo.vertexBindingDescriptionCount = 1U;
            vertexInfo.pVertexBindingDescriptions = &overlayBinding;
            vertexInfo.vertexAttributeDescriptionCount = static_cast<std::uint32_t>(overlayAttributes.size());
            vertexInfo.pVertexAttributeDescriptions = overlayAttributes.data();
        }
    }
    VkPipelineInputAssemblyStateCreateInfo assemblyInfo{};
    assemblyInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    assemblyInfo.topology = topology;
    assemblyInfo.primitiveRestartEnable = VK_FALSE;
    VkPipelineViewportStateCreateInfo viewportInfo{};
    viewportInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    viewportInfo.viewportCount = 1U;
    viewportInfo.scissorCount = 1U;
    VkPipelineRasterizationStateCreateInfo rasterInfo{};
    rasterInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rasterInfo.depthClampEnable = VK_FALSE;
    rasterInfo.rasterizerDiscardEnable = VK_FALSE;
    rasterInfo.polygonMode = VK_POLYGON_MODE_FILL;
    rasterInfo.cullMode = VK_CULL_MODE_NONE;
    rasterInfo.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rasterInfo.depthBiasEnable = VK_FALSE;
    rasterInfo.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo multisampleInfo{};
    multisampleInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    multisampleInfo.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depthInfo{};
    depthInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    depthInfo.depthTestEnable = depthTest ? VK_TRUE : VK_FALSE;
    depthInfo.depthWriteEnable = depthWrite ? VK_TRUE : VK_FALSE;
    depthInfo.depthCompareOp = kind == RenderPipelineKind::Grid ? VK_COMPARE_OP_LESS_OR_EQUAL : VK_COMPARE_OP_LESS;
    depthInfo.depthBoundsTestEnable = VK_FALSE;
    depthInfo.stencilTestEnable = VK_FALSE;
    VkPipelineColorBlendAttachmentState blendAttachment{};
    blendAttachment.blendEnable = alphaBlend ? VK_TRUE : VK_FALSE;
    blendAttachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    blendAttachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAttachment.colorBlendOp = VK_BLEND_OP_ADD;
    blendAttachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    blendAttachment.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blendAttachment.alphaBlendOp = VK_BLEND_OP_ADD;
    blendAttachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                     VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blendInfo{};
    blendInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blendInfo.logicOpEnable = VK_FALSE;
    blendInfo.attachmentCount = 1U;
    blendInfo.pAttachments = &blendAttachment;
    const std::array<VkDynamicState, 2> dynamicStates{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamicInfo{};
    dynamicInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamicInfo.dynamicStateCount = static_cast<std::uint32_t>(dynamicStates.size());
    dynamicInfo.pDynamicStates = dynamicStates.data();
    VkGraphicsPipelineCreateInfo pipelineInfo{};
    pipelineInfo.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    pipelineInfo.stageCount = static_cast<std::uint32_t>(stages.size());
    pipelineInfo.pStages = stages.data();
    pipelineInfo.pVertexInputState = &vertexInfo;
    pipelineInfo.pInputAssemblyState = &assemblyInfo;
    pipelineInfo.pViewportState = &viewportInfo;
    pipelineInfo.pRasterizationState = &rasterInfo;
    pipelineInfo.pMultisampleState = &multisampleInfo;
    pipelineInfo.pDepthStencilState = &depthInfo;
    pipelineInfo.pColorBlendState = &blendInfo;
    pipelineInfo.pDynamicState = &dynamicInfo;
    pipelineInfo.layout = pipelineLayout_;
    pipelineInfo.renderPass = swapchain_->renderPass();
    pipelineInfo.subpass = 0U;
    const VkResult result = vkCreateGraphicsPipelines(context_->device(), VK_NULL_HANDLE, 1U,
                                                      &pipelineInfo, nullptr,
                                                      &pipelines_[pipelineIndex(kind)]);
    vkDestroyShaderModule(context_->device(), fragmentModule, nullptr);
    vkDestroyShaderModule(context_->device(), vertexModule, nullptr);
    if (result != VK_SUCCESS) {
        lastError_ = "vkCreateGraphicsPipelines failed: " + std::to_string(result);
        return false;
    }
    return true;
}

bool VulkanViewportBackend::createPipelines() {
    return createPipeline(RenderPipelineKind::WorkbenchOpaque, "workbench.vert", "workbench.frag",
                          VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, true, true, true, false) &&
           createPipeline(RenderPipelineKind::Grid, "grid.vert", "grid.frag",
                          VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, false, true, false, true) &&
           createPipeline(RenderPipelineKind::OverlayLinesDepth, "overlay.vert", "overlay.frag",
                          VK_PRIMITIVE_TOPOLOGY_LINE_LIST, true, true, false, true) &&
           createPipeline(RenderPipelineKind::OverlayLinesXray, "overlay.vert", "overlay.frag",
                          VK_PRIMITIVE_TOPOLOGY_LINE_LIST, true, false, false, true) &&
           createPipeline(RenderPipelineKind::OverlayTrianglesXray, "overlay.vert", "overlay.frag",
                          VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, true, false, false, true);
}

bool VulkanViewportBackend::uploadMesh(MeshSlotId slot,
                                       const std::vector<geometry::GPUVertex>& vertices,
                                       const std::vector<std::uint32_t>& indices) {
    if (vertices.empty() || indices.empty()) {
        lastError_ = "Refusing to upload an empty Vulkan mesh slot";
        return false;
    }
    MeshBuffers replacement;
    if (!createBuffer(static_cast<VkDeviceSize>(vertices.size() * sizeof(geometry::GPUVertex)),
                      VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, replacement.vertices) ||
        !writeBuffer(replacement.vertices, vertices.data(),
                     static_cast<VkDeviceSize>(vertices.size() * sizeof(geometry::GPUVertex))) ||
        !createBuffer(static_cast<VkDeviceSize>(indices.size() * sizeof(std::uint32_t)),
                      VK_BUFFER_USAGE_INDEX_BUFFER_BIT, replacement.indices) ||
        !writeBuffer(replacement.indices, indices.data(),
                     static_cast<VkDeviceSize>(indices.size() * sizeof(std::uint32_t)))) {
        destroyBuffer(replacement.vertices);
        destroyBuffer(replacement.indices);
        return false;
    }
    replacement.indexCount = static_cast<std::uint32_t>(indices.size());
    const auto found = meshes_.find(slot);
    if (found != meshes_.end()) {
        destroyBuffer(found->second.vertices);
        destroyBuffer(found->second.indices);
        found->second = replacement;
    } else {
        meshes_.emplace(slot, replacement);
    }
    return true;
}

void VulkanViewportBackend::destroyMesh(MeshSlotId slot) {
    const auto found = meshes_.find(slot);
    if (found == meshes_.end()) return;
    destroyBuffer(found->second.vertices);
    destroyBuffer(found->second.indices);
    meshes_.erase(found);
}

bool VulkanViewportBackend::uploadOverlays(const editor::OverlayDrawList& overlays) {
    Buffer depthLines;
    Buffer xrayLines;
    Buffer xrayTriangles;
    Buffer xrayIndices;
    const auto createVertexBuffer = [this](const auto& vertices, Buffer& buffer) {
        if (vertices.empty()) return true;
        const VkDeviceSize bytes = static_cast<VkDeviceSize>(vertices.size() * sizeof(vertices.front()));
        return createBuffer(bytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, buffer) &&
               writeBuffer(buffer, vertices.data(), bytes);
    };
    if (!createVertexBuffer(overlays.depthTestedLines, depthLines) ||
        !createVertexBuffer(overlays.xrayLines, xrayLines) ||
        !createVertexBuffer(overlays.xrayTriangles, xrayTriangles)) {
        destroyBuffer(depthLines);
        destroyBuffer(xrayLines);
        destroyBuffer(xrayTriangles);
        return false;
    }
    if (!overlays.xrayTriangleIndices.empty()) {
        const VkDeviceSize bytes = static_cast<VkDeviceSize>(overlays.xrayTriangleIndices.size() * sizeof(std::uint32_t));
        if (!createBuffer(bytes, VK_BUFFER_USAGE_INDEX_BUFFER_BIT, xrayIndices) ||
            !writeBuffer(xrayIndices, overlays.xrayTriangleIndices.data(), bytes)) {
            destroyBuffer(depthLines);
            destroyBuffer(xrayLines);
            destroyBuffer(xrayTriangles);
            destroyBuffer(xrayIndices);
            return false;
        }
    }
    destroyBuffer(depthLinesBuffer_);
    destroyBuffer(xrayLinesBuffer_);
    destroyBuffer(xrayTrianglesBuffer_);
    destroyBuffer(xrayTriangleIndicesBuffer_);
    depthLinesBuffer_ = depthLines;
    xrayLinesBuffer_ = xrayLines;
    xrayTrianglesBuffer_ = xrayTriangles;
    xrayTriangleIndicesBuffer_ = xrayIndices;
    depthLineVertexCount_ = static_cast<std::uint32_t>(overlays.depthTestedLines.size());
    xrayLineVertexCount_ = static_cast<std::uint32_t>(overlays.xrayLines.size());
    xrayTriangleIndexCount_ = static_cast<std::uint32_t>(overlays.xrayTriangleIndices.size());
    return true;
}

bool VulkanViewportBackend::beginFrame(const FrameUniformData& frameUniforms) {
    if (context_ == nullptr || swapchain_ == nullptr) return false;
    std::string error;
    if (!swapchain_->beginFrame(error)) {
        if (!error.empty()) lastError_ = error;
        return false;
    }
    frameUniforms_ = frameUniforms;
    if (!writeBuffer(frameUniformBuffer_, &frameUniforms_, sizeof(frameUniforms_))) {
        lastError_ = "Failed to write Vulkan frame uniform buffer";
        (void)swapchain_->endFrame(error);
        return false;
    }
    drawIndex_ = 0U;
    activePipeline_.reset();
    VkCommandBuffer command = commandBuffer();
    const VkExtent2D extent = swapchain_->extent();
    const VkViewport viewport{0.0f, 0.0f, static_cast<float>(extent.width),
                               static_cast<float>(extent.height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(command, 0U, 1U, &viewport);
    vkCmdSetScissor(command, 0U, 1U, &scissor);
    return true;
}

VkCommandBuffer VulkanViewportBackend::commandBuffer() const noexcept {
    return swapchain_ == nullptr ? VK_NULL_HANDLE : swapchain_->activeCommandBuffer();
}

void VulkanViewportBackend::bindPipeline(RenderPipelineKind pipeline) {
    activePipeline_ = pipeline;
    const VkPipeline handle = pipelines_[pipelineIndex(pipeline)];
    if (handle != VK_NULL_HANDLE && commandBuffer() != VK_NULL_HANDLE)
        vkCmdBindPipeline(commandBuffer(), VK_PIPELINE_BIND_POINT_GRAPHICS, handle);
}

void VulkanViewportBackend::bindDescriptorSet(std::uint32_t dynamicOffset) {
    const VkCommandBuffer command = commandBuffer();
    if (command == VK_NULL_HANDLE || descriptorSet_ == VK_NULL_HANDLE) return;
    vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout_, 0U, 1U,
                            &descriptorSet_, 1U, &dynamicOffset);
}

void VulkanViewportBackend::drawMesh(MeshSlotId slot, const MeshDrawUniforms& drawData) {
    if (!activePipeline_.has_value() || *activePipeline_ != RenderPipelineKind::WorkbenchOpaque) return;
    const auto found = meshes_.find(slot);
    if (found == meshes_.end() || commandBuffer() == VK_NULL_HANDLE || !ensureDrawCapacity()) return;
    const VkDeviceSize offset = drawUniformStride_ * drawIndex_;
    if (drawUniformBuffer_.mapped == nullptr || offset + sizeof(drawData) > drawUniformBuffer_.size) return;
    std::memcpy(static_cast<std::uint8_t*>(drawUniformBuffer_.mapped) + offset,
                &drawData, sizeof(drawData));
    const VkResult flushResult = vmaFlushAllocation(context_->allocator(),
                                                     drawUniformBuffer_.allocation,
                                                     offset, sizeof(drawData));
    if (flushResult != VK_SUCCESS) {
        lastError_ = "draw uniform flush failed: " + std::to_string(flushResult);
        return;
    }
    const VkCommandBuffer command = commandBuffer();
    const std::array<VkBuffer, 1> vertexBuffers{found->second.vertices.handle};
    const std::array<VkDeviceSize, 1> vertexOffsets{0U};
    vkCmdBindVertexBuffers(command, 0U, 1U, vertexBuffers.data(), vertexOffsets.data());
    vkCmdBindIndexBuffer(command, found->second.indices.handle, 0U, VK_INDEX_TYPE_UINT32);
    bindDescriptorSet(static_cast<std::uint32_t>(offset));
    vkCmdDrawIndexed(command, found->second.indexCount, 1U, 0U, 0, 0U);
    ++drawIndex_;
}

void VulkanViewportBackend::drawGrid(const GridPushConstants& gridParams) {
    if (!activePipeline_.has_value() || *activePipeline_ != RenderPipelineKind::Grid ||
        commandBuffer() == VK_NULL_HANDLE) return;
    bindDescriptorSet(0U);
    vkCmdPushConstants(commandBuffer(), pipelineLayout_, VK_SHADER_STAGE_FRAGMENT_BIT,
                       0U, sizeof(gridParams), &gridParams);
    vkCmdDraw(commandBuffer(), 3U, 1U, 0U, 0U);
}

void VulkanViewportBackend::pushOverlayConstants(bool xray) {
    OverlayPushConstants constants;
    constants.viewProj = frameUniforms_.viewProj;
    constants.depthBias = xray ? 0.002f : 0.0f;
    vkCmdPushConstants(commandBuffer(), pipelineLayout_, VK_SHADER_STAGE_VERTEX_BIT,
                       0U, sizeof(constants), &constants);
}

void VulkanViewportBackend::drawOverlayLines(bool xray, std::uint32_t vertexCount) {
    const RenderPipelineKind required = xray ? RenderPipelineKind::OverlayLinesXray
                                              : RenderPipelineKind::OverlayLinesDepth;
    if (!activePipeline_.has_value() || *activePipeline_ != required || commandBuffer() == VK_NULL_HANDLE)
        return;
    const Buffer& buffer = xray ? xrayLinesBuffer_ : depthLinesBuffer_;
    const std::uint32_t available = xray ? xrayLineVertexCount_ : depthLineVertexCount_;
    if (buffer.handle == VK_NULL_HANDLE || vertexCount == 0U) return;
    const VkDeviceSize offset = 0U;
    vkCmdBindVertexBuffers(commandBuffer(), 0U, 1U, &buffer.handle, &offset);
    pushOverlayConstants(xray);
    vkCmdDraw(commandBuffer(), std::min(vertexCount, available), 1U, 0U, 0U);
}

void VulkanViewportBackend::drawOverlayTriangles(std::uint32_t indexCount) {
    if (!activePipeline_.has_value() || *activePipeline_ != RenderPipelineKind::OverlayTrianglesXray ||
        commandBuffer() == VK_NULL_HANDLE || xrayTrianglesBuffer_.handle == VK_NULL_HANDLE ||
        xrayTriangleIndicesBuffer_.handle == VK_NULL_HANDLE) return;
    const VkDeviceSize offset = 0U;
    vkCmdBindVertexBuffers(commandBuffer(), 0U, 1U, &xrayTrianglesBuffer_.handle, &offset);
    vkCmdBindIndexBuffer(commandBuffer(), xrayTriangleIndicesBuffer_.handle, 0U, VK_INDEX_TYPE_UINT32);
    pushOverlayConstants(true);
    vkCmdDrawIndexed(commandBuffer(), std::min(indexCount, xrayTriangleIndexCount_), 1U, 0U, 0, 0U);
}

void VulkanViewportBackend::endFrame() {
    if (swapchain_ == nullptr || !swapchain_->frameActive()) return;
    std::string error;
    if (!swapchain_->endFrame(error) && !error.empty()) lastError_ = error;
    activePipeline_.reset();
}

void VulkanViewportBackend::shutdown() noexcept {
    if (context_ != nullptr && context_->device() != VK_NULL_HANDLE)
        (void)vkDeviceWaitIdle(context_->device());
    for (auto& entry : meshes_) {
        destroyBuffer(entry.second.vertices);
        destroyBuffer(entry.second.indices);
    }
    meshes_.clear();
    destroyBuffer(frameUniformBuffer_);
    destroyBuffer(drawUniformBuffer_);
    destroyBuffer(depthLinesBuffer_);
    destroyBuffer(xrayLinesBuffer_);
    destroyBuffer(xrayTrianglesBuffer_);
    destroyBuffer(xrayTriangleIndicesBuffer_);
    if (context_ != nullptr && context_->device() != VK_NULL_HANDLE) {
        for (VkPipeline& pipeline : pipelines_) {
            if (pipeline != VK_NULL_HANDLE) vkDestroyPipeline(context_->device(), pipeline, nullptr);
            pipeline = VK_NULL_HANDLE;
        }
        if (pipelineLayout_ != VK_NULL_HANDLE)
            vkDestroyPipelineLayout(context_->device(), pipelineLayout_, nullptr);
        if (descriptorPool_ != VK_NULL_HANDLE)
            vkDestroyDescriptorPool(context_->device(), descriptorPool_, nullptr);
        if (descriptorSetLayout_ != VK_NULL_HANDLE)
            vkDestroyDescriptorSetLayout(context_->device(), descriptorSetLayout_, nullptr);
    }
    pipelineLayout_ = VK_NULL_HANDLE;
    descriptorPool_ = VK_NULL_HANDLE;
    descriptorSetLayout_ = VK_NULL_HANDLE;
    descriptorSet_ = VK_NULL_HANDLE;
    drawCapacity_ = 0U;
    drawIndex_ = 0U;
    depthLineVertexCount_ = 0U;
    xrayLineVertexCount_ = 0U;
    xrayTriangleIndexCount_ = 0U;
    activePipeline_.reset();
    context_ = nullptr;
    swapchain_ = nullptr;
#if defined(__ANDROID__)
    assetManager_ = nullptr;
#endif
}

}  // namespace aether::vulkan

#endif  // defined(AETHER_HAS_VULKAN) || defined(__ANDROID__)
