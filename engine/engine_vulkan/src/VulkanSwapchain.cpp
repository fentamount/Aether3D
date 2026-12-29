#include "aether/vulkan/VulkanSwapchain.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace aether::vulkan {

VulkanSwapchain::~VulkanSwapchain() { destroy(); }

bool VulkanSwapchain::create(VulkanContext& context, std::uint32_t width,
                             std::uint32_t height, std::string& error) {
    destroy();
    context_ = &context;
    if (width == 0U || height == 0U) {
        error = "Swapchain extent must be non-zero";
        destroy();
        return false;
    }

    VkSurfaceCapabilitiesKHR capabilities{};
    VkResult result = vkGetPhysicalDeviceSurfaceCapabilitiesKHR(
        context.physicalDevice(), context.surface(), &capabilities);
    if (result != VK_SUCCESS) {
        error = "vkGetPhysicalDeviceSurfaceCapabilitiesKHR failed: " + std::to_string(result);
        destroy();
        return false;
    }

    std::uint32_t formatCount = 0U;
    result = vkGetPhysicalDeviceSurfaceFormatsKHR(context.physicalDevice(), context.surface(),
                                                   &formatCount, nullptr);
    if (result != VK_SUCCESS || formatCount == 0U) {
        error = "No Vulkan surface formats available";
        destroy();
        return false;
    }
    std::vector<VkSurfaceFormatKHR> surfaceFormats(formatCount);
    (void)vkGetPhysicalDeviceSurfaceFormatsKHR(context.physicalDevice(), context.surface(),
                                               &formatCount, surfaceFormats.data());
    VkSurfaceFormatKHR selectedFormat = surfaceFormats.front();
    for (const VkSurfaceFormatKHR candidate : surfaceFormats) {
        if (candidate.format == VK_FORMAT_B8G8R8A8_UNORM &&
            candidate.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            selectedFormat = candidate;
            break;
        }
    }
    format_ = selectedFormat.format;
    depthFormat_ = context.findDepthFormat();
    if (depthFormat_ == VK_FORMAT_UNDEFINED) {
        error = "No supported depth attachment format (D32_SFLOAT/D24_UNORM_S8_UINT)";
        destroy();
        return false;
    }

    VkExtent2D selectedExtent{};
    if (capabilities.currentExtent.width != std::numeric_limits<std::uint32_t>::max()) {
        selectedExtent = capabilities.currentExtent;
    } else {
        selectedExtent.width = std::clamp(width, capabilities.minImageExtent.width,
                                          capabilities.maxImageExtent.width);
        selectedExtent.height = std::clamp(height, capabilities.minImageExtent.height,
                                           capabilities.maxImageExtent.height);
    }
    extent_ = selectedExtent;

    std::uint32_t imageCount = capabilities.minImageCount + 1U;
    if (capabilities.maxImageCount > 0U) imageCount = std::min(imageCount, capabilities.maxImageCount);
    VkSwapchainCreateInfoKHR swapchainInfo{};
    swapchainInfo.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    swapchainInfo.surface = context.surface();
    swapchainInfo.minImageCount = imageCount;
    swapchainInfo.imageFormat = format_;
    swapchainInfo.imageColorSpace = selectedFormat.colorSpace;
    swapchainInfo.imageExtent = extent_;
    swapchainInfo.imageArrayLayers = 1U;
    swapchainInfo.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    const std::array<std::uint32_t, 2> queueFamilies{context.graphicsFamily(), context.presentFamily()};
    if (context.graphicsFamily() != context.presentFamily()) {
        swapchainInfo.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
        swapchainInfo.queueFamilyIndexCount = static_cast<std::uint32_t>(queueFamilies.size());
        swapchainInfo.pQueueFamilyIndices = queueFamilies.data();
    } else {
        swapchainInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
    swapchainInfo.preTransform = capabilities.currentTransform;
    swapchainInfo.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    swapchainInfo.presentMode = VK_PRESENT_MODE_FIFO_KHR;
    swapchainInfo.clipped = VK_TRUE;
    result = vkCreateSwapchainKHR(context.device(), &swapchainInfo, nullptr, &swapchain_);
    if (result != VK_SUCCESS) {
        error = "vkCreateSwapchainKHR failed: " + std::to_string(result);
        destroy();
        return false;
    }
    (void)vkGetSwapchainImagesKHR(context.device(), swapchain_, &imageCount, nullptr);
    images_.resize(imageCount);
    (void)vkGetSwapchainImagesKHR(context.device(), swapchain_, &imageCount, images_.data());

    views_.reserve(imageCount);
    for (const VkImage image : images_) {
        VkImageViewCreateInfo viewInfo{};
    viewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        viewInfo.image = image;
        viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        viewInfo.format = format_;
        viewInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0U, 1U, 0U, 1U};
        VkImageView view = VK_NULL_HANDLE;
        result = vkCreateImageView(context.device(), &viewInfo, nullptr, &view);
        if (result != VK_SUCCESS) {
            error = "Swapchain image view creation failed: " + std::to_string(result);
            destroy();
            return false;
        }
        views_.push_back(view);
    }

    depthImages_.reserve(imageCount);
    depthAllocations_.reserve(imageCount);
    depthViews_.reserve(imageCount);
    for (std::uint32_t i = 0U; i < imageCount; ++i) {
        VkImageCreateInfo imageInfo{};
    imageInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imageInfo.imageType = VK_IMAGE_TYPE_2D;
        imageInfo.format = depthFormat_;
        imageInfo.extent = {extent_.width, extent_.height, 1U};
        imageInfo.mipLevels = 1U;
        imageInfo.arrayLayers = 1U;
        imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imageInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
        imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        VmaAllocationCreateInfo allocationInfo{};
        allocationInfo.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
        VkImage depthImage = VK_NULL_HANDLE;
        VmaAllocation allocation = VK_NULL_HANDLE;
        result = vmaCreateImage(context.allocator(), &imageInfo, &allocationInfo,
                                &depthImage, &allocation, nullptr);
        if (result != VK_SUCCESS) {
            error = "Depth image allocation failed: " + std::to_string(result);
            destroy();
            return false;
        }
        depthImages_.push_back(depthImage);
        depthAllocations_.push_back(allocation);
        VkImageViewCreateInfo depthViewInfo{};
    depthViewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        depthViewInfo.image = depthImage;
        depthViewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        depthViewInfo.format = depthFormat_;
        depthViewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        if (depthFormat_ == VK_FORMAT_D24_UNORM_S8_UINT)
            depthViewInfo.subresourceRange.aspectMask |= VK_IMAGE_ASPECT_STENCIL_BIT;
        depthViewInfo.subresourceRange.baseMipLevel = 0U;
        depthViewInfo.subresourceRange.levelCount = 1U;
        depthViewInfo.subresourceRange.baseArrayLayer = 0U;
        depthViewInfo.subresourceRange.layerCount = 1U;
        VkImageView depthView = VK_NULL_HANDLE;
        result = vkCreateImageView(context.device(), &depthViewInfo, nullptr, &depthView);
        if (result != VK_SUCCESS) {
            error = "Depth image view creation failed: " + std::to_string(result);
            destroy();
            return false;
        }
        depthViews_.push_back(depthView);
    }

    const std::array<VkAttachmentDescription, 2> attachments{{
        {0U, format_, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_CLEAR,
         VK_ATTACHMENT_STORE_OP_STORE, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
         VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_IMAGE_LAYOUT_UNDEFINED,
         VK_IMAGE_LAYOUT_PRESENT_SRC_KHR},
        {0U, depthFormat_, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_CLEAR,
         VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
         VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_IMAGE_LAYOUT_UNDEFINED,
         VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL}
    }};
    const VkAttachmentReference colorReference{0U, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference depthReference{1U, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1U;
    subpass.pColorAttachments = &colorReference;
    subpass.pDepthStencilAttachment = &depthReference;
    VkSubpassDependency dependency{};
    dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
    dependency.dstSubpass = 0U;
    dependency.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                              VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dependency.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                              VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dependency.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                              VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    VkRenderPassCreateInfo renderPassInfo{};
    renderPassInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    renderPassInfo.attachmentCount = static_cast<std::uint32_t>(attachments.size());
    renderPassInfo.pAttachments = attachments.data();
    renderPassInfo.subpassCount = 1U;
    renderPassInfo.pSubpasses = &subpass;
    renderPassInfo.dependencyCount = 1U;
    renderPassInfo.pDependencies = &dependency;
    result = vkCreateRenderPass(context.device(), &renderPassInfo, nullptr, &renderPass_);
    if (result != VK_SUCCESS) {
        error = "Depth-enabled render pass creation failed: " + std::to_string(result);
        destroy();
        return false;
    }

    framebuffers_.reserve(imageCount);
    for (std::size_t i = 0U; i < views_.size(); ++i) {
        const std::array<VkImageView, 2> framebufferAttachments{views_[i], depthViews_[i]};
        VkFramebufferCreateInfo framebufferInfo{};
    framebufferInfo.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        framebufferInfo.renderPass = renderPass_;
        framebufferInfo.attachmentCount = static_cast<std::uint32_t>(framebufferAttachments.size());
        framebufferInfo.pAttachments = framebufferAttachments.data();
        framebufferInfo.width = extent_.width;
        framebufferInfo.height = extent_.height;
        framebufferInfo.layers = 1U;
        VkFramebuffer framebuffer = VK_NULL_HANDLE;
        result = vkCreateFramebuffer(context.device(), &framebufferInfo, nullptr, &framebuffer);
        if (result != VK_SUCCESS) {
            error = "Framebuffer creation failed: " + std::to_string(result);
            destroy();
            return false;
        }
        framebuffers_.push_back(framebuffer);
    }

    VkCommandPoolCreateInfo poolInfo{};
    poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    poolInfo.queueFamilyIndex = context.graphicsFamily();
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    result = vkCreateCommandPool(context.device(), &poolInfo, nullptr, &commandPool_);
    if (result != VK_SUCCESS) {
        error = "Command pool creation failed: " + std::to_string(result);
        destroy();
        return false;
    }
    commands_.resize(imageCount);
    VkCommandBufferAllocateInfo commandInfo{};
    commandInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    commandInfo.commandPool = commandPool_;
    commandInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    commandInfo.commandBufferCount = imageCount;
    result = vkAllocateCommandBuffers(context.device(), &commandInfo, commands_.data());
    if (result != VK_SUCCESS) {
        error = "Command buffer allocation failed: " + std::to_string(result);
        destroy();
        return false;
    }

    VkSemaphoreCreateInfo semaphoreInfo{};
    semaphoreInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
    result = vkCreateSemaphore(context.device(), &semaphoreInfo, nullptr, &imageAvailable_);
    if (result == VK_SUCCESS)
        result = vkCreateSemaphore(context.device(), &semaphoreInfo, nullptr, &renderFinished_);
    if (result != VK_SUCCESS) {
        error = "Swapchain semaphore creation failed: " + std::to_string(result);
        destroy();
        return false;
    }
    VkFenceCreateInfo fenceInfo{};
    fenceInfo.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    result = vkCreateFence(context.device(), &fenceInfo, nullptr, &inFlight_);
    if (result != VK_SUCCESS) {
        error = "Swapchain fence creation failed: " + std::to_string(result);
        destroy();
        return false;
    }
    return true;
}

bool VulkanSwapchain::beginFrame(std::string& error) {
    if (context_ == nullptr || swapchain_ == VK_NULL_HANDLE || inFlight_ == VK_NULL_HANDLE ||
        imageAvailable_ == VK_NULL_HANDLE || renderFinished_ == VK_NULL_HANDLE || frameActive_) return false;
    VkDevice device = context_->device();
    VkResult result = vkWaitForFences(device, 1U, &inFlight_, VK_TRUE, UINT64_MAX);
    if (result != VK_SUCCESS) {
        error = "vkWaitForFences failed: " + std::to_string(result);
        return false;
    }
    result = vkAcquireNextImageKHR(device, swapchain_, UINT64_MAX, imageAvailable_,
                                   VK_NULL_HANDLE, &currentImageIndex_);
    if (result == VK_ERROR_OUT_OF_DATE_KHR) return false;
    if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR) {
        error = "vkAcquireNextImageKHR failed: " + std::to_string(result);
        return false;
    }
    if (currentImageIndex_ >= commands_.size()) {
        error = "vkAcquireNextImageKHR returned an out-of-range image index";
        return false;
    }
    VkCommandBuffer command = commands_[currentImageIndex_];
    result = vkResetCommandBuffer(command, 0U);
    if (result != VK_SUCCESS) {
        error = "vkResetCommandBuffer failed: " + std::to_string(result);
        return false;
    }
    VkCommandBufferBeginInfo beginInfo{};
    beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    result = vkBeginCommandBuffer(command, &beginInfo);
    if (result != VK_SUCCESS) {
        error = "vkBeginCommandBuffer failed: " + std::to_string(result);
        return false;
    }
    std::array<VkClearValue, 2> clearValues{};
    clearValues[0].color = {{0.075f, 0.085f, 0.105f, 1.0f}};
    clearValues[1].depthStencil = {1.0f, 0U};
    VkRenderPassBeginInfo renderPassBegin{};
    renderPassBegin.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    renderPassBegin.renderPass = renderPass_;
    renderPassBegin.framebuffer = framebuffers_[currentImageIndex_];
    renderPassBegin.renderArea = {{0, 0}, extent_};
    renderPassBegin.clearValueCount = static_cast<std::uint32_t>(clearValues.size());
    renderPassBegin.pClearValues = clearValues.data();
    vkCmdBeginRenderPass(command, &renderPassBegin, VK_SUBPASS_CONTENTS_INLINE);
    frameActive_ = true;
    return true;
}

bool VulkanSwapchain::endFrame(std::string& error) {
    if (context_ == nullptr || !frameActive_) return false;
    VkDevice device = context_->device();
    VkCommandBuffer command = commands_[currentImageIndex_];
    vkCmdEndRenderPass(command);
    VkResult result = vkEndCommandBuffer(command);
    if (result != VK_SUCCESS) {
        error = "vkEndCommandBuffer failed: " + std::to_string(result);
        frameActive_ = false;
        return false;
    }
    const VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo submitInfo{};
    submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submitInfo.waitSemaphoreCount = 1U;
    submitInfo.pWaitSemaphores = &imageAvailable_;
    submitInfo.pWaitDstStageMask = &waitStage;
    submitInfo.commandBufferCount = 1U;
    submitInfo.pCommandBuffers = &command;
    submitInfo.signalSemaphoreCount = 1U;
    submitInfo.pSignalSemaphores = &renderFinished_;
    result = vkResetFences(device, 1U, &inFlight_);
    if (result != VK_SUCCESS) {
        error = "vkResetFences failed: " + std::to_string(result);
        frameActive_ = false;
        return false;
    }
    result = vkQueueSubmit(context_->graphicsQueue(), 1U, &submitInfo, inFlight_);
    if (result != VK_SUCCESS) {
        error = "vkQueueSubmit failed: " + std::to_string(result);
        frameActive_ = false;
        // Do not leave a reset (unsignalled) fence for a later infinite wait.
        vkDestroyFence(device, inFlight_, nullptr);
        inFlight_ = VK_NULL_HANDLE;
        VkFenceCreateInfo recoveryFenceInfo{};
        recoveryFenceInfo.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        recoveryFenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        if (vkCreateFence(device, &recoveryFenceInfo, nullptr, &inFlight_) != VK_SUCCESS)
            inFlight_ = VK_NULL_HANDLE;
        // The failed submit did not consume imageAvailable_; replace both binary semaphores
        // so a later acquire cannot reuse a still-signalled semaphore.
        if (imageAvailable_ != VK_NULL_HANDLE) vkDestroySemaphore(device, imageAvailable_, nullptr);
        if (renderFinished_ != VK_NULL_HANDLE) vkDestroySemaphore(device, renderFinished_, nullptr);
        imageAvailable_ = VK_NULL_HANDLE;
        renderFinished_ = VK_NULL_HANDLE;
        VkSemaphoreCreateInfo recoverySemaphoreInfo{};
        recoverySemaphoreInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if (vkCreateSemaphore(device, &recoverySemaphoreInfo, nullptr, &imageAvailable_) != VK_SUCCESS)
            imageAvailable_ = VK_NULL_HANDLE;
        if (vkCreateSemaphore(device, &recoverySemaphoreInfo, nullptr, &renderFinished_) != VK_SUCCESS)
            renderFinished_ = VK_NULL_HANDLE;
        return false;
    }
    VkPresentInfoKHR presentInfo{};
    presentInfo.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    presentInfo.waitSemaphoreCount = 1U;
    presentInfo.pWaitSemaphores = &renderFinished_;
    presentInfo.swapchainCount = 1U;
    presentInfo.pSwapchains = &swapchain_;
    presentInfo.pImageIndices = &currentImageIndex_;
    result = vkQueuePresentKHR(context_->presentQueue(), &presentInfo);
    frameActive_ = false;
    if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR) return false;
    if (result != VK_SUCCESS) {
        error = "vkQueuePresentKHR failed: " + std::to_string(result);
        return false;
    }
    return true;
}

bool VulkanSwapchain::drawFrame(std::string& error) {
    if (!beginFrame(error)) return false;
    return endFrame(error);
}

VkCommandBuffer VulkanSwapchain::activeCommandBuffer() const noexcept {
    if (!frameActive_ || currentImageIndex_ >= commands_.size()) return VK_NULL_HANDLE;
    return commands_[currentImageIndex_];
}

void VulkanSwapchain::destroy() noexcept {
    if (context_ == nullptr) return;
    VkDevice device = context_->device();
    if (device != VK_NULL_HANDLE) (void)vkDeviceWaitIdle(device);
    frameActive_ = false;
    if (device != VK_NULL_HANDLE && inFlight_ != VK_NULL_HANDLE)
        vkDestroyFence(device, inFlight_, nullptr);
    if (device != VK_NULL_HANDLE && renderFinished_ != VK_NULL_HANDLE)
        vkDestroySemaphore(device, renderFinished_, nullptr);
    if (device != VK_NULL_HANDLE && imageAvailable_ != VK_NULL_HANDLE)
        vkDestroySemaphore(device, imageAvailable_, nullptr);
    if (device != VK_NULL_HANDLE && commandPool_ != VK_NULL_HANDLE)
        vkDestroyCommandPool(device, commandPool_, nullptr);
    if (device != VK_NULL_HANDLE) {
        for (const VkFramebuffer framebuffer : framebuffers_)
            if (framebuffer != VK_NULL_HANDLE) vkDestroyFramebuffer(device, framebuffer, nullptr);
        if (renderPass_ != VK_NULL_HANDLE) vkDestroyRenderPass(device, renderPass_, nullptr);
        for (const VkImageView view : depthViews_)
            if (view != VK_NULL_HANDLE) vkDestroyImageView(device, view, nullptr);
        for (const VkImageView view : views_)
            if (view != VK_NULL_HANDLE) vkDestroyImageView(device, view, nullptr);
        for (std::size_t i = 0U; i < depthImages_.size(); ++i) {
            if (depthImages_[i] != VK_NULL_HANDLE && i < depthAllocations_.size() &&
                depthAllocations_[i] != VK_NULL_HANDLE && context_->allocator() != VK_NULL_HANDLE)
                vmaDestroyImage(context_->allocator(), depthImages_[i], depthAllocations_[i]);
        }
        if (swapchain_ != VK_NULL_HANDLE) vkDestroySwapchainKHR(device, swapchain_, nullptr);
    }
    inFlight_ = VK_NULL_HANDLE;
    renderFinished_ = VK_NULL_HANDLE;
    imageAvailable_ = VK_NULL_HANDLE;
    commandPool_ = VK_NULL_HANDLE;
    renderPass_ = VK_NULL_HANDLE;
    swapchain_ = VK_NULL_HANDLE;
    framebuffers_.clear();
    depthViews_.clear();
    depthAllocations_.clear();
    depthImages_.clear();
    views_.clear();
    images_.clear();
    commands_.clear();
    context_ = nullptr;
    format_ = VK_FORMAT_UNDEFINED;
    depthFormat_ = VK_FORMAT_UNDEFINED;
    extent_ = {};
}

}  // namespace aether::vulkan
