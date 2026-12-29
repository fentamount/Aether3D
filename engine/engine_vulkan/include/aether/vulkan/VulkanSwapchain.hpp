#pragma once

#if defined(__ANDROID__) && !defined(VK_USE_PLATFORM_ANDROID_KHR)
#define VK_USE_PLATFORM_ANDROID_KHR 1
#endif

#include <vulkan/vulkan.h>
#include <vk_mem_alloc.h>

#include <cstdint>
#include <string>
#include <vector>

#include "aether/vulkan/VulkanContext.hpp"

namespace aether::vulkan {

class VulkanSwapchain final {
public:
    ~VulkanSwapchain();
    bool create(VulkanContext& context, std::uint32_t width, std::uint32_t height,
                std::string& error);
    void destroy() noexcept;
    bool beginFrame(std::string& error);
    bool endFrame(std::string& error);
    bool drawFrame(std::string& error);

    VkExtent2D extent() const noexcept { return extent_; }
    VkFormat colorFormat() const noexcept { return format_; }
    VkFormat depthFormat() const noexcept { return depthFormat_; }
    VkRenderPass renderPass() const noexcept { return renderPass_; }
    VkCommandBuffer activeCommandBuffer() const noexcept;
    bool frameActive() const noexcept { return frameActive_; }

private:
    VulkanContext* context_{nullptr};
    VkSwapchainKHR swapchain_{VK_NULL_HANDLE};
    VkFormat format_{VK_FORMAT_UNDEFINED};
    VkFormat depthFormat_{VK_FORMAT_UNDEFINED};
    VkExtent2D extent_{};
    VkRenderPass renderPass_{VK_NULL_HANDLE};
    std::vector<VkImage> images_;
    std::vector<VkImageView> views_;
    std::vector<VkImage> depthImages_;
    std::vector<VmaAllocation> depthAllocations_;
    std::vector<VkImageView> depthViews_;
    std::vector<VkFramebuffer> framebuffers_;
    VkCommandPool commandPool_{VK_NULL_HANDLE};
    std::vector<VkCommandBuffer> commands_;
    VkSemaphore imageAvailable_{VK_NULL_HANDLE};
    VkSemaphore renderFinished_{VK_NULL_HANDLE};
    VkFence inFlight_{VK_NULL_HANDLE};
    std::uint32_t currentImageIndex_ = 0U;
    bool frameActive_ = false;
};

}  // namespace aether::vulkan
