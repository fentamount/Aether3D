#pragma once

#if defined(__ANDROID__) && !defined(VK_USE_PLATFORM_ANDROID_KHR)
#define VK_USE_PLATFORM_ANDROID_KHR 1
#endif
#include <vulkan/vulkan.h>
#include <cstdint>
#include <vk_mem_alloc.h>
#if defined(__ANDROID__)
#include <android/native_window.h>
#else
struct ANativeWindow;
#endif
#include <string>
#include <vector>
namespace aether::vulkan {
struct DeviceCaps { uint32_t apiVersion{VK_API_VERSION_1_1}; bool dynamicRendering{false}; bool rayQuery{false}; bool descriptorIndexing{false}; };
class VulkanContext final {
public:
    VulkanContext() = default;
    ~VulkanContext();
    VulkanContext(const VulkanContext&) = delete;
    VulkanContext& operator=(const VulkanContext&) = delete;
    bool initialize(ANativeWindow* window, std::string& error);
    void shutdown() noexcept;
    VkInstance instance() const noexcept { return instance_; }
    VkPhysicalDevice physicalDevice() const noexcept { return physical_; }
    VkDevice device() const noexcept { return device_; }
    VkSurfaceKHR surface() const noexcept { return surface_; }
    VkQueue graphicsQueue() const noexcept { return graphicsQueue_; }
    VkQueue presentQueue() const noexcept { return presentQueue_; }
    uint32_t graphicsFamily() const noexcept { return graphicsFamily_; }
    uint32_t presentFamily() const noexcept { return presentFamily_; }
    VmaAllocator allocator() const noexcept { return allocator_; }
    VkFormat findDepthFormat() const noexcept;
    const DeviceCaps& caps() const noexcept { return caps_; }
private:
    bool createInstance(std::string& error);
    bool selectDevice(std::string& error);
    bool createLogicalDevice(std::string& error);
    VkInstance instance_{VK_NULL_HANDLE};
    VkSurfaceKHR surface_{VK_NULL_HANDLE};
    VkPhysicalDevice physical_{VK_NULL_HANDLE};
    VkDevice device_{VK_NULL_HANDLE};
    VkQueue graphicsQueue_{VK_NULL_HANDLE}, presentQueue_{VK_NULL_HANDLE};
    uint32_t graphicsFamily_{UINT32_MAX}, presentFamily_{UINT32_MAX};
    VmaAllocator allocator_{VK_NULL_HANDLE};
    DeviceCaps caps_{};
};
}
