#define VMA_IMPLEMENTATION
#include "aether/vulkan/VulkanContext.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <vector>


namespace aether::vulkan {
namespace {
bool hasExtension(VkPhysicalDevice device, const char* name) {
    uint32_t count=0; vkEnumerateDeviceExtensionProperties(device,nullptr,&count,nullptr);
    std::vector<VkExtensionProperties> props(count);
    vkEnumerateDeviceExtensionProperties(device,nullptr,&count,props.data());
    return std::any_of(props.begin(),props.end(),[&](const auto& p){ return std::strcmp(p.extensionName,name)==0; });
}
struct QueueChoice { uint32_t graphics=UINT32_MAX, present=UINT32_MAX; };
QueueChoice findQueues(VkPhysicalDevice d, VkSurfaceKHR surface) {
    uint32_t count=0; vkGetPhysicalDeviceQueueFamilyProperties(d,&count,nullptr);
    std::vector<VkQueueFamilyProperties> q(count); vkGetPhysicalDeviceQueueFamilyProperties(d,&count,q.data());
    QueueChoice out;
    for(uint32_t i=0;i<count;++i) {
        if(q[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) out.graphics=i;
        VkBool32 supported=VK_FALSE; vkGetPhysicalDeviceSurfaceSupportKHR(d,i,surface,&supported);
        if(supported) out.present=i;
        if(out.graphics!=UINT32_MAX && out.present!=UINT32_MAX) break;
    }
    return out;
}
}
VulkanContext::~VulkanContext(){ shutdown(); }
bool VulkanContext::initialize(ANativeWindow* window,std::string& error) {
#if !defined(__ANDROID__)
    (void)window;
    error="VulkanContext surface initialization requires Android ANativeWindow";
    return false;
#else
    if(!window){ error="ANativeWindow is null"; return false; }
    if(!createInstance(error)) return false;
    VkAndroidSurfaceCreateInfoKHR sci{};
    sci.sType = VK_STRUCTURE_TYPE_ANDROID_SURFACE_CREATE_INFO_KHR;
    sci.window=window;
    VkResult r=vkCreateAndroidSurfaceKHR(instance_,&sci,nullptr,&surface_);
    if(r!=VK_SUCCESS){ error="vkCreateAndroidSurfaceKHR failed: "+std::to_string(r); shutdown(); return false; }
    if(!selectDevice(error) || !createLogicalDevice(error)){ shutdown(); return false; }
    VmaAllocatorCreateInfo aci{}; aci.instance=instance_; aci.physicalDevice=physical_; aci.device=device_; aci.vulkanApiVersion=caps_.apiVersion;
    if(vmaCreateAllocator(&aci,&allocator_)!=VK_SUCCESS){ error="VMA allocator creation failed"; shutdown(); return false; }
    return true;
#endif
}
bool VulkanContext::createInstance(std::string& error) {
#if defined(__ANDROID__)
    const std::array<const char*,2> exts{VK_KHR_SURFACE_EXTENSION_NAME,VK_KHR_ANDROID_SURFACE_EXTENSION_NAME};
#else
    const std::array<const char*,1> exts{VK_KHR_SURFACE_EXTENSION_NAME};
#endif
    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO; app.pApplicationName="Aether3D"; app.applicationVersion=VK_MAKE_VERSION(0,1,0); app.pEngineName="Aether3D Native Engine"; app.engineVersion=VK_MAKE_VERSION(0,1,0); app.apiVersion=VK_API_VERSION_1_1;
    VkInstanceCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO; ci.pApplicationInfo=&app; ci.enabledExtensionCount=static_cast<uint32_t>(exts.size()); ci.ppEnabledExtensionNames=exts.data();
    const VkResult r=vkCreateInstance(&ci,nullptr,&instance_);
    if(r!=VK_SUCCESS){ error="vkCreateInstance failed: "+std::to_string(r); return false; }
    return true;
}
bool VulkanContext::selectDevice(std::string& error) {
    uint32_t count=0; vkEnumeratePhysicalDevices(instance_,&count,nullptr);
    if(!count){ error="No Vulkan physical device found"; return false; }
    std::vector<VkPhysicalDevice> devices(count); vkEnumeratePhysicalDevices(instance_,&count,devices.data());
    int bestScore=-1;
    for(VkPhysicalDevice d:devices) {
        const QueueChoice queues=findQueues(d,surface_);
        if(queues.graphics==UINT32_MAX || queues.present==UINT32_MAX || !hasExtension(d,VK_KHR_SWAPCHAIN_EXTENSION_NAME)) continue;
        VkPhysicalDeviceProperties p{}; vkGetPhysicalDeviceProperties(d,&p);
        int score=100;
        if(p.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score+=40;
        if(p.deviceType==VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score+=30;
        const bool ray=hasExtension(d,VK_KHR_RAY_QUERY_EXTENSION_NAME) && hasExtension(d,VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME) && hasExtension(d,VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
        const bool dyn=p.apiVersion>=VK_API_VERSION_1_3 || hasExtension(d,VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME);
        const bool desc=p.apiVersion>=VK_API_VERSION_1_2 || hasExtension(d,VK_EXT_DESCRIPTOR_INDEXING_EXTENSION_NAME);
        score += ray?30:0; score += dyn?20:0; score += desc?10:0;
        if(score>bestScore){ bestScore=score; physical_=d; graphicsFamily_=queues.graphics; presentFamily_=queues.present; caps_.apiVersion=std::min(p.apiVersion,VK_API_VERSION_1_3); caps_.rayQuery=ray; caps_.dynamicRendering=dyn; caps_.descriptorIndexing=desc; }
    }
    if(physical_==VK_NULL_HANDLE){ error="No physical device supports graphics, presentation and VK_KHR_swapchain"; return false; }
    return true;
}
bool VulkanContext::createLogicalDevice(std::string& error) {
    const float priority=1.0f; std::set<uint32_t> families{graphicsFamily_,presentFamily_}; std::vector<VkDeviceQueueCreateInfo> queues;
    for(uint32_t f:families){ VkDeviceQueueCreateInfo q{};
    q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO; q.queueFamilyIndex=f; q.queueCount=1; q.pQueuePriorities=&priority; queues.push_back(q); }
    std::vector<const char*> extensions{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    VkPhysicalDeviceFeatures features{};
    VkDeviceCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO; ci.queueCreateInfoCount=static_cast<uint32_t>(queues.size()); ci.pQueueCreateInfos=queues.data(); ci.enabledExtensionCount=static_cast<uint32_t>(extensions.size()); ci.ppEnabledExtensionNames=extensions.data(); ci.pEnabledFeatures=&features;
    VkResult r=vkCreateDevice(physical_,&ci,nullptr,&device_);
    if(r!=VK_SUCCESS){ error="vkCreateDevice failed: "+std::to_string(r); return false; }
    vkGetDeviceQueue(device_,graphicsFamily_,0,&graphicsQueue_); vkGetDeviceQueue(device_,presentFamily_,0,&presentQueue_);
    return true;
}
VkFormat VulkanContext::findDepthFormat() const noexcept {
    const std::array<VkFormat,2> candidates{VK_FORMAT_D32_SFLOAT, VK_FORMAT_D24_UNORM_S8_UINT};
    for (const VkFormat format : candidates) {
        VkFormatProperties properties{};
        vkGetPhysicalDeviceFormatProperties(physical_, format, &properties);
        if ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) != 0U)
            return format;
    }
    return VK_FORMAT_UNDEFINED;
}

void VulkanContext::shutdown() noexcept {
    if(device_!=VK_NULL_HANDLE) vkDeviceWaitIdle(device_);
    if(allocator_!=VK_NULL_HANDLE){ vmaDestroyAllocator(allocator_); allocator_=VK_NULL_HANDLE; }
    if(device_!=VK_NULL_HANDLE){ vkDestroyDevice(device_,nullptr); device_=VK_NULL_HANDLE; }
    if(surface_!=VK_NULL_HANDLE && instance_!=VK_NULL_HANDLE){ vkDestroySurfaceKHR(instance_,surface_,nullptr); surface_=VK_NULL_HANDLE; }
    if(instance_!=VK_NULL_HANDLE){ vkDestroyInstance(instance_,nullptr); instance_=VK_NULL_HANDLE; }
    physical_=VK_NULL_HANDLE; graphicsQueue_=presentQueue_=VK_NULL_HANDLE;
}
}
