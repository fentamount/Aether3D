# Host-verifiable renderer contract and command orchestration. This target has no Vulkan headers.
add_library(aether_render_core STATIC
    src/ViewportRenderer.cpp
    src/RecordingRenderBackend.cpp
    src/EditorAppController.cpp)
target_include_directories(aether_render_core PUBLIC include)
target_link_libraries(aether_render_core PUBLIC
    engine_core engine_geometry aether_scene aether_editor engine_ui glm::glm)
target_compile_features(aether_render_core PUBLIC cxx_std_20)

# The concrete device backend is compiled only when a Vulkan SDK/device surface is available.
if(NOT ANDROID)
    find_package(Vulkan QUIET)
endif()
if(ANDROID OR Vulkan_FOUND)
    add_library(aether_vulkan STATIC
        src/VulkanContext.cpp
        src/VulkanSwapchain.cpp
        src/VulkanViewportBackend.cpp)
    target_include_directories(aether_vulkan PUBLIC include)
    target_link_libraries(aether_vulkan PUBLIC
        aether_render_core engine_core engine_geometry aether_scene aether_editor glm::glm
        GPUOpen::VulkanMemoryAllocator)
    target_compile_features(aether_vulkan PUBLIC cxx_std_20)
    target_compile_definitions(aether_vulkan PUBLIC AETHER_HAS_VULKAN=1)
    if(ANDROID)
        target_link_libraries(aether_vulkan PUBLIC android log vulkan)
        # Public definition propagates to all consumers before their Vulkan headers are parsed.
        target_compile_definitions(aether_vulkan PUBLIC VK_USE_PLATFORM_ANDROID_KHR=1)
    else()
        target_link_libraries(aether_vulkan PUBLIC Vulkan::Vulkan)
    endif()
endif()

# Shader SPIR-V compilation is enforced by app/build.gradle.kts preBuild so it is
# always complete before Android asset packaging, rather than being optional in CMake.
