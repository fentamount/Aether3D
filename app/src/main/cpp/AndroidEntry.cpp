#include <jni.h>
#include <android/log.h>
#include <android/native_window.h>
#include <android/native_window_jni.h>
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#if defined(__ANDROID__) && !defined(VK_USE_PLATFORM_ANDROID_KHR)
#define VK_USE_PLATFORM_ANDROID_KHR 1
#endif
#include <vulkan/vulkan.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <memory>
#include <optional>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "aether/vulkan/EditorAppController.hpp"
#include "aether/vulkan/VulkanContext.hpp"
#include "aether/vulkan/VulkanSwapchain.hpp"
#include "aether/vulkan/VulkanViewportBackend.hpp"

#define ALOGE(...) __android_log_print(ANDROID_LOG_ERROR, "Aether3D", __VA_ARGS__)
#define ALOGI(...) __android_log_print(ANDROID_LOG_INFO, "Aether3D", __VA_ARGS__)

namespace {

struct AndroidEngineState {
    std::mutex mutex;
    std::unique_ptr<aether::vulkan::EditorAppController> controller;
    aether::vulkan::VulkanContext context;
    aether::vulkan::VulkanSwapchain swapchain;
    aether::vulkan::VulkanViewportBackend backend;
    ANativeWindow* window = nullptr;
    AAssetManager* assetManager = nullptr;
    jobject assetManagerRef = nullptr;
    bool contextReady = false;
    bool swapchainReady = false;
    bool backendReady = false;
};

AndroidEngineState gState;

void destroySurfaceLocked() {
    if (gState.controller && gState.backendReady)
        gState.controller->onSurfaceLost(gState.backend);
    if (gState.backendReady) gState.backend.shutdown();
    gState.backendReady = false;
    if (gState.swapchainReady) gState.swapchain.destroy();
    gState.swapchainReady = false;
    if (gState.contextReady) gState.context.shutdown();
    gState.contextReady = false;
    if (gState.window != nullptr) {
        ANativeWindow_release(gState.window);
        gState.window = nullptr;
    }
}

bool createSurfaceLocked(ANativeWindow* window, std::uint32_t width, std::uint32_t height) {
    if (window == nullptr) return false;
    gState.window = window;
    std::string error;
    if (!gState.context.initialize(window, error)) {
        ALOGE("Vulkan context initialization failed: %s", error.c_str());
        return false;
    }
    gState.contextReady = true;
    if (!gState.swapchain.create(gState.context, width, height, error)) {
        ALOGE("Vulkan swapchain creation failed: %s", error.c_str());
        return false;
    }
    gState.swapchainReady = true;
    if (!gState.backend.initialize(gState.context, gState.swapchain, std::string{}, error,
                                   gState.assetManager)) {
        ALOGE("Vulkan renderer initialization failed: %s", error.c_str());
        return false;
    }
    gState.backendReady = true;
    if (gState.controller) gState.controller->onSurfaceChanged(width, height);
    const auto& caps = gState.context.caps();
    ALOGI("Vulkan ready api=%u.%u.%u", VK_VERSION_MAJOR(caps.apiVersion),
          VK_VERSION_MINOR(caps.apiVersion), VK_VERSION_PATCH(caps.apiVersion));
    return true;
}

}  // namespace

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeInit(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (!gState.controller) {
        gState.controller = std::make_unique<aether::vulkan::EditorAppController>();
        gState.controller->initializeDefaultScene();
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeSurfaceCreated(JNIEnv* env, jobject, jobject surface,
                                                     jobject javaAssetManager) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (gState.window != nullptr || gState.contextReady) destroySurfaceLocked();
    if (gState.assetManagerRef != nullptr) {
        env->DeleteGlobalRef(gState.assetManagerRef);
        gState.assetManagerRef = nullptr;
    }
    if (javaAssetManager == nullptr) {
        ALOGE("Android AssetManager object is null; Vulkan shader assets cannot be loaded");
        gState.assetManager = nullptr;
        return;
    }
    gState.assetManagerRef = env->NewGlobalRef(javaAssetManager);
    gState.assetManager = AAssetManager_fromJava(env, javaAssetManager);
    if (gState.assetManager == nullptr || gState.assetManagerRef == nullptr) {
        ALOGE("AAssetManager_fromJava failed; Vulkan shader assets cannot be loaded");
        if (gState.assetManagerRef != nullptr) {
            env->DeleteGlobalRef(gState.assetManagerRef);
            gState.assetManagerRef = nullptr;
        }
        gState.assetManager = nullptr;
        return;
    }
    ANativeWindow* window = ANativeWindow_fromSurface(env, surface);
    if (window == nullptr) {
        ALOGE("ANativeWindow_fromSurface returned null");
        return;
    }
    const std::uint32_t width = static_cast<std::uint32_t>(std::max(1, ANativeWindow_getWidth(window)));
    const std::uint32_t height = static_cast<std::uint32_t>(std::max(1, ANativeWindow_getHeight(window)));
    (void)createSurfaceLocked(window, width, height);
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeSurfaceChanged(JNIEnv*, jobject, jint width, jint height) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (gState.window == nullptr || !gState.contextReady || width <= 0 || height <= 0) return;
    ANativeWindow_setBuffersGeometry(gState.window, width, height, 0);
    if (gState.controller && gState.backendReady) gState.controller->onSurfaceLost(gState.backend);
    if (gState.backendReady) gState.backend.shutdown();
    gState.backendReady = false;
    if (gState.swapchainReady) gState.swapchain.destroy();
    gState.swapchainReady = false;
    std::string error;
    if (!gState.swapchain.create(gState.context, static_cast<std::uint32_t>(width),
                                 static_cast<std::uint32_t>(height), error)) {
        ALOGE("Swapchain resize failed: %s", error.c_str());
        return;
    }
    gState.swapchainReady = true;
    if (!gState.backend.initialize(gState.context, gState.swapchain, std::string{}, error,
                                   gState.assetManager)) {
        ALOGE("Renderer recreation failed: %s", error.c_str());
        return;
    }
    gState.backendReady = true;
    if (gState.controller) gState.controller->onSurfaceChanged(static_cast<std::uint32_t>(width),
                                                                 static_cast<std::uint32_t>(height));
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeSurfaceDestroyed(JNIEnv* env, jobject) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    destroySurfaceLocked();
    if (gState.assetManagerRef != nullptr) {
        env->DeleteGlobalRef(gState.assetManagerRef);
        gState.assetManagerRef = nullptr;
    }
    gState.assetManager = nullptr;
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeRenderFrame(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (!gState.swapchainReady) return;
    if (gState.controller && gState.backendReady) {
        (void)gState.controller->renderFrame(gState.backend);
        if (!gState.backend.lastError().empty()) {
            ALOGE("Vulkan frame warning: %s", gState.backend.lastError().c_str());
        }
    } else {
        std::string error;
        if (!gState.swapchain.drawFrame(error) && !error.empty()) ALOGE("Clear frame failed: %s", error.c_str());
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeOnTouch(JNIEnv* env, jobject, jint action, jint changedIndex,
                                             jintArray pointerIds, jfloatArray xs, jfloatArray ys,
                                             jlong timestampMillis) {
    if (pointerIds == nullptr || xs == nullptr || ys == nullptr) return;
    const jsize count = std::min({env->GetArrayLength(pointerIds), env->GetArrayLength(xs),
                                  env->GetArrayLength(ys), static_cast<jsize>(10)});
    if (count <= 0) return;
    std::vector<jint> ids(static_cast<std::size_t>(count));
    std::vector<jfloat> xValues(static_cast<std::size_t>(count));
    std::vector<jfloat> yValues(static_cast<std::size_t>(count));
    env->GetIntArrayRegion(pointerIds, 0, count, ids.data());
    env->GetFloatArrayRegion(xs, 0, count, xValues.data());
    env->GetFloatArrayRegion(ys, 0, count, yValues.data());

    aether::editor::PointerEvent event;
    switch (action) {
        case 0: event.action = aether::editor::PointerAction::Down; break;
        case 1: event.action = aether::editor::PointerAction::Move; break;
        case 2: event.action = aether::editor::PointerAction::Up; break;
        default: event.action = aether::editor::PointerAction::Cancel; break;
    }
    event.changedIndex = std::clamp(static_cast<std::int32_t>(changedIndex), 0,
                                    static_cast<std::int32_t>(count - 1));
    event.timestampSec = static_cast<double>(timestampMillis) / 1000.0;
    event.pointers.reserve(static_cast<std::size_t>(count));
    for (jsize i = 0; i < count; ++i) {
        event.pointers.push_back({ids[static_cast<std::size_t>(i)],
                                  xValues[static_cast<std::size_t>(i)],
                                  yValues[static_cast<std::size_t>(i)]});
    }
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (gState.controller) (void)gState.controller->onPointerEvent(event);
}

extern "C" JNIEXPORT void JNICALL
Java_com_aether3d_MainActivity_nativeSetHudRects(JNIEnv* env, jobject, jfloatArray rectData) {
    if (rectData == nullptr) return;
    const jsize length = env->GetArrayLength(rectData);
    if (length < 5) return;
    std::vector<jfloat> values(static_cast<std::size_t>(length));
    env->GetFloatArrayRegion(rectData, 0, length, values.data());
    std::vector<aether::editor::HudRect> rects;
    for (jsize offset = 0; offset + 4 < length; offset += 5) {
        rects.push_back({static_cast<std::uint32_t>(std::max(0.0f, values[static_cast<std::size_t>(offset)])),
                         values[static_cast<std::size_t>(offset + 1)],
                         values[static_cast<std::size_t>(offset + 2)],
                         values[static_cast<std::size_t>(offset + 3)],
                         values[static_cast<std::size_t>(offset + 4)], true});
    }
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (gState.controller) gState.controller->setHudRects(std::move(rects));
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_aether3d_MainActivity_nativeOnUiAction(JNIEnv*, jobject, jint action, jfloat param) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (!gState.controller || action < 0 || action > static_cast<jint>(aether::vulkan::UiAction::ToggleUvChecker))
        return JNI_FALSE;
    return gState.controller->onUiAction(static_cast<aether::vulkan::UiAction>(action), param)
               ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_aether3d_MainActivity_nativeGetHudState(JNIEnv* env, jobject) {
    std::lock_guard<std::mutex> lock(gState.mutex);
    if (!gState.controller) return env->NewStringUTF("{}");
    const aether::editor::HudSnapshot hud = gState.controller->hudSnapshot();
    std::ostringstream json;
    json << "{\"mode\":" << static_cast<int>(hud.mode)
         << ",\"tool\":" << static_cast<int>(hud.tool)
         << ",\"selected\":" << hud.selectedNodeCount
         << ",\"canUndo\":" << (hud.canUndo ? "true" : "false")
         << ",\"canRedo\":" << (hud.canRedo ? "true" : "false")
         << ",\"modifierErrors\":" << hud.modifierErrorCount << "}";
    return env->NewStringUTF(json.str().c_str());
}
