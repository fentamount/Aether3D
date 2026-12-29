# Aether3D — Stage 04D Android CI source

Aether3D is a native C++20 modeling/editor foundation with a portable viewport controller and an Android Vulkan backend. The Android frontend uses the Android framework `Activity` + `SurfaceView` APIs and JNI; it does not require AndroidX libraries.

## Android target

- ABI: `arm64-v8a`
- Minimum Android API: 26
- Compile / target API: 34
- JDK: 17
- Gradle: 8.7
- Android Gradle Plugin: 8.5.2
- Kotlin Gradle Plugin: 1.9.24
- Android NDK: 27.2.12479018
- CMake: 3.28.3

Six GLSL 450 shaders are compiled to Vulkan 1.1 SPIR-V by `scripts/compile_shaders.sh`. The Gradle `preBuild` task requires successful compilation before APK assets are packaged. At runtime, the native Vulkan backend reads `assets/shaders/*.spv` through `AAssetManager`.

## Build and verification

The GitHub Actions workflow `.github/workflows/android-ndk-verify.yml` runs two independent jobs:

1. Host upstream-dependency configuration with `AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF` and the complete native CTest suite.
2. Android `arm64-v8a` SPIR-V compilation, NDK CMake cross-compilation, and Gradle `:app:assembleDebug`, followed by APK and diagnostic artifact uploads.

No Gradle wrapper binary is required; the workflow provisions Gradle 8.7. The detailed phone-only upload, run, and APK download steps are in [`UPLOAD_FROM_HP_GUIDE.md`](UPLOAD_FROM_HP_GUIDE.md).

## Important verification boundary

A successful host test suite does not prove the Android NDK build, APK packaging, Vulkan startup, or GPU compatibility. Those states are established only by a successful GitHub Actions Android job and subsequent installation/runtime testing on a physical device. This source package contains no prebuilt APK or SPIR-V binaries.
