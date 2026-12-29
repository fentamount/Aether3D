# Android NDK, Vulkan SPIR-V, and upstream host build

The supported automated build is the GitHub Actions workflow:

- `.github/workflows/android-ndk-verify.yml`
- Host job: upstream GLM / Vulkan Memory Allocator / GoogleTest (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`) and native CTest suite.
- Android job: JDK 17, Gradle 8.7, Android NDK 27.2.12479018, CMake 3.28.3, six `glslc --target-env=vulkan1.1` shader compilations, arm64-v8a CMake cross-compile, and `:app:assembleDebug`.

## Local Android prerequisites

Install Android SDK Platform 34, Build Tools 34.0.0, NDK 27.2.12479018, CMake 3.28.3, JDK 17, and Gradle 8.7. Set `ANDROID_HOME` and `ANDROID_NDK_HOME` and ensure `sdkmanager`, `cmake`, `ninja`, `java`, and `gradle` are available.

Run from the repository root:

```bash
chmod +x scripts/compile_shaders.sh
./scripts/compile_shaders.sh
gradle :app:assembleDebug --stacktrace
```

The shader script locates `glslc` on `PATH` or under `$ANDROID_NDK_HOME/shader-tools/` and writes all six `.spv` files to `app/src/main/assets/shaders/`. Gradle independently invokes the same script through `preBuild`, so a missing SPIR-V asset blocks packaging.

## CMake dependency behavior

Host offline tests can use the minimal bundled GLM/gtest shims. The Android Vulkan target additionally needs the real Vulkan Memory Allocator header; with `AETHER_USE_BUNDLED_FALLBACK_DEPS=ON` on Android, CMake therefore fetches VMA 3.1.0 while continuing to use the bundled GLM fallback. Network access is required for this VMA fetch and for Gradle dependencies. Upstream host verification instead turns the fallback mode OFF and obtains upstream dependencies.

## Verification boundary

Do not interpret static source audits or host tests as an Android build result. A built APK must exist at `app/build/outputs/apk/debug/app-debug.apk`; Vulkan runtime success still needs physical-device testing. Phone-specific GitHub upload and artifact-download instructions are in `UPLOAD_FROM_HP_GUIDE.md`.
