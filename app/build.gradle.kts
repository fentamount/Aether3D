plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.aether3d"
    compileSdk = 34
    ndkVersion = "27.2.12479018"

    defaultConfig {
        applicationId = "com.aether3d"
        minSdk = 26
        targetSdk = 34
        versionCode = 1
        versionName = "0.1.0"
        ndk { abiFilters += listOf("arm64-v8a") }
        externalNativeBuild {
            cmake {
                cppFlags += listOf("-std=c++20", "-fexceptions", "-frtti", "-Wall", "-Wextra", "-Werror")
                arguments += listOf(
                    "-DANDROID_STL=c++_shared",
                    "-DAETHER_USE_BUNDLED_FALLBACK_DEPS=ON",
                    "-DAETHER_BUILD_TESTS=OFF"
                )
            }
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
    externalNativeBuild {
        cmake {
            path = file("../CMakeLists.txt")
            version = "3.28.3"
        }
    }
    packaging { jniLibs.useLegacyPackaging = false }
}

// Android assets are not regular filesystem files at runtime. Compile all six
// GLSL shaders before Android's asset merge/package tasks so the APK contains
// app/src/main/assets/shaders/*.spv on every clean build.
val compileAetherShaders by tasks.registering(Exec::class) {
    workingDir(rootProject.projectDir)
    commandLine("bash", "scripts/compile_shaders.sh")
}

tasks.named("preBuild").configure {
    dependsOn(compileAetherShaders)
}
