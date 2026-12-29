#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "aether/scene/Transform.hpp"

namespace aether::scene {

struct OrbitCamera {
    glm::vec3 target{0.0f, 0.0f, 0.0f};
    float distance = 5.0f;
    float yaw = 0.78539816f;
    float pitch = 0.52359878f;
    float fovYRadians = 0.78539816f;
    float nearPlane = 0.05f;
    float farPlane = 1000.0f;
    bool orthographic = false;
    float orthoHalfHeight = 2.5f;
    bool vulkanClipY = true;
    std::uint32_t viewportWidth = 1080;
    std::uint32_t viewportHeight = 1920;

    glm::vec3 eyePosition() const;
    glm::vec3 forward() const;
    glm::vec3 right() const;
    glm::vec3 up() const;
    float aspectRatio() const;
    glm::mat4 viewMatrix() const;
    glm::mat4 projectionMatrix() const;
    glm::mat4 viewProjectionMatrix() const;

    void setViewportSize(std::uint32_t width, std::uint32_t height);
    void orbit(float deltaPixelsX, float deltaPixelsY, float radiansPerPixel = 0.008f);
    void pan(float deltaPixelsX, float deltaPixelsY);
    void dolly(float zoomScaleFactor);
    void frameAabb(const Aabb& bounds, float padding = 1.25f);
    bool worldToScreen(const glm::vec3& worldPoint, glm::vec2& outScreenPos,
                       float* outDepthNdc = nullptr) const;
    bool screenToWorldRay(float screenX, float screenY,
                          glm::vec3& outOrigin, glm::vec3& outDir) const;
};

}  // namespace aether::scene
