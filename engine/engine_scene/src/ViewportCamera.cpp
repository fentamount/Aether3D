#include "aether/scene/ViewportCamera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace aether::scene {
namespace {
constexpr float kMinDistance = 0.05f;
constexpr float kMaxDistance = 5000.0f;
constexpr float kPitchLimit = 1.55334f;

float dot3(glm::vec3 a, glm::vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
glm::vec3 cross3(glm::vec3 a, glm::vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
glm::vec3 normalize3(glm::vec3 v) {
    const float lengthSquared = dot3(v, v);
    if (!(lengthSquared > 1.0e-20f) || !std::isfinite(lengthSquared)) return {0.0f, 0.0f, -1.0f};
    return v * (1.0f / std::sqrt(lengthSquared));
}
glm::vec4 mul4(const glm::mat4& m, glm::vec4 v) {
    return {
        mat4Get(m, 0, 0) * v.x + mat4Get(m, 1, 0) * v.y + mat4Get(m, 2, 0) * v.z + mat4Get(m, 3, 0) * v.w,
        mat4Get(m, 0, 1) * v.x + mat4Get(m, 1, 1) * v.y + mat4Get(m, 2, 1) * v.z + mat4Get(m, 3, 1) * v.w,
        mat4Get(m, 0, 2) * v.x + mat4Get(m, 1, 2) * v.y + mat4Get(m, 2, 2) * v.z + mat4Get(m, 3, 2) * v.w,
        mat4Get(m, 0, 3) * v.x + mat4Get(m, 1, 3) * v.y + mat4Get(m, 2, 3) * v.z + mat4Get(m, 3, 3) * v.w};
}
glm::vec3 homogeneousPoint(glm::vec4 v) {
    if (std::abs(v.w) <= 1.0e-12f) return {v.x, v.y, v.z};
    return {v.x / v.w, v.y / v.w, v.z / v.w};
}
}  // namespace

glm::vec3 OrbitCamera::eyePosition() const {
    const float safePitch = std::clamp(pitch, -kPitchLimit, kPitchLimit);
    const float cp = std::cos(safePitch);
    const glm::vec3 direction{cp * std::sin(yaw), std::sin(safePitch), cp * std::cos(yaw)};
    return target + direction * std::clamp(distance, kMinDistance, kMaxDistance);
}
glm::vec3 OrbitCamera::forward() const { return normalize3(target - eyePosition()); }
glm::vec3 OrbitCamera::right() const { return normalize3(cross3(forward(), {0.0f, 1.0f, 0.0f})); }
glm::vec3 OrbitCamera::up() const { return normalize3(cross3(right(), forward())); }
float OrbitCamera::aspectRatio() const {
    return viewportHeight == 0 ? 1.0f : static_cast<float>(viewportWidth) / static_cast<float>(viewportHeight);
}

glm::mat4 OrbitCamera::viewMatrix() const {
    const glm::vec3 eye = eyePosition();
    const glm::vec3 r = right();
    const glm::vec3 u = up();
    const glm::vec3 f = forward();
    glm::mat4 view(1.0f);
    mat4Set(view, 0, 0, r.x); mat4Set(view, 1, 0, r.y); mat4Set(view, 2, 0, r.z);
    mat4Set(view, 0, 1, u.x); mat4Set(view, 1, 1, u.y); mat4Set(view, 2, 1, u.z);
    mat4Set(view, 0, 2, -f.x); mat4Set(view, 1, 2, -f.y); mat4Set(view, 2, 2, -f.z);
    mat4Set(view, 3, 0, -dot3(r, eye));
    mat4Set(view, 3, 1, -dot3(u, eye));
    mat4Set(view, 3, 2, dot3(f, eye));
    return view;
}

glm::mat4 OrbitCamera::projectionMatrix() const {
    const float nearValue = std::max(1.0e-4f, nearPlane);
    const float farValue = std::max(nearValue + 1.0e-3f, farPlane);
    const float aspect = std::max(1.0e-6f, aspectRatio());
    glm::mat4 result(0.0f);
    if (orthographic) {
        const float halfHeight = std::clamp(orthoHalfHeight, 0.05f, 5000.0f);
        mat4Set(result, 0, 0, 1.0f / (halfHeight * aspect));
        mat4Set(result, 1, 1, (vulkanClipY ? -1.0f : 1.0f) / halfHeight);
        mat4Set(result, 2, 2, 1.0f / (nearValue - farValue));
        mat4Set(result, 3, 2, nearValue / (nearValue - farValue));
        mat4Set(result, 3, 3, 1.0f);
    } else {
        const float f = 1.0f / std::tan(std::clamp(fovYRadians, 0.08f, 2.6f) * 0.5f);
        mat4Set(result, 0, 0, f / aspect);
        mat4Set(result, 1, 1, (vulkanClipY ? -1.0f : 1.0f) * f);
        mat4Set(result, 2, 2, farValue / (nearValue - farValue));
        mat4Set(result, 2, 3, -1.0f);
        mat4Set(result, 3, 2, (farValue * nearValue) / (nearValue - farValue));
    }
    return result;
}

glm::mat4 OrbitCamera::viewProjectionMatrix() const {
    return mat4Mul(projectionMatrix(), viewMatrix());
}

void OrbitCamera::setViewportSize(std::uint32_t width, std::uint32_t height) {
    viewportWidth = width;
    viewportHeight = height;
}
void OrbitCamera::orbit(float deltaPixelsX, float deltaPixelsY, float radiansPerPixel) {
    if (!std::isfinite(deltaPixelsX) || !std::isfinite(deltaPixelsY) ||
        !std::isfinite(radiansPerPixel)) return;
    yaw -= deltaPixelsX * radiansPerPixel;
    pitch = std::clamp(pitch + deltaPixelsY * radiansPerPixel, -kPitchLimit, kPitchLimit);
}
void OrbitCamera::pan(float deltaPixelsX, float deltaPixelsY) {
    if (viewportHeight == 0 || !std::isfinite(deltaPixelsX) || !std::isfinite(deltaPixelsY)) return;
    const float worldHeight = orthographic ? 2.0f * std::clamp(orthoHalfHeight, 0.05f, 5000.0f)
        : 2.0f * std::clamp(distance, kMinDistance, kMaxDistance) *
          std::tan(std::clamp(fovYRadians, 0.08f, 2.6f) * 0.5f);
    const float unitsPerPixel = worldHeight / static_cast<float>(viewportHeight);
    const glm::vec3 r = right();
    const glm::vec3 u = up();
    target = target + r * (-deltaPixelsX * unitsPerPixel) + u * (deltaPixelsY * unitsPerPixel);
}
void OrbitCamera::dolly(float zoomScaleFactor) {
    if (!(zoomScaleFactor > 0.0f) || !std::isfinite(zoomScaleFactor)) return;
    distance = std::clamp(distance / zoomScaleFactor, kMinDistance, kMaxDistance);
    orthoHalfHeight = std::clamp(orthoHalfHeight / zoomScaleFactor, 0.05f, 5000.0f);
}
void OrbitCamera::frameAabb(const Aabb& bounds, float padding) {
    if (!bounds.valid) return;
    target = (bounds.min + bounds.max) * 0.5f;
    const glm::vec3 extent = (bounds.max - bounds.min) * 0.5f;
    const float radius = std::sqrt(dot3(extent, extent));
    const float safePadding = std::max(0.01f, std::isfinite(padding) ? padding : 1.25f);
    const float aspect = std::max(1.0e-6f, aspectRatio());
    const float minHalfAngle = std::atan(std::tan(std::clamp(fovYRadians, 0.08f, 2.6f) * 0.5f) *
                                         std::min(1.0f, aspect));
    const float fittedRadius = std::max(radius, 0.025f) * safePadding;
    distance = std::clamp(fittedRadius / std::max(1.0e-4f, std::sin(minHalfAngle)),
                          kMinDistance, kMaxDistance);
    orthoHalfHeight = std::clamp(fittedRadius / std::min(1.0f, aspect), 0.05f, 5000.0f);
}

bool OrbitCamera::worldToScreen(const glm::vec3& worldPoint, glm::vec2& outScreenPos,
                                float* outDepthNdc) const {
    if (viewportWidth == 0 || viewportHeight == 0) return false;
    const glm::vec4 clip = mul4(viewProjectionMatrix(), {worldPoint.x, worldPoint.y, worldPoint.z, 1.0f});
    if (!std::isfinite(clip.w) || (!orthographic && clip.w <= 1.0e-6f) || std::abs(clip.w) <= 1.0e-12f)
        return false;
    const float ndcX = clip.x / clip.w;
    const float ndcY = clip.y / clip.w;
    const float ndcZ = clip.z / clip.w;
    outScreenPos.x = (ndcX + 1.0f) * 0.5f * static_cast<float>(viewportWidth);
    outScreenPos.y = (vulkanClipY ? (ndcY + 1.0f) : (1.0f - ndcY)) *
                     0.5f * static_cast<float>(viewportHeight);
    if (outDepthNdc != nullptr) *outDepthNdc = ndcZ;
    return std::isfinite(outScreenPos.x) && std::isfinite(outScreenPos.y) && std::isfinite(ndcZ);
}

bool OrbitCamera::screenToWorldRay(float screenX, float screenY,
                                   glm::vec3& outOrigin, glm::vec3& outDir) const {
    if (viewportWidth == 0 || viewportHeight == 0 || !std::isfinite(screenX) || !std::isfinite(screenY))
        return false;
    glm::mat4 inverse(1.0f);
    if (!mat4TryInverse(viewProjectionMatrix(), inverse)) return false;
    const float ndcX = 2.0f * screenX / static_cast<float>(viewportWidth) - 1.0f;
    const float screenY01 = screenY / static_cast<float>(viewportHeight);
    const float ndcY = vulkanClipY ? (2.0f * screenY01 - 1.0f) : (1.0f - 2.0f * screenY01);
    const glm::vec3 nearPoint = homogeneousPoint(mul4(inverse, {ndcX, ndcY, 0.0f, 1.0f}));
    const glm::vec3 farPoint = homogeneousPoint(mul4(inverse, {ndcX, ndcY, 1.0f, 1.0f}));
    if (orthographic) outOrigin = nearPoint;
    else outOrigin = eyePosition();
    outDir = normalize3(farPoint - nearPoint);
    return std::isfinite(outDir.x) && std::isfinite(outDir.y) && std::isfinite(outDir.z) &&
           dot3(outDir, outDir) > 0.5f;
}

}  // namespace aether::scene
