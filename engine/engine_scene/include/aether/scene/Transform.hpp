#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

namespace aether::scene {

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;

    static Quat identity() noexcept;
    Quat normalized() const noexcept;
    Quat conjugate() const noexcept;
    static Quat fromAxisAngle(glm::vec3 axis, float radians) noexcept;
    static Quat fromEulerXYZ(glm::vec3 radians) noexcept;
    glm::vec3 toEulerXYZ() const noexcept;
    glm::vec3 rotateVec(glm::vec3 value) const noexcept;
    glm::mat4 toMat4() const noexcept;
};

Quat operator*(Quat a, Quat b) noexcept;
Quat slerp(Quat a, Quat b, float t) noexcept;

struct Transform {
    glm::vec3 position{0.0f};
    Quat rotation{};
    glm::vec3 scale{1.0f};

    glm::mat4 toLocalMatrix() const noexcept;
};

// Matrices use GLM's column-major indexing convention: matrix[column][row].
float mat4Get(const glm::mat4& matrix, std::uint32_t column, std::uint32_t row) noexcept;
void mat4Set(glm::mat4& matrix, std::uint32_t column, std::uint32_t row, float value) noexcept;
glm::mat4 mat4Mul(const glm::mat4& a, const glm::mat4& b) noexcept;
glm::vec3 mat4TransformPoint(const glm::mat4& matrix, const glm::vec3& point) noexcept;
glm::vec3 mat4TransformVector(const glm::mat4& matrix, const glm::vec3& vector) noexcept;
glm::mat4 mat4Transpose(const glm::mat4& matrix) noexcept;
bool mat4TryInverse(const glm::mat4& matrix, glm::mat4& outInverse) noexcept;

struct Aabb {
    glm::vec3 min{0.0f};
    glm::vec3 max{0.0f};
    bool valid = false;

    void expand(glm::vec3 point) noexcept;
    Aabb transformAabb(const glm::mat4& matrix) const noexcept;
};

Aabb transformAabb(const Aabb& localBounds, const glm::mat4& matrix) noexcept;
bool intersectRayAabb(const glm::vec3& origin, const glm::vec3& direction,
                       const Aabb& bounds, float& tMinOut, float& tMaxOut) noexcept;

}  // namespace aether::scene
