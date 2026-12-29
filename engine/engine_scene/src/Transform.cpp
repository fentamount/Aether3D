#include "aether/scene/Transform.hpp"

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

namespace aether::scene {
namespace {
float clampUnit(float value) noexcept { return std::max(-1.0f, std::min(1.0f, value)); }

float dot3(glm::vec3 a, glm::vec3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

glm::vec3 cross3(glm::vec3 a, glm::vec3 b) noexcept {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

glm::vec3 normalize3(glm::vec3 value) noexcept {
    const float lengthSquared = dot3(value, value);
    if (!(lengthSquared > 1.0e-30f) || !std::isfinite(lengthSquared)) return glm::vec3(0.0f);
    const float inverseLength = 1.0f / std::sqrt(lengthSquared);
    return {value.x * inverseLength, value.y * inverseLength, value.z * inverseLength};
}

template <typename Matrix>
float matrixGet(const Matrix& matrix, int column, int row) noexcept {
    if constexpr (requires { matrix[column][row]; }) return matrix[column][row];
    else return matrix.m[row][column];
}

template <typename Matrix>
void matrixSet(Matrix& matrix, int column, int row, float value) noexcept {
    if constexpr (requires { matrix[column][row] = value; }) matrix[column][row] = value;
    else matrix.m[row][column] = value;
}

bool finiteMatrix(const glm::mat4& matrix) noexcept {
    for (int column = 0; column < 4; ++column)
        for (int row = 0; row < 4; ++row)
            if (!std::isfinite(matrixGet(matrix, column, row))) return false;
    return true;
}
}  // namespace

Quat Quat::identity() noexcept { return {}; }

Quat Quat::normalized() const noexcept {
    const double lengthSquared = static_cast<double>(x) * x + static_cast<double>(y) * y +
                                 static_cast<double>(z) * z + static_cast<double>(w) * w;
    if (!(lengthSquared > 1.0e-30) || !std::isfinite(lengthSquared)) return identity();
    const float inverseLength = static_cast<float>(1.0 / std::sqrt(lengthSquared));
    return {x * inverseLength, y * inverseLength, z * inverseLength, w * inverseLength};
}

Quat Quat::conjugate() const noexcept { return {-x, -y, -z, w}; }

Quat Quat::fromAxisAngle(glm::vec3 axis, float radians) noexcept {
    axis = normalize3(axis);
    const float halfAngle = radians * 0.5f;
    const float sine = std::sin(halfAngle);
    return Quat{axis.x * sine, axis.y * sine, axis.z * sine, std::cos(halfAngle)}.normalized();
}

Quat operator*(Quat a, Quat b) noexcept {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

Quat Quat::fromEulerXYZ(glm::vec3 radians) noexcept {
    const Quat qx = fromAxisAngle({1.0f, 0.0f, 0.0f}, radians.x);
    const Quat qy = fromAxisAngle({0.0f, 1.0f, 0.0f}, radians.y);
    const Quat qz = fromAxisAngle({0.0f, 0.0f, 1.0f}, radians.z);
    return (qx * qy * qz).normalized();
}

glm::vec3 Quat::toEulerXYZ() const noexcept {
    const glm::mat4 matrix = toMat4();
    // Extract XYZ angles from R = Rx * Ry * Rz.
    const float yAngle = std::asin(clampUnit(mat4Get(matrix, 2U, 0U)));
    const float cosineY = std::cos(yAngle);
    float xAngle = 0.0f;
    float zAngle = 0.0f;
    if (std::abs(cosineY) > 1.0e-6f) {
        xAngle = std::atan2(-mat4Get(matrix, 2U, 1U), mat4Get(matrix, 2U, 2U));
        zAngle = std::atan2(-mat4Get(matrix, 1U, 0U), mat4Get(matrix, 0U, 0U));
    } else {
        xAngle = std::atan2(mat4Get(matrix, 1U, 2U), mat4Get(matrix, 1U, 1U));
    }
    return {xAngle, yAngle, zAngle};
}

glm::vec3 Quat::rotateVec(glm::vec3 value) const noexcept {
    const Quat q = normalized();
    const glm::vec3 qv{q.x, q.y, q.z};
    const glm::vec3 twiceCross = cross3(qv, value);
    const glm::vec3 correction = cross3(qv,
        {twiceCross.x + q.w * value.x,
         twiceCross.y + q.w * value.y,
         twiceCross.z + q.w * value.z});
    return {value.x + 2.0f * correction.x,
            value.y + 2.0f * correction.y,
            value.z + 2.0f * correction.z};
}

glm::mat4 Quat::toMat4() const noexcept {
    const Quat q = normalized();
    const float xx = q.x * q.x;
    const float yy = q.y * q.y;
    const float zz = q.z * q.z;
    const float xy = q.x * q.y;
    const float xz = q.x * q.z;
    const float yz = q.y * q.z;
    const float wx = q.w * q.x;
    const float wy = q.w * q.y;
    const float wz = q.w * q.z;

    glm::mat4 result(1.0f);
    mat4Set(result, 0U, 0U, 1.0f - 2.0f * (yy + zz));
    mat4Set(result, 0U, 1U, 2.0f * (xy + wz));
    mat4Set(result, 0U, 2U, 2.0f * (xz - wy));
    mat4Set(result, 1U, 0U, 2.0f * (xy - wz));
    mat4Set(result, 1U, 1U, 1.0f - 2.0f * (xx + zz));
    mat4Set(result, 1U, 2U, 2.0f * (yz + wx));
    mat4Set(result, 2U, 0U, 2.0f * (xz + wy));
    mat4Set(result, 2U, 1U, 2.0f * (yz - wx));
    mat4Set(result, 2U, 2U, 1.0f - 2.0f * (xx + yy));
    return result;
}

Quat slerp(Quat a, Quat b, float t) noexcept {
    a = a.normalized();
    b = b.normalized();
    float cosine = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    // Treat the numerically ambiguous 180-degree tie deterministically;
    // tiny negative dot products here are float-rounding noise, not a meaningful
    // shorter-arc signal. Fully antipodal inputs still take the shortest path.
    if (cosine < -1.0e-7f) {
        b = {-b.x, -b.y, -b.z, -b.w};
        cosine = -cosine;
    }
    cosine = clampUnit(cosine);
    if (cosine > 0.9995f) {
        const float inverseT = 1.0f - t;
        return Quat{inverseT * a.x + t * b.x,
                    inverseT * a.y + t * b.y,
                    inverseT * a.z + t * b.z,
                    inverseT * a.w + t * b.w}.normalized();
    }
    const float angle = std::acos(cosine);
    const float sine = std::sin(angle);
    if (std::abs(sine) < 1.0e-7f) return a;
    const float weightA = std::sin((1.0f - t) * angle) / sine;
    const float weightB = std::sin(t * angle) / sine;
    return Quat{weightA * a.x + weightB * b.x,
                weightA * a.y + weightB * b.y,
                weightA * a.z + weightB * b.z,
                weightA * a.w + weightB * b.w}.normalized();
}

glm::mat4 Transform::toLocalMatrix() const noexcept {
    glm::mat4 result = rotation.toMat4();
    for (int row = 0; row < 3; ++row) {
        mat4Set(result, 0U, static_cast<std::uint32_t>(row),
                mat4Get(result, 0U, static_cast<std::uint32_t>(row)) * scale.x);
        mat4Set(result, 1U, static_cast<std::uint32_t>(row),
                mat4Get(result, 1U, static_cast<std::uint32_t>(row)) * scale.y);
        mat4Set(result, 2U, static_cast<std::uint32_t>(row),
                mat4Get(result, 2U, static_cast<std::uint32_t>(row)) * scale.z);
    }
    mat4Set(result, 3U, 0U, position.x);
    mat4Set(result, 3U, 1U, position.y);
    mat4Set(result, 3U, 2U, position.z);
    mat4Set(result, 3U, 3U, 1.0f);
    return result;
}

float mat4Get(const glm::mat4& matrix, std::uint32_t column, std::uint32_t row) noexcept {
    return matrixGet(matrix, static_cast<int>(column), static_cast<int>(row));
}

void mat4Set(glm::mat4& matrix, std::uint32_t column, std::uint32_t row, float value) noexcept {
    matrixSet(matrix, static_cast<int>(column), static_cast<int>(row), value);
}

glm::mat4 mat4Mul(const glm::mat4& a, const glm::mat4& b) noexcept {
    glm::mat4 result(0.0f);
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            double value = 0.0;
            for (int k = 0; k < 4; ++k)
                value += static_cast<double>(mat4Get(a, static_cast<std::uint32_t>(k), static_cast<std::uint32_t>(row))) *
                         mat4Get(b, static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(k));
            mat4Set(result, static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row),
                    static_cast<float>(value));
        }
    }
    return result;
}

glm::vec3 mat4TransformPoint(const glm::mat4& matrix, const glm::vec3& point) noexcept {
    const double x = static_cast<double>(mat4Get(matrix, 0U, 0U)) * point.x +
                     static_cast<double>(mat4Get(matrix, 1U, 0U)) * point.y +
                     static_cast<double>(mat4Get(matrix, 2U, 0U)) * point.z + mat4Get(matrix, 3U, 0U);
    const double y = static_cast<double>(mat4Get(matrix, 0U, 1U)) * point.x +
                     static_cast<double>(mat4Get(matrix, 1U, 1U)) * point.y +
                     static_cast<double>(mat4Get(matrix, 2U, 1U)) * point.z + mat4Get(matrix, 3U, 1U);
    const double z = static_cast<double>(mat4Get(matrix, 0U, 2U)) * point.x +
                     static_cast<double>(mat4Get(matrix, 1U, 2U)) * point.y +
                     static_cast<double>(mat4Get(matrix, 2U, 2U)) * point.z + mat4Get(matrix, 3U, 2U);
    const double w = static_cast<double>(mat4Get(matrix, 0U, 3U)) * point.x +
                     static_cast<double>(mat4Get(matrix, 1U, 3U)) * point.y +
                     static_cast<double>(mat4Get(matrix, 2U, 3U)) * point.z + mat4Get(matrix, 3U, 3U);
    if (std::isfinite(w) && std::abs(w) > 1.0e-20 && std::abs(w - 1.0) > 1.0e-7)
        return {static_cast<float>(x / w), static_cast<float>(y / w), static_cast<float>(z / w)};
    return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
}

glm::vec3 mat4TransformVector(const glm::mat4& matrix, const glm::vec3& vector) noexcept {
    return {
        mat4Get(matrix, 0U, 0U) * vector.x + mat4Get(matrix, 1U, 0U) * vector.y + mat4Get(matrix, 2U, 0U) * vector.z,
        mat4Get(matrix, 0U, 1U) * vector.x + mat4Get(matrix, 1U, 1U) * vector.y + mat4Get(matrix, 2U, 1U) * vector.z,
        mat4Get(matrix, 0U, 2U) * vector.x + mat4Get(matrix, 1U, 2U) * vector.y + mat4Get(matrix, 2U, 2U) * vector.z
    };
}

glm::mat4 mat4Transpose(const glm::mat4& matrix) noexcept {
    glm::mat4 result(0.0f);
    for (int column = 0; column < 4; ++column)
        for (int row = 0; row < 4; ++row)
            mat4Set(result, static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row),
                    mat4Get(matrix, static_cast<std::uint32_t>(row), static_cast<std::uint32_t>(column)));
    return result;
}

bool mat4TryInverse(const glm::mat4& matrix, glm::mat4& outInverse) noexcept {
    outInverse = glm::mat4(1.0f);
    if (!finiteMatrix(matrix)) return false;
    double augmented[4][8]{};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column)
            augmented[row][column] = mat4Get(matrix, static_cast<std::uint32_t>(column),
                                              static_cast<std::uint32_t>(row));
        augmented[row][row + 4] = 1.0;
    }
    double determinant = 1.0;
    int sign = 1;
    for (int column = 0; column < 4; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 4; ++row)
            if (std::abs(augmented[row][column]) > std::abs(augmented[pivot][column])) pivot = row;
        const double pivotValue = augmented[pivot][column];
        if (!std::isfinite(pivotValue) || pivotValue == 0.0) return false;
        if (pivot != column) {
            for (int k = 0; k < 8; ++k) std::swap(augmented[pivot][k], augmented[column][k]);
            sign = -sign;
        }
        const double diagonal = augmented[column][column];
        determinant *= diagonal;
        for (int k = 0; k < 8; ++k) augmented[column][k] /= diagonal;
        for (int row = 0; row < 4; ++row) {
            if (row == column) continue;
            const double factor = augmented[row][column];
            for (int k = 0; k < 8; ++k) augmented[row][k] -= factor * augmented[column][k];
        }
    }
    determinant *= sign;
    if (!std::isfinite(determinant) || std::abs(determinant) < 1.0e-12) return false;
    glm::mat4 candidate(0.0f);
    for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 4; ++column) {
            const double value = augmented[row][column + 4];
            if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) return false;
            mat4Set(candidate, static_cast<std::uint32_t>(column), static_cast<std::uint32_t>(row),
                    static_cast<float>(value));
        }
    outInverse = candidate;
    return true;
}

void Aabb::expand(glm::vec3 point) noexcept {
    if (!valid) {
        min = max = point;
        valid = true;
        return;
    }
    min.x = std::min(min.x, point.x);
    min.y = std::min(min.y, point.y);
    min.z = std::min(min.z, point.z);
    max.x = std::max(max.x, point.x);
    max.y = std::max(max.y, point.y);
    max.z = std::max(max.z, point.z);
}

Aabb Aabb::transformAabb(const glm::mat4& matrix) const noexcept {
    return scene::transformAabb(*this, matrix);
}

Aabb transformAabb(const Aabb& localBounds, const glm::mat4& matrix) noexcept {
    Aabb result;
    if (!localBounds.valid) return result;
    for (unsigned int mask = 0; mask < 8U; ++mask) {
        const glm::vec3 corner{
            (mask & 1U) ? localBounds.max.x : localBounds.min.x,
            (mask & 2U) ? localBounds.max.y : localBounds.min.y,
            (mask & 4U) ? localBounds.max.z : localBounds.min.z};
        result.expand(mat4TransformPoint(matrix, corner));
    }
    return result;
}

bool intersectRayAabb(const glm::vec3& origin, const glm::vec3& direction,
                      const Aabb& bounds, float& tMinOut, float& tMaxOut) noexcept {
    if (!bounds.valid || !(dot3(direction, direction) > 1.0e-30f)) return false;
    double tMin = -std::numeric_limits<double>::infinity();
    double tMax = std::numeric_limits<double>::infinity();
    const float origins[3] = {origin.x, origin.y, origin.z};
    const float directions[3] = {direction.x, direction.y, direction.z};
    const float minimums[3] = {bounds.min.x, bounds.min.y, bounds.min.z};
    const float maximums[3] = {bounds.max.x, bounds.max.y, bounds.max.z};
    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(directions[axis]) < 1.0e-20f) {
            if (origins[axis] < minimums[axis] || origins[axis] > maximums[axis]) return false;
            continue;
        }
        double first = (static_cast<double>(minimums[axis]) - origins[axis]) / directions[axis];
        double second = (static_cast<double>(maximums[axis]) - origins[axis]) / directions[axis];
        if (first > second) std::swap(first, second);
        tMin = std::max(tMin, first);
        tMax = std::min(tMax, second);
        if (tMin > tMax) return false;
    }
    if (tMax < 0.0) return false;
    tMinOut = static_cast<float>(tMin);
    tMaxOut = static_cast<float>(tMax);
    return true;
}

}  // namespace aether::scene
