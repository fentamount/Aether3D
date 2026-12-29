#pragma once
#include <glm/glm.hpp>
#include <optional>
namespace aether::geometry {
struct Ray { glm::vec3 origin; glm::vec3 direction; };
struct Aabb { glm::vec3 minimum; glm::vec3 maximum; };
struct Hit { float distance; glm::vec3 position; glm::vec3 normal; };
std::optional<Hit> intersectAabb(const Ray& ray, const Aabb& box, float epsilon=1e-6f) noexcept;
Ray screenPointToRay(glm::vec2 pixel, glm::vec2 viewport, const glm::mat4& inverseViewProjection);
}
