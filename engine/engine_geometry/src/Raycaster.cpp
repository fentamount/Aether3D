#include "aether/geometry/Raycaster.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace aether::geometry {
std::optional<Hit> intersectAabb(const Ray& ray, const Aabb& box, float eps) noexcept {
    float tMin=0.0f, tMax=std::numeric_limits<float>::max();
    int hitAxis=-1; float hitSign=0.0f;
    for (int axis=0; axis<3; ++axis) {
        const float o=ray.origin[axis], d=ray.direction[axis];
        if (std::abs(d)<eps) { if (o<box.minimum[axis] || o>box.maximum[axis]) return std::nullopt; continue; }
        float t1=(box.minimum[axis]-o)/d, t2=(box.maximum[axis]-o)/d;
        float sign=-1.0f;
        if (t1>t2) { std::swap(t1,t2); sign=1.0f; }
        if (t1>tMin) { tMin=t1; hitAxis=axis; hitSign=sign; }
        tMax=std::min(tMax,t2);
        if (tMin>tMax) return std::nullopt;
    }
    if (tMax<0.0f) return std::nullopt;
    const float t=tMin>=0.0f?tMin:tMax;
    glm::vec3 n(0.0f); if (hitAxis>=0) n[hitAxis]=hitSign;
    return Hit{t, ray.origin+ray.direction*t, n};
}
Ray screenPointToRay(glm::vec2 pixel, glm::vec2 viewport, const glm::mat4& invVP) {
    if (viewport.x<=0 || viewport.y<=0) throw std::invalid_argument("viewport dimensions must be positive");
    const glm::vec2 ndc((2.0f*pixel.x/viewport.x)-1.0f, 1.0f-(2.0f*pixel.y/viewport.y));
    glm::vec4 nearP=invVP*glm::vec4(ndc,0.0f,1.0f), farP=invVP*glm::vec4(ndc,1.0f,1.0f);
    nearP/=nearP.w; farP/=farP.w;
    return {glm::vec3(nearP), glm::normalize(glm::vec3(farP-nearP))};
}
}
