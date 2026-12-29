#include "aether/editor/PrimitiveFactory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace aether::editor {
namespace {
constexpr double kPi = 3.1415926535897932384626433832795;
constexpr float kMinDimension = 1.0e-3f;

float safePositive(float value, float fallback = 1.0f) {
    return std::isfinite(value) ? std::max(kMinDimension, std::abs(value)) : fallback;
}
std::uint32_t clampSegments(std::uint32_t value, std::uint32_t minimum = 3U) {
    return std::clamp(value, minimum, 256U);
}

void addFaceWithUv(geometry::BMesh& mesh, const std::vector<geometry::BMVert*>& vertices) {
    if (vertices.size() < 3U) return;
    geometry::BMFace* face = mesh.addFace(std::span<geometry::BMVert* const>(
        vertices.data(), vertices.size()));
    geometry::BMLoop* loop = face->loop;
    const std::size_t count = vertices.size();
    for (std::size_t i = 0; i < count; ++i) {
        glm::dvec2 uv{};
        if (count == 3U) {
            const std::array<glm::dvec2, 3> triangleUv{{{0.0, 0.0}, {1.0, 0.0}, {0.5, 1.0}}};
            uv = triangleUv[i];
        } else if (count == 4U) {
            const std::array<glm::dvec2, 4> quadUv{{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}}};
            uv = quadUv[i];
        } else {
            const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
            uv = {0.5 + 0.5 * std::cos(angle), 0.5 + 0.5 * std::sin(angle)};
        }
        loop->uv.push_back(uv);
        loop = loop->next;
    }
}

geometry::BMesh createBoxInternal(float width, float height, float depth) {
    const double x = static_cast<double>(safePositive(width) * 0.5f);
    const double y = static_cast<double>(safePositive(height) * 0.5f);
    const double z = static_cast<double>(safePositive(depth) * 0.5f);
    geometry::BMesh mesh;
    const std::array<glm::dvec3, 8> points{{
        {-x, -y, -z}, {x, -y, -z}, {x, y, -z}, {-x, y, -z},
        {-x, -y, z}, {x, -y, z}, {x, y, z}, {-x, y, z}}};
    std::array<geometry::BMVert*, 8> v{};
    for (std::size_t i = 0; i < points.size(); ++i) v[i] = mesh.addVertex(points[i]);
    constexpr std::array<std::array<int, 4>, 6> faces{{
        {{0, 1, 5, 4}}, {{3, 7, 6, 2}}, {{1, 2, 6, 5}},
        {{0, 4, 7, 3}}, {{4, 5, 6, 7}}, {{0, 3, 2, 1}}}};
    for (const auto& indices : faces) {
        addFaceWithUv(mesh, {v[static_cast<std::size_t>(indices[0])],
                             v[static_cast<std::size_t>(indices[1])],
                             v[static_cast<std::size_t>(indices[2])],
                             v[static_cast<std::size_t>(indices[3])]});
    }
    return mesh;
}

glm::dvec3 pointOnRing(double radius, double angle, double y) {
    return {radius * std::cos(angle), y, radius * std::sin(angle)};
}
}  // namespace

geometry::BMesh createCube(float size) {
    const float side = safePositive(size);
    return createBoxInternal(side, side, side);
}

geometry::BMesh createBox(float width, float height, float depth) {
    return createBoxInternal(width, height, depth);
}

geometry::BMesh createPlane(float size, std::uint32_t subdivisions) {
    const float side = safePositive(size, 2.0f);
    const std::uint32_t divisions = std::clamp(subdivisions, 1U, 64U);
    geometry::BMesh mesh;
    std::vector<std::vector<geometry::BMVert*>> grid(
        static_cast<std::size_t>(divisions) + 1U,
        std::vector<geometry::BMVert*>(static_cast<std::size_t>(divisions) + 1U));
    for (std::uint32_t z = 0; z <= divisions; ++z) {
        for (std::uint32_t x = 0; x <= divisions; ++x) {
            const double px = -static_cast<double>(side) * 0.5 +
                static_cast<double>(side) * static_cast<double>(x) / static_cast<double>(divisions);
            const double pz = -static_cast<double>(side) * 0.5 +
                static_cast<double>(side) * static_cast<double>(z) / static_cast<double>(divisions);
            grid[z][x] = mesh.addVertex({px, 0.0, pz});
        }
    }
    for (std::uint32_t z = 0; z < divisions; ++z) {
        for (std::uint32_t x = 0; x < divisions; ++x) {
            // +Y winding in the XZ plane.
            addFaceWithUv(mesh, {grid[z][x], grid[z + 1U][x],
                                 grid[z + 1U][x + 1U], grid[z][x + 1U]});
        }
    }
    return mesh;
}

geometry::BMesh createCylinder(float radius, float height, std::uint32_t segments) {
    const double r = static_cast<double>(safePositive(radius, 0.5f));
    const double h = static_cast<double>(safePositive(height, 1.0f));
    const std::uint32_t count = clampSegments(segments);
    geometry::BMesh mesh;
    std::vector<geometry::BMVert*> bottom(count), top(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
        bottom[i] = mesh.addVertex(pointOnRing(r, angle, -h * 0.5));
        top[i] = mesh.addVertex(pointOnRing(r, angle, h * 0.5));
    }
    for (std::uint32_t i = 0; i < count; ++i) {
        const std::uint32_t next = (i + 1U) % count;
        addFaceWithUv(mesh, {bottom[i], top[i], top[next], bottom[next]});
    }
    addFaceWithUv(mesh, bottom);
    std::vector<geometry::BMVert*> topCap(top.rbegin(), top.rend());
    addFaceWithUv(mesh, topCap);
    return mesh;
}

geometry::BMesh createUvSphere(float radius, std::uint32_t rings, std::uint32_t segments) {
    const double r = static_cast<double>(safePositive(radius, 0.5f));
    const std::uint32_t latitude = std::clamp(rings, 3U, 256U);
    const std::uint32_t longitude = clampSegments(segments);
    geometry::BMesh mesh;
    geometry::BMVert* north = mesh.addVertex({0.0, r, 0.0});
    geometry::BMVert* south = mesh.addVertex({0.0, -r, 0.0});
    std::vector<std::vector<geometry::BMVert*>> ring(latitude - 1U,
        std::vector<geometry::BMVert*>(longitude));
    for (std::uint32_t row = 1; row < latitude; ++row) {
        const double phi = kPi * static_cast<double>(row) / static_cast<double>(latitude);
        for (std::uint32_t column = 0; column < longitude; ++column) {
            const double theta = 2.0 * kPi * static_cast<double>(column) / static_cast<double>(longitude);
            ring[row - 1U][column] = mesh.addVertex({
                r * std::sin(phi) * std::cos(theta), r * std::cos(phi),
                r * std::sin(phi) * std::sin(theta)});
        }
    }
    for (std::uint32_t i = 0; i < longitude; ++i) {
        const std::uint32_t next = (i + 1U) % longitude;
        addFaceWithUv(mesh, {north, ring[0][next], ring[0][i]});
    }
    for (std::uint32_t row = 0; row + 1U < latitude - 1U; ++row) {
        for (std::uint32_t i = 0; i < longitude; ++i) {
            const std::uint32_t next = (i + 1U) % longitude;
            addFaceWithUv(mesh, {ring[row][i], ring[row][next],
                                 ring[row + 1U][next], ring[row + 1U][i]});
        }
    }
    for (std::uint32_t i = 0; i < longitude; ++i) {
        const std::uint32_t next = (i + 1U) % longitude;
        addFaceWithUv(mesh, {south, ring.back()[i], ring.back()[next]});
    }
    return mesh;
}

geometry::BMesh createCone(float radius, float height, std::uint32_t segments) {
    const double r = static_cast<double>(safePositive(radius, 0.5f));
    const double h = static_cast<double>(safePositive(height, 1.0f));
    const std::uint32_t count = clampSegments(segments);
    geometry::BMesh mesh;
    std::vector<geometry::BMVert*> base(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const double angle = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(count);
        base[i] = mesh.addVertex(pointOnRing(r, angle, -h * 0.5));
    }
    geometry::BMVert* apex = mesh.addVertex({0.0, h * 0.5, 0.0});
    for (std::uint32_t i = 0; i < count; ++i) {
        const std::uint32_t next = (i + 1U) % count;
        addFaceWithUv(mesh, {base[i], apex, base[next]});
    }
    addFaceWithUv(mesh, base);
    return mesh;
}

geometry::BMesh createTorus(float majorRadius, float minorRadius,
                            std::uint32_t majorSegments, std::uint32_t minorSegments) {
    const double major = static_cast<double>(safePositive(majorRadius, 0.7f));
    double minor = static_cast<double>(safePositive(minorRadius, 0.25f));
    minor = std::min(minor, major * 0.949);
    const std::uint32_t majorCount = clampSegments(majorSegments);
    const std::uint32_t minorCount = clampSegments(minorSegments);
    geometry::BMesh mesh;
    std::vector<std::vector<geometry::BMVert*>> grid(
        majorCount, std::vector<geometry::BMVert*>(minorCount));
    for (std::uint32_t u = 0; u < majorCount; ++u) {
        const double majorAngle = 2.0 * kPi * static_cast<double>(u) / static_cast<double>(majorCount);
        for (std::uint32_t v = 0; v < minorCount; ++v) {
            const double minorAngle = 2.0 * kPi * static_cast<double>(v) / static_cast<double>(minorCount);
            const double radial = major + minor * std::cos(minorAngle);
            grid[u][v] = mesh.addVertex({radial * std::cos(majorAngle),
                                         minor * std::sin(minorAngle),
                                         radial * std::sin(majorAngle)});
        }
    }
    for (std::uint32_t u = 0; u < majorCount; ++u) {
        const std::uint32_t un = (u + 1U) % majorCount;
        for (std::uint32_t v = 0; v < minorCount; ++v) {
            const std::uint32_t vn = (v + 1U) % minorCount;
            // Reversed parameter winding gives the outward torus normal.
            addFaceWithUv(mesh, {grid[u][v], grid[u][vn], grid[un][vn], grid[un][v]});
        }
    }
    return mesh;
}

geometry::BMesh createPrimitive(PrimitiveKind kind) {
    switch (kind) {
        case PrimitiveKind::Cube: return createCube();
        case PrimitiveKind::Box: return createBox(1.0f, 1.0f, 1.0f);
        case PrimitiveKind::Plane: return createPlane();
        case PrimitiveKind::Cylinder: return createCylinder();
        case PrimitiveKind::UvSphere: return createUvSphere();
        case PrimitiveKind::Cone: return createCone();
        case PrimitiveKind::Torus: return createTorus();
    }
    return createCube();
}

}  // namespace aether::editor
