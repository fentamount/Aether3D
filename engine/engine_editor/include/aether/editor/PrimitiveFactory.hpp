#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "aether/geometry/BMesh.hpp"

namespace aether::editor {

enum class PrimitiveKind { Cube, Box, Plane, Cylinder, UvSphere, Cone, Torus };

geometry::BMesh createCube(float size = 1.0f);
geometry::BMesh createBox(float width, float height, float depth);
geometry::BMesh createPlane(float size = 2.0f, std::uint32_t subdivisions = 1);
geometry::BMesh createCylinder(float radius = 0.5f, float height = 1.0f,
                               std::uint32_t segments = 16);
geometry::BMesh createUvSphere(float radius = 0.5f, std::uint32_t rings = 10,
                               std::uint32_t segments = 16);
geometry::BMesh createCone(float radius = 0.5f, float height = 1.0f,
                           std::uint32_t segments = 16);
geometry::BMesh createTorus(float majorRadius = 0.7f, float minorRadius = 0.25f,
                            std::uint32_t majorSegments = 16,
                            std::uint32_t minorSegments = 10);
geometry::BMesh createPrimitive(PrimitiveKind kind);

}  // namespace aether::editor
