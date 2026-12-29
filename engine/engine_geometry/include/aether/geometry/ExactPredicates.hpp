#pragma once

#include <glm/glm.hpp>

#include <cstdint>
#include <vector>

namespace aether::geometry::exact {

enum class Sign : std::int8_t { Negative = -1, Zero = 0, Positive = 1 };

enum class TriTriRelation {
    Disjoint,
    TransversalSegment,
    TransversalPoint,
    CoplanarOverlap,
    CoplanarTouch
};

struct TriTriIntersection {
    TriTriRelation relation{TriTriRelation::Disjoint};
    glm::dvec3 p0{0.0};
    glm::dvec3 p1{0.0};
    bool hasSegment{false};
};

namespace detail {
struct TwoComponent {
    double head{0.0};
    double tail{0.0};
};
using Expansion = std::vector<double>;

// Error-free transformations for finite IEEE-754 binary64 operands whose
// intermediate products do not overflow. twoProd uses correctly-rounded fma.
TwoComponent twoSum(double a, double b) noexcept;
TwoComponent twoDiff(double a, double b) noexcept;
TwoComponent twoProd(double a, double b) noexcept;
Expansion growExpansion(const Expansion& expansion, double value);
Expansion expansionSum(const Expansion& a, const Expansion& b);
Expansion scaleExpansion(const Expansion& expansion, double scalar);
Expansion compressExpansion(const Expansion& expansion);
int expansionSign(const Expansion& expansion) noexcept;
}  // namespace detail

Sign orient2d(const glm::dvec2& a, const glm::dvec2& b, const glm::dvec2& c);

// Sign(dot(cross(b-a, c-a), d-a)): Positive means d lies on the +normal side
// of the oriented plane (a,b,c), Negative the -normal side, and Zero exact coplanarity.
Sign orient3d(const glm::dvec3& a, const glm::dvec3& b,
              const glm::dvec3& c, const glm::dvec3& d);

// Positive = strictly inside; Zero = on triangle boundary; Negative = outside.
Sign pointInTriangle2d(const glm::dvec2& p, const glm::dvec2& a,
                       const glm::dvec2& b, const glm::dvec2& c);

bool segmentsIntersect2d(const glm::dvec2& a0, const glm::dvec2& a1,
                         const glm::dvec2& b0, const glm::dvec2& b1,
                         bool* properOut = nullptr);

TriTriIntersection classifyTriangleTriangle(const glm::dvec3& a0, const glm::dvec3& a1,
                                               const glm::dvec3& a2, const glm::dvec3& b0,
                                               const glm::dvec3& b1, const glm::dvec3& b2);

}  // namespace aether::geometry::exact
