#include "aether/geometry/ExactPredicates.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#if defined(__FAST_MATH__)
#error "ExactPredicates requires IEEE-754 semantics; -ffast-math is not supported"
#endif

static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<double>::digits == 53,
              "ExactPredicates requires IEEE-754 binary64 double");

namespace aether::geometry::exact {
namespace detail {

TwoComponent twoSum(double a, double b) noexcept {
    const double sum = a + b;
    const double bVirtual = sum - a;
    const double aVirtual = sum - bVirtual;
    const double bRound = b - bVirtual;
    const double aRound = a - aVirtual;
    return {sum, aRound + bRound};
}

TwoComponent twoDiff(double a, double b) noexcept {
    const double difference = a - b;
    const double bVirtual = a - difference;
    const double aVirtual = difference + bVirtual;
    const double bRound = bVirtual - b;
    const double aRound = a - aVirtual;
    return {difference, aRound + bRound};
}

TwoComponent twoProd(double a, double b) noexcept {
    const double product = a * b;
    const double error = std::fma(a, b, -product);
    return {product, error};
}

Expansion growExpansion(const Expansion& expansion, double value) {
    Expansion out;
    out.reserve(expansion.size() + 1U);
    double accumulator = value;
    for (double component : expansion) {
        const TwoComponent sum = twoSum(accumulator, component);
        if (sum.tail != 0.0) out.push_back(sum.tail);
        accumulator = sum.head;
    }
    if (accumulator != 0.0 || out.empty()) out.push_back(accumulator);
    return out;
}

Expansion expansionSum(const Expansion& a, const Expansion& b) {
    Expansion out = a;
    for (double component : b) out = growExpansion(out, component);
    return compressExpansion(out);
}

Expansion scaleExpansion(const Expansion& expansion, double scalar) {
    Expansion out;
    for (double component : expansion) {
        const TwoComponent product = twoProd(component, scalar);
        out = growExpansion(out, product.tail);
        out = growExpansion(out, product.head);
    }
    return compressExpansion(out);
}

Expansion compressExpansion(const Expansion& expansion) {
    Expansion work;
    work.reserve(expansion.size());
    for (double component : expansion) {
        if (component == 0.0) continue;
        work = growExpansion(work, component);
    }
    if (work.empty()) return Expansion{0.0};
    return work;
}

int expansionSign(const Expansion& expansion) noexcept {
    for (auto it = expansion.rbegin(); it != expansion.rend(); ++it) {
        if (*it > 0.0) return 1;
        if (*it < 0.0) return -1;
    }
    return 0;
}

}  // namespace detail
namespace {
using detail::Expansion;
using detail::TwoComponent;

Expansion difference(double a, double b) {
    const TwoComponent result = detail::twoDiff(a, b);
    Expansion out;
    if (result.tail != 0.0) out.push_back(result.tail);
    if (result.head != 0.0) out.push_back(result.head);
    if (out.empty()) out.push_back(0.0);
    return out;
}

Expansion negate(Expansion value) {
    for (double& component : value) component = -component;
    return value;
}

Expansion product(const Expansion& a, const Expansion& b) {
    Expansion out{0.0};
    for (double scalar : b) out = detail::expansionSum(out, detail::scaleExpansion(a, scalar));
    return detail::compressExpansion(out);
}

Sign signFromInt(int value) noexcept {
    if (value > 0) return Sign::Positive;
    if (value < 0) return Sign::Negative;
    return Sign::Zero;
}

double dot3(const glm::dvec3& a, const glm::dvec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

glm::dvec3 sub3(const glm::dvec3& a, const glm::dvec3& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

glm::dvec3 cross3(const glm::dvec3& a, const glm::dvec3& b) noexcept {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

double length3(const glm::dvec3& value) noexcept {
    return std::sqrt(dot3(value, value));
}

Sign exactOrient2d(const glm::dvec2& a, const glm::dvec2& b, const glm::dvec2& c) {
    const Expansion acx = difference(a.x, c.x);
    const Expansion bcy = difference(b.y, c.y);
    const Expansion acy = difference(a.y, c.y);
    const Expansion bcx = difference(b.x, c.x);
    const Expansion left = product(acx, bcy);
    const Expansion right = product(acy, bcx);
    return signFromInt(detail::expansionSign(detail::expansionSum(left, negate(right))));
}

Sign exactOrient3d(const glm::dvec3& a, const glm::dvec3& b,
                   const glm::dvec3& c, const glm::dvec3& d) {
    const Expansion ux = difference(b.x, a.x);
    const Expansion uy = difference(b.y, a.y);
    const Expansion uz = difference(b.z, a.z);
    const Expansion vx = difference(c.x, a.x);
    const Expansion vy = difference(c.y, a.y);
    const Expansion vz = difference(c.z, a.z);
    const Expansion wx = difference(d.x, a.x);
    const Expansion wy = difference(d.y, a.y);
    const Expansion wz = difference(d.z, a.z);

    const Expansion m0 = detail::expansionSum(product(uy, vz), negate(product(uz, vy)));
    const Expansion m1 = detail::expansionSum(product(uz, vx), negate(product(ux, vz)));
    const Expansion m2 = detail::expansionSum(product(ux, vy), negate(product(uy, vx)));
    Expansion determinant = product(m0, wx);
    determinant = detail::expansionSum(determinant, product(m1, wy));
    determinant = detail::expansionSum(determinant, product(m2, wz));
    return signFromInt(detail::expansionSign(determinant));
}

struct ProjectedPoint { glm::dvec2 value; };

glm::dvec2 project(const glm::dvec3& p, int dropAxis) noexcept {
    if (dropAxis == 0) return {p.y, p.z};
    if (dropAxis == 1) return {p.z, p.x};
    return {p.x, p.y};
}

int dominantAxis(const glm::dvec3& normal) noexcept {
    const double ax = std::abs(normal.x);
    const double ay = std::abs(normal.y);
    const double az = std::abs(normal.z);
    if (ax >= ay && ax >= az) return 0;
    if (ay >= az) return 1;
    return 2;
}

bool pointOnSegment(const glm::dvec2& p, const glm::dvec2& a, const glm::dvec2& b) {
    return orient2d(a, b, p) == Sign::Zero &&
           p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) &&
           p.y >= std::min(a.y, b.y) && p.y <= std::max(a.y, b.y);
}

bool pointInTriangle3dProjected(const glm::dvec3& p, const glm::dvec3& a,
                                const glm::dvec3& b, const glm::dvec3& c) {
    const glm::dvec3 normal = cross3(sub3(b, a), sub3(c, a));
    if (length3(normal) == 0.0) return false;
    const int axis = dominantAxis(normal);
    const Sign inside = pointInTriangle2d(project(p, axis), project(a, axis),
                                         project(b, axis), project(c, axis));
    return inside != Sign::Negative;
}

double planeValue(const glm::dvec3& p, const glm::dvec3& origin,
                  const glm::dvec3& normal) noexcept {
    return dot3(normal, sub3(p, origin));
}

void appendUnique(std::vector<glm::dvec3>& points, const glm::dvec3& p, double tolerance) {
    for (const glm::dvec3& point : points) {
        const glm::dvec3 delta = sub3(point, p);
        if (dot3(delta, delta) <= tolerance * tolerance) return;
    }
    points.push_back(p);
}

void edgePlaneIntersections(const std::array<glm::dvec3, 3>& triangle,
                            const glm::dvec3& planeA, const glm::dvec3& planeB,
                            const glm::dvec3& planeC, std::vector<glm::dvec3>& out,
                            double tolerance) {
    const glm::dvec3 planeOrigin = planeA;
    const glm::dvec3 planeNormal = cross3(sub3(planeB, planeA), sub3(planeC, planeA));
    const std::array<Sign, 3> signs{
        orient3d(planeA, planeB, planeC, triangle[0]),
        orient3d(planeA, planeB, planeC, triangle[1]),
        orient3d(planeA, planeB, planeC, triangle[2])};
    for (std::size_t i = 0; i < 3U; ++i) {
        const std::size_t j = (i + 1U) % 3U;
        if (signs[i] == Sign::Zero) appendUnique(out, triangle[i], tolerance);
        if ((signs[i] == Sign::Positive && signs[j] == Sign::Negative) ||
            (signs[i] == Sign::Negative && signs[j] == Sign::Positive)) {
            const double d0 = planeValue(triangle[i], planeOrigin, planeNormal);
            const double d1 = planeValue(triangle[j], planeOrigin, planeNormal);
            const double denominator = d0 - d1;
            if (denominator != 0.0) {
                const double t = std::clamp(d0 / denominator, 0.0, 1.0);
                const glm::dvec3 p{triangle[i].x + (triangle[j].x - triangle[i].x) * t,
                                   triangle[i].y + (triangle[j].y - triangle[i].y) * t,
                                   triangle[i].z + (triangle[j].z - triangle[i].z) * t};
                appendUnique(out, p, tolerance);
            }
        }
    }
}

bool triangleCoplanarOverlap2d(const std::array<glm::dvec2, 3>& a,
                               const std::array<glm::dvec2, 3>& b,
                               TriTriRelation& relation) {
    bool boundaryContact = false;
    for (const glm::dvec2& p : a) {
        const Sign inside = pointInTriangle2d(p, b[0], b[1], b[2]);
        if (inside == Sign::Positive) { relation = TriTriRelation::CoplanarOverlap; return true; }
        if (inside == Sign::Zero) boundaryContact = true;
    }
    for (const glm::dvec2& p : b) {
        const Sign inside = pointInTriangle2d(p, a[0], a[1], a[2]);
        if (inside == Sign::Positive) { relation = TriTriRelation::CoplanarOverlap; return true; }
        if (inside == Sign::Zero) boundaryContact = true;
    }

    for (std::size_t i = 0; i < 3U; ++i) {
        for (std::size_t j = 0; j < 3U; ++j) {
            bool proper = false;
            if (segmentsIntersect2d(a[i], a[(i + 1U) % 3U],
                                    b[j], b[(j + 1U) % 3U], &proper)) {
                boundaryContact = true;
                if (proper) { relation = TriTriRelation::CoplanarOverlap; return true; }
            }
        }
    }

    const glm::dvec2 centroidA{(a[0].x + a[1].x + a[2].x) / 3.0,
                                (a[0].y + a[1].y + a[2].y) / 3.0};
    const glm::dvec2 centroidB{(b[0].x + b[1].x + b[2].x) / 3.0,
                                (b[0].y + b[1].y + b[2].y) / 3.0};
    if (pointInTriangle2d(centroidA, b[0], b[1], b[2]) == Sign::Positive ||
        pointInTriangle2d(centroidB, a[0], a[1], a[2]) == Sign::Positive) {
        relation = TriTriRelation::CoplanarOverlap;
        return true;
    }
    relation = boundaryContact ? TriTriRelation::CoplanarTouch : TriTriRelation::Disjoint;
    return boundaryContact;
}

}  // namespace

Sign orient2d(const glm::dvec2& a, const glm::dvec2& b, const glm::dvec2& c) {
    const double acx = a.x - c.x;
    const double bcx = b.x - c.x;
    const double acy = a.y - c.y;
    const double bcy = b.y - c.y;
    const double detLeft = acx * bcy;
    const double detRight = acy * bcx;
    const double determinant = detLeft - detRight;
    const double detSum = std::abs(detLeft) + std::abs(detRight);
    constexpr double errorBound = 3.3306690738754716e-16;
    if (detLeft > 0.0 && detRight <= 0.0) return Sign::Positive;
    if (detLeft < 0.0 && detRight >= 0.0) return Sign::Negative;
    if (std::abs(determinant) > errorBound * detSum) {
        return determinant > 0.0 ? Sign::Positive : Sign::Negative;
    }
    return exactOrient2d(a, b, c);
}

Sign orient3d(const glm::dvec3& a, const glm::dvec3& b,
              const glm::dvec3& c, const glm::dvec3& d) {
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double uz = b.z - a.z;
    const double vx = c.x - a.x;
    const double vy = c.y - a.y;
    const double vz = c.z - a.z;
    const double wx = d.x - a.x;
    const double wy = d.y - a.y;
    const double wz = d.z - a.z;
    const double m0 = uy * vz - uz * vy;
    const double m1 = uz * vx - ux * vz;
    const double m2 = ux * vy - uy * vx;
    const double determinant = m0 * wx + m1 * wy + m2 * wz;
    const double permanent = (std::abs(uy * vz) + std::abs(uz * vy)) * std::abs(wx) +
                             (std::abs(uz * vx) + std::abs(ux * vz)) * std::abs(wy) +
                             (std::abs(ux * vy) + std::abs(uy * vx)) * std::abs(wz);
    constexpr double errorBound = 7.7715611723761027e-16;
    if (std::abs(determinant) > errorBound * permanent) {
        return determinant > 0.0 ? Sign::Positive : Sign::Negative;
    }
    return exactOrient3d(a, b, c, d);
}

Sign pointInTriangle2d(const glm::dvec2& p, const glm::dvec2& a,
                       const glm::dvec2& b, const glm::dvec2& c) {
    const Sign triangleOrientation = orient2d(a, b, c);
    if (triangleOrientation == Sign::Zero) return Sign::Negative;
    const Sign s0 = orient2d(a, b, p);
    const Sign s1 = orient2d(b, c, p);
    const Sign s2 = orient2d(c, a, p);
    const auto opposite = [triangleOrientation](Sign value) {
        return value != Sign::Zero && value != triangleOrientation;
    };
    if (opposite(s0) || opposite(s1) || opposite(s2)) return Sign::Negative;
    if (s0 == Sign::Zero || s1 == Sign::Zero || s2 == Sign::Zero) return Sign::Zero;
    return Sign::Positive;
}

bool segmentsIntersect2d(const glm::dvec2& a0, const glm::dvec2& a1,
                         const glm::dvec2& b0, const glm::dvec2& b1,
                         bool* properOut) {
    if (properOut != nullptr) *properOut = false;
    const Sign o1 = orient2d(a0, a1, b0);
    const Sign o2 = orient2d(a0, a1, b1);
    const Sign o3 = orient2d(b0, b1, a0);
    const Sign o4 = orient2d(b0, b1, a1);
    const bool proper = o1 != Sign::Zero && o2 != Sign::Zero && o3 != Sign::Zero && o4 != Sign::Zero &&
                        o1 != o2 && o3 != o4;
    if (proper) {
        if (properOut != nullptr) *properOut = true;
        return true;
    }
    return (o1 == Sign::Zero && pointOnSegment(b0, a0, a1)) ||
           (o2 == Sign::Zero && pointOnSegment(b1, a0, a1)) ||
           (o3 == Sign::Zero && pointOnSegment(a0, b0, b1)) ||
           (o4 == Sign::Zero && pointOnSegment(a1, b0, b1));
}

TriTriIntersection classifyTriangleTriangle(const glm::dvec3& a0, const glm::dvec3& a1,
                                               const glm::dvec3& a2, const glm::dvec3& b0,
                                               const glm::dvec3& b1, const glm::dvec3& b2) {
    TriTriIntersection result;
    const std::array<glm::dvec3, 3> a{a0, a1, a2};
    const std::array<glm::dvec3, 3> b{b0, b1, b2};
    const std::array<Sign, 3> bSigns{orient3d(a0, a1, a2, b0),
                                    orient3d(a0, a1, a2, b1),
                                    orient3d(a0, a1, a2, b2)};
    const std::array<Sign, 3> aSigns{orient3d(b0, b1, b2, a0),
                                    orient3d(b0, b1, b2, a1),
                                    orient3d(b0, b1, b2, a2)};
    const auto allSameStrict = [](const std::array<Sign, 3>& signs) {
        return (signs[0] == Sign::Positive && signs[1] == Sign::Positive && signs[2] == Sign::Positive) ||
               (signs[0] == Sign::Negative && signs[1] == Sign::Negative && signs[2] == Sign::Negative);
    };
    if (allSameStrict(bSigns) || allSameStrict(aSigns)) return result;

    const bool bCoplanar = bSigns[0] == Sign::Zero && bSigns[1] == Sign::Zero && bSigns[2] == Sign::Zero;
    const bool aCoplanar = aSigns[0] == Sign::Zero && aSigns[1] == Sign::Zero && aSigns[2] == Sign::Zero;
    if (aCoplanar && bCoplanar) {
        const glm::dvec3 normal = cross3(sub3(a1, a0), sub3(a2, a0));
        if (length3(normal) == 0.0) return result;
        const int axis = dominantAxis(normal);
        const std::array<glm::dvec2, 3> pa{project(a0, axis), project(a1, axis), project(a2, axis)};
        const std::array<glm::dvec2, 3> pb{project(b0, axis), project(b1, axis), project(b2, axis)};
        (void)triangleCoplanarOverlap2d(pa, pb, result.relation);
        return result;
    }

    const glm::dvec3 normalA = cross3(sub3(a1, a0), sub3(a2, a0));
    const glm::dvec3 normalB = cross3(sub3(b1, b0), sub3(b2, b0));
    const glm::dvec3 lineDirection = cross3(normalA, normalB);
    const double directionLength = length3(lineDirection);
    if (!(directionLength > 0.0)) return result;

    const double scale = std::max({1.0, length3(sub3(a1, a0)), length3(sub3(a2, a0)),
                                   length3(sub3(b1, b0)), length3(sub3(b2, b0))});
    const double duplicateTolerance = std::numeric_limits<double>::epsilon() * scale * 8.0;
    std::vector<glm::dvec3> candidates;
    candidates.reserve(12U);

    // Extract edge/plane crossings from each triangle and keep only points
    // contained by the other triangle's projected closed region.
    std::vector<glm::dvec3> onPlaneB;
    edgePlaneIntersections(a, b0, b1, b2, onPlaneB, duplicateTolerance);
    for (const glm::dvec3& p : onPlaneB) {
        if (pointInTriangle3dProjected(p, b0, b1, b2)) appendUnique(candidates, p, duplicateTolerance);
    }
    std::vector<glm::dvec3> onPlaneA;
    edgePlaneIntersections(b, a0, a1, a2, onPlaneA, duplicateTolerance);
    for (const glm::dvec3& p : onPlaneA) {
        if (pointInTriangle3dProjected(p, a0, a1, a2)) appendUnique(candidates, p, duplicateTolerance);
    }
    if (candidates.empty()) return result;

    const glm::dvec3 direction = lineDirection / directionLength;
    auto projection = [&direction](const glm::dvec3& p) { return dot3(p, direction); };
    const auto minmax = std::minmax_element(candidates.begin(), candidates.end(),
        [&projection](const glm::dvec3& lhs, const glm::dvec3& rhs) {
            return projection(lhs) < projection(rhs);
        });
    result.p0 = *minmax.first;
    result.p1 = *minmax.second;
    const glm::dvec3 delta = sub3(result.p1, result.p0);
    if (dot3(delta, delta) <= duplicateTolerance * duplicateTolerance) {
        result.p1 = result.p0;
        result.relation = TriTriRelation::TransversalPoint;
        result.hasSegment = false;
    } else {
        // Deterministic endpoint order independent of triangle input order.
        const auto lexicographic = [](const glm::dvec3& lhs, const glm::dvec3& rhs) {
            if (lhs.x != rhs.x) return lhs.x < rhs.x;
            if (lhs.y != rhs.y) return lhs.y < rhs.y;
            return lhs.z < rhs.z;
        };
        if (lexicographic(result.p1, result.p0)) std::swap(result.p0, result.p1);
        result.relation = TriTriRelation::TransversalSegment;
        result.hasSegment = true;
    }
    return result;
}

}  // namespace aether::geometry::exact
