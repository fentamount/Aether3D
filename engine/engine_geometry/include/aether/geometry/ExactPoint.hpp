#pragma once

#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace aether::geometry {

// Signed arbitrary-precision integer. Limbs are little-endian base 2^32.
// Zero is represented canonically by an empty limb vector and neg == false.
class ExactInt {
public:
    std::vector<std::uint32_t> limbs;
    bool neg{false};

    ExactInt() = default;
    ExactInt(std::int64_t value);
    ExactInt(std::uint64_t value);

    bool isZero() const noexcept;
    int sign() const noexcept;
    void negate() noexcept;
    ExactInt abs() const;
    int cmpAbs(const ExactInt& rhs) const noexcept;
    int cmp(const ExactInt& rhs) const noexcept;
    std::size_t bitWidth() const noexcept;
    bool bitAt(std::size_t bit) const noexcept;
    void setBit(std::size_t bit);

    ExactInt shiftLeftBits(std::size_t bits) const;
    ExactInt shiftRightBits(std::size_t bits) const;
    std::size_t trailingZeroBits() const noexcept;
    void normalize() noexcept;

    static std::pair<ExactInt, ExactInt> divMod(const ExactInt& a, const ExactInt& b);
    static ExactInt gcd(ExactInt a, ExactInt b);
    static bool fromExactDouble(double value, ExactInt& outNum, std::uint32_t& outPow2Shift);

    friend bool operator==(const ExactInt& a, const ExactInt& b) noexcept;
    friend bool operator!=(const ExactInt& a, const ExactInt& b) noexcept;
    friend bool operator<(const ExactInt& a, const ExactInt& b) noexcept;
    friend bool operator<=(const ExactInt& a, const ExactInt& b) noexcept;
    friend bool operator>(const ExactInt& a, const ExactInt& b) noexcept;
    friend bool operator>=(const ExactInt& a, const ExactInt& b) noexcept;
    friend ExactInt operator+(const ExactInt& a, const ExactInt& b);
    friend ExactInt operator-(const ExactInt& a, const ExactInt& b);
    friend ExactInt operator-(const ExactInt& a);
    friend ExactInt operator*(const ExactInt& a, const ExactInt& b);
};

ExactInt gcd(ExactInt a, ExactInt b);
std::pair<ExactInt, ExactInt> divMod(const ExactInt& a, const ExactInt& b);
bool fromExactDouble(double value, ExactInt& outNum, std::uint32_t& outPow2Shift);
double ratioToDouble(const ExactInt& numerator, const ExactInt& denominator);

enum class ExactSign : std::int8_t { Negative = -1, Zero = 0, Positive = 1 };

struct ExactPoint3H {
    ExactInt x, y, z, w{std::uint64_t{1}};

    ExactPoint3H() = default;
    ExactPoint3H(ExactInt xValue, ExactInt yValue, ExactInt zValue, ExactInt wValue);
    static ExactPoint3H fromDouble3(const glm::dvec3& p);
    void reduce();
    glm::dvec3 toDouble3() const;
};

bool samePoint(const ExactPoint3H& a, const ExactPoint3H& b);
int lexCompare3d(const ExactPoint3H& a, const ExactPoint3H& b);
int compareCoord(const ExactPoint3H& a, const ExactPoint3H& b, int axis);
ExactSign orient2dH(const ExactPoint3H& a, const ExactPoint3H& b,
                    const ExactPoint3H& c, int dropAxis);
ExactSign orient3dH(const ExactPoint3H& a, const ExactPoint3H& b,
                    const ExactPoint3H& c, const ExactPoint3H& d);
ExactSign pointInTriangle2dH(const ExactPoint3H& p, const ExactPoint3H& a,
                             const ExactPoint3H& b, const ExactPoint3H& c,
                             int dropAxis);
bool pointOnSegment3dH(const ExactPoint3H& p, const ExactPoint3H& a,
                       const ExactPoint3H& b, bool strictInterior);

struct ExactPlane {
    ExactInt nx, ny, nz, d;
    void reduce();
    bool operator==(const ExactPlane& rhs) const noexcept;
};

ExactPlane planeFromTriangle(const ExactPoint3H& a, const ExactPoint3H& b,
                             const ExactPoint3H& c);
bool intersectLinePlaneH(const ExactPoint3H& p0, const ExactPoint3H& p1,
                          const ExactPlane& plane, ExactPoint3H& out);
bool intersectThreePlanesH(const ExactPlane& p0, const ExactPlane& p1,
                            const ExactPlane& p2, ExactPoint3H& out);
bool intersectSegments2dOnPlaneH(const ExactPoint3H& a0, const ExactPoint3H& a1,
                                 const ExactPoint3H& b0, const ExactPoint3H& b1,
                                 const ExactPlane& plane, int dropAxis,
                                 ExactPoint3H& out, bool* properOut = nullptr);
int dominantAxis(const ExactPlane& plane) noexcept;

}  // namespace aether::geometry
