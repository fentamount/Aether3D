#include "aether/geometry/ExactPoint.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#if defined(__FAST_MATH__)
#error "ExactPoint.cpp requires IEEE-754 semantics; compile without -ffast-math"
#endif

#include <stdexcept>

namespace aether::geometry {
namespace {

int cmpVec(const std::vector<std::uint32_t>& a,
           const std::vector<std::uint32_t>& b) noexcept {
    if (a.size() != b.size()) return a.size() < b.size() ? -1 : 1;
    for (std::size_t i = a.size(); i-- > 0;) {
        if (a[i] != b[i]) return a[i] < b[i] ? -1 : 1;
    }
    return 0;
}

std::vector<std::uint32_t> addAbs(const std::vector<std::uint32_t>& a,
                                  const std::vector<std::uint32_t>& b) {
    const std::size_t n = std::max(a.size(), b.size());
    std::vector<std::uint32_t> out(n + 1, 0);
    std::uint64_t carry = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint64_t av = i < a.size() ? a[i] : 0;
        const std::uint64_t bv = i < b.size() ? b[i] : 0;
        const std::uint64_t sum = av + bv + carry;
        out[i] = static_cast<std::uint32_t>(sum);
        carry = sum >> 32U;
    }
    out[n] = static_cast<std::uint32_t>(carry);
    while (!out.empty() && out.back() == 0) out.pop_back();
    return out;
}

// Requires |a| >= |b|.
std::vector<std::uint32_t> subAbs(const std::vector<std::uint32_t>& a,
                                  const std::vector<std::uint32_t>& b) {
    std::vector<std::uint32_t> out(a.size(), 0);
    std::uint64_t borrow = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const std::uint64_t av = a[i];
        const std::uint64_t bv = (i < b.size() ? b[i] : 0U) + borrow;
        out[i] = static_cast<std::uint32_t>(av - bv);
        borrow = av < bv ? 1U : 0U;
    }
    while (!out.empty() && out.back() == 0) out.pop_back();
    return out;
}

ExactInt determinant3(const ExactInt& a00, const ExactInt& a01, const ExactInt& a02,
                      const ExactInt& a10, const ExactInt& a11, const ExactInt& a12,
                      const ExactInt& a20, const ExactInt& a21, const ExactInt& a22) {
    return a00 * (a11 * a22 - a12 * a21)
         - a01 * (a10 * a22 - a12 * a20)
         + a02 * (a10 * a21 - a11 * a20);
}

ExactSign signOf(const ExactInt& value) noexcept {
    const int s = value.sign();
    return s < 0 ? ExactSign::Negative : (s > 0 ? ExactSign::Positive : ExactSign::Zero);
}

int axisU(int drop) { return drop == 0 ? 1 : (drop == 1 ? 2 : 0); }
int axisV(int drop) { return drop == 0 ? 2 : (drop == 1 ? 0 : 1); }
const ExactInt& coord(const ExactPoint3H& p, int axis) {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
}

ExactInt planeEvalH(const ExactPoint3H& p, const ExactPlane& plane) {
    return plane.nx * p.x + plane.ny * p.y + plane.nz * p.z + plane.d * p.w;
}

std::uint64_t quotientToU64(const ExactInt& q) {
    if (q.neg || q.limbs.size() > 2) throw std::overflow_error("Exact quotient does not fit uint64_t");
    std::uint64_t v = q.limbs.empty() ? 0ULL : q.limbs[0];
    if (q.limbs.size() > 1) v |= static_cast<std::uint64_t>(q.limbs[1]) << 32U;
    return v;
}


}  // namespace

ExactInt::ExactInt(std::int64_t value) {
    if (value == 0) return;
    neg = value < 0;
    const std::uint64_t mag = neg ? (static_cast<std::uint64_t>(-(value + 1)) + 1U)
                                  : static_cast<std::uint64_t>(value);
    limbs.push_back(static_cast<std::uint32_t>(mag));
    const std::uint32_t hi = static_cast<std::uint32_t>(mag >> 32U);
    if (hi) limbs.push_back(hi);
}

ExactInt::ExactInt(std::uint64_t value) {
    if (value == 0) return;
    limbs.push_back(static_cast<std::uint32_t>(value));
    const std::uint32_t hi = static_cast<std::uint32_t>(value >> 32U);
    if (hi) limbs.push_back(hi);
}

bool ExactInt::isZero() const noexcept { return limbs.empty(); }
int ExactInt::sign() const noexcept { return isZero() ? 0 : (neg ? -1 : 1); }
void ExactInt::negate() noexcept { if (!isZero()) neg = !neg; }
ExactInt ExactInt::abs() const { ExactInt r(*this); r.neg = false; return r; }
int ExactInt::cmpAbs(const ExactInt& rhs) const noexcept { return cmpVec(limbs, rhs.limbs); }
int ExactInt::cmp(const ExactInt& rhs) const noexcept {
    if (neg != rhs.neg) return neg ? -1 : 1;
    const int c = cmpAbs(rhs);
    return neg ? -c : c;
}
std::size_t ExactInt::bitWidth() const noexcept {
    return limbs.empty() ? 0U : (limbs.size() - 1U) * 32U + (32U - std::countl_zero(limbs.back()));
}
bool ExactInt::bitAt(std::size_t bit) const noexcept {
    const std::size_t li = bit / 32U;
    return li < limbs.size() && ((limbs[li] >> (bit % 32U)) & 1U) != 0U;
}
void ExactInt::setBit(std::size_t bit) {
    const std::size_t li = bit / 32U;
    if (limbs.size() <= li) limbs.resize(li + 1U, 0U);
    limbs[li] |= std::uint32_t{1} << (bit % 32U);
}
void ExactInt::normalize() noexcept {
    while (!limbs.empty() && limbs.back() == 0) limbs.pop_back();
    if (limbs.empty()) neg = false;
}

ExactInt ExactInt::shiftLeftBits(std::size_t bits) const {
    if (isZero() || bits == 0) return *this;
    const std::size_t words = bits / 32U;
    const unsigned rem = static_cast<unsigned>(bits % 32U);
    ExactInt out;
    out.neg = neg;
    out.limbs.assign(words, 0U);
    out.limbs.resize(words + limbs.size() + (rem ? 1U : 0U), 0U);
    std::uint64_t carry = 0;
    for (std::size_t i = 0; i < limbs.size(); ++i) {
        const std::uint64_t v = (static_cast<std::uint64_t>(limbs[i]) << rem) | carry;
        out.limbs[words + i] = static_cast<std::uint32_t>(v);
        carry = v >> 32U;
    }
    if (rem) out.limbs[words + limbs.size()] = static_cast<std::uint32_t>(carry);
    out.normalize();
    return out;
}

ExactInt ExactInt::shiftRightBits(std::size_t bits) const {
    if (isZero() || bits == 0) return *this;
    const std::size_t words = bits / 32U;
    const unsigned rem = static_cast<unsigned>(bits % 32U);
    if (words >= limbs.size()) return {};
    ExactInt out;
    out.neg = neg;
    out.limbs.resize(limbs.size() - words, 0U);
    if (rem == 0) {
        std::copy(limbs.begin() + static_cast<std::ptrdiff_t>(words), limbs.end(), out.limbs.begin());
    } else {
        for (std::size_t i = words; i < limbs.size(); ++i) {
            const std::uint64_t low = limbs[i];
            const std::uint64_t high = i + 1U < limbs.size() ? limbs[i + 1U] : 0U;
            out.limbs[i - words] = static_cast<std::uint32_t>((low >> rem) | (high << (32U - rem)));
        }
    }
    out.normalize();
    return out;
}

std::size_t ExactInt::trailingZeroBits() const noexcept {
    if (isZero()) return 0U;
    std::size_t count = 0;
    for (std::uint32_t limb : limbs) {
        if (limb == 0) { count += 32U; continue; }
        count += std::countr_zero(limb);
        break;
    }
    return count;
}

bool operator==(const ExactInt& a, const ExactInt& b) noexcept {
    return a.neg == b.neg && a.limbs == b.limbs;
}
bool operator!=(const ExactInt& a, const ExactInt& b) noexcept { return !(a == b); }
bool operator<(const ExactInt& a, const ExactInt& b) noexcept { return a.cmp(b) < 0; }
bool operator<=(const ExactInt& a, const ExactInt& b) noexcept { return a.cmp(b) <= 0; }
bool operator>(const ExactInt& a, const ExactInt& b) noexcept { return a.cmp(b) > 0; }
bool operator>=(const ExactInt& a, const ExactInt& b) noexcept { return a.cmp(b) >= 0; }

ExactInt operator+(const ExactInt& a, const ExactInt& b) {
    if (a.neg == b.neg) {
        ExactInt out;
        out.neg = a.neg;
        out.limbs = addAbs(a.limbs, b.limbs);
        return out;
    }
    const int c = a.cmpAbs(b);
    if (c == 0) return {};
    ExactInt out;
    if (c > 0) { out.limbs = subAbs(a.limbs, b.limbs); out.neg = a.neg; }
    else { out.limbs = subAbs(b.limbs, a.limbs); out.neg = b.neg; }
    out.normalize();
    return out;
}
ExactInt operator-(const ExactInt& a, const ExactInt& b) {
    ExactInt nb = b;
    nb.negate();
    return a + nb;
}
ExactInt operator-(const ExactInt& a) { ExactInt out = a; out.negate(); return out; }
ExactInt operator*(const ExactInt& a, const ExactInt& b) {
    if (a.isZero() || b.isZero()) return {};
    ExactInt out;
    out.neg = a.neg != b.neg;
    out.limbs.assign(a.limbs.size() + b.limbs.size(), 0U);
    for (std::size_t i = 0; i < a.limbs.size(); ++i) {
        std::uint64_t carry = 0;
        for (std::size_t j = 0; j < b.limbs.size(); ++j) {
            const std::uint64_t cur = static_cast<std::uint64_t>(a.limbs[i]) * b.limbs[j]
                                    + out.limbs[i + j] + carry;
            out.limbs[i + j] = static_cast<std::uint32_t>(cur);
            carry = cur >> 32U;
        }
        std::size_t k = i + b.limbs.size();
        while (carry != 0) {
            if (k == out.limbs.size()) out.limbs.push_back(0U);
            const std::uint64_t cur = static_cast<std::uint64_t>(out.limbs[k]) + carry;
            out.limbs[k] = static_cast<std::uint32_t>(cur);
            carry = cur >> 32U;
            ++k;
        }
    }
    out.normalize();
    return out;
}

std::pair<ExactInt, ExactInt> ExactInt::divMod(const ExactInt& a, const ExactInt& b) {
    if (b.isZero()) throw std::domain_error("ExactInt division by zero");
    ExactInt dividend = a.abs();
    ExactInt divisor = b.abs();
    if (dividend.cmpAbs(divisor) < 0) {
        ExactInt rem = a.abs(); rem.neg = a.neg;
        return {ExactInt{}, rem};
    }
    ExactInt quotient;
    ExactInt remainder;
    const std::size_t bits = dividend.bitWidth();
    for (std::size_t i = bits; i-- > 0;) {
        remainder = remainder.shiftLeftBits(1U);
        if (dividend.bitAt(i)) {
            if (remainder.limbs.empty()) remainder.limbs.push_back(1U);
            else remainder.limbs[0] |= 1U;
        }
        if (remainder.cmpAbs(divisor) >= 0) {
            remainder.limbs = subAbs(remainder.limbs, divisor.limbs);
            remainder.neg = false;
            quotient.setBit(i);
        }
    }
    quotient.neg = !quotient.isZero() && (a.neg != b.neg);
    remainder.neg = !remainder.isZero() && a.neg;
    quotient.normalize(); remainder.normalize();
    return {quotient, remainder};
}

ExactInt ExactInt::gcd(ExactInt a, ExactInt b) {
    a.neg = false; b.neg = false;
    if (a.isZero()) return b;
    if (b.isZero()) return a;
    const std::size_t common = std::min(a.trailingZeroBits(), b.trailingZeroBits());
    a = a.shiftRightBits(a.trailingZeroBits());
    do {
        b = b.shiftRightBits(b.trailingZeroBits());
        if (a.cmpAbs(b) > 0) std::swap(a, b);
        b = b - a;
    } while (!b.isZero());
    return a.shiftLeftBits(common);
}
ExactInt gcd(ExactInt a, ExactInt b) { return ExactInt::gcd(std::move(a), std::move(b)); }
std::pair<ExactInt, ExactInt> divMod(const ExactInt& a, const ExactInt& b) { return ExactInt::divMod(a, b); }
bool fromExactDouble(double value, ExactInt& outNum, std::uint32_t& outPow2Shift) {
    return ExactInt::fromExactDouble(value, outNum, outPow2Shift);
}

bool ExactInt::fromExactDouble(double value, ExactInt& outNum, std::uint32_t& outPow2Shift) {
    outNum = ExactInt{};
    outPow2Shift = 0;
    if (!std::isfinite(value)) return false;
    if (value == 0.0) return true;
    int exponent = 0;
    const double fraction = std::frexp(value, &exponent);
    constexpr int digits = std::numeric_limits<double>::digits;
    const double scaled = std::ldexp(std::abs(fraction), digits);
    const auto mantissa = static_cast<std::uint64_t>(scaled);
    outNum = ExactInt(mantissa);
    if (std::signbit(value)) outNum.neg = true;
    const int shift = digits - exponent;
    if (shift >= 0) {
        outPow2Shift = static_cast<std::uint32_t>(shift);
    } else {
        outNum = outNum.shiftLeftBits(static_cast<std::size_t>(-shift));
    }
    const std::size_t tz = outNum.trailingZeroBits();
    const std::size_t remove = std::min<std::size_t>(tz, outPow2Shift);
    if (remove) { outNum = outNum.shiftRightBits(remove); outPow2Shift -= static_cast<std::uint32_t>(remove); }
    return true;
}

// Correctly rounds the exact rational to binary64 (round-to-nearest, ties-to-even).
double ratioToDouble(const ExactInt& numerator, const ExactInt& denominator) {
    if (denominator.isZero()) {
        if (numerator.isZero()) return std::numeric_limits<double>::quiet_NaN();
        return numerator.neg ? -std::numeric_limits<double>::infinity()
                             : std::numeric_limits<double>::infinity();
    }
    if (numerator.isZero()) return 0.0;
    const bool negative = numerator.neg != denominator.neg;
    const ExactInt n = numerator.abs();
    const ExactInt d = denominator.abs();
    int exponent = static_cast<int>(n.bitWidth()) - static_cast<int>(d.bitWidth());
    if (exponent >= 0) {
        if (n.cmpAbs(d.shiftLeftBits(static_cast<std::size_t>(exponent))) < 0) --exponent;
    } else {
        if (n.shiftLeftBits(static_cast<std::size_t>(-exponent)).cmpAbs(d) < 0) --exponent;
    }

    auto roundedQuotient = [](const ExactInt& scaledN, const ExactInt& scaledD) {
        auto qr = ExactInt::divMod(scaledN, scaledD);
        ExactInt twiceRem = qr.second.shiftLeftBits(1U);
        const int cmp = twiceRem.cmpAbs(scaledD);
        if (cmp > 0 || (cmp == 0 && qr.first.bitAt(0))) qr.first = qr.first + ExactInt(std::uint64_t{1});
        return quotientToU64(qr.first);
    };

    std::uint64_t significand = 0;
    int scale = 0;
    if (exponent >= -1022) {
        if (exponent > 1023) return negative ? -std::numeric_limits<double>::infinity()
                                             : std::numeric_limits<double>::infinity();
        const int shift = 52 - exponent;
        significand = shift >= 0
            ? roundedQuotient(n.shiftLeftBits(static_cast<std::size_t>(shift)), d)
            : roundedQuotient(n, d.shiftLeftBits(static_cast<std::size_t>(-shift)));
        if (significand >= (std::uint64_t{1} << 53U)) {
            significand >>= 1U;
            ++exponent;
            if (exponent > 1023) return negative ? -std::numeric_limits<double>::infinity()
                                                 : std::numeric_limits<double>::infinity();
        }
        scale = exponent - 52;
    } else {
        significand = roundedQuotient(n.shiftLeftBits(1074U), d);
        if (significand == 0) return negative ? -0.0 : 0.0;
        if (significand > (std::uint64_t{1} << 52U)) significand = (std::uint64_t{1} << 52U);
        scale = -1074;
    }
    const double value = std::ldexp(static_cast<double>(significand), scale);
    return negative ? -value : value;
}

ExactPoint3H::ExactPoint3H(ExactInt xValue, ExactInt yValue, ExactInt zValue, ExactInt wValue)
    : x(std::move(xValue)), y(std::move(yValue)), z(std::move(zValue)), w(std::move(wValue)) {
    if (w.isZero()) throw std::invalid_argument("ExactPoint3H requires non-zero homogeneous w");
    reduce();
}

ExactPoint3H ExactPoint3H::fromDouble3(const glm::dvec3& p) {
    ExactInt nums[3]; std::uint32_t shifts[3]{};
    if (!ExactInt::fromExactDouble(p.x, nums[0], shifts[0]) ||
        !ExactInt::fromExactDouble(p.y, nums[1], shifts[1]) ||
        !ExactInt::fromExactDouble(p.z, nums[2], shifts[2]))
        throw std::invalid_argument("ExactPoint3H::fromDouble3 requires finite coordinates");
    const std::uint32_t common = std::max({shifts[0], shifts[1], shifts[2]});
    ExactInt w(std::uint64_t{1}); w = w.shiftLeftBits(common);
    return ExactPoint3H(nums[0].shiftLeftBits(common - shifts[0]),
                        nums[1].shiftLeftBits(common - shifts[1]),
                        nums[2].shiftLeftBits(common - shifts[2]), std::move(w));
}

void ExactPoint3H::reduce() {
    if (w.isZero()) throw std::invalid_argument("ExactPoint3H has zero w");
    if (w.neg) { x.negate(); y.negate(); z.negate(); w.negate(); }
    ExactInt g = ExactInt::gcd(ExactInt::gcd(x.abs(), y.abs()),
                               ExactInt::gcd(z.abs(), w.abs()));
    if (!g.isZero() && g != ExactInt(std::uint64_t{1})) {
        auto divideSigned = [&g](const ExactInt& value) {
            ExactInt q = ExactInt::divMod(value.abs(), g).first;
            if (value.neg) q.neg = !q.isZero();
            return q;
        };
        x = divideSigned(x); y = divideSigned(y); z = divideSigned(z); w = divideSigned(w);
    }
}

glm::dvec3 ExactPoint3H::toDouble3() const {
    if (w.isZero() || w.neg) throw std::logic_error("ExactPoint3H has invalid homogeneous denominator");
    return {ratioToDouble(x, w), ratioToDouble(y, w), ratioToDouble(z, w)};
}

bool samePoint(const ExactPoint3H& a, const ExactPoint3H& b) {
    return a.x * b.w == b.x * a.w && a.y * b.w == b.y * a.w && a.z * b.w == b.z * a.w;
}
int compareCoord(const ExactPoint3H& a, const ExactPoint3H& b, int axis) {
    if (axis < 0 || axis > 2) throw std::out_of_range("coordinate axis must be 0, 1 or 2");
    return (coord(a, axis) * b.w).cmp(coord(b, axis) * a.w);
}
int lexCompare3d(const ExactPoint3H& a, const ExactPoint3H& b) {
    for (int axis = 0; axis < 3; ++axis) { const int c = compareCoord(a, b, axis); if (c) return c; }
    return 0;
}

ExactSign orient2dH(const ExactPoint3H& a, const ExactPoint3H& b,
                    const ExactPoint3H& c, int dropAxis) {
    if (dropAxis < 0 || dropAxis > 2) throw std::out_of_range("dropAxis must be 0, 1 or 2");
    const int u = axisU(dropAxis), v = axisV(dropAxis);
    const ExactInt bu = coord(b, u) * a.w - coord(a, u) * b.w;
    const ExactInt bv = coord(b, v) * a.w - coord(a, v) * b.w;
    const ExactInt cu = coord(c, u) * a.w - coord(a, u) * c.w;
    const ExactInt cv = coord(c, v) * a.w - coord(a, v) * c.w;
    return signOf(bu * cv - bv * cu);
}

ExactSign orient3dH(const ExactPoint3H& a, const ExactPoint3H& b,
                    const ExactPoint3H& c, const ExactPoint3H& d) {
    const ExactInt bx = b.x * a.w - a.x * b.w;
    const ExactInt by = b.y * a.w - a.y * b.w;
    const ExactInt bz = b.z * a.w - a.z * b.w;
    const ExactInt cx = c.x * a.w - a.x * c.w;
    const ExactInt cy = c.y * a.w - a.y * c.w;
    const ExactInt cz = c.z * a.w - a.z * c.w;
    const ExactInt dx = d.x * a.w - a.x * d.w;
    const ExactInt dy = d.y * a.w - a.y * d.w;
    const ExactInt dz = d.z * a.w - a.z * d.w;
    return signOf(determinant3(bx, by, bz, cx, cy, cz, dx, dy, dz));
}

ExactSign pointInTriangle2dH(const ExactPoint3H& p, const ExactPoint3H& a,
                             const ExactPoint3H& b, const ExactPoint3H& c,
                             int dropAxis) {
    const ExactSign winding = orient2dH(a, b, c, dropAxis);
    if (winding == ExactSign::Zero) return ExactSign::Negative;
    const ExactSign s0 = orient2dH(a, b, p, dropAxis);
    const ExactSign s1 = orient2dH(b, c, p, dropAxis);
    const ExactSign s2 = orient2dH(c, a, p, dropAxis);
    const int w = static_cast<int>(winding);
    const int v0 = static_cast<int>(s0) * w;
    const int v1 = static_cast<int>(s1) * w;
    const int v2 = static_cast<int>(s2) * w;
    if (v0 < 0 || v1 < 0 || v2 < 0) return ExactSign::Negative;
    if (v0 == 0 || v1 == 0 || v2 == 0) return ExactSign::Zero;
    return ExactSign::Positive;
}

bool pointOnSegment3dH(const ExactPoint3H& p, const ExactPoint3H& a,
                       const ExactPoint3H& b, bool strictInterior) {
    if (orient2dH(a, b, p, 0) != ExactSign::Zero ||
        orient2dH(a, b, p, 1) != ExactSign::Zero ||
        orient2dH(a, b, p, 2) != ExactSign::Zero) return false;
    if (samePoint(a, b)) return !strictInterior && samePoint(p, a);
    bool inAll = true;
    for (int axis = 0; axis < 3; ++axis) {
        const int loP = compareCoord(p, a, axis);
        const int hiP = compareCoord(p, b, axis);
        const bool inside = (loP >= 0 && hiP <= 0) || (loP <= 0 && hiP >= 0);
        if (!inside) { inAll = false; break; }
        if (strictInterior && (loP == 0 || hiP == 0) && compareCoord(a, b, axis) != 0) return false;
    }
    if (!inAll) return false;
    return !strictInterior || (!samePoint(p, a) && !samePoint(p, b));
}

void ExactPlane::reduce() {
    ExactInt g = ExactInt::gcd(ExactInt::gcd(nx.abs(), ny.abs()),
                               ExactInt::gcd(nz.abs(), d.abs()));
    if (!g.isZero() && g != ExactInt(std::uint64_t{1})) {
        auto divideSigned = [&g](const ExactInt& v) {
            auto q = ExactInt::divMod(v.abs(), g).first;
            if (v.neg) q.neg = !q.isZero();
            return q;
        };
        nx = divideSigned(nx); ny = divideSigned(ny); nz = divideSigned(nz); d = divideSigned(d);
    }
    const ExactInt* first = !nx.isZero() ? &nx : (!ny.isZero() ? &ny : (!nz.isZero() ? &nz : &d));
    if (first->neg) { nx.negate(); ny.negate(); nz.negate(); d.negate(); }
}
bool ExactPlane::operator==(const ExactPlane& rhs) const noexcept {
    return nx == rhs.nx && ny == rhs.ny && nz == rhs.nz && d == rhs.d;
}

ExactPlane planeFromTriangle(const ExactPoint3H& a, const ExactPoint3H& b,
                             const ExactPoint3H& c) {
    const ExactInt bx = b.x * a.w - a.x * b.w;
    const ExactInt by = b.y * a.w - a.y * b.w;
    const ExactInt bz = b.z * a.w - a.z * b.w;
    const ExactInt cx = c.x * a.w - a.x * c.w;
    const ExactInt cy = c.y * a.w - a.y * c.w;
    const ExactInt cz = c.z * a.w - a.z * c.w;
    const ExactInt nx0 = by * cz - bz * cy;
    const ExactInt ny0 = bz * cx - bx * cz;
    const ExactInt nz0 = bx * cy - by * cx;
    if (nx0.isZero() && ny0.isZero() && nz0.isZero())
        throw std::invalid_argument("planeFromTriangle: collinear points");
    ExactPlane plane{nx0 * a.w, ny0 * a.w, nz0 * a.w,
                     -(nx0 * a.x + ny0 * a.y + nz0 * a.z)};
    plane.reduce();
    return plane;
}

bool intersectLinePlaneH(const ExactPoint3H& p0, const ExactPoint3H& p1,
                          const ExactPlane& plane, ExactPoint3H& out) {
    const ExactInt f0 = planeEvalH(p0, plane);
    const ExactInt f1 = planeEvalH(p1, plane);
    if (f0.isZero() && f1.isZero()) return false; // line lies in the plane: no unique point.
    const ExactInt den = f0 * p1.w - f1 * p0.w;
    if (den.isZero()) return false;
    ExactInt x = f0 * p1.x - f1 * p0.x;
    ExactInt y = f0 * p1.y - f1 * p0.y;
    ExactInt z = f0 * p1.z - f1 * p0.z;
    ExactInt w = den;
    if (w.neg) { x.negate(); y.negate(); z.negate(); w.negate(); }
    out = ExactPoint3H(std::move(x), std::move(y), std::move(z), std::move(w));
    return true;
}

bool intersectThreePlanesH(const ExactPlane& p0, const ExactPlane& p1,
                            const ExactPlane& p2, ExactPoint3H& out) {
    const ExactInt det = determinant3(p0.nx, p0.ny, p0.nz,
                                      p1.nx, p1.ny, p1.nz,
                                      p2.nx, p2.ny, p2.nz);
    if (det.isZero()) return false;
    const ExactInt rx = -p0.d, ry = -p1.d, rz = -p2.d;
    ExactInt x = determinant3(rx, p0.ny, p0.nz,
                              ry, p1.ny, p1.nz,
                              rz, p2.ny, p2.nz);
    ExactInt y = determinant3(p0.nx, rx, p0.nz,
                              p1.nx, ry, p1.nz,
                              p2.nx, rz, p2.nz);
    ExactInt z = determinant3(p0.nx, p0.ny, rx,
                              p1.nx, p1.ny, ry,
                              p2.nx, p2.ny, rz);
    ExactInt w = det;
    if (w.neg) { x.negate(); y.negate(); z.negate(); w.negate(); }
    out = ExactPoint3H(std::move(x), std::move(y), std::move(z), std::move(w));
    return true;
}

bool intersectSegments2dOnPlaneH(const ExactPoint3H& a0, const ExactPoint3H& a1,
                                 const ExactPoint3H& b0, const ExactPoint3H& b1,
                                 const ExactPlane& plane, int dropAxis,
                                 ExactPoint3H& out, bool* properOut) {
    if (properOut) *properOut = false;
    if (dropAxis < 0 || dropAxis > 2) return false;
    const int u = axisU(dropAxis), v = axisV(dropAxis);
    // 2D homogeneous line coefficients (A, B, C) = P0 x P1.
    const ExactInt aA = coord(a0, v) * a1.w - a0.w * coord(a1, v);
    const ExactInt aB = a0.w * coord(a1, u) - coord(a0, u) * a1.w;
    const ExactInt aC = coord(a0, u) * coord(a1, v) - coord(a0, v) * coord(a1, u);
    const ExactInt bA = coord(b0, v) * b1.w - b0.w * coord(b1, v);
    const ExactInt bB = b0.w * coord(b1, u) - coord(b0, u) * b1.w;
    const ExactInt bC = coord(b0, u) * coord(b1, v) - coord(b0, v) * coord(b1, u);
    ExactInt U = aB * bC - aC * bB;
    ExactInt V = aC * bA - aA * bC;
    ExactInt W = aA * bB - aB * bA;
    if (W.isZero()) return false;
    if (W.neg) { U.negate(); V.negate(); W.negate(); }
    const ExactInt& nk = dropAxis == 0 ? plane.nx : (dropAxis == 1 ? plane.ny : plane.nz);
    if (nk.isZero()) return false; // Requested projection cannot uniquely lift onto this plane.
    ExactInt xyz[3];
    xyz[u] = U * nk;
    xyz[v] = V * nk;
    const ExactInt nu = u == 0 ? plane.nx : (u == 1 ? plane.ny : plane.nz);
    const ExactInt nv = v == 0 ? plane.nx : (v == 1 ? plane.ny : plane.nz);
    xyz[dropAxis] = -(nu * U + nv * V + plane.d * W);
    ExactInt wh = W * nk;
    if (wh.neg) { for (auto& q : xyz) q.negate(); wh.negate(); }
    out = ExactPoint3H(std::move(xyz[0]), std::move(xyz[1]), std::move(xyz[2]), std::move(wh));

    const bool onA = pointOnSegment3dH(out, a0, a1, false);
    const bool onB = pointOnSegment3dH(out, b0, b1, false);
    if (!onA || !onB) return false;
    if (properOut) *properOut = pointOnSegment3dH(out, a0, a1, true) &&
                                pointOnSegment3dH(out, b0, b1, true);
    return true;
}

int dominantAxis(const ExactPlane& plane) noexcept {
    const ExactInt ax = plane.nx.abs(), ay = plane.ny.abs(), az = plane.nz.abs();
    if (ax >= ay && ax >= az) return 0;
    if (ay >= az) return 1;
    return 2;
}

}  // namespace aether::geometry
