#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace far_daylight {

struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec operator*(float s) const { return {x * s, y * s, z * s}; }
};

inline float dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(Vec a, Vec b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float magnitude(Vec v) { return std::sqrt(dot(v, v)); }

inline float invSqrt(float x)
{
#if defined(__GNUC__) || defined(__clang__)
    std::uint32_t bits = __builtin_bit_cast(std::uint32_t, x);
    bits = 0x5f375a86u - (bits >> 1);
    float y = __builtin_bit_cast(float, bits);
#else
    std::uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    bits = 0x5f375a86u - (bits >> 1);
    float y;
    std::memcpy(&y, &bits, sizeof(y));
#endif
    const float halfX = 0.5f * x;
    y = y * (1.5f - halfX * y * y);
    y = y * (1.5f - halfX * y * y);
    return y;
}

// Two Newton-Raphson iterations give ~23-bit positive reciprocal without software __divsf3 on Xtensa LX7.
inline float fastRecipPos(float x)
{
#if defined(__GNUC__) || defined(__clang__)
    std::uint32_t bits = __builtin_bit_cast(std::uint32_t, x);
    bits = 0x7ef311c2u - bits;
    float y = __builtin_bit_cast(float, bits);
#else
    std::uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    bits = 0x7ef311c2u - bits;
    float y;
    std::memcpy(&y, &bits, sizeof(y));
#endif
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    return y;
}

// Signed positive/negative reciprocal using two Newton-Raphson iterations without software __divsf3.
inline float fastRecipSigned(float x)
{
    return x >= 0.0f ? fastRecipPos(x) : -fastRecipPos(-x);
}

inline Vec unit(Vec v, Vec fallback = {0, 1, 0})
{
    const float lenSq = dot(v, v);
    return lenSq > 1e-8f ? v * invSqrt(lenSq) : fallback;
}

// Right-handed rotation around local +Y (cosSpin = cos(spinAngle), sinSpin = sin(spinAngle)).
inline Vec rotateY(Vec v, float c, float s)
{
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

inline Vec bodyToWorld(Vec v, float cosSpin, float sinSpin)
{
    return rotateY(v, cosSpin, sinSpin);
}

inline Vec worldToBody(Vec v, float cosSpin, float sinSpin)
{
    return {v.x * cosSpin - v.z * sinSpin, v.y, v.x * sinSpin + v.z * cosSpin};
}

inline constexpr float sectorSize = 32768.0f;
inline constexpr float halfSector = 16384.0f;

struct SectorCoord {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const SectorCoord& b) const { return x == b.x && y == b.y && z == b.z; }
    bool operator!=(const SectorCoord& b) const { return !(*this == b); }
};

struct SectorPos {
    SectorCoord sector{};
    Vec local{};
};

// Cold sector-boundary wrap outlined so callers (e.g. Survey::updateWorldMotion) do not inline FP64 floor().
[[gnu::noinline]] inline void advanceSectorAxisSlow(std::int64_t& sector, float& local, double sum)
{
    const double shifted = std::floor((sum + static_cast<double>(halfSector)) /
                                      static_cast<double>(sectorSize));
    constexpr double maxStep = 9223372036854774784.0; // Largest double strictly below 2^63.
    if (!std::isfinite(shifted) || shifted > maxStep || shifted < -maxStep) {
        local = static_cast<float>(sum);
        return;
    }
    const std::int64_t step = static_cast<std::int64_t>(shifted);
    sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) +
                                       static_cast<std::uint64_t>(step));
    sum -= shifted * static_cast<double>(sectorSize);
    local = static_cast<float>(sum);
    if (local >= halfSector) {
        sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) + 1ull);
        local -= sectorSize;
    } else if (local < -halfSector) {
        sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) - 1ull);
        local += sectorSize;
    }
}

inline void advanceSectorAxis(std::int64_t& sector, float& local, float delta)
{
    if (!std::isfinite(local) || !std::isfinite(delta)) {
        local += delta;
        return;
    }
    const double sum = static_cast<double>(local) + static_cast<double>(delta);
    if (sum >= -static_cast<double>(halfSector) && sum < static_cast<double>(halfSector)) {
        local = static_cast<float>(sum);
        if (local >= halfSector) {
            sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) + 1ull);
            local -= sectorSize;
        }
        return;
    }
    advanceSectorAxisSlow(sector, local, sum);
}

inline SectorPos normalize(SectorPos p)
{
    advanceSectorAxis(p.sector.x, p.local.x, 0.0f);
    advanceSectorAxis(p.sector.y, p.local.y, 0.0f);
    advanceSectorAxis(p.sector.z, p.local.z, 0.0f);
    return p;
}

inline SectorPos advancePos(SectorPos base, Vec delta)
{
    advanceSectorAxis(base.sector.x, base.local.x, delta.x);
    advanceSectorAxis(base.sector.y, base.local.y, delta.y);
    advanceSectorAxis(base.sector.z, base.local.z, delta.z);
    return base;
}

inline float offsetAxis(std::int64_t sa, float la, std::int64_t sb, float lb)
{
    if (sa == sb) return la - lb;
    constexpr std::uint64_t maxDiff = 1000000000ull;
    const std::int64_t ds = (sa >= sb)
        ? static_cast<std::int64_t>(std::min<std::uint64_t>(
              static_cast<std::uint64_t>(sa) - static_cast<std::uint64_t>(sb), maxDiff))
        : -static_cast<std::int64_t>(std::min<std::uint64_t>(
              static_cast<std::uint64_t>(sb) - static_cast<std::uint64_t>(sa), maxDiff));
    // Adjacent-sector fast path covers the entire 3x3x3 active streaming window without software FP64.
    // Splitting +/-32768 into two halfSector terms keeps near-seam offsets exact via Sterbenz's lemma.
    if (ds == 1 && std::abs(la) <= halfSector && std::abs(lb) <= halfSector) {
        return (la + halfSector) + (halfSector - lb);
    }
    if (ds == -1 && std::abs(la) <= halfSector && std::abs(lb) <= halfSector) {
        return (la - halfSector) - (halfSector + lb);
    }
    return static_cast<float>(static_cast<double>(ds) * static_cast<double>(sectorSize) +
                              (static_cast<double>(la) - static_cast<double>(lb)));
}

inline Vec offset(const SectorPos& a, const SectorPos& b)
{
    return {
        offsetAxis(a.sector.x, a.local.x, b.sector.x, b.local.x),
        offsetAxis(a.sector.y, a.local.y, b.sector.y, b.local.y),
        offsetAxis(a.sector.z, a.local.z, b.sector.z, b.local.z),
    };
}

inline Vec operator-(const SectorPos& a, const SectorPos& b) { return offset(a, b); }
inline SectorPos operator+(const SectorPos& a, Vec delta) { return advancePos(a, delta); }
inline SectorPos operator-(const SectorPos& a, Vec delta) { return advancePos(a, delta * -1.0f); }

namespace detail {
inline int geomFloorInt(float x)
{
    const int i = static_cast<int>(x);
    return i - (x < static_cast<float>(i) ? 1 : 0);
}

inline std::uint64_t doubleBits(double x)
{
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_bit_cast(std::uint64_t, x);
#else
    std::uint64_t b;
    std::memcpy(&b, &x, sizeof(b));
    return b;
#endif
}

inline std::uint32_t floatBits(float x)
{
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_bit_cast(std::uint32_t, x);
#else
    std::uint32_t b;
    std::memcpy(&b, &x, sizeof(b));
    return b;
#endif
}
} // namespace detail

// Cold FP64 fallback used only for NaN/Inf/subnormal inputs.
[[gnu::noinline]] inline float wrapAngleRadSlow(double clock, float rate, float offset)
{
    constexpr float twoPiF = 6.28318531f;
    constexpr double twoPiD = 6.28318530717958647692;
    double raw = std::fmod(static_cast<double>(offset) + clock * static_cast<double>(rate), twoPiD);
    if (raw < 0.0) raw += twoPiD;
    const float f = static_cast<float>(raw);
    return f >= twoPiF ? 0.0f : f;
}

// Exact bit-level reduction of (clock * rate + offset) into [0, 2*pi) without software FP64 or floorf calls.
// Uses exact 77-bit (mC * mR) x 64-bit 1/(2*pi) in Q66 (0xa2f9836e4e44152a) across all normal finite clocks.
[[gnu::noinline]] inline float wrapAngleRad(double clock, float rate, float offset = 0.0f)
{
    constexpr float twoPiF = 6.28318531f;
    constexpr float invTwoPiF = 1.0f / twoPiF;
    const std::uint64_t cb = detail::doubleBits(clock);
    const std::uint32_t rb = detail::floatBits(rate);
    const unsigned cExp = static_cast<unsigned>((cb >> 52) & 0x7ffu);
    const unsigned rExp = static_cast<unsigned>((rb >> 23) & 0xffu);
    if (cExp == 0x7ffu || rExp == 0xffu) {
        return wrapAngleRadSlow(clock, rate, offset);
    }
    float prodTurns = 0.0f;
    if ((cb << 1) != 0 && (rb << 1) != 0) {
        if (cExp == 0u || rExp == 0u) {
            return wrapAngleRadSlow(clock, rate, offset);
        }
        const std::uint64_t mC = (cb & 0x000fffffffffffffull) | 0x0010000000000000ull; // 53 bits
        const std::uint32_t mR = (rb & 0x007fffffu) | 0x00800000u;                     // 24 bits
        const int fracBits = 141 - (static_cast<int>(cExp) - 1023) - (static_cast<int>(rExp) - 127);
        // 64-bit Q66 1/(2*pi) stays within ~2^-23 turns up to |clock * rate| < 2^44 (~1.76e13, >550k years at 1 rad/s).
        if (fracBits <= 97) return wrapAngleRadSlow(clock, rate, offset);
        if (fracBits < 173) {
            const std::uint64_t mLo = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mC)) * mR;
            const std::uint64_t mHi = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mC >> 32)) * mR +
                                      (mLo >> 32);
            const std::uint32_t p0 = static_cast<std::uint32_t>(mLo);
            const std::uint32_t p1 = static_cast<std::uint32_t>(mHi);
            const std::uint32_t p2 = static_cast<std::uint32_t>(mHi >> 32);
            // round(2^66 / (2*pi)) = 0xa2f9836e4e44152a (~0.015 ULP at 64 bits).
            constexpr std::uint32_t kLo = 0x4e44152au;
            constexpr std::uint32_t kHi = 0xa2f9836eu;
            const std::uint64_t t0 = static_cast<std::uint64_t>(p0) * kLo;
            const std::uint32_t w0 = static_cast<std::uint32_t>(t0);
            const std::uint64_t t1a = static_cast<std::uint64_t>(p0) * kHi;
            const std::uint64_t t1b = static_cast<std::uint64_t>(p1) * kLo;
            const std::uint64_t s1 = (t0 >> 32) + static_cast<std::uint32_t>(t1a) + static_cast<std::uint32_t>(t1b);
            const std::uint32_t w1 = static_cast<std::uint32_t>(s1);
            const std::uint64_t t2a = static_cast<std::uint64_t>(p1) * kHi;
            const std::uint64_t t2b = static_cast<std::uint64_t>(p2) * kLo;
            const std::uint64_t s2 = (s1 >> 32) + (t1a >> 32) + (t1b >> 32) +
                                     static_cast<std::uint32_t>(t2a) + static_cast<std::uint32_t>(t2b);
            const std::uint32_t w2 = static_cast<std::uint32_t>(s2);
            const std::uint64_t t3 = static_cast<std::uint64_t>(p2) * kHi;
            const std::uint64_t s3 = (s2 >> 32) + (t2a >> 32) + (t2b >> 32) + t3;
            const std::uint32_t w3 = static_cast<std::uint32_t>(s3);
            const std::uint32_t w4 = static_cast<std::uint32_t>(s3 >> 32);
            const std::uint32_t limbs[5]{w0, w1, w2, w3, w4};
            std::uint32_t frac32 = 0u;
            const int hiBit = fracBits - 1;
            const int hiLimb = hiBit >> 5;
            const int hiOff = hiBit & 31;
            if (hiLimb < 5) {
                if (hiOff == 31) {
                    frac32 = limbs[hiLimb];
                } else {
                    frac32 = limbs[hiLimb] << (31 - hiOff);
                    if (hiLimb > 0) frac32 |= limbs[hiLimb - 1] >> (hiOff + 1);
                }
            } else if (hiLimb == 5 && hiOff < 31) {
                frac32 = limbs[4] >> (hiOff + 1);
            }
            const bool neg = (((cb >> 63) ^ (rb >> 31)) & 1u) != 0;
            if (neg && frac32 != 0u) frac32 = 0u - frac32;
            prodTurns = static_cast<float>(frac32) * (1.0f / 4294967296.0f);
        }
    }
    float u = prodTurns + offset * invTwoPiF;
    if (std::abs(u) < 8388608.0f) {
        u -= static_cast<float>(detail::geomFloorInt(u));
    } else {
        return wrapAngleRadSlow(clock, rate, offset);
    }
    if (u < 0.0f) u += 1.0f;
    else if (u >= 1.0f) u -= 1.0f;
    const float rad = (u == 0.0f) ? 0.0f : (u * twoPiF);
    return rad >= twoPiF ? 0.0f : rad;
}

// Cold FP64 fallback used only for NaN/Inf/subnormal inputs.
[[gnu::noinline]] inline float wrapUnitPhaseSlow(double clock, float rate, float offset)
{
    double u = std::fmod(clock * static_cast<double>(rate) + static_cast<double>(offset), 1.0);
    if (u < 0.0) u += 1.0;
    const float f = static_cast<float>(u);
    return f >= 1.0f ? 0.0f : f;
}

// Exact bit-level reduction of (clock * rate + offset) into [0, 1) without software FP64 or floorf calls.
[[gnu::noinline]] inline float wrapUnitPhase(double clock, float rate, float offset = 0.0f)
{
    const std::uint64_t cb = detail::doubleBits(clock);
    const std::uint32_t rb = detail::floatBits(rate);
    const unsigned cExp = static_cast<unsigned>((cb >> 52) & 0x7ffu);
    const unsigned rExp = static_cast<unsigned>((rb >> 23) & 0xffu);
    if (cExp == 0x7ffu || rExp == 0xffu) {
        return wrapUnitPhaseSlow(clock, rate, offset);
    }
    float prodFrac = 0.0f;
    if ((cb << 1) != 0 && (rb << 1) != 0) {
        if (cExp == 0u || rExp == 0u) {
            return wrapUnitPhaseSlow(clock, rate, offset);
        }
        const std::uint64_t mC = (cb & 0x000fffffffffffffull) | 0x0010000000000000ull; // 53 bits
        const std::uint32_t mR = (rb & 0x007fffffu) | 0x00800000u;                     // 24 bits
        const int fracBits = 75 - (static_cast<int>(cExp) - 1023) - (static_cast<int>(rExp) - 127);
        if (fracBits > 0 && fracBits < 109) {
            const std::uint64_t pLo = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mC)) * mR;
            const std::uint64_t pHi = static_cast<std::uint64_t>(static_cast<std::uint32_t>(mC >> 32)) * mR +
                                      (pLo >> 32);
            const std::uint32_t lo32 = static_cast<std::uint32_t>(pLo);
            std::uint32_t frac32 = 0u;
            if (fracBits <= 32) {
                frac32 = lo32 << (32 - fracBits);
            } else if (fracBits < 64) {
                const int sh = fracBits - 32;
                frac32 = static_cast<std::uint32_t>((pHi << (32 - sh)) | (lo32 >> sh));
            } else {
                const int sh = fracBits - 64;
                frac32 = (sh < 45) ? static_cast<std::uint32_t>(pHi >> sh) : 0u;
            }
            const bool neg = (((cb >> 63) ^ (rb >> 31)) & 1u) != 0;
            if (neg && frac32 != 0u) frac32 = 0u - frac32;
            prodFrac = static_cast<float>(frac32) * (1.0f / 4294967296.0f);
        }
    }
    float u = prodFrac + offset;
    if (std::abs(u) < 8388608.0f) {
        u -= static_cast<float>(detail::geomFloorInt(u));
    } else {
        return wrapUnitPhaseSlow(clock, rate, offset);
    }
    if (u < 0.0f) u += 1.0f;
    else if (u >= 1.0f) u -= 1.0f;
    if (u == 0.0f || u >= 1.0f) return 0.0f;
    return u;
}

} // namespace far_daylight
