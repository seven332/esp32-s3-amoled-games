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

inline void advanceSectorAxis(std::int64_t& sector, float& local, float delta)
{
    if (!std::isfinite(local) || !std::isfinite(delta)) {
        local += delta;
        return;
    }
    double sum = static_cast<double>(local) + static_cast<double>(delta);
    if (sum >= -static_cast<double>(halfSector) && sum < static_cast<double>(halfSector)) {
        local = static_cast<float>(sum);
        if (local >= halfSector) {
            sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) + 1ull);
            local -= sectorSize;
        }
        return;
    }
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

// Range-reduce (clock * rate + offset) into [0, 2*pi) using hardware FP32 for normal
// gameplay clocks (< 4096 s) and out-of-line software FP64 fmod for negative or long-session clocks.
[[gnu::noinline]] inline float wrapAngleRadSlow(double clock, float rate, float offset)
{
    constexpr float twoPiF = 6.28318531f;
    constexpr double twoPiD = 6.28318530717958647692;
    double raw = std::fmod(static_cast<double>(offset) + clock * static_cast<double>(rate), twoPiD);
    if (raw < 0.0) raw += twoPiD;
    const float f = static_cast<float>(raw);
    return f >= twoPiF ? 0.0f : f;
}

inline float wrapAngleRad(double clock, float rate, float offset = 0.0f)
{
    constexpr float twoPiF = 6.28318531f;
    constexpr float invTwoPiF = 1.0f / twoPiF;
    if (clock >= 0.0 && clock < 4096.0) {
        const float total = static_cast<float>(clock) * rate + offset;
        float raw = total - std::floor(total * invTwoPiF) * twoPiF;
        if (raw < 0.0f) raw += twoPiF;
        else if (raw >= twoPiF) raw -= twoPiF;
        return raw >= twoPiF ? 0.0f : raw;
    }
    return wrapAngleRadSlow(clock, rate, offset);
}

// Range-reduce (clock * rate + offset) into [0, 1) with the same FP32 fast path / out-of-line FP64 fallback.
[[gnu::noinline]] inline float wrapUnitPhaseSlow(double clock, float rate, float offset)
{
    double u = std::fmod(clock * static_cast<double>(rate) + static_cast<double>(offset), 1.0);
    if (u < 0.0) u += 1.0;
    const float f = static_cast<float>(u);
    return f >= 1.0f ? 0.0f : f;
}

inline float wrapUnitPhase(double clock, float rate, float offset = 0.0f)
{
    if (clock >= 0.0 && clock < 4096.0) {
        const float total = static_cast<float>(clock) * rate + offset;
        float u = total - std::floor(total);
        if (u < 0.0f) u += 1.0f;
        else if (u >= 1.0f) u -= 1.0f;
        return u >= 1.0f ? 0.0f : u;
    }
    return wrapUnitPhaseSlow(clock, rate, offset);
}

} // namespace far_daylight
