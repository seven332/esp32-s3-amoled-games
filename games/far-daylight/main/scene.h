#pragma once

#include "geom.h"
#include "parallel_executor.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace far_daylight {
inline constexpr int width = 384;
inline constexpr int height = 320;

namespace scene {
inline constexpr int bandHeight = 16;
inline constexpr int bandCount = height / bandHeight;
static_assert(height % bandHeight == 0, "height must be divisible by bandHeight");
static_assert(bandHeight % 16 == 0, "bandHeight must align with space dust tiles");

inline constexpr int heavyFirstBand(int index, int count = bandCount)
{
    return count - 1 - index;
}

inline constexpr int centerOutBand(int index, int count = bandCount)
{
    const int mid = (count - 1) / 2;
    return (index & 1) ? (mid + ((index + 1) >> 1)) : (mid - (index >> 1));
}

inline constexpr float focal = 210;
inline constexpr float pixelAngle = 1.0f / focal;
inline constexpr float nearPlane = 0.25f;
inline constexpr float depthScale = 16000.0f;

struct Rect {
    int left, top, right, bottom;
    bool empty() const { return left >= right || top >= bottom; }
};

inline Rect sphereBounds(Vec center, float radius)
{
    if (radius <= 0.0f || center.z + radius <= nearPlane) return {};
    const float r2 = radius * radius;
    if (dot(center, center) <= r2) return {0, 0, width, height};

    // Exact 4-plane view-frustum rejection catches off-axis spheres even when center.z <= radius.
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    const float rW = radius * (std::sqrt(1.0f + halfW * halfW) + 1e-4f);
    const float rH = radius * (std::sqrt(1.0f + halfH * halfH) + 1e-4f);
    if (center.x + halfW * center.z <= -rW || -center.x + halfW * center.z <= -rW ||
        center.y + halfH * center.z <= -rH || -center.y + halfH * center.z <= -rH) {
        return {};
    }

    // Singularity-free 2D circle-tangent bounds in (x, z) and (-y, z) valid for all center.z > -radius.
    const auto limits = [&](float a, float origin, int end) -> std::array<int, 2> {
        const float d2 = a * a + center.z * center.z;
        if (d2 <= r2) return {0, end};
        const float t = std::sqrt(d2 - r2);
        const float aLo = a * t - center.z * radius;
        const float zLo = center.z * t + a * radius;
        const float aHi = a * t + center.z * radius;
        const float zHi = center.z * t - a * radius;
        const float endF = static_cast<float>(end);
        int lo = 0;
        if (zLo > 0.0f) {
            const float s = origin + focal * (aLo / zLo);
            lo = s <= 0.0f ? 0 : (s >= endF ? end : static_cast<int>(std::floor(s)));
        }
        int hi = end;
        if (zHi > 0.0f) {
            const float s = origin + focal * (aHi / zHi);
            hi = s <= 0.0f ? 0 : (s >= endF ? end : static_cast<int>(std::ceil(s)));
        }
        return {lo, hi};
    };
    const auto x = limits(center.x, width * 0.5f, width);
    const auto y = limits(-center.y, height * 0.5f, height);
    if (x[0] >= x[1] || y[0] >= y[1]) return {};
    return {x[0], y[0], x[1], y[1]};
}

inline Vec rayAt(float x, float y)
{
    return {(x - width * 0.5f) * pixelAngle, (height * 0.5f - y) * pixelAngle, 1.0f};
}

struct Color { int r, g, b; };

inline Color mix(Color a, Color b, int t)
{
    return {a.r+(b.r-a.r)*t/256,a.g+(b.g-a.g)*t/256,a.b+(b.b-a.b)*t/256};
}

inline std::uint16_t packNative(Color c)
{
    const int r = std::clamp(c.r, 0, 255);
    const int g = std::clamp(c.g, 0, 255);
    const int b = std::clamp(c.b, 0, 255);
    return static_cast<std::uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

inline std::uint16_t pixel(Color c)
{
    // Pack RGB565 in big-endian panel byte order for direct and band-export output.
    return __builtin_bswap16(static_cast<std::uint16_t>((c.r>>3)<<11 | (c.g>>2)<<5 | (c.b>>3)));
}

inline std::uint32_t expandRgb565(std::uint16_t native)
{
    return (static_cast<std::uint32_t>(native) | (static_cast<std::uint32_t>(native) << 16)) & 0x07e0f81fu;
}

inline std::uint16_t compactRgb565(std::uint32_t expanded)
{
    expanded &= 0x07e0f81fu;
    return static_cast<std::uint16_t>(expanded | (expanded >> 16));
}

inline constexpr std::uint32_t blendHalfBias = 0x02008010u; // +16 per 5/6/5 channel in 0x07e0f81f layout for >>5 rounding

inline std::uint16_t blendPixelPackedNative(std::uint16_t native, std::uint32_t targetPacked, int weight)
{
    const std::uint32_t src = expandRgb565(native);
    const std::uint32_t blended = (src * static_cast<unsigned>(32 - weight) +
                                   targetPacked * static_cast<unsigned>(weight) + blendHalfBias) >> 5;
    return compactRgb565(blended);
}

inline std::uint16_t blendPixelPacked(std::uint16_t raw, std::uint32_t targetPacked, int weight)
{
    return __builtin_bswap16(blendPixelPackedNative(__builtin_bswap16(raw), targetPacked, weight));
}

inline std::uint16_t blendPixel(std::uint16_t raw, std::uint16_t targetNative, int weight)
{
    return blendPixelPacked(raw, expandRgb565(targetNative), weight);
}

[[gnu::always_inline]] inline std::uint16_t blendNativePrecomputed(std::uint16_t native, unsigned invW,
                                                                   std::uint32_t targetTerm)
{
    const std::uint32_t src = expandRgb565(native);
    return compactRgb565((src * invW + targetTerm) >> 5);
}

struct BandPostOp {
    std::uint32_t blendTargetPacked = 0; // expandRgb565(packNative(color)) when blendWeight > 0
    std::uint16_t crosshairPixel = 0;    // pre-swapped RGB565 panel pixel when crosshairRadius > 0
    std::int16_t crosshairX = 0;
    std::int16_t crosshairY = 0;
    std::uint8_t blendWeight = 0;        // 0 = none, 1..31 = blend in SRAM before swap, >=32 = solid fill
    std::uint8_t crosshairRadius = 0;    // 0 = none, >0 = +/-radius horizontal & vertical crosshair
};

#if defined(__GNUC__) || defined(__clang__)
using U32Alias __attribute__((may_alias)) = std::uint32_t;

// Direct aligned 32-bit word access avoids Xtensa GCC lowering 4-byte std::memcpy into ROM callx8 memcpy.
[[gnu::always_inline]] inline std::uint32_t loadU32Aligned(const void* p)
{
    return *static_cast<const U32Alias*>(__builtin_assume_aligned(p, 4));
}

[[gnu::always_inline]] inline void storeU32Aligned(void* p, std::uint32_t v)
{
    *static_cast<U32Alias*>(__builtin_assume_aligned(p, 4)) = v;
}
#else
using U32Alias = std::uint32_t;

[[gnu::always_inline]] inline std::uint32_t loadU32Aligned(const void* p)
{
    std::uint32_t v;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

[[gnu::always_inline]] inline void storeU32Aligned(void* p, std::uint32_t v)
{
    std::memcpy(p, &v, sizeof(v));
}
#endif

[[gnu::always_inline]] inline void copyBandSwappedImpl(std::uint16_t* dst, const std::uint16_t* src,
                                                       int pixelCount)
{
    if (pixelCount <= 0) return;
    const bool aligned4 =
        ((reinterpret_cast<std::uintptr_t>(dst) | reinterpret_cast<std::uintptr_t>(src)) & 3u) == 0;
    if (aligned4 && (pixelCount & 1) == 0) {
        const int words = pixelCount >> 1;
        for (int i = 0; i < words; ++i) {
            const std::uint32_t w = loadU32Aligned(src + (i << 1));
            storeU32Aligned(dst + (i << 1), ((w & 0x00ff00ffu) << 8) | ((w >> 8) & 0x00ff00ffu));
        }
        return;
    }
    for (int i = 0; i < pixelCount; ++i) {
        dst[i] = __builtin_bswap16(src[i]);
    }
}

[[gnu::always_inline]] inline void copyBandBlendedSwappedImpl(std::uint16_t* dst, const std::uint16_t* src,
                                                              int pixelCount, std::uint32_t targetPacked,
                                                              int weight)
{
    if (pixelCount <= 0) return;
    const unsigned wClamped = static_cast<unsigned>(std::clamp(weight, 0, 32));
    const unsigned invW = 32u - wClamped;
    const std::uint32_t targetTerm = targetPacked * wClamped + blendHalfBias;
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    const bool aligned4 =
        ((reinterpret_cast<std::uintptr_t>(dst) | reinterpret_cast<std::uintptr_t>(src)) & 3u) == 0;
    if (aligned4 && (pixelCount & 1) == 0) {
        const int words = pixelCount >> 1;
        auto blendPairSwapped = [invW, targetTerm](std::uint32_t pairNative) -> std::uint32_t {
            const std::uint16_t b0 =
                blendNativePrecomputed(static_cast<std::uint16_t>(pairNative & 0xffffu), invW, targetTerm);
            const std::uint16_t b1 =
                blendNativePrecomputed(static_cast<std::uint16_t>(pairNative >> 16), invW, targetTerm);
            const std::uint32_t pair = static_cast<std::uint32_t>(b0) | (static_cast<std::uint32_t>(b1) << 16);
            return ((pair & 0x00ff00ffu) << 8) | ((pair >> 8) & 0x00ff00ffu);
        };
        std::uint32_t prevIn = ~loadU32Aligned(src);
        std::uint32_t prevOut = 0;
        for (int i = 0; i < words; ++i) {
            const std::uint32_t cur = loadU32Aligned(src + (i << 1));
            if (cur != prevIn) {
                prevIn = cur;
                prevOut = blendPairSwapped(cur);
            }
            storeU32Aligned(dst + (i << 1), prevOut);
        }
        return;
    }
#endif
    for (int i = 0; i < pixelCount; ++i) {
        dst[i] = __builtin_bswap16(blendNativePrecomputed(src[i], invW, targetTerm));
    }
}

void copyBandSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount);
void copyBandBlendedSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount,
                            std::uint32_t targetPacked, int weight);

// Fill depth==0 pixels in a 4-byte-aligned viewport row using exact SWAR zero-halfword detection.
[[gnu::always_inline]] inline void fillSkyRowSwarImpl(std::uint16_t* row, const std::uint16_t* zRow,
                                                      std::uint16_t sky)
{
    static_assert(width % 2 == 0, "width must be even for 32-bit SWAR sky fill");
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    const std::uint32_t skyPair = static_cast<std::uint32_t>(sky) | (static_cast<std::uint32_t>(sky) << 16);
    for (int i = 0; i < width / 2; ++i) {
        const std::uint32_t zPair = loadU32Aligned(zRow + (i << 1));
        if (zPair == 0u) {
            storeU32Aligned(row + (i << 1), skyPair);
        } else if (((zPair - 0x00010001u) & ~zPair & 0x80008000u) != 0u) {
            if ((zPair & 0xffffu) == 0u) row[i * 2] = sky;
            else row[i * 2 + 1] = sky;
        }
    }
#else
    for (int x = 0; x < width; ++x) {
        if (zRow[x] == 0u) row[x] = sky;
    }
#endif
}

void fillSkyRowNative(std::uint16_t* row, const std::uint16_t* zRow, std::uint16_t sky);

inline void applyCrosshairRange(std::uint16_t* dstBand, int yBegin, int yEnd, const BandPostOp& op)
{
    if (op.crosshairRadius == 0u || yBegin >= yEnd) return;
    const int cx = op.crosshairX;
    const int cy = op.crosshairY;
    const int r = static_cast<int>(op.crosshairRadius);
    if (yEnd <= cy - r || yBegin > cy + r) return;
    const std::uint16_t px = op.crosshairPixel;
    if (cy >= yBegin && cy < yEnd) {
        const int x0 = std::max(0, cx - r);
        const int x1 = std::min(width - 1, cx + r);
        if (x0 <= x1) {
            auto* const row = dstBand + (cy - yBegin) * width;
            for (int x = x0; x <= x1; ++x) row[x] = px;
        }
    }
    if (static_cast<unsigned>(cx) < static_cast<unsigned>(width)) {
        const int vy0 = std::max(yBegin, cy - r);
        const int vy1 = std::min(yEnd - 1, cy + r);
        for (int y = vy0; y <= vy1; ++y) {
            dstBand[(y - yBegin) * width + cx] = px;
        }
    }
}

inline void exportBand(std::uint16_t* dstBand, const std::uint16_t* srcBand,
                       int yBegin, int rows, const BandPostOp& op)
{
    if (rows <= 0) return;
    const int pixelCount = width * rows;
    if (op.blendWeight == 0u) {
        copyBandSwapped(dstBand, srcBand, pixelCount);
    } else if (op.blendWeight < 32u) {
        copyBandBlendedSwapped(dstBand, srcBand, pixelCount, op.blendTargetPacked, op.blendWeight);
    } else {
        std::fill_n(dstBand, pixelCount, __builtin_bswap16(compactRgb565(op.blendTargetPacked)));
    }
    if (op.crosshairRadius > 0u) {
        applyCrosshairRange(dstBand, yBegin, yBegin + rows, op);
    }
}

inline void applySwappedBlend(std::uint16_t* dstBand, int pixelCount,
                              std::uint32_t targetPacked, std::uint8_t weight)
{
    if (pixelCount <= 0 || weight == 0u) return;
    if (weight >= 32u) {
        std::fill_n(dstBand, pixelCount, __builtin_bswap16(compactRgb565(targetPacked)));
        return;
    }
    const unsigned invW = 32u - static_cast<unsigned>(weight);
    const std::uint32_t targetTerm = targetPacked * static_cast<unsigned>(weight) + blendHalfBias;
    for (int i = 0; i < pixelCount; ++i) {
        dstBand[i] = __builtin_bswap16(
            blendNativePrecomputed(__builtin_bswap16(dstBand[i]), invW, targetTerm));
    }
}

inline void applySwappedPostOp(std::uint16_t* dstBand, int yBegin, int rows, const BandPostOp& op)
{
    if (rows <= 0) return;
    if (op.blendWeight > 0u) {
        applySwappedBlend(dstBand, width * rows, op.blendTargetPacked, op.blendWeight);
    }
    if (op.crosshairRadius > 0u) {
        applyCrosshairRange(dstBand, yBegin, yBegin + rows, op);
    }
}

struct Point { int x, y; float depth; };
struct Camera {
    SectorPos position;
    Vec forward, side, up;

    Vec toView(Vec offset) const
    {
        return {dot(offset,side),dot(offset,up),dot(offset,forward)};
    }

    Point project(SectorPos p) const
    {
        const Vec v=toView(p-position);
        if (v.z < 0.15f) return {0,0,-1};
        return {width/2+static_cast<int>(std::clamp(v.x*focal/v.z,-5000.0f,5000.0f)),
                height/2-static_cast<int>(std::clamp(v.y*focal/v.z,-5000.0f,5000.0f)),v.z};
    }
};

struct RasterVertex { float x, y, z; Color color; };
struct LitVertex { Vec position; RasterVertex screen; unsigned clip; };
}
}
