#pragma once

#include "scene.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace far_daylight::scene {

inline constexpr unsigned behind = 16;

#if defined(__GNUC__) || defined(__clang__)
inline bool unlikelyBranch(bool cond) { return __builtin_expect(cond, 0) != 0; }
#else
inline bool unlikelyBranch(bool cond) { return cond; }
#endif

inline int ceilInt(float x)
{
    const int i = static_cast<int>(x);
    return i + (x > static_cast<float>(i) ? 1 : 0);
}

inline int floorInt(float x)
{
    const int i = static_cast<int>(x);
    return i - (x < static_cast<float>(i) ? 1 : 0);
}

inline int roundInt(float x)
{
    return static_cast<int>(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

inline RasterVertex rasterVertex(Vec v, Color color)
{
    const float inv = 1.0f / v.z;
    return {width * 0.5f + v.x * focal * inv, height * 0.5f - v.y * focal * inv, depthScale * inv, color};
}

inline void projectInto(LitVertex& out, Vec v, Color color)
{
    out.position = v;
    out.screen.color = color;
    if (v.z < nearPlane) {
        constexpr float halfWidth = width * 0.5f / focal, halfHeight = height * 0.5f / focal;
        out.screen.x = 0;
        out.screen.y = 0;
        out.screen.z = 0;
        out.clip = behind | (v.x < -halfWidth * v.z ? 1u : 0u) | (v.x > halfWidth * v.z ? 2u : 0u) |
                   (v.y > halfHeight * v.z ? 4u : 0u) | (v.y < -halfHeight * v.z ? 8u : 0u);
        return;
    }
    const float inv = 1.0f / v.z;
    out.screen.x = width * 0.5f + v.x * focal * inv;
    out.screen.y = height * 0.5f - v.y * focal * inv;
    out.screen.z = depthScale * inv;
    out.clip = (out.screen.x < 0 ? 1u : 0u) | (out.screen.x > width ? 2u : 0u) |
               (out.screen.y < 0 ? 4u : 0u) | (out.screen.y > height ? 8u : 0u);
}

inline LitVertex project(Vec v, Color color)
{
    LitVertex out;
    projectInto(out, v, color);
    return out;
}

inline std::uint16_t darkenPixelNative(std::uint16_t native, int keep)
{
    const std::uint32_t src = expandRgb565(native);
    const std::uint32_t darkened = (src * static_cast<unsigned>(keep)) >> 5;
    return compactRgb565(darkened);
}

inline std::uint16_t darkenPixel(std::uint16_t raw, int keep)
{
    return __builtin_bswap16(darkenPixelNative(__builtin_bswap16(raw), keep));
}

inline std::uint16_t packGouraudNative(std::uint32_t rb, unsigned g)
{
    return static_cast<std::uint16_t>(
        ((rb >> 27) << 11) |
        ((g >> 18) << 5) |
        ((rb >> 11) & 0x1fu));
}

inline std::uint16_t packGouraudSwapped(std::uint32_t rb, unsigned g)
{
    return __builtin_bswap16(packGouraudNative(rb, g));
}

struct CompactVertex {
    float x, y, z;
    std::uint8_t r, g, b, pad;
};

struct QueuedTri {
    CompactVertex a, b, c;
    std::uint16_t payload; // native RGB565 for flat, keep for shadow
    std::uint8_t kind;     // 0 = gouraud fallback, 1 = flat, 2 = shadow
    std::uint8_t pad;
};

struct PreparedGouraudFast {
    std::int16_t yA, yB, yC;
    std::uint8_t flags; // bit0 = longOnLeft, bit1 = top half valid, bit2 = bottom half valid
    std::uint8_t pad;
    int longXFixedA, longDxFixed;
    int dz, dr16, dg, db16;
    std::uint32_t drb;
    int shortX0, shortDx0;
    int shortX1, shortDx1;
    int zL0, dzL0, rL0, drL0, gL0, dgL0, bL0, dbL0;
    int zL1, dzL1, rL1, drL1, gL1, dgL1, bL1, dbL1;
};
static_assert(sizeof(PreparedGouraudFast) == 116, "PreparedGouraudFast must stay compact for PSRAM cache fit");

inline bool prepareGouraudFast(const CompactVertex& va, const CompactVertex& vb, const CompactVertex& vc,
                               PreparedGouraudFast& out)
{
    if (vc.y - va.y < 0.001f || vc.y <= 0.5f || va.y > height - 0.5f) return false;
    if (std::max({va.x, vb.x, vc.x}) <= 0.5f || std::min({va.x, vb.x, vc.x}) > width - 0.5f) return false;
    const float invY = 1.0f / (vc.y - va.y);
    const float longDx = (vc.x - va.x) * invY;
    const float across = vb.x - (va.x + longDx * (vb.y - va.y));
    if (std::abs(across) < 0.001f) return false;
    const bool longOnLeft = across > 0.0f;
    const float invX = 1.0f / across;
    const float zDy = (vc.z - va.z) * invY;
    const float zDx = (vb.z - va.z - zDy * (vb.y - va.y)) * invX;
    constexpr float zUnit = 8192.0f;
    constexpr float xUnit = 16384.0f;
    constexpr float rbUnit = 256.0f;
    constexpr float cUnit = 65536.0f;
    const int yA = std::clamp(ceilInt(std::clamp(va.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
    const int yB = std::clamp(ceilInt(std::clamp(vb.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
    const int yC = std::clamp(ceilInt(std::clamp(vc.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
    const float longXA = va.x + longDx * (yA + 0.5f - va.y);
    if (std::abs(longXA) >= 60000.0f || std::abs(longDx) >= 60000.0f) return false;

    const int ar = va.r, ag = va.g, ab = va.b;
    const int br = vb.r, bg = vb.g, bb = vb.b;
    const int cr = vc.r, cg = vc.g, cb = vc.b;
    const float rDy = (cr - ar) * invY;
    const float rDx = (br - ar - rDy * (vb.y - va.y)) * invX;
    const float gDy = (cg - ag) * invY;
    const float gDx = (bg - ag - gDy * (vb.y - va.y)) * invX;
    const float bDy = (cb - ab) * invY;
    const float bDx = (bb - ab - bDy * (vb.y - va.y)) * invX;
    const int rMin = std::min({ar, br, cr}), rMax = std::max({ar, br, cr});
    const int gMin = std::min({ag, bg, cg}), gMax = std::max({ag, bg, cg});
    const int bMin = std::min({ab, bb, cb}), bMax = std::max({ab, bb, cb});
    const float zMin = std::min({va.z, vb.z, vc.z});
    const float zMax = std::max({va.z, vb.z, vc.z});
    const float zMargin = 0.025f * std::abs(zDx) + 0.5f;
    const float maxCoord = std::max({std::abs(va.x), std::abs(vb.x), std::abs(vc.x),
                                     std::abs(va.y), std::abs(vb.y), std::abs(vc.y)});
    if (!(maxCoord <= 8192.0f &&
          rMin >= 2 && rMax <= 253 &&
          gMin >= 2 && gMax <= 253 &&
          bMin >= 2 && bMax <= 253 &&
          std::abs(rDx) <= 48.0f && std::abs(gDx) <= 48.0f && std::abs(bDx) <= 48.0f &&
          std::abs(zDx) < 64000.0f &&
          zMin >= zMargin && zMax <= 65534.0f - zMargin)) {
        return false;
    }

    out.yA = static_cast<std::int16_t>(yA);
    out.yB = static_cast<std::int16_t>(yB);
    out.yC = static_cast<std::int16_t>(yC);
    out.flags = longOnLeft ? 1u : 0u;
    out.pad = 0;
    out.longXFixedA = roundInt(longXA * xUnit);
    out.longDxFixed = roundInt(longDx * xUnit);
    out.dz = static_cast<int>(zDx * zUnit);
    const int dr8 = roundInt(rDx * rbUnit);
    const int db8 = roundInt(bDx * rbUnit);
    out.dr16 = roundInt(rDx * cUnit);
    out.dg = static_cast<int>(gDx * cUnit);
    out.db16 = roundInt(bDx * cUnit);
    out.drb = (static_cast<std::uint32_t>(dr8) << 16) + static_cast<std::uint32_t>(db8);

    for (int half = 0; half < 2; ++half) {
        const CompactVertex& first = half == 0 ? va : vb;
        const CompactVertex& last = half == 0 ? vb : vc;
        const int yFirst = half == 0 ? yA : yB;
        const int yLast = half == 0 ? yB : yC;
        if (yFirst >= yLast || last.y - first.y < 0.0001f) continue;
        const float invShortY = 1.0f / (last.y - first.y);
        const float shortDx = (last.x - first.x) * invShortY;
        const float dyFirstA = yFirst + 0.5f - va.y;
        const float dyFirstS = yFirst + 0.5f - first.y;
        const float longXFirst = va.x + longDx * dyFirstA;
        const float shortXFirst = first.x + shortDx * dyFirstS;
        const float zDyL = longOnLeft ? zDy : (last.z - first.z) * invShortY;
        const float zLFirst = longOnLeft ? (va.z + zDy * dyFirstA) : (first.z + zDyL * dyFirstS);
        const int fr = first.r, fg = first.g, fb = first.b;
        const int lr = last.r, lg = last.g, lb = last.b;
        const float rDyL = longOnLeft ? rDy : (lr - fr) * invShortY;
        const float gDyL = longOnLeft ? gDy : (lg - fg) * invShortY;
        const float bDyL = longOnLeft ? bDy : (lb - fb) * invShortY;
        const float rLFirst = longOnLeft ? (ar + rDy * dyFirstA) : (fr + rDyL * dyFirstS);
        const float gLFirst = longOnLeft ? (ag + gDy * dyFirstA) : (fg + gDyL * dyFirstS);
        const float bLFirst = longOnLeft ? (ab + bDy * dyFirstA) : (fb + bDyL * dyFirstS);
        const float fullSpanRows = static_cast<float>(yLast - yFirst - 1);
        const float longXLast = longXFirst + longDx * fullSpanRows;
        const float shortXLast = shortXFirst + shortDx * fullSpanRows;
        const float zLLast = zLFirst + zDyL * fullSpanRows;
        const float rLLast = rLFirst + rDyL * fullSpanRows;
        const float gLLast = gLFirst + gDyL * fullSpanRows;
        const float bLLast = bLFirst + bDyL * fullSpanRows;
        if (!(std::abs(longXFirst) < 60000.0f && std::abs(longXLast) < 60000.0f &&
              std::abs(shortXFirst) < 60000.0f && std::abs(shortXLast) < 60000.0f &&
              std::abs(shortDx) < 60000.0f &&
              zLFirst >= 0.0f && zLFirst <= 65535.0f && zLLast >= 0.0f && zLLast <= 65535.0f &&
              std::abs(zDyL) < 64000.0f &&
              std::abs(rLFirst) < 8192.0f && std::abs(rLLast) < 8192.0f &&
              std::abs(gLFirst) < 8192.0f && std::abs(gLLast) < 8192.0f &&
              std::abs(bLFirst) < 8192.0f && std::abs(bLLast) < 8192.0f &&
              std::abs(rDyL) <= 4096.0f && std::abs(gDyL) <= 4096.0f && std::abs(bDyL) <= 4096.0f)) {
            return false;
        }
        out.flags = static_cast<std::uint8_t>(out.flags | (half == 0 ? 2u : 4u));
        if (half == 0) {
            out.shortX0 = roundInt(shortXFirst * xUnit);
            out.shortDx0 = roundInt(shortDx * xUnit);
            out.zL0 = roundInt(zLFirst * zUnit);
            out.dzL0 = roundInt(zDyL * zUnit);
            out.rL0 = roundInt(rLFirst * cUnit);
            out.drL0 = roundInt(rDyL * cUnit);
            out.gL0 = roundInt(gLFirst * cUnit);
            out.dgL0 = roundInt(gDyL * cUnit);
            out.bL0 = roundInt(bLFirst * cUnit);
            out.dbL0 = roundInt(bDyL * cUnit);
        } else {
            out.shortX1 = roundInt(shortXFirst * xUnit);
            out.shortDx1 = roundInt(shortDx * xUnit);
            out.zL1 = roundInt(zLFirst * zUnit);
            out.dzL1 = roundInt(zDyL * zUnit);
            out.rL1 = roundInt(rLFirst * cUnit);
            out.drL1 = roundInt(rDyL * cUnit);
            out.gL1 = roundInt(gLFirst * cUnit);
            out.dgL1 = roundInt(gDyL * cUnit);
            out.bL1 = roundInt(bLFirst * cUnit);
            out.dbL1 = roundInt(bDyL * cUnit);
        }
    }
    return (out.flags & 6u) != 0;
}

struct BandNode {
    std::uint16_t tri;
    std::uint16_t next;
};

struct QueuedMist {
    std::uint32_t tintPacked;
    float invRy2;
    float invRx2Qf;
    int invRx2Q;
    int minF;
    std::int16_t icx, icy;
    std::int16_t x0, x1, y0, y1;
    std::uint16_t puffZ;
    std::uint8_t maxWeight;
    std::uint8_t pad;
};

inline bool prepareMist(Vec viewCenter, float radius, Color tint, float strength, QueuedMist& out)
{
    if (viewCenter.z <= nearPlane + 0.4f || strength <= 0.02f) return false;
    const float invZ = 1.0f / viewCenter.z;
    const float rawR = radius * focal * invZ;
    if (rawR < 1.2f) return false;
    const int rx = static_cast<int>(std::min(52.0f, rawR * 1.48f + 0.5f));
    const int ry = static_cast<int>(std::min(32.0f, rawR * 0.70f + 0.5f));
    if (rx < 1 || ry < 1) return false;
    const float cx = width * 0.5f + viewCenter.x * focal * invZ;
    const float cy = height * 0.5f - viewCenter.y * focal * invZ;
    const int icx = static_cast<int>(std::clamp(cx, -500.0f, static_cast<float>(width + 500)));
    const int icy = static_cast<int>(std::clamp(cy, -500.0f, static_cast<float>(height + 500)));
    const int x0 = std::max(0, icx - rx), x1 = std::min(width, icx + rx + 1);
    const int y0 = std::max(0, icy - ry), y1 = std::min(height, icy + ry + 1);
    if (x0 >= x1 || y0 >= y1) return false;
    const int maxWeight = std::clamp(static_cast<int>(strength * 24.0f + 0.5f), 1, 24);
    // Pixels with (f>>10)^2 * maxWeight < 4096 have level == 0 and weight == 0 for every Bayer dither entry.
    const float minFqArg = 4096.0f / static_cast<float>(maxWeight);
    int minFq = static_cast<int>(minFqArg * invSqrt(minFqArg));
    while (minFq > 0 && (minFq - 1) * (minFq - 1) * maxWeight >= 4096) --minFq;
    while (minFq * minFq * maxWeight < 4096) ++minFq;
    const int invRx2Q = std::max(1, static_cast<int>(262144.0f / static_cast<float>(rx * rx) + 0.5f));
    out = {
        expandRgb565(packNative(tint)),
        1.0f / static_cast<float>(ry * ry),
        1.0f / static_cast<float>(invRx2Q),
        invRx2Q,
        minFq << 10,
        static_cast<std::int16_t>(icx),
        static_cast<std::int16_t>(icy),
        static_cast<std::int16_t>(x0),
        static_cast<std::int16_t>(x1),
        static_cast<std::int16_t>(y0),
        static_cast<std::int16_t>(y1),
        static_cast<std::uint16_t>(std::min(65535.0f, depthScale * invZ)),
        static_cast<std::uint8_t>(maxWeight),
        0
    };
    return true;
}

struct Target;

struct BandQueue {
    static constexpr std::uint16_t maxTris = 4096;
    static constexpr std::uint16_t maxPreparedGouraud = 2048;
    static constexpr std::uint16_t maxNodes = 20480;
    static constexpr std::uint16_t maxCommTris = 2048;
    static constexpr std::uint16_t maxCommNodes = 8192;
    static constexpr std::uint16_t maxMists = 128;
    static constexpr std::uint16_t preparedNodeFlag = 0x8000u;
    static constexpr std::uint16_t empty = 0xffffu;
    static_assert(maxTris < preparedNodeFlag && maxPreparedGouraud < preparedNodeFlag && maxNodes < empty &&
                  maxCommTris < empty && maxCommNodes < empty,
                  "BandQueue indices must reserve preparedNodeFlag and empty sentinel");

    struct Phase0Batch {
        static constexpr std::uint8_t maxEntries = 16;
        std::uint16_t refs[maxEntries];
        std::uint8_t b0[maxEntries];
        std::uint8_t b1[maxEntries];
        std::uint8_t count = 0;
    };

    // Phase-0 lane (CDLOD terrain patches; written either serially or via atomic cursors + per-patch batches).
    std::array<QueuedTri, maxTris> tris;
    std::array<PreparedGouraudFast, maxPreparedGouraud> preparedGouraud;
    std::array<BandNode, maxNodes> nodes;
    std::array<std::uint16_t, bandCount> head0;
    std::array<std::uint16_t, bandCount> tail0;
    std::uint16_t triCount = 0;
    std::uint16_t preparedGouraudCount = 0;
    std::uint16_t gouraudFallbackCount = 0;
    std::uint16_t nodeCount = 0;
    bool overflow0 = false;
    std::atomic<std::uint32_t> parallelPrepCursor{0};
    std::atomic<std::uint32_t> parallelTriCursor{0};
    std::atomic<std::uint32_t> parallelFallbackCount{0};
    std::atomic<std::uint8_t> parallelOverflow0{0};

    // 64-byte guard ensures Phase-0 and Phase-1 writes never share an ESP32-S3 D-Cache line
    // without over-aligning BandQueue past standard malloc/PSRAM allocator guarantees.
    std::uint8_t laneGuard[64]{};

    // Phase-1 lane (surface stones, communities, shadows & mists; owned exclusively by Core 0 during fork2).
    std::array<QueuedTri, maxCommTris> commTris;
    std::array<BandNode, maxCommNodes> commNodes;
    std::array<QueuedMist, maxMists> mists;
    std::array<std::uint16_t, bandCount> head1;
    std::array<std::uint16_t, bandCount> tail1;
    std::uint16_t commTriCount = 0;
    std::uint16_t commNodeCount = 0;
    std::uint16_t mistCount = 0;
    bool overflow1 = false;

    // Legacy sequential phase selector (unused when Target::queuePhase is explicitly 0 or 1).
    std::uint8_t phase = 0;

    void reset()
    {
        triCount = 0;
        preparedGouraudCount = 0;
        gouraudFallbackCount = 0;
        nodeCount = 0;
        overflow0 = false;
        parallelPrepCursor.store(0u, std::memory_order_relaxed);
        parallelTriCursor.store(0u, std::memory_order_relaxed);
        parallelFallbackCount.store(0u, std::memory_order_relaxed);
        parallelOverflow0.store(0u, std::memory_order_relaxed);
        head0.fill(empty);
        tail0.fill(empty);
        commTriCount = 0;
        commNodeCount = 0;
        mistCount = 0;
        overflow1 = false;
        head1.fill(empty);
        tail1.fill(empty);
        phase = 0;
    }

    void setPhase(std::uint8_t p) { phase = p; }
    bool overflowed() const { return overflow0 || overflow1; }

    static CompactVertex packVertex(const RasterVertex& v)
    {
        return {v.x, v.y, v.z,
                static_cast<std::uint8_t>(std::clamp(v.color.r, 0, 255)),
                static_cast<std::uint8_t>(std::clamp(v.color.g, 0, 255)),
                static_cast<std::uint8_t>(std::clamp(v.color.b, 0, 255)), 0};
    }

    static RasterVertex unpackVertex(const CompactVertex& v)
    {
        return {v.x, v.y, v.z, {v.r, v.g, v.b}};
    }

    void enqueueSortedPhase0(const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                             std::uint8_t kind, std::uint16_t payload)
    {
        if (c.y - a.y < 0.001f || c.y <= 0.5f || a.y > height - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;
        const int y0 = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const int y1 = std::clamp(ceilInt(std::clamp(c.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        if (y0 >= y1) return;
        const int b0 = y0 / bandHeight;
        const int b1 = (y1 - 1) / bandHeight;
        const int neededNodes = b1 - b0 + 1;
        if (static_cast<int>(nodeCount) + neededNodes > maxNodes) {
            overflow0 = true;
            return;
        }
        const CompactVertex ca = packVertex(a);
        const CompactVertex cb = packVertex(b);
        const CompactVertex cc = packVertex(c);
        std::uint16_t nodeRef = 0;
        if (kind == 0 && preparedGouraudCount < maxPreparedGouraud &&
            prepareGouraudFast(ca, cb, cc, preparedGouraud[preparedGouraudCount])) {
            const std::uint16_t prepIdx = preparedGouraudCount++;
            nodeRef = static_cast<std::uint16_t>(prepIdx | preparedNodeFlag);
        } else {
            if (triCount >= maxTris) {
                overflow0 = true;
                return;
            }
            if (kind == 0) ++gouraudFallbackCount;
            const std::uint16_t idx = triCount++;
            tris[idx] = {ca, cb, cc, payload, kind, 0};
            nodeRef = idx;
        }
        for (int band = b0; band <= b1; ++band) {
            const std::uint16_t node = nodeCount++;
            nodes[node] = {nodeRef, empty};
            if (tail0[band] == empty) head0[band] = node;
            else nodes[tail0[band]].next = node;
            tail0[band] = node;
        }
    }

    void enqueueSortedPhase1(const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                             std::uint8_t kind, std::uint16_t payload)
    {
        if (c.y - a.y < 0.001f || c.y <= 0.5f || a.y > height - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;
        const int y0 = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const int y1 = std::clamp(ceilInt(std::clamp(c.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        if (y0 >= y1) return;
        const int b0 = y0 / bandHeight;
        const int b1 = (y1 - 1) / bandHeight;
        const int neededNodes = b1 - b0 + 1;
        if (commTriCount >= maxCommTris || static_cast<int>(commNodeCount) + neededNodes > maxCommNodes) {
            overflow1 = true;
            return;
        }
        const std::uint16_t idx = commTriCount++;
        commTris[idx] = {packVertex(a), packVertex(b), packVertex(c), payload, kind, 0};
        for (int band = b0; band <= b1; ++band) {
            const std::uint16_t node = commNodeCount++;
            commNodes[node] = {idx, empty};
            if (tail1[band] == empty) head1[band] = node;
            else commNodes[tail1[band]].next = node;
            tail1[band] = node;
        }
    }

    void beginParallelPhase0()
    {
        parallelPrepCursor.store(preparedGouraudCount, std::memory_order_relaxed);
        parallelTriCursor.store(triCount, std::memory_order_relaxed);
        parallelFallbackCount.store(gouraudFallbackCount, std::memory_order_relaxed);
        parallelOverflow0.store(overflow0 ? 1u : 0u, std::memory_order_relaxed);
    }

    void enqueueSortedPhase0ToBatch(const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                                    std::uint8_t kind, std::uint16_t payload, Phase0Batch& batch)
    {
        if (c.y - a.y < 0.001f || c.y <= 0.5f || a.y > height - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;
        const int y0 = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const int y1 = std::clamp(ceilInt(std::clamp(c.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        if (y0 >= y1) return;
        if (batch.count >= Phase0Batch::maxEntries) {
            parallelOverflow0.store(1u, std::memory_order_relaxed);
            return;
        }
        const int b0 = y0 / bandHeight;
        const int b1 = (y1 - 1) / bandHeight;
        const CompactVertex ca = packVertex(a);
        const CompactVertex cb = packVertex(b);
        const CompactVertex cc = packVertex(c);
        std::uint16_t nodeRef = 0;
        bool storedPrepared = false;
        if (kind == 0 && parallelPrepCursor.load(std::memory_order_relaxed) < maxPreparedGouraud) {
            PreparedGouraudFast prep{};
            if (prepareGouraudFast(ca, cb, cc, prep)) {
                const std::uint32_t slot = parallelPrepCursor.fetch_add(1u, std::memory_order_relaxed);
                if (slot < maxPreparedGouraud) {
                    preparedGouraud[slot] = prep;
                    nodeRef = static_cast<std::uint16_t>(slot | preparedNodeFlag);
                    storedPrepared = true;
                }
            }
        }
        if (!storedPrepared) {
            const std::uint32_t slot = parallelTriCursor.fetch_add(1u, std::memory_order_relaxed);
            if (slot >= maxTris) {
                parallelOverflow0.store(1u, std::memory_order_relaxed);
                return;
            }
            if (kind == 0) parallelFallbackCount.fetch_add(1u, std::memory_order_relaxed);
            tris[slot] = {ca, cb, cc, payload, kind, 0};
            nodeRef = static_cast<std::uint16_t>(slot);
        }
        const std::uint8_t idx = batch.count++;
        batch.refs[idx] = nodeRef;
        batch.b0[idx] = static_cast<std::uint8_t>(b0);
        batch.b1[idx] = static_cast<std::uint8_t>(b1);
    }

    void pushTriToBatch(const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0,
                        bool forceFlat, Phase0Batch& batch)
    {
        const RasterVertex* pa = &a0;
        const RasterVertex* pb = &b0;
        const RasterVertex* pc = &c0;
        if (pb->y < pa->y) std::swap(pa, pb);
        if (pc->y < pa->y) std::swap(pa, pc);
        if (pc->y < pb->y) std::swap(pb, pc);
        const std::uint16_t nativeA = packNative(pa->color);
        const bool flat = forceFlat || (nativeA == packNative(pb->color) && nativeA == packNative(pc->color));
        enqueueSortedPhase0ToBatch(*pa, *pb, *pc, flat ? 1u : 0u, flat ? nativeA : 0u, batch);
    }

    void linkPhase0Batches(const Phase0Batch* batches, int batchCount)
    {
        const std::uint32_t rawPrep = parallelPrepCursor.load(std::memory_order_relaxed);
        const std::uint32_t rawTri = parallelTriCursor.load(std::memory_order_relaxed);
        const std::uint32_t rawFb = parallelFallbackCount.load(std::memory_order_relaxed);
        preparedGouraudCount = static_cast<std::uint16_t>(std::min<std::uint32_t>(rawPrep, maxPreparedGouraud));
        triCount = static_cast<std::uint16_t>(std::min<std::uint32_t>(rawTri, maxTris));
        gouraudFallbackCount = static_cast<std::uint16_t>(std::min<std::uint32_t>(rawFb, 0xffffu));
        if (parallelOverflow0.load(std::memory_order_relaxed) != 0u) overflow0 = true;
        for (int i = 0; i < batchCount; ++i) {
            const auto& batch = batches[i];
            for (std::uint8_t k = 0; k < batch.count; ++k) {
                const int b0 = batch.b0[k];
                const int b1 = batch.b1[k];
                const int neededNodes = b1 - b0 + 1;
                if (static_cast<int>(nodeCount) + neededNodes > maxNodes) {
                    overflow0 = true;
                    return;
                }
                const std::uint16_t nodeRef = batch.refs[k];
                for (int band = b0; band <= b1; ++band) {
                    const std::uint16_t node = nodeCount++;
                    nodes[node] = {nodeRef, empty};
                    if (tail0[band] == empty) head0[band] = node;
                    else nodes[tail0[band]].next = node;
                    tail0[band] = node;
                }
            }
        }
    }

    void enqueueSortedPhase(std::uint8_t lane, const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                            std::uint8_t kind, std::uint16_t payload)
    {
        if (lane == 0u) enqueueSortedPhase0(a, b, c, kind, payload);
        else enqueueSortedPhase1(a, b, c, kind, payload);
    }

    void pushTriPhase(std::uint8_t lane, const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0,
                      bool forceFlat = false)
    {
        const RasterVertex* pa = &a0;
        const RasterVertex* pb = &b0;
        const RasterVertex* pc = &c0;
        if (pb->y < pa->y) std::swap(pa, pb);
        if (pc->y < pa->y) std::swap(pa, pc);
        if (pc->y < pb->y) std::swap(pb, pc);
        const std::uint16_t nativeA = packNative(pa->color);
        const bool flat = forceFlat || (nativeA == packNative(pb->color) && nativeA == packNative(pc->color));
        enqueueSortedPhase(lane, *pa, *pb, *pc, flat ? 1u : 0u, flat ? nativeA : 0u);
    }

    void pushShadowPhase(std::uint8_t lane, const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0,
                         int keep)
    {
        const RasterVertex* pa = &a0;
        const RasterVertex* pb = &b0;
        const RasterVertex* pc = &c0;
        if (pb->y < pa->y) std::swap(pa, pb);
        if (pc->y < pa->y) std::swap(pa, pc);
        if (pc->y < pb->y) std::swap(pb, pc);
        enqueueSortedPhase(lane, *pa, *pb, *pc, 2u, static_cast<std::uint16_t>(keep));
    }

    void pushTri(const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0, bool forceFlat = false)
    {
        pushTriPhase(phase, a0, b0, c0, forceFlat);
    }

    void pushShadow(const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0, int keep)
    {
        pushShadowPhase(phase, a0, b0, c0, keep);
    }

    void pushMist(Vec viewCenter, float radius, Color tint, float strength)
    {
        QueuedMist m{};
        if (!prepareMist(viewCenter, radius, tint, strength, m)) return;
        if (mistCount >= maxMists) {
            overflow1 = true;
            return;
        }
        mists[mistCount++] = m;
    }
};

struct Target {
    std::uint16_t* pixels;
    std::uint16_t* depth;
    int yBegin = 0;
    int yEnd = height;
    int yOffset = 0;
    BandQueue* queue = nullptr;
    // Explicit 0/1 selects a Phase lane lock-free without reading queue->phase; 0xff uses queue->phase.
    std::uint8_t queuePhase = 0xffu;
    // Optional per-patch batch for lock-free parallel Phase-0 recording (linked deterministically post-dispatch).
    BandQueue::Phase0Batch* phase0Batch = nullptr;

    [[gnu::noinline]] static void fillFlatSpanFast(std::uint16_t* zp, std::uint16_t* pp, int count,
                                                   int z, int dz, std::uint16_t flatPixel)
    {
        for (int n = count; n > 0; --n) {
            const int inverse = z >> 13;
            if (inverse > *zp) {
                *zp = static_cast<std::uint16_t>(inverse);
                *pp = flatPixel;
            }
            ++zp;
            ++pp;
            z += dz;
        }
    }

    template <bool Native>
    [[gnu::noinline]] static void fillGouraudSpanFast(std::uint16_t* zp, std::uint16_t* pp, int count,
                                                      int z, int dz, std::uint32_t rb, std::uint32_t drb,
                                                      int g, int dg)
    {
        for (int n = count; n > 0; --n) {
            const int inverse = z >> 13;
            if (unlikelyBranch(inverse > *zp)) {
                *zp = static_cast<std::uint16_t>(inverse);
                *pp = Native ? packGouraudNative(rb, static_cast<unsigned>(g))
                             : packGouraudSwapped(rb, static_cast<unsigned>(g));
            }
            ++zp;
            ++pp;
            z += dz;
            rb += drb;
            g += dg;
        }
    }

    struct FlatTrap {
        std::uint16_t* pixels;
        std::uint16_t* depth;
        int rows;
        int xL, dxL;
        int xR, dxR;
        int zL, dzL, dz;
        std::uint16_t flatPixel;
    };

    struct GouraudTrapFast {
        std::uint16_t* pixels;
        std::uint16_t* depth;
        int rows;
        int xL, dxL;
        int xR, dxR;
        int zL, dzL, dz;
        int rL, drL, dr16;
        int gL, dgL, dg;
        int bL, dbL, db16;
        std::uint32_t drb;
    };

    struct GouraudTrap {
        std::uint16_t* pixels;
        std::uint16_t* depth;
        int rows;
        int xL, dxL;
        int xR, dxR;
        int zL, dzL, dz;
        int rL, drL, dr16;
        int gL, dgL, dg;
        int bL, dbL, db16;
        int dr8, db8;
        std::uint32_t drb;
    };

    struct ShadowTrap {
        std::uint16_t* pixels;
        const std::uint16_t* depth;
        int rows;
        int xL, dxL;
        int xR, dxR;
        int zL, dzL, dz;
        int keep;
    };

    // Pure-integer leaf trapezoid loops avoid both FP register spills and per-scanline call8 overhead.
    // Hot banded entrypoints are defined out-of-line in view.cpp with IRAM_ATTR on ESP32-S3.
    [[gnu::always_inline]] static inline void fillFlatTrapezoidImpl(const FlatTrap& t)
    {
        auto* row = t.pixels;
        auto* zRow = t.depth;
        int xL = t.xL;
        int xR = t.xR;
        int zL = t.zL;
        const int dxL = t.dxL;
        const int dxR = t.dxR;
        const int dzL = t.dzL;
        const int dz = t.dz;
        const std::uint16_t flatPixel = t.flatPixel;
        for (int n = t.rows; n > 0; --n, row += width, zRow += width, xL += dxL, xR += dxR, zL += dzL) {
            int left = (xL + 8191) >> 14;
            int right = (xR + 8191) >> 14;
            if (left < 0) left = 0;
            if (right > width) right = width;
            const int count = right - left;
            if (count <= 0) continue;
            const int dxLeftF = ((left << 14) + 8192 - xL) >> 2;
            const std::int64_t z0 = static_cast<std::int64_t>(zL) +
                                    ((static_cast<std::int64_t>(dz) * dxLeftF) >> 12);
            const std::int64_t zLast = z0 + static_cast<std::int64_t>(dz) * (count - 1);
            auto* zp = zRow + left;
            auto* pp = row + left;
            if (z0 >= 0 && z0 <= 0x1fffffff && zLast >= 0 && zLast <= 0x1fffffff) {
                int z = static_cast<int>(z0);
                for (int k = count; k > 0; --k) {
                    const int inverse = z >> 13;
                    if (inverse > *zp) {
                        *zp = static_cast<std::uint16_t>(inverse);
                        *pp = flatPixel;
                    }
                    ++zp;
                    ++pp;
                    z += dz;
                }
            } else {
                std::int64_t z64 = z0;
                for (int k = count; k > 0; --k) {
                    const std::int64_t inverse = z64 >> 13;
                    if (inverse > *zp) {
                        *zp = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                        *pp = flatPixel;
                    }
                    ++zp;
                    ++pp;
                    z64 += dz;
                }
            }
        }
    }

    static void fillFlatTrapezoid(const FlatTrap& t);

    template <bool Native>
    [[gnu::always_inline]] static inline void fillGouraudTrapezoidFastImpl(const GouraudTrapFast& t)
    {
        auto* row = t.pixels;
        auto* zRow = t.depth;
        int xL = t.xL;
        int xR = t.xR;
        int zL = t.zL;
        int rL = t.rL;
        int gL = t.gL;
        int bL = t.bL;
        const int dz = t.dz;
        for (int n = t.rows; n > 0;
             --n, row += width, zRow += width, xL += t.dxL, xR += t.dxR, zL += t.dzL,
             rL += t.drL, gL += t.dgL, bL += t.dbL) {
            int left = (xL + 8191) >> 14;
            int right = (xR + 8191) >> 14;
            if (left < 0) left = 0;
            if (right > width) right = width;
            if (left >= right) continue;
            const int dxLeftF = ((left << 14) + 8192 - xL) >> 2;
            int z = zL + static_cast<int>((static_cast<std::int64_t>(dz) * dxLeftF) >> 12);
            int firstVisible = left;
            int firstInv = 0;
            while (firstVisible < right) {
                firstInv = z >> 13;
                if (firstInv > zRow[firstVisible]) break;
                ++firstVisible;
                z += dz;
            }
            const int count = right - firstVisible;
            if (count <= 0) continue;
            const int dxVisF = ((firstVisible << 14) + 8192 - xL) >> 2;
            const int r8 = (rL + static_cast<int>((static_cast<std::int64_t>(t.dr16) * dxVisF) >> 12) + 128) >> 8;
            int g = gL + static_cast<int>((static_cast<std::int64_t>(t.dg) * dxVisF) >> 12);
            const int b8 = (bL + static_cast<int>((static_cast<std::int64_t>(t.db16) * dxVisF) >> 12) + 128) >> 8;
            auto* zp = zRow + firstVisible;
            auto* pp = row + firstVisible;
            std::uint32_t rb = (static_cast<std::uint32_t>(r8) << 16) | static_cast<std::uint32_t>(b8);
            // Write the proven-visible first pixel so the remaining span compiles into a zero-overhead hardware loop.
            *zp = static_cast<std::uint16_t>(firstInv);
            *pp = Native ? packGouraudNative(rb, static_cast<unsigned>(g))
                         : packGouraudSwapped(rb, static_cast<unsigned>(g));
            const int rem = count - 1;
            if (rem > 0) {
                const std::uint32_t drb = t.drb;
                const int dg = t.dg;
                ++zp;
                ++pp;
                z += dz;
                rb += drb;
                g += dg;
                for (int k = rem; k > 0; --k) {
                    const int inverse = z >> 13;
                    // Hinting prevents Xtensa GCC from hoisting packGouraudNative ahead of bge while keeping hardware loop.
                    if (unlikelyBranch(inverse > *zp)) {
                        *zp = static_cast<std::uint16_t>(inverse);
                        *pp = Native ? packGouraudNative(rb, static_cast<unsigned>(g))
                                     : packGouraudSwapped(rb, static_cast<unsigned>(g));
                    }
                    ++zp;
                    ++pp;
                    z += dz;
                    rb += drb;
                    g += dg;
                }
            }
        }
    }

    static void fillGouraudTrapezoidFastNative(const GouraudTrapFast& t);
    static void fillGouraudTrapezoidFastSwapped(const GouraudTrapFast& t);

    template <bool Native>
    static inline void fillGouraudTrapezoidFast(const GouraudTrapFast& t)
    {
        if constexpr (Native) fillGouraudTrapezoidFastNative(t);
        else fillGouraudTrapezoidFastSwapped(t);
    }

    template <bool Native>
    [[gnu::noinline]] static void fillGouraudTrapezoid(const GouraudTrap& t)
    {
        auto* row = t.pixels;
        auto* zRow = t.depth;
        int xL = t.xL;
        int xR = t.xR;
        int zL = t.zL;
        int rL = t.rL;
        int gL = t.gL;
        int bL = t.bL;
        const int dxL = t.dxL;
        const int dxR = t.dxR;
        const int dzL = t.dzL;
        const int dz = t.dz;
        for (int n = t.rows; n > 0;
             --n, row += width, zRow += width, xL += dxL, xR += dxR, zL += dzL, rL += t.drL, gL += t.dgL, bL += t.dbL) {
            int left = (xL + 8191) >> 14;
            int right = (xR + 8191) >> 14;
            if (left < 0) left = 0;
            if (right > width) right = width;
            if (left >= right) continue;
            const int dxLeftF = ((left << 14) + 8192 - xL) >> 2;
            std::int64_t z64 = static_cast<std::int64_t>(zL) +
                               ((static_cast<std::int64_t>(dz) * dxLeftF) >> 12);
            int firstVisible = left;
            while (firstVisible < right && (z64 >> 13) <= zRow[firstVisible]) {
                ++firstVisible;
                z64 += dz;
            }
            const int count = right - firstVisible;
            if (count <= 0) continue;
            const int dxVisF = ((firstVisible << 14) + 8192 - xL) >> 2;
            const std::int64_t r8_0 = (static_cast<std::int64_t>(rL) +
                                       ((static_cast<std::int64_t>(t.dr16) * dxVisF) >> 12) + 128) >> 8;
            const std::int64_t g_0 = static_cast<std::int64_t>(gL) +
                                     ((static_cast<std::int64_t>(t.dg) * dxVisF) >> 12);
            const std::int64_t b8_0 = (static_cast<std::int64_t>(bL) +
                                       ((static_cast<std::int64_t>(t.db16) * dxVisF) >> 12) + 128) >> 8;
            const std::int64_t lastStep = count - 1;
            const std::int64_t zLast = z64 + static_cast<std::int64_t>(dz) * lastStep;
            const std::int64_t r8Last = r8_0 + static_cast<std::int64_t>(t.dr8) * lastStep;
            const std::int64_t gLast = g_0 + static_cast<std::int64_t>(t.dg) * lastStep;
            const std::int64_t b8Last = b8_0 + static_cast<std::int64_t>(t.db8) * lastStep;
            auto* zp = zRow + firstVisible;
            auto* pp = row + firstVisible;
            const bool fastSpan =
                z64 >= 0 && z64 <= 0x1fffffff && zLast >= 0 && zLast <= 0x1fffffff &&
                r8_0 >= 0 && r8_0 <= 0xffff && r8Last >= 0 && r8Last <= 0xffff &&
                b8_0 >= 0 && b8_0 <= 0xffff && b8Last >= 0 && b8Last <= 0xffff &&
                g_0 >= 0 && g_0 <= 0xffffff && gLast >= 0 && gLast <= 0xffffff;
            if (fastSpan) {
                const std::uint32_t rb = (static_cast<std::uint32_t>(r8_0) << 16) | static_cast<std::uint32_t>(b8_0);
                fillGouraudSpanFast<Native>(zp, pp, count, static_cast<int>(z64), dz, rb, t.drb,
                                            static_cast<int>(g_0), t.dg);
            } else {
                std::int64_t r8 = r8_0;
                std::int64_t g = g_0;
                std::int64_t b8 = b8_0;
                const int dr8 = t.dr8;
                const int dg = t.dg;
                const int db8 = t.db8;
                for (int k = count; k > 0; --k) {
                    const std::int64_t inverse = z64 >> 13;
                    if (inverse > *zp) {
                        *zp = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                        const int rc = r8 < 0 ? 0 : (r8 > 0xff00 ? 0xff00 : static_cast<int>(r8));
                        const int gc = g < 0 ? 0 : (g > 0xff0000 ? 0xff0000 : static_cast<int>(g));
                        const int bc = b8 < 0 ? 0 : (b8 > 0xff00 ? 0xff00 : static_cast<int>(b8));
                        const auto color = static_cast<std::uint16_t>(
                            (rc & 0xf800) | ((gc >> 13) & 0x07e0) | ((bc >> 11) & 0x001f));
                        *pp = Native ? color : __builtin_bswap16(color);
                    }
                    ++zp;
                    ++pp;
                    z64 += dz;
                    r8 += dr8;
                    g += dg;
                    b8 += db8;
                }
            }
        }
    }

    template <bool Native>
    [[gnu::noinline]] static void fillShadowTrapezoid(const ShadowTrap& t)
    {
        auto* row = t.pixels;
        const auto* zRow = t.depth;
        int xL = t.xL;
        int xR = t.xR;
        int zL = t.zL;
        const int dxL = t.dxL;
        const int dxR = t.dxR;
        const int dzL = t.dzL;
        const int dz = t.dz;
        const int keep = t.keep;
        for (int n = t.rows; n > 0; --n, row += width, zRow += width, xL += dxL, xR += dxR, zL += dzL) {
            int left = (xL + 8191) >> 14;
            int right = (xR + 8191) >> 14;
            if (left < 0) left = 0;
            if (right > width) right = width;
            if (left >= right) continue;
            const int dxLeftF = ((left << 14) + 8192 - xL) >> 2;
            const std::int64_t z0 = static_cast<std::int64_t>(zL) +
                                    ((static_cast<std::int64_t>(dz) * dxLeftF) >> 12);
            const std::int64_t zEnd = z0 + static_cast<std::int64_t>(dz) * (right - left - 1);
            if (z0 >= -0x3fffffff && z0 <= 0x3fffffff && zEnd >= -0x3fffffff && zEnd <= 0x3fffffff) {
                int z = static_cast<int>(z0);
                for (int x = left; x < right; ++x, z += dz) {
                    const int inverse = z >> 13;
                    const int bias = std::max(3, inverse >> 5);
                    const int d = zRow[x];
                    if (d == 0 || inverse + bias <= d) continue;
                    // Only darken surfaces close to the shadow plane; far background terrain keeps its color.
                    if (d < inverse - bias * 4) continue;
                    row[x] = Native ? darkenPixelNative(row[x], keep) : darkenPixel(row[x], keep);
                }
            } else {
                std::int64_t z64 = z0;
                for (int x = left; x < right; ++x, z64 += dz) {
                    const std::int64_t inverse = z64 >> 13;
                    const std::int64_t bias = std::max<std::int64_t>(3, inverse >> 5);
                    const std::int64_t d = zRow[x];
                    if (d == 0 || inverse + bias <= d) continue;
                    if (d < inverse - bias * 4) continue;
                    row[x] = Native ? darkenPixelNative(row[x], keep) : darkenPixel(row[x], keep);
                }
            }
        }
    }

    [[gnu::noinline]] void rasterizeFlatSorted(const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                                               std::uint16_t flatPixel) const
    {
        if (c.y - a.y < 0.001f || c.y <= yBegin + 0.5f || a.y > yEnd - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;

        const float invY = 1.0f / (c.y - a.y);
        const float longDx = (c.x - a.x) * invY;
        const float across = b.x - (a.x + longDx * (b.y - a.y));
        if (std::abs(across) < 0.001f) return;
        const bool longOnLeft = across > 0.0f;
        const float invX = 1.0f / across;
        const float zDy = (c.z - a.z) * invY, zDx = (b.z - a.z - zDy * (b.y - a.y)) * invX;
        constexpr float zUnit = 8192.0f;
        constexpr float xUnit = 16384.0f;
        const int dz = static_cast<int>(std::clamp(zDx, -64000.0f, 64000.0f) * zUnit);
        // Anchor long-edge fixed-point stepping at global yA so shared edges stay watertight across halves and bands.
        const int yA = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const float longXA = a.x + longDx * (yA + 0.5f - a.y);
        const bool longEdgeSafe = std::abs(longXA) < 60000.0f && std::abs(longDx) < 60000.0f;
        const int longXFixedA = longEdgeSafe ? roundInt(longXA * xUnit) : 0;
        const int longDxFixed = longEdgeSafe ? roundInt(longDx * xUnit) : 0;

        for (int half = 0; half < 2; ++half) {
            const RasterVertex& first = half == 0 ? a : b;
            const RasterVertex& last = half == 0 ? b : c;
            const float clampedFirstY = std::clamp(first.y, -1.0f, static_cast<float>(height + 1));
            const float clampedLastY = std::clamp(last.y, -1.0f, static_cast<float>(height + 1));
            const int yFirst = std::clamp(ceilInt(clampedFirstY - 0.5f), 0, height);
            const int yLast = std::clamp(ceilInt(clampedLastY - 0.5f), 0, height);
            const int y0 = std::max(yFirst, yBegin);
            const int y1 = std::min(yLast, yEnd);
            if (y0 >= y1 || last.y - first.y < 0.0001f) continue;
            const float invShortY = 1.0f / (last.y - first.y);
            const float shortDx = (last.x - first.x) * invShortY;
            const float dyFirstA = yFirst + 0.5f - a.y;
            const float dyFirstS = yFirst + 0.5f - first.y;
            const float longXFirst = a.x + longDx * dyFirstA;
            const float shortXFirst = first.x + shortDx * dyFirstS;
            const float longZFirst = a.z + zDy * dyFirstA;
            const float zDyL = longOnLeft ? zDy : (last.z - first.z) * invShortY;
            const float zLFirst = longOnLeft ? longZFirst : first.z + zDyL * dyFirstS;
            const float fullSpanRows = static_cast<float>(yLast - yFirst - 1);
            const float longXLast = longXFirst + longDx * fullSpanRows;
            const float shortXLast = shortXFirst + shortDx * fullSpanRows;
            const float zLLast = zLFirst + zDyL * fullSpanRows;
            if (longEdgeSafe && std::abs(longXFirst) < 60000.0f && std::abs(longXLast) < 60000.0f &&
                std::abs(shortXFirst) < 60000.0f && std::abs(shortXLast) < 60000.0f &&
                std::abs(shortDx) < 60000.0f &&
                zLFirst >= 0.0f && zLFirst <= 65535.0f && zLLast >= 0.0f && zLLast <= 65535.0f &&
                std::abs(zDyL) < 64000.0f && std::abs(zDx) < 64000.0f) {
                const std::int64_t stepA = y0 - yA;
                const std::int64_t stepS = y0 - yFirst;
                const int longXFixed = static_cast<int>(static_cast<std::int64_t>(longXFixedA) + stepA * longDxFixed);
                const int shortDxFixed = roundInt(shortDx * xUnit);
                const int shortXFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(shortXFirst * xUnit)) + stepS * shortDxFixed);
                const int dzLFixed = roundInt(zDyL * zUnit);
                const int zLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(zLFirst * zUnit)) + stepS * dzLFixed);
                const int rowOff = (y0 - yOffset) * width;
                const FlatTrap trap{
                    pixels + rowOff, depth + rowOff, y1 - y0,
                    longOnLeft ? longXFixed : shortXFixed, longOnLeft ? longDxFixed : shortDxFixed,
                    longOnLeft ? shortXFixed : longXFixed, longOnLeft ? shortDxFixed : longDxFixed,
                    zLFixed, dzLFixed, dz,
                    flatPixel
                };
                fillFlatTrapezoid(trap);
                continue;
            }
            const float dy0 = y0 + 0.5f - a.y;
            const float dyS = y0 + 0.5f - first.y;
            float longX = a.x + longDx * dy0;
            float shortX = first.x + shortDx * dyS;
            float longZ = a.z + zDy * dy0;
            for (int y = y0; y < y1; ++y, longX += longDx, shortX += shortDx, longZ += zDy) {
                const float xMin = std::clamp(std::min(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const float xMax = std::clamp(std::max(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const int left = std::max(0, ceilInt(xMin - 0.5f));
                const int right = std::min(width, ceilInt(xMax - 0.5f));
                if (left >= right) continue;
                const float dx = left + 0.5f - longX;
                std::int64_t z64 = static_cast<std::int64_t>(std::clamp(longZ + zDx * dx, 0.0f, 65535.0f) * zUnit);
                auto* row = pixels + (y - yOffset) * width;
                auto* zRow = depth + (y - yOffset) * width;
                int firstVisible = left;
                while (firstVisible < right && (z64 >> 13) <= zRow[firstVisible]) {
                    ++firstVisible;
                    z64 += dz;
                }
                const int count = right - firstVisible;
                if (count <= 0) continue;
                const std::int64_t zLast = z64 + static_cast<std::int64_t>(dz) * (count - 1);
                auto* zp = zRow + firstVisible;
                auto* pp = row + firstVisible;
                if (z64 >= 0 && z64 <= 0x1fffffff && zLast >= 0 && zLast <= 0x1fffffff) {
                    fillFlatSpanFast(zp, pp, count, static_cast<int>(z64), dz, flatPixel);
                } else {
                    for (int n = count; n > 0; --n) {
                        const std::int64_t inverse = z64 >> 13;
                        if (inverse > *zp) {
                            *zp = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                            *pp = flatPixel;
                        }
                        ++zp;
                        ++pp;
                        z64 += dz;
                    }
                }
            }
        }
    }

    template <bool Native>
    [[gnu::noinline]] void rasterizeGouraudSorted(const RasterVertex& a, const RasterVertex& b,
                                                  const RasterVertex& c) const
    {
        if (c.y - a.y < 0.001f || c.y <= yBegin + 0.5f || a.y > yEnd - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;

        const float invY = 1.0f / (c.y - a.y);
        const float longDx = (c.x - a.x) * invY;
        const float across = b.x - (a.x + longDx * (b.y - a.y));
        if (std::abs(across) < 0.001f) return;
        const bool longOnLeft = across > 0.0f;
        const float invX = 1.0f / across;
        const float zDy = (c.z - a.z) * invY, zDx = (b.z - a.z - zDy * (b.y - a.y)) * invX;
        constexpr float zUnit = 8192.0f;
        constexpr float xUnit = 16384.0f;
        const int dz = static_cast<int>(std::clamp(zDx, -64000.0f, 64000.0f) * zUnit);
        const int yA = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const float longXA = a.x + longDx * (yA + 0.5f - a.y);
        const bool longEdgeSafe = std::abs(longXA) < 60000.0f && std::abs(longDx) < 60000.0f;
        const int longXFixedA = longEdgeSafe ? roundInt(longXA * xUnit) : 0;
        const int longDxFixed = longEdgeSafe ? roundInt(longDx * xUnit) : 0;

        constexpr float rbUnit = 256.0f;
        constexpr float cUnit = 65536.0f;
        const float rDy = (c.color.r - a.color.r) * invY;
        const float rDx = (b.color.r - a.color.r - rDy * (b.y - a.y)) * invX;
        const float gDy = (c.color.g - a.color.g) * invY;
        const float gDx = (b.color.g - a.color.g - gDy * (b.y - a.y)) * invX;
        const float bDy = (c.color.b - a.color.b) * invY;
        const float bDx = (b.color.b - a.color.b - bDy * (b.y - a.y)) * invX;
        const float rDxC = std::clamp(rDx, -255.0f, 255.0f);
        const float gDxC = std::clamp(gDx, -255.0f, 255.0f);
        const float bDxC = std::clamp(bDx, -255.0f, 255.0f);
        const int dr8 = roundInt(rDxC * rbUnit);
        const int dg = static_cast<int>(gDxC * cUnit);
        const int db8 = roundInt(bDxC * rbUnit);
        const int dr16 = roundInt(rDxC * cUnit);
        const int db16 = roundInt(bDxC * cUnit);
        const std::uint32_t drb = (static_cast<std::uint32_t>(dr8) << 16) + static_cast<std::uint32_t>(db8);

        const int rMin = std::min({a.color.r, b.color.r, c.color.r});
        const int rMax = std::max({a.color.r, b.color.r, c.color.r});
        const int gMin = std::min({a.color.g, b.color.g, c.color.g});
        const int gMax = std::max({a.color.g, b.color.g, c.color.g});
        const int bMin = std::min({a.color.b, b.color.b, c.color.b});
        const int bMax = std::max({a.color.b, b.color.b, c.color.b});
        const float zMin = std::min({a.z, b.z, c.z});
        const float zMax = std::max({a.z, b.z, c.z});
        const float zMargin = 0.025f * std::abs(zDx) + 0.5f;
        const float maxCoord = std::max({std::abs(a.x), std::abs(b.x), std::abs(c.x),
                                         std::abs(a.y), std::abs(b.y), std::abs(c.y)});
        const bool triGuaranteedFast =
            maxCoord <= 8192.0f &&
            rMin >= 2 && rMax <= 253 &&
            gMin >= 2 && gMax <= 253 &&
            bMin >= 2 && bMax <= 253 &&
            std::abs(rDx) <= 48.0f && std::abs(gDx) <= 48.0f && std::abs(bDx) <= 48.0f &&
            zMin >= zMargin && zMax <= 65534.0f - zMargin;

        for (int half = 0; half < 2; ++half) {
            const RasterVertex& first = half == 0 ? a : b;
            const RasterVertex& last = half == 0 ? b : c;
            const float clampedFirstY = std::clamp(first.y, -1.0f, static_cast<float>(height + 1));
            const float clampedLastY = std::clamp(last.y, -1.0f, static_cast<float>(height + 1));
            const int yFirst = std::clamp(ceilInt(clampedFirstY - 0.5f), 0, height);
            const int yLast = std::clamp(ceilInt(clampedLastY - 0.5f), 0, height);
            const int y0 = std::max(yFirst, yBegin);
            const int y1 = std::min(yLast, yEnd);
            if (y0 >= y1 || last.y - first.y < 0.0001f) continue;
            const float invShortY = 1.0f / (last.y - first.y);
            const float shortDx = (last.x - first.x) * invShortY;
            const float dyFirstA = yFirst + 0.5f - a.y;
            const float dyFirstS = yFirst + 0.5f - first.y;
            const float longXFirst = a.x + longDx * dyFirstA;
            const float shortXFirst = first.x + shortDx * dyFirstS;
            const float longZFirst = a.z + zDy * dyFirstA;
            const float longRFirst = a.color.r + rDy * dyFirstA;
            const float longGFirst = a.color.g + gDy * dyFirstA;
            const float longBFirst = a.color.b + bDy * dyFirstA;
            const float zDyL = longOnLeft ? zDy : (last.z - first.z) * invShortY;
            const float zLFirst = longOnLeft ? longZFirst : first.z + zDyL * dyFirstS;
            const float rDyL = longOnLeft ? rDy : (last.color.r - first.color.r) * invShortY;
            const float gDyL = longOnLeft ? gDy : (last.color.g - first.color.g) * invShortY;
            const float bDyL = longOnLeft ? bDy : (last.color.b - first.color.b) * invShortY;
            const float rLFirst = longOnLeft ? longRFirst : first.color.r + rDyL * dyFirstS;
            const float gLFirst = longOnLeft ? longGFirst : first.color.g + gDyL * dyFirstS;
            const float bLFirst = longOnLeft ? longBFirst : first.color.b + bDyL * dyFirstS;
            const float fullSpanRows = static_cast<float>(yLast - yFirst - 1);
            const float longXLast = longXFirst + longDx * fullSpanRows;
            const float shortXLast = shortXFirst + shortDx * fullSpanRows;
            const float zLLast = zLFirst + zDyL * fullSpanRows;
            const float rLLast = rLFirst + rDyL * fullSpanRows;
            const float gLLast = gLFirst + gDyL * fullSpanRows;
            const float bLLast = bLFirst + bDyL * fullSpanRows;
            if (longEdgeSafe && std::abs(longXFirst) < 60000.0f && std::abs(longXLast) < 60000.0f &&
                std::abs(shortXFirst) < 60000.0f && std::abs(shortXLast) < 60000.0f &&
                std::abs(shortDx) < 60000.0f &&
                zLFirst >= 0.0f && zLFirst <= 65535.0f && zLLast >= 0.0f && zLLast <= 65535.0f &&
                std::abs(zDyL) < 64000.0f && std::abs(zDx) < 64000.0f &&
                std::abs(rLFirst) < 8192.0f && std::abs(rLLast) < 8192.0f &&
                std::abs(gLFirst) < 8192.0f && std::abs(gLLast) < 8192.0f &&
                std::abs(bLFirst) < 8192.0f && std::abs(bLLast) < 8192.0f &&
                std::abs(rDyL) <= 4096.0f && std::abs(gDyL) <= 4096.0f && std::abs(bDyL) <= 4096.0f &&
                std::abs(rDx) <= 255.0f && std::abs(gDx) <= 255.0f && std::abs(bDx) <= 255.0f) {
                const std::int64_t stepA = y0 - yA;
                const std::int64_t stepS = y0 - yFirst;
                const int longXFixed = static_cast<int>(static_cast<std::int64_t>(longXFixedA) + stepA * longDxFixed);
                const int shortDxFixed = roundInt(shortDx * xUnit);
                const int shortXFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(shortXFirst * xUnit)) + stepS * shortDxFixed);
                const int dzLFixed = roundInt(zDyL * zUnit);
                const int zLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(zLFirst * zUnit)) + stepS * dzLFixed);
                const int drLFixed = roundInt(rDyL * cUnit);
                const int dgLFixed = roundInt(gDyL * cUnit);
                const int dbLFixed = roundInt(bDyL * cUnit);
                const int rLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(rLFirst * cUnit)) + stepS * drLFixed);
                const int gLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(gLFirst * cUnit)) + stepS * dgLFixed);
                const int bLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(bLFirst * cUnit)) + stepS * dbLFixed);
                const int rowOff = (y0 - yOffset) * width;
                if (triGuaranteedFast) {
                    const GouraudTrapFast trap{
                        pixels + rowOff, depth + rowOff, y1 - y0,
                        longOnLeft ? longXFixed : shortXFixed, longOnLeft ? longDxFixed : shortDxFixed,
                        longOnLeft ? shortXFixed : longXFixed, longOnLeft ? shortDxFixed : longDxFixed,
                        zLFixed, dzLFixed, dz,
                        rLFixed, drLFixed, dr16,
                        gLFixed, dgLFixed, dg,
                        bLFixed, dbLFixed, db16,
                        drb
                    };
                    fillGouraudTrapezoidFast<Native>(trap);
                } else {
                    const GouraudTrap trap{
                        pixels + rowOff, depth + rowOff, y1 - y0,
                        longOnLeft ? longXFixed : shortXFixed, longOnLeft ? longDxFixed : shortDxFixed,
                        longOnLeft ? shortXFixed : longXFixed, longOnLeft ? shortDxFixed : longDxFixed,
                        zLFixed, dzLFixed, dz,
                        rLFixed, drLFixed, dr16,
                        gLFixed, dgLFixed, dg,
                        bLFixed, dbLFixed, db16,
                        dr8, db8, drb
                    };
                    fillGouraudTrapezoid<Native>(trap);
                }
                continue;
            }
            const float dy0 = y0 + 0.5f - a.y;
            const float dyS = y0 + 0.5f - first.y;
            float longX = a.x + longDx * dy0;
            float shortX = first.x + shortDx * dyS;
            float longZ = a.z + zDy * dy0;
            float longR = a.color.r + rDy * dy0;
            float longG = a.color.g + gDy * dy0;
            float longB = a.color.b + bDy * dy0;
            for (int y = y0; y < y1;
                 ++y, longX += longDx, shortX += shortDx, longZ += zDy, longR += rDy, longG += gDy, longB += bDy) {
                const float xMin = std::clamp(std::min(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const float xMax = std::clamp(std::max(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const int left = std::max(0, ceilInt(xMin - 0.5f));
                const int right = std::min(width, ceilInt(xMax - 0.5f));
                if (left >= right) continue;
                const float dx = left + 0.5f - longX;
                std::int64_t z64 = static_cast<std::int64_t>(std::clamp(longZ + zDx * dx, 0.0f, 65535.0f) * zUnit);
                auto* row = pixels + (y - yOffset) * width;
                auto* zRow = depth + (y - yOffset) * width;
                int firstVisible = left;
                while (firstVisible < right && (z64 >> 13) <= zRow[firstVisible]) {
                    ++firstVisible;
                    z64 += dz;
                }
                const int count = right - firstVisible;
                if (count <= 0) continue;
                const std::int64_t skipped = firstVisible - left;
                const std::int64_t r8_0 = static_cast<std::int64_t>(
                    roundInt(std::clamp(longR + rDx * dx, -255.0f, 510.0f) * rbUnit)) +
                    static_cast<std::int64_t>(dr8) * skipped;
                const std::int64_t g_0 = static_cast<std::int64_t>(
                    static_cast<int>(std::clamp(longG + gDx * dx, -255.0f, 510.0f) * cUnit)) +
                    static_cast<std::int64_t>(dg) * skipped;
                const std::int64_t b8_0 = static_cast<std::int64_t>(
                    roundInt(std::clamp(longB + bDx * dx, -255.0f, 510.0f) * rbUnit)) +
                    static_cast<std::int64_t>(db8) * skipped;
                const std::int64_t lastStep = count - 1;
                const std::int64_t zLast = z64 + static_cast<std::int64_t>(dz) * lastStep;
                const std::int64_t r8Last = r8_0 + static_cast<std::int64_t>(dr8) * lastStep;
                const std::int64_t gLast = g_0 + static_cast<std::int64_t>(dg) * lastStep;
                const std::int64_t b8Last = b8_0 + static_cast<std::int64_t>(db8) * lastStep;
                auto* zp = zRow + firstVisible;
                auto* pp = row + firstVisible;
                const bool fastSpan =
                    z64 >= 0 && z64 <= 0x1fffffff && zLast >= 0 && zLast <= 0x1fffffff &&
                    r8_0 >= 0 && r8_0 <= 0xffff && r8Last >= 0 && r8Last <= 0xffff &&
                    b8_0 >= 0 && b8_0 <= 0xffff && b8Last >= 0 && b8Last <= 0xffff &&
                    g_0 >= 0 && g_0 <= 0xffffff && gLast >= 0 && gLast <= 0xffffff;
                if (fastSpan) {
                    const std::uint32_t rb = (static_cast<std::uint32_t>(r8_0) << 16) | static_cast<std::uint32_t>(b8_0);
                    fillGouraudSpanFast<Native>(zp, pp, count, static_cast<int>(z64), dz, rb, drb,
                                                static_cast<int>(g_0), dg);
                } else {
                    std::int64_t r8 = r8_0;
                    std::int64_t g = g_0;
                    std::int64_t b8 = b8_0;
                    for (int n = count; n > 0; --n) {
                        const std::int64_t inverse = z64 >> 13;
                        if (inverse > *zp) {
                            *zp = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                            const int rc = r8 < 0 ? 0 : (r8 > 0xff00 ? 0xff00 : static_cast<int>(r8));
                            const int gc = g < 0 ? 0 : (g > 0xff0000 ? 0xff0000 : static_cast<int>(g));
                            const int bc = b8 < 0 ? 0 : (b8 > 0xff00 ? 0xff00 : static_cast<int>(b8));
                            const auto color = static_cast<std::uint16_t>(
                                (rc & 0xf800) | ((gc >> 13) & 0x07e0) | ((bc >> 11) & 0x001f));
                            *pp = Native ? color : __builtin_bswap16(color);
                        }
                        ++zp;
                        ++pp;
                        z64 += dz;
                        r8 += dr8;
                        g += dg;
                        b8 += db8;
                    }
                }
            }
        }
    }

    void rasterize(const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0, bool forceFlat = false) const
    {
        if (queue) {
            if (phase0Batch) queue->pushTriToBatch(a0, b0, c0, forceFlat, *phase0Batch);
            else queue->pushTriPhase(queuePhase <= 1u ? queuePhase : queue->phase, a0, b0, c0, forceFlat);
            return;
        }
        const RasterVertex* pa = &a0;
        const RasterVertex* pb = &b0;
        const RasterVertex* pc = &c0;
        if (pb->y < pa->y) std::swap(pa, pb);
        if (pc->y < pa->y) std::swap(pa, pc);
        if (pc->y < pb->y) std::swap(pb, pc);
        const std::uint16_t nativeA = packNative(pa->color);
        if (forceFlat || (nativeA == packNative(pb->color) && nativeA == packNative(pc->color))) {
            rasterizeFlatSorted(*pa, *pb, *pc, __builtin_bswap16(nativeA));
        } else {
            rasterizeGouraudSorted<false>(*pa, *pb, *pc);
        }
    }

    void triangle(const LitVertex& a, const LitVertex& b, const LitVertex& c, bool surface = false,
                  bool forceFlat = false) const
    {
        if (a.clip & b.clip & c.clip) return;
        if (((a.clip | b.clip | c.clip) & behind) == 0) {
            // The spherical terrain is wound inward and only its exterior is visible.
            if (surface &&
                (b.screen.x - a.screen.x) * (c.screen.y - a.screen.y) -
                    (b.screen.y - a.screen.y) * (c.screen.x - a.screen.x) >= 0.0f) return;
            rasterize(a.screen, b.screen, c.screen, forceFlat);
            return;
        }
        if (surface && dot(cross(b.position - a.position, c.position - a.position), a.position) <= 0) return;

        // Clip the near plane before dividing by depth, including when looking down.
        std::array<RasterVertex, 4> clipped;
        unsigned count = 0;
        const auto clip = [&](const LitVertex& begin, const LitVertex& end) {
            const bool front = (begin.clip & behind) == 0, endFront = (end.clip & behind) == 0;
            if (front) clipped[count++] = begin.screen;
            if (front != endFront) {
                const float t = (nearPlane - begin.position.z) / (end.position.z - begin.position.z);
                auto p = begin.position + (end.position - begin.position) * t;
                p.z = nearPlane;
                clipped[count++] = rasterVertex(
                    p, forceFlat ? begin.screen.color
                                 : mix(begin.screen.color, end.screen.color, static_cast<int>(t * 256)));
            }
        };
        clip(a, b);
        clip(b, c);
        clip(c, a);
        if (count >= 3) rasterize(clipped[0], clipped[1], clipped[2], forceFlat);
        if (count == 4) rasterize(clipped[0], clipped[2], clipped[3], forceFlat);
    }

    template <bool Native>
    [[gnu::noinline]] void shadowRasterizeSorted(const RasterVertex& a, const RasterVertex& b, const RasterVertex& c,
                                                 int keep) const
    {
        if (c.y - a.y < 0.001f || c.y <= yBegin + 0.5f || a.y > yEnd - 0.5f) return;
        if (std::max({a.x, b.x, c.x}) <= 0.5f || std::min({a.x, b.x, c.x}) > width - 0.5f) return;

        const float invY = 1.0f / (c.y - a.y);
        const float longDx = (c.x - a.x) * invY;
        const float across = b.x - (a.x + longDx * (b.y - a.y));
        if (std::abs(across) < 0.001f) return;
        const bool longOnLeft = across > 0.0f;
        const float invX = 1.0f / across;
        const float zDy = (c.z - a.z) * invY, zDx = (b.z - a.z - zDy * (b.y - a.y)) * invX;
        constexpr float zUnit = 8192.0f;
        constexpr float xUnit = 16384.0f;
        const int dz = static_cast<int>(std::clamp(zDx, -64000.0f, 64000.0f) * zUnit);
        const int yA = std::clamp(ceilInt(std::clamp(a.y, -1.0f, static_cast<float>(height + 1)) - 0.5f), 0, height);
        const float longXA = a.x + longDx * (yA + 0.5f - a.y);
        const bool longEdgeSafe = std::abs(longXA) < 60000.0f && std::abs(longDx) < 60000.0f;
        const int longXFixedA = longEdgeSafe ? roundInt(longXA * xUnit) : 0;
        const int longDxFixed = longEdgeSafe ? roundInt(longDx * xUnit) : 0;

        for (int half = 0; half < 2; ++half) {
            const RasterVertex& first = half == 0 ? a : b;
            const RasterVertex& last = half == 0 ? b : c;
            const float clampedFirstY = std::clamp(first.y, -1.0f, static_cast<float>(height + 1));
            const float clampedLastY = std::clamp(last.y, -1.0f, static_cast<float>(height + 1));
            const int yFirst = std::clamp(ceilInt(clampedFirstY - 0.5f), 0, height);
            const int yLast = std::clamp(ceilInt(clampedLastY - 0.5f), 0, height);
            const int y0 = std::max(yFirst, yBegin);
            const int y1 = std::min(yLast, yEnd);
            if (y0 >= y1 || last.y - first.y < 0.0001f) continue;
            const float invShortY = 1.0f / (last.y - first.y);
            const float shortDx = (last.x - first.x) * invShortY;
            const float dyFirstA = yFirst + 0.5f - a.y;
            const float dyFirstS = yFirst + 0.5f - first.y;
            const float longXFirst = a.x + longDx * dyFirstA;
            const float shortXFirst = first.x + shortDx * dyFirstS;
            const float longZFirst = a.z + zDy * dyFirstA;
            const float zDyL = longOnLeft ? zDy : (last.z - first.z) * invShortY;
            const float zLFirst = longOnLeft ? longZFirst : first.z + zDyL * dyFirstS;
            const float fullSpanRows = static_cast<float>(yLast - yFirst - 1);
            const float longXLast = longXFirst + longDx * fullSpanRows;
            const float shortXLast = shortXFirst + shortDx * fullSpanRows;
            const float zLLast = zLFirst + zDyL * fullSpanRows;
            if (longEdgeSafe && std::abs(longXFirst) < 60000.0f && std::abs(longXLast) < 60000.0f &&
                std::abs(shortXFirst) < 60000.0f && std::abs(shortXLast) < 60000.0f &&
                std::abs(shortDx) < 60000.0f &&
                zLFirst >= 0.0f && zLFirst <= 65535.0f && zLLast >= 0.0f && zLLast <= 65535.0f &&
                std::abs(zDyL) < 64000.0f && std::abs(zDx) < 64000.0f) {
                const std::int64_t stepA = y0 - yA;
                const std::int64_t stepS = y0 - yFirst;
                const int longXFixed = static_cast<int>(static_cast<std::int64_t>(longXFixedA) + stepA * longDxFixed);
                const int shortDxFixed = roundInt(shortDx * xUnit);
                const int shortXFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(shortXFirst * xUnit)) + stepS * shortDxFixed);
                const int dzLFixed = roundInt(zDyL * zUnit);
                const int zLFixed = static_cast<int>(
                    static_cast<std::int64_t>(roundInt(zLFirst * zUnit)) + stepS * dzLFixed);
                const int rowOff = (y0 - yOffset) * width;
                const ShadowTrap trap{
                    pixels + rowOff, depth + rowOff, y1 - y0,
                    longOnLeft ? longXFixed : shortXFixed, longOnLeft ? longDxFixed : shortDxFixed,
                    longOnLeft ? shortXFixed : longXFixed, longOnLeft ? shortDxFixed : longDxFixed,
                    zLFixed, dzLFixed, dz,
                    keep
                };
                fillShadowTrapezoid<Native>(trap);
                continue;
            }
            const float dy0 = y0 + 0.5f - a.y;
            const float dyS = y0 + 0.5f - first.y;
            float longX = a.x + longDx * dy0;
            float shortX = first.x + shortDx * dyS;
            float longZ = a.z + zDy * dy0;
            for (int y = y0; y < y1; ++y, longX += longDx, shortX += shortDx, longZ += zDy) {
                const float xMin = std::clamp(std::min(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const float xMax = std::clamp(std::max(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const int left = std::max(0, ceilInt(xMin - 0.5f));
                const int right = std::min(width, ceilInt(xMax - 0.5f));
                if (left >= right) continue;
                const float dx = left + 0.5f - longX;
                std::int64_t z64 = static_cast<std::int64_t>(std::clamp(longZ + zDx * dx, 0.0f, 65535.0f) * zUnit);
                auto* row = pixels + (y - yOffset) * width;
                const auto* zRow = depth + (y - yOffset) * width;
                for (int x = left; x < right; ++x, z64 += dz) {
                    const std::int64_t inverse = z64 >> 13;
                    const std::int64_t bias = std::max<std::int64_t>(3, inverse >> 5);
                    const std::int64_t d = zRow[x];
                    if (d == 0 || inverse + bias <= d) continue;
                    // Only darken surfaces close to the shadow plane; far background terrain keeps its color.
                    if (d < inverse - bias * 4) continue;
                    row[x] = Native ? darkenPixelNative(row[x], keep) : darkenPixel(row[x], keep);
                }
            }
        }
    }

    void shadowRasterize(const RasterVertex& a0, const RasterVertex& b0, const RasterVertex& c0, int keep) const
    {
        if (queue) {
            queue->pushShadowPhase(queuePhase <= 1u ? queuePhase : queue->phase, a0, b0, c0, keep);
            return;
        }
        const RasterVertex* pa = &a0;
        const RasterVertex* pb = &b0;
        const RasterVertex* pc = &c0;
        if (pb->y < pa->y) std::swap(pa, pb);
        if (pc->y < pa->y) std::swap(pa, pc);
        if (pc->y < pb->y) std::swap(pb, pc);
        shadowRasterizeSorted<false>(*pa, *pb, *pc, keep);
    }

    void shadowTriangle(const LitVertex& a, const LitVertex& b, const LitVertex& c, int keep = 21) const
    {
        if (a.clip & b.clip & c.clip) return;
        if (((a.clip | b.clip | c.clip) & behind) == 0) {
            shadowRasterize(a.screen, b.screen, c.screen, keep);
            return;
        }
        std::array<RasterVertex, 4> clipped;
        unsigned count = 0;
        const auto clip = [&](const LitVertex& begin, const LitVertex& end) {
            const bool front = (begin.clip & behind) == 0, endFront = (end.clip & behind) == 0;
            if (front) clipped[count++] = begin.screen;
            if (front != endFront) {
                const float t = (nearPlane - begin.position.z) / (end.position.z - begin.position.z);
                auto p = begin.position + (end.position - begin.position) * t;
                p.z = nearPlane;
                clipped[count++] = rasterVertex(p, {});
            }
        };
        clip(a, b);
        clip(b, c);
        clip(c, a);
        if (count >= 3) shadowRasterize(clipped[0], clipped[1], clipped[2], keep);
        if (count == 4) shadowRasterize(clipped[0], clipped[2], clipped[3], keep);
    }

    template <bool Native>
    [[gnu::always_inline]] static inline void blendMistRow(std::uint16_t* row, const std::uint16_t* zRow,
                                    int rowX0, int rowX1, int xStart,
                                    const std::uint16_t* levels,
                                    std::uint32_t bayerPackRow,
                                    std::uint16_t puffZ, std::uint32_t tintPacked)
    {
        auto blendOne = [&](std::uint16_t* pp, std::uint16_t z, unsigned level, unsigned bayer) {
            if (z < puffZ) {
                const int w = static_cast<int>(level + bayer) >> 4;
                if (w > 0) {
                    *pp = Native ? blendPixelPackedNative(*pp, tintPacked, w)
                                 : blendPixelPacked(*pp, tintPacked, w);
                }
            }
        };
        int x = xStart;
        int idx = 0;
        unsigned shift = (static_cast<unsigned>(xStart) & 2u) * 8u;
        if (x < rowX0) {
            const unsigned level = levels[idx++];
            if (level) blendOne(row + rowX0, zRow[rowX0], level, (bayerPackRow >> (shift + 8u)) & 15u);
            x += 2;
            shift ^= 16u;
        }
        const int xPairEnd = rowX1 & ~1;
        const int pairs = (xPairEnd - x) >> 1;
        auto* pp = row + x;
        const auto* zp = zRow + x;
        const auto* lp = levels + idx;
        for (int k = pairs; k > 0; --k, pp += 2, zp += 2, ++lp, shift ^= 16u) {
            const unsigned level = *lp;
            if (!level) continue;
            const unsigned rb = bayerPackRow >> shift;
            blendOne(pp, zp[0], level, rb & 15u);
            blendOne(pp + 1, zp[1], level, (rb >> 8) & 15u);
        }
        if (xPairEnd < rowX1) {
            const unsigned level = *lp;
            if (level) blendOne(row + xPairEnd, zRow[xPairEnd], level, (bayerPackRow >> shift) & 15u);
        }
    }

    // Evaluate smooth mist falloff once per globally aligned 2x2 block while keeping per-pixel depth testing and Bayer dither.
    template <bool Native>
    [[gnu::always_inline]] inline void mistPuffPreparedImpl(const QueuedMist& m,
                                                            const std::uint32_t (&bayerPack)[4]) const
    {
        const int y0 = std::max(yBegin, static_cast<int>(m.y0));
        const int y1 = std::min(yEnd, static_cast<int>(m.y1));
        if (y0 >= y1) return;
        const std::uint32_t tintPacked = m.tintPacked;
        const float invRy2 = m.invRy2;
        const float invRx2Qf = m.invRx2Qf;
        const int invRx2Q = m.invRx2Q;
        const int minF = m.minF;
        const int icx = m.icx;
        const int icy = m.icy;
        const int mx0 = m.x0;
        const int mx1 = m.x1;
        const std::uint16_t puffZ = m.puffZ;
        const unsigned maxWeight = m.maxWeight;
        const int ddf2 = -8 * invRx2Q;
        // prepareMist clamps rx <= 52 => span <= 105 px => at most 53 two-pixel blocks.
        constexpr int maxMistBlocks = 56;
        std::uint16_t levels[maxMistBlocks];
        for (int yBlock = y0 & ~1; yBlock < y1; yBlock += 2) {
            const int yA = std::max(yBlock, y0);
            const int yB = std::min(yBlock + 2, y1);
            const float dy = static_cast<float>(yBlock - icy) + 0.5f;
            const float rem = 1.0f - dy * dy * invRy2;
            const int remQ = static_cast<int>(rem * 262144.0f);
            const int avail = remQ - minF;
            if (avail < 0) continue;
            const float sqArg = static_cast<float>(avail) * invRx2Qf;
            const int halfSpan = sqArg > 0.0f ? static_cast<int>(sqArg * invSqrt(sqArg)) + 2 : 1;
            const int rowX0 = std::max(mx0, icx - halfSpan);
            const int rowX1 = std::min(mx1, icx + halfSpan + 1);
            if (rowX0 >= rowX1) continue;
            const int xStart = rowX0 & ~1;
            const int blocks = std::min(maxMistBlocks, (rowX1 - xStart + 1) >> 1);
            const int dx0 = xStart - icx;
            // Sample horizontal falloff at the 2x2 block center (xStart + 0.5) to match yBlock + 0.5 and keep rx == 1 symmetric across odd/even icx.
            int f = remQ - (dx0 * (dx0 + 1) * invRx2Q + (invRx2Q >> 2));
            int df2 = -(4 * dx0 + 6) * invRx2Q;
            for (int k = 0; k < blocks; ++k, f += df2, df2 += ddf2) {
                if (f >= minF) {
                    const unsigned fq = static_cast<unsigned>(f) >> 10;
                    levels[k] = static_cast<std::uint16_t>((fq * fq * maxWeight) >> 12);
                } else {
                    levels[k] = 0;
                }
            }
            const int clampedX1 = std::min(rowX1, xStart + blocks * 2);
            auto* row = pixels + (yA - yOffset) * width;
            const auto* zRow = depth + (yA - yOffset) * width;
            for (int y = yA; y < yB; ++y, row += width, zRow += width) {
                blendMistRow<Native>(row, zRow, rowX0, clampedX1, xStart, levels, bayerPack[y & 3], puffZ, tintPacked);
            }
        }
    }

    void mistPuffPreparedNative(const QueuedMist& m) const;
    void mistPuffPreparedSwapped(const QueuedMist& m) const;

    template <bool Native>
    inline void mistPuffPrepared(const QueuedMist& m) const
    {
        if constexpr (Native) mistPuffPreparedNative(m);
        else mistPuffPreparedSwapped(m);
    }

    void mistPuff(Vec viewCenter, float radius, Color tint, float strength) const
    {
        if (queue) {
            queue->pushMist(viewCenter, radius, tint, strength);
            return;
        }
        QueuedMist m{};
        if (prepareMist(viewCenter, radius, tint, strength, m)) mistPuffPrepared<false>(m);
    }

    inline void replayPreparedGouraud(const PreparedGouraudFast& p) const
    {
        const bool longOnLeft = (p.flags & 1u) != 0;
        if (p.flags & 2u) {
            const int y0 = std::max<int>(p.yA, yBegin);
            const int y1 = std::min<int>(p.yB, yEnd);
            if (y0 < y1) {
                const int stepI = y0 - p.yA;
                int longX = p.longXFixedA;
                int shortX = p.shortX0;
                int zL = p.zL0;
                int rL = p.rL0;
                int gL = p.gL0;
                int bL = p.bL0;
                if (stepI != 0) {
                    const std::int64_t step = stepI;
                    longX = static_cast<int>(static_cast<std::int64_t>(longX) + step * p.longDxFixed);
                    shortX = static_cast<int>(static_cast<std::int64_t>(shortX) + step * p.shortDx0);
                    zL = static_cast<int>(static_cast<std::int64_t>(zL) + step * p.dzL0);
                    rL = static_cast<int>(static_cast<std::int64_t>(rL) + step * p.drL0);
                    gL = static_cast<int>(static_cast<std::int64_t>(gL) + step * p.dgL0);
                    bL = static_cast<int>(static_cast<std::int64_t>(bL) + step * p.dbL0);
                }
                const int rowOff = (y0 - yOffset) * width;
                const GouraudTrapFast trap{
                    pixels + rowOff, depth + rowOff, y1 - y0,
                    longOnLeft ? longX : shortX, longOnLeft ? p.longDxFixed : p.shortDx0,
                    longOnLeft ? shortX : longX, longOnLeft ? p.shortDx0 : p.longDxFixed,
                    zL, p.dzL0, p.dz,
                    rL, p.drL0, p.dr16,
                    gL, p.dgL0, p.dg,
                    bL, p.dbL0, p.db16,
                    p.drb
                };
                fillGouraudTrapezoidFastNative(trap);
            }
        }
        if (p.flags & 4u) {
            const int y0 = std::max<int>(p.yB, yBegin);
            const int y1 = std::min<int>(p.yC, yEnd);
            if (y0 < y1) {
                const int stepAI = y0 - p.yA;
                const int stepSI = y0 - p.yB;
                const int longX = stepAI == 0
                    ? p.longXFixedA
                    : static_cast<int>(static_cast<std::int64_t>(p.longXFixedA) +
                                       static_cast<std::int64_t>(stepAI) * p.longDxFixed);
                int shortX = p.shortX1;
                int zL = p.zL1;
                int rL = p.rL1;
                int gL = p.gL1;
                int bL = p.bL1;
                if (stepSI != 0) {
                    const std::int64_t stepS = stepSI;
                    shortX = static_cast<int>(static_cast<std::int64_t>(shortX) + stepS * p.shortDx1);
                    zL = static_cast<int>(static_cast<std::int64_t>(zL) + stepS * p.dzL1);
                    rL = static_cast<int>(static_cast<std::int64_t>(rL) + stepS * p.drL1);
                    gL = static_cast<int>(static_cast<std::int64_t>(gL) + stepS * p.dgL1);
                    bL = static_cast<int>(static_cast<std::int64_t>(bL) + stepS * p.dbL1);
                }
                const int rowOff = (y0 - yOffset) * width;
                const GouraudTrapFast trap{
                    pixels + rowOff, depth + rowOff, y1 - y0,
                    longOnLeft ? longX : shortX, longOnLeft ? p.longDxFixed : p.shortDx1,
                    longOnLeft ? shortX : longX, longOnLeft ? p.shortDx1 : p.longDxFixed,
                    zL, p.dzL1, p.dz,
                    rL, p.drL1, p.dr16,
                    gL, p.dgL1, p.dg,
                    bL, p.dbL1, p.db16,
                    p.drb
                };
                fillGouraudTrapezoidFastNative(trap);
            }
        }
    }

    void replayPhase0(const BandQueue& q, int band) const;

    void replayPhase(const BandQueue& q, int phase, int band) const
    {
        if (phase == 0) {
            replayPhase0(q, band);
            return;
        }
        for (std::uint16_t node = q.head1[band]; node != BandQueue::empty; node = q.commNodes[node].next) {
            const auto& tri = q.commTris[q.commNodes[node].tri];
            const RasterVertex a = BandQueue::unpackVertex(tri.a);
            const RasterVertex b = BandQueue::unpackVertex(tri.b);
            const RasterVertex c = BandQueue::unpackVertex(tri.c);
            if (tri.kind == 1) rasterizeFlatSorted(a, b, c, tri.payload);
            else if (tri.kind == 2) shadowRasterizeSorted<true>(a, b, c, tri.payload);
            else rasterizeGouraudSorted<true>(a, b, c);
        }
    }

    void replayMist(const BandQueue& q) const
    {
        for (std::uint16_t i = 0; i < q.mistCount; ++i) {
            const auto& m = q.mists[i];
            if (m.y1 <= yBegin || m.y0 >= yEnd) continue;
            mistPuffPrepared<true>(m);
        }
    }
};

}
