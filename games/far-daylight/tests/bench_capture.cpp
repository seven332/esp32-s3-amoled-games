#include "benchmark_suite.h"
#include "frame_profiler.h"
#include "view.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace {
using namespace far_daylight;

struct RgbImage {
    int w = 0;
    int h = 0;
    std::vector<std::uint8_t> rgb;

    RgbImage() = default;
    RgbImage(int widthPx, int heightPx, std::uint8_t fill = 0u)
        : w(widthPx),
          h(heightPx),
          rgb(static_cast<std::size_t>(widthPx) * static_cast<std::size_t>(heightPx) * 3u, fill)
    {
    }

    void setPixel(int x, int y, std::uint8_t r, std::uint8_t g, std::uint8_t b)
    {
        if (static_cast<unsigned>(x) >= static_cast<unsigned>(w) ||
            static_cast<unsigned>(y) >= static_cast<unsigned>(h)) {
            return;
        }
        const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                                 static_cast<std::size_t>(x)) * 3u;
        rgb[idx] = r;
        rgb[idx + 1u] = g;
        rgb[idx + 2u] = b;
    }

    void fillRect(int x0, int y0, int rw, int rh, std::uint8_t r, std::uint8_t g, std::uint8_t b)
    {
        const int x1 = std::min(w, x0 + rw);
        const int y1 = std::min(h, y0 + rh);
        for (int y = std::max(0, y0); y < y1; ++y) {
            for (int x = std::max(0, x0); x < x1; ++x) setPixel(x, y, r, g, b);
        }
    }

    void blit(const RgbImage& src, int dstX, int dstY)
    {
        for (int y = 0; y < src.h; ++y) {
            const int dy = dstY + y;
            if (static_cast<unsigned>(dy) >= static_cast<unsigned>(h)) continue;
            for (int x = 0; x < src.w; ++x) {
                const int dx = dstX + x;
                if (static_cast<unsigned>(dx) >= static_cast<unsigned>(w)) continue;
                const std::size_t sIdx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(src.w) +
                                          static_cast<std::size_t>(x)) * 3u;
                setPixel(dx, dy, src.rgb[sIdx], src.rgb[sIdx + 1u], src.rgb[sIdx + 2u]);
            }
        }
    }
};

inline void unpackPanelRgb565(std::uint16_t raw, std::uint8_t& r, std::uint8_t& g, std::uint8_t& b)
{
    const std::uint16_t p = __builtin_bswap16(raw);
    const unsigned r5 = (p >> 11) & 0x1fu;
    const unsigned g6 = (p >> 5) & 0x3fu;
    const unsigned b5 = p & 0x1fu;
    r = static_cast<std::uint8_t>((r5 << 3) | (r5 >> 2));
    g = static_cast<std::uint8_t>((g6 << 2) | (g6 >> 4));
    b = static_cast<std::uint8_t>((b5 << 3) | (b5 >> 2));
}

RgbImage frameToRgb(const std::uint16_t* panelPixels)
{
    RgbImage img(width, height);
    for (int i = 0; i < width * height; ++i) {
        unpackPanelRgb565(panelPixels[i],
                          img.rgb[static_cast<std::size_t>(i) * 3u],
                          img.rgb[static_cast<std::size_t>(i) * 3u + 1u],
                          img.rgb[static_cast<std::size_t>(i) * 3u + 2u]);
    }
    return img;
}

// Compact 5x7 uppercase/numeric bitmap font for self-contained contact-sheet & heatmap annotations.
std::array<std::uint8_t, 7> glyph5x7(char c)
{
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    switch (c) {
    case 'A': return {0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11};
    case 'B': return {0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e};
    case 'C': return {0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e};
    case 'D': return {0x1c, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1c};
    case 'E': return {0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f};
    case 'F': return {0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10};
    case 'G': return {0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0e};
    case 'H': return {0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11};
    case 'I': return {0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e};
    case 'J': return {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0c};
    case 'K': return {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
    case 'L': return {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f};
    case 'M': return {0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11};
    case 'N': return {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
    case 'O': return {0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e};
    case 'P': return {0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10};
    case 'Q': return {0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d};
    case 'R': return {0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11};
    case 'S': return {0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e};
    case 'T': return {0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
    case 'U': return {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e};
    case 'V': return {0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04};
    case 'W': return {0x11, 0x11, 0x11, 0x15, 0x15, 0x1b, 0x11};
    case 'X': return {0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11};
    case 'Y': return {0x11, 0x11, 0x0a, 0x04, 0x04, 0x04, 0x04};
    case 'Z': return {0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f};
    case '0': return {0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e};
    case '1': return {0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e};
    case '2': return {0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f};
    case '3': return {0x1e, 0x01, 0x01, 0x0e, 0x01, 0x01, 0x1e};
    case '4': return {0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02};
    case '5': return {0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e};
    case '6': return {0x0e, 0x10, 0x1e, 0x11, 0x11, 0x11, 0x0e};
    case '7': return {0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
    case '8': return {0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e};
    case '9': return {0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c};
    case '-': return {0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00};
    case '.': return {0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0c};
    case ':': return {0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00};
    case '/': return {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10};
    case '=': return {0x00, 0x00, 0x1f, 0x00, 0x1f, 0x00, 0x00};
    case '%': return {0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13};
    case '+': return {0x00, 0x04, 0x04, 0x1f, 0x04, 0x04, 0x00};
    case '>': return {0x10, 0x08, 0x04, 0x02, 0x04, 0x08, 0x10};
    default:  return {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    }
}

void drawText(RgbImage& img, int x, int y, const char* text,
              std::uint8_t r = 240u, std::uint8_t g = 244u, std::uint8_t b = 248u, int scale = 1)
{
    if (!text) return;
    int cx = x;
    for (const char* p = text; *p != '\0'; ++p) {
        const auto rows = glyph5x7(*p);
        for (int ry = 0; ry < 7; ++ry) {
            for (int rx = 0; rx < 5; ++rx) {
                if ((rows[static_cast<std::size_t>(ry)] & (0x10u >> rx)) != 0u) {
                    img.fillRect(cx + rx * scale, y + ry * scale, scale, scale, r, g, b);
                }
            }
        }
        cx += 6 * scale;
    }
}

std::uint32_t crc32Update(std::uint32_t crc, const std::uint8_t* data, std::size_t len)
{
    static const auto table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256u; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1u) ? (0xedb88320u ^ (c >> 1)) : (c >> 1);
            t[i] = c;
        }
        return t;
    }();
    for (std::size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ data[i]) & 0xffu] ^ (crc >> 8);
    }
    return crc;
}

void appendBe32(std::vector<std::uint8_t>& out, std::uint32_t v)
{
    out.push_back(static_cast<std::uint8_t>((v >> 24) & 0xffu));
    out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xffu));
    out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xffu));
    out.push_back(static_cast<std::uint8_t>(v & 0xffu));
}

void appendPngChunk(std::vector<std::uint8_t>& out, const char type[4],
                    const std::uint8_t* data, std::size_t len)
{
    appendBe32(out, static_cast<std::uint32_t>(len));
    const std::uint8_t typeBytes[4]{
        static_cast<std::uint8_t>(type[0]),
        static_cast<std::uint8_t>(type[1]),
        static_cast<std::uint8_t>(type[2]),
        static_cast<std::uint8_t>(type[3]),
    };
    out.insert(out.end(), typeBytes, typeBytes + 4);
    if (len > 0u) out.insert(out.end(), data, data + len);
    std::uint32_t crc = 0xffffffffu;
    crc = crc32Update(crc, typeBytes, 4u);
    if (len > 0u) crc = crc32Update(crc, data, len);
    appendBe32(out, crc ^ 0xffffffffu);
}

bool writePng(const std::filesystem::path& path, const RgbImage& img)
{
    if (img.w <= 0 || img.h <= 0) return false;
    const std::size_t rowBytes = static_cast<std::size_t>(img.w) * 3u;
    const std::size_t rawBytes = static_cast<std::size_t>(img.h) * (1u + rowBytes);
    std::vector<std::uint8_t> raw;
    raw.reserve(rawBytes);
    for (int y = 0; y < img.h; ++y) {
        raw.push_back(0u); // filter type 0 (None)
        const std::uint8_t* row = img.rgb.data() + static_cast<std::size_t>(y) * rowBytes;
        raw.insert(raw.end(), row, row + rowBytes);
    }

    // Standard RFC 1950 zlib stream with RFC 1951 stored (uncompressed) DEFLATE blocks.
    std::vector<std::uint8_t> zlib;
    zlib.reserve(raw.size() + (raw.size() / 65535u + 2u) * 5u + 6u);
    zlib.push_back(0x78u);
    zlib.push_back(0x01u);
    std::size_t offset = 0;
    while (offset < raw.size()) {
        const std::size_t chunk = std::min<std::size_t>(65535u, raw.size() - offset);
        const bool isFinal = (offset + chunk == raw.size());
        zlib.push_back(isFinal ? 0x01u : 0x00u);
        const auto len16 = static_cast<std::uint16_t>(chunk);
        const auto nlen16 = static_cast<std::uint16_t>(~len16);
        zlib.push_back(static_cast<std::uint8_t>(len16 & 0xffu));
        zlib.push_back(static_cast<std::uint8_t>((len16 >> 8) & 0xffu));
        zlib.push_back(static_cast<std::uint8_t>(nlen16 & 0xffu));
        zlib.push_back(static_cast<std::uint8_t>((nlen16 >> 8) & 0xffu));
        zlib.insert(zlib.end(), raw.begin() + static_cast<std::ptrdiff_t>(offset),
                    raw.begin() + static_cast<std::ptrdiff_t>(offset + chunk));
        offset += chunk;
    }
    std::uint32_t s1 = 1u;
    std::uint32_t s2 = 0u;
    for (std::uint8_t b : raw) {
        s1 = (s1 + b) % 65521u;
        s2 = (s2 + s1) % 65521u;
    }
    appendBe32(zlib, (s2 << 16) | s1);

    std::vector<std::uint8_t> png;
    png.reserve(zlib.size() + 64u);
    static constexpr std::uint8_t sig[8]{137u, 80u, 78u, 71u, 13u, 10u, 26u, 10u};
    png.insert(png.end(), sig, sig + 8);

    std::vector<std::uint8_t> ihdr;
    appendBe32(ihdr, static_cast<std::uint32_t>(img.w));
    appendBe32(ihdr, static_cast<std::uint32_t>(img.h));
    ihdr.push_back(8u); // bit depth
    ihdr.push_back(2u); // RGB
    ihdr.push_back(0u); // compression
    ihdr.push_back(0u); // filter
    ihdr.push_back(0u); // interlace
    appendPngChunk(png, "IHDR", ihdr.data(), ihdr.size());
    appendPngChunk(png, "IDAT", zlib.data(), zlib.size());
    appendPngChunk(png, "IEND", nullptr, 0u);

    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    out.close();
    return static_cast<bool>(out);
}

struct BodyCameraSnapshot {
    bool valid = false;
    BodyId worldId = 0;
    Vec posBody{};
    Vec rBody{};
    Vec uBody{};
    Vec fBody{};
};

BodyCameraSnapshot captureBodyCamera(const Survey& game, scene::RenderProfile::Mode mode)
{
    BodyCameraSnapshot snap{};
    if (mode != scene::RenderProfile::Mode::atmospheric || game.activeWorldCount() == 0u) return snap;
    const unsigned wi = game.planet();
    const auto& w = game.world(wi);
    const Vec f = game.forward();
    const Vec r = unit(cross(game.up(), f), {1.0f, 0.0f, 0.0f});
    const Vec u = cross(f, r);
    snap.valid = true;
    snap.worldId = w.id;
    snap.posBody = game.worldToBody(game.position() - w.center, wi);
    snap.rBody = game.worldToBody(r, wi);
    snap.uBody = game.worldToBody(u, wi);
    snap.fBody = game.worldToBody(f, wi);
    return snap;
}

double computeRgbMad(const std::uint16_t* prevPx, const std::uint16_t* curPx)
{
    std::uint64_t sumAbs = 0;
    constexpr int total = width * height;
    for (int i = 0; i < total; ++i) {
        std::uint8_t r0, g0, b0, r1, g1, b1;
        unpackPanelRgb565(prevPx[i], r0, g0, b0);
        unpackPanelRgb565(curPx[i], r1, g1, b1);
        const int dr = std::abs(static_cast<int>(r1) - static_cast<int>(r0));
        const int dg = std::abs(static_cast<int>(g1) - static_cast<int>(g0));
        const int db = std::abs(static_cast<int>(b1) - static_cast<int>(b0));
        sumAbs += static_cast<std::uint64_t>(dr + dg + db);
    }
    return static_cast<double>(sumAbs) / (3.0 * static_cast<double>(total));
}

RgbImage buildPopStrip(const std::uint16_t* prevPx, const std::uint16_t* curPx,
                       const char* sceneId, unsigned frameIdx, double mad, double popRatio)
{
    constexpr int headerH = 20;
    RgbImage strip(width * 3, height + headerH, 16u);
    const RgbImage imgPrev = frameToRgb(prevPx);
    const RgbImage imgCur = frameToRgb(curPx);
    RgbImage diffImg(width, height, 0u);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int i = y * width + x;
            std::uint8_t r0, g0, b0, r1, g1, b1;
            unpackPanelRgb565(prevPx[i], r0, g0, b0);
            unpackPanelRgb565(curPx[i], r1, g1, b1);
            const int dr = std::abs(static_cast<int>(r1) - static_cast<int>(r0));
            const int dg = std::abs(static_cast<int>(g1) - static_cast<int>(g0));
            const int db = std::abs(static_cast<int>(b1) - static_cast<int>(b0));
            const int m = std::min(255, ((dr + dg + db) * 4) / 3);
            const std::uint8_t hr = static_cast<std::uint8_t>(std::min(255, m * 2));
            const std::uint8_t hg = static_cast<std::uint8_t>(m > 96 ? std::min(255, (m - 96) * 2) : (m / 3));
            const std::uint8_t hb = static_cast<std::uint8_t>(m > 192 ? std::min(255, (m - 192) * 4) : 24);
            diffImg.setPixel(x, y, hr, hg, hb);
        }
    }
    strip.blit(imgPrev, 0, headerH);
    strip.blit(imgCur, width, headerH);
    strip.blit(diffImg, width * 2, headerH);

    char label[96];
    std::snprintf(label, sizeof(label), "%s F%04u PREV", sceneId, frameIdx > 0u ? frameIdx - 1u : 0u);
    drawText(strip, 8, 6, label);
    std::snprintf(label, sizeof(label), "F%04u CUR", frameIdx);
    drawText(strip, width + 8, 6, label);
    std::snprintf(label, sizeof(label), "4X DIFF MAD=%.2f RATIO=%.2f", mad, popRatio);
    drawText(strip, width * 2 + 8, 6, label);
    return strip;
}

struct DriftStats {
    std::uint32_t validPixels = 0;
    double p95M = 0.0;
    double maxM = 0.0;
    double over05Pct = 0.0;
};

bool isSilhouettePixel(const std::uint16_t* depth, int x, int y)
{
    const std::uint16_t c = depth[y * width + x];
    if (c == 0u) return true;
    const float zc = scene::depthScale / static_cast<float>(c);
    const float limit = zc * 0.12f + 0.25f;
    static constexpr int dirs[12][2]{
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-1, -1}, {1, -1}, {-1, 1}, {1, 1},
        {-2, 0}, {2, 0}, {0, -2}, {0, 2},
    };
    for (const auto& d : dirs) {
        const std::uint16_t nb = depth[(y + d[1]) * width + (x + d[0])];
        if (nb == 0u) return true;
        const float zn = scene::depthScale / static_cast<float>(nb);
        if (std::abs(zn - zc) > limit) return true;
    }
    return false;
}

// Reproject planet-body-frame 3D surface points from prevDepth into curDepth to isolate
// non-rigid terrain geometry morphing/swimming from rigid camera motion and planet spin.
DriftStats computeTerrainDrift(const BodyCameraSnapshot& prevCam, const std::uint16_t* prevDepth,
                               const BodyCameraSnapshot& curCam, const std::uint16_t* curDepth,
                               std::vector<float>* outCurHeatmapM = nullptr)
{
    DriftStats stats{};
    if (!prevCam.valid || !curCam.valid || prevCam.worldId != curCam.worldId) return stats;
    if (outCurHeatmapM) outCurHeatmapM->assign(static_cast<std::size_t>(width) * height, 0.0f);

    std::vector<float> errs;
    errs.reserve(static_cast<std::size_t>(width) * height / 2u);
    std::uint32_t over05 = 0u;
    float maxM = 0.0f;

    for (int y = 2; y < height - 2; ++y) {
        for (int x = 2; x < width - 2; ++x) {
            const std::uint16_t zPrev16 = prevDepth[y * width + x];
            if (zPrev16 < 100u || zPrev16 >= 65500u) continue; // range [0.244 m, 160 m]
            const float prevZ = scene::depthScale / static_cast<float>(zPrev16);
            if (prevZ < 2.0f || prevZ > 160.0f) continue;
            if (isSilhouettePixel(prevDepth, x, y)) continue;

            const float px = static_cast<float>(x) + 0.5f;
            const float py = static_cast<float>(y) + 0.5f;
            const float prevX = (px - static_cast<float>(width) * 0.5f) * scene::pixelAngle * prevZ;
            const float prevY = (static_cast<float>(height) * 0.5f - py) * scene::pixelAngle * prevZ;
            const Vec bodyP = prevCam.posBody + prevCam.rBody * prevX + prevCam.uBody * prevY +
                              prevCam.fBody * prevZ;

            const Vec rel = bodyP - curCam.posBody;
            const float expZ = dot(rel, curCam.fBody);
            if (expZ < 2.0f || expZ > 160.0f) continue;
            const float expX = dot(rel, curCam.rBody);
            const float expY = dot(rel, curCam.uBody);
            const float sx = static_cast<float>(width) * 0.5f + expX * scene::focal / expZ;
            const float sy = static_cast<float>(height) * 0.5f - expY * scene::focal / expZ;
            const int cx = static_cast<int>(std::floor(sx));
            const int cy = static_cast<int>(std::floor(sy));
            if (cx < 2 || cx >= width - 2 || cy < 2 || cy >= height - 2) continue;

            const std::uint16_t zCurCenter = curDepth[cy * width + cx];
            if (zCurCenter < 100u || zCurCenter >= 65500u) continue;
            if (isSilhouettePixel(curDepth, cx, cy)) continue;

            // Take minimum depth discrepancy in 3x3 neighborhood to cancel sub-pixel rasterization jitter.
            float bestRawErr = 1e9f;
            float bestActualZ = 0.0f;
            bool anyValid = false;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const std::uint16_t zc16 = curDepth[(cy + dy) * width + (cx + dx)];
                    if (zc16 < 80u || zc16 >= 65500u) continue;
                    const float actZ = scene::depthScale / static_cast<float>(zc16);
                    const float diff = std::abs(actZ - expZ);
                    if (diff < bestRawErr) {
                        bestRawErr = diff;
                        bestActualZ = actZ;
                        anyValid = true;
                    }
                }
            }
            if (!anyValid) continue;
            // Reject obvious foreground occlusion / disocclusion jumps where a separate hill intervenes.
            if (bestActualZ < expZ * 0.70f || bestActualZ > expZ * 1.45f) continue;

            // Subtract 1.5-LSB inverse-depth quantization floor so distant finite precision never false-triggers.
            const float quantFloorM = 1.5f * (expZ * expZ) / scene::depthScale;
            const float netErrM = std::max(0.0f, bestRawErr - quantFloorM);
            errs.push_back(netErrM);
            if (netErrM > 0.5f) ++over05;
            if (netErrM > maxM) maxM = netErrM;
            if (outCurHeatmapM) {
                float& cell = (*outCurHeatmapM)[static_cast<std::size_t>(cy) * width + static_cast<std::size_t>(cx)];
                if (netErrM > cell) cell = netErrM;
            }
        }
    }

    if (errs.empty()) return stats;
    std::sort(errs.begin(), errs.end());
    const std::size_t idx95 = std::min(errs.size() - 1u, (errs.size() * 95u) / 100u);
    stats.validPixels = static_cast<std::uint32_t>(errs.size());
    stats.p95M = static_cast<double>(errs[idx95]);
    stats.maxM = static_cast<double>(maxM);
    stats.over05Pct = static_cast<double>(over05) * 100.0 / static_cast<double>(errs.size());
    return stats;
}

RgbImage buildDriftStrip(const std::uint16_t* prevPx, const std::uint16_t* curPx,
                         const std::vector<float>& heatmapM, const char* sceneId,
                         unsigned prevFrameIdx, unsigned curFrameIdx, const DriftStats& st)
{
    constexpr int headerH = 20;
    RgbImage strip(width * 3, height + headerH, 16u);
    const RgbImage imgPrev = frameToRgb(prevPx);
    const RgbImage imgCur = frameToRgb(curPx);
    RgbImage overlay(width, height, 0u);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int i = y * width + x;
            const std::size_t rgbIdx = static_cast<std::size_t>(i) * 3u;
            const int gray = (static_cast<int>(imgCur.rgb[rgbIdx]) +
                              static_cast<int>(imgCur.rgb[rgbIdx + 1u]) +
                              static_cast<int>(imgCur.rgb[rgbIdx + 2u])) / 6;
            const float m = heatmapM[static_cast<std::size_t>(i)];
            std::uint8_t r = static_cast<std::uint8_t>(gray);
            std::uint8_t g = static_cast<std::uint8_t>(gray);
            std::uint8_t b = static_cast<std::uint8_t>(gray);
            if (m > 0.25f) {
                if (m < 1.0f) {
                    const float t = (m - 0.25f) / 0.75f;
                    r = static_cast<std::uint8_t>(gray + static_cast<int>((245 - gray) * t));
                    g = static_cast<std::uint8_t>(gray + static_cast<int>((210 - gray) * t));
                    b = static_cast<std::uint8_t>(gray * (1.0f - t));
                } else if (m < 3.0f) {
                    const float t = (m - 1.0f) / 2.0f;
                    r = 255u;
                    g = static_cast<std::uint8_t>(210.0f * (1.0f - t));
                    b = 0u;
                } else {
                    const float t = std::min(1.0f, (m - 3.0f) / 4.0f);
                    r = 255u;
                    g = static_cast<std::uint8_t>(40.0f * t);
                    b = static_cast<std::uint8_t>(180.0f + 75.0f * t);
                }
            }
            overlay.setPixel(x, y, r, g, b);
        }
    }
    strip.blit(imgPrev, 0, headerH);
    strip.blit(imgCur, width, headerH);
    strip.blit(overlay, width * 2, headerH);

    char label[96];
    std::snprintf(label, sizeof(label), "%s F%04u", sceneId, prevFrameIdx);
    drawText(strip, 8, 6, label);
    std::snprintf(label, sizeof(label), "F%04u", curFrameIdx);
    drawText(strip, width + 8, 6, label);
    std::snprintf(label, sizeof(label), "3D DRIFT P95=%.2fM MAX=%.2fM >0.5M=%.1f%%",
                  st.p95M, st.maxM, st.over05Pct);
    drawText(strip, width * 2 + 8, 6, label);
    return strip;
}

double localBaselineMad(const std::vector<double>& mads, std::size_t idx)
{
    std::vector<double> nbrs;
    for (int d : {-2, -1, 1, 2}) {
        const auto ni = static_cast<int>(idx) + d;
        if (ni >= 1 && ni < static_cast<int>(mads.size())) {
            nbrs.push_back(mads[static_cast<std::size_t>(ni)]);
        }
    }
    if (nbrs.empty()) return std::max(1.5, mads[idx]);
    std::sort(nbrs.begin(), nbrs.end());
    return std::max(1.5, nbrs[nbrs.size() / 2u]);
}

void printUsage(const char* prog)
{
    std::printf(
        "Usage: %s [--out <dir>] [--scene <id|all>] [--no-png] [--parity]\n"
        "  --out <dir>     Output directory for PNG screenshots & heatmaps (default: bench-out)\n"
        "  --scene <id>    Run one scene ID (e.g. A-WALK) or 'all' (default: all)\n"
        "  --no-png        Run analysis and print summary table without writing PNG files\n"
        "  --parity        Verify bit-exact View::draw == View::drawDirect on sampled frames\n",
        prog);
}

} // namespace

int main(int argc, char** argv)
{
    std::filesystem::path outDir = "bench-out";
    std::string sceneFilter = "all";
    bool writePngs = true;
    bool checkParity = false;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            outDir = argv[++i];
        } else if (std::strcmp(argv[i], "--scene") == 0 && i + 1 < argc) {
            sceneFilter = argv[++i];
        } else if (std::strcmp(argv[i], "--no-png") == 0) {
            writePngs = false;
        } else if (std::strcmp(argv[i], "--parity") == 0) {
            checkParity = true;
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return 2;
        }
    }

    std::vector<unsigned> selectedScenes;
    if (sceneFilter == "all") {
        for (unsigned i = 0; i < BenchmarkRunner::sceneCount(); ++i) selectedScenes.push_back(i);
    } else {
        const int idx = BenchmarkRunner::findSceneById(sceneFilter.c_str());
        if (idx < 0) {
            std::fprintf(stderr, "Unknown scene id: %s\n", sceneFilter.c_str());
            return 2;
        }
        selectedScenes.push_back(static_cast<unsigned>(idx));
    }

    if (writePngs) {
        std::error_code ec;
        std::filesystem::create_directories(outDir, ec);
        if (ec) {
            std::fprintf(stderr, "Failed to create output dir %s: %s\n",
                         outDir.string().c_str(), ec.message().c_str());
            return 1;
        }
    }

    auto space = std::make_unique<SpaceMaps>();
    auto view = std::make_unique<View>(*space);
    // Isolate --parity drawDirect() on a copied pre-frame SpaceMaps so checking parity never
    // advances incremental baking inside the primary benchmark SpaceMaps state.
    std::unique_ptr<SpaceMaps> paritySpace;
    std::unique_ptr<View> parityView;
    if (checkParity) {
        paritySpace = std::make_unique<SpaceMaps>();
        parityView = std::make_unique<View>(*paritySpace);
    }
    Survey game;
    BenchmarkRunner runner;

    std::vector<std::uint16_t> parityFb(width * height);
    std::vector<std::uint16_t> parityDepth(width * height);

    // Overview contact sheet when capturing all canonical scenes (4 columns x ceil(N / 4) rows).
    const bool buildOverview = writePngs && selectedScenes.size() == BenchmarkRunner::sceneCount();
    constexpr unsigned ovCols = 4u;
    const unsigned ovRows = (BenchmarkRunner::sceneCount() + ovCols - 1u) / ovCols;
    constexpr int ovHeaderH = 18;
    RgbImage overview(buildOverview ? width * static_cast<int>(ovCols) : 1,
                      buildOverview ? (height + ovHeaderH) * static_cast<int>(ovRows) : 1, 14u);

    std::printf(
        "%-10s | %5s | %11s | %7s %7s %6s | %8s %7s | %8s %8s %7s | %s\n",
        "SCENE", "FRMS", "MODES(s/a/c)", "MAD_AVG", "POP_MAX", "POP_F",
        "D1_P95m", "D1_MAXm", "D15_P95m", "D15_MAXm", "D15>0.5", "PARITY/OVF");
    std::printf(
        "-----------+-------+-------------+------------------------+------------------+---------------------------+-----------\n");

    bool anyParityFailure = false;
    bool anyOverflow = false;
    bool anyWriteFailure = false;
    auto savePngChecked = [&](const std::filesystem::path& path, const RgbImage& img) {
        if (!writePng(path, img)) {
            std::fprintf(stderr, "ERROR: failed to write PNG %s\n", path.string().c_str());
            anyWriteFailure = true;
        }
    };

    for (std::size_t siPos = 0; siPos < selectedScenes.size(); ++siPos) {
        const unsigned si = selectedScenes[siPos];
        runner.beginScene(si, game, space.get());
        const auto& spec = runner.currentSpec();
        const unsigned nMeas = spec.measureFrames;

        std::vector<std::vector<std::uint16_t>> frames(nMeas, std::vector<std::uint16_t>(width * height));
        std::vector<std::vector<std::uint16_t>> depths;
        std::vector<BodyCameraSnapshot> bodyCams;
        if (spec.checkTerrainDrift) {
            depths.assign(nMeas, std::vector<std::uint16_t>(width * height));
            bodyCams.resize(nMeas);
        }

        std::vector<std::uint16_t> scratchFb(width * height);
        std::vector<std::uint16_t> scratchDepth(width * height);

        unsigned spaceFrames = 0u, atmoFrames = 0u, cloudFrames = 0u;
        unsigned overflowFrames = 0u;
        unsigned parityMismatches = 0u;

        while (!runner.sceneComplete()) {
            runner.stepFrame(game);
            const bool measuring = runner.inMeasure();
            const unsigned mf = runner.measureFrameIndex();

            std::uint16_t* const fbPtr = measuring ? frames[mf].data() : scratchFb.data();
            std::uint16_t* const depthPtr =
                (measuring && spec.checkTerrainDrift) ? depths[mf].data() : scratchDepth.data();
            const bool keepDepth = measuring && spec.checkTerrainDrift;

            const bool doParity =
                measuring && checkParity && (mf == 0u || mf == nMeas / 2u || mf + 1u == nMeas);
            if (doParity) *paritySpace = *space;

            scene::RenderProfile prof{};
            view->draw(game, fbPtr, depthPtr, keepDepth, &prof);
            if (measuring) {
                if (prof.mode == scene::RenderProfile::Mode::space) ++spaceFrames;
                else if (prof.mode == scene::RenderProfile::Mode::atmospheric) ++atmoFrames;
                else if (prof.mode == scene::RenderProfile::Mode::cloudOpaque) ++cloudFrames;
                if (view->lastBandOverflowed()) {
                    ++overflowFrames;
                    anyOverflow = true;
                }
                if (spec.checkTerrainDrift) {
                    bodyCams[mf] = captureBodyCamera(game, prof.mode);
                }
                if (doParity) {
                    parityView->drawDirect(game, parityFb.data(), parityDepth.data());
                    if (std::memcmp(fbPtr, parityFb.data(), sizeof(std::uint16_t) * width * height) != 0) {
                        ++parityMismatches;
                        anyParityFailure = true;
                    }
                }
            }
            runner.advanceFrame();
        }

        // Temporal RGB MAD & pop ratio analysis.
        std::vector<double> mads(nMeas, 0.0);
        double madSum = 0.0;
        for (unsigned f = 1u; f < nMeas; ++f) {
            const double mad = computeRgbMad(frames[f - 1u].data(), frames[f].data());
            mads[f] = mad;
            madSum += mad;
        }
        const double madAvg = nMeas > 1u ? madSum / static_cast<double>(nMeas - 1u) : 0.0;

        struct PopCand {
            unsigned frame = 0;
            double mad = 0.0;
            double ratio = 0.0;
        };
        std::vector<PopCand> pops;
        for (unsigned f = 1u; f < nMeas; ++f) {
            const double base = localBaselineMad(mads, f);
            pops.push_back({f, mads[f], mads[f] / base});
        }
        std::sort(pops.begin(), pops.end(), [](const PopCand& a, const PopCand& b) {
            if (std::abs(a.ratio - b.ratio) > 1e-6) return a.ratio > b.ratio;
            return a.mad > b.mad;
        });

        // 3D body-frame terrain-drift analysis (delta = 1 frame and delta = 15 frames = 0.5 s).
        double worstD1P95 = 0.0, worstD1Max = 0.0;
        double worstD15P95 = 0.0, worstD15Max = 0.0, worstD15Over05 = 0.0;
        unsigned worstD15Frame = 0u;
        DriftStats worstD15Stats{};
        constexpr unsigned longStep = 15u;

        if (spec.checkTerrainDrift) {
            for (unsigned f = 1u; f < nMeas; ++f) {
                const auto d1 = computeTerrainDrift(bodyCams[f - 1u], depths[f - 1u].data(),
                                                    bodyCams[f], depths[f].data());
                if (d1.validPixels >= 200u) {
                    worstD1P95 = std::max(worstD1P95, d1.p95M);
                    worstD1Max = std::max(worstD1Max, d1.maxM);
                }
            }
            for (unsigned f = longStep; f < nMeas; ++f) {
                const auto d15 = computeTerrainDrift(bodyCams[f - longStep], depths[f - longStep].data(),
                                                     bodyCams[f], depths[f].data());
                if (d15.validPixels >= 200u) {
                    const bool better =
                        (worstD15Stats.validPixels == 0u) ||
                        (d15.p95M > worstD15P95 + 1e-6) ||
                        (std::abs(d15.p95M - worstD15P95) <= 1e-6 &&
                         (d15.over05Pct > worstD15Over05 + 1e-6 ||
                          (std::abs(d15.over05Pct - worstD15Over05) <= 1e-6 && d15.maxM > worstD15Max)));
                    if (better) {
                        worstD15P95 = d15.p95M;
                        worstD15Max = d15.maxM;
                        worstD15Over05 = d15.over05Pct;
                        worstD15Frame = f;
                        worstD15Stats = d15;
                    }
                }
            }
        }

        const double topPopRatio = pops.empty() ? 0.0 : pops[0].ratio;
        const unsigned topPopFrame = pops.empty() ? 0u : pops[0].frame;

        if (spec.checkTerrainDrift) {
            std::printf(
                "%-10s | %5u | %3u/%3u/%3u | %7.2f %7.2f f%04u | %7.2fm %6.2fm | %7.2fm %7.2fm %6.1f%% | %s/%s\n",
                spec.id, nMeas, spaceFrames, atmoFrames, cloudFrames,
                madAvg, topPopRatio, topPopFrame,
                worstD1P95, worstD1Max,
                worstD15P95, worstD15Max, worstD15Over05,
                checkParity ? (parityMismatches == 0u ? "OK" : "FAIL") : "-",
                overflowFrames == 0u ? "OK" : "OVF");
        } else {
            std::printf(
                "%-10s | %5u | %3u/%3u/%3u | %7.2f %7.2f f%04u | %8s %7s | %8s %8s %7s | %s/%s\n",
                spec.id, nMeas, spaceFrames, atmoFrames, cloudFrames,
                madAvg, topPopRatio, topPopFrame,
                "-", "-", "-", "-", "-",
                checkParity ? (parityMismatches == 0u ? "OK" : "FAIL") : "-",
                overflowFrames == 0u ? "OK" : "OVF");
        }

        if (writePngs) {
            // 1. Keyframes strip (5 evenly spaced frames).
            constexpr int kfCount = 5;
            constexpr int kfHeader = 18;
            RgbImage kfStrip(width * kfCount, height + kfHeader, 14u);
            for (int k = 0; k < kfCount; ++k) {
                const unsigned fi = (nMeas > 1u)
                    ? static_cast<unsigned>((static_cast<std::uint64_t>(k) * (nMeas - 1u)) / (kfCount - 1))
                    : 0u;
                kfStrip.blit(frameToRgb(frames[fi].data()), k * width, kfHeader);
                char lbl[48];
                std::snprintf(lbl, sizeof(lbl), "%s F%04u", spec.id, fi);
                drawText(kfStrip, k * width + 8, 5, lbl);
            }
            savePngChecked(outDir / (std::string(spec.id) + "_keyframes.png"), kfStrip);

            // 2. Top-2 temporal RGB pop strips.
            const std::size_t popExport = std::min<std::size_t>(2u, pops.size());
            for (std::size_t p = 0; p < popExport; ++p) {
                const unsigned pf = pops[p].frame;
                const RgbImage popImg = buildPopStrip(frames[pf - 1u].data(), frames[pf].data(),
                                                      spec.id, pf, pops[p].mad, pops[p].ratio);
                char fname[64];
                std::snprintf(fname, sizeof(fname), "%s_pop%zu_f%04u.png", spec.id, p + 1u, pf);
                savePngChecked(outDir / fname, popImg);
            }

            // 3. Worst 0.5 s (15-frame) 3D terrain-drift heatmap strip for atmospheric scenes.
            if (spec.checkTerrainDrift && worstD15Frame >= longStep && worstD15Stats.validPixels >= 200u) {
                std::vector<float> heatmapM;
                const auto recomputed = computeTerrainDrift(
                    bodyCams[worstD15Frame - longStep], depths[worstD15Frame - longStep].data(),
                    bodyCams[worstD15Frame], depths[worstD15Frame].data(), &heatmapM);
                const RgbImage driftImg = buildDriftStrip(
                    frames[worstD15Frame - longStep].data(), frames[worstD15Frame].data(),
                    heatmapM, spec.id, worstD15Frame - longStep, worstD15Frame, recomputed);
                char fname[64];
                std::snprintf(fname, sizeof(fname), "%s_drift_f%04u.png", spec.id, worstD15Frame);
                savePngChecked(outDir / fname, driftImg);
            }

            // 4. Add representative middle frame to overview contact sheet.
            if (buildOverview) {
                const int col = static_cast<int>(si % ovCols);
                const int row = static_cast<int>(si / ovCols);
                const unsigned repFrame = (std::strcmp(spec.id, "T1-CLOUD") == 0) ? (nMeas / 3u)
                                        : (std::strcmp(spec.id, "A3-ICEMIST") == 0 ? (nMeas - 1u) : (nMeas / 2u));
                const int ox = col * width;
                const int oy = row * (height + ovHeaderH);
                overview.blit(frameToRgb(frames[repFrame].data()), ox, oy + ovHeaderH);
                char lbl[64];
                if (spec.checkTerrainDrift) {
                    std::snprintf(lbl, sizeof(lbl), "%s POP=%.1f DRFT=%.2fM",
                                  spec.id, topPopRatio, worstD15P95);
                } else {
                    std::snprintf(lbl, sizeof(lbl), "%s POP=%.1f MAD=%.1f",
                                  spec.id, topPopRatio, madAvg);
                }
                drawText(overview, ox + 6, oy + 5, lbl);
            }
        }
    }

    if (buildOverview) {
        savePngChecked(outDir / "overview.png", overview);
    }

    if (writePngs && !anyWriteFailure) {
        std::printf("\nWrote PNG artifacts to %s\n", outDir.string().c_str());
    }
    if (anyParityFailure || anyOverflow || anyWriteFailure) {
        std::fprintf(stderr, "ERROR: parityFailure=%d bandOverflow=%d writeFailure=%d\n",
                     anyParityFailure ? 1 : 0, anyOverflow ? 1 : 0, anyWriteFailure ? 1 : 0);
        return 1;
    }
    return 0;
}
