#include "survey.h"
#include <cmath>
#include <cstring>

namespace far_daylight {
namespace {
bool isFiniteVec(Vec v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::uint32_t crc32Ieee(const std::uint8_t* data, std::size_t size)
{
    std::uint32_t crc = 0xffffffffu;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            const std::uint32_t mask = static_cast<std::uint32_t>(-static_cast<std::int32_t>(crc & 1u));
            crc = (crc >> 1) ^ (0xedb88320u & mask);
        }
    }
    return ~crc;
}

void writeU16LE(std::uint8_t* dst, std::uint16_t v)
{
    dst[0] = static_cast<std::uint8_t>(v & 0xffu);
    dst[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
}

void writeU32LE(std::uint8_t* dst, std::uint32_t v)
{
    dst[0] = static_cast<std::uint8_t>(v & 0xffu);
    dst[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
    dst[2] = static_cast<std::uint8_t>((v >> 16) & 0xffu);
    dst[3] = static_cast<std::uint8_t>((v >> 24) & 0xffu);
}

void writeU64LE(std::uint8_t* dst, std::uint64_t v)
{
    writeU32LE(dst, static_cast<std::uint32_t>(v & 0xffffffffu));
    writeU32LE(dst + 4, static_cast<std::uint32_t>(v >> 32));
}

void writeI64LE(std::uint8_t* dst, std::int64_t v)
{
    writeU64LE(dst, static_cast<std::uint64_t>(v));
}

void writeF32LE(std::uint8_t* dst, float v)
{
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    writeU32LE(dst, bits);
}

void writeF64LE(std::uint8_t* dst, double v)
{
    const double clean = (v == 0.0) ? 0.0 : v;
    std::uint64_t bits = 0;
    std::memcpy(&bits, &clean, sizeof(bits));
    writeU64LE(dst, bits);
}

std::uint16_t readU16LE(const std::uint8_t* src)
{
    return static_cast<std::uint16_t>(src[0]) | (static_cast<std::uint16_t>(src[1]) << 8);
}

std::uint32_t readU32LE(const std::uint8_t* src)
{
    return static_cast<std::uint32_t>(src[0]) |
           (static_cast<std::uint32_t>(src[1]) << 8) |
           (static_cast<std::uint32_t>(src[2]) << 16) |
           (static_cast<std::uint32_t>(src[3]) << 24);
}

std::uint64_t readU64LE(const std::uint8_t* src)
{
    return static_cast<std::uint64_t>(readU32LE(src)) |
           (static_cast<std::uint64_t>(readU32LE(src + 4)) << 32);
}

std::int64_t readI64LE(const std::uint8_t* src)
{
    return static_cast<std::int64_t>(readU64LE(src));
}

float readF32LE(const std::uint8_t* src)
{
    const std::uint32_t bits = readU32LE(src);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

double readF64LE(const std::uint8_t* src)
{
    const std::uint64_t bits = readU64LE(src);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}
} // namespace

namespace detail {
bool validClockSeconds(double s)
{
    return std::isfinite(s) && s >= 0.0 && s <= maxSavedClockSeconds;
}

bool validLandingPose(const LandingPose& pose)
{
    if (pose.worldId == 0ull || !isFiniteVec(pose.normal) || !isFiniteVec(pose.forward)) return false;
    const float nLen = magnitude(pose.normal);
    const float fLen = magnitude(pose.forward);
    if (!(nLen > 0.9f && nLen < 1.1f && fLen > 0.9f && fLen < 1.1f)) return false;
    const Vec n = pose.normal * (1.0f / nLen);
    const Vec f = pose.forward * (1.0f / fLen);
    return std::abs(dot(f, n)) < 0.98f;
}

bool validDiscoveryTable(unsigned count, const std::array<BodyId, maxDiscoveryRecords>& ids,
                         const std::array<std::uint8_t, maxDiscoveryRecords>& flags)
{
    if (count > maxDiscoveryRecords) return false;
    for (unsigned i = 0; i < count; ++i) {
        if (ids[i] == 0ull) return false;
        if (flags[i] == 0u || (flags[i] & ~7u) != 0u) return false;
        for (unsigned j = 0; j < i; ++j) {
            if (ids[j] == ids[i]) return false;
        }
    }
    return true;
}
} // namespace detail

std::size_t encodeUniverseSave(const UniverseSave& save, std::uint8_t* out, std::size_t capacity)
{
    if (!out || save.genVersion != currentGenVersion) return 0;
    if (!detail::validClockSeconds(save.clockSeconds)) return 0;
    if (!detail::validDiscoveryTable(save.recordCount, save.recordIds, save.recordFlags)) return 0;
    if (save.hasLanding && !detail::validLandingPose(save.landing)) return 0;
    constexpr std::size_t headerBytes = 88u;
    const std::size_t payloadBytes = headerBytes + static_cast<std::size_t>(save.recordCount) * 9u;
    const std::size_t totalBytes = payloadBytes + 4u;
    if (capacity < totalBytes) return 0;

    writeU32LE(out + 0, universeSaveMagic);
    writeU32LE(out + 4, universeSaveVersion);
    writeU64LE(out + 8, save.universeSeed);
    writeU32LE(out + 16, save.genVersion);
    out[20] = save.hasLanding ? 1u : 0u;
    out[21] = static_cast<std::uint8_t>(save.recordCount);
    writeU16LE(out + 22, 0u);
    if (save.hasLanding) {
        const Vec n = unit(save.landing.normal);
        const Vec f = unit(save.landing.forward);
        writeI64LE(out + 24, save.landing.sector.x);
        writeI64LE(out + 32, save.landing.sector.y);
        writeI64LE(out + 40, save.landing.sector.z);
        writeU64LE(out + 48, save.landing.worldId);
        writeF32LE(out + 56, n.x);
        writeF32LE(out + 60, n.y);
        writeF32LE(out + 64, n.z);
        writeF32LE(out + 68, f.x);
        writeF32LE(out + 72, f.y);
        writeF32LE(out + 76, f.z);
    } else {
        std::memset(out + 24, 0, 56);
    }
    writeF64LE(out + 80, save.clockSeconds);
    for (unsigned i = 0; i < save.recordCount; ++i) {
        const std::size_t off = headerBytes + static_cast<std::size_t>(i) * 9u;
        writeU64LE(out + off, save.recordIds[i]);
        out[off + 8] = save.recordFlags[i];
    }
    writeU32LE(out + payloadBytes, crc32Ieee(out, payloadBytes));
    return totalBytes;
}

bool decodeUniverseSave(const std::uint8_t* data, std::size_t size, UniverseSave& out)
{
    if (!data || size < minUniverseSaveBytes || size > maxUniverseSaveBytes) return false;
    if (readU32LE(data + 0) != universeSaveMagic) return false;
    if (readU32LE(data + 4) != universeSaveVersion) return false;
    const std::uint8_t flags = data[20];
    const unsigned count = data[21];
    const std::uint16_t reserved = readU16LE(data + 22);
    if ((flags & ~1u) != 0u || reserved != 0u || count > maxDiscoveryRecords) return false;
    constexpr std::size_t headerBytes = 88u;
    const std::size_t payloadBytes = headerBytes + static_cast<std::size_t>(count) * 9u;
    if (size != payloadBytes + 4u) return false;
    if (readU32LE(data + payloadBytes) != crc32Ieee(data, payloadBytes)) return false;

    const std::uint32_t genVersion = readU32LE(data + 16);
    if (genVersion != currentGenVersion) return false;

    const double clockSeconds = readF64LE(data + 80);
    if (!detail::validClockSeconds(clockSeconds)) return false;

    const bool hasLanding = (flags & 1u) != 0u;
    LandingPose landing{};
    if (hasLanding) {
        landing.sector.x = readI64LE(data + 24);
        landing.sector.y = readI64LE(data + 32);
        landing.sector.z = readI64LE(data + 40);
        landing.worldId = readU64LE(data + 48);
        landing.normal = {readF32LE(data + 56), readF32LE(data + 60), readF32LE(data + 64)};
        landing.forward = {readF32LE(data + 68), readF32LE(data + 72), readF32LE(data + 76)};
        if (!detail::validLandingPose(landing)) return false;
    }

    // Validate all discovery records in-place from wire bytes before mutating out (zero stack buffer).
    for (unsigned i = 0; i < count; ++i) {
        const std::size_t off = headerBytes + static_cast<std::size_t>(i) * 9u;
        const BodyId id = readU64LE(data + off);
        const std::uint8_t recFlags = data[off + 8];
        if (id == 0ull || recFlags == 0u || (recFlags & ~7u) != 0u) return false;
        for (unsigned j = 0; j < i; ++j) {
            if (readU64LE(data + headerBytes + static_cast<std::size_t>(j) * 9u) == id) return false;
        }
    }

    out.universeSeed = readU64LE(data + 8);
    out.genVersion = genVersion;
    out.hasLanding = hasLanding;
    out.landing = landing;
    out.clockSeconds = (clockSeconds == 0.0) ? 0.0 : clockSeconds;
    out.recordCount = count;
    out.recordIds = {};
    out.recordFlags = {};
    for (unsigned i = 0; i < count; ++i) {
        const std::size_t off = headerBytes + static_cast<std::size_t>(i) * 9u;
        out.recordIds[i] = readU64LE(data + off);
        out.recordFlags[i] = data[off + 8];
    }
    return true;
}
} // namespace far_daylight
