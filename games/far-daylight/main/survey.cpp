#include "sector.h"
#include "survey.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>

namespace far_daylight {
namespace {
constexpr Vec north{0,0,1};
constexpr Vec vertical{0,1,0};

Vec tangent(Vec v, Vec up)
{
    return unit(v-up*dot(v,up),unit(cross({1,0,0},up),north));
}

Vec approach(Vec value, Vec target, float distance)
{
    const Vec delta = target-value;
    const float length = magnitude(delta);
    return length <= distance ? target : value+delta*(distance/length);
}

float smoothstep01(float e0, float e1, float x)
{
    const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

bool validClockSeconds(double s)
{
    return std::isfinite(s) && s >= 0.0 && s <= maxSavedClockSeconds;
}

std::int64_t wrapAdd(std::int64_t a, std::int64_t b)
{
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(a) + static_cast<std::uint64_t>(b));
}

// Swap two World structs without allocating a ~1.2 KiB World temporary on the ESP32-S3 stack.
void swapWorldInPlace(World& a, World& b)
{
    char tmpName[maxNameLength];
    std::memcpy(tmpName, a.name, sizeof(tmpName));
    std::memcpy(a.name, b.name, sizeof(tmpName));
    std::memcpy(b.name, tmpName, sizeof(tmpName));

    std::memcpy(tmpName, a.star, sizeof(tmpName));
    std::memcpy(a.star, b.star, sizeof(tmpName));
    std::memcpy(b.star, tmpName, sizeof(tmpName));

    std::swap(a.habitat, b.habitat);
    std::swap(a.behavior, b.behavior);
    std::swap(a.kind, b.kind);
    std::swap(a.id, b.id);
    std::swap(a.hostStar, b.hostStar);
    std::swap(a.homeSector, b.homeSector);
    std::swap(a.center, b.center);
    std::swap(a.orbitRight, b.orbitRight);
    std::swap(a.orbitForward, b.orbitForward);
    std::swap(a.orbitRadius, b.orbitRadius);
    std::swap(a.orbitRate, b.orbitRate);
    std::swap(a.spinRate, b.spinRate);
    std::swap(a.spinAngle, b.spinAngle);
    std::swap(a.spinCos, b.spinCos);
    std::swap(a.spinSin, b.spinSin);
    std::swap(a.tidallyLocked, b.tidallyLocked);
    std::swap(a.site, b.site);
    std::swap(a.habitatNormal, b.habitatNormal);
    std::swap(a.radius, b.radius);
    std::swap(a.exclusionRadius, b.exclusionRadius);
    std::swap(a.ringNormal, b.ringNormal);
    std::swap(a.ringInnerRadius, b.ringInnerRadius);
    std::swap(a.ringOuterRadius, b.ringOuterRadius);
    std::swap(a.seed, b.seed);
    std::swap(a.phase, b.phase);
    std::swap(a.channelBearing, b.channelBearing);
    std::swap(a.channelAcross, b.channelAcross);
    std::swap(a.habitatElevation, b.habitatElevation);
    for (unsigned c = 0; c < maxCommunities; ++c) {
        std::swap(a.communities[c], b.communities[c]);
    }
    std::swap(a.communityCount, b.communityCount);
    std::swap(a.invRadiusSq, b.invRadiusSq);
    std::swap(a.terrainPrepared, b.terrainPrepared);
}

bool isFiniteVec(Vec v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void enforceSphereExclusion(SectorPos start, SectorPos& next, Vec& velocity,
                            SectorPos center, float exclusionRadius, bool swept = true)
{
    const Vec startOff = start - center;
    const Vec endOff = next - center;
    const float endDist = magnitude(endOff);
    const float safeRadius = exclusionRadius + 0.01f;
    if (endDist < exclusionRadius) {
        const Vec radialOut = endDist > 1e-4f ? endOff * (1.0f / endDist) : unit(startOff, vertical);
        next = center + radialOut * safeRadius;
        const float inward = dot(velocity, radialOut);
        if (inward < 0.0f) velocity = velocity - radialOut * inward;
        return;
    }
    if (!swept) return;
    const Vec seg = next - start;
    const float segSq = dot(seg, seg);
    if (segSq > 1e-8f) {
        const float tClosest = std::clamp(-dot(startOff, seg) / segSq, 0.0f, 1.0f);
        if (tClosest > 0.0f && tClosest < 1.0f) {
            const Vec closestOff = startOff + seg * tClosest;
            const float closestSq = dot(closestOff, closestOff);
            const float exclSq = exclusionRadius * exclusionRadius;
            if (closestSq < exclSq) {
                const float halfChord = std::sqrt((exclSq - closestSq) / segSq);
                const float tEnter = std::max(0.0f, tClosest - halfChord);
                const Vec radialOut = unit(startOff + seg * tEnter, vertical);
                next = center + radialOut * safeRadius;
                const float inward = dot(velocity, radialOut);
                if (inward < 0.0f) velocity = velocity - radialOut * inward;
            }
        }
    }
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

std::size_t encodeUniverseSave(const UniverseSave& save, std::uint8_t* out, std::size_t capacity)
{
    if (!out || save.genVersion != currentGenVersion) return 0;
    if (!validClockSeconds(save.clockSeconds)) return 0;
    if (!validDiscoveryTable(save.recordCount, save.recordIds, save.recordFlags)) return 0;
    if (save.hasLanding && !validLandingPose(save.landing)) return 0;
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
    if (!validClockSeconds(clockSeconds)) return false;

    const bool hasLanding = (flags & 1u) != 0u;
    LandingPose landing{};
    if (hasLanding) {
        landing.sector.x = readI64LE(data + 24);
        landing.sector.y = readI64LE(data + 32);
        landing.sector.z = readI64LE(data + 40);
        landing.worldId = readU64LE(data + 48);
        landing.normal = {readF32LE(data + 56), readF32LE(data + 60), readF32LE(data + 64)};
        landing.forward = {readF32LE(data + 68), readF32LE(data + 72), readF32LE(data + 76)};
        if (!validLandingPose(landing)) return false;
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

Survey::Survey(std::uint8_t discoveries, std::uint64_t universeSeed, std::uint32_t genVersion)
    : universeSeed_(universeSeed),
      genVersion_(genVersion),
      streaming_(true)
{
    seedLegacyDiscoveries(discoveries & 0x3fu);
    initStreamingStart();
}

Survey::Survey(const StarSpec* stars, unsigned starCount,
               const WorldSpec* worlds, unsigned worldCount,
               SectorPos dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries,
               const MoonSpec* moons, unsigned moonCount)
    : streaming_(false)
{
    initSystem(stars, starCount, worlds, worldCount, dustCenter, dustSeed, true, moons, moonCount);
    seedLegacyDiscoveries(discoveries & 0x3fu);
}

void Survey::initStreamingStart()
{
    const BodyId originId = makeBodyId({0, 0, 0}, 16u);
    activeSector_ = {0, 0, 0};
    mode_ = Mode::flying;
    planet_ = 0;
    refreshActiveWindow(originId);
    assert(worldCount_ >= 1);
    planet_ = 0;
    ensureTerrain(0);
    const auto& start = worlds_[0];
    const SectorPos startSite = start.center + bodyToWorld(start.site, 0);
    position_ = startSite + vertical * 125.0f + Vec{0, 0, -170.0f};
    forward_ = unit(startSite - position_);
    velocity_ = {};
    disturbance_ = {};
    mode_ = Mode::flying;
    if (position_.sector != activeSector_) {
        activeSector_ = position_.sector;
        refreshActiveWindow(start.id);
    }
    cameraUp_ = referenceUp();
}

void Survey::seedLegacyDiscoveries(std::uint8_t mask)
{
    discoveryCount_ = 0;
    discoveryIds_ = {};
    discoveryFlags_ = {};
    discoveryRevision_ = 0;
    const std::uint8_t f0 = static_cast<std::uint8_t>(mask & 7u);
    const std::uint8_t f1 = static_cast<std::uint8_t>((mask >> 3) & 7u);
    if (streaming_) {
        if (f0 != 0u) upsertDiscovery(makeBodyId({0, 0, 0}, 16u), f0, false);
        if (f1 != 0u) upsertDiscovery(makeBodyId({1, 0, 1}, 16u), f1, false);
    } else {
        if (f0 != 0u && worldCount_ > 0u && worlds_[0].id != 0ull) upsertDiscovery(worlds_[0].id, f0, false);
        if (f1 != 0u && worldCount_ > 1u && worlds_[1].id != 0ull) upsertDiscovery(worlds_[1].id, f1, false);
    }
}

void Survey::upsertDiscovery(BodyId id, std::uint8_t flags, bool bumpRevision)
{
    const std::uint8_t clean = static_cast<std::uint8_t>(flags & 7u);
    if (id == 0ull || clean == 0u) return;
    for (unsigned i = 0; i < discoveryCount_; ++i) {
        if (discoveryIds_[i] != id) continue;
        const std::uint8_t merged = static_cast<std::uint8_t>(discoveryFlags_[i] | clean);
        if (merged == discoveryFlags_[i] && i + 1u == discoveryCount_) return;
        if (bumpRevision) ++discoveryRevision_;
        if (i + 1u < discoveryCount_) {
            for (unsigned j = i + 1u; j < discoveryCount_; ++j) {
                discoveryIds_[j - 1u] = discoveryIds_[j];
                discoveryFlags_[j - 1u] = discoveryFlags_[j];
            }
            discoveryIds_[discoveryCount_ - 1u] = id;
            discoveryFlags_[discoveryCount_ - 1u] = merged;
        } else {
            discoveryFlags_[i] = merged;
        }
        return;
    }
    if (discoveryCount_ == maxDiscoveryRecords) {
        for (unsigned j = 1u; j < maxDiscoveryRecords; ++j) {
            discoveryIds_[j - 1u] = discoveryIds_[j];
            discoveryFlags_[j - 1u] = discoveryFlags_[j];
        }
        discoveryIds_[maxDiscoveryRecords - 1u] = id;
        discoveryFlags_[maxDiscoveryRecords - 1u] = clean;
    } else {
        discoveryIds_[discoveryCount_] = id;
        discoveryFlags_[discoveryCount_] = clean;
        ++discoveryCount_;
    }
    if (bumpRevision) ++discoveryRevision_;
}

void Survey::initSystem(const StarSpec* stars, unsigned starCount,
                        const WorldSpec* worlds, unsigned worldCount,
                        SectorPos dustCenter, std::uint32_t dustSeed, bool hasDust,
                        const MoonSpec* moons, unsigned moonCount)
{
    assert(stars != nullptr && starCount >= 1 && starCount <= maxActiveStars);
    assert(worlds != nullptr && worldCount >= 1 && worldCount <= maxActiveWorlds);
    assert(moonCount <= maxActiveMoons);
    assert(moonCount == 0 || moons != nullptr);
    starCount_ = starCount;
    worldCount_ = worldCount;
    moonCount_ = 0;
    distantStarCount_ = 0;
    for (unsigned i = 0; i < starCount_; ++i) {
        const auto& s = stars[i];
        assert(starKindIndex(s.kind) < starKindCount);
        assert(s.radius > 0.0f && s.exclusionRadius >= s.radius);
        copyLabel(stars_[i].name, s.name);
        stars_[i].kind = s.kind;
        stars_[i].id = s.id;
        stars_[i].center = normalize(s.center);
        stars_[i].radius = s.radius;
        stars_[i].exclusionRadius = s.exclusionRadius;
        stars_[i].rotationRate = s.rotationRate;
        stars_[i].seed = s.seed;
    }
    for (unsigned i = 0; i < worldCount_; ++i) {
        const auto& w = worlds[i];
        assert(worldKindIndex(w.kind) < worldKindCount);
        assert(w.hostStar < starCount_);
        assert(w.radius > 0.0f);
        assert(w.exclusionRadius == 0.0f || w.exclusionRadius >= w.radius);
        assert(std::abs(magnitude(w.habitatNormal) - 1.0f) < 1e-3f);
        assert(std::abs(magnitude(w.ringNormal) - 1.0f) < 1e-3f);
        auto& dst = worlds_[i];
        copyLabel(dst.name, w.name);
        copyLabel(dst.star, w.star);
        dst.habitat = w.habitat;
        dst.behavior = w.behavior;
        dst.kind = w.kind;
        dst.id = w.id;
        dst.hostStar = w.hostStar;
        dst.homeSector = (w.homeSector == SectorCoord{} && w.center.sector != SectorCoord{})
            ? w.center.sector : w.homeSector;
        dst.center = normalize(w.center);
        dst.orbitRight = w.orbitRight;
        dst.orbitForward = w.orbitForward;
        dst.orbitRadius = w.orbitRadius;
        dst.orbitRate = w.orbitRate;
        dst.spinRate = w.spinRate;
        dst.spinAngle = 0.0f;
        dst.spinCos = 1.0f;
        dst.spinSin = 0.0f;
        dst.tidallyLocked = w.tidallyLocked;
        dst.site = {};
        dst.habitatNormal = w.habitatNormal;
        dst.radius = w.radius;
        dst.exclusionRadius = w.exclusionRadius;
        dst.ringNormal = unit(w.ringNormal, vertical);
        dst.ringInnerRadius = w.ringInnerRadius;
        dst.ringOuterRadius = w.ringOuterRadius;
        dst.seed = w.seed;
        dst.phase = w.phase;
        dst.channelBearing = w.channelBearing;
        dst.channelAcross = {};
        dst.habitatElevation = 0.0f;
        dst.communityCount = 0;
        dst.invRadiusSq = 0.0f;
        dst.terrainPrepared = false;
        initWorldMetadata(i);
    }
    moonCount_ = moonCount;
    for (unsigned i = 0; i < moonCount_; ++i) {
        const auto& ms = moons[i];
        assert(moonKindIndex(ms.kind) < moonKindCount);
        assert(ms.parentWorld < worldCount_);
        assert(ms.radius > 0.0f && ms.exclusionRadius >= ms.radius);
        assert(ms.orbitRadius > 0.0f);
        auto& dst = moons_[i];
        copyLabel(dst.name, ms.name);
        dst.kind = ms.kind;
        dst.id = ms.id;
        dst.parentWorldId = worlds_[ms.parentWorld].id;
        dst.parentWorld = ms.parentWorld;
        dst.hostStar = worlds_[ms.parentWorld].hostStar;
        dst.homeSector = (ms.homeSector == SectorCoord{}) ? worlds_[ms.parentWorld].homeSector : ms.homeSector;
        dst.center = worlds_[ms.parentWorld].center;
        dst.orbitRight = ms.orbitRight;
        dst.orbitForward = ms.orbitForward;
        dst.orbitNormal = unit(ms.orbitNormal, vertical);
        dst.orbitRadius = ms.orbitRadius;
        dst.orbitRate = ms.orbitRate;
        dst.orbitPhase0 = ms.orbitPhase0;
        dst.spinAngle = 0.0f;
        dst.bodyRight = {1.0f, 0.0f, 0.0f};
        dst.bodyUp = dst.orbitNormal;
        dst.bodyForward = {0.0f, 0.0f, 1.0f};
        dst.radius = ms.radius;
        dst.exclusionRadius = ms.exclusionRadius;
        dst.invRadiusSq = 1.0f / (ms.radius * ms.radius);
        dst.seed = ms.seed;
    }
    updateWorldMotion();
    dust_ = normalize(dustCenter);
    dustSeed_ = dustSeed;
    hasDust_ = hasDust;
    planet_ = 0;
    const auto& start = worlds_[0];
    if (isLandableWorld(start.kind)) {
        ensureTerrain(0);
        const SectorPos startSite = start.center + bodyToWorld(start.site, 0);
        position_ = startSite + vertical * 125.0f + Vec{0, 0, -170.0f};
        forward_ = unit(startSite - position_);
    } else {
        const float standoff = std::max(start.exclusionRadius, start.ringOuterRadius) + 320.0f;
        position_ = start.center + Vec{0.0f, 160.0f, -standoff};
        forward_ = unit(start.center - position_);
    }
    activeSector_ = position_.sector;
    cameraUp_ = referenceUp();
}

void Survey::updateWorldMotion()
{
    constexpr double twoPiD = 6.28318530717958647692;
    for (unsigned i = 0; i < worldCount_; ++i) {
        auto& w = worlds_[i];
        if (w.orbitRadius > 0.0f && w.orbitRate != 0.0f && w.hostStar < starCount_) {
            double orb = std::fmod(clock_ * static_cast<double>(w.orbitRate), twoPiD);
            if (orb < 0.0) orb += twoPiD;
            const float c = static_cast<float>(std::cos(orb));
            const float s = static_cast<float>(std::sin(orb));
            const Vec orbitOff = w.orbitRight * c + w.orbitForward * s;
            w.center = normalize(stars_[w.hostStar].center + orbitOff);
        }
        if (w.spinRate != 0.0f) {
            double spin = std::fmod(clock_ * static_cast<double>(w.spinRate), twoPiD);
            if (spin < 0.0) spin += twoPiD;
            w.spinAngle = static_cast<float>(spin);
            w.spinCos = static_cast<float>(std::cos(spin));
            w.spinSin = static_cast<float>(std::sin(spin));
        } else {
            w.spinAngle = 0.0f;
            w.spinCos = 1.0f;
            w.spinSin = 0.0f;
        }
    }
    for (unsigned i = 0; i < moonCount_; ++i) {
        auto& m = moons_[i];
        if (m.parentWorld >= worldCount_) continue;
        double orb = std::fmod(static_cast<double>(m.orbitPhase0) + clock_ * static_cast<double>(m.orbitRate), twoPiD);
        if (orb < 0.0) orb += twoPiD;
        const float c = static_cast<float>(std::cos(orb));
        const float s = static_cast<float>(std::sin(orb));
        const Vec orbitOff = m.orbitRight * c + m.orbitForward * s;
        m.center = normalize(worlds_[m.parentWorld].center + orbitOff);
        m.spinAngle = static_cast<float>(orb);
        const Vec radialDir = unit(orbitOff, {1.0f, 0.0f, 0.0f});
        m.bodyRight = radialDir;
        m.bodyUp = m.orbitNormal;
        m.bodyForward = unit(cross(m.bodyRight, m.bodyUp), {0.0f, 0.0f, 1.0f});
    }
}

void Survey::refreshActiveWindow(BodyId forcePinId)
{
    if (!streaming_) return;

    const BodyId prevPlanetId = (forcePinId != 0ull)
        ? forcePinId
        : ((worldCount_ > 0 && planet_ < worldCount_) ? worlds_[planet_].id : 0ull);
    const BodyId pinnedId = (forcePinId != 0ull)
        ? forcePinId
        : ((worldCount_ > 0 && planet_ < worldCount_ &&
            (mode_ == Mode::walking || altitude() <= terrainPrepareDistance))
               ? worlds_[planet_].id
               : 0ull);

    struct NearSystemRank {
        std::int8_t dx, dy, dz;
        StarKind kind;
        bool pinned;
        float distSq;
        BodyId starId;
        unsigned worldCount;
        Vec starLocal;
        float starRadius;
        std::int8_t sdx, sdy, sdz;
    };
    struct DistantCandidate {
        DistantStarSlot slot;
        float distSq;
        BodyId id;
    };

    // 6-face-neighbor suppression caps 3x3x3 occupied sectors at ceil(27/2) = 14.
    NearSystemRank nearSystems[16]{};
    unsigned nearCount = 0;
    DistantCandidate distantCands[maxDistantStars]{};
    unsigned distantCount = 0;

    auto pushDistant = [&](const DistantCandidate& cand) {
        if (distantCount < maxDistantStars) {
            distantCands[distantCount++] = cand;
            return;
        }
        unsigned worst = 0;
        for (unsigned i = 1; i < maxDistantStars; ++i) {
            if (distantCands[i].distSq > distantCands[worst].distSq ||
                (distantCands[i].distSq == distantCands[worst].distSq &&
                 distantCands[i].id > distantCands[worst].id)) {
                worst = i;
            }
        }
        if (cand.distSq < distantCands[worst].distSq ||
            (cand.distSq == distantCands[worst].distSq && cand.id < distantCands[worst].id)) {
            distantCands[worst] = cand;
        }
    };

    bool foundDust = false;
    float bestDustDistSq = 0.0f;
    SectorDust bestDust{};

    const SectorPos origin{activeSector_, {0.0f, 0.0f, 0.0f}};
    for (int dz = -2; dz <= 2; ++dz) {
        for (int dy = -2; dy <= 2; ++dy) {
            for (int dx = -2; dx <= 2; ++dx) {
                const SectorCoord coord{
                    wrapAdd(activeSector_.x, dx),
                    wrapAdd(activeSector_.y, dy),
                    wrapAdd(activeSector_.z, dz),
                };
                const SectorData sec = generateSector(universeSeed_, genVersion_, coord);
                const bool inActiveCube = (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1 && dz >= -1 && dz <= 1);
                if (sec.hasSystem) {
                    const std::int8_t sdx = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.star.center.sector.x) -
                        static_cast<std::uint64_t>(activeSector_.x));
                    const std::int8_t sdy = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.star.center.sector.y) -
                        static_cast<std::uint64_t>(activeSector_.y));
                    const std::int8_t sdz = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.star.center.sector.z) -
                        static_cast<std::uint64_t>(activeSector_.z));
                    const Vec relStar{
                        static_cast<float>(sdx) * sectorSize + sec.star.center.local.x,
                        static_cast<float>(sdy) * sectorSize + sec.star.center.local.y,
                        static_cast<float>(sdz) * sectorSize + sec.star.center.local.z,
                    };
                    const float distSq = dot(relStar, relStar);
                    if (inActiveCube && nearCount < 16u) {
                        bool hasPinned = false;
                        if (pinnedId != 0ull) {
                            for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
                                if (sec.worlds[wi].id == pinnedId) {
                                    hasPinned = true;
                                    break;
                                }
                            }
                        }
                        nearSystems[nearCount++] = {
                            static_cast<std::int8_t>(dx),
                            static_cast<std::int8_t>(dy),
                            static_cast<std::int8_t>(dz),
                            sec.star.kind,
                            hasPinned,
                            distSq,
                            sec.star.id,
                            sec.worldCount,
                            sec.star.center.local,
                            sec.star.radius,
                            sdx,
                            sdy,
                            sdz,
                        };
                    } else {
                        pushDistant({{sdx, sdy, sdz, sec.star.kind, sec.star.center.local, sec.star.radius},
                                     distSq, sec.star.id});
                    }
                }
                if (inActiveCube && sec.hasDust) {
                    const std::int8_t ddx = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.dust.center.sector.x) -
                        static_cast<std::uint64_t>(activeSector_.x));
                    const std::int8_t ddy = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.dust.center.sector.y) -
                        static_cast<std::uint64_t>(activeSector_.y));
                    const std::int8_t ddz = static_cast<std::int8_t>(
                        static_cast<std::uint64_t>(sec.dust.center.sector.z) -
                        static_cast<std::uint64_t>(activeSector_.z));
                    const Vec relDust{
                        static_cast<float>(ddx) * sectorSize + sec.dust.center.local.x,
                        static_cast<float>(ddy) * sectorSize + sec.dust.center.local.y,
                        static_cast<float>(ddz) * sectorSize + sec.dust.center.local.z,
                    };
                    const float dSq = dot(relDust, relDust);
                    if (!foundDust || dSq < bestDustDistSq ||
                        (dSq == bestDustDistSq && sec.dust.seed < bestDust.seed)) {
                        foundDust = true;
                        bestDustDistSq = dSq;
                        bestDust = sec.dust;
                    }
                }
            }
        }
    }

    std::sort(nearSystems, nearSystems + nearCount, [](const NearSystemRank& a, const NearSystemRank& b) {
        if (a.pinned != b.pinned) return a.pinned;
        if (a.distSq != b.distSq) return a.distSq < b.distSq;
        return a.starId < b.starId;
    });

    struct PendingWorld {
        SectorWorld spec;
        unsigned hostStar;
    };
    PendingWorld pendingWorlds[maxActiveWorlds]{};
    unsigned newStarCount = 0;
    unsigned newWorldCount = 0;
    unsigned newMoonCount = 0;

    for (unsigned i = 0; i < nearCount; ++i) {
        const auto& rank = nearSystems[i];
        const bool fits = (newStarCount < maxActiveStars) &&
                          (newWorldCount + rank.worldCount <= maxActiveWorlds);
        if (!fits) {
            pushDistant({{rank.sdx, rank.sdy, rank.sdz, rank.kind, rank.starLocal, rank.starRadius},
                         rank.distSq, rank.starId});
            continue;
        }
        const SectorCoord coord{
            wrapAdd(activeSector_.x, rank.dx),
            wrapAdd(activeSector_.y, rank.dy),
            wrapAdd(activeSector_.z, rank.dz),
        };
        const SectorData sec = generateSector(universeSeed_, genVersion_, coord);
        const unsigned starSlot = newStarCount++;
        auto& st = stars_[starSlot];
        copyLabel(st.name, sec.star.name);
        st.kind = sec.star.kind;
        st.id = sec.star.id;
        st.center = sec.star.center;
        st.radius = sec.star.radius;
        st.exclusionRadius = sec.star.exclusionRadius;
        st.rotationRate = sec.star.rotationRate;
        st.seed = sec.star.seed;

        const unsigned worldBase = newWorldCount;
        for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
            pendingWorlds[newWorldCount++] = {sec.worlds[wi], starSlot};
        }
        for (unsigned mi = 0; mi < sec.moonCount && newMoonCount < maxActiveMoons; ++mi) {
            const auto& sm = sec.moons[mi];
            if (sm.parentWorldIndex >= sec.worldCount) continue;
            auto& dst = moons_[newMoonCount++];
            copyLabel(dst.name, sm.name);
            dst.kind = sm.kind;
            dst.id = sm.id;
            dst.parentWorldId = sm.parentWorldId;
            dst.parentWorld = worldBase + sm.parentWorldIndex;
            dst.hostStar = starSlot;
            dst.homeSector = sm.homeSector;
            dst.center = sec.worlds[sm.parentWorldIndex].center;
            dst.orbitRight = sm.orbitRight;
            dst.orbitForward = sm.orbitForward;
            dst.orbitNormal = sm.orbitNormal;
            dst.orbitRadius = sm.orbitRadius;
            dst.orbitRate = sm.orbitRate;
            dst.orbitPhase0 = sm.orbitPhase0;
            dst.spinAngle = 0.0f;
            dst.bodyRight = {1.0f, 0.0f, 0.0f};
            dst.bodyUp = sm.orbitNormal;
            dst.bodyForward = {0.0f, 0.0f, 1.0f};
            dst.radius = sm.radius;
            dst.exclusionRadius = sm.exclusionRadius;
            dst.invRadiusSq = 1.0f / (sm.radius * sm.radius);
            dst.seed = sm.seed;
        }
    }

    std::sort(distantCands, distantCands + distantCount, [](const DistantCandidate& a, const DistantCandidate& b) {
        if (a.distSq != b.distSq) return a.distSq < b.distSq;
        return a.id < b.id;
    });
    distantStarCount_ = distantCount;
    for (unsigned i = 0; i < distantCount; ++i) {
        distantStars_[i] = distantCands[i].slot;
    }

    // Cycle-free in-place placement preserves cached communities/terrainPrepared/disturbance_
    // for surviving worlds across slot permutations without copying World[4] onto the stack.
    bool oldOccupied[maxActiveWorlds]{};
    for (unsigned i = 0; i < worldCount_; ++i) oldOccupied[i] = true;

    auto targetSlotFor = [&](BodyId id) -> int {
        for (unsigned ni = 0; ni < newWorldCount; ++ni) {
            if (pendingWorlds[ni].spec.id == id) return static_cast<int>(ni);
        }
        return -1;
    };

    for (unsigned i = 0; i < maxActiveWorlds; ++i) {
        while (oldOccupied[i]) {
            const int dst = targetSlotFor(worlds_[i].id);
            if (dst < 0) {
                oldOccupied[i] = false;
                break;
            }
            const unsigned target = static_cast<unsigned>(dst);
            if (target == i) break;
            swapWorldInPlace(worlds_[i], worlds_[target]);
            std::swap(disturbance_[i], disturbance_[target]);
            std::swap(oldOccupied[i], oldOccupied[target]);
        }
    }

    for (unsigned ni = 0; ni < newWorldCount; ++ni) {
        const auto& src = pendingWorlds[ni].spec;
        if (oldOccupied[ni] && worlds_[ni].id == src.id &&
            worlds_[ni].seed == src.seed && worlds_[ni].kind == src.kind) {
            worlds_[ni].hostStar = pendingWorlds[ni].hostStar;
            worlds_[ni].homeSector = src.homeSector;
            worlds_[ni].center = src.center;
            worlds_[ni].orbitRight = src.orbitRight;
            worlds_[ni].orbitForward = src.orbitForward;
            worlds_[ni].orbitRadius = src.orbitRadius;
            worlds_[ni].orbitRate = src.orbitRate;
            worlds_[ni].spinRate = src.spinRate;
            worlds_[ni].tidallyLocked = src.tidallyLocked;
            worlds_[ni].exclusionRadius = src.exclusionRadius;
            worlds_[ni].ringNormal = src.ringNormal;
            worlds_[ni].ringInnerRadius = src.ringInnerRadius;
            worlds_[ni].ringOuterRadius = src.ringOuterRadius;
            continue;
        }
        auto& dst = worlds_[ni];
        copyLabel(dst.name, src.name);
        copyLabel(dst.star, src.star);
        dst.habitat = src.habitat;
        dst.behavior = src.behavior;
        dst.kind = src.kind;
        dst.id = src.id;
        dst.hostStar = pendingWorlds[ni].hostStar;
        dst.homeSector = src.homeSector;
        dst.center = src.center;
        dst.orbitRight = src.orbitRight;
        dst.orbitForward = src.orbitForward;
        dst.orbitRadius = src.orbitRadius;
        dst.orbitRate = src.orbitRate;
        dst.spinRate = src.spinRate;
        dst.spinAngle = 0.0f;
        dst.spinCos = 1.0f;
        dst.spinSin = 0.0f;
        dst.tidallyLocked = src.tidallyLocked;
        dst.site = {};
        dst.habitatNormal = src.habitatNormal;
        dst.radius = src.radius;
        dst.exclusionRadius = src.exclusionRadius;
        dst.ringNormal = src.ringNormal;
        dst.ringInnerRadius = src.ringInnerRadius;
        dst.ringOuterRadius = src.ringOuterRadius;
        dst.seed = src.seed;
        dst.phase = src.phase;
        dst.channelBearing = src.channelBearing;
        dst.channelAcross = {};
        dst.habitatElevation = 0.0f;
        dst.communityCount = 0;
        dst.invRadiusSq = 0.0f;
        dst.terrainPrepared = false;
        disturbance_[ni] = {};
        initWorldMetadata(ni);
    }

    starCount_ = newStarCount;
    worldCount_ = newWorldCount;
    moonCount_ = newMoonCount;
    for (unsigned i = 0; i < moonCount_; ++i) {
        assert(moons_[i].parentWorld < worldCount_ && worlds_[moons_[i].parentWorld].id == moons_[i].parentWorldId);
    }
    updateWorldMotion();
    hasDust_ = foundDust;
    if (foundDust) {
        dust_ = bestDust.center;
        dustSeed_ = bestDust.seed;
    } else {
        dust_ = origin;
        dustSeed_ = 0;
    }

    if (worldCount_ == 0) {
        planet_ = 0;
        return;
    }
    if (prevPlanetId != 0ull) {
        for (unsigned i = 0; i < worldCount_; ++i) {
            if (worlds_[i].id == prevPlanetId) {
                planet_ = i;
                return;
            }
        }
    }
    unsigned best = 0;
    float bestDistSq = dot(position_ - worlds_[0].center, position_ - worlds_[0].center);
    for (unsigned i = 1; i < worldCount_; ++i) {
        const Vec d = position_ - worlds_[i].center;
        const float dSq = dot(d, d);
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            best = i;
        }
    }
    planet_ = best;
}

DistantStar Survey::distantStar(unsigned index) const
{
    assert(index < distantStarCount_);
    const auto& s = distantStars_[index];
    const SectorCoord coord{
        wrapAdd(activeSector_.x, s.dx),
        wrapAdd(activeSector_.y, s.dy),
        wrapAdd(activeSector_.z, s.dz),
    };
    return {{coord, s.local}, s.radius, s.kind};
}

void Survey::ensureTerrain(unsigned world)
{
    assert(world < worldCount_);
    if (!isLandableWorld(worlds_[world].kind)) return;
    if (!worlds_[world].terrainPrepared) prepareTerrain(world);
}

Vec Survey::radial(SectorPos p, unsigned world) const { return unit(p - worlds_[world].center); }

Vec Survey::surfaceRel(Vec n, unsigned i) const
{
    n = unit(n);
    if (!isLandableWorld(worlds_[i].kind)) return n * worlds_[i].radius;
    return n * (worlds_[i].radius + terrain(n, i).elevation);
}

SectorPos Survey::surface(Vec n, unsigned i) const
{
    const Vec bodyDir = worldToBody(n, i);
    return worlds_[i].center + bodyToWorld(surfaceRel(bodyDir, i), i);
}

float Survey::landingGrade(Vec normal, unsigned index) const
{
    normal = unit(normal);
    const Vec center = surfaceRel(normal, index);
    const Vec east = tangent({1, 0, 0}, normal);
    const Vec northDir = cross(normal, east);
    const auto rise = [&](Vec d) {
        return std::abs(dot(surfaceRel(center + d * 3.0f, index) - center, normal));
    };
    return std::max({rise(east), rise(east * -1.0f), rise(northDir), rise(northDir * -1.0f)}) / 3.0f;
}

float Survey::clearance(SectorPos p, unsigned i) const
{
    const Vec radialOffset = p - worlds_[i].center;
    const float radius = magnitude(radialOffset);
    if (!isLandableWorld(worlds_[i].kind)) return radius - worlds_[i].radius;
    const Vec normalWorld = radius > 0.0001f ? radialOffset * (1.0f / radius) : vertical;
    const Vec normalBody = worldToBody(normalWorld, i);
    return radius - worlds_[i].radius - terrain(normalBody, i).elevation;
}

Vec Survey::referenceUp() const
{
    if (worldCount_ == 0 || !isLandableWorld(worlds_[planet_].kind)) return vertical;
    const Vec local = radial(position_, planet_);
    const float blend = std::clamp((altitude() - atmosphere) / 160.0f, 0.0f, 1.0f);
    // Keep a horizon near the planet. Deep space uses a stable flight frame.
    if (blend == 0) return local;
    if (blend == 1) return vertical;
    // Rotate toward space up along the current meridian through the atmosphere.
    const Vec toward = vertical - local * local.y;
    const float angle = std::atan2(magnitude(toward), local.y) * blend;
    return unit(local * std::cos(angle) + unit(toward, north) * std::sin(angle));
}

void Survey::updateCameraUp(float dt)
{
    const Vec target = referenceUp();
    // At a pole, the meridian can change sides abruptly. Keep the camera rotation continuous.
    const float turn = 2.0f * dt;
    const float cosine = std::cos(turn);
    if (dot(cameraUp_, target) >= cosine) {
        cameraUp_ = target;
    } else {
        cameraUp_ = unit(cameraUp_ * cosine + tangent(target, cameraUp_) * std::sin(turn));
    }
}

bool Survey::inCloud() const
{
    return hasDust_ && magnitude(position_ - dust_) < dustCoreRadius;
}

Vec Survey::starLight(unsigned worldIndex) const
{
    const auto& w = worlds_[worldIndex];
    return unit(stars_[w.hostStar].center - w.center);
}

Vec Survey::starLightBody(unsigned worldIndex) const
{
    return worldToBody(starLight(worldIndex), worldIndex);
}

float Survey::starClearance(SectorPos position, unsigned starIndex) const
{
    return magnitude(position - stars_[starIndex].center) - stars_[starIndex].exclusionRadius;
}

unsigned Survey::nearestStar() const
{
    if (starCount_ == 0) return 0;
    unsigned best = 0;
    float bestClear = starClearance(position_, 0);
    for (unsigned i = 1; i < starCount_; ++i) {
        const float c = starClearance(position_, i);
        if (c < bestClear) {
            bestClear = c;
            best = i;
        }
    }
    return best;
}

bool Survey::nearStarExclusion(unsigned starIndex) const
{
    return starIndex < starCount_ && starClearance(position_, starIndex) < stars_[starIndex].radius * 0.60f;
}

float Survey::worldExclusionClearance(SectorPos position, unsigned worldIndex) const
{
    assert(worldIndex < worldCount_);
    const auto& w = worlds_[worldIndex];
    return magnitude(position - w.center) - std::max(w.exclusionRadius, w.radius);
}

bool Survey::nearWorldExclusion(unsigned worldIndex) const
{
    if (worldIndex >= worldCount_) return false;
    const auto& w = worlds_[worldIndex];
    if (w.exclusionRadius <= w.radius) return false;
    return worldExclusionClearance(position_, worldIndex) < std::max(90.0f, w.radius * 0.22f);
}

Vec Survey::moonStarLight(unsigned moonIndex) const
{
    assert(moonIndex < moonCount_);
    const auto& m = moons_[moonIndex];
    return unit(stars_[m.hostStar].center - m.center);
}

float Survey::moonClearance(SectorPos position, unsigned moonIndex) const
{
    assert(moonIndex < moonCount_);
    const auto& m = moons_[moonIndex];
    return magnitude(position - m.center) - m.radius;
}

float Survey::moonExclusionClearance(SectorPos position, unsigned moonIndex) const
{
    assert(moonIndex < moonCount_);
    const auto& m = moons_[moonIndex];
    return magnitude(position - m.center) - std::max(m.exclusionRadius, m.radius);
}

unsigned Survey::nearestMoon() const
{
    if (moonCount_ == 0) return 0;
    unsigned best = 0;
    float bestClear = moonExclusionClearance(position_, 0);
    for (unsigned i = 1; i < moonCount_; ++i) {
        const float c = moonExclusionClearance(position_, i);
        if (c < bestClear) {
            bestClear = c;
            best = i;
        }
    }
    return best;
}

bool Survey::nearMoonExclusion(unsigned moonIndex) const
{
    if (moonIndex >= moonCount_) return false;
    const auto& m = moons_[moonIndex];
    return moonExclusionClearance(position_, moonIndex) < std::max(45.0f, m.radius * 0.85f);
}

unsigned Survey::nearestCommunity() const
{
    if (worldCount_ == 0) return 0;
    const auto& w = worlds_[planet_];
    if (w.communityCount == 0) return 0;
    const Vec relBody = worldToBody(position_ - w.center, planet_);
    unsigned best = 0;
    const Vec d0 = relBody - w.communities[0].site;
    float bestSq = dot(d0, d0);
    for (unsigned c = 1; c < w.communityCount; ++c) {
        const Vec delta = relBody - w.communities[c].site;
        const float d2 = dot(delta, delta);
        if (d2 < bestSq) {
            bestSq = d2;
            best = c;
        }
    }
    return best;
}

float Survey::communityPhase(unsigned world, unsigned index) const
{
    const auto& comm = worlds_[world].communities[index];
    const double period = static_cast<double>(comm.traits.cyclePeriod);
    const double cycle = std::fmod(clock_ + static_cast<double>(comm.phase) * period, period);
    return static_cast<float>((cycle < 0.0 ? cycle + period : cycle) / period);
}

bool Survey::communityActive(unsigned world, unsigned index) const
{
    const float u = communityPhase(world, index);
    return u >= 0.35f && u < 0.85f;
}

float Survey::communityDisturbance(unsigned world, unsigned index) const
{
    return disturbance_[world][index];
}

bool Survey::nearHabitat() const
{
    if (worldCount_ == 0 || worlds_[planet_].communityCount == 0) return false;
    const auto& w = worlds_[planet_];
    const auto& comm = w.communities[nearestCommunity()];
    return magnitude(worldToBody(position_ - w.center, planet_) - comm.site) < 38.0f;
}

bool Survey::habitatActive() const
{
    if (worldCount_ == 0 || worlds_[planet_].communityCount == 0) return false;
    return communityActive(planet_, nearestCommunity());
}

void Survey::updateCommunities(float dt)
{
    const float currentSpeed = speed();
    for (unsigned w = 0; w < worldCount_; ++w) {
        const Vec relBody = (w == planet_) ? worldToBody(position_ - worlds_[w].center, w) : Vec{};
        for (unsigned c = 0; c < worlds_[w].communityCount; ++c) {
            float& level = disturbance_[w][c];
            level = std::max(0.0f, level - dt * 0.22f);
            if (w == planet_ && mode_ == Mode::flying && currentSpeed > 11.0f) {
                const float dist = magnitude(relBody - worlds_[w].communities[c].site);
                if (dist < 42.0f) {
                    const float proximity = 1.0f - dist / 42.0f;
                    const float intensity = std::clamp((currentSpeed - 11.0f) / 13.0f, 0.0f, 1.0f);
                    level = std::min(1.0f, std::max(level, proximity * 0.65f + intensity * 0.55f));
                }
            }
        }
    }
}

void Survey::orient(Controls c, float dt)
{
    const Vec axis = up();
    const Vec level = tangent(forward_, axis);
    const float yaw = std::clamp(c.turn, -1.0f, 1.0f) * 1.7f * dt;
    const Vec horizontal = level * std::cos(yaw) + cross(axis, level) * std::sin(yaw);
    const float oldPitch = std::asin(std::clamp(dot(axis, forward_), -1.0f, 1.0f));
    const float pitch = std::clamp(oldPitch + std::clamp(c.pitch, -1.0f, 1.0f) * 1.16f * dt, -1.2f, 1.2f);
    forward_ = unit(horizontal * std::cos(pitch) + axis * std::sin(pitch));
}

void Survey::fly(Controls c, float dt)
{
    float planetCap = 1500.0f;
    if (worldCount_ > 0) {
        if (isLandableWorld(worlds_[planet_].kind)) {
            const float height = altitude();
            const Vec local = radial(position_, planet_);
            const float climb = dot(local, forward_);
            constexpr float orbitSpeed = 55.0f;
            const float nearSpeed = climb < -0.20f ? 5.0f : 24.0f;
            if (height <= 150.0f) {
                planetCap = nearSpeed + (orbitSpeed - nearSpeed) * std::clamp((height - 9.0f) / 140.0f, 0.0f, 1.0f);
            } else {
                const float mid = std::clamp((height - 150.0f) / 1050.0f, 0.0f, 1.0f);
                const float deep = std::clamp((height - 1200.0f) / 4800.0f, 0.0f, 1.0f);
                planetCap = orbitSpeed + 245.0f * mid + 1200.0f * deep;
            }
        }
        for (unsigned i = 0; i < worldCount_; ++i) {
            const auto& w = worlds_[i];
            if (w.exclusionRadius <= w.radius) continue;
            const float exclClear = std::max(0.0f, worldExclusionClearance(position_, i));
            const float mid = std::clamp(exclClear / 1000.0f, 0.0f, 1.0f);
            const float deep = std::clamp((exclClear - 1000.0f) / 4800.0f, 0.0f, 1.0f);
            planetCap = std::min(planetCap, 65.0f + 260.0f * mid + 1175.0f * deep);
        }
    }
    for (unsigned i = 0; i < moonCount_; ++i) {
        const float exclClear = std::max(0.0f, moonExclusionClearance(position_, i));
        const float mid = std::clamp(exclClear / 360.0f, 0.0f, 1.0f);
        const float deep = std::clamp((exclClear - 360.0f) / 1800.0f, 0.0f, 1.0f);
        planetCap = std::min(planetCap, 28.0f + 180.0f * mid + 1292.0f * deep);
    }
    float starCap = 1500.0f;
    if (starCount_ > 0) {
        float minStarClear = starClearance(position_, 0);
        for (unsigned i = 1; i < starCount_; ++i) {
            minStarClear = std::min(minStarClear, starClearance(position_, i));
        }
        const float starMid = std::clamp(minStarClear / 1200.0f, 0.0f, 1.0f);
        const float starDeep = std::clamp((minStarClear - 1200.0f) / 3600.0f, 0.0f, 1.0f);
        starCap = 110.0f + 270.0f * starMid + 1120.0f * starDeep;
    }
    float cap = std::min(planetCap, starCap);
    if (hasDust_) {
        const float dustDist = magnitude(position_ - dust_);
        if (dustDist < dustRadius) {
            const float t = std::clamp((dustRadius - dustDist) / (dustRadius * 0.45f), 0.0f, 1.0f);
            const float s = t * t * (3.0f - 2.0f * t);
            const float dustCap = cap + (420.0f - cap) * s;
            cap = std::min(cap, dustCap);
        }
    }
    const float accel = std::max(34.0f, std::max(cap, magnitude(velocity_)) * 0.85f);
    velocity_ = approach(velocity_, forward_ * (c.move ? cap : 0.0f), dt * accel);
    SectorPos next = position_ + velocity_ * dt;
    for (int pass = 0; pass < 2; ++pass) {
        const bool swept = (pass == 0);
        for (unsigned i = 0; i < starCount_; ++i) {
            enforceSphereExclusion(position_, next, velocity_, stars_[i].center, stars_[i].exclusionRadius, swept);
        }
        for (unsigned i = 0; i < worldCount_; ++i) {
            if (worlds_[i].exclusionRadius > worlds_[i].radius) {
                enforceSphereExclusion(position_, next, velocity_, worlds_[i].center, worlds_[i].exclusionRadius, swept);
            }
        }
        for (unsigned i = 0; i < moonCount_; ++i) {
            enforceSphereExclusion(position_, next, velocity_, moons_[i].center, moons_[i].exclusionRadius, swept);
        }
    }
    if (streaming_ && next.sector != activeSector_) {
        position_ = next;
        activeSector_ = next.sector;
        refreshActiveWindow();
    }
    if (worldCount_ == 0) {
        position_ = next;
        return;
    }
    unsigned closest = 0;
    float closestClear = clearance(next, 0);
    for (unsigned i = 1; i < worldCount_; ++i) {
        const float cNext = clearance(next, i);
        if (cNext < closestClear) {
            closestClear = cNext;
            closest = i;
        }
    }
    planet_ = closest;
    const auto& activeWorld = worlds_[planet_];
    if (isLandableWorld(activeWorld.kind)) {
        if (closestClear < terrainPrepareDistance) {
            ensureTerrain(planet_);
            // Re-evaluate clearance once terraces materialize on first planetary approach.
            closestClear = clearance(next, planet_);
        }
        const Vec upNext = radial(next, planet_);
        if (closestClear <= eyeHeight) {
            const Vec upNextBody = unit(worldToBody(upNext, planet_), vertical);
            position_ = activeWorld.center +
                        bodyToWorld(surfaceRel(upNextBody, planet_) + upNextBody * eyeHeight, planet_);
            if (dot(velocity_, upNext) <= 0) {
                mode_ = Mode::walking;
                walkNormalBody_ = upNextBody;
                record(1);
            }
            velocity_ = {};
        } else {
            position_ = next;
        }
    } else {
        position_ = next;
        const float discoveryRadius = std::max(activeWorld.exclusionRadius + 180.0f,
                                               activeWorld.ringOuterRadius * 1.15f);
        if (magnitude(position_ - activeWorld.center) <= discoveryRadius &&
            (worldRecords(activeWorld.id) & 1u) == 0u) {
            record(1);
        }
    }
    if (streaming_ && position_.sector != activeSector_) {
        activeSector_ = position_.sector;
        refreshActiveWindow();
    }
    for (unsigned i = 0; i < moonCount_; ++i) {
        if (moonExclusionClearance(position_, i) <= 140.0f && (worldRecords(moons_[i].id) & 1u) == 0u) {
            upsertDiscovery(moons_[i].id, 1u, true);
        }
    }
}

void Survey::step(float seconds, Controls c)
{
    constexpr float maxStep = 0.10f;
    // Catch up after expensive frames while keeping collision steps bounded.
    float remaining = std::clamp(seconds, 0.0f, 0.25f);
    while (remaining > maxStep) {
        advance(c, maxStep);
        remaining -= maxStep;
    }
    if (remaining > 0) advance(c, remaining);
}

void Survey::advance(Controls c, float dt)
{
    const bool hasTracked = (worldCount_ > 0 && planet_ < worldCount_);
    const bool wasWalking = hasTracked && mode_ == Mode::walking;
    SectorPos prevCenter{};
    float prevClear = 1e6f;
    float trackedSpinRate = 0.0f;
    Vec walkFwdBody{}, walkUpBody{};
    if (hasTracked) {
        const auto& w = worlds_[planet_];
        prevCenter = w.center;
        trackedSpinRate = w.spinRate;
        if (wasWalking) {
            walkFwdBody = worldToBody(forward_, planet_);
            walkUpBody = worldToBody(cameraUp_, planet_);
        } else {
            prevClear = clearance(position_, planet_);
        }
    }
    unsigned carryMoonIdx = moonCount_;
    SectorPos prevMoonCenter{};
    float prevMoonExclClear = 1e6f;
    if (!wasWalking && moonCount_ > 0) {
        carryMoonIdx = nearestMoon();
        prevMoonExclClear = moonExclusionClearance(position_, carryMoonIdx);
        prevMoonCenter = moons_[carryMoonIdx].center;
    }

    clock_ += static_cast<double>(dt);
    time_ = static_cast<float>(clock_);
    updateWorldMotion();

    if (wasWalking) {
        const auto& w = worlds_[planet_];
        const Vec bodyPos = surfaceRel(walkNormalBody_, planet_) + walkNormalBody_ * eyeHeight;
        position_ = w.center + bodyToWorld(bodyPos, planet_);
        const Vec wf = bodyToWorld(walkFwdBody, planet_);
        const float fLen = magnitude(wf);
        forward_ = fLen > 1e-4f ? (wf * (1.0f / fLen)) : north;
        const Vec wu = bodyToWorld(walkUpBody, planet_);
        const float uLen = magnitude(wu);
        cameraUp_ = uLen > 1e-4f ? (wu * (1.0f / uLen)) : bodyToWorld(walkNormalBody_, planet_);
        if (streaming_ && position_.sector != activeSector_) {
            activeSector_ = position_.sector;
            refreshActiveWindow();
        }
    } else if (hasTracked || carryMoonIdx < moonCount_) {
        Vec carryDelta{};
        if (hasTracked) {
            const auto& w = worlds_[planet_];
            // Tier 1: orbital translation carry (0 at >= 2500 m, 1 at <= 1200 m).
            const float wOrbit = 1.0f - smoothstep01(1200.0f, terrainPrepareDistance, prevClear);
            if (wOrbit > 0.0f) carryDelta = (w.center - prevCenter) * wOrbit;
        }
        // Moon SOI orbital carry (0 at >= 280 m, 1 at <= 120 m outside exclusion shell).
        if (carryMoonIdx < moonCount_ && prevMoonExclClear < 280.0f) {
            const float wMoon = 1.0f - smoothstep01(120.0f, 280.0f, prevMoonExclClear);
            const Vec moonDelta = moons_[carryMoonIdx].center - prevMoonCenter;
            carryDelta = carryDelta + (moonDelta - carryDelta) * wMoon;
        }
        if (dot(carryDelta, carryDelta) > 0.0f) {
            position_ = position_ + carryDelta;
        }
        // Tier 2: atmospheric spin carry (0 at >= 120 m, 1 at <= 40 m) on landable worlds only.
        if (hasTracked && isLandableWorld(worlds_[planet_].kind)) {
            const auto& w = worlds_[planet_];
            const float wSpin = 1.0f - smoothstep01(40.0f, 120.0f, prevClear);
            if (wSpin > 0.0f && trackedSpinRate != 0.0f) {
                const float dSpin =
                    static_cast<float>(static_cast<double>(trackedSpinRate) * static_cast<double>(dt)) * wSpin;
                const float cs = std::cos(dSpin);
                const float sn = std::sin(dSpin);
                position_ = w.center + rotateY(position_ - w.center, cs, sn);
                forward_ = unit(rotateY(forward_, cs, sn), north);
                cameraUp_ = unit(rotateY(cameraUp_, cs, sn), vertical);
                velocity_ = rotateY(velocity_, cs, sn);
            }
        }
        if (streaming_ && position_.sector != activeSector_) {
            activeSector_ = position_.sector;
            refreshActiveWindow();
        }
    }

    orient(c, dt);
    if (mode_ == Mode::flying) {
        fly(c, dt);
    } else if (c.move && worldCount_ > 0) {
        const Vec normal = bodyToWorld(walkNormalBody_, planet_);
        if (c.pitch > 0.35f) {
            if (dot(forward_, normal) > 0.42f) {
                mode_ = Mode::flying;
                velocity_ = normal * 3.0f;
                fly(c, dt);
            }
        } else {
            const Vec fwdBody = worldToBody(forward_, planet_);
            const Vec curBody = surfaceRel(walkNormalBody_, planet_) + walkNormalBody_ * eyeHeight;
            const Vec nextBody = curBody + tangent(fwdBody, walkNormalBody_) * (dt * 5.4f);
            const float nextLen = magnitude(nextBody);
            if (nextLen > 1e-4f) walkNormalBody_ = nextBody * (1.0f / nextLen);
            position_ = worlds_[planet_].center +
                        bodyToWorld(surfaceRel(walkNormalBody_, planet_) + walkNormalBody_ * eyeHeight, planet_);
            if (streaming_ && position_.sector != activeSector_) {
                activeSector_ = position_.sector;
                refreshActiveWindow();
            }
        }
    }
    updateCameraUp(dt);
    updateCommunities(dt);
    if (mode_ == Mode::walking && nearHabitat()) record(habitatActive() ? 6 : 2);
}

GroundPose Survey::pose() const
{
    if (worldCount_ == 0) return {position_.sector, 0ull, position_.local, forward_, 0u};
    const auto& w = worlds_[planet_];
    const Vec bodyOff = (mode_ == Mode::walking)
        ? (surfaceRel(walkNormalBody_, planet_) + walkNormalBody_ * eyeHeight)
        : worldToBody(position_ - w.center, planet_);
    return {w.homeSector, w.id, bodyOff, worldToBody(forward_, planet_), planet_};
}

LandingPose Survey::landingPose() const
{
    if (worldCount_ == 0) return {};
    const auto& w = worlds_[planet_];
    if (!isLandableWorld(w.kind)) return {};
    Vec bodyNorm = walkNormalBody_;
    if (mode_ != Mode::walking) {
        const Vec relBody = worldToBody(position_ - w.center, planet_);
        const float relLen = magnitude(relBody);
        bodyNorm = relLen > 1e-4f ? (relBody * (1.0f / relLen)) : vertical;
    }
    const Vec fwdBody = worldToBody(forward_, planet_);
    const float fwdLen = magnitude(fwdBody);
    const Vec fwdUnit = fwdLen > 1e-4f ? (fwdBody * (1.0f / fwdLen)) : north;
    return {w.homeSector, w.id, bodyNorm, fwdUnit};
}

void Survey::exportSave(UniverseSave& out, bool hasLanding, const LandingPose* landing) const
{
    out.universeSeed = universeSeed_;
    out.genVersion = genVersion_;
    out.hasLanding = false;
    out.landing = {};
    out.clockSeconds = clock_;
    out.recordCount = discoveryCount_;
    out.recordIds = {};
    out.recordFlags = {};
    for (unsigned i = 0; i < discoveryCount_; ++i) {
        out.recordIds[i] = discoveryIds_[i];
        out.recordFlags[i] = discoveryFlags_[i];
    }
    if (hasLanding) {
        const LandingPose chosen = landing ? *landing : landingPose();
        if (validLandingPose(chosen)) {
            out.hasLanding = true;
            out.landing = chosen;
        }
    }
}

bool Survey::loadSave(const UniverseSave& save)
{
    if (save.genVersion != currentGenVersion) return false;
    if (!validClockSeconds(save.clockSeconds)) return false;
    if (!validDiscoveryTable(save.recordCount, save.recordIds, save.recordFlags)) return false;
    if (save.hasLanding) {
        if (!validLandingPose(save.landing)) return false;
        const SectorData targetSec = generateSector(save.universeSeed, save.genVersion, save.landing.sector);
        if (!targetSec.hasSystem) return false;
        bool exists = false;
        for (unsigned wi = 0; wi < targetSec.worldCount; ++wi) {
            if (targetSec.worlds[wi].id == save.landing.worldId) {
                if (!isLandableWorld(targetSec.worlds[wi].kind)) return false;
                exists = true;
                break;
            }
        }
        if (!exists) return false;
    }

    streaming_ = true;
    universeSeed_ = save.universeSeed;
    genVersion_ = save.genVersion;
    worldCount_ = 0;
    starCount_ = 0;
    moonCount_ = 0;
    distantStarCount_ = 0;
    hasDust_ = false;
    planet_ = 0;
    discoveryCount_ = save.recordCount;
    discoveryIds_ = {};
    discoveryFlags_ = {};
    for (unsigned i = 0; i < save.recordCount; ++i) {
        discoveryIds_[i] = save.recordIds[i];
        discoveryFlags_[i] = save.recordFlags[i];
    }
    discoveryRevision_ = 0;
    clock_ = (save.clockSeconds == 0.0) ? 0.0 : save.clockSeconds;
    time_ = static_cast<float>(clock_);

    if (!save.hasLanding) {
        initStreamingStart();
        return true;
    }

    activeSector_ = save.landing.sector;
    refreshActiveWindow(save.landing.worldId);
    unsigned slot = worldCount_;
    for (unsigned i = 0; i < worldCount_; ++i) {
        if (worlds_[i].id == save.landing.worldId) {
            slot = i;
            break;
        }
    }
    if (slot >= worldCount_) {
        initStreamingStart();
        return false;
    }
    ensureTerrain(slot);
    planet_ = slot;
    const float nLen = magnitude(save.landing.normal);
    const float fLen = magnitude(save.landing.forward);
    const Vec nBody = nLen > 1e-4f ? (save.landing.normal * (1.0f / nLen)) : vertical;
    const Vec fBody = fLen > 1e-4f ? (save.landing.forward * (1.0f / fLen)) : north;
    const Vec bodyPos = surfaceRel(nBody, slot) + nBody * eyeHeight;
    position_ = worlds_[slot].center + bodyToWorld(bodyPos, slot);
    forward_ = bodyToWorld(fBody, slot);
    cameraUp_ = bodyToWorld(nBody, slot);
    walkNormalBody_ = nBody;
    mode_ = Mode::walking;
    velocity_ = {};
    disturbance_ = {};
    if (position_.sector != activeSector_) {
        activeSector_ = position_.sector;
        refreshActiveWindow(save.landing.worldId);
    }
    return true;
}

void Survey::teleport(SectorPos pos, Vec forward)
{
    position_ = normalize(pos);
    forward_ = unit(forward, {0, 0, 1});
    velocity_ = {};
    mode_ = Mode::flying;
    disturbance_ = {};
    if (streaming_) {
        activeSector_ = position_.sector;
        refreshActiveWindow();
    }
    if (worldCount_ > 0) {
        unsigned closest = 0;
        float closestClear = clearance(position_, 0);
        for (unsigned i = 1; i < worldCount_; ++i) {
            const float c = clearance(position_, i);
            if (c < closestClear) {
                closestClear = c;
                closest = i;
            }
        }
        planet_ = closest;
        if (closestClear < terrainPrepareDistance) ensureTerrain(planet_);
    }
    cameraUp_ = referenceUp();
}

bool Survey::restore(GroundPose pose)
{
    if (!isFiniteVec(pose.localOffset) || !isFiniteVec(pose.forward)) return false;
    const float orientation = magnitude(pose.forward);
    if (!(orientation > 0.9f && orientation < 1.1f)) return false;
    const float radius = magnitude(pose.localOffset);
    if (!(radius > 1e-4f)) return false;
    const Vec normal = pose.localOffset * (1.0f / radius);
    const Vec forward = pose.forward * (1.0f / orientation);
    if (!(std::abs(dot(forward, normal)) < 0.98f)) return false;

    if (streaming_) {
        if (pose.worldId == 0ull) return false;
        // Pre-validate against the target sector before mutating activeSector_ or worlds_.
        const SectorData targetSec = generateSector(universeSeed_, genVersion_, pose.sector);
        if (!targetSec.hasSystem) return false;
        const SectorWorld* found = nullptr;
        for (unsigned wi = 0; wi < targetSec.worldCount; ++wi) {
            if (targetSec.worlds[wi].id == pose.worldId) {
                found = &targetSec.worlds[wi];
                break;
            }
        }
        if (!found || !isLandableWorld(found->kind) || !(std::abs(radius - found->radius) < 65.0f)) return false;

        if (pose.sector != activeSector_) {
            activeSector_ = pose.sector;
            refreshActiveWindow(pose.worldId);
        }
        unsigned slot = worldCount_;
        for (unsigned i = 0; i < worldCount_; ++i) {
            if (worlds_[i].id == pose.worldId) {
                slot = i;
                break;
            }
        }
        if (slot >= worldCount_) {
            activeSector_ = pose.sector;
            refreshActiveWindow(pose.worldId);
            for (unsigned i = 0; i < worldCount_; ++i) {
                if (worlds_[i].id == pose.worldId) {
                    slot = i;
                    break;
                }
            }
            if (slot >= worldCount_) return false;
        }
        ensureTerrain(slot);
        planet_ = slot;
        const Vec bodyPos = surfaceRel(normal, slot) + normal * eyeHeight;
        position_ = worlds_[slot].center + bodyToWorld(bodyPos, slot);
        forward_ = bodyToWorld(forward, slot);
        cameraUp_ = bodyToWorld(normal, slot);
        walkNormalBody_ = normal;
        mode_ = Mode::walking;
        velocity_ = {};
        disturbance_ = {};
        if (position_.sector != activeSector_) {
            activeSector_ = position_.sector;
            refreshActiveWindow(pose.worldId);
        }
        return true;
    }

    unsigned slot = pose.world;
    if (pose.worldId != 0ull) {
        slot = worldCount_;
        for (unsigned i = 0; i < worldCount_; ++i) {
            if (worlds_[i].id == pose.worldId) {
                slot = i;
                break;
            }
        }
    }
    if (slot >= worldCount_) return false;
    const auto& w = worlds_[slot];
    if (!isLandableWorld(w.kind) || !(std::abs(radius - w.radius) < 65.0f)) return false;
    ensureTerrain(slot);
    planet_ = slot;
    const Vec bodyPos = surfaceRel(normal, planet_) + normal * eyeHeight;
    position_ = w.center + bodyToWorld(bodyPos, planet_);
    forward_ = bodyToWorld(forward, planet_);
    cameraUp_ = bodyToWorld(normal, planet_);
    walkNormalBody_ = normal;
    mode_ = Mode::walking;
    velocity_ = {};
    disturbance_ = {};
    return true;
}

unsigned Survey::worldRecords(BodyId id) const
{
    if (id == 0ull) return 0u;
    for (unsigned i = 0; i < discoveryCount_; ++i) {
        if (discoveryIds_[i] == id) return discoveryFlags_[i] & 7u;
    }
    return 0u;
}

DiscoveryRecord Survey::discoveryRecord(unsigned index) const
{
    assert(index < discoveryCount_);
    return {discoveryIds_[index], discoveryFlags_[index]};
}

std::uint8_t Survey::discoveries() const
{
    if (streaming_) {
        const unsigned r0 = worldRecords(makeBodyId({0, 0, 0}, 16u)) & 7u;
        const unsigned r1 = worldRecords(makeBodyId({1, 0, 1}, 16u)) & 7u;
        return static_cast<std::uint8_t>(r0 | (r1 << 3));
    }
    const unsigned r0 = worldCount_ > 0u ? (worldRecords(worlds_[0].id) & 7u) : 0u;
    const unsigned r1 = worldCount_ > 1u ? (worldRecords(worlds_[1].id) & 7u) : 0u;
    return static_cast<std::uint8_t>(r0 | (r1 << 3));
}

unsigned Survey::records() const
{
    if (worldCount_ == 0u) return 0u;
    return worldRecords(worlds_[planet_].id);
}

void Survey::record(unsigned flag)
{
    if (worldCount_ == 0u) return;
    upsertDiscovery(worlds_[planet_].id, static_cast<std::uint8_t>(flag & 7u), true);
}

} // namespace far_daylight
