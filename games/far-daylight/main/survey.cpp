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
    std::swap(a.center, b.center);
    std::swap(a.site, b.site);
    std::swap(a.habitatNormal, b.habitatNormal);
    std::swap(a.radius, b.radius);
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
} // namespace

Survey::Survey(std::uint8_t discoveries, std::uint64_t universeSeed, std::uint32_t genVersion)
    : universeSeed_(universeSeed),
      genVersion_(genVersion),
      discoveries_(discoveries & 0x3f),
      streaming_(true)
{
    activeSector_ = {0, 0, 0};
    refreshActiveWindow();
    assert(worldCount_ >= 1);
    planet_ = 0;
    ensureTerrain(0);
    const auto& start = worlds_[0];
    const SectorPos startSite = start.center + start.site;
    position_ = startSite + vertical * 125.0f + Vec{0, 0, -170.0f};
    forward_ = unit(startSite - position_);
    cameraUp_ = referenceUp();
}

Survey::Survey(const StarSpec* stars, unsigned starCount,
               const WorldSpec* worlds, unsigned worldCount,
               SectorPos dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries)
    : discoveries_(discoveries & 0x3f),
      streaming_(false)
{
    initSystem(stars, starCount, worlds, worldCount, dustCenter, dustSeed, true);
}

void Survey::initSystem(const StarSpec* stars, unsigned starCount,
                        const WorldSpec* worlds, unsigned worldCount,
                        SectorPos dustCenter, std::uint32_t dustSeed, bool hasDust)
{
    assert(stars != nullptr && starCount >= 1 && starCount <= maxActiveStars);
    assert(worlds != nullptr && worldCount >= 1 && worldCount <= maxActiveWorlds);
    starCount_ = starCount;
    worldCount_ = worldCount;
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
        assert(std::abs(magnitude(w.habitatNormal) - 1.0f) < 1e-3f);
        auto& dst = worlds_[i];
        copyLabel(dst.name, w.name);
        copyLabel(dst.star, w.star);
        dst.habitat = w.habitat;
        dst.behavior = w.behavior;
        dst.kind = w.kind;
        dst.id = w.id;
        dst.hostStar = w.hostStar;
        dst.center = normalize(w.center);
        dst.site = {};
        dst.habitatNormal = w.habitatNormal;
        dst.radius = w.radius;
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
    dust_ = normalize(dustCenter);
    dustSeed_ = dustSeed;
    hasDust_ = hasDust;
    planet_ = 0;
    ensureTerrain(0);
    const auto& start = worlds_[0];
    const SectorPos startSite = start.center + start.site;
    position_ = startSite + vertical * 125.0f + Vec{0, 0, -170.0f};
    activeSector_ = position_.sector;
    forward_ = unit(startSite - position_);
    cameraUp_ = referenceUp();
}

void Survey::refreshActiveWindow()
{
    if (!streaming_) return;

    struct NearSystemRank {
        std::int8_t dx, dy, dz;
        StarKind kind;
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
                        nearSystems[nearCount++] = {
                            static_cast<std::int8_t>(dx),
                            static_cast<std::int8_t>(dy),
                            static_cast<std::int8_t>(dz),
                            sec.star.kind,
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

        for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
            pendingWorlds[newWorldCount++] = {sec.worlds[wi], starSlot};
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

    const BodyId prevPlanetId = (worldCount_ > 0 && planet_ < worldCount_) ? worlds_[planet_].id : 0ull;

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
        if (oldOccupied[ni] && worlds_[ni].id == src.id) {
            worlds_[ni].hostStar = pendingWorlds[ni].hostStar;
            worlds_[ni].center = src.center;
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
        dst.center = src.center;
        dst.site = {};
        dst.habitatNormal = src.habitatNormal;
        dst.radius = src.radius;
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
    if (!worlds_[world].terrainPrepared) prepareTerrain(world);
}

Vec Survey::radial(SectorPos p, unsigned world) const { return unit(p - worlds_[world].center); }

Vec Survey::surfaceRel(Vec n, unsigned i) const
{
    n = unit(n);
    return n * (worlds_[i].radius + terrain(n, i).elevation);
}

SectorPos Survey::surface(Vec n, unsigned i) const
{
    return worlds_[i].center + surfaceRel(n, i);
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
    const Vec normal = radius > 0.0001f ? radialOffset * (1.0f / radius) : vertical;
    return radius - worlds_[i].radius - terrain(normal, i).elevation;
}

Vec Survey::referenceUp() const
{
    if (worldCount_ == 0) return vertical;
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

unsigned Survey::nearestCommunity() const
{
    if (worldCount_ == 0) return 0;
    const auto& w = worlds_[planet_];
    if (w.communityCount == 0) return 0;
    const Vec relPos = position_ - w.center;
    unsigned best = 0;
    const Vec d0 = relPos - w.communities[0].site;
    float bestSq = dot(d0, d0);
    for (unsigned c = 1; c < w.communityCount; ++c) {
        const Vec delta = relPos - w.communities[c].site;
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
    const float period = comm.traits.cyclePeriod;
    const float cycle = std::fmod(time_ + comm.phase * period, period);
    return (cycle < 0.0f ? cycle + period : cycle) / period;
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
    return magnitude((position_ - w.center) - comm.site) < 38.0f;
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
        const Vec relPos = (w == planet_) ? (position_ - worlds_[w].center) : Vec{};
        for (unsigned c = 0; c < worlds_[w].communityCount; ++c) {
            float& level = disturbance_[w][c];
            level = std::max(0.0f, level - dt * 0.22f);
            if (w == planet_ && mode_ == Mode::flying && currentSpeed > 11.0f) {
                const float dist = magnitude(relPos - worlds_[w].communities[c].site);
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
    for (unsigned i = 0; i < starCount_; ++i) {
        const auto& star = stars_[i];
        const Vec startOff = position_ - star.center;
        const Vec endOff = next - star.center;
        const float endDist = magnitude(endOff);
        const float safeRadius = star.exclusionRadius + 0.01f;
        if (endDist < star.exclusionRadius) {
            const Vec radialOut = endDist > 1e-4f ? endOff * (1.0f / endDist) : unit(startOff, vertical);
            next = star.center + radialOut * safeRadius;
            const float inward = dot(velocity_, radialOut);
            if (inward < 0.0f) velocity_ = velocity_ - radialOut * inward;
            continue;
        }
        const Vec seg = next - position_;
        const float segSq = dot(seg, seg);
        if (segSq > 1e-8f) {
            const float tClosest = std::clamp(-dot(startOff, seg) / segSq, 0.0f, 1.0f);
            if (tClosest > 0.0f && tClosest < 1.0f) {
                const Vec closestOff = startOff + seg * tClosest;
                const float closestSq = dot(closestOff, closestOff);
                const float exclSq = star.exclusionRadius * star.exclusionRadius;
                if (closestSq < exclSq) {
                    const float halfChord = std::sqrt((exclSq - closestSq) / segSq);
                    const float tEnter = std::max(0.0f, tClosest - halfChord);
                    const Vec radialOut = unit(startOff + seg * tEnter, vertical);
                    next = star.center + radialOut * safeRadius;
                    const float inward = dot(velocity_, radialOut);
                    if (inward < 0.0f) velocity_ = velocity_ - radialOut * inward;
                }
            }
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
    if (closestClear < terrainPrepareDistance) {
        ensureTerrain(planet_);
        // Re-evaluate clearance once terraces materialize on first planetary approach.
        closestClear = clearance(next, planet_);
    }
    const Vec upNext = radial(next, planet_);
    if (closestClear <= eyeHeight) {
        position_ = worlds_[planet_].center + (surfaceRel(upNext, planet_) + upNext * eyeHeight);
        if (dot(velocity_, upNext) <= 0) {
            mode_ = Mode::walking;
            record(1);
        }
        velocity_ = {};
    } else {
        position_ = next;
    }
    if (streaming_ && position_.sector != activeSector_) {
        activeSector_ = position_.sector;
        refreshActiveWindow();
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
    time_ += dt;
    orient(c, dt);
    if (mode_ == Mode::flying) {
        fly(c, dt);
    } else if (c.move && worldCount_ > 0) {
        const Vec rel = position_ - worlds_[planet_].center;
        const Vec normal = unit(rel);
        if (c.pitch > 0.35f) {
            if (dot(forward_, normal) > 0.42f) {
                mode_ = Mode::flying;
                velocity_ = normal * 3.0f;
                fly(c, dt);
            }
        } else {
            const Vec nextRel = rel + tangent(forward_, normal) * (dt * 5.4f);
            const Vec n = unit(nextRel);
            position_ = worlds_[planet_].center + (surfaceRel(n, planet_) + n * eyeHeight);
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
    return {w.center.sector, w.id, position_ - w.center, forward_, planet_};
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
        if (!found || !(std::abs(radius - found->radius) < 65.0f)) return false;

        if (pose.sector != activeSector_) {
            activeSector_ = pose.sector;
            refreshActiveWindow();
        }
        unsigned slot = worldCount_;
        for (unsigned i = 0; i < worldCount_; ++i) {
            if (worlds_[i].id == pose.worldId) {
                slot = i;
                break;
            }
        }
        if (slot >= worldCount_) return false;
        ensureTerrain(slot);
        planet_ = slot;
        position_ = worlds_[slot].center + (surfaceRel(normal, slot) + normal * eyeHeight);
        if (position_.sector != activeSector_) {
            activeSector_ = position_.sector;
            refreshActiveWindow();
        }
        forward_ = forward;
        cameraUp_ = normal;
        mode_ = Mode::walking;
        velocity_ = {};
        disturbance_ = {};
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
    if (!(std::abs(radius - w.radius) < 65.0f)) return false;
    ensureTerrain(slot);
    planet_ = slot;
    position_ = w.center + (surfaceRel(normal, planet_) + normal * eyeHeight);
    forward_ = forward;
    cameraUp_ = normal;
    mode_ = Mode::walking;
    velocity_ = {};
    disturbance_ = {};
    return true;
}

int Survey::discoverySlot(unsigned worldIndex) const
{
    if (worldIndex >= worldCount_) return -1;
    if (!streaming_) return worldIndex < 2 ? static_cast<int>(worldIndex) : -1;
    const BodyId id = worlds_[worldIndex].id;
    if (id == makeBodyId({0, 0, 0}, 16u)) return 0;
    if (id == makeBodyId({1, 0, 1}, 16u)) return 1;
    return -1;
}

unsigned Survey::records() const
{
    const int slot = discoverySlot(planet_);
    return slot >= 0 ? ((discoveries_ >> (slot * 3)) & 7u) : 0u;
}

void Survey::record(unsigned flag)
{
    const int slot = discoverySlot(planet_);
    if (slot >= 0) discoveries_ |= static_cast<std::uint8_t>((flag & 7u) << (slot * 3));
}

} // namespace far_daylight
