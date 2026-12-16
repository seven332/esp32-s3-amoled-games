#pragma once

#include "survey.h"

namespace far_daylight {

inline constexpr unsigned maxWorldsPerSector = 2;

struct SectorStar {
    char name[maxNameLength];
    StarKind kind;
    BodyId id;
    SectorPos center;
    float radius;
    float exclusionRadius;
    float rotationRate;
    std::uint32_t seed;
};

struct SectorWorld {
    char name[maxNameLength];
    char star[maxNameLength];
    const char* habitat;
    const char* behavior;
    WorldKind kind;
    BodyId id;
    SectorCoord homeSector;
    SectorPos center;
    Vec orbitRight;
    Vec orbitForward;
    float orbitRadius;
    float orbitRate;
    float spinRate;
    bool tidallyLocked;
    float radius;
    float exclusionRadius;
    Vec ringNormal;
    float ringInnerRadius;
    float ringOuterRadius;
    std::uint32_t seed;
    float phase;
    Vec habitatNormal;
    float channelBearing;
};

struct SectorDust {
    SectorPos center;
    std::uint32_t seed;
};

struct SectorData {
    bool hasSystem = false;
    SectorStar star{};
    unsigned worldCount = 0;
    std::array<SectorWorld, maxWorldsPerSector> worlds{};
    bool hasDust = false;
    SectorDust dust{};
};

SectorData generateSector(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord);

} // namespace far_daylight
