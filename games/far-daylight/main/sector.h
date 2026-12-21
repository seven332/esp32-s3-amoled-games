#pragma once

#include "survey.h"

namespace far_daylight {

inline constexpr unsigned maxWorldsPerSector = 2;
inline constexpr unsigned maxMoonsPerSector = maxWorldsPerSector * maxMoonsPerWorld;
inline constexpr unsigned maxBeltsPerSector = 2;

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

struct SectorMoon {
    char name[maxNameLength];
    MoonKind kind;
    BodyId id;
    BodyId parentWorldId;
    unsigned parentWorldIndex;
    SectorCoord homeSector;
    Vec orbitRight;
    Vec orbitForward;
    Vec orbitNormal;
    float orbitRadius;
    float orbitRate;
    float orbitPhase0;
    float radius;
    float exclusionRadius;
    std::uint32_t seed;
};

struct SectorComet {
    char name[maxNameLength];
    BodyId id;
    SectorCoord homeSector;
    Vec periDir;
    Vec orbPerp;
    float semiMajor;
    float eccentricity;
    float orbitRate;
    float meanAnomaly0;
    float radius;
    float exclusionRadius;
    float tailScale;
    std::uint32_t seed;
};

struct SectorBelt {
    char name[maxNameLength];
    BeltKind kind;
    BodyId id;
    BodyId parentWorldId;
    int parentWorldIndex; // -1 for star-hosted, 0..maxWorldsPerSector-1 for world-hosted
    SectorCoord homeSector;
    Vec planeRight;
    Vec planeForward;
    Vec planeNormal;
    float innerRadius;
    float outerRadius;
    float halfThickness;
    float cellSize;
    float orbitRate;
    float phase0;
    float icyFraction;
    float density;
    float clumpStrength;
    std::uint32_t seed;
};

struct SectorDust {
    SectorPos center{};
    std::uint32_t seed = 0;
    float radius = dustRadius;
    NebulaKind kind = NebulaKind::darkDust;
    std::uint8_t hueShift = 128u;
};

struct SectorData {
    bool hasSystem = false;
    SectorStar star{};
    unsigned worldCount = 0;
    std::array<SectorWorld, maxWorldsPerSector> worlds{};
    unsigned moonCount = 0;
    std::array<SectorMoon, maxMoonsPerSector> moons{};
    bool hasComet = false;
    SectorComet comet{};
    unsigned beltCount = 0;
    std::array<SectorBelt, maxBeltsPerSector> belts{};
    bool hasDust = false;
    SectorDust dust{};
};

void generateSectorInto(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord, SectorData& out);
SectorData generateSector(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord);

} // namespace far_daylight
