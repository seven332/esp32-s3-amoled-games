#pragma once

#include "survey.h"
#include <cstdint>

namespace far_daylight {

struct TraitRgb {
    int r;
    int g;
    int b;
};

struct WorldTraits {
    bool landable;
    const char* habitatLabel;
    const char* behaviorLabel;
    float minElevation;
    float maxElevation;
    float baseLandableRadius;
    MoonKind defaultMoonKind;
    std::uint32_t speciesSeedSalt;
    std::uint32_t nicheSeedSalt;
    unsigned baseFrondMin;
    float stoneAlongScale;
    float stoneRidgeScale;
    int stoneCrestMix;
    float commCenterHeight;
    float commBoundNormal;
    float commBoundDisturbed;
    float moonPlanetshineCoeff;
    // Atmospheric sky / horizon palette
    TraitRgb sky;
    TraitRgb fog;
    TraitRgb ground;
    TraitRgb high;
    // Surface terrain material palette
    TraitRgb matFloor;
    TraitRgb matCrest;
    TraitRgb matStrata;
    TraitRgb matShade;
    // Orbital / space view palette
    TraitRgb orbitBasin;
    TraitRgb orbitPlain;
    TraitRgb orbitRidge;
    TraitRgb orbitNight;
    TraitRgb orbitAir;
    float orbitAtmosphereScale;
};

struct StarTraits {
    const char* hudHint;
    float procRadiusMin;
    float procRadiusSpan;
    float procRotRateMin;
    float procRotRateSpan;
    float procRockyChance;
    float procGasGiantChance;
    float procGasGiantRadiusMin;
    float procGasGiantRadiusSpan;
    bool procLandableTidallyLocked;
    TraitRgb duskHorizon;
    // Atmospheric sky disc/limb style
    TraitRgb skyCoreBase;
    TraitRgb skyLimbBase;
    TraitRgb skyOuterBase;
    TraitRgb skyCoreRedden;
    TraitRgb skyLimbRedden;
    float skyU1;
    float skyU2;
    // Space photosphere & corona style
    float spaceTilt;
    float spaceU1;
    float spaceU2;
    float spaceChromo;
    float analyticTemp;
    TraitRgb coronaInner;
    TraitRgb coronaOuter;
    TraitRgb distantCore;
    TraitRgb distantHalo;
};

struct MoonTraits {
    const char* hudHint;
    TraitRgb dark;
    TraitRgb mid;
    TraitRgb bright;
    TraitRgb night;
    float craterDepthMacro;
    float craterDepthMicro;
    float craterRimMacro;
    float craterRimMicro;
};

struct NebulaTraits {
    const char* hudHint;
    float coreRadiusRatio;
};

inline constexpr WorldTraits canyonRockyTraits{
    true,
    "Amber fans / sailwings",
    "Sailwings feeding",
    -28.0f,
    56.0f,
    315.0f,
    MoonKind::basaltic,
    0x517cc1b7u,
    0x243f6a88u,
    3u,
    1.11f,
    0.55f,
    69,
    22.0f,
    84.0f,
    105.0f,
    0.045f,
    {49, 47, 78},
    {200, 137, 109},
    {89, 38, 48},
    {214, 120, 68},
    {103, 53, 41},
    {235, 161, 104},
    {164, 86, 66},
    {39, 31, 48},
    {98, 43, 45},
    {181, 96, 58},
    {248, 193, 125},
    {12, 9, 19},
    {255, 165, 98},
    1.029f,
};

inline constexpr WorldTraits geothermalIceTraits{
    true,
    "Rim colonies / tripod grazers",
    "Grazers at the vent",
    -22.0f,
    40.0f,
    285.0f,
    MoonKind::icy,
    0x9e3779b9u,
    0x85a308d3u,
    5u,
    0.63f,
    1.05f,
    135,
    14.0f,
    44.0f,
    58.0f,
    0.045f,
    {19, 48, 91},
    {130, 187, 209},
    {28, 71, 98},
    {173, 227, 235},
    {40, 111, 150},
    {209, 236, 239},
    {74, 134, 164},
    {23, 47, 82},
    {32, 76, 118},
    {83, 161, 192},
    {230, 251, 247},
    {6, 13, 27},
    {121, 216, 255},
    1.020f,
};

inline constexpr WorldTraits gasGiantTraits{
    false,
    "Gas giant",
    "Upper cloud bands",
    0.0f,
    0.0f,
    0.0f,
    MoonKind::icy,
    0x9e3779b9u,
    0x85a308d3u,
    5u,
    1.0f,
    0.55f,
    69,
    0.0f,
    0.0f,
    0.0f,
    0.055f,
    {36, 42, 68},
    {212, 172, 118},
    {154, 108, 64},
    {242, 224, 178},
    {103, 53, 41},
    {235, 161, 104},
    {164, 86, 66},
    {39, 31, 48},
    {154, 108, 64},
    {212, 172, 108},
    {242, 224, 178},
    {10, 9, 18},
    {238, 206, 148},
    1.024f,
};

inline constexpr StarTraits yellowGTraits{
    "G-type yellow star",
    900.0f,
    220.0f,
    0.038f,
    0.018f,
    0.65f,
    0.60f,
    400.0f,
    90.0f,
    false,
    {218, 96, 52},
    {255, 246, 212},
    {254, 174, 70},
    {176, 94, 42},
    {255, 206, 126},
    {236, 108, 40},
    0.42f,
    0.22f,
    0.126f,
    0.42f,
    0.22f,
    0.045f,
    0.76f,
    {254, 174, 68},
    {156, 68, 20},
    {255, 246, 206},
    {254, 174, 68},
};

inline constexpr StarTraits redMTraits{
    "M-type red dwarf",
    700.0f,
    120.0f,
    0.058f,
    0.024f,
    0.35f,
    0.45f,
    400.0f,
    45.0f,
    true,
    {154, 46, 36},
    {255, 192, 128},
    {226, 56, 36},
    {148, 36, 44},
    {240, 118, 70},
    {186, 34, 24},
    0.50f,
    0.24f,
    0.244f,
    0.50f,
    0.24f,
    0.075f,
    0.72f,
    {218, 52, 32},
    {128, 22, 30},
    {255, 198, 134},
    {226, 56, 36},
};

inline constexpr MoonTraits basalticMoonTraits{
    "Basaltic moon",
    {54, 52, 58},
    {134, 130, 126},
    {212, 206, 198},
    {4, 5, 9},
    0.34f,
    0.24f,
    0.18f,
    0.22f,
};

inline constexpr MoonTraits icyMoonTraits{
    "Icy moon",
    {104, 132, 162},
    {186, 204, 220},
    {242, 248, 254},
    {5, 8, 14},
    0.22f,
    0.16f,
    0.18f,
    0.28f,
};

inline constexpr NebulaTraits darkDustTraits{
    "Crossing the dust cloud",
    dustCoreRadius / dustRadius,
};

inline constexpr NebulaTraits emissionFilamentTraits{
    "Inside emission nebula",
    0.80f,
};

inline constexpr NebulaTraits thinShellRemnantTraits{
    "Crossing supernova remnant",
    0.92f,
};

// Exhaustive switches without default force -Werror=switch diagnostics when new #45 kinds are added.
inline constexpr const WorldTraits& worldTraits(WorldKind kind)
{
    switch (kind) {
    case WorldKind::canyonRocky: return canyonRockyTraits;
    case WorldKind::geothermalIce: return geothermalIceTraits;
    case WorldKind::gasGiant: return gasGiantTraits;
    }
    return canyonRockyTraits;
}

inline constexpr const StarTraits& starTraits(StarKind kind)
{
    switch (kind) {
    case StarKind::yellowG: return yellowGTraits;
    case StarKind::redM: return redMTraits;
    }
    return yellowGTraits;
}

inline constexpr const MoonTraits& moonTraits(MoonKind kind)
{
    switch (kind) {
    case MoonKind::basaltic: return basalticMoonTraits;
    case MoonKind::icy: return icyMoonTraits;
    }
    return basalticMoonTraits;
}

inline constexpr const NebulaTraits& nebulaTraits(NebulaKind kind)
{
    switch (kind) {
    case NebulaKind::darkDust: return darkDustTraits;
    case NebulaKind::emissionFilament: return emissionFilamentTraits;
    case NebulaKind::thinShellRemnant: return thinShellRemnantTraits;
    }
    return darkDustTraits;
}

} // namespace far_daylight
