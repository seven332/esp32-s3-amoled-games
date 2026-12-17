#include "benchmark_suite.h"
#include "sector.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace far_daylight {
namespace {

constexpr BenchmarkSceneSpec kSpecs[BenchmarkRunner::totalScenes]{
    // id            title                       category                        warm  meas  fps    maxMs  reset  drift
    {"S1-SPACE",   "Deep Space + Dust",          BenchmarkCategory::space,        30u, 120u, 30.0f, 40.0f, false, false},
    {"S2-RING",    "Saffron Ring Close-Up",      BenchmarkCategory::space,        30u, 120u, 30.0f, 40.0f, false, false},
    {"S3-BACKLIT", "Backlit Ring + Corona",      BenchmarkCategory::space,        30u, 120u, 30.0f, 40.0f, false, false},
    {"S4-BAKE",    "Cold SpaceMaps Bake",        BenchmarkCategory::space,         0u, 120u, 30.0f, 40.0f, true,  false},
    {"T1-CLOUD",   "Cloud Veil Seam 120m",       BenchmarkCategory::transition,    0u, 150u, 30.0f, 40.0f, false, false},
    {"A1-CANYON",  "Copper Canyon Flyover",      BenchmarkCategory::atmospheric,  20u, 150u, 30.0f, 40.0f, false, true},
    {"A2-COMM",    "Canyon Habitat Close-Up",    BenchmarkCategory::atmospheric,  20u, 150u, 30.0f, 40.0f, false, true},
    {"A3-ICEMIST", "Cinder-2D I Mist Pan",       BenchmarkCategory::atmospheric,  20u, 180u, 30.0f, 40.0f, false, true},
    {"A-WALK",     "Surface Walk Stability",     BenchmarkCategory::atmospheric,  10u, 180u, 30.0f, 40.0f, false, true},
    {"A-LOD",      "Ice Climb & Descent LOD",    BenchmarkCategory::atmospheric,  10u, 150u, 30.0f, 40.0f, false, true},
};

const BodyId kCopperCanyonId = makeBodyId({0, 0, 0}, 16u);
const BodyId kSaffronRingId = makeBodyId({0, 0, 0}, 17u);
const BodyId kGlacierBasinId = makeBodyId({1, 0, 1}, 16u);

Vec tangentDir(Vec v, Vec up)
{
    return unit(v - up * dot(v, up), unit(cross({1.0f, 0.0f, 0.0f}, up), {0.0f, 0.0f, 1.0f}));
}

struct SectorWorld0Info {
    bool valid = false;
    BodyId id = 0;
    Vec habitatNormal{0.0f, 1.0f, 0.0f};
    float radius = 340.0f;
    SectorPos center{};
};

// Keep ~1.2 KiB SectorData in a leaf stack frame so it pops before Survey::loadSave/teleport runs.
[[gnu::noinline]] SectorWorld0Info fetchSectorWorld0(SectorCoord coord)
{
    const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, coord);
    if (!sec.hasSystem || sec.worldCount == 0u) return {};
    return {true, sec.worlds[0].id, sec.worlds[0].habitatNormal, sec.worlds[0].radius, sec.worlds[0].center};
}

[[gnu::noinline]] void resetStreamingState(Survey& game, UniverseSave& save, double clockSeconds)
{
    save = UniverseSave{};
    save.universeSeed = defaultUniverseSeed;
    save.genVersion = currentGenVersion;
    save.hasLanding = false;
    save.clockSeconds = clockSeconds;
    (void)game.loadSave(save);
}

[[gnu::noinline]] void loadLandedState(Survey& game, UniverseSave& save, double clockSeconds,
                                       SectorCoord sector, BodyId worldId, Vec normal, Vec forward)
{
    save = UniverseSave{};
    save.universeSeed = defaultUniverseSeed;
    save.genVersion = currentGenVersion;
    save.hasLanding = true;
    save.clockSeconds = clockSeconds;
    save.landing.sector = sector;
    save.landing.worldId = worldId;
    save.landing.normal = normal;
    save.landing.forward = forward;
    (void)game.loadSave(save);
}

unsigned findWorldSlot(const Survey& game, BodyId id)
{
    for (unsigned i = 0; i < game.activeWorldCount(); ++i) {
        if (game.world(i).id == id) return i;
    }
    return 0u;
}

Vec pickSunlitBodyNormal(const Survey& game, unsigned worldIdx, Vec hintBody)
{
    const Vec sunBody = game.starLightBody(worldIdx);
    const Vec mixed = sunBody * 0.80f + unit(hintBody, {0.0f, 1.0f, 0.0f}) * 0.35f;
    return unit(mixed, sunBody);
}

unsigned pickSunlitCommunity(const Survey& game, unsigned worldIdx)
{
    const auto& w = game.world(worldIdx);
    const Vec sunBody = game.starLightBody(worldIdx);
    unsigned best = 0u;
    float bestDot = -2.0f;
    for (unsigned ci = 0; ci < w.communityCount; ++ci) {
        const float d = dot(w.communities[ci].normal, sunBody);
        if (d > bestDot) {
            bestDot = d;
            best = ci;
        }
    }
    return best;
}

void setupSpaceOverview(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 120.0);
    const unsigned wi = findWorldSlot(game, kCopperCanyonId);
    const auto& w = game.world(wi);
    const auto& star = game.hostStar(wi);
    const Vec toStar = unit(star.center - w.center, {1.0f, 0.0f, 0.0f});
    const Vec side = unit(cross({0.0f, 1.0f, 0.0f}, toStar), {0.0f, 0.0f, 1.0f});
    // Place camera on sunlit side framing Copper Canyon, Ash Moon, Amber Sun direction, and dust cloud.
    const SectorPos camPos = w.center + toStar * 640.0f + side * 860.0f + Vec{0.0f, 190.0f, 0.0f};
    const Vec dirWorld = unit(w.center - camPos, {0.0f, 0.0f, 1.0f});
    const Vec dirDust = game.hasDust() ? unit(game.dust() - camPos, dirWorld) : dirWorld;
    const Vec aim = unit(dirWorld * 0.90f + dirDust * 0.10f, dirWorld);
    game.teleport(camPos, aim);
}

void setupRingCloseup(Survey& game, UniverseSave& save, bool backlit)
{
    resetStreamingState(game, save, 180.0);
    const unsigned wi = findWorldSlot(game, kSaffronRingId);
    const auto& w = game.world(wi);
    const auto& star = game.hostStar(wi);
    Vec n = unit(w.ringNormal, {0.0f, 1.0f, 0.0f});
    if (n.y < 0.0f) n = n * -1.0f;
    const Vec sunDir = unit(star.center - w.center, {1.0f, 0.0f, 0.0f});
    const Vec planeSun = tangentDir(sunDir, n);
    const Vec side = unit(cross(n, planeSun), {0.0f, 0.0f, 1.0f});
    if (!backlit) {
        // Sunlit 3/4 view above the ring plane so both front and back ring arcs + planet umbra fill the viewport.
        const SectorPos camPos = w.center + planeSun * (w.radius * 2.55f) + side * (w.radius * 1.20f) +
                                 n * (w.radius * 0.92f);
        game.teleport(camPos, unit(w.center - camPos, {0.0f, 0.0f, 1.0f}));
    } else {
        // Anti-solar limb view looking past Saffron Ring's shadow and backlit rings directly toward Amber Sun.
        const SectorPos camPos = w.center - planeSun * (w.radius * 2.75f) + side * (w.radius * 0.45f) +
                                 n * (w.radius * 0.68f);
        const SectorPos target = w.center + planeSun * (w.radius * 0.25f) + side * (w.radius * 0.12f);
        game.teleport(camPos, unit(target - camPos, {0.0f, 0.0f, 1.0f}));
    }
}

void setupColdBake(Survey& game, UniverseSave& save, SpaceMaps* maps)
{
    if (maps) maps->reset();
    resetStreamingState(game, save, 260.0);
    // Enter companion curated sector (1,0,1) cold so Glacier Basin, its star, moon, and dust bake incrementally.
    const SectorWorld0Info info = fetchSectorWorld0({1, 0, 1});
    const SectorPos approxCenter = info.valid ? info.center : SectorPos{{1, 0, 1}, {}};
    game.teleport(approxCenter + Vec{0.0f, 400.0f, -1800.0f}, {0.0f, 0.0f, 1.0f});
    const unsigned wi = findWorldSlot(game, kGlacierBasinId);
    const auto& w = game.world(wi);
    const auto& star = game.hostStar(wi);
    const Vec toStar = unit(star.center - w.center, {1.0f, 0.0f, 0.0f});
    const Vec side = unit(cross({0.0f, 1.0f, 0.0f}, toStar), {0.0f, 0.0f, 1.0f});
    const SectorPos camPos = w.center + toStar * 760.0f + side * 560.0f + Vec{0.0f, 160.0f, 0.0f};
    const Vec aim = unit(w.center - camPos, {0.0f, 0.0f, 1.0f});
    game.teleport(camPos, aim);
}

[[gnu::noinline]] void setupCloudSeam(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 150.0);
    const unsigned wi = findWorldSlot(game, kCopperCanyonId);
    game.ensureTerrain(wi);
    const auto& w = game.world(wi);
    const Vec nBody = pickSunlitBodyNormal(game, wi, w.habitatNormal);
    const Vec upWorld = unit(game.bodyToWorld(nBody, wi), {0.0f, 1.0f, 0.0f});
    const Vec tangWorld = tangentDir(game.bodyToWorld({0.0f, 0.0f, 1.0f}, wi), upWorld);
    const SectorPos surf = w.center + game.bodyToWorld(game.surfaceRel(nBody, wi), wi);
    // Start cleanly above the 141 m cloud-veil edge pitching down across the 120 m representation seam.
    const SectorPos camPos = surf + upWorld * 148.0f;
    const Vec fwd = unit(tangWorld * 0.78f - upWorld * 0.625f, tangWorld);
    game.teleport(camPos, fwd);
}

[[gnu::noinline]] void setupCanyonFlyover(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 160.0);
    const unsigned wi = findWorldSlot(game, kCopperCanyonId);
    game.ensureTerrain(wi);
    const auto& w = game.world(wi);
    const Vec nBody = pickSunlitBodyNormal(game, wi, unit(w.habitatNormal + Vec{0.25f, 0.0f, -0.20f}));
    const Vec upWorld = unit(game.bodyToWorld(nBody, wi), {0.0f, 1.0f, 0.0f});
    const Vec tangWorld = tangentDir(game.bodyToWorld({1.0f, 0.0f, 0.35f}, wi), upWorld);
    const SectorPos surf = w.center + game.bodyToWorld(game.surfaceRel(nBody, wi), wi);
    const SectorPos camPos = surf + upWorld * 40.0f;
    const Vec fwd = unit(tangWorld * 0.985f - upWorld * 0.17f, tangWorld);
    game.teleport(camPos, fwd);
}

[[gnu::noinline]] void setupHabitatCloseup(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 180.0);
    const unsigned wi = findWorldSlot(game, kCopperCanyonId);
    game.ensureTerrain(wi);
    const auto& w = game.world(wi);
    const unsigned ci = pickSunlitCommunity(game, wi);
    const Vec targetNormal = w.communityCount > 0u ? w.communities[ci].normal : pickSunlitBodyNormal(game, wi, w.habitatNormal);
    const Vec east = tangentDir({1.0f, 0.0f, 0.0f}, targetNormal);
    const float offsetAngle = 18.0f / std::max(w.radius, 100.0f);
    const Vec startNormal = unit(targetNormal * std::cos(offsetAngle) - east * std::sin(offsetAngle), targetNormal);
    const Vec lookBody = tangentDir(targetNormal - startNormal, startNormal);

    loadLandedState(game, save, 180.0, {0, 0, 0}, kCopperCanyonId, startNormal, lookBody);
}

[[gnu::noinline]] void setupIceMistTelemetry(Survey& game, UniverseSave& save)
{
    // Exact hardware telemetry sector (-1,0,1) Cinder-2D I at clk = 31466.5 s.
    const SectorCoord hwSec{-1, 0, 1};
    const SectorWorld0Info info = fetchSectorWorld0(hwSec);
    if (!info.valid) {
        resetStreamingState(game, save, 31466.5);
        return;
    }
    const Vec hn = unit(info.habitatNormal, {0.0f, 1.0f, 0.0f});
    const Vec he = unit(cross(hn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
    const Vec hno = cross(he, hn);
    const Vec hSiteN = unit(hn * info.radius - he * 18.0f, hn);
    const Vec hFwd = unit(he - hSiteN * dot(he, hSiteN), hno);

    loadLandedState(game, save, 31466.5, hwSec, info.id, hSiteN, hFwd);
}

[[gnu::noinline]] void setupSurfaceWalkStability(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 140.0);
    const unsigned wi = findWorldSlot(game, kCopperCanyonId);
    game.ensureTerrain(wi);
    const auto& w = game.world(wi);
    const Vec nBody = pickSunlitBodyNormal(game, wi, unit(w.habitatNormal + Vec{-0.30f, 0.0f, 0.25f}));
    const Vec tangBody = tangentDir({0.85f, 0.0f, 0.52f}, nBody);
    // Pitch slightly down (-0.08 rad) so mid-range and horizon CDLOD ridges span most of the frame while walking.
    const Vec fwdBody = unit(tangBody * 0.9968f - nBody * 0.080f, tangBody);

    loadLandedState(game, save, 140.0, {0, 0, 0}, kCopperCanyonId, nBody, fwdBody);
}

void setupIceLodTransition(Survey& game, UniverseSave& save)
{
    resetStreamingState(game, save, 240.0);
    const SectorWorld0Info info = fetchSectorWorld0({1, 0, 1});
    const SectorPos approxCenter = info.valid ? info.center : SectorPos{{1, 0, 1}, {}};
    game.teleport(approxCenter + Vec{0.0f, 450.0f, 0.0f}, {0.0f, -1.0f, 0.0f});
    const unsigned wi = findWorldSlot(game, kGlacierBasinId);
    game.ensureTerrain(wi);
    const auto& w = game.world(wi);
    const unsigned ci = pickSunlitCommunity(game, wi);
    const Vec nBody = w.communityCount > 0u ? w.communities[ci].normal : pickSunlitBodyNormal(game, wi, w.habitatNormal);
    const Vec upWorld = unit(game.bodyToWorld(nBody, wi), {0.0f, 1.0f, 0.0f});
    const Vec tangWorld = tangentDir(game.bodyToWorld({0.0f, 0.0f, 1.0f}, wi), upWorld);
    const SectorPos surf = w.center + game.bodyToWorld(game.surfaceRel(nBody, wi), wi);
    // Start at ~80 m altitude looking down across sunlit Glacier Basin terrain & vents, descend through
    // 125m/55m mist LOD and 29m stone-fade thresholds to ~14 m, then pull back across 29m/55m again.
    const SectorPos camPos = surf + upWorld * 78.0f;
    const Vec fwd = unit(tangWorld * 0.78f - upWorld * 0.625f, tangWorld);
    game.teleport(camPos, fwd);
}

Controls controlsForScene(unsigned sceneIdx, unsigned frame, const Survey& game)
{
    switch (sceneIdx) {
    case 0u: // S1-SPACE
        return {true, 0.045f, 0.01f};
    case 1u: // S2-RING
        return {true, -0.16f, -0.02f};
    case 2u: // S3-BACKLIT
        return {true, 0.10f, 0.01f};
    case 3u: // S4-BAKE
        return {true, 0.03f, 0.0f};
    case 4u: { // T1-CLOUD: descend across 120 m seam, level out, climb back to space
        if (frame < 56u) return {true, 0.0f, -0.06f};
        if (frame < 84u) return {true, 0.0f, 0.92f};
        return {true, 0.0f, 0.10f};
    }
    case 5u: { // A1-CANYON: low-altitude S-turn cruise with deterministic altitude guard
        const float alt = game.altitude();
        float pitch = 0.0f;
        if (alt < 30.0f) pitch = 0.45f;
        else if (alt < 36.0f) pitch = 0.18f;
        else if (alt > 54.0f) pitch = -0.35f;
        else if (alt > 46.0f) pitch = -0.14f;
        const float turn = std::sin(static_cast<float>(frame) * 0.075f) * 0.24f;
        return {true, turn, pitch};
    }
    case 6u: // A2-COMM: gentle walking arc around sunlit habitat community
        return {true, 0.18f, 0.0f};
    case 7u: // A3-ICEMIST: slow walk + 360 pan across geothermal vent mist field
        return frame < 110u ? Controls{true, 0.36f, 0.0f} : Controls{false, 0.65f, 0.0f};
    case 8u: // A-WALK: straight-ahead terrain walk (0..129) then gentle curved walk (130..189)
        return frame < 130u ? Controls{true, 0.0f, 0.0f} : Controls{true, 0.26f, 0.0f};
    case 9u: { // A-LOD: descend 78m -> ~14m looking at terrain/vents, then pull back across 29m/55m
        const float alt = game.altitude();
        if (frame < 95u) {
            const float pitch = alt < 14.0f ? 0.75f : (alt < 20.0f ? 0.25f : -0.18f);
            return {true, 0.05f, pitch};
        }
        const float pitch = alt > 68.0f ? -0.25f : (alt < 48.0f ? 0.55f : 0.15f);
        return {true, 0.06f, pitch};
    }
    default:
        return {false, 0.0f, 0.0f};
    }
}

} // namespace

const BenchmarkSceneSpec& BenchmarkRunner::spec(unsigned index)
{
    return kSpecs[index < totalScenes ? index : 0u];
}

int BenchmarkRunner::findSceneById(const char* id)
{
    if (!id) return -1;
    for (unsigned i = 0; i < totalScenes; ++i) {
        if (std::strcmp(kSpecs[i].id, id) == 0) return static_cast<int>(i);
    }
    return -1;
}

void BenchmarkRunner::beginScene(unsigned index, Survey& game, SpaceMaps* maps)
{
    sceneIndex_ = index < totalScenes ? index : 0u;
    frameInScene_ = 0u;
    switch (sceneIndex_) {
    case 0u: setupSpaceOverview(game, scratchSave_); break;
    case 1u: setupRingCloseup(game, scratchSave_, false); break;
    case 2u: setupRingCloseup(game, scratchSave_, true); break;
    case 3u: setupColdBake(game, scratchSave_, maps); break;
    case 4u: setupCloudSeam(game, scratchSave_); break;
    case 5u: setupCanyonFlyover(game, scratchSave_); break;
    case 6u: setupHabitatCloseup(game, scratchSave_); break;
    case 7u: setupIceMistTelemetry(game, scratchSave_); break;
    case 8u: setupSurfaceWalkStability(game, scratchSave_); break;
    case 9u: setupIceLodTransition(game, scratchSave_); break;
    default: setupSpaceOverview(game, scratchSave_); break;
    }
}

Controls BenchmarkRunner::stepFrame(Survey& game)
{
    const Controls c = controlsForScene(sceneIndex_, frameInScene_, game);
    game.step(benchmarkFixedDt, c);
    return c;
}

void BenchmarkRunner::advanceFrame()
{
    ++frameInScene_;
}

void BenchmarkRunner::formatHud(char* top, std::size_t topSize, char* bottom, std::size_t bottomSize,
                                unsigned cycle, double liveFps, double liveRenderMs) const
{
    const auto& s = currentSpec();
    if (top && topSize > 0u) {
        std::snprintf(top, topSize, "BENCH %u/%u %s C%u",
                      sceneIndex_ + 1u, totalScenes, s.id, cycle);
    }
    if (bottom && bottomSize > 0u) {
        if (inWarmup()) {
            std::snprintf(bottom, bottomSize, "WARM %u/%u | %s",
                          frameInScene_ + 1u, static_cast<unsigned>(s.warmupFrames), s.title);
        } else {
            std::snprintf(bottom, bottomSize, "%u/%u %.1ffps %.1fms | %s",
                          measureFrameIndex() + 1u, static_cast<unsigned>(s.measureFrames),
                          liveFps, liveRenderMs, s.title);
        }
    }
}

} // namespace far_daylight
