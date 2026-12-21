#include "space_internal.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <new>
#include <type_traits>

namespace far_daylight {
namespace {
using namespace scene;
using namespace space_detail;

template<bool Native>
void renderSpaceRange(const SpaceJob& job, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    starfieldStrip<Native>(*job.cam, job.stars.data(), job.starCount, job.starsOverflow, dst, stripY0, stripY1, yOffset);
    renderDistantStars<Native>(job.distantStars.data(), job.distantStarCount, dst, stripY0, stripY1, yOffset);
    if (job.distantNebulaCount > 0) {
        renderDistantNebulae<Native>(job.distantNebulae.data(), job.distantNebulaCount, dst, stripY0, stripY1, yOffset);
    }
    bool drewDust = !job.dust.visible && job.nebulaEdgeStarCount == 0;
    unsigned bi = 0;
    unsigned fi = 0;
    unsigned si = 0;
    const auto drawDust = [&]() {
        if (job.nebulaEdgeBackCount > 0) {
            renderDistantStars<Native>(job.nebulaEdgeStars.data(), job.nebulaEdgeBackCount,
                                       dst, stripY0, stripY1, yOffset);
        }
        if (job.dust.visible) {
            nebula<Native>(job.dust, *job.cam, *job.maps, dst, stripY0, stripY1, yOffset);
        }
        if (job.nebulaEdgeStarCount > job.nebulaEdgeBackCount) {
            renderDistantStars<Native>(job.nebulaEdgeStars.data() + job.nebulaEdgeBackCount,
                                       job.nebulaEdgeStarCount - job.nebulaEdgeBackCount,
                                       dst, stripY0, stripY1, yOffset);
        }
        drewDust = true;
    };
    const auto drawFrag = [&](unsigned idx) {
        const auto& f = job.beltFragments[idx];
        const PlanetSetup* parent = (f.parentWorld >= 0)
            ? &job.planets[static_cast<unsigned>(f.parentWorld)] : nullptr;
        const SpaceMaps::RingLutSlot* ringSlot = (f.checkFrontRing && parent && parent->ringLutSlot >= 0)
            ? &job.maps->ringLuts[static_cast<unsigned>(parent->ringLutSlot)] : nullptr;
        renderBeltFragment<Native>(f, job.beltClippedTris.data(), parent, ringSlot, dst, stripY0, stripY1, yOffset);
    };
    const auto drawSpeck = [&](unsigned idx) {
        const auto& sp = job.beltSpecks[idx];
        const PlanetSetup* parent = (sp.parentWorld >= 0)
            ? &job.planets[static_cast<unsigned>(sp.parentWorld)] : nullptr;
        const SpaceMaps::RingLutSlot* ringSlot = (sp.checkFrontRing && parent && parent->ringLutSlot >= 0)
            ? &job.maps->ringLuts[static_cast<unsigned>(parent->ringLutSlot)] : nullptr;
        renderBeltSpeck<Native>(sp, parent, ringSlot, dst, stripY0, stripY1, yOffset);
    };

    // Back-to-front merge across macro bodies, dust, distant belt specks, and nearby 3D belt fragments.
    while (bi < job.bodyCount || fi < job.beltFragmentCount || si < job.beltSpeckCount || !drewDust) {
        const float dBody = bi < job.bodyCount ? job.bodies[bi].surfaceDist : -1e30f;
        const float dFrag = fi < job.beltFragmentCount ? job.beltFragments[fi].surfaceDist : -1e30f;
        const float dSpeck = si < job.beltSpeckCount ? job.beltSpecks[si].depth : -1e30f;
        const float dDust = !drewDust ? job.dustSurfaceDist : -1e30f;

        if (!drewDust && dDust >= dBody && dDust >= dFrag && dDust >= dSpeck) {
            drawDust();
            continue;
        }
        if (si < job.beltSpeckCount && dSpeck >= dBody && dSpeck >= dFrag) {
            drawSpeck(si++);
            continue;
        }
        if (fi < job.beltFragmentCount && dFrag >= dBody) {
            drawFrag(fi++);
            continue;
        }
        const auto& body = job.bodies[bi];
        if (body.kind == SpaceBodyKind::star) {
            const auto& s = job.starDiscs[body.slot];
            const SpaceMaps::StarSurface* map = s.cacheSlot >= 0
                ? &job.maps->stars[static_cast<unsigned>(s.cacheSlot)] : nullptr;
            StarOccluders occluders{};
            if (s.visible && s.box.bottom > stripY0 && s.box.top < stripY1) {
                for (unsigned k = bi + 1u; k < job.bodyCount; ++k) {
                    if (job.bodies[k].kind != SpaceBodyKind::world) continue;
                    const auto& occ = job.planets[job.bodies[k].slot];
                    if (!occ.visible || occ.globe >= -1.0f) continue;
                    if (occ.box.right <= s.box.left || occ.box.left >= s.box.right ||
                        occ.box.bottom <= std::max(stripY0, s.box.top) ||
                        occ.box.top >= std::min(stripY1, s.box.bottom)) {
                        continue;
                    }
                    occluders.planets[occluders.count++] = &occ;
                }
            }
            renderStar<Native>(s, map, occluders, dst, stripY0, stripY1, yOffset);
        } else if (body.kind == SpaceBodyKind::world) {
            const auto& p = job.planets[body.slot];
            const SpaceMaps::Surface* map = p.cacheSlot >= 0
                ? &job.maps->surfaces[static_cast<unsigned>(p.cacheSlot)] : nullptr;
            const SpaceMaps::RingLutSlot* ringSlot = p.ringLutSlot >= 0
                ? &job.maps->ringLuts[static_cast<unsigned>(p.ringLutSlot)] : nullptr;
            planet<Native>(p, map, ringSlot, dst, stripY0, stripY1, yOffset);
            if (p.ringVisible) renderRing<Native>(p, ringSlot, dst, stripY0, stripY1, yOffset);
        } else if (body.kind == SpaceBodyKind::moon) {
            const auto& m = job.moons[body.slot];
            const SpaceMaps::MoonSurface* map = m.cacheSlot >= 0
                ? &job.maps->moons[static_cast<unsigned>(m.cacheSlot)] : nullptr;
            const PlanetSetup* parent = &job.planets[m.parentWorld];
            const SpaceMaps::RingLutSlot* ringSlot = (m.checkFrontRing && parent->ringLutSlot >= 0)
                ? &job.maps->ringLuts[static_cast<unsigned>(parent->ringLutSlot)] : nullptr;
            renderMoon<Native>(m, map, parent, ringSlot, dst, stripY0, stripY1, yOffset);
        } else {
            renderComet<Native>(job.comets[body.slot], dst, stripY0, stripY1, yOffset);
        }
        ++bi;
    }
}
} // namespace

MoonEclipseParams prepareMoonEclipse(const Camera& cam, const World& parent,
                                     const Star& hostStar, Vec moonCenterView, float moonRadius)
{
    MoonEclipseParams out{};
    const Vec toStarWorld = hostStar.center - parent.center;
    const float dStar = magnitude(toStarWorld);
    if (dStar <= hostStar.radius + parent.radius) return out;
    out.parentCenterView = cam.toView(parent.center - cam.position);
    out.sunDirView = cam.toView(toStarWorld * (1.0f / dStar));
    out.parentRadius = parent.radius;
    out.tanStarAngle = hostStar.radius / dStar;
    out.atmosphericParent = isLandableWorld(parent.kind);
    const Vec relM = moonCenterView - out.parentCenterView;
    const float dBehind = -dot(relM, out.sunDirView);
    if (dBehind + moonRadius <= 0.0f) return out;
    const float maxPenumbraR = out.parentRadius + (dBehind + moonRadius) * out.tanStarAngle;
    const Vec perpVec = relM + out.sunDirView * dBehind;
    const float thresh = maxPenumbraR + moonRadius;
    out.active = dot(perpVec, perpVec) < thresh * thresh;
    return out;
}

Color sampleMoonSurface(const SpaceMaps::MoonSurface& map, Vec normal)
{
    return sampleMoonSurfaceFast(map, normal);
}

Color analyticMoonAlbedo(MoonKind kind, std::uint32_t seed, Vec bodyNormal)
{
    return analyticMoonAlbedoFast(kind, seed, bodyNormal);
}

Color shadeMoonPixel(MoonKind kind, std::uint32_t seed, const SpaceMaps::MoonSurface* map,
                     Vec worldNormalView, Vec bodyNormal, Vec hitPointView, Vec sunDirView,
                     Vec parentDirView, float planetshineStrength,
                     const MoonEclipseParams& eclipse)
{
    return shadeMoonCorePublic(kind, seed, map, worldNormalView, bodyNormal, hitPointView,
                               sunDirView, parentDirView, planetshineStrength, eclipse);
}

void drawSpace(const Survey& game, const Camera& cam, SpaceMaps& maps, std::uint16_t* out,
               ParallelExecutor parallel, std::uint16_t* const* bandPixels, SpaceBakeMode bakeMode,
               RenderProfile* profile, BandPostOp postOp)
{
    static_assert(sizeof(SpaceJob) <= sizeof(maps.jobScratch.bytes), "SpaceJob exceeds SpaceMaps::jobScratch");
    static_assert(alignof(SpaceJob) <= alignof(SpaceMaps::JobScratch), "SpaceJob alignment exceeds SpaceMaps::jobScratch");
    static_assert(std::is_trivially_destructible_v<SpaceJob>, "SpaceJob must stay trivially destructible");
    const auto clock = profile ? profile->clockUs : nullptr;
    const std::uint32_t maxBakeUs = profile ? profile->maxBakeUs : 0u;
    if (profile) {
        profile->reset(clock, maxBakeUs);
        profile->mode = RenderProfile::Mode::space;
    }
    const std::int64_t tStart = clock ? clock() : 0;
    // Default-construct SpaceJob in PSRAM scratch to avoid zeroing ~20 KiB every frame; every active
    // field and slot up to wc/sc/mc/cc/bodyCount/starCount/distantStarCount/belt counts is initialized below.
    auto& job = *new (maps.jobScratch.bytes) SpaceJob;
    job.cam = &cam;
    job.maps = &maps;
    job.out = out;
    job.bandPixels = bandPixels;
    job.profile = profile;
    job.postOp = postOp;
    const unsigned wc = game.activeWorldCount();
    const unsigned sc = game.activeStarCount();
    const unsigned mc = game.activeMoonCount();
    const unsigned cc = game.activeCometCount();
    job.bodyCount = 0;
    auto powerDist = [](float distSq, float radius) {
        const float p = distSq - radius * radius;
        return p > 0.0f ? std::sqrt(p) : 0.0f;
    };
    for (unsigned i = 0; i < wc; ++i) {
        const auto& world = game.world(i);
        const Vec rel = world.center - cam.position;
        job.bodies[job.bodyCount++] = {powerDist(dot(rel, rel), world.radius), i, SpaceBodyKind::world};
        job.planets[i] = preparePlanet(cam, world, game.starLight(i));
    }
    for (unsigned i = 0; i < sc; ++i) {
        const auto& star = game.star(i);
        const Vec rel = star.center - cam.position;
        job.bodies[job.bodyCount++] = {powerDist(dot(rel, rel), star.radius), i, SpaceBodyKind::star};
        job.starDiscs[i] = prepareStar(cam, star, game.clock());
    }
    for (unsigned i = 0; i < mc; ++i) {
        const auto& moon = game.moon(i);
        const Vec rel = moon.center - cam.position;
        job.bodies[job.bodyCount++] = {powerDist(dot(rel, rel), moon.radius), i, SpaceBodyKind::moon};
        job.moons[i] = prepareMoon(cam, game, i);
    }
    for (unsigned i = 0; i < cc; ++i) {
        prepareComet(cam, game, i, job.comets[i]);
        if (job.comets[i].visible) {
            const auto& comet = game.comet(i);
            const Vec rel = comet.center - cam.position;
            job.bodies[job.bodyCount++] = {powerDist(dot(rel, rel), comet.radius), i, SpaceBodyKind::comet};
        }
    }
    std::sort(job.bodies.begin(), job.bodies.begin() + job.bodyCount, [](const SpaceBody& a, const SpaceBody& b) {
        return a.surfaceDist > b.surfaceDist;
    });
    unsigned worldOrder[maxActiveWorlds]{};
    unsigned moonOrder[maxActiveMoons]{};
    for (unsigned bi = 0; bi < job.bodyCount; ++bi) {
        if (job.bodies[bi].kind == SpaceBodyKind::world) worldOrder[job.bodies[bi].slot] = bi;
        else if (job.bodies[bi].kind == SpaceBodyKind::moon) moonOrder[job.bodies[bi].slot] = bi;
    }
    if (game.hasDust()) {
        const float r = game.nebulaRadius();
        const Vec offset = cam.position - game.dust();
        const Vec center = cam.toView(offset * (-1));
        const auto box = sphereBounds(center, r);
        const float distanceSquared = dot(offset, offset);
        const NebulaKind kind = game.dustKind();
        const std::uint32_t seed = game.dustSeed();
        const Vec arcAxis = kind == NebulaKind::thinShellRemnant ? nebulaRemnantArcAxis(seed) : Vec{0.0f, 1.0f, 0.0f};
        const NebulaShellLayout layout = nebulaShellLayout(seed);
        Vec lightDir = layout.lightDir;
        float bestStarDistSq = 1e38f;
        BodyId bestStarId = 0ull;
        for (unsigned i = 0u; i < sc; ++i) {
            const Vec toStar = game.star(i).center - game.dust();
            const float dSq = dot(toStar, toStar);
            if (dSq > 1.0f && (dSq < bestStarDistSq || (dSq == bestStarDistSq && game.star(i).id < bestStarId))) {
                bestStarDistSq = dSq;
                bestStarId = game.star(i).id;
                lightDir = unit(toStar, layout.lightDir);
            }
        }
        auto makeShell = [&](Vec localCenter, float sr, float fadeFrac) -> NebulaShell {
            const Vec wOff = offset - localCenter;
            const Vec vCtr = cam.toView(wOff * (-1.0f));
            return {vCtr, wOff, sr, 1.0f / sr, sr * sr - dot(wOff, wOff), 1.0f / std::max(sr * fadeFrac, 1.0f)};
        };
        DustSetup ds{};
        ds.offset = offset;
        ds.center = center;
        ds.arcAxis = arcAxis;
        ds.clusterOffset = layout.cluster * r;
        ds.lightDir = lightDir;
        ds.box = box;
        ds.distanceSquared = distanceSquared;
        ds.radiusTerm = r * r - distanceSquared;
        ds.radius = r;
        ds.invRadius = 1.0f / r;
        ds.seed = seed;
        ds.kind = kind;
        ds.hueShift = game.dustHueShift();
        ds.visible = !box.empty();
        ds.bakedReady = false;
        if (kind == NebulaKind::thinShellRemnant) {
            ds.shellCount = 2u;
            ds.shells[0] = makeShell({}, r * 0.98f, 0.14f);
            ds.shells[1] = makeShell({}, r * 0.90f, 0.14f);
        } else if (kind == NebulaKind::emissionFilament) {
            // Three strictly nested eccentric shells (S2 < S1 < S0 < 1.0 R): asymmetric parallax with zero intersection seams.
            ds.shellCount = 3u;
            ds.shells[0] = makeShell(layout.offset0 * r, r * 0.96f, 0.24f);
            ds.shells[1] = makeShell(layout.offset1 * r, r * 0.77f, 0.26f);
            ds.shells[2] = makeShell(layout.offset2 * r, r * 0.54f, 0.28f);
        } else {
            // Three strictly nested eccentric dark-dust shells (S2 < S1 < S0 < 1.0 R): organic silhouettes, zero intersection seams.
            ds.shellCount = 3u;
            ds.shells[0] = makeShell(layout.offset0 * r, r * 0.96f, 0.24f);
            ds.shells[1] = makeShell(layout.offset1 * r, r * 0.77f, 0.26f);
            ds.shells[2] = makeShell(layout.offset2 * r, r * 0.54f, 0.28f);
        }
        job.dust = ds;
        job.dustSurfaceDist = distanceSquared > r * r
            ? std::sqrt(distanceSquared - r * r)
            : -1.0f;
    } else {
        job.dust = {};
        job.dustSurfaceDist = 1e30f;
    }
    const std::int64_t tPrepStart = clock ? clock() : 0;
    prepareMaps(game, maps, job.planets, wc, job.starDiscs, sc, job.moons, mc, job.dust,
                bakeMode, parallel, tPrepStart, clock, maxBakeUs);
    const std::int64_t tPrepEnd = clock ? clock() : 0;
    prepareRingLuts(maps, job.planets, wc);
    for (unsigned i = 0; i < mc; ++i) {
        auto& m = job.moons[i];
        if (!m.visible || m.parentWorld >= wc) continue;
        const auto& p = job.planets[m.parentWorld];
        if (p.hasRing && p.ringVisible && p.ringLutSlot >= 0 &&
            std::abs(p.planeD) >= 1e-5f && moonOrder[i] > worldOrder[m.parentWorld]) {
            const Vec ringEqN = p.eqUp * (p.planeD > 0.0f ? 1.0f : -1.0f);
            const float moonPastPlane = dot(m.center - p.center, ringEqN);
            const float ringMinDist = std::sqrt(dot(p.center, p.center)) - game.world(m.parentWorld).ringOuterRadius;
            const bool strictlyInFrontOfRing = ringMinDist > 0.0f && -m.globe <= ringMinDist * ringMinDist;
            m.checkFrontRing = !strictlyInFrontOfRing && moonPastPlane > -game.moon(i).radius;
        }
    }
    projectStars(cam, job.stars.data(), job.starCount, job.starsOverflow);
    projectDistantStars(game, cam, job.distantStars.data(), job.distantStarCount);
    projectDistantNebulae(game, cam, job.distantNebulae.data(), job.distantNebulaCount);
    projectNebulaEdgeStars(game, cam, job.nebulaEdgeStars.data(), job.nebulaEdgeBackCount, job.nebulaEdgeStarCount);
    prepareBelts(cam, game, job);
    const std::int64_t tBandsStart = clock ? clock() : 0;
    if (clock) {
        profile->prepareMapsUs = RenderProfile::elapsedUs(tPrepStart, tPrepEnd);
        const std::uint64_t setupUs =
            static_cast<std::uint64_t>(RenderProfile::elapsedUs(tStart, tPrepStart)) +
            static_cast<std::uint64_t>(RenderProfile::elapsedUs(tPrepEnd, tBandsStart));
        profile->spaceSetupUs = setupUs > 0xffffffffULL ? 0xffffffffu : static_cast<std::uint32_t>(setupUs);
    }

    const bool useBands = bandPixels && bandPixels[0];
    if (useBands) {
        if (parallel.run && !bandPixels[1]) parallel = {};
        parallel.dispatch(bandCount, [](void* raw, int idx, int worker) {
            assert(worker >= 0 && worker < ParallelExecutor::maxWorkers);
            const auto& j = *static_cast<const SpaceJob*>(raw);
            if (j.profile) ++j.profile->workerBands[worker];
            const int strip = centerOutBand(idx);
            auto* const band = j.bandPixels[worker];
            const int y0 = strip * bandHeight;
            renderSpaceRange<true>(j, band, y0, y0 + bandHeight, y0);
            exportBand(j.out + y0 * width, band, y0, bandHeight, j.postOp);
        }, &job);
        if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
        return;
    }
    if (!parallel.run) {
        renderSpaceRange<false>(job, out, 0, height, 0);
        applySwappedPostOp(out, 0, height, job.postOp);
        if (profile) profile->workerBands[0] += static_cast<std::uint32_t>(bandCount);
        if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
        return;
    }
    parallel.dispatch(bandCount, [](void* raw, int idx, int worker) {
        assert(worker >= 0 && worker < ParallelExecutor::maxWorkers);
        const auto& j = *static_cast<const SpaceJob*>(raw);
        if (j.profile) ++j.profile->workerBands[worker];
        const int strip = centerOutBand(idx);
        const int y0 = strip * bandHeight;
        renderSpaceRange<false>(j, j.out, y0, y0 + bandHeight, 0);
        applySwappedPostOp(j.out + y0 * width, y0, bandHeight, j.postOp);
    }, &job);
    if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
}
} // namespace far_daylight
