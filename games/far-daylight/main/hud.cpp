#include "celestial_traits.h"
#include "hud.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace far_daylight {
namespace {

unsigned viewedWorldIndex(const Survey& game, float& bestAlignment)
{
    unsigned target = 0;
    bestAlignment = -2.0f;
    for (unsigned i = 0; i < game.activeWorldCount(); ++i) {
        const float alignment = dot(unit(game.world(i).center - game.position()), game.forward());
        if (alignment > bestAlignment) {
            bestAlignment = alignment;
            target = i;
        }
    }
    return target;
}

unsigned viewedStarIndex(const Survey& game, float& bestAlignment)
{
    unsigned target = 0;
    bestAlignment = -2.0f;
    for (unsigned i = 0; i < game.activeStarCount(); ++i) {
        const float alignment = dot(unit(game.star(i).center - game.position()), game.forward());
        if (alignment > bestAlignment) {
            bestAlignment = alignment;
            target = i;
        }
    }
    return target;
}

unsigned viewedMoonIndex(const Survey& game, float& bestAlignment)
{
    unsigned target = 0;
    bestAlignment = -2.0f;
    for (unsigned i = 0; i < game.activeMoonCount(); ++i) {
        const float alignment = dot(unit(game.moon(i).center - game.position()), game.forward());
        if (alignment > bestAlignment) {
            bestAlignment = alignment;
            target = i;
        }
    }
    return target;
}

unsigned viewedCometIndex(const Survey& game, float& bestAlignment)
{
    unsigned target = 0;
    bestAlignment = -2.0f;
    for (unsigned i = 0; i < game.activeCometCount(); ++i) {
        const float alignment = dot(unit(game.comet(i).center - game.position()), game.forward());
        if (alignment > bestAlignment) {
            bestAlignment = alignment;
            target = i;
        }
    }
    return target;
}

const char* starKindHint(StarKind kind)
{
    return starTraits(kind).hudHint;
}

const char* moonKindHint(MoonKind kind)
{
    return moonTraits(kind).hudHint;
}

long roundToLong(float v)
{
    if (!std::isfinite(v)) return 0L;
    const float clamped = std::clamp(v, -999999999.0f, 999999999.0f);
    return static_cast<long>(clamped >= 0.0f ? (clamped + 0.5f) : (clamped - 0.5f));
}

void formatSpaceTarget(char* text, std::size_t size, const char* arrow, const char* name,
                       float distance, float speed)
{
    const float clamped = std::max(0.0f, std::isfinite(distance) ? distance : 0.0f);
    const long speedRounded = roundToLong(speed);
    if (clamped >= 10000.0f) {
        const long tenthsKm = roundToLong(clamped * 0.01f);
        std::snprintf(text, size, "%s %s  %ld.%ld km / %ld m/s",
                      arrow, name, tenthsKm / 10L, tenthsKm % 10L, speedRounded);
    } else {
        std::snprintf(text, size, "%s %s  %ld m / %ld m/s",
                      arrow, name, roundToLong(clamped), speedRounded);
    }
}

void setHint(HudText& hud, const char* text)
{
    std::snprintf(hud.hint, sizeof(hud.hint), "%s", text ? text : "");
}

} // namespace

HudText describeHud(const Survey& game)
{
    const bool flying = game.mode() == Mode::flying;
    const bool hasWorlds = game.activeWorldCount() > 0;
    const bool hasStars = game.activeStarCount() > 0;
    const bool hasMoons = game.activeMoonCount() > 0;
    const bool hasComets = game.activeCometCount() > 0;
    const bool landableWorld = hasWorlds && isLandableWorld(game.world().kind);
    const float altitude = game.altitude();
    const bool inSpace = flying && (!landableWorld || altitude > atmosphere);
    const bool nearHabitat = !flying && game.nearHabitat();
    HudText hud{{}, {}};
    auto& text = hud.detail;
    if (inSpace) {
        const Vec right = unit(cross(game.up(), game.forward()), {1, 0, 0});
        const auto arrowFor = [&](Vec delta) {
            const float lateral = dot(unit(delta), right);
            return lateral < -0.16f ? "<" : lateral > 0.16f ? ">" :
                   dot(delta, game.forward()) < 0 ? "TURN" : "^";
        };
        if (hasStars) {
            const unsigned nearestStar = game.nearestStar();
            if (game.nearStarExclusion(nearestStar)) {
                const auto& star = game.star(nearestStar);
                const Vec delta = star.center - game.position();
                setHint(hud, game.starClearance(game.position(), nearestStar) < 60.0f
                    ? "Corona thermal limit" : "Inside star corona");
                formatSpaceTarget(text, sizeof(text), arrowFor(delta), star.name,
                                  magnitude(delta) - star.radius, game.speed());
                return hud;
            }
        }
        if (hasWorlds && game.nearWorldExclusion(game.planet())) {
            const auto& world = game.world();
            const Vec delta = world.center - game.position();
            setHint(hud, game.worldExclusionClearance(game.position(), game.planet()) < 30.0f
                ? "Upper atmosphere limit" : "Gas giant cloud deck");
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), world.name,
                              magnitude(delta) - world.radius, game.speed());
            return hud;
        }
        if (hasMoons) {
            const unsigned nearestMoon = game.nearestMoon();
            if (game.nearMoonExclusion(nearestMoon)) {
                const auto& moon = game.moon(nearestMoon);
                const Vec delta = moon.center - game.position();
                setHint(hud, game.moonExclusionClearance(game.position(), nearestMoon) < 18.0f
                    ? "Moon surface clearance" : moonKindHint(moon.kind));
                formatSpaceTarget(text, sizeof(text), arrowFor(delta), moon.name,
                                  magnitude(delta) - moon.radius, game.speed());
                return hud;
            }
        }
        if (hasComets) {
            const unsigned nearestComet = game.nearestComet();
            if (game.nearCometExclusion(nearestComet)) {
                const auto& comet = game.comet(nearestComet);
                const Vec delta = comet.center - game.position();
                setHint(hud, game.cometExclusionClearance(game.position(), nearestComet) < 16.0f
                    ? "Comet nucleus clearance" : "Inside comet coma");
                formatSpaceTarget(text, sizeof(text), arrowFor(delta), comet.name,
                                  magnitude(delta) - comet.radius, game.speed());
                return hud;
            }
        }
        float worldAlign = -2.0f, starAlign = -2.0f, moonAlign = -2.0f, cometAlign = -2.0f;
        const unsigned worldIdx = hasWorlds ? viewedWorldIndex(game, worldAlign) : 0u;
        const unsigned starIdx = hasStars ? viewedStarIndex(game, starAlign) : 0u;
        const unsigned moonIdx = hasMoons ? viewedMoonIndex(game, moonAlign) : 0u;
        const unsigned cometIdx = hasComets ? viewedCometIndex(game, cometAlign) : 0u;
        if (hasComets && cometAlign > 0.96f && (!hasWorlds || cometAlign > worldAlign) &&
            (!hasStars || cometAlign > starAlign) && (!hasMoons || cometAlign > moonAlign)) {
            const auto& comet = game.comet(cometIdx);
            const Vec delta = comet.center - game.position();
            setHint(hud, "Comet");
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), comet.name,
                              magnitude(delta) - comet.radius, game.speed());
            return hud;
        }
        if (hasMoons && moonAlign > 0.96f && (!hasWorlds || moonAlign > worldAlign) &&
            (!hasStars || moonAlign > starAlign)) {
            const auto& moon = game.moon(moonIdx);
            const Vec delta = moon.center - game.position();
            setHint(hud, moonKindHint(moon.kind));
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), moon.name,
                              magnitude(delta) - moon.radius, game.speed());
            return hud;
        }
        if (hasStars && (!hasWorlds || (starAlign > 0.90f && starAlign > worldAlign))) {
            const auto& star = game.star(starIdx);
            const Vec delta = star.center - game.position();
            setHint(hud, starKindHint(star.kind));
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), star.name,
                              magnitude(delta) - star.radius, game.speed());
            return hud;
        }
        if (hasWorlds) {
            const auto& destination = game.world(worldIdx);
            const Vec delta = destination.center - game.position();
            const char* hint = destination.star;
            if (game.inBelt()) {
                hint = (game.belt(game.activeBeltIndex()).kind == BeltKind::ringEdge)
                    ? "Crossing debris belt" : "Crossing asteroid belt";
            } else if (game.inCloud()) {
                hint = nebulaTraits(game.dustKind()).hudHint;
            } else if (destination.kind == WorldKind::gasGiant) {
                hint = hasWorldRings(destination) ? "Ringed gas giant" : "Gas giant";
            }
            setHint(hud, hint);
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), destination.name,
                              magnitude(delta) - destination.radius, game.speed());
            return hud;
        }
        const char* deepHint = "Deep space";
        if (game.inBelt()) {
            deepHint = (game.belt(game.activeBeltIndex()).kind == BeltKind::ringEdge)
                ? "Crossing debris belt" : "Crossing asteroid belt";
        } else if (game.inCloud()) {
            deepHint = nebulaTraits(game.dustKind()).hudHint;
        }
        setHint(hud, deepHint);
        if (game.distantStarCount() > 0) {
            const DistantStar ds = game.distantStar(0);
            const Vec delta = ds.center - game.position();
            formatSpaceTarget(text, sizeof(text), arrowFor(delta), "Distant star",
                              magnitude(delta) - ds.radius, game.speed());
        } else {
            std::snprintf(text, sizeof(text), "SPD %ld m/s", roundToLong(game.speed()));
        }
    } else if (flying) {
        setHint(hud, "Descend to walk / release to brake");
        if (game.communityCount(game.planet()) > 0) {
            const Vec target = game.bodyToWorld(
                game.community(game.planet(), game.nearestCommunity()).site, game.planet());
            const Vec delta = target - (game.position() - game.world().center);
            const Vec right = unit(cross(game.up(), game.forward()), {1, 0, 0});
            const float lateral = dot(unit(delta), right);
            const char* arrow = lateral < -0.18f ? "<" : lateral > 0.18f ? ">" :
                                dot(delta, game.forward()) < 0 ? "TURN" : "^";
            std::snprintf(text, sizeof(text), "ALT %ld  SPD %ld   %s habitat %ld m",
                          roundToLong(altitude), roundToLong(game.speed()), arrow, roundToLong(magnitude(delta)));
        } else {
            std::snprintf(text, sizeof(text), "ALT %ld  SPD %ld",
                          roundToLong(altitude), roundToLong(game.speed()));
        }
    } else if (nearHabitat) {
        setHint(hud, "Hold to walk / drag up to lift off");
        std::snprintf(text, sizeof(text), "%s",
                      game.habitatActive() ? game.world().behavior : game.world().habitat);
    } else {
        setHint(hud, "Hold to walk / drag up to lift off");
        std::snprintf(text, sizeof(text), "%s", game.world().name);
    }
    return hud;
}

} // namespace far_daylight
