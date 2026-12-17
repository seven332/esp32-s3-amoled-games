#pragma once

#include "survey.h"
#include <cstdint>

namespace far_daylight {

struct HudText {
    char hint[40];
    char detail[92];
};

HudText describeHud(const Survey& game);

// Pure Layer 3 persistence trigger policy (touchdown, 30 s walking checkpoint, discovery change, retry backoff).
class SaveTracker {
public:
    static constexpr std::int64_t walkingSaveIntervalUs = 30000000;
    static constexpr std::int64_t retryBackoffUs = 2000000;

    void initialize(std::uint32_t discoveryRevision, bool hasLanding, const LandingPose& landing,
                    std::int64_t nowUs)
    {
        savedRevision_ = discoveryRevision;
        hasLastLanding_ = hasLanding;
        lastLanding_ = hasLanding ? landing : LandingPose{};
        landingDirty_ = false;
        lastSaveUs_ = nowUs;
        nextSaveUs_ = 0;
    }

    bool observeStep(const Survey& game, Mode beforeMode, std::int64_t nowUs)
    {
        const bool touchedDown = beforeMode == Mode::flying && game.mode() == Mode::walking;
        const bool walkingCheckpoint =
            game.mode() == Mode::walking && (nowUs - lastSaveUs_ >= walkingSaveIntervalUs);
        const bool discoveryChanged = savedRevision_ != game.discoveryRevision();
        if (touchedDown || (game.mode() == Mode::walking && (walkingCheckpoint || discoveryChanged))) {
            const LandingPose pose = game.landingPose();
            if (pose.worldId != 0ull) {
                lastLanding_ = pose;
                hasLastLanding_ = true;
                landingDirty_ = true;
            }
        }
        return nowUs >= nextSaveUs_ && (discoveryChanged || landingDirty_);
    }

    void markSaved(std::uint32_t discoveryRevision, std::int64_t nowUs)
    {
        savedRevision_ = discoveryRevision;
        landingDirty_ = false;
        lastSaveUs_ = nowUs;
    }

    void markFailed(std::int64_t nowUs)
    {
        nextSaveUs_ = nowUs + retryBackoffUs;
    }

    bool hasLastLanding() const { return hasLastLanding_; }
    const LandingPose* lastLanding() const { return hasLastLanding_ ? &lastLanding_ : nullptr; }

private:
    std::uint32_t savedRevision_ = 0;
    bool hasLastLanding_ = false;
    LandingPose lastLanding_{};
    bool landingDirty_ = false;
    std::int64_t lastSaveUs_ = 0;
    std::int64_t nextSaveUs_ = 0;
};

} // namespace far_daylight
