// SPDX-License-Identifier: GPL-2.0-or-later
#include "controls.h"

#include <cstdlib>

namespace doom_runtime {

namespace {
constexpr int deadZone = 9;
constexpr int runDistance = 42;
constexpr std::int64_t tapUs = 70000;

constexpr unsigned index(Key key)
{
    return static_cast<unsigned>(key);
}
}

void Controls::touch(waveshare_amoled::TouchContact contact, std::int64_t timeUs, Mode mode)
{
    point_ = contact;
    if (!hold_.update(contact.down, timeUs)) {
        return;
    }
    origin_ = contact;
    drag_ = false;
    touchFire_ = false;

    const auto tap = [&](Key key) { pendingTaps_[index(key)] = true; };
    if (menuButton.contains(contact)) {
        tap(Key::menu);
    } else if (mapButton.contains(contact)) {
        if (mode == Mode::confirm) {
            tap(Key::no);
        } else if (mode == Mode::game) {
            tap(Key::map);
        }
    } else if (weaponButton.contains(contact)) {
        if (mode == Mode::game) {
            tap(Key::weapon);
        }
    } else if (strafeButton.contains(contact)) {
        if (mode == Mode::game) {
            strafe_ = !strafe_;
        }
    } else if (useButton.contains(contact)) {
        tap(mode == Mode::game ? Key::use : mode == Mode::menu ? Key::select : Key::yes);
    } else if (mode == Mode::game && fireButton.contains(contact)) {
        touchFire_ = true;
        drag_ = true;
        tap(Key::fire);
    } else {
        drag_ = true;
    }
}

std::optional<KeyEvent> Controls::next(std::int64_t now, Mode mode, bool boot)
{
    std::array<bool, keyCount> wanted{};
    for (unsigned i = 0; i < keyCount; ++i) {
        if (pendingTaps_[i]) {
            // A queued tap must last a full pulse once the engine can read it.
            tapUntil_[i] = now + tapUs;
            pendingTaps_[i] = false;
        }
        wanted[i] = now < tapUntil_[i];
    }
    const bool down = hold_.active(now);
    wanted[index(Key::fire)] = mode == Mode::game &&
        (wanted[index(Key::fire)] || boot || (down && touchFire_));
    if (down && drag_) {
        const int dx = point_.x - origin_.x;
        const int dy = point_.y - origin_.y;
        const bool strafe = mode == Mode::game && strafe_;
        wanted[index(Key::up)] = dy < -deadZone;
        wanted[index(Key::down)] = dy > deadZone;
        wanted[index(strafe ? Key::strafeLeft : Key::left)] = dx < -deadZone;
        wanted[index(strafe ? Key::strafeRight : Key::right)] = dx > deadZone;
        wanted[index(Key::run)] = mode == Mode::game &&
            (std::abs(dy) >= runDistance || (strafe && std::abs(dx) >= runDistance));
    }

    // Release the old direction before starting a new one.
    for (bool downEvent : {false, true}) {
        for (unsigned i = 0; i < keyCount; ++i) {
            if (sent_[i] != wanted[i] && wanted[i] == downEvent) {
                sent_[i] = downEvent;
                return KeyEvent{static_cast<Key>(i), downEvent};
            }
        }
    }
    return {};
}

}
