#include "game.h"

#include <cstdlib>
#include <iostream>

using namespace signal_vault;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

void advance(Game& game, Motion motion, int ticks)
{
    for (int i = 0; i < ticks; ++i) {
        game.step(motion, 0.04f);
    }
}

void testTouch()
{
    TouchReport report{};
    report[0] = 6;
    report[5] = 1;
    require(!decodeTouch(report), "unacknowledged packet marker must be ignored");
    report[6] = 0xab;
    const auto pressed = decodeTouch(report);
    require(pressed && pressed->down && pressed->x == 465 && pressed->y == 465, "touch axes must match display rotation");
    report[5] = 0;
    const auto released = decodeTouch(report);
    require(released && !released->down, "zero contacts must release the drag");

    Gesture gesture;
    require(!gesture.update({true, 200, 350}, 1000), "a drag does not activate the door");
    gesture.update({true, 202, 348}, 2000);
    require(gesture.motion(2000).move == 0 && gesture.motion(2000).turn == 0, "small tremors must stay in the dead zone");
    gesture.update({true, 220, 320}, 3000);
    const auto diagonal = gesture.motion(3000);
    require(diagonal.move > 0 && diagonal.turn > 0, "a diagonal drag must move and turn together");
    require(gesture.motion(124000).move == 0 && gesture.motion(124000).turn == 0, "stale contacts must stop motion");
    gesture.update(*released, 125000);
    require(gesture.motion(125000).move == 0, "release must stop motion immediately");
    require(gesture.update({true, 200, actionTop}, 126000), "the lower region must emit an action on press");
    require(!gesture.update({true, 200, 300}, 127000) && gesture.motion(127000).move == 0,
            "the same held finger cannot repeat the action or start dragging");

    require(gesture.update({true, 200, actionTop}, 400000),
            "a new action press recovers from a missed release");
    require(!gesture.update({true, 210, 320}, 550000) && gesture.motion(550000).move == 0,
            "a new drag starts at the fresh touch position");
    gesture.update({true, 230, 290}, 557000);
    const auto recovered = gesture.motion(557000);
    require(recovered.move > 0 && recovered.turn > 0,
            "dragging works after an action and a missed release");
}

void testCourse()
{
    Game blocked;
    advance(blocked, {0, 1}, 50);
    advance(blocked, {-1, 0}, 30);
    advance(blocked, {0, -1}, 25);
    advance(blocked, {1, 0}, 50);
    require(blocked.doorStatus() == DoorStatus::locked, "a nearby targeted door must report that it is locked before scanning");
    blocked.interact();
    require(!blocked.scanned() && !blocked.doorOpen() && blocked.position().x < 6, "unscanned door must stay solid");

    Game game;
    require(game.cast(game.direction()).tile == 'B', "the signal must be visible from the starting position");
    advance(game, {}, 8);
    require(!game.scanned(), "the signal must take a moment to scan");
    advance(game, {}, 1);
    require(game.scanned(), "aiming at the visible signal from spawn must scan it without moving");
    advance(game, {1, 0}, 30);
    require(game.position().y > 3.4f && game.position().y < 3.6f, "movement must reach the corner");
    advance(game, {0, 1}, 25);
    require(game.cast({1, 0}).tile == 'D', "the door must be visible around the corner");
    require(game.doorStatus() == DoorStatus::unavailable, "the door action must be unavailable from afar");
    game.interact();
    require(!game.doorOpen(), "a distant door cannot be used");
    advance(game, {1, 0}, 50);
    require(game.position().x < 6, "the closed door must block forward movement");
    advance(game, {0, 1}, 25);
    require(game.doorStatus() == DoorStatus::unavailable, "the door action must be unavailable when looking away");
    advance(game, {0, -1}, 25);
    require(game.doorStatus() == DoorStatus::ready, "the door action must become available when aiming at the nearby door");
    game.interact();
    require(game.doorOpen(), "the scanned signal must unlock the nearby door");
    require(game.doorStatus() == DoorStatus::unavailable, "the door action must disappear once the door is open");
    advance(game, {1, 0}, 30);
    require(game.complete(), "the touchscreen course must be completable");
    game.interact();
    require(!game.complete() && !game.scanned() && !game.doorOpen(), "replay must reset all course state");
}

}

int main()
{
    testTouch();
    testCourse();
}
