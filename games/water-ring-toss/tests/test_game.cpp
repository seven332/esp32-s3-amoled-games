#include "tank.h"
#include "touch.h"
#include "pump_controls.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>

using namespace water_ring;

namespace {
constexpr int physicsHz = 60;
constexpr float dt = 1.0f / physicsHz;

void require(bool condition, const char* check)
{
    if (!condition) {
        std::cerr << "Failed: " << check << '\n';
        std::exit(1);
    }
}

void testTouch()
{
    TouchInput input;
    TouchInput::Report report{};
    report[6] = 0xab;
    report[0] = 0x06;
    report[5] = 1;
    const auto tap = input.read(report, 0);
    require(tap && tap->x == 465 && tap->y == 465, "first tap maps both axes");
    require(pumpAt(tap->x, tap->y) == 1, "the mapped bottom-right corner fires the right nozzle");
    require(!input.read(report, 10000), "hold does not pump again");
    report[6] = 0;
    report[0] = 0;
    require(!input.read(report, 20000), "invalid report cannot rearm");
    report[0] = 0x06;
    report[6] = 0xab;
    require(!input.read(report, 30000), "press remains held after invalid report");
    report[0] = 0;
    require(!input.read(report, 40000), "explicit finger-up event with a point rearms");
    report[0] = 0x06;
    report[1] = 0x1d;
    report[2] = 0x1d;
    report[3] = 0x11;
    const auto second = input.read(report, 50000);
    require(second && second->x == 0 && second->y == 0, "opposite screen corner");
    require(pumpAt(second->x, second->y) == 0, "the mapped top-left corner fires the left nozzle");
    report[5] = 0;
    require(!input.read(report, 60000), "a zero-point report is a release");
    report[5] = 1;
    require(input.read(report, 70000).has_value(), "release allows a new press");
    for (std::int64_t timeUs = 80000; timeUs < 500000; timeUs += 10000) {
        require(!input.read(report, timeUs), "a continuous hold stays a single tap");
    }
    report[6] = 0;
    require(!input.read(report, 610001), "a stale invalid packet cannot trigger a tap");
    report[6] = 0xab;
    require(input.read(report, 620001).has_value(), "a press after a quiet gap recovers a missed release");
    require(!input.read(report, 630001), "the recovered hold only pumps once");
}

void testPanelWindow()
{
    require(firstPanelColumn(119) == 118 && afterLastPanelColumn(207) == 208,
            "odd dirty bounds expand to even CO5300 columns");
    require(firstPanelColumn(120) == 120 && afterLastPanelColumn(207) == 208,
            "odd dirty width expands even when the first column is aligned");
    require(firstPanelColumn(-11) == 0 && afterLastPanelColumn(477) == screenSize,
            "the aligned window is clipped at the panel edges");
}

btTransform position(float x, float y, float z)
{
    return btTransform(btQuaternion::getIdentity(), btVector3(x, y, z));
}

void stand(Capture& capture, const btTransform& pose)
{
    for (int i = 0; i < physicsHz; ++i) {
        capture.step(pose, pose, {0, 0, 0}, {0, 0, 0}, dt);
    }
}

void testCapture()
{
    for (const float pegX : pegPositions) {
        const auto above = position(pegX, pegTip + 0.01f, 0);
        const auto below = position(pegX, pegTip - 0.01f, 0);
        const auto base = position(pegX, tubeRadius, 0);
        Capture clean;
        clean.step(above, below, {0, -1, 0}, {0, 0, 0}, dt);
        require(!clean.settled(), "moving ring does not score upon crossing");
        stand(clean, base);
        require(clean.settled(), "ring below the tip scores after settling");
        clean.step(below, above, {0, 1, 0}, {0, 0, 0}, dt);
        require(!clean.settled(), "ring lifted off loses credit");

        Capture offCenter;
        const float offset = pegX + 0.40f;
        const auto belowTip = position(offset, pegTip - 0.01f, 0);
        offCenter.step(position(offset, pegTip + 0.01f, 0), belowTip, {0, -1, 0}, {0, 0, 0}, dt);
        offCenter.step(belowTip, position(pegX + 0.28f, pegTip - pegRadius, 0),
                       {-1, -1, 0}, {0, 0, 0}, dt);
        stand(offCenter, base);
        require(offCenter.settled(), "the rounded tip can thread an off-center ring that settles on the shaft");

        Capture depthMiss;
        const auto depth = position(pegX, tubeRadius, 1.7f);
        depthMiss.step(position(pegX, pegTip + 0.1f, 1.7f), depth, {0, -1, 0}, {0, 0, 0}, dt);
        stand(depthMiss, depth);
        require(!depthMiss.settled(), "front view overlap does not score");

        Capture rimHit;
        const float rimX = pegX + rimRadius;
        rimHit.step(position(rimX, pegTip + 0.1f, 0), position(rimX, pegTip - 0.1f, 0),
                    {0, -1, 0}, {0, 0, 0}, dt);
        stand(rimHit, position(rimX, tubeRadius, 0));
        require(!rimHit.settled(), "tip crossing at the rim does not score");

        Capture sideEntry;
        sideEntry.step(position(rimX, tubeRadius, 0), base, {-1, 0, 0}, {0, 0, 0}, dt);
        stand(sideEntry, base);
        require(!sideEntry.settled(), "shaft overlap alone does not score");
    }
}

void testRound()
{
    Tank tank;
    require(tank.count() == 0, "round starts with loose rings");
    int time = 0, manifolds = 0, algorithms = 0;
    constexpr int tapInterval = 4 * physicsHz;
    for (; time < 45 * physicsHz && !tank.won(); ++time) {
        if (time % tapInterval == 0) {
            const auto side = static_cast<std::size_t>((time / tapInterval) % 2);
            tank.pump(side);
            const auto jets = tank.snapshot().jets;
            require(jets[side] == jetPeak && jets[1 - side] == 0, "each pump starts only its own jet");
        }
        tank.step(dt);
        for (const auto& ring : tank.snapshot().rings) {
            const auto center = ring.getOrigin();
            require(btFabs(center.x()) <= tankWidth / 2 && btFabs(center.z()) <= tankDepth / 2 &&
                    center.y() >= 0 && center.y() <= tankHeight, "rings stay inside the tank");
        }
        manifolds = std::max(manifolds, tank.manifoldCount());
        algorithms = std::max(algorithms, tank.algorithmCount());
    }
    std::cout << "Replay " << time << " steps, " << tank.count() << '/' << ringCount
              << ", end-of-step contact pools " << manifolds << '/' << algorithms << '\n';
    require(tank.won() && tank.count() == ringCount, "tap-only replay lands all six rings");
    const auto frame = tank.snapshot();
    const auto left = std::count_if(frame.rings.begin(), frame.rings.end(), [](const btTransform& ring) {
        return ring.getOrigin().x() < 0;
    });
    require(left > 0 && left < ringCount, "the twin jets can land rings on both pegs");
    tank.restart();
    require(!tank.won() && tank.count() == 0 && tank.snapshot().jets == decltype(frame.jets){},
            "restart resets the round");
}

void testOverlappingPulses()
{
    Tank tank;
    tank.pump(0);
    tank.step(dt);
    const auto left = tank.snapshot().jets[0];
    require(left > 0 && left < jetPeak, "left pulse is decaying");
    tank.pump(1);
    const auto jets = tank.snapshot().jets;
    require(jets[0] == left && jets[1] == jetPeak, "pressing right preserves the left pulse");
}

void testMiddleRingRecovery()
{
    Tank tank;
    constexpr int middleRing = 3;
    for (int step = 0; step < 12 * physicsHz; ++step) {
        if (step == 0 || step == 78) {
            tank.pump(1);
        } else if (step == 147 || step == 241) {
            tank.pump(0);
        }
        tank.step(dt);
    }
    const auto center = tank.snapshot().rings[middleRing].getOrigin();
    require(btFabs(center.x()) < pegPositions.back() && center.y() < 0.4f,
            "the replay leaves a ring low between the pegs");

    constexpr int tapInterval = 2 * physicsHz;
    for (int step = 0; step < 8 * physicsHz; ++step) {
        if (step % tapInterval == 0) {
            tank.pump((step / tapInterval) % 2);
        }
        tank.step(dt);
        if (tank.snapshot().rings[middleRing].getOrigin().y() > pegTip) {
            std::cout << "Middle ring returned to a jet and rose above a peg in " << step + 1 << " steps\n";
            return;
        }
    }
    require(false, "a ring stuck between the pegs can be lifted above them again");
}
}

int main()
{
    testTouch();
    testPanelWindow();
    require(pumpAt(pumpCenters[0], pumpCenterY) == 0 && pumpAt(pumpCenters[1], pumpCenterY) == 1,
            "buttons map to the corresponding side nozzles");
    require(pumpAt(0, screenSize - 1) == 0 && pumpAt(screenSize - 1, 0) == 1,
            "both halves accept taps at the outer corners");
    for (int y = 0; y < screenSize; ++y) {
        require(pumpAt(screenSize / 2 - 1, y) == 0 && pumpAt(screenSize / 2, y) == 1,
                "the centerline divides the pump targets without a gap");
    }
    require(!pumpAt(-1, 0) && !pumpAt(screenSize, 0) && !pumpAt(0, -1) && !pumpAt(0, screenSize),
            "coordinates outside the screen do not pump");
    testCapture();
    testOverlappingPulses();
    testMiddleRingRecovery();
    testRound();
}
