#include "survey.h"
#include "view.h"
#include <cassert>
#include <cmath>
#include <memory>
#include <vector>

using namespace far_daylight;

int main()
{
    Survey game(0x80);
    auto view = std::make_unique<View>();
    std::vector<std::uint16_t> frame(width*height);
    assert(game.discoveries() == 0);
    for (unsigned planet = 0; planet < worlds.size(); ++planet) {
        assert(game.planet() == planet);
        assert(game.phase() == Phase::orbit);
        view->draw(game,frame.data());
        const auto orbit = frame;
        game.action(true);
        assert(game.phase() == Phase::orbit);
        for (int i=0; i<84; ++i) game.step(0.04f,true,0);
        assert(game.canDescend());
        view->draw(game,frame.data());
        assert(frame != orbit);
        game.action(true);
        assert(game.phase() == Phase::entry);
        for (int i = 0; i < 75; ++i) game.step(0.04f,false,0);
        assert(game.phase() == Phase::flight);
        view->draw(game,frame.data());
        assert(frame != orbit);
        game.action(true);
        assert(game.phase() == Phase::flight);
        const float heading = std::atan2(game.world().siteX,game.world().siteZ);
        game.step(std::abs(heading)/3,true,heading < 0 ? -1 : 1);
        game.step(std::abs(heading)/3,true,heading < 0 ? -1 : 1);
        const auto distance = [&] {
            return std::hypot(game.world().siteX-game.x(),game.world().siteZ-game.z());
        };
        for (int i = 0; i < 300 && distance() > 16; ++i) game.step(0.04f,true,0);
        assert(distance() < 20 && !game.canLand());
        game.action(true);
        assert(game.phase() == Phase::flight);
        for (int i = 0; i < 30; ++i) game.step(0.04f,false,0);
        assert(game.canLand());
        game.action(true);
        assert(game.phase() == Phase::landed && game.records()==1);
        for (int i=0; i<400 && game.habitatActive(); ++i) game.step(0.04f,false,0);
        assert(!game.habitatActive());
        game.action(false);
        assert(game.records()==3);
        view->draw(game,frame.data());
        const auto quiet = frame;
        for (int i=0; i<400 && !game.habitatActive(); ++i) game.step(0.04f,false,0);
        assert(game.habitatActive());
        for (int i=0; i<65; ++i) game.step(0.04f,false,0);
        view->draw(game,frame.data());
        assert(frame != quiet);
        game.action(false);
        assert(game.records()==7);
        game.action(true);
        assert(game.phase() == Phase::ascent);
        for (int i = 0; i < 75; ++i) game.step(0.04f,false,0);
        assert(game.phase() == Phase::orbit);
        game.action(false);
    }
    assert(game.discoveries() == 0x3f);
    Survey rebooted(game.discoveries());
    assert(rebooted.records() == 7);
    rebooted.action(false);
    assert(rebooted.records() == 7);
}
