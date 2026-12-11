#include "survey.h"
#include "view.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <memory>
#include <vector>

using namespace far_daylight;

namespace {
constexpr float tick=0.04f;
constexpr Vec up{0,1,0};

Controls toward(const Survey& game,Vec destination,bool move)
{
    const Vec ray=unit(destination-game.position());
    const Vec normal=game.up();
    const Vec forward=game.forward();
    const Vec right=unit(cross(normal,forward),{1,0,0});
    const Vec ahead=cross(right,normal);
    const float yaw=std::atan2(dot(ray,right),dot(ray,ahead));
    const float pitch=std::asin(std::clamp(dot(ray,normal),-1.0f,1.0f))-
                      std::asin(std::clamp(dot(forward,normal),-1.0f,1.0f));
    return {move,std::clamp(yaw*3,-1.0f,1.0f),std::clamp(pitch*3,-1.0f,1.0f)};
}

void flyToward(Survey& game,Vec goal,int limit,float tolerance)
{
    for (int i=0;i<limit && magnitude(goal-game.position())>tolerance;++i) {
        const auto control=toward(game,goal,true);
        game.step(tick,control);
    }
}

void land(Survey& game,Vec site)
{
    const Vec n=unit(site-game.world().center);
    flyToward(game,site+n*34,1800,12);
    for (int i=0;i<48;++i) game.step(tick,{});
    for (int i=0;i<2000 && game.mode()==Mode::flying;++i) {
        const Vec local=unit(site-game.world().center);
        game.step(tick,toward(game,site-local*15,true));
    }
    assert(game.mode()==Mode::parked);
    assert(magnitude(site-game.ship())<25);
    assert(std::abs(game.altitude()-1.5f)<0.01f);
}

void takeOff(Survey& game)
{
    const Vec goal=game.ship()+unit(game.ship()-game.world().center)*220;
    flyToward(game,goal,1200,30);
    assert(game.mode()==Mode::flying);
    assert(game.altitude()>atmosphere);
}

void observe(Survey& game,View& view,std::vector<std::uint16_t>& frame)
{
    assert(game.nearHabitat());
    game.action(true);
    assert(game.mode()==Mode::walking);
    view.draw(game,frame.data());
    const Vec foot=game.position(), ship=game.ship();
    for (int i=0;i<68;++i) game.step(tick,{true,0,0});
    assert(magnitude(game.position()-foot)>13);
    assert(!game.canBoard());
    game.action(true);
    assert(game.mode()==Mode::walking);
    for (int i=0;i<400 && !game.canBoard();++i)
        game.step(tick,toward(game,ship,true));
    assert(game.canBoard());
    game.action(true);
    assert(game.mode()==Mode::parked && magnitude(game.ship()-ship)<0.001f);
    for (int i=0;i<400 && !game.habitatActive();++i) game.step(tick,{});
    assert(game.habitatActive());
    game.action(false);
    assert(game.records()==7);
}
}

int main()
{
    Survey game(0x80);
    Survey duplicate(0,0x46a4d9u), alternate(0,42);
    assert(magnitude(game.world(1).center-duplicate.world(1).center)<0.001f);
    assert(magnitude(game.world(1).center-alternate.world(1).center)>1);
    assert(magnitude(game.world(0).site-duplicate.world(0).site)<0.001f);
    assert(game.discoveries()==0);

    auto view=std::make_unique<View>();
    std::vector<std::uint16_t> frame(width*height);
    view->draw(game,frame.data());
    const auto orbit=frame;
    const auto first=game.world(0).site;
    const auto second=game.world(1).site;
    land(game,first);
    view->draw(game,frame.data());
    assert(frame!=orbit);
    observe(game,*view,frame);
    takeOff(game);
    // Explicitly pilot to the dust cloud and out toward the second world.
    game.action(true);
    assert(game.cruise());
    flyToward(game,game.dust(),1800,130);
    assert(game.inCloud());
    view->draw(game,frame.data());
    assert(frame!=orbit);
    game.action(true);
    assert(!game.cruise());
    const Vec entry=second+up*160;
    flyToward(game,entry,2400,22);
    assert(game.planet()==1);
    assert(!game.inCloud());
    land(game,second);
    observe(game,*view,frame);
    takeOff(game);
    // No habitat lock on a different patch of the same globe.
    const Vec center=game.world(1).center;
    Vec other=second;
    float lowest=3;
    for (int i=0;i<72;++i) {
        const float angle=i*0.0872665f;
        const Vec direction=unit(second-center+Vec{100*std::cos(angle),0,100*std::sin(angle)});
        const auto slope=game.landingGrade(direction,1);
        if (slope < lowest) {
            lowest=slope;
            other=game.surface(direction,1);
        }
    }
    assert(lowest < 0.45f);
    assert(magnitude(other-second)>70);
    land(game,other);
    assert(!game.nearHabitat());
    assert(game.discoveries()==0x3f);
    Survey resumed(game.discoveries());
    auto parked=game.parking();
    assert(resumed.restore(parked));
    assert(resumed.planet()==1 && resumed.mode()==Mode::parked);
    assert(magnitude(resumed.ship()-game.ship())<0.001f && resumed.records()==7);
    parked.world=worldCount;
    assert(!resumed.restore(parked));
}
