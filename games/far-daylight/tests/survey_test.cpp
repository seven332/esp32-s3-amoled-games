#include "survey.h"
#include "view.h"
#include "view_touch.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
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
        const Vec previous=game.position();
        const Vec look=game.forward();
        game.step(tick,toward(game,site-local*15,true));
        if (game.mode()==Mode::walking) {
            assert(dot(look,game.forward())>0.99f);
            assert(magnitude(game.position()-previous)<2);
        }
    }
    assert(game.mode()==Mode::walking);
    assert(magnitude(site-game.position())<25);
    assert(std::abs(game.altitude()-eyeHeight)<0.01f);
}

void takeOff(Survey& game)
{
    const Vec start=game.position();
    const Vec goal=start+unit(start-game.world().center)*220;
    for (int i=0;i<100 && game.mode()==Mode::walking;++i) {
        game.step(tick,toward(game,goal,true));
        assert(magnitude(game.position()-start)<0.45f);
    }
    assert(game.mode()==Mode::flying);
    flyToward(game,goal,1200,30);
    assert(game.mode()==Mode::flying);
    assert(game.altitude()>atmosphere);
}

void observe(Survey& game,View& view,std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    assert(game.nearHabitat());
    assert(game.mode()==Mode::walking);
    assert((game.records()&2)!=0);
    view.draw(game,frame.data(),depth.data());
    const Vec foot=game.position();
    for (int i=0;i<68;++i) game.step(tick,{true,0,0});
    assert(magnitude(game.position()-foot)>13);
    assert(std::abs(game.altitude()-eyeHeight)<0.01f);
    for (int i=0;i<400 && magnitude(game.position()-foot)>4;++i) {
        const auto steering=toward(game,foot,true);
        game.step(tick,{true,steering.turn,0});
    }
    assert(magnitude(game.position()-foot)<4 && game.nearHabitat());
    assert(game.mode()==Mode::walking);
    for (int i=0;i<400 && !game.habitatActive();++i) game.step(tick,{});
    assert(game.habitatActive());
    assert(game.records()==7);
}

void checkSlowFrameInput()
{
    ViewTouch touch;
    touch.update({true,100,180},1000,true);
    touch.update({true,138,162},80000,true);
    const auto latest=touch.update({true,176,144},150000,true);
    const auto held=latest.at(170000);
    assert(held.move && held.turn==1.0f && held.pitch==0.5f);
    assert(!latest.at(280000).move);

    const auto resumed=touch.update({true,220,200},285000,true).at(290000);
    assert(resumed.move && resumed.turn==0 && resumed.pitch==0);
    assert(!touch.update({false,0,0},300000,false).at(300000).move);
    touch.update({true,0,170},310000,false);
    assert(!touch.update({true,100,170},320000,true).at(320000).move);

    Survey slow, split;
    slow.step(0.18f,held);
    split.step(0.10f,held);
    split.step(0.08f,held);
    assert(std::abs(slow.time()-0.18f)<0.0001f);
    assert(magnitude(slow.position()-split.position())<0.0001f);
    assert(magnitude(slow.forward()-split.forward())<0.0001f);
}

void checkSouthernHorizon()
{
    Survey game;
    const Vec ground=unit({0.12f,-1,0});
    const Vec heading=unit({1,0.12f,0});
    assert(game.restore({game.surface(ground,0)+ground*eyeHeight,heading,0}));
    flyToward(game,game.position()+ground*160,900,16);
    const Vec destinationNormal=unit({0.56f,-1,0});
    const Vec destination=game.surface(destinationNormal,0)+destinationNormal*155;
    bool crossed=false;
    for (int i=0;i<500 && magnitude(destination-game.position())>14;++i) {
        const Vec previousUp=game.up();
        const Vec radial=unit(game.position()-game.world().center);
        game.step(tick,toward(game,destination,true));
        const Vec next=unit(game.position()-game.world().center);
        assert(dot(previousUp,game.up())>0.98f);
        crossed |= radial.y<-0.95f && next.y>=-0.95f &&
                   game.altitude()>atmosphere && game.altitude()<250;
    }
    assert(crossed);
}

void checkPoleCrossing()
{
    Survey game;
    constexpr float meridianOffset=0.084f;
    const Vec ground=unit({meridianOffset,-1,0});
    const Vec heading=unit({-1,-meridianOffset,0});
    assert(game.restore({game.surface(ground,0)+ground*eyeHeight,heading,0}));
    bool crossed=false;
    for (int i=0;i<240 && game.altitude()<250;++i) {
        const Vec previousUp=game.up();
        const float previousX=game.position().x;
        game.step(tick,{true,0,1});
        assert(dot(previousUp,game.up())>=std::cos(2.0f*tick)-0.0001f);
        crossed |= previousX>0 && game.position().x<=0 &&
                   game.altitude()>atmosphere && game.altitude()<250;
    }
    assert(crossed);
}

void checkRenderBoundaries(SpaceMaps& space,View& view,
                           std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    Survey game;
    // Points behind the projection plane must report non-positive depth so space callers skip them.
    const Vec star=game.world(0).center+scene::sunOffset;
    const scene::Camera sideCam{star-Vec{50.0f,0.0f,0.05f},{0,0,1},{1,0,0},{0,1,0}};
    assert(sideCam.project(star).depth<=0);
    drawSpace(game,sideCam,space,frame.data());
    const auto background=scene::pixel({3,5,13});
    int cornerLit=0;
    for (int y=0;y<16;++y)
        for (int x=0;x<16;++x)
            if (frame[y*width+x]!=background) ++cornerLit;
    assert(cornerLit<8);

    // Sphere bounds just past center.z == radius must remain numerically stable and keep visible dust.
    const scene::Camera dustCam{game.dust()-Vec{650.0f,0.0f,330.00006103515625f},{0,0,1},{1,0,0},{0,1,0}};
    drawSpace(game,dustCam,space,frame.data());
    int edgeDust=0;
    for (int y=0;y<height;++y)
        for (int x=350;x<width;++x)
            if (frame[y*width+x]!=background) ++edgeDust;
    assert(edgeDust>1000);

    // Habitat fauna projecting just past the viewport edge must still respect foreground terrain depth.
    const auto& world=game.world(0);
    const Vec siteUp=unit(world.site-world.center);
    const Vec siteEast=unit(cross(siteUp,{0,0,1}),{1,0,0});
    const Vec siteNorth=cross(siteEast,siteUp);
    const bool active=game.habitatActive();
    const float phase=std::fmod(game.time()+world.phase*14,14.0f);
    const float travel=active ? std::clamp((phase-4)*0.17f,0.0f,1.0f) : 0.0f;
    const Vec faunaNormal=unit(world.site-world.center+siteEast*(-5.0f+(1-travel)*22.0f)
                               +siteNorth*(-5.0f-(1-travel)*65.0f));
    const Vec faunaPos=game.surface(faunaNormal,0)+faunaNormal*(active?9.0f:4.0f);
    const Vec viewNormal=unit(faunaNormal+siteEast*0.45f);
    const Vec viewPos=game.surface(viewNormal,0)+viewNormal*eyeHeight;
    const Vec toFauna=unit(faunaPos-viewPos);
    const Vec side=unit(cross(viewNormal,toFauna),{1,0,0});
    const Vec forward=unit(toFauna*std::cos(0.755f)-side*std::sin(0.755f)-viewNormal*0.25f);
    Survey occluded;
    assert(occluded.restore({viewPos,forward,0}));
    const Vec right=unit(cross(occluded.up(),occluded.forward()),{1,0,0});
    const scene::Camera groundCam{occluded.position(),occluded.forward(),right,cross(occluded.forward(),right)};
    const auto projected=groundCam.project(faunaPos);
    const int spriteSize=std::clamp(static_cast<int>(430/projected.depth),2,18);
    assert(projected.depth>3 && projected.depth<235);
    assert(projected.x>=width && projected.x-spriteSize<width);
    assert(projected.y>=0 && projected.y<height);
    view.draw(occluded,frame.data(),depth.data());
    assert(depth[projected.y*width+(width-1)]>scene::depthScale/(projected.depth-0.8f)*2.0f);
    const auto faunaColor=scene::pixel({255,242,206});
    for (int y=std::max(0,projected.y-spriteSize);y<std::min(height,projected.y+spriteSize+1);++y)
        for (int x=width-spriteSize-1;x<width;++x)
            assert(frame[y*width+x]!=faunaColor);
}
}

int main()
{
    checkSlowFrameInput();
    checkSouthernHorizon();
    checkPoleCrossing();
    Survey game(0x80);
    Survey duplicate(0,0x46a4d9u), alternate(0,42);
    assert(magnitude(game.world(1).center-duplicate.world(1).center)<0.001f);
    assert(magnitude(game.world(1).center-alternate.world(1).center)>1);
    assert(magnitude(game.world(0).site-duplicate.world(0).site)<0.001f);
    assert(game.discoveries()==0);

    auto space=std::make_unique<SpaceMaps>();
    auto view=std::make_unique<View>(*space);
    std::vector<std::uint16_t> frame(width*height), depth(width*height);
    checkRenderBoundaries(*space,*view,frame,depth);
    view->draw(game,frame.data(),depth.data());
    const auto orbit=frame;
    const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
    const scene::Camera orbitCamera{game.position(),game.forward(),right,cross(game.forward(),right)};
    drawSpace(game,orbitCamera,*space,frame.data());
    const auto seededSky=frame;
    drawSpace(alternate,orbitCamera,*space,frame.data());
    assert(frame!=seededSky);
    drawSpace(game,orbitCamera,*space,frame.data());
    assert(frame==seededSky);
    const auto first=game.world(0).site;
    const auto second=game.world(1).site;
    land(game,first);
    view->draw(game,frame.data(),depth.data());
    assert(frame!=orbit);
    assert(std::count_if(depth.begin(),depth.end(),[](auto z){ return z>0; })>width*height/4);
    Survey lookingDown=game;
    for (int i=0;i<40;++i) lookingDown.step(tick,{false,0,-1});
    view->draw(lookingDown,frame.data(),depth.data());
    for (int y=height/2;y<height;++y) {
        const auto row=depth.begin()+y*width;
        assert(std::all_of(row+width/4,row+width*3/4,[](auto z){ return z>0; }));
    }
    observe(game,*view,frame,depth);
    takeOff(game);
    // Explicitly pilot to the dust cloud and out toward the second world.
    flyToward(game,game.dust(),1800,130);
    assert(game.inCloud());
    view->draw(game,frame.data(),depth.data());
    assert(frame!=orbit);
    const Vec entry=second+up*160;
    flyToward(game,entry,2400,22);
    assert(game.planet()==1);
    assert(!game.inCloud());
    land(game,second);
    observe(game,*view,frame,depth);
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
    auto pose=game.pose();
    assert(resumed.restore(pose));
    assert(resumed.planet()==1 && resumed.mode()==Mode::walking);
    assert(magnitude(resumed.position()-game.position())<0.001f && resumed.records()==7);
    assert(dot(resumed.forward(),game.forward())>0.9999f);
    pose.world=worldCount;
    assert(!resumed.restore(pose));

    // The previous terrain placed the habitat at the reference radius.
    const auto& start=resumed.world(0);
    const Vec legacy=start.center+start.habitatNormal*(start.radius+1.5f);
    assert(resumed.restore({legacy,{0,0,1},0}));
    assert(std::abs(resumed.altitude()-eyeHeight)<0.01f);
    assert(magnitude(unit(resumed.position()-start.center)-start.habitatNormal)<0.0001f);
    assert(!resumed.restore({legacy+start.habitatNormal*120,{0,0,1},0}));
    const Vec verticalPose=resumed.surface({1,0,0},0)+Vec{1,0,0}*eyeHeight;
    assert(!resumed.restore({verticalPose,{1,0,0},0}));
    assert(!resumed.restore({{std::numeric_limits<float>::quiet_NaN(),0,0},{0,0,1},0}));

    // A shallow climb across a canyon wall can still close on the ground.
    Survey cliff;
    const Vec normal=unit(cliff.world().site+Vec{-75,0,-75});
    const Vec bearing{0.9238795f,0,0.3826834f};
    const Vec heading=unit(bearing-normal*dot(bearing,normal));
    assert(cliff.restore({cliff.surface(normal,0)+normal*eyeHeight,heading,0}));
    for (int i=0;i<22;++i) {
        const float pitch=std::asin(std::clamp(dot(cliff.forward(),cliff.up()),-1.0f,1.0f));
        const float target=cliff.mode()==Mode::walking ? 0.66f : 0.34f;
        cliff.step(0.075f,{true,0,std::clamp((target-pitch)*7,-1.0f,1.0f)});
        assert(cliff.altitude()>=eyeHeight-0.01f);
    }
    assert(cliff.mode()==Mode::flying);
}
