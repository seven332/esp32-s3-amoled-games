#include "belt_field.h"
#include "benchmark_suite.h"
#include "celestial_traits.h"
#include "fps_meter.h"
#include "frame_profiler.h"
#include "hud.h"
#include "raster.h"
#include "sector.h"
#include "space_internal.h"
#include "survey.h"
#include "view.h"
#include "view_touch.h"
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace far_daylight;

namespace {
constexpr float tick=0.04f;
constexpr Vec up{0,1,0};

SectorPos worldSite(const Survey& game,unsigned w)
{
    return game.world(w).center+game.bodyToWorld(game.world(w).site,w);
}

SectorPos commSite(const Survey& game,unsigned w,unsigned c)
{
    return game.world(w).center+game.bodyToWorld(game.community(w,c).site,w);
}

GroundPose makePose(const Survey& game,unsigned w,SectorPos eye,Vec forward)
{
    const auto& world=game.world(w);
    return {world.homeSector,world.id,game.worldToBody(eye-world.center,w),
            game.worldToBody(forward,w),w};
}

GroundPose makeSlotPose(const Survey& game,unsigned w,SectorPos eye,Vec forward)
{
    const auto& world=game.world(w);
    return {world.homeSector,0ull,game.worldToBody(eye-world.center,w),
            game.worldToBody(forward,w),w};
}

int findStarById(const Survey& game,BodyId id)
{
    for (unsigned i=0;i<game.activeStarCount();++i) {
        if (game.star(i).id==id) return static_cast<int>(i);
    }
    return -1;
}

int findWorldById(const Survey& game,BodyId id)
{
    for (unsigned i=0;i<game.activeWorldCount();++i) {
        if (game.world(i).id==id) return static_cast<int>(i);
    }
    return -1;
}

unsigned requireWorldById(const Survey& game,BodyId id)
{
    const int idx=findWorldById(game,id);
    assert(idx>=0);
    return static_cast<unsigned>(idx);
}

const BodyId curatedCopperId=makeBodyId({0,0,0},16u);
const BodyId curatedRingedId=makeBodyId({0,0,0},17u);
const BodyId curatedGlacierId=makeBodyId({1,0,1},16u);

Controls toward(const Survey& game,SectorPos destination,bool move)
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

void flyToward(Survey& game,SectorPos goal,int limit,float tolerance)
{
    for (int i=0;i<limit && magnitude(goal-game.position())>tolerance;++i) {
        const auto control=toward(game,goal,true);
        game.step(tick,control);
    }
}

void land(Survey& game,BodyId worldId,Vec bodySite)
{
    auto liveSite=[&]() -> SectorPos {
        const int idx=findWorldById(game,worldId);
        const unsigned w=idx>=0 ? static_cast<unsigned>(idx) : game.planet();
        return game.world(w).center+game.bodyToWorld(bodySite,w);
    };
    auto liveNormal=[&]() -> Vec {
        const int idx=findWorldById(game,worldId);
        const unsigned w=idx>=0 ? static_cast<unsigned>(idx) : game.planet();
        return unit(game.bodyToWorld(bodySite,w));
    };
    for (int i=0;i<1800;++i) {
        const SectorPos goal=liveSite()+liveNormal()*34.0f;
        if (magnitude(goal-game.position())<=12.0f) break;
        game.step(tick,toward(game,goal,true));
    }
    for (int i=0;i<48;++i) game.step(tick,{});
    for (int i=0;i<2000 && game.mode()==Mode::flying;++i) {
        const SectorPos site=liveSite();
        const Vec local=liveNormal();
        const Vec prevRel=game.position()-game.world().center;
        const Vec look=game.forward();
        game.step(tick,toward(game,site-local*15.0f,true));
        if (game.mode()==Mode::walking) {
            assert(dot(look,game.forward())>0.99f);
            assert(magnitude((game.position()-game.world().center)-prevRel)<2.0f);
        }
    }
    assert(game.mode()==Mode::walking);
    assert(magnitude(liveSite()-game.position())<25.0f);
    assert(std::abs(game.altitude()-eyeHeight)<0.01f);
}

void takeOff(Survey& game)
{
    const unsigned p=game.planet();
    const BodyId worldId=game.world(p).id;
    const Vec startBody=game.worldToBody(game.position()-game.world(p).center,p);
    auto liveGoal=[&]() -> SectorPos {
        const int idx=findWorldById(game,worldId);
        const unsigned w=idx>=0 ? static_cast<unsigned>(idx) : game.planet();
        const Vec worldRel=game.bodyToWorld(startBody,w);
        return game.world(w).center+worldRel+unit(worldRel)*220.0f;
    };
    for (int i=0;i<100 && game.mode()==Mode::walking;++i) {
        game.step(tick,toward(game,liveGoal(),true));
        if (game.mode()==Mode::walking) {
            const Vec curBody=game.worldToBody(game.position()-game.world().center,game.planet());
            assert(magnitude(curBody-startBody)<0.45f);
        }
    }
    assert(game.mode()==Mode::flying);
    for (int i=0;i<1200;++i) {
        const SectorPos goal=liveGoal();
        if (magnitude(goal-game.position())<=30.0f) break;
        game.step(tick,toward(game,goal,true));
    }
    assert(game.mode()==Mode::flying);
    assert(game.altitude()>atmosphere);
}

void observe(Survey& game,View& view,std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    assert(game.nearHabitat());
    assert(game.mode()==Mode::walking);
    assert((game.records()&2)!=0);
    view.draw(game,frame.data(),depth.data());
    const unsigned p=game.planet();
    const Vec footBody=game.worldToBody(game.position()-game.world(p).center,p);
    auto liveFoot=[&]() -> SectorPos {
        return game.world().center+game.bodyToWorld(footBody,game.planet());
    };
    for (int i=0;i<68;++i) game.step(tick,{true,0,0});
    assert(magnitude(game.position()-liveFoot())>13.0f);
    assert(std::abs(game.altitude()-eyeHeight)<0.01f);
    for (int i=0;i<400 && magnitude(game.position()-liveFoot())>4.0f;++i) {
        const auto steering=toward(game,liveFoot(),true);
        game.step(tick,{true,steering.turn,0});
    }
    assert(magnitude(game.position()-liveFoot())<4.0f && game.nearHabitat());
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

    // Verify TouchDrag + controlsFromDrag matches ViewTouch identically.
    TouchDrag drag;
    drag.update({true, 100, 180}, 1000, true);
    drag.update({true, 138, 162}, 80000, true);
    const auto dragLatest = drag.update({true, 176, 144}, 150000, true);
    const auto dragHeld = controlsFromDrag(dragLatest, 170000);
    assert(dragHeld.move == held.move && dragHeld.turn == held.turn && dragHeld.pitch == held.pitch);
    assert(!controlsFromDrag(dragLatest, 280000).move);
    const auto dragResumed = controlsFromDrag(drag.update({true, 220, 200}, 285000, true), 290000);
    assert(dragResumed.move && dragResumed.turn == 0.0f && dragResumed.pitch == 0.0f);
    assert(!controlsFromDrag(drag.update({false, 0, 0}, 300000, false), 300000).move);
    drag.update({true, 0, 170}, 310000, false);
    assert(!controlsFromDrag(drag.update({true, 100, 170}, 320000, true), 320000).move);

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
    assert(game.restore(makePose(game,0,game.surface(ground,0)+ground*eyeHeight,heading)));
    const float r0=game.world(0).radius;
    for (int i=0;i<900;++i) {
        const SectorPos climbGoal=game.world().center+ground*(r0+160.0f);
        if (magnitude(climbGoal-game.position())<=16.0f) break;
        game.step(tick,toward(game,climbGoal,true));
    }
    const Vec destinationNormal=unit({0.56f,-1,0});
    bool crossed=false;
    for (int i=0;i<500;++i) {
        const SectorPos destination=game.world().center+destinationNormal*(r0+155.0f);
        if (magnitude(destination-game.position())<=14.0f) break;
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
    assert(game.restore(makePose(game,0,game.surface(ground,0)+ground*eyeHeight,heading)));
    bool crossed=false;
    for (int i=0;i<240 && game.altitude()<250;++i) {
        const Vec previousUp=game.up();
        const float previousX=(game.position()-game.world().center).x;
        game.step(tick,{true,0,1});
        assert(dot(previousUp,game.up())>=std::cos(2.0f*tick)-0.0001f);
        crossed |= previousX>0 && (game.position()-game.world().center).x<=0 &&
                   game.altitude()>atmosphere && game.altitude()<250;
    }
    assert(crossed);
}

void checkRenderBoundaries(SpaceMaps& space,View& view,
                           std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    Survey game;
    // Points behind the projection plane must report non-positive depth so point-projecting callers skip them.
    const auto& star0 = game.star(0);
    const SectorPos behindStar = star0.center - Vec{star0.radius * 4.2f, 0.0f, 0.05f};
    const scene::Camera sideCam{behindStar,{0,0,1},{1,0,0},{0,1,0}};
    assert(sideCam.project(star0.center).depth<=0);
    drawSpace(game,sideCam,space,frame.data());
    const auto background=scene::pixel({3,5,13});
    int cornerLit=0;
    for (int y=0;y<16;++y)
        for (int x=0;x<16;++x)
            if (frame[y*width+x]!=background) ++cornerLit;
    assert(cornerLit<8);

    // Sphere bounds just past center.z == radius must remain numerically stable and keep visible dust.
    const float justPastDust = std::nextafter(dustRadius, dustRadius + 1.0f);
    const scene::Camera dustCam{game.dust()-Vec{dustRadius*1.97f,0.0f,justPastDust},{0,0,1},{1,0,0},{0,1,0}};
    drawSpace(game,dustCam,space,frame.data());
    int edgeDust=0;
    for (int y=0;y<height;++y)
        for (int x=350;x<width;++x)
            if (frame[y*width+x]!=background) ++edgeDust;
    assert(edgeDust>1000);

    // Foreground terrain depth must block 3D community geometry and mist, including near viewport edges.
    const auto& world=game.world(0);
    const Vec siteUp=unit(world.site);
    const Vec siteEast=unit(cross(siteUp,{0,0,1}),{1,0,0});
    const Vec viewNormal=unit(world.site+siteEast*14.0f);
    const SectorPos viewPos=game.surface(viewNormal,0)+viewNormal*eyeHeight;
    const Vec toSite=unit(worldSite(game,0)-viewPos);
    const Vec side=unit(cross(viewNormal,toSite),{1,0,0});
    const Vec forward=unit(toSite*std::cos(0.45f)-side*std::sin(0.45f));
    Survey edgeView;
    assert(edgeView.restore(makePose(game,0,viewPos,forward)));
    const Vec right=unit(cross(edgeView.up(),edgeView.forward()),{1,0,0});
    const scene::Camera edgeCam{edgeView.position(),edgeView.forward(),right,cross(edgeView.forward(),right)};

    // A closer foreground depth wall must reject all community pixels and remain unmodified.
    const std::uint16_t sentinelColor=scene::pixel({12,34,56});
    std::fill(frame.begin(),frame.end(),sentinelColor);
    std::fill(depth.begin(),depth.end(),static_cast<std::uint16_t>(60000));
    drawCommunities(edgeView,edgeCam,{200,137,109},frame.data(),depth.data());
    assert(std::all_of(frame.begin(),frame.end(),[&](auto px){ return px==sentinelColor; }));
    assert(std::all_of(depth.begin(),depth.end(),[](auto z){ return z==60000; }));

    // Full View::draw at an angled edge perspective must render cleanly and populate depth.
    view.draw(edgeView,frame.data(),depth.data());
    assert(std::count_if(depth.begin(),depth.end(),[](auto z){ return z>0; })>width*height/4);

    // Repeat the foreground occlusion check on Glacier Basin (colonies, grazers, and vent mist).
    const unsigned iceIdx=requireWorldById(game,curatedGlacierId);
    const auto& iceWorld=game.world(iceIdx);
    const Vec iceUp=unit(iceWorld.site);
    const Vec iceEast=unit(cross(iceUp,{0,0,1}),{1,0,0});
    const SectorPos icePos=game.surface(unit(iceWorld.site+iceEast*12.0f),iceIdx)+iceUp*eyeHeight;
    const Vec iceForward=unit(worldSite(game,iceIdx)-icePos);
    Survey iceEdge;
    assert(iceEdge.restore(makePose(game,iceIdx,icePos,iceForward)));
    const Vec iceRight=unit(cross(iceEdge.up(),iceEdge.forward()),{1,0,0});
    const scene::Camera iceCam{iceEdge.position(),iceEdge.forward(),iceRight,cross(iceEdge.forward(),iceRight)};
    std::fill(frame.begin(),frame.end(),sentinelColor);
    std::fill(depth.begin(),depth.end(),static_cast<std::uint16_t>(60000));
    drawCommunities(iceEdge,iceCam,{130,187,209},frame.data(),depth.data());
    assert(std::all_of(frame.begin(),frame.end(),[&](auto px){ return px==sentinelColor; }));
    assert(std::all_of(depth.begin(),depth.end(),[](auto z){ return z==60000; }));
    // Shadow triangles must darken only terrain near the shadow plane without modifying depth.
    {
        const scene::Target target{frame.data(),depth.data()};
        const auto litGround=scene::pixel({160,120,90});
        const auto s0=scene::project({-2.0f,-1.0f,10.0f},{});
        const auto s1=scene::project({2.0f,-1.0f,10.0f},{});
        const auto s2=scene::project({0.0f,2.0f,10.0f},{});
        const std::uint16_t shadowZ=static_cast<std::uint16_t>(scene::depthScale/10.0f);

        // Matching terrain depth: darkened, depth preserved.
        std::fill(frame.begin(),frame.end(),litGround);
        std::fill(depth.begin(),depth.end(),shadowZ);
        target.shadowTriangle(s0,s1,s2,24);
        assert(std::count_if(frame.begin(),frame.end(),[&](auto px){ return px!=litGround; })>1000);
        assert(std::all_of(depth.begin(),depth.end(),[&](auto z){ return z==shadowZ; }));

        // Far background terrain behind a ridge drop-off: must NOT be darkened.
        const std::uint16_t farZ=static_cast<std::uint16_t>(scene::depthScale/80.0f);
        std::fill(frame.begin(),frame.end(),litGround);
        std::fill(depth.begin(),depth.end(),farZ);
        target.shadowTriangle(s0,s1,s2,24);
        assert(std::all_of(frame.begin(),frame.end(),[&](auto px){ return px==litGround; }));

        // Closer foreground occluder: must NOT be darkened.
        const std::uint16_t nearZ=static_cast<std::uint16_t>(scene::depthScale/3.0f);
        std::fill(frame.begin(),frame.end(),litGround);
        std::fill(depth.begin(),depth.end(),nearZ);
        target.shadowTriangle(s0,s1,s2,24);
        assert(std::all_of(frame.begin(),frame.end(),[&](auto px){ return px==litGround; }));
    }

    // Edge seeds must still place all spaced, walkable communities with finite coordinates.
    for (std::uint32_t edgeSeed : {0u, 1u, 0x80000000u, 0xffffffffu}) {
        Survey edge(0,edgeSeed);
        for (unsigned w=0;w<edge.activeWorldCount();++w) {
            edge.ensureTerrain(w);
            if (!isLandableWorld(edge.world(w).kind)) {
                assert(!edge.terrainPrepared(w) && edge.communityCount(w)==0u);
                continue;
            }
            assert(edge.communityCount(w)==maxCommunities);
            for (unsigned c=0;c<maxCommunities;++c) {
                const auto& comm=edge.community(w,c);
                assert(std::isfinite(comm.site.x) && std::isfinite(comm.site.y) && std::isfinite(comm.site.z));
                assert(edge.landingGrade(comm.normal,w)<0.25f);
                for (unsigned o=c+1;o<maxCommunities;++o) {
                    assert(magnitude((comm.normal-edge.community(w,o).normal)*edge.world(w).radius)>=110.0f);
                }
            }
        }
    }
}

void checkCommunities(View& view,std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    Survey a(0,0x46a4d9u), b(0,0x46a4d9u), alt(0,42u);
    assert(a.activeWorldCount()>=3u && b.activeWorldCount()==a.activeWorldCount() && alt.activeWorldCount()>=3u);
    const unsigned landableSlots[2]{requireWorldById(a,curatedCopperId),requireWorldById(a,curatedGlacierId)};
    for (unsigned w : landableSlots) {
        a.ensureTerrain(w);
        b.ensureTerrain(w);
        alt.ensureTerrain(w);
        assert(a.world(w).id==b.world(w).id);
        assert(a.communityCount(w)==maxCommunities);
        assert(b.communityCount(w)==maxCommunities);
        assert(alt.communityCount(w)==maxCommunities);
        assert(magnitude(a.community(w,0).site-a.world(w).site)<0.001f);
        bool anyTraitDiff=false;
        bool anySiteDiff=false;
        for (unsigned c=0;c<maxCommunities;++c) {
            const auto& ca=a.community(w,c);
            const auto& cb=b.community(w,c);
            const auto& calt=alt.community(w,c);
            assert(magnitude(ca.site-cb.site)<0.001f);
            assert(ca.seed==cb.seed);
            assert(ca.traits.floraCount==cb.traits.floraCount && ca.traits.faunaCount==cb.traits.faunaCount);
            assert(ca.traits.hueShift==cb.traits.hueShift && ca.traits.accentShift==cb.traits.accentShift);
            assert(a.landingGrade(ca.normal,w)<0.25f);
            for (unsigned other=c+1;other<maxCommunities;++other) {
                const float sep=magnitude((ca.normal-a.community(w,other).normal)*a.world(w).radius);
                assert(sep>=110.0f);
            }
            if (std::abs(ca.traits.floraScale-calt.traits.floraScale)>0.02f ||
                std::abs(ca.traits.wingAspect-calt.traits.wingAspect)>0.02f ||
                ca.traits.hueShift!=calt.traits.hueShift || ca.traits.frondCount!=calt.traits.frondCount) {
                anyTraitDiff=true;
            }
            if (magnitude(ca.normal-calt.normal)>0.05f) anySiteDiff=true;
        }
        assert(anyTraitDiff);
        assert(anySiteDiff);

        // Balanced global spread: communities span both sides of the globe with bounded median distance.
        constexpr int probeCount = 200;
        constexpr float golden = 2.39996323f;
        std::vector<float> nearestDists;
        nearestDists.reserve(probeCount);
        for (int i = 0; i < probeCount; ++i) {
            const float y = 1.0f - (2.0f * i + 1.0f) / static_cast<float>(probeCount);
            const float r = std::sqrt(std::max(0.0f, 1.0f - y * y));
            const float th = golden * static_cast<float>(i);
            const Vec probeN{std::cos(th) * r, y, std::sin(th) * r};
            float best = 1e9f;
            for (unsigned c = 0; c < maxCommunities; ++c) {
                best = std::min(best, magnitude((probeN - a.community(w, c).normal) * a.world(w).radius));
            }
            nearestDists.push_back(best);
        }
        std::sort(nearestDists.begin(), nearestDists.end());
        assert(nearestDists[probeCount / 2] < 160.0f);
        assert(nearestDists[probeCount * 9 / 10] < 240.0f);
    }

    // Secondary communities support observation, activity cycle transitions, and discovery recording.
    for (unsigned w : landableSlots) {
        const unsigned secondary=a.world(w).kind==WorldKind::canyonRocky ? 1u : 2u;
        const auto& comm=a.community(w,secondary);
        const Vec east=unit(cross(comm.normal,{0,0,1}),{1,0,0});
        const Vec standN=unit(comm.normal*a.world(w).radius+east*12.0f);
        const SectorPos standPos=a.surface(standN,w)+standN*eyeHeight;
        const Vec look=unit(commSite(a,w,secondary)-standPos);
        Survey obs;
        assert(obs.restore(makePose(a,w,standPos,look)));
        assert(obs.world().id==a.world(w).id);
        assert(obs.nearestCommunity()==secondary);
        assert(obs.nearHabitat());
        bool sawInactive=false, sawActive=false;
        for (int i=0;i<650;++i) {
            obs.step(tick,{});
            sawInactive |= !obs.habitatActive();
            sawActive |= obs.habitatActive();
        }
        assert(sawInactive && sawActive);
        assert((obs.records()&6)==6);
        assert(obs.discoveries()<=0x3f);
    }

    // Fast low flyover raises disturbance, which decays smoothly once clear and resets on restore.
    {
        Survey flyover;
        const auto& comm=flyover.community(0,0);
        const Vec commNormalBody=comm.normal;
        const Vec alongBody=unit(cross(commNormalBody,flyover.world(0).channelAcross),{1,0,0});
        for (int i=0;i<1800;++i) {
            const Vec liveN=flyover.bodyToWorld(commNormalBody,0);
            const Vec liveAlong=flyover.bodyToWorld(alongBody,0);
            const SectorPos startPos=commSite(flyover,0,0)-liveAlong*55.0f+liveN*22.0f;
            if (magnitude(startPos-flyover.position())<=14.0f) break;
            flyover.step(tick,toward(flyover,startPos,true));
        }
        assert(flyover.mode()==Mode::flying);
        float peakDisturbance=0.0f;
        for (int i=0;i<300;++i) {
            const Vec liveN=flyover.bodyToWorld(commNormalBody,0);
            const Vec liveAlong=flyover.bodyToWorld(alongBody,0);
            const SectorPos acrossGoal=commSite(flyover,0,0)+liveAlong*70.0f+liveN*18.0f;
            flyover.step(tick,toward(flyover,acrossGoal,true));
            peakDisturbance=std::max(peakDisturbance,flyover.communityDisturbance(0,0));
        }
        assert(flyover.mode()==Mode::flying);
        assert(peakDisturbance>0.25f);
        for (int i=0;i<220;++i) flyover.step(tick,{});
        assert(flyover.communityDisturbance(0,0)<peakDisturbance*0.25f);
        const Vec liveN=flyover.bodyToWorld(commNormalBody,0);
        const Vec liveAlong=flyover.bodyToWorld(alongBody,0);
        assert(flyover.restore(makePose(flyover,0,flyover.surface(liveN,0)+liveN*eyeHeight,liveAlong)));
        assert(flyover.communityDisturbance(0,0)==0.0f);
    }

    // Verify 3-tier LOD visibility, depth-buffer writes, and read-only depth for Glacier Basin mist.
    const auto renderDiff=[&](const Survey& s,scene::Color fog,int& changedPixels,int& depthWrites,int& skyOnlyWrites) {
        const Vec right=unit(cross(s.up(),s.forward()),{1,0,0});
        const scene::Camera cam{s.position(),s.forward(),right,cross(s.forward(),right)};
        const std::uint16_t bg=scene::pixel({10,20,30});
        std::fill(frame.begin(),frame.end(),bg);
        std::fill(depth.begin(),depth.end(),static_cast<std::uint16_t>(0));
        drawCommunities(s,cam,fog,frame.data(),depth.data());
        changedPixels=0;
        depthWrites=0;
        skyOnlyWrites=0;
        for (int i=0;i<width*height;++i) {
            if (frame[i]!=bg) ++changedPixels;
            if (depth[i]>0) ++depthWrites;
            if (frame[i]!=bg && depth[i]==0) ++skyOnlyWrites;
        }
    };

    for (unsigned w : landableSlots) {
        const bool isIce=a.world(w).kind==WorldKind::geothermalIce;
        const scene::Color fog=isIce ? scene::Color{130,187,209} : scene::Color{200,137,109};
        const auto& comm=a.community(w,0);
        const SectorPos cSite=commSite(a,w,0);
        const Vec east=unit(cross(comm.normal,{0,0,1}),{1,0,0});

        // Close LOD walking view (rest vs active)
        const Vec closeN=unit(comm.normal*a.world(w).radius+east*14.0f);
        const SectorPos closePos=a.surface(closeN,w)+closeN*eyeHeight;
        Survey close;
        assert(close.restore(makePose(a,w,closePos,unit(cSite+comm.normal*1.5f-closePos))));
        int restPx=0, restDepth=0, restSkyOnly=0;
        for (int i=0;i<600 && close.habitatActive();++i) close.step(tick,{});
        assert(!close.habitatActive());
        renderDiff(close,fog,restPx,restDepth,restSkyOnly);
        const auto restFrame=frame;
        assert(restPx>250);
        assert(restDepth>150);
        // Glacier Basin vent mist writes blended pixels over empty sky without writing depth.
        if (isIce) assert(restSkyOnly>200);

        for (int i=0;i<600 && !close.habitatActive();++i) close.step(tick,{});
        assert(close.habitatActive());
        // Advance slightly into peak active stage
        for (int i=0;i<75;++i) close.step(tick,{});
        int actPx=0, actDepth=0, actSkyOnly=0;
        renderDiff(close,fog,actPx,actDepth,actSkyOnly);
        assert(actPx>250 && actDepth>150);
        assert(frame!=restFrame);

        // Full View::draw close-up and grazing angles (stresses near-plane clipping and terrain Z interaction).
        view.draw(close,frame.data(),depth.data());
        for (int step=0;step<6;++step) {
            close.step(tick,{true,0.4f,step%2==0?-0.5f:0.4f});
            view.draw(close,frame.data(),depth.data());
        }

        // Medium LOD (~52 m)
        const unsigned cw=close.planet();
        const Vec medNBody=unit(comm.normal*close.world(cw).radius+east*50.0f);
        const Vec medN=close.bodyToWorld(medNBody,cw);
        const Vec liveCommN=close.bodyToWorld(comm.normal,cw);
        const SectorPos liveSiteMed=commSite(close,cw,0);
        const SectorPos medPos=close.surface(medN,cw)+medN*14.0f;
        const Vec medFwd=unit(liveSiteMed+liveCommN*3.0f-medPos);
        const Vec medRight=unit(cross(medN,medFwd),{1,0,0});
        const scene::Camera medCam{medPos,medFwd,medRight,cross(medFwd,medRight)};
        const std::uint16_t bg=scene::pixel({10,20,30});
        std::fill(frame.begin(),frame.end(),bg);
        std::fill(depth.begin(),depth.end(),static_cast<std::uint16_t>(0));
        drawCommunities(close,medCam,fog,frame.data(),depth.data());
        const int medPx=static_cast<int>(std::count_if(frame.begin(),frame.end(),[&](auto px){ return px!=bg; }));
        assert(medPx>40);

        // Far aerial landmark LOD (~130 m): soaring sailwings (world 0) or rising vent mist (world 1)
        for (int i=0;i<600 && close.habitatActive();++i) close.step(tick,{});
        const Vec farNBody=unit(comm.normal*close.world(cw).radius+east*125.0f);
        const Vec farN=close.bodyToWorld(farNBody,cw);
        const Vec liveCommNFar=close.bodyToWorld(comm.normal,cw);
        const SectorPos farPos=close.surface(farN,cw)+farN*38.0f;
        const SectorPos farTarget=commSite(close,cw,0)+liveCommNFar*16.0f;
        const Vec farFwd=unit(farTarget-farPos);
        const Vec farRight=unit(cross(farN,farFwd),{1,0,0});
        const scene::Camera farCam{farPos,farFwd,farRight,cross(farFwd,farRight)};
        std::fill(frame.begin(),frame.end(),bg);
        std::fill(depth.begin(),depth.end(),static_cast<std::uint16_t>(0));
        drawCommunities(close,farCam,fog,frame.data(),depth.data());
        const int farPx=static_cast<int>(std::count_if(frame.begin(),frame.end(),[&](auto px){ return px!=bg; }));
        assert(farPx>15);

        // Long-session animation stability: advancing to t > 600 s across a phase ramp must stay smooth.
        Survey late;
        assert(late.restore(makePose(a,w,closePos,unit(cSite+comm.normal*1.5f-closePos))));
        for (int i=0;i<2400;++i) late.step(0.25f,{});
        assert(late.time()>=599.0f);
        // Align into the active-phase ramp (u in [0.30, 0.42]) where phase-modulated speed bugs would explode.
        for (int i=0;i<600;++i) {
            const float u=late.communityPhase(late.planet(),0);
            if (u>=0.30f && u<=0.42f) break;
            late.step(tick,{});
        }
        int latePxA=0, lateDepthA=0, lateSkyA=0;
        renderDiff(late,fog,latePxA,lateDepthA,lateSkyA);
        const auto frameA=frame;
        assert(latePxA>250 && lateDepthA>150);
        late.step(tick,{});
        int latePxB=0, lateDepthB=0, lateSkyB=0;
        renderDiff(late,fog,latePxB,lateDepthB,lateSkyB);
        int overlapPx=0;
        for (int i=0;i<width*height;++i) {
            if (frame[i]!=bg && frameA[i]!=bg) ++overlapPx;
        }
        // Adjacent 40 ms frames must remain coherent (high silhouette overlap, no teleporting jumps).
        assert(overlapPx*10>std::min(latePxA,latePxB)*7);
    }
}

void checkRenderMathAndCulling(View& view,std::vector<std::uint16_t>& frame,std::vector<std::uint16_t>& depth)
{
    // invSqrt must match 1/sqrt across wide positive magnitudes.
    for (float x : {1e-8f, 1e-4f, 0.01f, 0.25f, 1.0f, 2.0f, 3.1415926f, 100.0f, 90000.0f, 1e6f, 1e8f}) {
        const float expected = 1.0f / std::sqrt(x);
        const float actual = invSqrt(x);
        assert(std::abs(actual - expected) <= expected * 1e-5f);
    }

    // ceilInt, floorInt, and roundInt boundary checks across positive, negative, and integer values.
    for (float x : {-10.0f, -3.7f, -3.5f, -3.2f, -1.0f, -0.5f, -0.01f, 0.0f, 0.01f, 0.5f, 1.0f, 3.2f, 3.5f, 3.7f, 10.0f}) {
        assert(scene::ceilInt(x) == static_cast<int>(std::ceil(x)));
        assert(scene::floorInt(x) == static_cast<int>(std::floor(x)));
    }
    assert(scene::roundInt(0.0f) == 0);
    assert(scene::roundInt(2.49f) == 2 && scene::roundInt(2.5f) == 3);
    assert(scene::roundInt(-2.49f) == -2 && scene::roundInt(-2.5f) == -3);

    // Packed 32-bit RGB565 blendPixel / darkenPixel must match channel-by-channel reference bit-for-bit.
    const std::uint16_t samples[]{0x0000u, 0xffffu, 0xf800u, 0x07e0u, 0x001fu, 0x528au, 0xb596u, 0x1234u};
    for (std::uint16_t srcNative : samples) {
        const std::uint16_t srcRaw = __builtin_bswap16(srcNative);
        const unsigned sr = srcNative >> 11, sg = (srcNative >> 5) & 63u, sb = srcNative & 31u;
        for (int keep = 0; keep <= 32; ++keep) {
            const unsigned r = (sr * static_cast<unsigned>(keep)) >> 5;
            const unsigned g = (sg * static_cast<unsigned>(keep)) >> 5;
            const unsigned b = (sb * static_cast<unsigned>(keep)) >> 5;
            const std::uint16_t ref = __builtin_bswap16(static_cast<std::uint16_t>((r << 11) | (g << 5) | b));
            assert(scene::darkenPixel(srcRaw, keep) == ref);
        }
        for (std::uint16_t dstNative : samples) {
            const unsigned dr = dstNative >> 11, dg = (dstNative >> 5) & 63u, db = dstNative & 31u;
            for (int w : {0, 1, 7, 16, 24, 31, 32}) {
                const unsigned inv = static_cast<unsigned>(32 - w);
                const unsigned wu = static_cast<unsigned>(w);
                const unsigned r = (sr * inv + dr * wu + 16u) >> 5;
                const unsigned g = (sg * inv + dg * wu + 16u) >> 5;
                const unsigned b = (sb * inv + db * wu + 16u) >> 5;
                const std::uint16_t ref = __builtin_bswap16(static_cast<std::uint16_t>((r << 11) | (g << 5) | b));
                assert(scene::blendPixel(srcRaw, dstNative, w) == ref);
            }
        }
    }

    // Gouraud packed R/B lane stepping must interpolate cleanly across all four (+/-dr, +/-db) sign pairs.
    struct GradCase { scene::Color left, right; };
    const GradCase cases[]{
        {{0, 0, 0}, {255, 255, 255}},
        {{255, 255, 255}, {0, 0, 0}},
        {{0, 64, 255}, {255, 192, 0}},
        {{255, 192, 0}, {0, 64, 255}},
    };
    const scene::Target target{frame.data(), depth.data()};
    for (const auto& tc : cases) {
        std::fill(frame.begin(), frame.end(), static_cast<std::uint16_t>(0));
        std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(0));
        const scene::RasterVertex v0{20.0f, 40.0f, 1000.0f, tc.left};
        const scene::RasterVertex v1{340.0f, 40.0f, 1000.0f, tc.right};
        const scene::RasterVertex v2{20.0f, 120.0f, 1000.0f, tc.left};
        target.rasterize(v0, v1, v2);
        const int y = 45;
        int prevR = -1, prevB = -1;
        for (int x = 24; x < 310; ++x) {
            assert(depth[y * width + x] > 0);
            const std::uint16_t px = __builtin_bswap16(frame[y * width + x]);
            const int r = (px >> 11) & 31;
            const int b = px & 31;
            if (prevR >= 0) {
                if (tc.right.r >= tc.left.r) assert(r >= prevR && r - prevR <= 2);
                else assert(r <= prevR && prevR - r <= 2);
                if (tc.right.b >= tc.left.b) assert(b >= prevB && b - prevB <= 2);
                else assert(b <= prevB && prevB - b <= 2);
            }
            prevR = r;
            prevB = b;
        }
        const std::uint16_t leftPx = __builtin_bswap16(frame[y * width + 22]);
        const std::uint16_t rightPx = __builtin_bswap16(frame[y * width + 312]);
        assert(std::abs(static_cast<int>((leftPx >> 11) & 31) - (tc.left.r >> 3)) <= 2);
        assert(std::abs(static_cast<int>(leftPx & 31) - (tc.left.b >> 3)) <= 2);
        assert(std::abs(static_cast<int>((rightPx >> 11) & 31) - (tc.right.r >> 3)) <= 3);
        assert(std::abs(static_cast<int>(rightPx & 31) - (tc.right.b >> 3)) <= 3);
    }

    // Terrain sector culling must keep the entire lower foreground solid across yaw and pitch sweeps.
    Survey s;
    const Vec groundN = unit({-0.4f, 0.7f, 0.5f});
    const Vec east = unit(cross(groundN, {0, 0, 1}), {1, 0, 0});
    const Vec north = cross(east, groundN);
    const SectorPos eyePos = s.surface(groundN, 0) + groundN * eyeHeight;
    for (int yawIdx = 0; yawIdx < 8; ++yawIdx) {
        const float yaw = yawIdx * 0.78539816f;
        const Vec horiz = east * std::cos(yaw) + north * std::sin(yaw);
        for (float pitch : {-0.55f, -0.15f, 0.10f}) {
            const Vec fwd = unit(horiz * std::cos(pitch) + groundN * std::sin(pitch));
            assert(s.restore(makePose(s, 0, eyePos, fwd)));
            view.draw(s, frame.data(), depth.data());
            for (int y = height - 48; y < height; ++y) {
                const auto row = depth.begin() + y * width;
                assert(std::all_of(row, row + width, [](auto z) { return z > 0; }));
            }
        }
    }

    // Extreme steep-depth/color gradients and off-screen sliver triangles must rasterize without UB or wrapping.
    {
        const scene::RasterVertex extremeCases[][3]{
            {{10.0f, 10.0f, 0.0f, {2, 2, 2}}, {350.0f, 150.0f, 20000000.0f, {253, 253, 253}}, {10.0f, 300.0f, 0.0f, {2, 2, 2}}},
            {{-500000.0f, -50000.0f, 64000.0f, {2, 2, 2}}, {16.0f, 160.0f, 100.0f, {253, 253, 253}}, {500000.0f, 50000.0f, 64000.0f, {2, 2, 2}}},
            {{-50000.0f, -50000.0f, 64000.0f, {2, 2, 2}}, {100.002f, 100.0f, 10.0f, {253, 253, 253}}, {50000.0f, 50000.0f, 64000.0f, {2, 2, 2}}},
            {{10.0f, 10.0f, 0.0f, {0, 0, 0}}, {12.0f, 100.0f, 64000.0f, {255, 255, 255}}, {10.0f, 200.0f, 0.0f, {0, 0, 0}}},
        };
        for (const auto& tri : extremeCases) {
            std::fill(frame.begin(), frame.end(), static_cast<std::uint16_t>(0));
            std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(0));
            target.rasterize(tri[0], tri[1], tri[2], false);
            target.rasterize(tri[0], tri[1], tri[2], true);
            target.shadowRasterize(tri[0], tri[1], tri[2], 21);
        }
        // BandQueue must flag overflow cleanly once triangle or mist capacity is exceeded.
        auto overflowQ = std::make_unique<scene::BandQueue>();
        overflowQ->reset();
        const scene::RasterVertex q0{10.0f, 10.0f, 500.0f, {100, 120, 140}};
        const scene::RasterVertex q1{40.0f, 10.0f, 500.0f, {100, 120, 140}};
        const scene::RasterVertex q2{10.0f, 30.0f, 500.0f, {100, 120, 140}};
        for (unsigned i = 0; i <= scene::BandQueue::maxTris; ++i) overflowQ->pushTri(q0, q1, q2, true);
        assert(overflowQ->overflowed());
        assert(overflowQ->triCount == scene::BandQueue::maxTris);
        overflowQ->reset();
        assert(!overflowQ->overflowed());
        for (unsigned i = 0; i <= scene::BandQueue::maxMists; ++i) {
            overflowQ->pushMist({0.0f, 0.0f, 10.0f}, 3.0f, {220, 240, 250}, 0.6f);
        }
        assert(overflowQ->overflowed());
        assert(overflowQ->mistCount == scene::BandQueue::maxMists);
        // Tall triangles spanning all bands must trigger node capacity overflow cleanly before tri capacity.
        overflowQ->reset();
        const scene::RasterVertex tallA{40.0f, 0.0f, 500.0f, {100, 120, 140}};
        const scene::RasterVertex tallB{80.0f, 0.0f, 500.0f, {100, 120, 140}};
        const scene::RasterVertex tallC{60.0f, static_cast<float>(height), 500.0f, {100, 120, 140}};
        const unsigned maxTallTris = scene::BandQueue::maxNodes / scene::bandCount;
        assert(maxTallTris < scene::BandQueue::maxTris);
        for (unsigned i = 0; i <= maxTallTris; ++i) overflowQ->pushTri(tallA, tallB, tallC, true);
        assert(overflowQ->overflowed());
        assert(overflowQ->triCount == maxTallTris);
        assert(overflowQ->nodeCount <= scene::BandQueue::maxNodes);

        // Triangles starting on an exact band boundary (y = bandHeight - 0.5) or right edge (x = width - 0.5)
        // must match between banded replay and direct rasterization without dropping the boundary scanline/pixel.
        overflowQ->reset();
        const scene::RasterVertex seamA{100.0f, static_cast<float>(scene::bandHeight) - 0.5f, 1000.0f, {200, 140, 90}};
        const scene::RasterVertex seamB{160.0f, static_cast<float>(scene::bandHeight) - 0.5f, 1000.0f, {120, 180, 210}};
        const scene::RasterVertex seamC{130.0f, static_cast<float>(scene::bandHeight) + 12.5f, 1000.0f, {160, 160, 150}};
        const scene::RasterVertex edgeA{static_cast<float>(width) - 0.5f, 40.0f, 1000.0f, {210, 120, 80}};
        const scene::RasterVertex edgeB{static_cast<float>(width) + 8.0f, 40.0f, 1000.0f, {210, 120, 80}};
        const scene::RasterVertex edgeC{static_cast<float>(width) - 0.5f, 60.0f, 1000.0f, {210, 120, 80}};
        overflowQ->setPhase(0);
        overflowQ->pushTri(seamA, seamB, seamC, false);
        overflowQ->pushTri(edgeA, edgeB, edgeC, true);
        std::vector<std::uint16_t> bandPx(width * height, 0), bandZ(width * height, 0);
        for (int b = 0; b < scene::bandCount; ++b) {
            const int y0 = b * scene::bandHeight;
            std::vector<std::uint16_t> slicePx(width * scene::bandHeight, 0);
            std::vector<std::uint16_t> sliceZ(width * scene::bandHeight, 0);
            const scene::Target bandTarget{slicePx.data(), sliceZ.data(), y0, y0 + scene::bandHeight, y0, nullptr};
            bandTarget.replayPhase(*overflowQ, 0, b);
            for (int k = 0; k < width * scene::bandHeight; ++k) {
                bandPx[y0 * width + k] = __builtin_bswap16(slicePx[k]);
                bandZ[y0 * width + k] = sliceZ[k];
            }
        }
        std::fill(frame.begin(), frame.end(), static_cast<std::uint16_t>(0));
        std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(0));
        target.rasterize(seamA, seamB, seamC, false);
        target.rasterize(edgeA, edgeB, edgeC, true);
        assert(depth[(scene::bandHeight - 1) * width + 130] > 0);
        assert(depth[45 * width + (width - 1)] > 0);
        assert(bandZ == depth);
        assert(bandPx == frame);

        // Precomputed fast Gouraud queue path (direct BandNode::tri preparedNodeFlag, zero tris[] slot)
        // must match direct rasterization bit-for-bit, decline out-of-bounds/clamped-color triangles
        // back to kind == 0, and fall back gracefully once preparedGouraud pool is full.
        overflowQ->reset();
        overflowQ->setPhase(0);
        const scene::RasterVertex prepTri[3]{
            {40.0f, 10.0f, 900.0f, {210, 130, 80}},
            {115.0f, 22.0f, 1200.0f, {90, 175, 220}},
            {65.0f, 42.0f, 1050.0f, {150, 150, 140}}
        };
        const scene::RasterVertex fallbackColorTri[3]{
            {130.0f, 12.0f, 850.0f, {0, 120, 200}},
            {180.0f, 26.0f, 1100.0f, {255, 180, 90}},
            {145.0f, 38.0f, 950.0f, {100, 150, 120}}
        };
        overflowQ->pushTri(prepTri[0], prepTri[1], prepTri[2], false);
        assert(overflowQ->preparedGouraudCount == 1);
        assert(overflowQ->triCount == 0);
        assert(overflowQ->gouraudFallbackCount == 0);
        assert(overflowQ->nodeCount > 0);
        for (unsigned n = 0; n < overflowQ->nodeCount; ++n) {
            assert(overflowQ->nodes[n].tri == (0u | scene::BandQueue::preparedNodeFlag));
        }
        overflowQ->pushTri(fallbackColorTri[0], fallbackColorTri[1], fallbackColorTri[2], false);
        assert(overflowQ->preparedGouraudCount == 1);
        assert(overflowQ->triCount == 1);
        assert(overflowQ->gouraudFallbackCount == 1);
        assert(overflowQ->tris[0].kind == 0);

        overflowQ->reset();
        overflowQ->setPhase(0);
        constexpr unsigned extraTris = 8;
        constexpr unsigned totalPrepTest = scene::BandQueue::maxPreparedGouraud + extraTris;
        std::vector<std::array<scene::RasterVertex, 3>> poolTris;
        poolTris.reserve(totalPrepTest);
        for (unsigned i = 0; i < totalPrepTest; ++i) {
            const float x0 = 10.0f + static_cast<float>((i * 19u) % 280u);
            const float y0 = 11.0f + static_cast<float>((i * 7u) % 270u);
            const int r0 = 20 + static_cast<int>((i * 13u) % 200u);
            const int g0 = 30 + static_cast<int>((i * 29u) % 200u);
            const int b0 = 40 + static_cast<int>((i * 41u) % 200u);
            const float z0 = 400.0f + static_cast<float>(i % 900u);
            const std::array<scene::RasterVertex, 3> tri{{
                {x0, y0, z0, {r0, g0, b0}},
                {x0 + 26.0f, y0 + 5.0f, z0 + 40.0f, {250 - r0, g0, 250 - b0}},
                {x0 + 11.0f, y0 + 18.0f, z0 + 20.0f, {r0, 250 - g0, b0}}
            }};
            poolTris.push_back(tri);
            overflowQ->pushTri(tri[0], tri[1], tri[2], false);
        }
        assert(!overflowQ->overflowed());
        assert(overflowQ->preparedGouraudCount == scene::BandQueue::maxPreparedGouraud);
        assert(overflowQ->triCount == extraTris);
        assert(overflowQ->gouraudFallbackCount == extraTris);
        for (unsigned i = 0; i < extraTris; ++i) assert(overflowQ->tris[i].kind == 0);
        for (unsigned n = 0; n < overflowQ->nodeCount; ++n) {
            const std::uint16_t ref = overflowQ->nodes[n].tri;
            if (ref & scene::BandQueue::preparedNodeFlag) {
                assert((ref & ~scene::BandQueue::preparedNodeFlag) < scene::BandQueue::maxPreparedGouraud);
            } else {
                assert(ref < extraTris);
            }
        }
        std::fill(bandPx.begin(), bandPx.end(), static_cast<std::uint16_t>(0));
        std::fill(bandZ.begin(), bandZ.end(), static_cast<std::uint16_t>(0));
        for (int b = 0; b < scene::bandCount; ++b) {
            const int y0 = b * scene::bandHeight;
            std::vector<std::uint16_t> slicePx(width * scene::bandHeight, 0);
            std::vector<std::uint16_t> sliceZ(width * scene::bandHeight, 0);
            const scene::Target bandTarget{slicePx.data(), sliceZ.data(), y0, y0 + scene::bandHeight, y0, nullptr};
            bandTarget.replayPhase(*overflowQ, 0, b);
            for (int k = 0; k < width * scene::bandHeight; ++k) {
                bandPx[y0 * width + k] = __builtin_bswap16(slicePx[k]);
                bandZ[y0 * width + k] = sliceZ[k];
            }
        }
        std::fill(frame.begin(), frame.end(), static_cast<std::uint16_t>(0));
        std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(0));
        for (const auto& tri : poolTris) target.rasterize(tri[0], tri[1], tri[2], false);
        assert(bandZ == depth);
        assert(bandPx == frame);

        // Coarse 2x2 mist falloff must preserve per-pixel depth occlusion, read-only depth invariance,
        // screen-edge clipping, and bit-exact banded-vs-direct parity across band seams and odd/even spans.
        overflowQ->reset();
        const std::uint16_t bgNative = scene::packNative({24, 48, 72});
        const std::uint16_t bgSwapped = __builtin_bswap16(bgNative);
        const std::uint16_t wallNative = scene::packNative({200, 60, 40});
        const std::uint16_t wallSwapped = __builtin_bswap16(wallNative);
        std::fill(frame.begin(), frame.end(), bgSwapped);
        std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(200));
        for (int y = 0; y < height; ++y) {
            for (int x = 161; x < 177; ++x) {
                frame[y * width + x] = wallSwapped;
                depth[y * width + x] = 20000;
            }
        }
        const auto savedDepth = depth;
        struct MistSpec { Vec center; float radius; scene::Color tint; float strength; };
        const MistSpec mists[]{
            {{0.02f, 2.35f, 9.0f}, 1.8f, {220, 240, 250}, 0.85f},  // straddles band seam & foreground odd-x wall
            {{-3.1f, 0.25f, 8.5f}, 1.9f, {210, 235, 245}, 0.75f},  // clips left screen edge (x = 0)
            {{3.15f, -0.35f, 8.5f}, 1.9f, {215, 238, 248}, 0.75f}, // clips right screen edge (x = width)
        };
        for (const auto& ms : mists) {
            overflowQ->pushMist(ms.center, ms.radius, ms.tint, ms.strength);
            target.mistPuff(ms.center, ms.radius, ms.tint, ms.strength);
        }
        assert(overflowQ->mistCount == 3);
        assert(depth == savedDepth);
        int blendedBg = 0;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const int i = y * width + x;
                if (x >= 161 && x < 177) assert(frame[i] == wallSwapped);
                else if (frame[i] != bgSwapped) ++blendedBg;
            }
        }
        assert(blendedBg > 400);
        for (int b = 0; b < scene::bandCount; ++b) {
            const int y0 = b * scene::bandHeight;
            std::vector<std::uint16_t> slicePx(width * scene::bandHeight);
            std::vector<std::uint16_t> sliceZ(width * scene::bandHeight);
            for (int k = 0; k < width * scene::bandHeight; ++k) {
                const int gx = k % width;
                slicePx[k] = (gx >= 161 && gx < 177) ? wallNative : bgNative;
                sliceZ[k] = savedDepth[y0 * width + k];
            }
            const scene::Target bandTarget{slicePx.data(), sliceZ.data(), y0, y0 + scene::bandHeight, y0, nullptr};
            for (unsigned m = 0; m < overflowQ->mistCount; ++m) bandTarget.mistPuffPrepared<true>(overflowQ->mists[m]);
            for (int k = 0; k < width * scene::bandHeight; ++k) {
                bandPx[y0 * width + k] = __builtin_bswap16(slicePx[k]);
                bandZ[y0 * width + k] = sliceZ[k];
            }
        }
        assert(bandZ == savedDepth);
        assert(bandPx == frame);

        // Tiny rx == 1, ry == 1 mist puffs must remain visible at both even and odd screen centers (no odd-column blink-out).
        for (int parity = 0; parity < 4; ++parity) {
            const int cx = 96 + (parity & 1);
            const int cy = 96 + ((parity >> 1) & 1);
            const scene::QueuedMist tiny{
                scene::expandRgb565(scene::packNative({220, 240, 250})),
                1.0f,
                1.0f / 262144.0f,
                262144,
                14 << 10,
                static_cast<std::int16_t>(cx),
                static_cast<std::int16_t>(cy),
                static_cast<std::int16_t>(cx - 1),
                static_cast<std::int16_t>(cx + 2),
                static_cast<std::int16_t>(cy - 1),
                static_cast<std::int16_t>(cy + 2),
                1000,
                24,
                0
            };
            std::fill(frame.begin(), frame.end(), bgSwapped);
            std::fill(depth.begin(), depth.end(), static_cast<std::uint16_t>(100));
            target.mistPuffPrepared<false>(tiny);
            int lit = 0;
            for (int y = cy - 1; y <= cy + 1; ++y) {
                for (int x = cx - 1; x <= cx + 1; ++x) {
                    if (frame[y * width + x] != bgSwapped) ++lit;
                }
            }
            assert(lit > 0);
            std::vector<std::uint16_t> slicePx(width * scene::bandHeight, bgNative);
            std::vector<std::uint16_t> sliceZ(width * scene::bandHeight, 100);
            const int bandY0 = (cy / scene::bandHeight) * scene::bandHeight;
            const scene::Target bandTarget{slicePx.data(), sliceZ.data(), bandY0, bandY0 + scene::bandHeight, bandY0, nullptr};
            bandTarget.mistPuffPrepared<true>(tiny);
            for (int y = bandY0; y < bandY0 + scene::bandHeight; ++y) {
                for (int x = 0; x < width; ++x) {
                    assert(__builtin_bswap16(slicePx[(y - bandY0) * width + x]) == frame[y * width + x]);
                }
            }
        }
    }

    // Banded rendering matches direct full-frame rendering on terrain, flora, fauna, shadows, and mist.
    std::vector<std::uint16_t> directFrame(width * height), directDepth(width * height);
    auto assertBandedParity = [&](const Survey& sceneState, int maxDiffPixels) {
        view.draw(sceneState, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        view.drawDirect(sceneState, directFrame.data(), directDepth.data());
        int diffPx = 0;
        int diffDepth = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != directFrame[i]) ++diffPx;
            if (depth[i] != directDepth[i]) {
                assert((depth[i] == 0) == (directDepth[i] == 0));
                assert(std::abs(static_cast<int>(depth[i]) - static_cast<int>(directDepth[i])) <= 1);
                ++diffDepth;
            }
        }
        assert(diffPx <= maxDiffPixels);
        assert(diffDepth <= 64);
    };
    {
        Survey w0Empty;
        const Vec n = unit({-0.6f, 0.5f, 0.6f});
        assert(w0Empty.restore(makePose(w0Empty, 0, w0Empty.surface(n, 0) + n * eyeHeight,
                                        unit(cross(n, {0, 1, 0}), {1, 0, 0}))));
        assertBandedParity(w0Empty, 8);
        // keepDepth = false must produce identical pixels without modifying the caller's depth buffer.
        std::vector<std::uint16_t> sentinelDepth(width * height, 0x5a5au);
        std::vector<std::uint16_t> noDepthFrame(width * height);
        view.draw(w0Empty, noDepthFrame.data(), sentinelDepth.data(), false);
        assert(noDepthFrame == frame);
        assert(std::all_of(sentinelDepth.begin(), sentinelDepth.end(), [](auto z) { return z == 0x5a5au; }));
    }
    {
        Survey w0Comm;
        const auto& c = w0Comm.community(0, 2);
        const Vec e = unit(cross(c.normal, {0, 0, 1}), {1, 0, 0});
        const Vec n = unit(c.normal * w0Comm.world(0).radius + e * 12.0f);
        const SectorPos p = w0Comm.surface(n, 0) + n * eyeHeight;
        assert(w0Comm.restore(makePose(w0Comm, 0, p, unit(commSite(w0Comm, 0, 2) + c.normal * 1.5f - p))));
        for (int i = 0; i < 100 && !w0Comm.habitatActive(); ++i) w0Comm.step(0.1f, {});
        assertBandedParity(w0Comm, 8);
    }
    {
        Survey w1Comm;
        const unsigned iceSlot = requireWorldById(w1Comm, curatedGlacierId);
        w1Comm.ensureTerrain(iceSlot);
        const auto& c = w1Comm.community(iceSlot, 3);
        const Vec e = unit(cross(c.normal, {0, 0, 1}), {1, 0, 0});
        const Vec n = unit(c.normal * w1Comm.world(iceSlot).radius + e * 14.0f);
        const SectorPos p = w1Comm.surface(n, iceSlot) + n * eyeHeight;
        assert(w1Comm.restore(makePose(w1Comm, iceSlot, p, unit(commSite(w1Comm, iceSlot, 3) + c.normal * 2.5f - p))));
        for (int i = 0; i < 300 && w1Comm.habitatActive(); ++i) w1Comm.step(0.1f, {});
        assertBandedParity(w1Comm, 16);
    }
}

void checkWorldFixedTerrain(SpaceMaps& space, View& view,
                            std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    std::vector<std::uint16_t> frameB(width * height), depthB(width * height);

    // 1. World-space stability across walking steps on both worlds and near the +Z pole:
    // reprojecting frame A terrain pixels into frame B after stepping ~0.56 m must keep
    // world-space depth and color stable without polar-mesh vertex swimming.
    auto checkStepStability = [&](unsigned worldIdx, Vec startNormal, Vec heading) {
        Survey s;
        const SectorPos p = s.surface(startNormal, worldIdx) + startNormal * eyeHeight;
        assert(s.restore(makePose(s, worldIdx, p, heading)));

        // Cold vs warm render of identical pose must be bit-identical.
        view.draw(s, frame.data(), depth.data(), true);
        view.draw(s, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);

        const unsigned slotA = s.planet();
        const Vec posABody = s.worldToBody(s.position() - s.world().center, slotA);
        const Vec fwdABody = s.worldToBody(s.forward(), slotA);
        const Vec rightABody = unit(cross(s.worldToBody(s.up(), slotA), fwdABody), {1, 0, 0});
        const Vec upABody = cross(fwdABody, rightABody);

        for (int k = 0; k < 4; ++k) s.step(tick, {true, 0.0f, 0.0f});
        assert(s.mode() == Mode::walking);
        const unsigned slotB = s.planet();
        const Vec posBBody = s.worldToBody(s.position() - s.world().center, slotB);
        assert(magnitude(posBBody - posABody) > 0.4f);
        view.draw(s, frameB.data(), depthB.data(), true);

        const Vec fwdBBody = s.worldToBody(s.forward(), slotB);
        const Vec rightBBody = unit(cross(s.worldToBody(s.up(), slotB), fwdBBody), {1, 0, 0});
        const Vec upBBody = cross(fwdBBody, rightBBody);

        double sumRelErr = 0.0;
        double sumRgbErr = 0.0;
        int matched = 0;
        int bigRel = 0;
        for (int y = 40; y < height - 10; ++y) {
            for (int x = 20; x < width - 20; ++x) {
                const std::uint16_t zq = depth[y * width + x];
                if (zq == 0) continue;
                const float vz = scene::depthScale / static_cast<float>(zq);
                if (vz < 6.0f || vz > 120.0f) continue;
                const float vx = (x + 0.5f - width * 0.5f) * vz / scene::focal;
                const float vy = (height * 0.5f - (y + 0.5f)) * vz / scene::focal;
                const Vec bodyP = posABody + (rightABody * vx + upABody * vy + fwdABody * vz);
                const Vec relB = bodyP - posBBody;
                const float bz = dot(relB, fwdBBody);
                if (bz < 2.0f) continue;
                const int bx = static_cast<int>(std::floor(width * 0.5f + dot(relB, rightBBody) * scene::focal / bz));
                const int by = static_cast<int>(std::floor(height * 0.5f - dot(relB, upBBody) * scene::focal / bz));
                if (bx < 2 || bx >= width - 2 || by < 2 || by >= height - 2) continue;
                const std::uint16_t zqB = depthB[by * width + bx];
                if (zqB == 0) continue;
                const float actualBz = scene::depthScale / static_cast<float>(zqB);
                const double err = std::abs(actualBz - bz);
                if (err < 8.0) {
                    const double rel = err / static_cast<double>(bz);
                    sumRelErr += rel;
                    if (rel > 0.02) ++bigRel;
                    const std::uint16_t pA = __builtin_bswap16(frame[y * width + x]);
                    const std::uint16_t pB = __builtin_bswap16(frameB[by * width + bx]);
                    const int dr = std::abs(static_cast<int>((pA >> 11) & 31) - static_cast<int>((pB >> 11) & 31)) * 8;
                    const int dg = std::abs(static_cast<int>((pA >> 5) & 63) - static_cast<int>((pB >> 5) & 63)) * 4;
                    const int db = std::abs(static_cast<int>(pA & 31) - static_cast<int>(pB & 31)) * 8;
                    sumRgbErr += (dr + dg + db) / 3.0;
                    ++matched;
                }
            }
        }
        assert(matched > 4000);
        assert(sumRelErr / matched < 0.01);
        assert(bigRel * 100 < matched * 8);
        assert(sumRgbErr / matched < 1.5);
    };

    {
        Survey probe;
        const unsigned copperIdx = requireWorldById(probe, curatedCopperId);
        const unsigned glacierIdx = requireWorldById(probe, curatedGlacierId);
        // Copper Canyon open view from primary site
        const Vec w0N = unit(probe.world(copperIdx).site);
        const Vec w0E = unit(cross(w0N, {0, 0, 1}), {1, 0, 0});
        checkStepStability(copperIdx, w0N, w0E);
        // Glacier Basin open ridge view (away from animated community mist/fauna)
        const Vec w1N = unit({-0.55f, 0.65f, 0.52f});
        const Vec w1Fwd = unit(cross(w1N, {0, 1, 0}), {1, 0, 0});
        checkStepStability(glacierIdx, w1N, w1Fwd);
        // Near +Z pole facing open terrain across the polar cube face
        const Vec poleN = unit({0.01f, 0.01f, 1.0f});
        const Vec poleFwd = unit({1.0f, 0.0f, -0.02f});
        checkStepStability(copperIdx, poleN, poleFwd);

        // High mesas and deep basins on both worlds must keep fine L8 detail underfoot
        // (zero see-through holes and tight ground-height fidelity when looking steeply down).
        for (unsigned w : {copperIdx, glacierIdx}) {
            Survey s;
            double sumErr = 0.0;
            double maxErr = 0.0;
            int checked = 0;
            const bool rocky = probe.world(w).kind == WorldKind::canyonRocky;
            const float highCut = rocky ? 28.0f : 20.0f;
            const float lowCut = rocky ? -12.0f : -10.0f;
            for (int i = 0; i < 64; ++i) {
                const float y = 1.0f - (2.0f * static_cast<float>(i) + 1.0f) / 64.0f;
                const float r = std::sqrt(std::max(0.0f, 1.0f - y * y));
                const float theta = 2.39996323f * static_cast<float>(i);
                const Vec n = unit({std::cos(theta) * r, y, std::sin(theta) * r});
                const float e = probe.terrain(n, w).elevation;
                if (e < highCut && e > lowCut) continue;
                const Vec ref = std::abs(n.z) < 0.9f ? Vec{0.0f, 0.0f, 1.0f} : Vec{1.0f, 0.0f, 0.0f};
                const Vec east = unit(cross(n, ref), {1.0f, 0.0f, 0.0f});
                const SectorPos eye = probe.surface(n, w) + n * eyeHeight;
                const Vec downFwd = unit(east * std::cos(-1.05f) + n * std::sin(-1.05f));
                assert(s.restore(makePose(probe, w, eye, downFwd)));
                view.draw(s, frame.data(), depth.data(), true);
                const std::uint16_t zq = depth[(height / 2) * width + (width / 2)];
                assert(zq > 0);
                const float vz = scene::depthScale / static_cast<float>(zq);
                const SectorPos hitWorld = s.position() + s.forward() * vz;
                const double err = std::abs(static_cast<double>(s.clearance(hitWorld, s.planet())));
                sumErr += err;
                if (err > maxErr) maxErr = err;
                ++checked;
            }
            assert(checked >= 16);
            assert(sumErr / checked < 0.12);
            assert(maxErr < 0.80);
        }

        // Steep Glacier Basin slopes along the |n.z| = 0.9 ring must match the central-difference
        // surface-normal shading oracle without tangent-basis seam flips or wide-step normal inversion.
        {
            constexpr scene::Color iceFloor{40, 111, 150};
            constexpr scene::Color iceCrest{209, 236, 239};
            constexpr scene::Color iceStrata{74, 134, 164};
            constexpr scene::Color iceShade{23, 47, 82};
            constexpr scene::Color iceFog{130, 187, 209};
            Survey probeIce;
            const unsigned iceSlot = requireWorldById(probeIce, curatedGlacierId);
            const Vec lightDir = probeIce.starLight(iceSlot);
            const float ringZ = 0.9f;
            const float ringXY = std::sqrt(1.0f - ringZ * ringZ);
            const auto& iceW = probeIce.world(iceSlot);
            const float invR = 1.0f / iceW.radius;
            double sumChErr = 0.0;
            int maxChErr = 0;
            int checked = 0;
            for (int k = 0; k < 72; ++k) {
                const float phi = static_cast<float>(k) * (6.2831853f / 72.0f);
                const Vec n = unit({ringXY * std::cos(phi), ringXY * std::sin(phi), ringZ});
                if (probeIce.landingGrade(n, iceSlot) < 0.8f) continue;
                const Vec east = unit(cross(n, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
                const SectorPos eye = probeIce.surface(n, iceSlot) + n * 4.5f;
                const Vec fwd = unit(east * std::cos(-1.35f) + n * std::sin(-1.35f));
                Survey s;
                if (!s.restore(makePose(probeIce, iceSlot, eye, fwd))) continue;
                const unsigned sw = s.planet();
                view.draw(s, frame.data(), depth.data(), true);
                const int idx = (height / 2) * width + (width / 2);
                assert(depth[idx] > 0);
                const float vz = scene::depthScale / static_cast<float>(depth[idx]);
                const SectorPos hit = s.position() + s.forward() * vz;
                const Vec hn = unit(hit - iceW.center);
                const float sunElev = dot(unit(s.hostStar(sw).center - s.position()), unit(s.position() - s.world(sw).center));
                const auto smooth01 = [](float e0, float e1, float x) {
                    const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
                    return t * t * (3.0f - 2.0f * t);
                };
                const float daylight = smooth01(-0.14f, 0.28f, sunElev);
                const float twilight = smooth01(-0.22f, 0.02f, sunElev) * (1.0f - smooth01(0.02f, 0.34f, sunElev));
                const auto samp = s.terrain(hn, sw);
                const float m0 = samp.elevation - 0.40f * samp.grain;
                const Vec ref = std::abs(hn.z) < 0.9f ? Vec{0.0f, 0.0f, 1.0f} : Vec{1.0f, 0.0f, 0.0f};
                const Vec t1 = unit(cross(hn, ref));
                const Vec t2 = cross(hn, t1);
                constexpr float refStep = 0.05f;
                const float refEps = refStep * invR;
                const float g1 = (s.terrainMacroElevation(unit(hn + t1 * refEps), sw) -
                                  s.terrainMacroElevation(unit(hn - t1 * refEps), sw)) / (2.0f * refStep);
                const float g2 = (s.terrainMacroElevation(unit(hn + t2 * refEps), sw) -
                                  s.terrainMacroElevation(unit(hn - t2 * refEps), sw)) / (2.0f * refStep);
                const Vec sn = unit(hn - t1 * g1 - t2 * g2, hn);
                const float incline = 1.0f - std::clamp(dot(sn, hn), 0.0f, 1.0f);
                const float exposed = std::clamp(incline * 2.7f, 0.0f, 1.0f);
                const float layer = m0 * 0.27f;
                const float bed = 1.0f - std::abs(2.0f * (layer - static_cast<float>(scene::floorInt(layer))) - 1.0f);
                const int material = static_cast<int>(std::clamp(samp.cover + samp.grain * 0.12f, 0.0f, 1.0f) * 256.0f);
                const auto base = scene::mix(scene::mix(iceFloor, iceCrest, material), iceStrata,
                                             static_cast<int>(exposed * bed * 210.0f));
                const int ambient = 24 + scene::roundInt(46.0f * daylight);
                const int sun = std::min(256, ambient + static_cast<int>(186.0f * daylight * std::max(0.0f, dot(sn, lightDir))));
                const auto effShade = scene::mix(scene::Color{8, 10, 18}, iceShade, 96 + scene::roundInt(160.0f * daylight));
                const auto lit = scene::mix(effShade, base, sun);
                const auto effFog = scene::mix(scene::mix(scene::Color{15, 19, 34}, iceFog, static_cast<int>(daylight * 256.0f + 0.5f)),
                                               scene::Color{154, 46, 36}, static_cast<int>(twilight * 150.0f + 0.5f));
                const float dist = magnitude(hit - s.position());
                const int haze = std::min(255, static_cast<int>(222.0f * dist / (dist + 151.0f)));
                const auto exp = scene::mix(lit, effFog, haze);
                const std::uint16_t raw = __builtin_bswap16(frame[idx]);
                const int gotR = ((raw >> 11) & 31) << 3;
                const int gotG = ((raw >> 5) & 63) << 2;
                const int gotB = (raw & 31) << 3;
                const int chErr = std::max({std::abs(exp.r - gotR), std::abs(exp.g - gotG), std::abs(exp.b - gotB)});
                sumChErr += chErr;
                if (chErr > maxChErr) maxChErr = chErr;
                ++checked;
            }
            assert(checked >= 16);
            assert(sumChErr / checked < 12.0);
            assert(maxChErr < 45);
        }
    }

    // 2. Cube edges, cube corners, and +/-Z poles must render solid foregrounds with zero seam cracks.
    const Vec seamSites[]{
        unit({1.0f, 1.0f, 0.0f}),
        unit({1.0f, 1.0f, 1.0f}),
        unit({0.0f, 0.0f, 1.0f}),
        unit({0.0f, 0.0f, -1.0f}),
    };
    const Survey seamRef;
    for (unsigned w : {requireWorldById(seamRef, curatedCopperId), requireWorldById(seamRef, curatedGlacierId)}) {
        Survey s;
        assert(w < seamRef.activeWorldCount());
        for (const Vec& n : seamSites) {
            const Vec ref = std::abs(n.z) < 0.9f ? Vec{0.0f, 0.0f, 1.0f} : Vec{1.0f, 0.0f, 0.0f};
            const Vec east = unit(cross(n, ref), {1, 0, 0});
            const Vec north = cross(east, n);
            const SectorPos eye = seamRef.surface(n, w) + n * eyeHeight;
            for (int yawIdx = 0; yawIdx < 4; ++yawIdx) {
                const float yaw = yawIdx * 1.5707963f + 0.35f;
                const Vec horiz = east * std::cos(yaw) + north * std::sin(yaw);
                for (float pitch : {-1.1f, -0.55f, -0.15f}) {
                    const Vec fwd = unit(horiz * std::cos(pitch) + n * std::sin(pitch));
                    assert(s.restore(makePose(seamRef, w, eye, fwd)));
                    view.draw(s, frame.data(), depth.data(), true);
                    const int yStart = pitch < -0.9f ? height / 3 : height - 48;
                    for (int y = yStart; y < height; ++y) {
                        const auto row = depth.begin() + y * width;
                        assert(std::all_of(row, row + width, [](auto z) { return z > 0; }));
                    }
                }
            }
        }
    }

    // 3. Reusing View across worlds and distinct seeds must invalidate TerrainCache cleanly
    // and match a fresh View bit-for-bit.
    {
        Survey w0Default(0, 0x46a4d9u), w1Default(0, 0x46a4d9u), w0Alt(0, 42u);
        const auto setupGround = [](Survey& s, unsigned w) {
            const Vec n = unit(s.world(w).site);
            const Vec e = unit(cross(n, {0, 0, 1}), {1, 0, 0});
            assert(s.restore(makePose(s, w, s.surface(n, w) + n * eyeHeight, e)));
        };
        setupGround(w0Default, requireWorldById(w0Default, curatedCopperId));
        setupGround(w1Default, requireWorldById(w1Default, curatedGlacierId));
        setupGround(w0Alt, requireWorldById(w0Alt, curatedCopperId));

        auto assertMatchesFresh = [&](const Survey& s) {
            auto fresh = std::make_unique<View>(space);
            view.draw(s, frame.data(), depth.data(), true);
            fresh->draw(s, frameB.data(), depthB.data(), true);
            assert(frame == frameB);
            assert(depth == depthB);
        };
        assertMatchesFresh(w0Default);
        assertMatchesFresh(w1Default);
        assertMatchesFresh(w0Alt);
        assertMatchesFresh(w0Default);
    }

    // 4. High-to-low aerial descent must preserve exact banded-vs-direct parity across LOD levels.
    for (BodyId wid : {curatedCopperId, curatedGlacierId}) {
        Survey dive;
        const unsigned w = requireWorldById(dive, wid);
        const Vec n = unit(dive.world(w).site);
        const Vec e = unit(cross(n, {0, 0, 1}), {1, 0, 0});
        assert(dive.restore(makePose(dive, w, dive.surface(n, w) + n * eyeHeight, e)));
        for (int i = 0; i < 60 && dive.mode() == Mode::walking; ++i) dive.step(tick, {true, 0.0f, 1.0f});
        for (int i = 0; i < 360 && dive.altitude() < 110.0f; ++i) dive.step(tick, {true, 0.0f, 0.45f});
        assert(dive.mode() == Mode::flying && dive.altitude() > 80.0f);
        bool checkedHigh = false, checkedMid = false, checkedLow = false;
        for (int i = 0; i < 360 && dive.mode() == Mode::flying; ++i) {
            const float pitch = std::asin(std::clamp(dot(dive.forward(), dive.up()), -1.0f, 1.0f));
            dive.step(tick, {true, 0.0f, std::clamp((-0.65f - pitch) * 4.0f, -1.0f, 1.0f)});
            const float alt = dive.altitude();
            const bool wantCheck =
                (!checkedHigh && alt < 105.0f && alt > 75.0f) ||
                (!checkedMid && alt < 48.0f && alt > 28.0f) ||
                (!checkedLow && alt < 16.0f && alt > 5.0f);
            if (wantCheck) {
                view.draw(dive, frame.data(), depth.data(), true);
                assert(!view.lastBandOverflowed());
                view.drawDirect(dive, frameB.data(), depthB.data());
                assert(frame == frameB);
                assert(depth == depthB);
                assert(std::count_if(depth.begin(), depth.end(), [](auto z) { return z > 0; }) > width * height / 6);
                if (alt > 75.0f) checkedHigh = true;
                else if (alt > 28.0f) checkedMid = true;
                else checkedLow = true;
            }
        }
        assert(checkedHigh && checkedMid && checkedLow);
    }
}

struct HostParallelRunner {
    std::mutex mutex;
    std::condition_variable wake;
    std::condition_variable started;
    std::condition_variable done;
    std::atomic<int> next{0};
    int count = 0;
    scene::ParallelExecutor::TaskFn fn = nullptr;
    void* job = nullptr;
    std::uint64_t generation = 0;
    bool workerReady = false;
    bool busy = false;
    bool stop = false;
    std::thread worker;

    HostParallelRunner() : worker([this] { loop(); }) {}

    ~HostParallelRunner()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        wake.notify_one();
        worker.join();
    }

    scene::ParallelExecutor executor() { return {run, this}; }

    static void run(void* ctx, int count, scene::ParallelExecutor::TaskFn fn, void* job)
    {
        auto& self = *static_cast<HostParallelRunner*>(ctx);
        {
            std::lock_guard<std::mutex> lock(self.mutex);
            self.count = count;
            self.fn = fn;
            self.job = job;
            self.next.store(0, std::memory_order_relaxed);
            self.workerReady = false;
            self.busy = true;
            ++self.generation;
        }
        self.wake.notify_one();
        {
            std::unique_lock<std::mutex> lock(self.mutex);
            self.started.wait(lock, [&] { return self.workerReady; });
        }
        for (;;) {
            const int idx = self.next.fetch_add(1, std::memory_order_relaxed);
            if (idx >= count) break;
            fn(job, idx, 0);
        }
        std::unique_lock<std::mutex> lock(self.mutex);
        self.done.wait(lock, [&] { return !self.busy; });
    }

    void loop()
    {
        std::uint64_t seen = 0;
        for (;;) {
            int localCount = 0;
            scene::ParallelExecutor::TaskFn localFn = nullptr;
            void* localJob = nullptr;
            {
                std::unique_lock<std::mutex> lock(mutex);
                wake.wait(lock, [&] { return stop || generation != seen; });
                if (stop) return;
                seen = generation;
                localCount = count;
                localFn = fn;
                localJob = job;
                workerReady = true;
            }
            started.notify_one();
            for (;;) {
                const int idx = next.fetch_add(1, std::memory_order_relaxed);
                if (idx >= localCount) break;
                localFn(localJob, idx, 1);
            }
            {
                std::lock_guard<std::mutex> lock(mutex);
                busy = false;
            }
            done.notify_one();
        }
    }
};

void checkParallelParity(SpaceMaps& space, View& serialView)
{
    HostParallelRunner runner;
    const auto exec = runner.executor();
    // Deterministic reverse-order alternating-worker executor exercises both worker slots
    // and proves strict band/strip order-independence independent of OS thread scheduling.
    const scene::ParallelExecutor reverseAltExec{
        [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
            for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
        },
        nullptr
    };

    // Small counts (0 and 1) run inline on worker 0 without invoking the helper thread.
    int inlineCalls = 0;
    exec.dispatch(0, [](void* p, int, int) { ++(*static_cast<int*>(p)); }, &inlineCalls);
    assert(inlineCalls == 0);
    exec.dispatch(1, [](void* p, int idx, int worker) {
        assert(idx == 0 && worker == 0);
        ++(*static_cast<int*>(p));
    }, &inlineCalls);
    assert(inlineCalls == 1);

    auto parallelView = std::make_unique<View>(space, exec);
    auto reverseView = std::make_unique<View>(space, reverseAltExec);
    std::vector<std::uint16_t> serialFrame(width * height), serialDepth(width * height);
    std::vector<std::uint16_t> parFrame(width * height), parDepth(width * height);
    std::vector<std::uint16_t> altFrame(width * height), altDepth(width * height);

    auto assertViewBitExact = [&](const Survey& s, bool expectAtmospheric) {
        if (!expectAtmospheric) {
            const Vec f = s.forward();
            const Vec r = unit(cross(s.up(), f), {1, 0, 0});
            const scene::Camera cam{s.position(), f, r, cross(f, r)};
            drawSpace(s, cam, space, serialFrame.data(), {}, nullptr, SpaceBakeMode::full);
        }
        serialView.draw(s, serialFrame.data(), serialDepth.data(), true);
        parallelView->draw(s, parFrame.data(), parDepth.data(), true);
        reverseView->draw(s, altFrame.data(), altDepth.data(), true);
        if (expectAtmospheric) {
            assert(!serialView.lastBandOverflowed());
            assert(!parallelView->lastBandOverflowed());
            assert(!reverseView->lastBandOverflowed());
            assert(parDepth == serialDepth);
            assert(altDepth == serialDepth);
        }
        assert(parFrame == serialFrame);
        assert(altFrame == serialFrame);
    };

    // 1. Copper Canyon open ground + close active community (shadows & flora/fauna).
    {
        Survey w0Open;
        const Vec n = unit({-0.6f, 0.5f, 0.6f});
        assert(w0Open.restore(makePose(w0Open, 0, w0Open.surface(n, 0) + n * eyeHeight,
                                       unit(cross(n, {0, 1, 0}), {1, 0, 0}))));
        assertViewBitExact(w0Open, true);
        // keepDepth = false in dual-core mode must match pixels without modifying caller depth.
        std::vector<std::uint16_t> sentinelDepth(width * height, 0xa5a5u);
        std::vector<std::uint16_t> noDepthFrame(width * height);
        parallelView->draw(w0Open, noDepthFrame.data(), sentinelDepth.data(), false);
        assert(!parallelView->lastBandOverflowed());
        assert(noDepthFrame == serialFrame);
        assert(std::all_of(sentinelDepth.begin(), sentinelDepth.end(), [](auto z) { return z == 0xa5a5u; }));

        Survey w0Comm;
        const auto& c = w0Comm.community(0, 2);
        const Vec e = unit(cross(c.normal, {0, 0, 1}), {1, 0, 0});
        const Vec cn = unit(c.normal * w0Comm.world(0).radius + e * 12.0f);
        const SectorPos p = w0Comm.surface(cn, 0) + cn * eyeHeight;
        assert(w0Comm.restore(makePose(w0Comm, 0, p, unit(commSite(w0Comm, 0, 2) + c.normal * 1.5f - p))));
        for (int i = 0; i < 100 && !w0Comm.habitatActive(); ++i) w0Comm.step(0.1f, {});
        assertViewBitExact(w0Comm, true);
    }

    // 2. Glacier Basin close community (vent mist, colonies, grazers, shadows) & steep ridge.
    {
        Survey w1Comm;
        const unsigned iceSlot = requireWorldById(w1Comm, curatedGlacierId);
        w1Comm.ensureTerrain(iceSlot);
        const auto& c = w1Comm.community(iceSlot, 3);
        const Vec e = unit(cross(c.normal, {0, 0, 1}), {1, 0, 0});
        const Vec cn = unit(c.normal * w1Comm.world(iceSlot).radius + e * 14.0f);
        const SectorPos p = w1Comm.surface(cn, iceSlot) + cn * eyeHeight;
        assert(w1Comm.restore(makePose(w1Comm, iceSlot, p, unit(commSite(w1Comm, iceSlot, 3) + c.normal * 2.5f - p))));
        for (int i = 0; i < 300 && w1Comm.habitatActive(); ++i) w1Comm.step(0.1f, {});
        assertViewBitExact(w1Comm, true);
    }

    // 3. Atmospheric ascent through partial cloud blend, full cloud, and into space.
    {
        Survey climb;
        const Vec n = unit(climb.world(0).site);
        const Vec e = unit(cross(n, {0, 0, 1}), {1, 0, 0});
        assert(climb.restore(makePose(climb, 0, climb.surface(n, 0) + n * eyeHeight, e)));
        bool checkedAtmoCloud = false, checkedSpaceCloud = false, checkedOrbit = false;
        for (int i = 0; i < 600 && !checkedOrbit; ++i) {
            climb.step(tick, {true, 0.0f, 0.85f});
            const float alt = climb.altitude();
            if (!checkedAtmoCloud && alt > 104.0f && alt < 116.0f) {
                assertViewBitExact(climb, true);
                checkedAtmoCloud = true;
            } else if (!checkedSpaceCloud && alt > 124.0f && alt < 136.0f) {
                assertViewBitExact(climb, false);
                checkedSpaceCloud = true;
            } else if (!checkedOrbit && alt > 180.0f) {
                assertViewBitExact(climb, false);
                checkedOrbit = true;
            }
        }
        assert(checkedAtmoCloud && checkedSpaceCloud && checkedOrbit);
    }

    // 4. Space scenes covering large/medium 4x4 planets across strip-misaligned pitch offsets,
    // small 2x2 planets, viewport-corner limbs, stellar coronas, nebula dust (step = 16, 8, 4),
    // and bit-exact parity between direct PSRAM and SRAM-banded native RGB565 rendering.
    {
        Survey s;
        std::vector<std::uint16_t> band0(width * scene::bandHeight);
        std::vector<std::uint16_t> band1(width * scene::bandHeight);
        std::uint16_t* const bands[2]{band0.data(), band1.data()};
        std::uint16_t* const singleBand[2]{band0.data(), nullptr};
        std::vector<std::uint16_t> bandedFrame(width * height);
        auto makeCam = [](SectorPos pos, SectorPos target) {
            const Vec fwd = unit(target - pos);
            const Vec right = unit(cross({0, 1, 0}, fwd), {1, 0, 0});
            return scene::Camera{pos, fwd, right, cross(fwd, right)};
        };
        auto planetBox = [](const scene::Camera& cam, SectorPos centerWorld, float radius) {
            const Vec c = cam.toView(centerWorld - cam.position);
            const float denom = c.z * c.z - radius * radius;
            assert(denom > 0.0f);
            auto limits = [&](float axis, float origin, int end) {
                const float tangent = radius * std::sqrt(axis * axis + denom);
                const float mid = origin + axis * c.z * scene::focal / denom;
                const float half = tangent * scene::focal / denom;
                return std::array<int, 2>{
                    static_cast<int>(std::clamp(std::floor(mid - half), 0.0f, static_cast<float>(end))),
                    static_cast<int>(std::clamp(std::ceil(mid + half), 0.0f, static_cast<float>(end)))
                };
            };
            const auto bx = limits(c.x, width * 0.5f, width);
            const auto by = limits(-c.y, height * 0.5f, height);
            return std::array<int, 4>{bx[0], by[0], bx[1], by[1]};
        };
        auto assertSpaceBitExact = [&](const scene::Camera& cam) {
            drawSpace(s, cam, space, serialFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(s, cam, space, parFrame.data(), exec);
            assert(parFrame == serialFrame);
            drawSpace(s, cam, space, altFrame.data(), reverseAltExec);
            assert(altFrame == serialFrame);
            drawSpace(s, cam, space, bandedFrame.data(), {}, bands);
            assert(bandedFrame == serialFrame);
            drawSpace(s, cam, space, bandedFrame.data(), exec, bands);
            assert(bandedFrame == serialFrame);
            drawSpace(s, cam, space, bandedFrame.data(), reverseAltExec, bands);
            assert(bandedFrame == serialFrame);
        };

        // Large orbit planet (4x4 path) swept vertically so unclipped box.top spans all 4 mod-4 alignments.
        const SectorPos p0 = s.world(0).center;
        const float r0 = s.world(0).radius;
        unsigned seenLargeMod4 = 0;
        for (int tilt = -6; tilt <= 6; ++tilt) {
            const SectorPos pos = p0 + Vec{0.0f, 0.0f, -(r0 + 470.0f)};
            const SectorPos aim = p0 + Vec{12.0f, static_cast<float>(tilt) * 5.0f, 0.0f};
            const auto cam = makeCam(pos, aim);
            const auto b = planetBox(cam, p0, r0 * 1.029f);
            assert(b[2] - b[0] >= 160 && b[3] - b[1] >= 120);
            assert(b[1] > 0 && b[3] < height);
            seenLargeMod4 |= 1u << (b[1] & 3);
            assertSpaceBitExact(cam);
        }
        assert(seenLargeMod4 == 0x0fu);
        // Full-frame close-orbit planet clipping top/bottom viewport edges + single-band parallel fallback.
        const auto closeCam = makeCam(p0 + Vec{0.0f, 0.0f, -(r0 + 210.0f)}, p0 + Vec{12.0f, 8.0f, 0.0f});
        assertSpaceBitExact(closeCam);
        drawSpace(s, closeCam, space, bandedFrame.data(), exec, singleBand);
        assert(bandedFrame == serialFrame);
        // Viewport-corner planet limb exercising oblique ray-gradient edge margins.
        assertSpaceBitExact(makeCam(p0 + Vec{0.0f, 0.0f, -(r0 + 470.0f)}, p0 + Vec{240.0f, 180.0f, 0.0f}));

        // Medium planet (>= 64x64 4x4 path) spanning all 4 mod-4 box.top alignments.
        const unsigned glacierSlot = requireWorldById(s, curatedGlacierId);
        const SectorPos p1 = s.world(glacierSlot).center;
        const float r1 = s.world(glacierSlot).radius;
        const auto& star0 = s.star(0);
        const auto& star1 = s.star(1);
        unsigned seenMedMod4 = 0;
        for (int tilt = -4; tilt <= 4; ++tilt) {
            const auto cam = makeCam(p1 + Vec{0.0f, 15.0f, -(r1 + 1150.0f)},
                                     p1 + Vec{0.0f, 3.0f + static_cast<float>(tilt) * 11.0f, 0.0f});
            const auto b = planetBox(cam, p1, r1 * 1.020f);
            assert(b[2] - b[0] >= 64 && b[2] - b[0] < 160 && b[3] - b[1] >= 64 && b[3] - b[1] < 120);
            assert(b[1] > 0 && b[3] < height);
            seenMedMod4 |= 1u << (b[1] & 3);
            assertSpaceBitExact(cam);
        }
        assert(seenMedMod4 == 0x0fu);

        // Small distant planet (< 64x64 2x2 path) spanning both even and odd box.top alignments.
        unsigned seenSmallMod2 = 0;
        for (int tilt = 0; tilt < 4; ++tilt) {
            const auto cam = makeCam(p1 + Vec{0.0f, 15.0f, -(r1 + 2400.0f)},
                                     p1 + Vec{0.0f, 3.0f + static_cast<float>(tilt) * 16.0f, 0.0f});
            const auto b = planetBox(cam, p1, r1 * 1.020f);
            assert(b[2] - b[0] > 0 && b[2] - b[0] < 64 && b[3] - b[1] > 0 && b[3] - b[1] < 64);
            assert(b[1] > 0 && b[3] < height);
            seenSmallMod2 |= 1u << (b[1] & 1);
            assertSpaceBitExact(cam);
        }
        assert(seenSmallMod2 == 0x03u);

        // 3D star views across all rendering regimes: distant (<64x64), orbital medium, full-screen close-up,
        // limb-straddling with center behind projection plane (v.z == 0), and looking away inside the corona.
        assertSpaceBitExact(makeCam(p0 + Vec{0.0f, 0.0f, -600.0f}, star1.center));
        assertSpaceBitExact(makeCam(p0 + Vec{0.0f, 0.0f, -600.0f}, star0.center));
        assertSpaceBitExact(makeCam(star0.center + Vec{0.0f, 120.0f, -(star0.exclusionRadius + 40.0f)},
                                    star0.center));
        assertSpaceBitExact(makeCam(star0.center + Vec{0.0f, 240.0f, -(star0.radius * 2.4f)},
                                    star0.center + Vec{0.0f, -star0.radius * 0.7f, 0.0f}));
        assertSpaceBitExact(scene::Camera{star0.center - Vec{star0.radius * 1.55f, 0.0f, 0.0f},
                                          {0, 0, 1}, {1, 0, 0}, {0, 1, 0}});
        assertSpaceBitExact(scene::Camera{star0.center + Vec{star0.exclusionRadius + 30.0f, 0.0f, 0.0f},
                                          {0.4f, 0.0f, 0.9165151f}, {0.9165151f, 0.0f, -0.4f}, {0, 1, 0}});

        // Nebula dust cloud across all three ray-step tiers (16, 8, 4) and sphere-tangent edge.
        const SectorPos dust = s.dust();
        const auto dustInsideCam = makeCam(dust + Vec{20.0f, -15.0f, -dustRadius * 0.35f}, p1);
        assertSpaceBitExact(dustInsideCam);                                                  // step = 16 (inside)
        assertSpaceBitExact(makeCam(dust + Vec{-40.0f, 30.0f, -dustRadius * 1.70f}, dust)); // step = 8 (approach)
        assertSpaceBitExact(makeCam(dust + Vec{50.0f, -25.0f, -dustRadius * 3.50f}, dust)); // step = 4 (distant)
        const float justPastDust = std::nextafter(dustRadius, dustRadius + 1.0f);
        assertSpaceBitExact(scene::Camera{dust - Vec{dustRadius * 1.97f, 0.0f, justPastDust},
                                          {0, 0, 1}, {1, 0, 0}, {0, 1, 0}});
        // Exercise 2-byte-aligned (non-4-byte-aligned) destination fallback paths in starfield, dust, and band flush.
        std::vector<std::uint16_t> unalignedBuf(width * height + 1, 0);
        drawSpace(s, dustInsideCam, space, serialFrame.data());
        drawSpace(s, dustInsideCam, space, unalignedBuf.data() + 1);
        assert(std::equal(serialFrame.begin(), serialFrame.end(), unalignedBuf.begin() + 1));
        drawSpace(s, dustInsideCam, space, unalignedBuf.data() + 1, exec, bands);
        assert(std::equal(serialFrame.begin(), serialFrame.end(), unalignedBuf.begin() + 1));
    }
}

void checkFpsMeter()
{
    FpsMeter meter;
    assert(!meter.hasSample() && meter.tenths() == 0);

    // First presented frame anchors the window without emitting a boot-time spike.
    std::int64_t t = 1000000;
    assert(!meter.recordFrame(t));
    assert(!meter.hasSample());

    // Steady ~24.3 FPS (13 frames * 41,152 us = 534,976 us -> 24.300... -> 24.3 FPS).
    for (int i = 0; i < 12; ++i) {
        t += 41152;
        assert(!meter.recordFrame(t));
    }
    t += 41152;
    assert(meter.recordFrame(t));
    assert(meter.hasSample() && meter.tenths() == 243);
    char text[16]{};
    const int n1 = meter.format(text, sizeof(text));
    assert(n1 == 8 && std::strcmp(text, "24.3 FPS") == 0);

    // Unchanged cadence suppresses redundant display updates.
    for (int i = 0; i < 13; ++i) {
        t += 41152;
        assert(!meter.recordFrame(t));
    }
    assert(meter.tenths() == 243);

    // Exact 25.0 FPS change triggers one update, then suppresses repeats.
    for (int i = 0; i < 12; ++i) {
        t += 40000;
        assert(!meter.recordFrame(t));
    }
    t += 40000;
    assert(meter.recordFrame(t));
    assert(meter.tenths() == 250);
    assert(meter.format(text, sizeof(text)) == 8 && std::strcmp(text, "25.0 FPS") == 0);
    for (int i = 0; i < 13; ++i) {
        t += 40000;
        assert(!meter.recordFrame(t));
    }

    // Half-tenth rounding boundaries and slow/stalled cadences.
    t += 2000000; // 1 frame in 2.0 s -> 0.5 FPS
    assert(meter.recordFrame(t));
    assert(meter.tenths() == 5);
    assert(meter.format(text, sizeof(text)) == 7 && std::strcmp(text, "0.5 FPS") == 0);

    t += 20000000; // 1 frame in 20.0 s -> 0.05 FPS rounds up to 0.1 FPS
    assert(meter.recordFrame(t));
    assert(meter.tenths() == 1);
    assert(meter.format(text, sizeof(text)) == 7 && std::strcmp(text, "0.1 FPS") == 0);

    t += 20000001; // 1 frame in >20.0 s -> <0.05 FPS rounds down to 0.0 FPS
    assert(meter.recordFrame(t));
    assert(meter.tenths() == 0);
    assert(meter.format(text, sizeof(text)) == 7 && std::strcmp(text, "0.0 FPS") == 0);

    // Non-monotonic timestamp re-anchors cleanly without emitting stale counts.
    t += 200000;
    assert(!meter.recordFrame(t));
    t -= 500000;
    assert(!meter.recordFrame(t));
    t += 400000; // Only 400 ms since re-anchor (< 500 ms window)
    assert(!meter.recordFrame(t));
    t += 100000; // 2 frames in 500 ms -> 4.0 FPS
    assert(meter.recordFrame(t));
    assert(meter.tenths() == 40);
    assert(meter.format(text, sizeof(text)) == 7 && std::strcmp(text, "4.0 FPS") == 0);

    // High-rate clamping fits in 999.9 FPS and suppresses repeat clamped windows.
    for (int i = 0; i < 999; ++i) assert(!meter.recordFrame(t));
    t += 500000;
    assert(meter.recordFrame(t));
    assert(meter.tenths() == FpsMeter::maxTenths);
    assert(meter.format(text, sizeof(text)) == 9 && std::strcmp(text, "999.9 FPS") == 0);
    for (int i = 0; i < 999; ++i) assert(!meter.recordFrame(t));
    t += 500000;
    assert(!meter.recordFrame(t));

    // Non-positive window falls back to defaultWindowUs, and full int64_t range avoids overflow UB.
    FpsMeter fallback(0);
    assert(!fallback.recordFrame(std::numeric_limits<std::int64_t>::min()));
    assert(fallback.recordFrame(std::numeric_limits<std::int64_t>::max()));
    assert(fallback.hasSample() && fallback.tenths() == 0);

    FpsMeter negFallback(-10);
    assert(!negFallback.recordFrame(0));
    assert(!negFallback.recordFrame(FpsMeter::defaultWindowUs - 1));
    assert(negFallback.recordFrame(FpsMeter::defaultWindowUs));
    assert(negFallback.tenths() == 40); // 2 frames / 0.5 s = 4.0 FPS
}

int pixelLuma(std::uint16_t swapped)
{
    const std::uint16_t raw = __builtin_bswap16(swapped);
    const int r = ((raw >> 11) & 31) << 3;
    const int g = ((raw >> 5) & 63) << 2;
    const int b = (raw & 31) << 3;
    return (r * 77 + g * 150 + b * 29) >> 8;
}

void checkRealisticStars(SpaceMaps& space, View& view,
                         std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    // 1. Scale, parallax, coordinate precision, and non-overlapping layout across multiple seeds.
    constexpr std::uint32_t testSeeds[]{0x46a4d9u, 42u, 0x1234567u};
    for (std::uint32_t seed : testSeeds) {
        Survey s(0, seed);
        assert(s.activeStarCount() >= 2u && s.activeWorldCount() >= 3u);
        assert(s.star(0).radius > s.star(1).radius);
        const unsigned copperIdx = requireWorldById(s, curatedCopperId);
        const unsigned ringedIdx = requireWorldById(s, curatedRingedId);
        const unsigned glacierIdx = requireWorldById(s, curatedGlacierId);
        assert(dot(s.starLight(copperIdx), s.starLight(glacierIdx)) < 0.85f);
        assert(dot(s.starLight(copperIdx), s.starLight(ringedIdx)) < 0.85f);
        assert(s.hasDust());
        for (unsigned i = 0; i < s.activeWorldCount(); ++i) {
            const auto& w = s.world(i);
            const auto& st = s.hostStar(i);
            const bool landable = isLandableWorld(w.kind);
            assert(st.radius > (landable ? 2.0f : 1.5f) * w.radius);
            assert(st.exclusionRadius > st.radius * 1.35f);
            const float distToHost = magnitude(st.center - w.center);
            const float parallaxRad = std::asin(w.radius / distToHost);
            assert(parallaxRad < (landable ? 0.035f : 0.045f));
            // Keep all sector-local coordinates in [-16,384, +16,384) m so 32-bit float ULP stays <= 1 mm.
            assert(w.center.local.x >= -halfSector && w.center.local.x < halfSector);
            assert(w.center.local.y >= -halfSector && w.center.local.y < halfSector);
            assert(w.center.local.z >= -halfSector && w.center.local.z < halfSector);
            assert(st.center.local.x >= -halfSector && st.center.local.x < halfSector);
            assert(st.center.local.y >= -halfSector && st.center.local.y < halfSector);
            assert(st.center.local.z >= -halfSector && st.center.local.z < halfSector);
            // Dust cloud must not overlap any planet or star corona.
            const float bodyExtent = std::max(w.radius, w.ringOuterRadius);
            assert(magnitude(s.dust() - w.center) > dustRadius + bodyExtent + 1000.0f);
            assert(magnitude(s.dust() - st.center) > dustRadius + st.radius * 3.2f + 1000.0f);
        }
        assert(magnitude(s.star(0).center - s.star(1).center) > (s.star(0).radius + s.star(1).radius) * 4.0f);
        assert(magnitude(s.world(copperIdx).center - s.world(glacierIdx).center) > 25000.0f);
        assert(magnitude(s.world(copperIdx).center - s.world(ringedIdx).center) > 10000.0f);
        assert(magnitude(s.world(ringedIdx).center - s.world(glacierIdx).center) > 10000.0f);
    }

    // 2. Smooth proximity deceleration, coronal thermal exclusion, and tangential skimming.
    {
        const Survey ref;
        Survey game;
        takeOff(game);
        for (unsigned si = 0; si < 2u; ++si) {
            const Star st = ref.star(si);
            const SectorPos approachTarget = st.center + Vec{0.0f, 0.0f, -(st.exclusionRadius + st.radius * 0.30f)};
            flyToward(game, approachTarget, 2400, 100.0f);
            const int activeIdx = findStarById(game, st.id);
            assert(activeIdx >= 0);
            const unsigned curSi = static_cast<unsigned>(activeIdx);
            assert(game.nearestStar() == curSi);
            assert(game.nearStarExclusion(curSi));

            // Thrust straight into the star: must smoothly slow and never penetrate exclusionRadius.
            float minClear = game.starClearance(game.position(), curSi);
            for (int i = 0; i < 240; ++i) {
                game.step(tick, toward(game, st.center, true));
                const int idx = findStarById(game, st.id);
                assert(idx >= 0);
                const float clear = game.starClearance(game.position(), static_cast<unsigned>(idx));
                minClear = std::min(minClear, clear);
                assert(clear >= 0.0f);
            }
            assert(minClear < 10.0f);
            assert(game.speed() < 140.0f);

            // Tangential skimming along the exclusion boundary must slide smoothly without sticking or entering.
            const SectorPos startPos = game.position();
            const Vec radialOut = unit(startPos - st.center);
            const Vec tangentDir = unit(cross(up, radialOut), {1, 0, 0});
            for (int i = 0; i < 120; ++i) {
                const Vec curRadial = unit(game.position() - st.center);
                const Vec curTangent = unit(cross(up, curRadial), tangentDir);
                // Aim slightly inward + strongly tangential so the ship rides the exclusion shell.
                const SectorPos aimPoint = game.position() + (curTangent * 400.0f - curRadial * 80.0f);
                game.step(tick, toward(game, aimPoint, true));
                const int idx = findStarById(game, st.id);
                assert(idx >= 0);
                assert(game.starClearance(game.position(), static_cast<unsigned>(idx)) >= 0.0f);
            }
            assert(magnitude(game.position() - startPos) > 250.0f);

            // Swept-segment exclusion under maxStep (0.10 s) grazing chords and slow frames (0.25 s):
            // endpoints must stay outside exclusionRadius and chord midpoints stay within curved-shell sagitta.
            const SectorPos grazeStart = game.position();
            for (int i = 0; i < 40; ++i) {
                const SectorPos prevPos = game.position();
                const Vec curRadial = unit(prevPos - st.center);
                const Vec curTangent = unit(cross(up, curRadial), tangentDir);
                // Shallow inward chord at ~110 m/s over dt = 0.10 s exercises the swept-segment check.
                const SectorPos aimPoint = prevPos + (curTangent * 400.0f - curRadial * 2.5f);
                game.step(0.10f, toward(game, aimPoint, true));
                const int idx = findStarById(game, st.id);
                assert(idx >= 0);
                assert(game.starClearance(game.position(), static_cast<unsigned>(idx)) >= 0.0f);
                const SectorPos midPos = prevPos + (game.position() - prevPos) * 0.5f;
                assert(magnitude(midPos - st.center) >= st.exclusionRadius - 0.05f);
            }
            assert(magnitude(game.position() - grazeStart) > 150.0f);
            for (int i = 0; i < 12; ++i) {
                const SectorPos prevPos = game.position();
                game.step(0.25f, toward(game, st.center, true));
                const int idx = findStarById(game, st.id);
                assert(idx >= 0);
                assert(game.starClearance(game.position(), static_cast<unsigned>(idx)) >= 0.0f);
                const float chord = magnitude(game.position() - prevPos);
                const float sagitta = (chord * chord) / (8.0f * st.exclusionRadius);
                const SectorPos midPos = prevPos + (game.position() - prevPos) * 0.5f;
                assert(magnitude(midPos - st.center) >= st.exclusionRadius - sagitta - 0.01f);
            }
        }
    }

    // 3. 3D star visual physics: unclamped growth, Eddington limb darkening, 3D rotation,
    //    near-plane limb continuity, and C0 smooth corona across d == 0.
    {
        Survey game;
        const auto& st0 = game.star(0);
        const auto background = scene::pixel({3, 5, 13});
        const auto makeCam = [](SectorPos pos, SectorPos target) {
            const Vec fwd = unit(target - pos);
            const Vec right = unit(cross(up, fwd), {1, 0, 0});
            return scene::Camera{pos, fwd, right, cross(fwd, right)};
        };
        const auto countLit = [&](const std::vector<std::uint16_t>& buf) {
            int count = 0;
            for (auto px : buf) {
                if (px != background && pixelLuma(px) > 24) ++count;
            }
            return count;
        };

        // Unclamped growth with approach: orbit -> intermediate -> exclusion boundary fills viewport.
        drawSpace(game, makeCam(game.world(0).center, st0.center), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const int orbitLit = countLit(frame);
        drawSpace(game, makeCam(st0.center - Vec{0, 0, 4200.0f}, st0.center), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const int midLit = countLit(frame);
        drawSpace(game, makeCam(st0.center - Vec{0, 0, st0.exclusionRadius + 20.0f}, st0.center), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const int closeLit = countLit(frame);
        assert(orbitLit > 400);
        assert(midLit > orbitLit * 5);
        assert(closeLit > width * height * 8 / 10);

        // Eddington limb darkening: central photosphere averages brighter than limb, limb brighter than outer corona.
        const auto limbCam = makeCam(st0.center - Vec{0, 0, 3000.0f}, st0.center);
        drawSpace(game, limbCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        double centerSum = 0.0, limbSum = 0.0, coronaSum = 0.0;
        int centerN = 0, limbN = 0, coronaN = 0;
        // At 3000 m, R=1020 m -> apparent radius ~= 210 * 1020 / sqrt(3000^2 - 1020^2) ~= 75.8 px.
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const int dx = x - width / 2;
                const int dy = y - height / 2;
                const int r2 = dx * dx + dy * dy;
                const int luma = pixelLuma(frame[y * width + x]);
                if (r2 <= 14 * 14) { centerSum += luma; ++centerN; }
                else if (r2 >= 67 * 67 && r2 <= 73 * 73) { limbSum += luma; ++limbN; }
                else if (r2 >= 96 * 96 && r2 <= 112 * 112) { coronaSum += luma; ++coronaN; }
            }
        }
        assert(centerN > 100 && limbN > 100 && coronaN > 100);
        const double centerAvg = centerSum / centerN;
        const double limbAvg = limbSum / limbN;
        const double coronaAvg = coronaSum / coronaN;
        assert(centerAvg > limbAvg + 25.0);
        assert(limbAvg > coronaAvg + 40.0);
        assert(coronaAvg > 14.0);

        // Deterministic 3D stellar rotation over game.time().
        const auto t0Frame = frame;
        drawSpace(game, limbCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        assert(frame == t0Frame);
        Survey rotated = game;
        for (int i = 0; i < 48; ++i) rotated.step(0.25f, {}); // +12 s -> ~31 deg spin
        drawSpace(rotated, limbCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        assert(frame != t0Frame);

        // Seamless border-inclusive octahedral mapping across the -Z hemisphere fold (normal.x == 0, normal.y == 0):
        // close-up photosphere pixels across the central vertical/horizontal meridians must have no step seam.
        {
            const auto seamCam = makeCam(st0.center - Vec{0, 0, st0.exclusionRadius + 20.0f}, st0.center);
            drawSpace(game, seamCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
            int maxVertSeam = 0, maxHorizSeam = 0;
            for (int y = height / 4; y < height * 3 / 4; ++y) {
                const int d = std::abs(pixelLuma(frame[y * width + (width / 2 - 1)]) -
                                       pixelLuma(frame[y * width + (width / 2)]));
                maxVertSeam = std::max(maxVertSeam, d);
            }
            for (int x = width / 4; x < width * 3 / 4; ++x) {
                const int d = std::abs(pixelLuma(frame[(height / 2 - 1) * width + x]) -
                                       pixelLuma(frame[(height / 2) * width + x]));
                maxHorizSeam = std::max(maxHorizSeam, d);
            }
            assert(maxVertSeam < 12 && maxHorizSeam < 12);
        }

        // No near-plane single-point pop-out when star center crosses v.z == 0 while limb remains in view.
        const scene::Camera limbEdgeCam{st0.center - Vec{st0.radius * 1.55f, 0.0f, 0.0f},
                                        {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
        assert(limbEdgeCam.project(st0.center).depth <= 0);
        drawSpace(game, limbEdgeCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        assert(countLit(frame) > 5000);

        // C0-smooth volumetric 3D corona across d == 0 when inside the outer corona shell.
        const SectorPos insideCoronaPos = st0.center + Vec{st0.exclusionRadius + 40.0f, 0.0f, 0.0f};
        auto coronaCenterLuma = [&](float cosToward) {
            const float sinToward = std::sqrt(std::max(0.0f, 1.0f - cosToward * cosToward));
            // radial toward star is -X; forward = {-cosToward, 0, sinToward}.
            const Vec fwd{-cosToward, 0.0f, sinToward};
            const Vec right = unit(cross(up, fwd), {1, 0, 0});
            const scene::Camera cam{insideCoronaPos, fwd, right, cross(fwd, right)};
            drawSpace(game, cam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
            return pixelLuma(frame[(height / 2) * width + (width / 2)]);
        };
        const int lNeg = coronaCenterLuma(-0.02f);
        const int lZero = coronaCenterLuma(0.0f);
        const int lPos = coronaCenterLuma(0.02f);
        assert(lZero > 16);
        assert(std::abs(lPos - lZero) <= 12);
        assert(std::abs(lZero - lNeg) <= 12);
    }

    // 4. Zero-jump space <-> atmosphere solar continuity and direct/banded parity on both worlds.
    const Survey refSky;
    for (unsigned w : {requireWorldById(refSky, curatedCopperId), requireWorldById(refSky, curatedGlacierId)}) {
        Survey skyProbe;
        assert(w < refSky.activeWorldCount());
        const auto& world = refSky.world(w);
        const auto& hostStar = refSky.hostStar(w);
        const bool yellowHost = (hostStar.kind == StarKind::yellowG);
        const Vec sunDir = unit(hostStar.center - world.center);
        const Vec sideAxis = unit(cross(sunDir, {0, 1, 0}), {1, 0, 0});
        // Pick a dayside launch point (~38 deg from subsolar) so the sun sits high in clear sky.
        const Vec groundN = unit(sunDir * 0.78f + sideAxis * 0.62f);
        const Vec groundFwd = unit(cross(sideAxis, groundN), {0, 0, 1});
        const SectorPos groundPos = refSky.surface(groundN, w) + groundN * eyeHeight;
        assert(skyProbe.restore(makePose(refSky, w, groundPos, groundFwd)));
        // Lift off into clear upper atmosphere; stop thrust near ~66 m so braking settles below cloud cover (< 99 m).
        for (int i = 0; i < 400 && skyProbe.altitude() < 66.0f; ++i) {
            skyProbe.step(tick, {true, 0.0f, 1.0f});
        }
        assert(skyProbe.mode() == Mode::flying);
        // Brake to a hover and aim ~12 deg off the star so the sun projects off-center in the sky.
        const Vec toStar = unit(hostStar.center - skyProbe.position());
        const Vec offsetAxis = unit(cross(toStar, skyProbe.up()), sideAxis);
        const Vec lookDir = unit(toStar * std::cos(0.21f) + offsetAxis * std::sin(0.21f));
        for (int i = 0; i < 160; ++i) {
            skyProbe.step(tick, toward(skyProbe, skyProbe.position() + lookDir * 500.0f, false));
        }
        assert(skyProbe.altitude() > 60.0f && skyProbe.altitude() < 99.0f);

        view.draw(skyProbe, frame.data(), depth.data(), true);
        std::vector<std::uint16_t> directFrame(width * height), directDepth(width * height);
        view.drawDirect(skyProbe, directFrame.data(), directDepth.data());
        assert(frame == directFrame);

        const Vec pf = skyProbe.forward();
        const Vec pr = unit(cross(skyProbe.up(), pf), {1, 0, 0});
        const scene::Camera sameCam{skyProbe.position(), pf, pr, cross(pf, pr)};
        std::vector<std::uint16_t> spaceFrame(width * height);
        drawSpace(skyProbe, sameCam, space, spaceFrame.data(), {}, nullptr, SpaceBakeMode::full);

        // Compute solar photosphere centroid & apparent radius over sky pixels (depth == 0, excluding reticle)
        // within +/-40 px of the star's projected center so unrelated distant/background stars elsewhere in the
        // viewport do not skew the space-frame solar disc measurement.
        const Vec sunV = sameCam.toView(hostStar.center - sameCam.position);
        const double geomX = width * 0.5 + (sunV.x / sunV.z) * scene::focal - 0.5;
        const double geomY = height * 0.5 - (sunV.y / sunV.z) * scene::focal - 0.5;
        auto solarDiscStats = [&](const std::vector<std::uint16_t>& buf) {
            double sx = 0.0, sy = 0.0;
            int n = 0;
            const int yMin = std::max(0, static_cast<int>(std::floor(geomY)) - 40);
            const int yMax = std::min(height, static_cast<int>(std::ceil(geomY)) + 41);
            const int xMin = std::max(0, static_cast<int>(std::floor(geomX)) - 40);
            const int xMax = std::min(width, static_cast<int>(std::ceil(geomX)) + 41);
            for (int y = yMin; y < yMax; ++y) {
                for (int x = xMin; x < xMax; ++x) {
                    if (depth[y * width + x] != 0) continue;
                    if (std::abs(x - width / 2) <= 7 && std::abs(y - height / 2) <= 7) continue;
                    const std::uint16_t raw = __builtin_bswap16(buf[y * width + x]);
                    const int r = ((raw >> 11) & 31) << 3;
                    const int g = ((raw >> 5) & 63) << 2;
                    const int b = (raw & 31) << 3;
                    const bool isDisc = yellowHost ? (r >= 240 && g >= 152 && (r - b) >= 40)
                                                   : (r >= 192 && (r - b) >= 112);
                    if (isDisc) {
                        sx += x;
                        sy += y;
                        ++n;
                    }
                }
            }
            return std::array<double, 3>{n > 0 ? sx / n : -1.0, n > 0 ? sy / n : -1.0, static_cast<double>(n)};
        };
        const auto atmoC = solarDiscStats(frame);
        const auto spaceC = solarDiscStats(spaceFrame);
        assert(atmoC[2] > 300.0 && spaceC[2] > 300.0);
        assert(std::abs(atmoC[0] - geomX) < 1.0 && std::abs(atmoC[1] - geomY) < 1.0);
        assert(std::abs(atmoC[0] - spaceC[0]) < 1.0);
        assert(std::abs(atmoC[1] - spaceC[1]) < 1.0);
        const double rAtmo = std::sqrt(atmoC[2] / 3.14159265);
        const double rSpace = std::sqrt(spaceC[2] / 3.14159265);
        assert(std::abs(rAtmo - rSpace) < 2.0);

        // Foreground terrain ridges at the terminator must clip atmosphereSunBand cleanly (depth > 0 untouched)
        // while keeping unoccluded sky disc pixels visible and banded == direct bit-identical.
        const Vec upAxis = cross(sunDir, sideAxis);
        bool foundPartialEclipse = false;
        for (int az = 0; az < 36 && !foundPartialEclipse; ++az) {
            const float phi = static_cast<float>(az) * (6.2831853f / 36.0f);
            const Vec ringDir = sideAxis * std::cos(phi) + upAxis * std::sin(phi);
            for (float elev : {-0.02f, 0.0f, 0.02f, 0.04f, 0.06f}) {
                const Vec occN = unit(ringDir + sunDir * elev);
                const SectorPos occPos = refSky.surface(occN, w) + occN * eyeHeight;
                const Vec occLook = unit(hostStar.center - occPos);
                Survey occProbe;
                if (!occProbe.restore(makePose(refSky, w, occPos, occLook))) continue;
                view.draw(occProbe, frame.data(), depth.data(), true);
                assert(!view.lastBandOverflowed());
                const Vec of = occProbe.forward();
                const Vec oright = unit(cross(occProbe.up(), of), {1, 0, 0});
                const scene::Camera occCam{occProbe.position(), of, oright, cross(of, oright)};
                const Vec sunView = occCam.toView(hostStar.center - occCam.position);
                const float distSq = dot(sunView, sunView);
                const float photoR = hostStar.radius;
                const float photoTerm = photoR * photoR - distSq;
                const auto discBox = scene::sphereBounds(sunView, photoR);
                int occludedDiscPx = 0, skyDiscPx = 0, leakedTerrainPx = 0, missingSkyCorePx = 0;
                for (int y = discBox.top; y < discBox.bottom; ++y) {
                    for (int x = discBox.left; x < discBox.right; ++x) {
                        const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                        const float q = dot(ray, ray);
                        const float d = dot(ray, sunView);
                        const float body = d * d + photoTerm * q;
                        if (d <= 0.0f || body < 0.0f) continue;
                        const std::uint16_t raw = __builtin_bswap16(frame[y * width + x]);
                        const int r = ((raw >> 11) & 31) << 3;
                        const int g = ((raw >> 5) & 63) << 2;
                        const int b = (raw & 31) << 3;
                        const bool isWarmSun = yellowHost ? (r >= 224 && g >= 112 && (r - b) >= 40)
                                                          : (r >= 176 && (r - b) >= 96);
                        if (depth[y * width + x] != 0) {
                            ++occludedDiscPx;
                            if (isWarmSun) ++leakedTerrainPx;
                        } else {
                            ++skyDiscPx;
                            const float mu = std::sqrt(body) / (photoR * std::sqrt(q));
                            if (mu > 0.35f && !isWarmSun) ++missingSkyCorePx;
                        }
                    }
                }
                if (occludedDiscPx >= 30 && skyDiscPx >= 30) {
                    assert(leakedTerrainPx == 0);
                    assert(missingSkyCorePx == 0);
                    view.drawDirect(occProbe, directFrame.data(), directDepth.data());
                    assert(frame == directFrame);
                    assert(depth == directDepth);
                    foundPartialEclipse = true;
                    break;
                }
            }
        }
        assert(foundPartialEclipse);
    }
}

void checkArchetypeDecoupling(SpaceMaps& space, View& view,
                              std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    // 1. Default curated starting baseline metadata and host-star bindings (all body types present).
    Survey def;
    assert(def.activeWorldCount() >= 3u);
    assert(def.activeStarCount() >= 2u);
    assert(def.hasDust());
    assert(def.star(0).kind == StarKind::yellowG);
    assert(def.star(1).kind == StarKind::redM);
    assert(def.star(0).id != def.star(1).id);
    const unsigned copperSlot = requireWorldById(def, curatedCopperId);
    const unsigned ringedSlot = requireWorldById(def, curatedRingedId);
    const unsigned glacierSlot = requireWorldById(def, curatedGlacierId);
    assert(copperSlot == 0u && ringedSlot == 1u && glacierSlot == 2u);
    assert(def.world(copperSlot).kind == WorldKind::canyonRocky);
    assert(def.world(copperSlot).hostStar == 0u);
    assert(def.world(ringedSlot).kind == WorldKind::gasGiant);
    assert(hasWorldRings(def.world(ringedSlot)));
    assert(def.world(ringedSlot).hostStar == 0u);
    assert(def.world(glacierSlot).kind == WorldKind::geothermalIce);
    assert(def.world(glacierSlot).hostStar == 1u);
    assert(def.world(copperSlot).id != def.world(ringedSlot).id);
    assert(def.world(copperSlot).id != def.world(glacierSlot).id);
    assert(def.world(ringedSlot).id != def.world(glacierSlot).id);
    assert(def.hostStar(copperSlot).id == def.star(0).id);
    assert(def.hostStar(ringedSlot).id == def.star(0).id);
    assert(def.hostStar(glacierSlot).id == def.star(1).id);
    def.ensureTerrain(copperSlot);
    def.ensureTerrain(glacierSlot);

    // 2. Swapped-slot bit-exact parity: swapping both world slots and star slots must produce
    // bit-identical terrain, communities, lighting, orbital space frames, and atmospheric frames.
    auto makeStarSpec = [](const Star& s) -> StarSpec {
        return {s.name, s.kind, s.id, s.center, s.radius, s.exclusionRadius, s.rotationRate, s.seed};
    };
    auto makeWorldSpec = [](const World& w, unsigned hostStar) -> WorldSpec {
        return {w.name, w.star, w.habitat, w.behavior, w.kind, w.id, hostStar,
                w.center, w.radius, w.seed, w.phase, w.habitatNormal, w.channelBearing};
    };
    const StarSpec baseStars[2]{makeStarSpec(def.star(0)), makeStarSpec(def.star(1))};
    const WorldSpec baseWorlds[2]{makeWorldSpec(def.world(copperSlot), 0u), makeWorldSpec(def.world(glacierSlot), 1u)};
    Survey baseFixed(baseStars, 2u, baseWorlds, 2u, def.dust(), def.dustSeed());
    const StarSpec swappedStars[2]{makeStarSpec(def.star(1)), makeStarSpec(def.star(0))};
    const WorldSpec swappedWorlds[2]{makeWorldSpec(def.world(glacierSlot), 0u), makeWorldSpec(def.world(copperSlot), 1u)};
    Survey swapped(swappedStars, 2u, swappedWorlds, 2u, def.dust(), def.dustSeed());
    assert(baseFixed.activeWorldCount() == 2u && baseFixed.activeStarCount() == 2u);
    assert(swapped.activeWorldCount() == 2u && swapped.activeStarCount() == 2u);
    assert(swapped.hostStar(0).id == def.star(1).id);
    assert(swapped.hostStar(1).id == def.star(0).id);
    baseFixed.ensureTerrain(0);
    baseFixed.ensureTerrain(1);
    swapped.ensureTerrain(0);
    swapped.ensureTerrain(1);

    auto sameVec = [](Vec a, Vec b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
    const unsigned defLandableSlots[2]{copperSlot, glacierSlot};
    for (unsigned defW = 0; defW < 2u; ++defW) {
        const unsigned swapW = 1u - defW;
        assert(sameVec(baseFixed.starLight(defW), swapped.starLight(swapW)));
        assert(sameVec(def.starLight(defLandableSlots[defW]), swapped.starLight(swapW)));
        assert(baseFixed.world(defW).id == swapped.world(swapW).id);
        assert(baseFixed.world(defW).kind == swapped.world(swapW).kind);
        assert(sameVec(baseFixed.world(defW).channelAcross, swapped.world(swapW).channelAcross));
        assert(sameVec(baseFixed.world(defW).site, swapped.world(swapW).site));
        assert(baseFixed.communityCount(defW) == swapped.communityCount(swapW));
        for (unsigned c = 0; c < baseFixed.communityCount(defW); ++c) {
            const auto& ca = baseFixed.community(defW, c);
            const auto& cb = swapped.community(swapW, c);
            assert(sameVec(ca.normal, cb.normal));
            assert(sameVec(ca.site, cb.site));
            assert(ca.elevation == cb.elevation);
            assert(ca.phase == cb.phase);
            assert(ca.seed == cb.seed);
            assert(ca.traits.floraScale == cb.traits.floraScale);
            assert(ca.traits.faunaScale == cb.traits.faunaScale);
            assert(ca.traits.wingAspect == cb.traits.wingAspect);
            assert(ca.traits.crestFlare == cb.traits.crestFlare);
            assert(ca.traits.cyclePeriod == cb.traits.cyclePeriod);
            assert(ca.traits.floraCount == cb.traits.floraCount);
            assert(ca.traits.faunaCount == cb.traits.faunaCount);
            assert(ca.traits.frondCount == cb.traits.frondCount);
            assert(ca.traits.hueShift == cb.traits.hueShift);
            assert(ca.traits.accentShift == cb.traits.accentShift);
        }
        for (int i = 0; i < 64; ++i) {
            const float y = 1.0f - (2.0f * static_cast<float>(i) + 1.0f) / 64.0f;
            const float r = std::sqrt(std::max(0.0f, 1.0f - y * y));
            const float th = 2.39996323f * static_cast<float>(i);
            const Vec n = unit({std::cos(th) * r, y, std::sin(th) * r});
            const auto ta = baseFixed.terrain(n, defW);
            const auto tb = swapped.terrain(n, swapW);
            assert(ta.elevation == tb.elevation && ta.cover == tb.cover && ta.grain == tb.grain);
            assert(baseFixed.terrainMacroElevation(n, defW) == swapped.terrainMacroElevation(n, swapW));
        }
    }

    auto makeCam = [](SectorPos pos, SectorPos target) {
        const Vec fwd = unit(target - pos);
        const Vec right = unit(cross(up, fwd), {1, 0, 0});
        return scene::Camera{pos, fwd, right, cross(fwd, right)};
    };
    std::vector<std::uint16_t> frameB(width * height), depthB(width * height);
    auto freshSpace = std::make_unique<SpaceMaps>();
    auto freshView = std::make_unique<View>(*freshSpace);

    // Space parity across planets, stars, and dust cloud (both shared and fresh SpaceMaps).
    const scene::Camera spaceCams[]{
        makeCam(baseFixed.world(0).center + Vec{0.0f, 0.0f, -(baseFixed.world(0).radius + 470.0f)}, baseFixed.world(0).center),
        makeCam(baseFixed.world(1).center + Vec{0.0f, 15.0f, -(baseFixed.world(1).radius + 900.0f)}, baseFixed.world(1).center),
        makeCam(baseFixed.star(0).center - Vec{0.0f, 0.0f, 3000.0f}, baseFixed.star(0).center),
        makeCam(baseFixed.star(1).center - Vec{0.0f, 0.0f, 2400.0f}, baseFixed.star(1).center),
        makeCam(baseFixed.dust() + Vec{20.0f, -15.0f, -dustRadius * 0.35f}, baseFixed.world(1).center),
    };
    for (const auto& cam : spaceCams) {
        drawSpace(baseFixed, cam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(swapped, cam, space, frameB.data(), {}, nullptr, SpaceBakeMode::full);
        assert(frame == frameB);
        drawSpace(swapped, cam, *freshSpace, frameB.data(), {}, nullptr, SpaceBakeMode::full);
        assert(frame == frameB);
    }

    // Atmospheric parity on both worlds: close community (triggering flora, fauna, stones, shadows,
    // vent mist, and player-avoidance) plus upper-atmosphere sky sun disc.
    for (unsigned defW = 0; defW < 2u; ++defW) {
        const unsigned swapW = 1u - defW;
        const auto& comm = baseFixed.community(defW, 0);
        const Vec east = unit(cross(comm.normal, {0, 0, 1}), {1, 0, 0});
        const Vec standN = unit(comm.normal * baseFixed.world(defW).radius + east * 5.0f);
        const SectorPos standPos = baseFixed.surface(standN, defW) + standN * eyeHeight;
        const Vec look = unit(commSite(baseFixed, defW, 0) + comm.normal * 1.2f - standPos);
        Survey a = baseFixed;
        Survey b = swapped;
        assert(a.restore(makeSlotPose(baseFixed, defW, standPos, look)));
        assert(b.restore(makeSlotPose(swapped, swapW, standPos, look)));
        for (int i = 0; i < 600 && !a.habitatActive(); ++i) {
            a.step(tick, {});
            b.step(tick, {});
        }
        assert(a.habitatActive() && b.habitatActive());
        for (int i = 0; i < 40; ++i) {
            a.step(tick, {});
            b.step(tick, {});
        }
        view.draw(a, frame.data(), depth.data(), true);
        view.draw(b, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);
        freshView->draw(b, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);

        // Upper atmosphere looking toward host star: verifies host-star sky disc & palette parity.
        const auto& w = baseFixed.world(defW);
        const auto& hs = baseFixed.hostStar(defW);
        const Vec sunDir = unit(hs.center - w.center);
        const Vec sideAxis = unit(cross(sunDir, {0, 1, 0}), {1, 0, 0});
        const Vec groundN = unit(sunDir * 0.78f + sideAxis * 0.62f);
        const Vec groundFwd = unit(cross(sideAxis, groundN), {0, 0, 1});
        const SectorPos groundPos = baseFixed.surface(groundN, defW) + groundN * eyeHeight;
        Survey skyA = baseFixed;
        Survey skyB = swapped;
        assert(skyA.restore(makeSlotPose(baseFixed, defW, groundPos, groundFwd)));
        assert(skyB.restore(makeSlotPose(swapped, swapW, groundPos, groundFwd)));
        for (int i = 0; i < 400 && skyA.altitude() < 66.0f; ++i) {
            skyA.step(tick, {true, 0.0f, 1.0f});
            skyB.step(tick, {true, 0.0f, 1.0f});
        }
        const Vec toStar = unit(hs.center - skyA.position());
        const Vec offsetAxis = unit(cross(toStar, skyA.up()), sideAxis);
        const Vec lookDir = unit(toStar * std::cos(0.21f) + offsetAxis * std::sin(0.21f));
        for (int i = 0; i < 160; ++i) {
            const auto ctrl = toward(skyA, skyA.position() + lookDir * 500.0f, false);
            skyA.step(tick, ctrl);
            skyB.step(tick, ctrl);
        }
        view.draw(skyA, frame.data(), depth.data(), true);
        view.draw(skyB, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);
    }

    // 3. Asymmetric active window: 3 worlds (2 canyonRocky + 1 geothermalIce) orbiting 1 yellowG star.
    const StarSpec singleStar[1]{
        {"Solitary Gold", StarKind::yellowG, 501u, {{0, 0, 0}, {0.0f, 0.0f, 0.0f}}, 1020.0f, 1480.0f, 0.045f, 0x11223344u},
    };
    const WorldSpec threeWorlds[3]{
        {"East Mesa", "Solitary Gold", "Amber fans / sailwings", "Sailwings feeding",
         WorldKind::canyonRocky, 601u, 0u, {{0, 0, 0}, {16000.0f, 0.0f, 0.0f}}, 350.0f, 0x10101u, 0.15f,
         unit({0.1f, 1.0f, -0.05f}), 0.35f},
        {"North Glacier", "Solitary Gold", "Rim colonies / tripod grazers", "Grazers at the vent",
         WorldKind::geothermalIce, 602u, 0u, {{0, 0, 0}, {0.0f, 200.0f, 16000.0f}}, 315.0f, 0x20202u, 0.45f,
         unit({-0.08f, 1.0f, 0.12f}), -0.45f},
        {"West Canyon", "Solitary Gold", "Amber fans / sailwings", "Sailwings feeding",
         WorldKind::canyonRocky, 603u, 0u, {{0, 0, 0}, {-16000.0f, -150.0f, 0.0f}}, 365.0f, 0x30303u, 0.72f,
         unit({0.05f, 1.0f, 0.09f}), 0.80f},
    };
    Survey trio(singleStar, 1u, threeWorlds, 3u, {{0, 0, 0}, {8000.0f, 600.0f, 8000.0f}}, 0x55aa7788u);
    assert(trio.activeWorldCount() == 3u);
    assert(trio.activeStarCount() == 1u);
    assert(trio.nearestStar() == 0u);
    for (unsigned w = 0; w < trio.activeWorldCount(); ++w) {
        trio.ensureTerrain(w);
        assert(trio.hostStar(w).id == 501u);
        assert(trio.communityCount(w) == maxCommunities);
    }
    assert(dot(trio.starLight(0), trio.starLight(2)) < -0.99f);

    // Slot 2 walking + BodyId-keyed discoveries (while legacy 6-bit mask stays bounded to 0x3f)
    // + banded/direct parity across all 3 worlds.
    for (unsigned w = 0; w < trio.activeWorldCount(); ++w) {
        const auto& comm = trio.community(w, 0);
        const Vec east = unit(cross(comm.normal, {0, 0, 1}), {1, 0, 0});
        const Vec standN = unit(comm.normal * trio.world(w).radius + east * 11.0f);
        const SectorPos standPos = trio.surface(standN, w) + standN * eyeHeight;
        const Vec look = unit(commSite(trio, w, 0) + comm.normal * 1.4f - standPos);
        assert(trio.restore(makeSlotPose(trio, w, standPos, look)));
        assert(trio.planet() == w && trio.mode() == Mode::walking && trio.nearHabitat());
        for (int i = 0; i < 650; ++i) trio.step(tick, {});
        if (w == 2u) {
            assert(trio.records() == 6u);
            assert(trio.worldRecords(603u) == 6u);
            assert(trio.discoveryCount() == 3u);
            assert((trio.discoveries() & ~0x3fu) == 0u);
        }
        view.draw(trio, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        view.drawDirect(trio, frameB.data(), depthB.data());
        int diffPx = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++diffPx;
        }
        assert(diffPx <= 16);
        freshView->draw(trio, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);
    }
    assert(!trio.restore({{0, 0, 0}, 0ull, {350.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, trio.activeWorldCount()}));
    assert(!trio.restore({{0, 0, 0}, 0xbadc0deull, {350.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u}));
    assert(trio.restore({{0, 0, 0}, 602u, {315.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u}));
    assert(trio.planet() == 1u && trio.world().id == 602u);

    // Space render of all 3 worlds and 1 star matches fresh SpaceMaps bit-for-bit.
    const auto trioCam = makeCam(trio.world(2).center + Vec{0.0f, 0.0f, -(trio.world(2).radius + 520.0f)},
                                 trio.world(2).center);
    drawSpace(trio, trioCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
    drawSpace(trio, trioCam, *freshSpace, frameB.data(), {}, nullptr, SpaceBakeMode::full);
    assert(frame == frameB);

    // 4. Cache invalidation when only host-star direction changes for the same world ID/seed/slot.
    StarSpec shiftedStar[1]{singleStar[0]};
    shiftedStar[0].center = normalize({{0, 0, 0}, {-32000.0f, 6000.0f, 4000.0f}});
    Survey shiftedLight(shiftedStar, 1u, threeWorlds, 3u, {{0, 0, 0}, {8000.0f, 600.0f, 8000.0f}}, 0x55aa7788u);
    const auto& w2 = trio.world(2);
    const Vec w2N = unit(w2.site);
    const Vec w2E = unit(cross(w2N, {0, 0, 1}), {1, 0, 0});
    const GroundPose w2Pose = makeSlotPose(trio, 2u, trio.surface(w2N, 2) + w2N * eyeHeight, w2E);
    assert(trio.restore(w2Pose));
    assert(shiftedLight.restore(w2Pose));
    view.draw(trio, frame.data(), depth.data(), true);
    view.draw(shiftedLight, frameB.data(), depthB.data(), true);
    assert(frame != frameB);
    auto freshShiftSpace = std::make_unique<SpaceMaps>();
    auto freshShiftView = std::make_unique<View>(*freshShiftSpace);
    freshShiftView->draw(shiftedLight, frame.data(), depth.data(), true);
    assert(frame == frameB);
    assert(depth == depthB);

    drawSpace(trio, trioCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
    drawSpace(shiftedLight, trioCam, space, frameB.data(), {}, nullptr, SpaceBakeMode::full);
    assert(frame != frameB);
    drawSpace(shiftedLight, trioCam, *freshShiftSpace, frame.data(), {}, nullptr, SpaceBakeMode::full);
    assert(frame == frameB);
}

void checkSectorUniverse(SpaceMaps& space, View& view,
                         std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    std::vector<std::uint16_t> frameB(width * height), depthB(width * height);
    const auto assertLocalInRange = [](SectorPos p) {
        assert(std::isfinite(p.local.x) && std::isfinite(p.local.y) && std::isfinite(p.local.z));
        assert(p.local.x >= -halfSector && p.local.x < halfSector);
        assert(p.local.y >= -halfSector && p.local.y < halfSector);
        assert(p.local.z >= -halfSector && p.local.z < halfSector);
    };
    const auto assertSameWindow = [](const Survey& a, const Survey& b) {
        assert(a.sector() == b.sector());
        assert(a.activeStarCount() == b.activeStarCount());
        assert(a.activeWorldCount() == b.activeWorldCount());
        assert(a.distantStarCount() == b.distantStarCount());
        assert(a.hasDust() == b.hasDust());
        if (a.hasDust()) {
            assert(a.dust().sector == b.dust().sector);
            assert(magnitude(a.dust() - b.dust()) == 0.0f);
            assert(a.dustSeed() == b.dustSeed());
        }
        for (unsigned i = 0; i < a.activeStarCount(); ++i) {
            const auto& sa = a.star(i);
            const auto& sb = b.star(i);
            assert(sa.id == sb.id && sa.kind == sb.kind && sa.seed == sb.seed && sa.radius == sb.radius);
            assert(std::strcmp(sa.name, sb.name) == 0);
            assert(sa.center.sector == sb.center.sector && magnitude(sa.center - sb.center) == 0.0f);
        }
        for (unsigned i = 0; i < a.activeWorldCount(); ++i) {
            const auto& wa = a.world(i);
            const auto& wb = b.world(i);
            assert(wa.id == wb.id && wa.kind == wb.kind && wa.seed == wb.seed && wa.radius == wb.radius);
            assert(wa.hostStar == wb.hostStar && wa.homeSector == wb.homeSector);
            assert(wa.orbitRadius == wb.orbitRadius && wa.orbitRate == wb.orbitRate);
            assert(wa.spinRate == wb.spinRate && wa.tidallyLocked == wb.tidallyLocked);
            assert(wa.spinAngle == wb.spinAngle);
            assert(std::strcmp(wa.name, wb.name) == 0 && std::strcmp(wa.star, wb.star) == 0);
            assert(wa.center.sector == wb.center.sector && magnitude(wa.center - wb.center) == 0.0f);
        }
        for (unsigned i = 0; i < a.distantStarCount(); ++i) {
            const auto da = a.distantStar(i);
            const auto db = b.distantStar(i);
            assert(da.kind == db.kind && da.radius == db.radius);
            assert(da.center.sector == db.center.sector && magnitude(da.center - db.center) == 0.0f);
        }
    };

    // 1. 6-axis +/-16,384 m wraparound: crossing every face must update sector by exact +/-1 with zero jump.
    const SectorCoord wrapBase{100000, -50000, 75000};
    struct AxisDir { std::int64_t sx, sy, sz; Vec normal; Vec flyDir; };
    const AxisDir axes[6]{
        { 1,  0,  0, { 1,  0,  0}, { 1,  0,  0}},
        {-1,  0,  0, {-1,  0,  0}, {-1,  0,  0}},
        { 0,  1,  0, { 0,  1,  0}, unit({0.42f,  0.90f, 0.0f})},
        { 0, -1,  0, { 0, -1,  0}, unit({0.42f, -0.90f, 0.0f})},
        { 0,  0,  1, { 0,  0,  1}, { 0,  0,  1}},
        { 0,  0, -1, { 0,  0, -1}, { 0,  0, -1}},
    };
    for (const auto& ax : axes) {
        Survey s;
        const SectorPos start{wrapBase, ax.normal * (halfSector - 60.0f)};
        s.teleport(start, ax.flyDir);
        assert(s.sector() == wrapBase);
        bool crossed = false;
        for (int i = 0; i < 120 && !crossed; ++i) {
            const SectorPos prevPos = s.position();
            const Vec prevFwd = s.forward();
            const Vec prevUp = s.up();
            const float prevSpeed = s.speed();
            s.step(tick, {true, 0.0f, 0.0f});
            assertLocalInRange(s.position());
            const float disp = magnitude(s.position() - prevPos);
            assert(disp <= (std::max(prevSpeed, s.speed()) + 10.0f) * tick + 1.0f);
            assert(dot(s.forward(), prevFwd) > 0.9999f);
            assert(dot(s.up(), prevUp) > 0.9999f);
            if (s.sector() != wrapBase) {
                const SectorCoord expected{wrapBase.x + ax.sx, wrapBase.y + ax.sy, wrapBase.z + ax.sz};
                assert(s.sector() == expected);
                crossed = true;
            }
        }
        assert(crossed);
    }

    // 2. Distant-sector landing & precision parity at {100000, -50000, 75000} + seam-straddling planet.
    SectorCoord targetCoord = wrapBase;
    bool foundTarget = false;
    for (int dz = -2; dz <= 2 && !foundTarget; ++dz) {
        for (int dy = -2; dy <= 2 && !foundTarget; ++dy) {
            for (int dx = -2; dx <= 2 && !foundTarget; ++dx) {
                const SectorCoord c{wrapBase.x + dx, wrapBase.y + dy, wrapBase.z + dz};
                const auto sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                if (sec.hasSystem && sec.worldCount >= 1) {
                    targetCoord = c;
                    foundTarget = true;
                }
            }
        }
    }
    assert(foundTarget);
    const SectorData targetSec = generateSector(defaultUniverseSeed, currentGenVersion, targetCoord);
    assert(targetSec.hasSystem && targetSec.worldCount >= 1);

    {
        // Approach targetCoord physically by flying across the -X -> +X sector boundary.
        Survey farShip;
        farShip.teleport({{targetCoord.x - 1, targetCoord.y, targetCoord.z}, {halfSector - 120.0f, 0.0f, 0.0f}},
                         {1.0f, 0.0f, 0.0f});
        while (farShip.sector() != targetCoord) {
            farShip.step(tick, {true, 0.0f, 0.0f});
        }
        assert(farShip.sector() == targetCoord);
        const int wIdx = findWorldById(farShip, targetSec.worlds[0].id);
        assert(wIdx >= 0);
        const Vec destBodySite = farShip.world(static_cast<unsigned>(wIdx)).site;
        for (int i = 0; i < 4000; ++i) {
            const int wi = findWorldById(farShip, targetSec.worlds[0].id);
            assert(wi >= 0);
            const unsigned wu = static_cast<unsigned>(wi);
            const SectorPos liveDest = worldSite(farShip, wu);
            const Vec liveUp = unit(farShip.bodyToWorld(destBodySite, wu));
            const SectorPos goal = liveDest + liveUp * 160.0f;
            if (magnitude(goal - farShip.position()) <= 28.0f) break;
            farShip.step(tick, toward(farShip, goal, true));
        }
        assert(farShip.world().id == targetSec.worlds[0].id);
        land(farShip, targetSec.worlds[0].id, destBodySite);
        assert(farShip.sector() == targetCoord);
        assertLocalInRange(farShip.position());
        // Float32 ULP at sector-local coordinates must remain <= 1 mm (vs > 256 m in global space at 3.2e9 m).
        const float ulpX = std::nextafter(std::abs(farShip.position().local.x), 1e9f) - std::abs(farShip.position().local.x);
        const float ulpY = std::nextafter(std::abs(farShip.position().local.y), 1e9f) - std::abs(farShip.position().local.y);
        const float ulpZ = std::nextafter(std::abs(farShip.position().local.z), 1e9f) - std::abs(farShip.position().local.z);
        assert(std::max({ulpX, ulpY, ulpZ}) <= 0.001f);

        // Walk, verify continuous horizon & altitude, banded == direct rendering, and pose/restore round-trip.
        const Vec footBody = farShip.worldToBody(farShip.position() - farShip.world().center, farShip.planet());
        for (int i = 0; i < 40; ++i) {
            const Vec prevUp = farShip.up();
            farShip.step(tick, {true, 0.1f, 0.0f});
            assert(dot(prevUp, farShip.up()) > 0.999f);
            assert(std::abs(farShip.altitude() - eyeHeight) < 0.01f);
        }
        const Vec curBody = farShip.worldToBody(farShip.position() - farShip.world().center, farShip.planet());
        assert(magnitude(curBody - footBody) > 7.0f);
        view.draw(farShip, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        view.drawDirect(farShip, frameB.data(), depthB.data());
        int diffPx = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++diffPx;
        }
        assert(diffPx <= 16);
        assert(std::count_if(depth.begin(), depth.end(), [](auto z) { return z > 0; }) > width * height / 4);

        const GroundPose saved = farShip.pose();
        assert(saved.sector == targetCoord && saved.worldId == targetSec.worlds[0].id);
        Survey restored;
        assert(restored.restore(saved));
        assert(restored.sector() == targetCoord && restored.world().id == saved.worldId);
        assert(restored.mode() == Mode::walking);
        assert(magnitude(restored.worldToBody(restored.position() - restored.world().center, restored.planet()) -
                         farShip.worldToBody(farShip.position() - farShip.world().center, farShip.planet())) < 0.001f);
        assert(dot(restored.worldToBody(restored.forward(), restored.planet()),
                   farShip.worldToBody(farShip.forward(), farShip.planet())) > 0.9999f);
        view.draw(restored, frameB.data(), depthB.data(), true);
        assert(!view.lastBandOverflowed());
        assert(std::count_if(depthB.begin(), depthB.end(), [](auto z) { return z > 0; }) > width * height / 4);
        Survey restoredAgain;
        assert(restoredAgain.restore(saved));
        view.draw(restoredAgain, frame.data(), depth.data(), true);
        assert(frameB == frame && depthB == depth);

        takeOff(farShip);
        assert(farShip.mode() == Mode::flying && farShip.altitude() > atmosphere);
    }

    // Synthetic planet straddling a +/-16,384 m sector boundary at distant coordinates matches origin-seam
    // bit-for-bit (exact 64-bit translation invariance) and stays within sub-centimeter precision of local {0,0,0}.
    {
        const SectorPos seamCenter{wrapBase, {halfSector - 4.0f, 0.0f, 0.0f}};
        const SectorPos originSeamCenter{{0, 0, 0}, {halfSector - 4.0f, 0.0f, 0.0f}};
        const SectorPos originZeroCenter{{0, 0, 0}, {0.0f, 0.0f, 0.0f}};
        const Vec starRel{-12000.0f, 3200.0f, 6400.0f};
        const Vec dustRel{6000.0f, 1200.0f, -7000.0f};
        const StarSpec seamStar[1]{{"Seam Sun", StarKind::yellowG, 701u, seamCenter + starRel, 960.0f, 1400.0f, 0.045f, 0x1234u}};
        const StarSpec origSeamStar[1]{{"Seam Sun", StarKind::yellowG, 701u, originSeamCenter + starRel, 960.0f, 1400.0f, 0.045f, 0x1234u}};
        const StarSpec origZeroStar[1]{{"Seam Sun", StarKind::yellowG, 701u, originZeroCenter + starRel, 960.0f, 1400.0f, 0.045f, 0x1234u}};
        const WorldSpec seamWorld[1]{{"Seam World", "Seam Sun", "Amber fans / sailwings", "Sailwings feeding",
                                      WorldKind::canyonRocky, 801u, 0u, seamCenter, 340.0f, 0x5678u, 0.25f,
                                      unit({0.1f, 1.0f, 0.05f}), 0.4f}};
        const WorldSpec origSeamWorld[1]{{"Seam World", "Seam Sun", "Amber fans / sailwings", "Sailwings feeding",
                                          WorldKind::canyonRocky, 801u, 0u, originSeamCenter, 340.0f, 0x5678u, 0.25f,
                                          unit({0.1f, 1.0f, 0.05f}), 0.4f}};
        const WorldSpec origZeroWorld[1]{{"Seam World", "Seam Sun", "Amber fans / sailwings", "Sailwings feeding",
                                          WorldKind::canyonRocky, 801u, 0u, originZeroCenter, 340.0f, 0x5678u, 0.25f,
                                          unit({0.1f, 1.0f, 0.05f}), 0.4f}};
        Survey seamS(seamStar, 1u, seamWorld, 1u, seamCenter + dustRel, 0x9abcu);
        Survey origSeamS(origSeamStar, 1u, origSeamWorld, 1u, originSeamCenter + dustRel, 0x9abcu);
        Survey origZeroS(origZeroStar, 1u, origZeroWorld, 1u, originZeroCenter + dustRel, 0x9abcu);
        const Vec startN = unit({-0.01f, 1.0f, 0.0f});
        const Vec walkEast = unit({1.0f, 0.01f, 0.0f});
        assert(seamS.restore(makeSlotPose(seamS, 0, seamS.surface(startN, 0) + startN * eyeHeight, walkEast)));
        assert(origSeamS.restore(makeSlotPose(origSeamS, 0, origSeamS.surface(startN, 0) + startN * eyeHeight, walkEast)));
        assert(origZeroS.restore(makeSlotPose(origZeroS, 0, origZeroS.surface(startN, 0) + startN * eyeHeight, walkEast)));
        assert(seamS.position().sector.x == wrapBase.x);
        bool crossedSeamOnFoot = false;
        for (int i = 0; i < 60; ++i) {
            const SectorPos prev = seamS.position();
            seamS.step(tick, {true, 0.0f, 0.0f});
            origSeamS.step(tick, {true, 0.0f, 0.0f});
            origZeroS.step(tick, {true, 0.0f, 0.0f});
            assertLocalInRange(seamS.position());
            assert(std::abs(seamS.altitude() - eyeHeight) < 0.01f);
            assert(magnitude(seamS.position() - prev) < 0.5f);
            if (seamS.position().sector.x == wrapBase.x + 1) crossedSeamOnFoot = true;
        }
        assert(crossedSeamOnFoot);
        assert(magnitude((seamS.position() - seamCenter) - (origZeroS.position() - originZeroCenter)) < 0.02f);
        view.draw(seamS, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        view.draw(origSeamS, frameB.data(), depthB.data(), true);
        assert(frame == frameB);
        assert(depth == depthB);
        view.drawDirect(seamS, frameB.data(), depthB.data());
        int seamDiffPx = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++seamDiffPx;
        }
        assert(seamDiffPx <= 16);
    }

    // 3. Order-independent deterministic generation, seed variation, and 1024-sector invariant scan.
    {
        for (const auto& ax : axes) {
            // Start in the opposite neighbor sector and fly along ax.flyDir across the face into targetCoord.
            Survey approach;
            const SectorCoord fromSec{targetCoord.x - ax.sx, targetCoord.y - ax.sy, targetCoord.z - ax.sz};
            approach.teleport({fromSec, ax.normal * (halfSector - 80.0f)}, ax.flyDir);
            for (int i = 0; i < 160 && approach.sector() != targetCoord; ++i) {
                approach.step(tick, {true, 0.0f, 0.0f});
            }
            assert(approach.sector() == targetCoord);
            UniverseSave timeSync{};
            timeSync.universeSeed = defaultUniverseSeed;
            timeSync.genVersion = currentGenVersion;
            timeSync.clockSeconds = approach.clock();
            Survey direct;
            assert(direct.loadSave(timeSync));
            direct.teleport({targetCoord, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            assert(direct.clock() == approach.clock());
            assertSameWindow(direct, approach);
        }

        // Different universeSeed must alter procedural regions while keeping curated (0,0,0)/(1,0,1) playable.
        Survey altSeed(0, 0xfeedface12345678ull);
        assert(std::strcmp(altSeed.star(0).name, "Amber Sun") == 0);
        assert(std::strcmp(altSeed.world(0).name, "Copper Canyon") == 0);
        assert(std::strcmp(altSeed.world(1).name, "Saffron Ring") == 0);
        assert(altSeed.world(1).kind == WorldKind::gasGiant && hasWorldRings(altSeed.world(1)));
        assert(std::strcmp(altSeed.star(1).name, "Ember Dwarf") == 0);
        assert(std::strcmp(altSeed.world(2).name, "Glacier Basin") == 0);
        assert(altSeed.hasDust());
        int seedDiffs = 0;
        for (int z = 10; z < 14; ++z) {
            for (int y = -2; y < 2; ++y) {
                for (int x = 10; x < 14; ++x) {
                    const SectorData a = generateSector(defaultUniverseSeed, currentGenVersion, {x, y, z});
                    const SectorData b = generateSector(0xfeedface12345678ull, currentGenVersion, {x, y, z});
                    if (a.hasSystem != b.hasSystem || a.hasDust != b.hasDust ||
                        (a.hasSystem && b.hasSystem && a.star.seed != b.star.seed)) {
                        ++seedDiffs;
                    }
                }
            }
        }
        assert(seedDiffs > 12);

        // Scan two 8x8x8 blocks (1024 sectors across negative, origin-adjacent, and distant coordinates).
        const SectorCoord scanOrigins[2]{{-4, -4, -4}, {99996, -50004, 74996}};
        unsigned totalSystems = 0, totalDust = 0;
        unsigned yellowCount = 0, redCount = 0, rockyCount = 0, iceCount = 0, gasGiantCount = 0;
        unsigned ringedGasCount = 0, unringedGasCount = 0, twoWorldCount = 0;
        for (const auto& base : scanOrigins) {
            bool hasSysGrid[8][8][8]{};
            for (int dz = 0; dz < 8; ++dz) {
                for (int dy = 0; dy < 8; ++dy) {
                    for (int dx = 0; dx < 8; ++dx) {
                        const SectorCoord c{base.x + dx, base.y + dy, base.z + dz};
                        const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                        const bool curated = (c == SectorCoord{0, 0, 0} || c == SectorCoord{1, 0, 1});
                        hasSysGrid[dx][dy][dz] = sec.hasSystem;
                        if (sec.hasSystem) {
                            ++totalSystems;
                            assert(sec.star.name[0] != '\0');
                            assert(sec.worldCount >= 1u && sec.worldCount <= maxWorldsPerSector);
                            assertLocalInRange(sec.star.center);
                            assert(sec.star.center.sector == c);
                            assert(sec.star.exclusionRadius > sec.star.radius * 1.35f);
                            if (sec.star.kind == StarKind::yellowG) ++yellowCount;
                            else ++redCount;
                            if (sec.worldCount == 2u) ++twoWorldCount;
                            if (!curated) assert(!sec.hasDust);
                            for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
                                const auto& w = sec.worlds[wi];
                                assert(w.name[0] != '\0' && w.star[0] != '\0');
                                assertLocalInRange(w.center);
                                if (wi == 0u) assert(isLandableWorld(w.kind));
                                if (!curated) {
                                    assert(w.center.sector == c);
                                    assert(std::abs(w.center.local.x) + w.ringOuterRadius < halfSector);
                                    assert(std::abs(w.center.local.y) + w.ringOuterRadius < halfSector);
                                    assert(std::abs(w.center.local.z) + w.ringOuterRadius < halfSector);
                                }
                                const float dist = magnitude(sec.star.center - w.center);
                                assert(dist > sec.star.radius * 3.5f + w.radius);
                                if (w.kind == WorldKind::gasGiant) {
                                    assert(sec.star.radius > 1.55f * w.radius);
                                    assert(std::asin(w.radius / dist) < 0.042f);
                                    assert(w.exclusionRadius >= std::max(w.radius * 1.30f, w.radius + 145.0f) - 0.01f);
                                    assert(std::abs(magnitude(w.ringNormal) - 1.0f) < 1e-3f);
                                    assert(w.ringNormal.y >= 0.85f && w.ringNormal.y <= 0.97f);
                                    ++gasGiantCount;
                                    if (w.ringOuterRadius > 0.0f) {
                                        assert(w.ringInnerRadius > w.exclusionRadius);
                                        assert(w.ringOuterRadius > w.ringInnerRadius);
                                        ++ringedGasCount;
                                    } else {
                                        assert(w.ringInnerRadius == 0.0f);
                                        ++unringedGasCount;
                                    }
                                } else {
                                    assert(sec.star.radius > 2.0f * w.radius);
                                    assert(std::asin(w.radius / dist) < 0.035f);
                                    assert(w.exclusionRadius == 0.0f && w.ringInnerRadius == 0.0f && w.ringOuterRadius == 0.0f);
                                    if (w.kind == WorldKind::canyonRocky) ++rockyCount;
                                    else ++iceCount;
                                }
                            }
                            if (sec.worldCount == 2u) {
                                assert(magnitude(sec.worlds[0].center - sec.worlds[1].center) > 10000.0f);
                            }
                        }
                        if (sec.hasDust) {
                            ++totalDust;
                            assertLocalInRange(sec.dust.center);
                            assert(sec.dust.center.sector == c);
                            if (!curated) {
                                assert(std::abs(sec.dust.center.local.x) <= 8000.0f);
                                assert(std::abs(sec.dust.center.local.y) <= 8000.0f);
                                assert(std::abs(sec.dust.center.local.z) <= 8000.0f);
                            }
                        }
                    }
                }
            }
            // Zero 6-face-adjacent star systems across the scanned lattice.
            for (int dz = 0; dz < 8; ++dz) {
                for (int dy = 0; dy < 8; ++dy) {
                    for (int dx = 0; dx < 8; ++dx) {
                        if (!hasSysGrid[dx][dy][dz]) continue;
                        if (dx + 1 < 8) assert(!hasSysGrid[dx + 1][dy][dz]);
                        if (dy + 1 < 8) assert(!hasSysGrid[dx][dy + 1][dz]);
                        if (dz + 1 < 8) assert(!hasSysGrid[dx][dy][dz + 1]);
                    }
                }
            }
        }
        assert(totalSystems >= 60u && totalSystems <= 320u);
        assert(totalDust >= 20u);
        assert(yellowCount > 10u && redCount > 10u);
        assert(rockyCount > 10u && iceCount > 10u && gasGiantCount >= 8u && twoWorldCount > 5u);
        assert(ringedGasCount >= 5u && unringedGasCount >= 1u);
    }

    // 4. Lazy prepareTerrain: distant streaming/transit triggers zero calls; planetary approach triggers once
    // and survives a subsequent sector-boundary crossing while the world remains active.
    {
        Survey lazy;
        assert(lazy.prepareTerrainCalls() == 1u);
        assert(lazy.terrainPrepared(0));
        for (unsigned w = 1; w < lazy.activeWorldCount(); ++w) {
            assert(!lazy.terrainPrepared(w) && lazy.communityCount(w) == 0u);
        }

        // Pick a clear transit point in targetCoord >= 4,000 m from all active worlds and stars.
        const Vec safeLocal = unit(targetSec.star.center.local - targetSec.worlds[0].center.local) * -1.0f;
        const SectorPos farFromBodies{targetCoord, {halfSector - 90.0f, 14000.0f * (safeLocal.y >= 0 ? 1.0f : -1.0f), 14000.0f}};
        lazy.teleport(farFromBodies, {1.0f, 0.0f, 0.0f});
        assert(lazy.prepareTerrainCalls() == 1u);
        for (unsigned w = 0; w < lazy.activeWorldCount(); ++w) {
            assert(!lazy.terrainPrepared(w));
        }

        // Cross a sector boundary while staying far from planets -> still 0 extra prepareTerrain calls.
        const SectorCoord beforeCross = lazy.sector();
        for (int i = 0; i < 120 && lazy.sector() == beforeCross; ++i) {
            lazy.step(tick, {true, 0.0f, 0.0f});
        }
        assert(lazy.sector() != beforeCross);
        assert(lazy.prepareTerrainCalls() == 1u);

        // Now approach targetSec.worlds[0] within < terrainPrepareDistance (2,500 m).
        const BodyId prepId = targetSec.worlds[0].id;
        const SectorPos worldCenter = targetSec.worlds[0].center;
        const Vec approachDir = unit({1.0f, 0.0f, 0.0f});
        lazy.teleport(worldCenter + approachDir * 2900.0f, approachDir * -1.0f);
        assert(lazy.prepareTerrainCalls() == 1u);
        const int prepIdx0 = findWorldById(lazy, prepId);
        assert(prepIdx0 >= 0 && !lazy.terrainPrepared(static_cast<unsigned>(prepIdx0)));
        flyToward(lazy, worldCenter + approachDir * 1200.0f, 1200, 120.0f);
        const int prepIdx1 = findWorldById(lazy, prepId);
        assert(prepIdx1 >= 0);
        assert(lazy.prepareTerrainCalls() == 2u);
        assert(lazy.terrainPrepared(static_cast<unsigned>(prepIdx1)));
        assert(lazy.communityCount(static_cast<unsigned>(prepIdx1)) == maxCommunities);

        // Upper-bound float rounding regression: double sum < halfSector that rounds up to +halfSector
        // in float32 must still wrap to -halfSector in sector+1, and extreme finite inputs must stay UBSan-clean.
        const SectorPos nearUpper{wrapBase, {std::nextafter(halfSector, 0.0f), 0.0f, 0.0f}};
        const SectorPos wrappedUpper = advancePos(nearUpper, {0.0005f, 0.0f, 0.0f});
        const SectorCoord wrapUpperExpected{wrapBase.x + 1, wrapBase.y, wrapBase.z};
        assert(wrappedUpper.sector == wrapUpperExpected);
        assertLocalInRange(wrappedUpper);
        const SectorPos hugePos = normalize({wrapBase, {1e30f, -1e30f, 0.0f}});
        assert(std::isfinite(hugePos.local.x) && std::isfinite(hugePos.local.y));

        // Cross into an adjacent sector where prepId stays in the active window: cached communities must survive.
        AxisDir keepAxis = axes[0];
        bool foundKeepAxis = false;
        for (const auto& ax : axes) {
            Survey probe;
            const SectorCoord nextSec{targetCoord.x + ax.sx, targetCoord.y + ax.sy, targetCoord.z + ax.sz};
            probe.teleport({nextSec, {0.0f, 0.0f, 0.0f}});
            if (findWorldById(probe, prepId) >= 0) {
                keepAxis = ax;
                foundKeepAxis = true;
                break;
            }
        }
        assert(foundKeepAxis);
        const SectorPos edgeStart{targetCoord, keepAxis.normal * (halfSector - 60.0f)};
        lazy.teleport(edgeStart, keepAxis.flyDir);
        const int preCrossIdx = findWorldById(lazy, prepId);
        assert(preCrossIdx >= 0 && lazy.terrainPrepared(static_cast<unsigned>(preCrossIdx)));
        for (int i = 0; i < 120 && lazy.sector() == targetCoord; ++i) {
            lazy.step(tick, {true, 0.0f, 0.0f});
        }
        const SectorCoord expectedNext{targetCoord.x + keepAxis.sx, targetCoord.y + keepAxis.sy, targetCoord.z + keepAxis.sz};
        assert(lazy.sector() == expectedNext);
        const int postCrossIdx = findWorldById(lazy, prepId);
        assert(postCrossIdx >= 0);
        assert(lazy.terrainPrepared(static_cast<unsigned>(postCrossIdx)));
        assert(lazy.communityCount(static_cast<unsigned>(postCrossIdx)) == maxCommunities);
        assert(lazy.prepareTerrainCalls() == 2u);

        // SpaceMaps coherence across lazy prepareTerrain: orbital surface cached before ensureTerrain
        // must invalidate once communities/terraces materialize so cached == fresh SpaceMaps bit-for-bit.
        Survey cacheCoherence;
        cacheCoherence.teleport(worldCenter + approachDir * 2900.0f, approachDir * -1.0f);
        const int ccIdx = findWorldById(cacheCoherence, prepId);
        assert(ccIdx >= 0 && !cacheCoherence.terrainPrepared(static_cast<unsigned>(ccIdx)));
        const Vec ccFwd = unit(worldCenter - cacheCoherence.position());
        const Vec ccRight = unit(cross(up, ccFwd), {1, 0, 0});
        const scene::Camera ccCam{cacheCoherence.position(), ccFwd, ccRight, cross(ccFwd, ccRight)};
        drawSpace(cacheCoherence, ccCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        cacheCoherence.ensureTerrain(static_cast<unsigned>(ccIdx));
        drawSpace(cacheCoherence, ccCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        auto freshCoherenceSpace = std::make_unique<SpaceMaps>();
        drawSpace(cacheCoherence, ccCam, *freshCoherenceSpace, frameB.data(), {}, nullptr, SpaceBakeMode::full);
        assert(frame == frameB);
    }

    // 5. Distant 5x5x5 star-landmark projection (yellowG vs redM spectral tint) & parallel/banded parity.
    {
        auto inspectDistant = [&](StarKind wantKind, int& peakR, int& peakG, int& peakB, int& litPx) {
            Survey probe;
            bool ok = false;
            DistantStar target{};
            for (int step = 0; step < 32 && !ok; ++step) {
                probe.teleport({{step * 3, -step * 2, step * 5}, {0.0f, 0.0f, 0.0f}});
                for (unsigned i = 0; i < probe.distantStarCount(); ++i) {
                    const auto ds = probe.distantStar(i);
                    if (ds.kind != wantKind) continue;
                    // Avoid line-of-sight overlap with any active star or planet so we measure the distant landmark itself.
                    const Vec dir = unit(ds.center - probe.position());
                    bool blocked = false;
                    for (unsigned si = 0; si < probe.activeStarCount(); ++si) {
                        if (dot(unit(probe.star(si).center - probe.position()), dir) > 0.96f) blocked = true;
                    }
                    for (unsigned wi = 0; wi < probe.activeWorldCount(); ++wi) {
                        if (dot(unit(probe.world(wi).center - probe.position()), dir) > 0.96f) blocked = true;
                    }
                    if (probe.hasDust() && dot(unit(probe.dust() - probe.position()), dir) > 0.96f) blocked = true;
                    if (!blocked) {
                        target = ds;
                        ok = true;
                        break;
                    }
                }
            }
            assert(ok);
            const Vec fwd = unit(target.center - probe.position());
            const Vec right = unit(cross(up, fwd), {1, 0, 0});
            const scene::Camera cam{probe.position(), fwd, right, cross(fwd, right)};
            drawSpace(probe, cam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);

            // Verify bit-exact parallel + reverse-order + SRAM-banded parity on distant star projection.
            HostParallelRunner runner;
            const auto exec = runner.executor();
            const scene::ParallelExecutor revExec{
                [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                    for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
                },
                nullptr
            };
            std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
            std::uint16_t* const bands[2]{band0.data(), band1.data()};
            drawSpace(probe, cam, space, frameB.data(), exec);
            assert(frameB == frame);
            drawSpace(probe, cam, space, frameB.data(), revExec);
            assert(frameB == frame);
            drawSpace(probe, cam, space, frameB.data(), exec, bands);
            assert(frameB == frame);

            const auto bg = scene::pixel({3, 5, 13});
            peakR = peakG = peakB = litPx = 0;
            int peakLuma = -1;
            for (int y = height / 2 - 8; y <= height / 2 + 8; ++y) {
                for (int x = width / 2 - 8; x <= width / 2 + 8; ++x) {
                    const std::uint16_t px = frame[y * width + x];
                    if (px == bg) continue;
                    const int luma = pixelLuma(px);
                    if (luma > 40) ++litPx;
                    if (luma > peakLuma) {
                        peakLuma = luma;
                        const std::uint16_t raw = __builtin_bswap16(px);
                        peakR = ((raw >> 11) & 31) << 3;
                        peakG = ((raw >> 5) & 63) << 2;
                        peakB = (raw & 31) << 3;
                    }
                }
            }
        };
        int yR = 0, yG = 0, yB = 0, yLit = 0;
        int rR = 0, rG = 0, rB = 0, rLit = 0;
        inspectDistant(StarKind::yellowG, yR, yG, yB, yLit);
        inspectDistant(StarKind::redM, rR, rG, rB, rLit);
        assert(yLit >= 5 && rLit >= 5);
        assert(yR >= 180 && yG >= 160 && yG > yB);
        assert(rR >= 160 && (rR - rG) > (yR - yG) + 20 && (rR - rB) > 64);
    }

    // 6. Empty 3x3x3 deep-space safety & extreme int64 coordinate UBSan safety.
    {
        Survey empty;
        SectorCoord emptyCoord{};
        bool foundEmpty = false;
        for (int i = 0; i < 30000 && !foundEmpty; ++i) {
            const SectorCoord c{
                500 + static_cast<std::int64_t>(i) * 11,
                -300 + static_cast<std::int64_t>((i * 7) % 997) * 5,
                200 + static_cast<std::int64_t>((i * 13) % 991) * 5,
            };
            bool clear = true;
            for (int dz = -1; dz <= 1 && clear; ++dz) {
                for (int dy = -1; dy <= 1 && clear; ++dy) {
                    for (int dx = -1; dx <= 1 && clear; ++dx) {
                        const SectorData sec = generateSector(
                            defaultUniverseSeed, currentGenVersion, {c.x + dx, c.y + dy, c.z + dz});
                        if (sec.hasSystem || sec.hasDust) clear = false;
                    }
                }
            }
            if (clear) {
                emptyCoord = c;
                foundEmpty = true;
            }
        }
        assert(foundEmpty);
        empty.teleport({emptyCoord, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        assert(empty.activeStarCount() == 0u && empty.activeWorldCount() == 0u && !empty.hasDust());
        assert(!empty.inCloud() && !empty.nearHabitat() && !empty.habitatActive());
        assert(empty.records() == 0u && empty.altitude() > 1e5f);
        // A pose captured in an empty sector (worldId == 0) must be rejected by streaming restore().
        empty.teleport({emptyCoord, {350.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        const GroundPose emptyPose = empty.pose();
        assert(emptyPose.worldId == 0ull);
        Survey rejectEmpty;
        const SectorPos beforeReject = rejectEmpty.position();
        assert(!rejectEmpty.restore(emptyPose));
        assert(magnitude(rejectEmpty.position() - beforeReject) == 0.0f);
        // Zeroed worldId on a valid-looking offset must also be rejected in streaming mode.
        assert(!rejectEmpty.restore({{0, 0, 0}, 0ull, {350.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u}));
        for (int i = 0; i < 12; ++i) {
            empty.step(tick, {true, 0.25f, 0.15f});
            assertLocalInRange(empty.position());
        }
        view.draw(empty, frame.data(), depth.data(), true);
        view.drawDirect(empty, frameB.data(), depthB.data());
        assert(frame == frameB);

        // Extreme int64 boundaries must execute cleanly without signed overflow UB.
        const std::int64_t imax = std::numeric_limits<std::int64_t>::max();
        const std::int64_t imin = std::numeric_limits<std::int64_t>::min();
        const SectorCoord extremes[2]{{imax, imin, imax - 1}, {imin, imax, imin + 1}};
        for (const auto& ec : extremes) {
            const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, ec);
            if (sec.hasSystem) assertLocalInRange(sec.star.center);
            const Vec span = offset({ec, {10.0f, 0.0f, 0.0f}}, {extremes[0], {0.0f, 0.0f, 0.0f}});
            assert(std::isfinite(span.x) && std::isfinite(span.y) && std::isfinite(span.z));
            Survey edgeShip;
            edgeShip.teleport({ec, {halfSector - 20.0f, 0.0f, 0.0f}}, {1.0f, 0.0f, 0.0f});
            edgeShip.step(tick, {true, 0.0f, 0.0f});
            assertLocalInRange(edgeShip.position());
            view.draw(edgeShip, frame.data(), depth.data(), true);
        }
    }
}
void checkSpaceMapsLruAndIncremental(std::vector<std::uint16_t>& frame)
{
    static_assert(SpaceMaps::worldCacheSlots == 6u && SpaceMaps::starCacheSlots == 6u);
    static_assert(SpaceMaps::frameBakeBudgetUnits == 16);
    static_assert(sizeof(SpaceMaps) <= 832u * 1024u);

    auto makeCam = [](SectorPos pos, SectorPos target) {
        const Vec fwd = unit(target - pos);
        const Vec right = unit(cross(up, fwd), {1, 0, 0});
        return scene::Camera{pos, fwd, right, cross(fwd, right)};
    };
    const auto bg = scene::pixel({3, 5, 13});
    auto countNonBg = [&](const std::vector<std::uint16_t>& buf) {
        int n = 0;
        for (auto px : buf) if (px != bg) ++n;
        return n;
    };

    HostParallelRunner runner;
    const auto exec = runner.executor();
    const scene::ParallelExecutor revExec{
        [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
            for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
        },
        nullptr
    };
    std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
    std::uint16_t* const bands[2]{band0.data(), band1.data()};
    std::vector<std::uint16_t> frameB(width * height), frameC(width * height);

    auto assertMultiPathParity = [&](const Survey& s, const scene::Camera& cam,
                                     SpaceMaps& maps, SpaceBakeMode mode) {
        drawSpace(s, cam, maps, frame.data(), {}, nullptr, mode);
        drawSpace(s, cam, maps, frameB.data(), exec, nullptr, mode);
        assert(frameB == frame);
        drawSpace(s, cam, maps, frameB.data(), revExec, nullptr, mode);
        assert(frameB == frame);
        drawSpace(s, cam, maps, frameB.data(), {}, bands, mode);
        assert(frameB == frame);
        drawSpace(s, cam, maps, frameB.data(), exec, bands, mode);
        assert(frameB == frame);
        drawSpace(s, cam, maps, frameB.data(), revExec, bands, mode);
        assert(frameB == frame);
    };

    // 1. Apparent-size gating: distant bodies below thresholds (<16 px planet/star, <24 px dust)
    // allocate zero cache slots and bake zero rows while still rendering valid analytic pixels.
    {
        const StarSpec farStar[1]{
            {"Far Beacon", StarKind::yellowG, 9001ull, {{0, 0, 0}, {0.0f, 0.0f, 22000.0f}},
             600.0f, 900.0f, 0.04f, 0x12345678u},
        };
        const WorldSpec farWorld[1]{
            {"Far Rock", "Far Beacon", "Amber fans / sailwings", "Sailwings feeding",
             WorldKind::canyonRocky, 9002ull, 0u, {{0, 0, 0}, {12000.0f, 0.0f, 0.0f}},
             340.0f, 0x87654321u, 0.25f, unit({0.0f, 1.0f, 0.0f}), 0.3f},
        };
        const SectorPos farDust = normalize({{0, 0, 0}, {0.0f, 0.0f, -48000.0f}});
        Survey distant(farStar, 1u, farWorld, 1u, farDust, 0xabcdef01u);
        auto maps = std::make_unique<SpaceMaps>();
        const SectorPos origin{{0, 0, 0}, {0.0f, 0.0f, 0.0f}};

        drawSpace(distant, makeCam(origin, farWorld[0].center), *maps, frame.data());
        assert(maps->worldBakeRowsTotal == 0u && maps->findWorldSlot(9002ull) < 0);
        int worldLit = 0;
        for (int y = height / 2 - 12; y <= height / 2 + 12; ++y)
            for (int x = width / 2 - 12; x <= width / 2 + 12; ++x)
                if (frame[y * width + x] != bg) ++worldLit;
        assert(worldLit >= 20);

        drawSpace(distant, makeCam(origin, farStar[0].center), *maps, frame.data());
        assert(maps->starBakeRowsTotal == 0u && maps->findStarSlot(9001ull) < 0);
        int starLit = 0;
        for (int y = height / 2 - 20; y <= height / 2 + 20; ++y)
            for (int x = width / 2 - 20; x <= width / 2 + 20; ++x)
                if (frame[y * width + x] != bg && pixelLuma(frame[y * width + x]) > 24) ++starLit;
        assert(starLit >= 30);

        drawSpace(distant, makeCam(origin, farDust), *maps, frame.data());
        assert(maps->dustBakeSlicesTotal == 0u && !maps->dustValid);
        int dustLit = 0;
        for (int y = height / 2 - 20; y <= height / 2 + 20; ++y)
            for (int x = width / 2 - 20; x <= width / 2 + 20; ++x)
                if (frame[y * width + x] != bg) ++dustLit;
        assert(dustLit >= 40);
    }

    // 2. Budgeted incremental baking, analytic fallback quality, multi-path parity in both analytic
    //    and baked states, and bit-exact convergence against SpaceBakeMode::full (planet, star, dust).
    {
        const Survey def;
        const auto& defW0 = def.world(0);
        const auto& defS0 = def.star(0);
        // Isolate the three bodies so each target camera has the other two strictly behind it (view.z < -3000).
        const StarSpec isoStar[1]{
            {defS0.name, defS0.kind, defS0.id, normalize({{0, 0, 0}, {-14000.0f, 3000.0f, 14000.0f}}),
             defS0.radius, defS0.exclusionRadius, defS0.rotationRate, defS0.seed},
        };
        const WorldSpec isoWorld[1]{
            {defW0.name, defW0.star, defW0.habitat, defW0.behavior, defW0.kind, defW0.id, 0u,
             {{0, 0, 0}, {0.0f, 0.0f, 0.0f}}, defW0.radius, defW0.seed, defW0.phase,
             defW0.habitatNormal, defW0.channelBearing},
        };
        const SectorPos isoDust = normalize({{0, 0, 0}, {16000.0f, 0.0f, 4000.0f}});
        Survey game(isoStar, 1u, isoWorld, 1u, isoDust, def.dustSeed());
        const auto& w0 = game.world(0);
        const auto& st0 = game.star(0);

        // 2a. Planet incremental convergence (camera between star and planet; star & dust behind camera).
        {
            auto maps = std::make_unique<SpaceMaps>();
            auto refMaps = std::make_unique<SpaceMaps>();
            const auto cam = makeCam(w0.center + Vec{0.0f, 0.0f, w0.radius + 470.0f}, w0.center);
            // Unbaked analytic multi-path parity under read-only SpaceBakeMode::none.
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::none);
            assert(maps->worldBakeRowsTotal == 0u && maps->findWorldSlot(w0.id) < 0);
            assert(countNonBg(frame) > 10000);
            const auto analyticFrame = frame;

            // Incremental bake finishes in 8 frames (16 rows/frame -> 128 rows).
            for (int f = 1; f <= 8; ++f) {
                const std::uint32_t before = maps->worldBakeRowsTotal;
                drawSpace(game, cam, *maps, frame.data());
                const std::uint32_t delta = maps->worldBakeRowsTotal - before;
                assert(delta > 0u && delta <= 16u);
                if (f < 8) {
                    assert(!maps->worldReady(w0.id));
                    assert(frame == analyticFrame);
                } else {
                    assert(maps->worldReady(w0.id));
                    assert(frame != analyticFrame);
                }
            }
            drawSpace(game, cam, *refMaps, frameC.data(), {}, nullptr, SpaceBakeMode::full);
            assert(frame == frameC);

            // Steady-state hit: 0 additional bake rows, bit-exact across all parallel/banded paths.
            const std::uint32_t rowsBefore = maps->worldBakeRowsTotal;
            const std::uint32_t hitsBefore = maps->worldHits;
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::incremental);
            assert(maps->worldBakeRowsTotal == rowsBefore);
            assert(maps->worldHits >= hitsBefore + 6u);
            assert(frame == frameC);
        }

        // 2b. Star incremental convergence + analytic Eddington limb darkening & corona.
        {
            auto maps = std::make_unique<SpaceMaps>();
            auto refMaps = std::make_unique<SpaceMaps>();
            const auto cam = makeCam(st0.center - Vec{0.0f, 0.0f, 3000.0f}, st0.center);
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::none);
            assert(maps->starBakeRowsTotal == 0u && maps->findStarSlot(st0.id) < 0);
            const auto analyticFrame = frame;
            double cSum = 0.0, lSum = 0.0, oSum = 0.0;
            int cN = 0, lN = 0, oN = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const int dx = x - width / 2, dy = y - height / 2;
                    const int r2 = dx * dx + dy * dy;
                    const int luma = pixelLuma(analyticFrame[y * width + x]);
                    if (r2 <= 14 * 14) { cSum += luma; ++cN; }
                    else if (r2 >= 67 * 67 && r2 <= 73 * 73) { lSum += luma; ++lN; }
                    else if (r2 >= 96 * 96 && r2 <= 112 * 112) { oSum += luma; ++oN; }
                }
            }
            assert(cN > 100 && lN > 100 && oN > 100);
            assert(cSum / cN > lSum / lN + 25.0);
            assert(lSum / lN > oSum / oN + 40.0);
            assert(oSum / oN > 14.0);

            for (int f = 1; f <= 32; ++f) {
                const std::uint32_t before = maps->starBakeRowsTotal;
                drawSpace(game, cam, *maps, frame.data());
                const std::uint32_t delta = maps->starBakeRowsTotal - before;
                assert(delta > 0u && delta <= static_cast<std::uint32_t>(
                    SpaceMaps::frameBakeBudgetUnits / SpaceMaps::starBakeUnitsPerRow));
                if (f < 32) {
                    assert(!maps->starReady(st0.id));
                    assert(frame == analyticFrame);
                } else {
                    assert(maps->starReady(st0.id));
                    assert(frame != analyticFrame);
                }
            }
            drawSpace(game, cam, *refMaps, frameC.data(), {}, nullptr, SpaceBakeMode::full);
            assert(frame == frameC);
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::incremental);
            assert(frame == frameC);
        }

        // 2c. Nebula dust incremental convergence + analytic translucent envelope.
        {
            auto maps = std::make_unique<SpaceMaps>();
            auto refMaps = std::make_unique<SpaceMaps>();
            const auto cam = makeCam(game.dust() + Vec{-dustRadius * 1.70f, 30.0f, -40.0f}, game.dust());
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::none);
            assert(maps->dustBakeSlicesTotal == 0u && !maps->dustValid);
            assert(countNonBg(frame) > 5000);
            const auto analyticFrame = frame;

            int frames = 0;
            while (!maps->dustReadyFor(game.dustSeed()) && frames < 16) {
                const std::uint32_t before = maps->dustBakeSlicesTotal;
                drawSpace(game, cam, *maps, frame.data());
                const std::uint32_t delta = maps->dustBakeSlicesTotal - before;
                assert(delta <= 4u);
                ++frames;
            }
            assert(maps->dustReadyFor(game.dustSeed()));
            assert(frames == 8);
            assert(frame != analyticFrame);
            drawSpace(game, cam, *refMaps, frameC.data(), {}, nullptr, SpaceBakeMode::full);
            assert(frame == frameC);
            assertMultiPathParity(game, cam, *maps, SpaceBakeMode::incremental);
            assert(frame == frameC);
        }

        // 2d. Unified priority budget: when a large planet and smaller star share one frustum,
        // each incremental frame spends <= 16 total budget units, baking the larger apparent body first.
        {
            const StarSpec dualStar[1]{
                {"Twin Sun", StarKind::yellowG, 9101ull, {{0, 0, 0}, {500.0f, 0.0f, 6500.0f}},
                 900.0f, 1300.0f, 0.04f, 0x33445566u},
            };
            const WorldSpec dualWorld[1]{
                {"Close Orb", "Twin Sun", "Amber fans / sailwings", "Sailwings feeding",
                 WorldKind::canyonRocky, 9102ull, 0u, {{0, 0, 0}, {-180.0f, 0.0f, 950.0f}},
                 340.0f, 0x66554433u, 0.1f, unit({0.0f, 1.0f, 0.0f}), 0.2f},
            };
            Survey duo(dualStar, 1u, dualWorld, 1u, normalize({{0, 0, 0}, {0.0f, 0.0f, -60000.0f}}), 0x7777u);
            auto maps = std::make_unique<SpaceMaps>();
            const scene::Camera cam{{{0, 0, 0}, {0.0f, 0.0f, 0.0f}}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
            drawSpace(duo, cam, *maps, frame.data());
            assert(maps->worldBakeRowsTotal == 16u && maps->starBakeRowsTotal == 0u);
            for (int f = 1; f < 40; ++f) {
                const std::uint32_t w0Rows = maps->worldBakeRowsTotal;
                const std::uint32_t s0Rows = maps->starBakeRowsTotal;
                drawSpace(duo, cam, *maps, frame.data());
                const std::uint32_t dw = maps->worldBakeRowsTotal - w0Rows;
                const std::uint32_t ds = maps->starBakeRowsTotal - s0Rows;
                assert(dw + ds * static_cast<std::uint32_t>(SpaceMaps::starBakeUnitsPerRow) <=
                       static_cast<std::uint32_t>(SpaceMaps::frameBakeBudgetUnits));
            }
            assert(maps->worldReady(9102ull) && maps->starReady(9101ull));
        }

        // 2e. Wall-clock capped incremental baking (maxBakeUs): ensures bounded per-frame chunks,
        // guaranteed forward progress (>= 1 chunk/frame), and bit-exact convergence to full bake.
        {
            static std::int64_t fakeClockUs = 0;
            auto stepClock = []() -> std::int64_t {
                fakeClockUs += 3000;
                return fakeClockUs;
            };
            const auto cam = makeCam(st0.center - Vec{0.0f, 0.0f, 3000.0f}, st0.center);
            auto cappedMaps = std::make_unique<SpaceMaps>();
            auto refMaps = std::make_unique<SpaceMaps>();
            scene::RenderProfile prof{};
            prof.clockUs = stepClock;
            prof.maxBakeUs = 4500u;
            int frames = 0;
            while (!cappedMaps->starReady(st0.id) && frames < 100) {
                const std::uint32_t before = cappedMaps->starBakeRowsTotal;
                drawSpace(game, cam, *cappedMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental, &prof);
                const std::uint32_t delta = cappedMaps->starBakeRowsTotal - before;
                // Clock advances 3000 us per call: chunk 1 runs (always >=1 chunk), elapsed is 3000 < 4500
                // so chunk 2 runs, then elapsed is 6000 >= 4500 and loop stops -> strictly 4 rows/frame
                // instead of the uncapped 8-row unit budget, proving wall-clock capping + forward progress.
                assert(delta == 4u);
                assert(prof.maxBakeUs == 4500u);
                ++frames;
            }
            assert(cappedMaps->starReady(st0.id) && frames == 64);
            drawSpace(game, cam, *refMaps, frameC.data(), {}, nullptr, SpaceBakeMode::full);
            assert(frame == frameC);

            // Parallel time-capped dust baking: even single-slice (maxBakeUs) chunks must dispatch
            // across both workers and converge bit-exactly with full serial dust baking.
            static std::int64_t dustClockUs = 0;
            auto dustClock = []() -> std::int64_t {
                dustClockUs += 5000;
                return dustClockUs;
            };
            HostParallelRunner dustRunner;
            struct CountingExec {
                HostParallelRunner* runner;
                unsigned bakeDispatches = 0;
            } counting{&dustRunner, 0u};
            scene::ParallelExecutor dustExec{
                [](void* ctx, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                    auto& c = *static_cast<CountingExec*>(ctx);
                    if (count == 4) ++c.bakeDispatches;
                    HostParallelRunner::run(c.runner, count, fn, job);
                },
                &counting
            };
            const auto dustCam = makeCam(game.dust() + Vec{-dustRadius * 1.70f, 30.0f, -40.0f}, game.dust());
            auto cappedDustMaps = std::make_unique<SpaceMaps>();
            auto refDustMaps = std::make_unique<SpaceMaps>();
            scene::RenderProfile dustProf{};
            dustProf.clockUs = dustClock;
            dustProf.maxBakeUs = 4500u;
            int dustFrames = 0;
            while (!cappedDustMaps->dustReadyFor(game.dustSeed()) && dustFrames < 40) {
                const std::uint32_t before = cappedDustMaps->dustBakeSlicesTotal;
                drawSpace(game, dustCam, *cappedDustMaps, frame.data(), dustExec, nullptr,
                          SpaceBakeMode::incremental, &dustProf);
                assert(cappedDustMaps->dustBakeSlicesTotal - before == 1u);
                ++dustFrames;
            }
            assert(cappedDustMaps->dustReadyFor(game.dustSeed()) && dustFrames == SpaceMaps::dustSize);
            assert(counting.bakeDispatches == static_cast<unsigned>(SpaceMaps::dustSize));
            drawSpace(game, dustCam, *refDustMaps, frameC.data(), {}, nullptr, SpaceBakeMode::full);
            assert(cappedDustMaps->dust == refDustMaps->dust);
            assert(frame == frameC);

            // Fast-clock time-capped dust bake + stale-PSRAM-poison bit-exactness (#83):
            // even when a slice completes well below maxBakeUs, useTimeCap must cap dust to 1 slice/frame,
            // explicitly zero skipped outer voxels after SpaceMaps::reset(), and match the unpruned 3-octave formula.
            static std::int64_t fastDustClockUs = 0;
            auto fastDustClock = []() -> std::int64_t {
                fastDustClockUs += 500;
                return fastDustClockUs;
            };
            auto fastDustMaps = std::make_unique<SpaceMaps>();
            fastDustMaps->dust.fill(0xffu);
            fastDustMaps->reset();
            counting.bakeDispatches = 0u;
            scene::RenderProfile fastProf{};
            fastProf.clockUs = fastDustClock;
            fastProf.maxBakeUs = 4500u;
            int fastFrames = 0;
            while (!fastDustMaps->dustReadyFor(game.dustSeed()) && fastFrames < 40) {
                const std::uint32_t before = fastDustMaps->dustBakeSlicesTotal;
                drawSpace(game, dustCam, *fastDustMaps, frame.data(), dustExec, nullptr,
                          SpaceBakeMode::incremental, &fastProf);
                assert(fastDustMaps->dustBakeSlicesTotal - before == 1u);
                ++fastFrames;
            }
            assert(fastDustMaps->dustReadyFor(game.dustSeed()) && fastFrames == SpaceMaps::dustSize);
            assert(counting.bakeDispatches == static_cast<unsigned>(SpaceMaps::dustSize));
            assert(fastDustMaps->dust == refDustMaps->dust);
            // Verify 128x128x2 border-inclusive octahedral seam invariance and dark-dust core/rim/rift distribution.
            constexpr int mapN = SpaceMaps::nebulaMapSize;
            const auto tex = [&](int x, int y, int ch) {
                return fastDustMaps->dust[((y * mapN + x) << 1) + ch];
            };
            for (int ch = 0; ch < 2; ++ch) {
                const std::uint8_t c00 = tex(0, 0, ch);
                assert(tex(mapN - 1, 0, ch) == c00);
                assert(tex(0, mapN - 1, ch) == c00);
                assert(tex(mapN - 1, mapN - 1, ch) == c00);
                for (int i = 0; i < mapN; ++i) {
                    assert(tex(i, 0, ch) == tex(mapN - 1 - i, 0, ch));
                    assert(tex(i, mapN - 1, ch) == tex(mapN - 1 - i, mapN - 1, ch));
                    assert(tex(0, i, ch) == tex(0, mapN - 1 - i, ch));
                    assert(tex(mapN - 1, i, ch) == tex(mapN - 1, mapN - 1 - i, ch));
                }
            }
            int denseCores = 0, rimTexels = 0, clearRifts = 0;
            for (int y = 0; y < mapN; ++y) {
                for (int x = 0; x < mapN; ++x) {
                    const std::uint8_t opaque = tex(x, y, 0);
                    const std::uint8_t rim = tex(x, y, 1);
                    if (opaque >= 160u) ++denseCores;
                    if (rim >= 40u) ++rimTexels;
                    if (opaque == 0u && rim == 0u) ++clearRifts;
                }
            }
            assert(denseCores > 1500 && rimTexels > 800 && clearRifts > 2500);
            // Verify dark dust renders warm smoky-umber rim scatter (R >= B) and dark cores (no purple soup).
            double darkR = 0.0, darkB = 0.0, darkLuma = 0.0;
            unsigned darkLitPx = 0u;
            for (const std::uint16_t raw : frameC) {
                const std::uint16_t n = __builtin_bswap16(raw);
                const int r8 = ((n >> 11) & 31) * 255 / 31;
                const int g8 = ((n >> 5) & 63) * 255 / 63;
                const int b8 = (n & 31) * 255 / 31;
                const int l = (r8 * 77 + g8 * 150 + b8 * 29) >> 8;
                darkLuma += l;
                if (l >= 14 && l <= 95) {
                    darkR += r8;
                    darkB += b8;
                    ++darkLitPx;
                }
            }
            assert(darkLitPx >= 200u && darkR / darkLitPx > darkB / darkLitPx);
            assert(darkLuma / static_cast<double>(frameC.size()) < 26.0);
        }
    }

    // 3. Sector-crossing BodyId stability (zero rebakes for retained bodies across sector shifts).
    {
        auto maps = std::make_unique<SpaceMaps>();
        Survey cross;
        const BodyId copperId = cross.world(0).id;
        const BodyId star0Id = cross.star(0).id;
        const SectorPos worldCenter = cross.world(0).center;
        const SectorPos starCenter = cross.star(0).center;
        drawSpace(cross, makeCam(worldCenter + Vec{0, 0, -900.0f}, worldCenter),
                  *maps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(cross, makeCam(starCenter + Vec{0, 0, -3200.0f}, starCenter),
                  *maps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        assert(maps->worldReady(copperId) && maps->starReady(star0Id));

        cross.teleport({{1, 0, 0}, {-halfSector + 500.0f, 0.0f, 0.0f}}, {-1.0f, 0.0f, 0.0f});
        assert(cross.sector() == (SectorCoord{1, 0, 0}));
        bool foundCopper = false, foundStar0 = false;
        for (unsigned i = 0; i < cross.activeWorldCount(); ++i)
            if (cross.world(i).id == copperId) foundCopper = true;
        for (unsigned i = 0; i < cross.activeStarCount(); ++i)
            if (cross.star(i).id == star0Id) foundStar0 = true;
        assert(foundCopper && foundStar0);

        const std::uint32_t wRowsBefore = maps->worldBakeRowsTotal;
        const std::uint32_t sRowsBefore = maps->starBakeRowsTotal;
        const std::uint32_t wHitsBefore = maps->worldHits;
        const std::uint32_t sHitsBefore = maps->starHits;
        drawSpace(cross, makeCam(worldCenter + Vec{0, 0, -900.0f}, worldCenter), *maps, frame.data());
        drawSpace(cross, makeCam(starCenter + Vec{0, 0, -3200.0f}, starCenter), *maps, frame.data());
        assert(maps->worldBakeRowsTotal == wRowsBefore);
        assert(maps->starBakeRowsTotal == sRowsBefore);
        assert(maps->worldHits > wHitsBefore && maps->starHits > sHitsBefore);
    }

    // 4. LRU eviction across > 6 distinct worlds and > 6 distinct stars (verifies true LRU, not FIFO)
    //    plus in-place key invalidation when ensureTerrain() populates communities.
    {
        struct WorldTarget { SectorPos center; SectorPos starCenter; float radius; BodyId id; };
        struct StarTarget { SectorPos center; SectorPos worldCenter; float radius; BodyId id; };
        std::vector<WorldTarget> worldTargets;
        std::vector<StarTarget> starTargets;
        Survey scanner;
        for (std::int64_t sx = 10; sx < 4000 && (worldTargets.size() < 8 || starTargets.size() < 8); sx += 3) {
            const SectorCoord c{sx, -sx * 2, sx + 5};
            const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
            if (!sec.hasSystem || sec.worldCount != 1u) continue;
            const Vec outDir = unit(sec.worlds[0].center - sec.star.center, {0, 0, 1});
            const SectorPos wCamPos = sec.worlds[0].center - outDir * (sec.worlds[0].radius + 520.0f);
            scanner.teleport(wCamPos, outDir);
            bool otherWorldNear = false;
            for (unsigned i = 0; i < scanner.activeWorldCount(); ++i) {
                if (scanner.world(i).id == sec.worlds[0].id) continue;
                const float d = magnitude(scanner.world(i).center - wCamPos);
                if (2.0f * scene::focal * scanner.world(i).radius / std::max(d, 1.0f) >= SpaceMaps::minPlanetBakePx) {
                    otherWorldNear = true;
                }
            }
            bool otherStarNear = false;
            const SectorPos sCamPos = sec.star.center + outDir * (sec.star.radius + 2200.0f);
            scanner.teleport(sCamPos, outDir * -1.0f);
            for (unsigned i = 0; i < scanner.activeStarCount(); ++i) {
                if (scanner.star(i).id == sec.star.id) continue;
                const float d = magnitude(scanner.star(i).center - sCamPos);
                if (2.0f * scene::focal * scanner.star(i).radius / std::max(d, 1.0f) >= SpaceMaps::minStarBakePx) {
                    otherStarNear = true;
                }
            }
            if (!otherWorldNear && worldTargets.size() < 8) {
                worldTargets.push_back({sec.worlds[0].center, sec.star.center, sec.worlds[0].radius, sec.worlds[0].id});
            }
            if (!otherStarNear && starTargets.size() < 8) {
                starTargets.push_back({sec.star.center, sec.worlds[0].center, sec.star.radius, sec.star.id});
            }
        }
        assert(worldTargets.size() == 8u && starTargets.size() == 8u);

        auto maps = std::make_unique<SpaceMaps>();
        Survey probe;
        auto visitWorld = [&](const WorldTarget& wt, int frames) {
            const Vec outDir = unit(wt.center - wt.starCenter, {0, 0, 1});
            const SectorPos camPos = wt.center - outDir * (wt.radius + 520.0f);
            probe.teleport(camPos, outDir);
            for (int f = 0; f < frames; ++f) {
                drawSpace(probe, makeCam(camPos, wt.center), *maps, frame.data());
            }
        };
        auto visitStar = [&](const StarTarget& st, int frames) {
            const Vec toWorld = unit(st.worldCenter - st.center, {0, 0, 1});
            const SectorPos camPos = st.center + toWorld * (st.radius + 2200.0f);
            probe.teleport(camPos, toWorld * -1.0f);
            for (int f = 0; f < frames; ++f) {
                drawSpace(probe, makeCam(camPos, st.center), *maps, frame.data());
            }
        };

        // Fill all 6 world slots incrementally (0 evictions).
        for (unsigned i = 0; i < 6u; ++i) visitWorld(worldTargets[i], 8);
        assert(maps->worldEvictions == 0u);
        for (unsigned i = 0; i < 6u; ++i) assert(maps->worldReady(worldTargets[i].id));

        // Touch world #0 so world #1 becomes LRU (distinguishing true LRU from FIFO).
        const std::uint32_t rowsPreTouch = maps->worldBakeRowsTotal;
        visitWorld(worldTargets[0], 1);
        assert(maps->worldBakeRowsTotal == rowsPreTouch);

        // Visit 7th and 8th worlds: must evict #1 then #2 while preserving re-touched #0.
        visitWorld(worldTargets[6], 8);
        assert(maps->worldEvictions == 1u);
        assert(maps->worldReady(worldTargets[0].id));
        assert(!maps->worldReady(worldTargets[1].id));
        assert(maps->worldReady(worldTargets[6].id));

        visitWorld(worldTargets[7], 8);
        assert(maps->worldEvictions == 2u);
        assert(maps->worldReady(worldTargets[0].id));
        assert(!maps->worldReady(worldTargets[2].id));
        assert(maps->worldReady(worldTargets[7].id));

        // Re-hitting world #0 incurs zero rebake.
        const std::uint32_t rowsBeforeHit = maps->worldBakeRowsTotal;
        const std::uint32_t hitsBeforeHit = maps->worldHits;
        visitWorld(worldTargets[0], 1);
        assert(maps->worldBakeRowsTotal == rowsBeforeHit && maps->worldHits > hitsBeforeHit);

        // Repeat true-LRU eviction test for 8 stars.
        for (unsigned i = 0; i < 6u; ++i) visitStar(starTargets[i], 32);
        assert(maps->starEvictions == 0u);
        for (unsigned i = 0; i < 6u; ++i) assert(maps->starReady(starTargets[i].id));
        const std::uint32_t sRowsPreTouch = maps->starBakeRowsTotal;
        visitStar(starTargets[0], 1);
        assert(maps->starBakeRowsTotal == sRowsPreTouch);
        visitStar(starTargets[6], 32);
        assert(maps->starEvictions == 1u);
        assert(maps->starReady(starTargets[0].id) && !maps->starReady(starTargets[1].id) && maps->starReady(starTargets[6].id));
        visitStar(starTargets[7], 32);
        assert(maps->starEvictions == 2u);
        assert(maps->starReady(starTargets[0].id) && !maps->starReady(starTargets[2].id) && maps->starReady(starTargets[7].id));

        // In-place invalidation when ensureTerrain() populates communities: slot reused with no duplicate BodyId.
        const WorldTarget& wt = worldTargets[0];
        const Vec outDir = unit(wt.center - wt.starCenter, {0, 0, 1});
        const SectorPos farPos = wt.center - outDir * (wt.radius + terrainPrepareDistance + 500.0f);
        Survey inv;
        inv.teleport(farPos, outDir);
        int wIdx = -1;
        for (unsigned i = 0; i < inv.activeWorldCount(); ++i)
            if (inv.world(i).id == wt.id) wIdx = static_cast<int>(i);
        assert(wIdx >= 0 && !inv.terrainPrepared(static_cast<unsigned>(wIdx)));

        auto invMaps = std::make_unique<SpaceMaps>();
        const auto invCam = makeCam(wt.center - outDir * (wt.radius + 520.0f), wt.center);
        drawSpace(inv, invCam, *invMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const int slotBefore = invMaps->findWorldSlot(wt.id);
        assert(slotBefore >= 0 && invMaps->worldReady(wt.id));

        inv.ensureTerrain(static_cast<unsigned>(wIdx));
        const std::uint32_t evictBefore = invMaps->worldEvictions;
        drawSpace(inv, invCam, *invMaps, frame.data());
        assert(invMaps->worldEvictions == evictBefore);
        assert(invMaps->findWorldSlot(wt.id) == slotBefore);
        int matchingSlots = 0;
        for (unsigned s = 0; s < SpaceMaps::worldCacheSlots; ++s) {
            if (invMaps->worldSlots[s].key.valid && invMaps->worldSlots[s].key.id == wt.id) ++matchingSlots;
        }
        assert(matchingSlots == 1);
        assert(!invMaps->worldReady(wt.id));
        for (int f = 1; f < 8; ++f) drawSpace(inv, invCam, *invMaps, frame.data());
        assert(invMaps->worldReady(wt.id));
        auto freshInv = std::make_unique<SpaceMaps>();
        for (int f = 0; f < 8; ++f) drawSpace(inv, invCam, *freshInv, frameC.data());
        assert(frame == frameC);
    }
}

void checkUniverseV3Persistence(View& view,
                                std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    static_assert(maxDiscoveryRecords == 64u);
    static_assert(minUniverseSaveBytes == 92u);
    static_assert(maxUniverseSaveBytes == 668u);

    auto patchCrc = [](std::uint8_t* buf, std::size_t len) {
        assert(len >= 4u);
        std::uint32_t crc = 0xffffffffu;
        for (std::size_t i = 0; i + 4u < len; ++i) {
            crc ^= static_cast<std::uint32_t>(buf[i]);
            for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
        crc = ~crc;
        buf[len - 4u] = static_cast<std::uint8_t>(crc & 0xffu);
        buf[len - 3u] = static_cast<std::uint8_t>((crc >> 8) & 0xffu);
        buf[len - 2u] = static_cast<std::uint8_t>((crc >> 16) & 0xffu);
        buf[len - 1u] = static_cast<std::uint8_t>((crc >> 24) & 0xffu);
    };
    auto putU32 = [](std::uint8_t* p, std::uint32_t v) {
        p[0] = static_cast<std::uint8_t>(v & 0xffu);
        p[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
        p[2] = static_cast<std::uint8_t>((v >> 16) & 0xffu);
        p[3] = static_cast<std::uint8_t>((v >> 24) & 0xffu);
    };
    auto putU64 = [](std::uint8_t* p, std::uint64_t v) {
        for (int i = 0; i < 8; ++i) p[i] = static_cast<std::uint8_t>((v >> (i * 8)) & 0xffu);
    };
    auto findProceduralWorld = [](std::uint64_t seed, SectorCoord base) -> std::pair<SectorCoord, BodyId> {
        for (std::int64_t step = 0; step < 500; ++step) {
            const SectorCoord c{base.x + step * 3, base.y - step * 2, base.z + step * 5};
            const SectorData sec = generateSector(seed, currentGenVersion, c);
            if (sec.hasSystem && sec.worldCount > 0u) return {c, sec.worlds[0].id};
        }
        assert(false);
        return {{0, 0, 0}, 0ull};
    };

    const std::uint64_t customSeed = 0x9e3779b97f4a7c15ull;

    // 1. Multi-sector save/restore round-trip (custom 64-bit seed, positive/negative distant sectors,
    //    multi-world discoveries, planet-fixed landing pose, visual parity, and hasLanding == false).
    {
        const auto wNeg = findProceduralWorld(customSeed, {-42000, 17500, -88000});
        const auto wPos = findProceduralWorld(customSeed, {100000, -50000, 75000});
        const auto wFar = findProceduralWorld(customSeed, {-123456, -78901, 23456});
        const BodyId copperId = makeBodyId({0, 0, 0}, 16u);

        Survey src(0, customSeed, currentGenVersion);
        auto landAtWorld = [&](SectorCoord sec, BodyId id, bool atHabitat, bool observeFull) {
            src.teleport({sec, {0.0f, 0.0f, 0.0f}});
            int idx = -1;
            for (unsigned i = 0; i < src.activeWorldCount(); ++i)
                if (src.world(i).id == id) idx = static_cast<int>(i);
            assert(idx >= 0);
            const unsigned u = static_cast<unsigned>(idx);
            src.ensureTerrain(u);
            Vec n{};
            if (atHabitat) {
                const auto& c = src.community(u, 0);
                const Vec e = unit(cross(c.normal, {0, 0, 1}), {1, 0, 0});
                n = unit(c.normal * src.world(u).radius + e * 9.0f);
            } else {
                // Pick a surface normal away from all communities.
                n = unit({-0.61f, -0.52f, 0.59f});
                for (int k = 0; k < 24; ++k) {
                    const float a = static_cast<float>(k) * 0.2617994f;
                    const Vec cand = unit({std::cos(a), -0.7f, std::sin(a)});
                    bool nearAny = false;
                    for (unsigned ci = 0; ci < src.communityCount(u); ++ci) {
                        if (dot(cand, src.community(u, ci).normal) > 0.96f) nearAny = true;
                    }
                    if (!nearAny) { n = cand; break; }
                }
            }
            const Vec wN = src.bodyToWorld(n, u);
            const Vec horiz = unit(cross(wN, std::abs(wN.z) < 0.9f ? Vec{0, 0, 1} : Vec{1, 0, 0}));
            const Vec approachFwd = unit(horiz * 0.45f - wN * 0.89f);
            src.teleport(src.surface(wN, u) + wN * (eyeHeight + 0.5f), approachFwd);
            for (int i = 0; i < 80 && src.mode() != Mode::walking; ++i) src.step(tick, {true, 0.0f, 0.0f});
            assert(src.mode() == Mode::walking && src.world().id == id);
            if (observeFull) {
                for (int i = 0; i < 650 && src.records() != 7u; ++i) src.step(tick, {});
            } else {
                src.step(tick, {});
            }
        };

        landAtWorld({0, 0, 0}, copperId, false, false);
        assert(src.worldRecords(copperId) == 1u);
        landAtWorld(wPos.first, wPos.second, true, true);
        assert(src.worldRecords(wPos.second) == 7u);
        landAtWorld(wFar.first, wFar.second, false, false);
        assert(src.worldRecords(wFar.second) == 1u);
        landAtWorld(wNeg.first, wNeg.second, true, true);
        assert(src.worldRecords(wNeg.second) == 7u);
        assert(src.discoveryCount() == 4u);

        UniverseSave exported{};
        src.exportSave(exported, true);
        assert(exported.universeSeed == customSeed);
        assert(exported.genVersion == currentGenVersion);
        assert(exported.hasLanding);
        assert(exported.landing.sector == src.world().homeSector);
        assert(exported.landing.worldId == wNeg.second);
        assert(exported.clockSeconds == src.clock());
        assert(exported.clockSeconds > 1.0);
        assert(exported.recordCount == 4u);

        std::uint8_t blob[maxUniverseSaveBytes]{};
        assert(encodeUniverseSave(exported, blob, minUniverseSaveBytes - 1u) == 0u);
        assert(encodeUniverseSave(exported, blob, minUniverseSaveBytes + 3u * 9u) == 0u);
        const std::size_t encodedLen = encodeUniverseSave(exported, blob, sizeof(blob));
        assert(encodedLen == minUniverseSaveBytes + 4u * 9u);

        UniverseSave decoded{};
        assert(decodeUniverseSave(blob, encodedLen, decoded));
        assert(decoded.universeSeed == exported.universeSeed);
        assert(decoded.genVersion == exported.genVersion);
        assert(decoded.hasLanding == exported.hasLanding);
        assert(decoded.landing.sector == exported.landing.sector);
        assert(decoded.landing.worldId == exported.landing.worldId);
        assert(decoded.clockSeconds == exported.clockSeconds);
        assert(decoded.recordCount == 4u);
        for (unsigned i = 0; i < 4u; ++i) {
            assert(decoded.recordIds[i] == exported.recordIds[i]);
            assert(decoded.recordFlags[i] == exported.recordFlags[i]);
        }

        Survey restored;
        assert(restored.loadSave(decoded));
        assert(restored.universeSeed() == customSeed);
        assert(restored.genVersion() == currentGenVersion);
        assert(restored.clock() == src.clock());
        assert(restored.sector() == src.sector());
        assert(restored.world().id == wNeg.second);
        assert(restored.mode() == Mode::walking);
        assert(magnitude(restored.position() - src.position()) < 0.001f);
        assert(dot(restored.forward(), src.forward()) > 0.99999f);
        assert(std::abs(restored.altitude() - eyeHeight) < 0.01f);
        assert(restored.discoveryCount() == 4u);
        assert(restored.worldRecords(copperId) == 1u);
        assert(restored.worldRecords(wPos.second) == 7u);
        assert(restored.worldRecords(wFar.second) == 1u);
        assert(restored.worldRecords(wNeg.second) == 7u);

        std::vector<std::uint16_t> frameB(width * height), depthB(width * height);
        view.draw(restored, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        assert(std::count_if(depth.begin(), depth.end(), [](auto z) { return z > 0; }) > width * height / 4);
        // Loading the same decoded blob into a fresh Survey + View renders bit-identically.
        Survey secondRestored;
        assert(secondRestored.loadSave(decoded));
        auto freshSpace = std::make_unique<SpaceMaps>();
        auto freshView = std::make_unique<View>(*freshSpace);
        freshView->draw(secondRestored, frameB.data(), depthB.data(), true);
        assert(frame == frameB && depth == depthB);
        // Re-exporting and reloading a restored session stays locked to the exact site within float precision.
        UniverseSave rtSave{}, rtDecoded{};
        restored.exportSave(rtSave, true);
        const std::size_t rtLen = encodeUniverseSave(rtSave, blob, sizeof(blob));
        assert(rtLen == encodedLen && decodeUniverseSave(blob, rtLen, rtDecoded));
        Survey rtRestored;
        assert(rtRestored.loadSave(rtDecoded));
        assert(rtRestored.sector() == restored.sector() && rtRestored.world().id == restored.world().id);
        assert(magnitude(rtRestored.position() - restored.position()) < 0.002f);
        assert(dot(rtRestored.forward(), restored.forward()) > 0.99999f);

        // Valid save without a landing pose restores seed, clock, and discoveries at starting orbit above live Copper Canyon.
        UniverseSave orbitSave{};
        src.exportSave(orbitSave, false);
        assert(!orbitSave.hasLanding && orbitSave.recordCount == 4u);
        assert(orbitSave.clockSeconds == src.clock());
        const std::size_t orbitLen = encodeUniverseSave(orbitSave, blob, sizeof(blob));
        assert(orbitLen == minUniverseSaveBytes + 4u * 9u);
        UniverseSave orbitDecoded{};
        assert(decodeUniverseSave(blob, orbitLen, orbitDecoded) && !orbitDecoded.hasLanding);
        assert(orbitDecoded.clockSeconds == orbitSave.clockSeconds);
        Survey orbitRestored;
        assert(orbitRestored.loadSave(orbitDecoded));
        assert(orbitRestored.universeSeed() == customSeed);
        assert(orbitRestored.clock() == orbitSave.clockSeconds);
        assert(orbitRestored.mode() == Mode::flying);
        assert(orbitRestored.world().id == copperId);
        const SectorPos liveStartSite = orbitRestored.world().center +
                                        orbitRestored.bodyToWorld(orbitRestored.world().site, orbitRestored.planet());
        const SectorPos expectedPos = liveStartSite + up * 125.0f + Vec{0, 0, -170.0f};
        assert(magnitude(orbitRestored.position() - expectedPos) < 0.01f);
        assert(orbitRestored.discoveryCount() == 4u);
        assert(orbitRestored.worldRecords(wPos.second) == 7u);
        assert(orbitRestored.worldRecords(wNeg.second) == 7u);
    }

    // 2. 64-entry LRU discovery table capacity, touch promotion, revision stability, and max-size blob.
    {
        std::vector<std::pair<SectorCoord, BodyId>> worlds;
        for (std::int64_t sx = 1; sx < 5000 && worlds.size() < 70u; ++sx) {
            const SectorData sec = generateSector(customSeed, currentGenVersion, {sx * 2, -sx, sx * 3});
            if (!sec.hasSystem) continue;
            for (unsigned wi = 0; wi < sec.worldCount && worlds.size() < 70u; ++wi) {
                if (!isLandableWorld(sec.worlds[wi].kind)) continue;
                worlds.push_back({sec.worlds[wi].center.sector, sec.worlds[wi].id});
            }
        }
        assert(worlds.size() == 70u);

        Survey lru(0, customSeed, currentGenVersion);
        auto touchWorld = [&](const std::pair<SectorCoord, BodyId>& w) {
            lru.teleport({w.first, {0.0f, 0.0f, 0.0f}});
            int idx = -1;
            for (unsigned i = 0; i < lru.activeWorldCount(); ++i)
                if (lru.world(i).id == w.second) idx = static_cast<int>(i);
            assert(idx >= 0);
            const unsigned u = static_cast<unsigned>(idx);
            lru.ensureTerrain(u);
            Vec n = unit({0.4f, 0.7f, -0.58f});
            for (int k = 0; k < 24; ++k) {
                const float a = static_cast<float>(k) * 0.2617994f;
                const Vec cand = unit({std::cos(a), -0.7f, std::sin(a)});
                bool nearAny = false;
                for (unsigned ci = 0; ci < lru.communityCount(u); ++ci) {
                    if (dot(cand, lru.community(u, ci).normal) > 0.96f) nearAny = true;
                }
                if (!nearAny) { n = cand; break; }
            }
            const Vec wN = lru.bodyToWorld(n, u);
            const Vec horiz = unit(cross(wN, std::abs(wN.z) < 0.9f ? Vec{0, 0, 1} : Vec{1, 0, 0}));
            const Vec approachFwd = unit(horiz * 0.45f - wN * 0.89f);
            lru.teleport(lru.surface(wN, u) + wN * (eyeHeight + 0.5f), approachFwd);
            for (int i = 0; i < 80 && lru.mode() != Mode::walking; ++i) lru.step(tick, {true, 0.0f, 0.0f});
            assert(lru.mode() == Mode::walking && lru.world().id == w.second);
        };

        for (unsigned i = 0; i < maxDiscoveryRecords; ++i) {
            const std::uint32_t revBefore = lru.discoveryRevision();
            touchWorld(worlds[i]);
            assert(lru.discoveryCount() == i + 1u);
            assert(lru.discoveryRevision() == revBefore + 1u);
        }

        // Re-landing on the current MRU entry without new flags must not bump discoveryRevision().
        const std::uint32_t revMru = lru.discoveryRevision();
        touchWorld(worlds[63]);
        assert(lru.discoveryRevision() == revMru);

        // Touching world #0 promotes it from index 0 (LRU) to index 63 (MRU).
        touchWorld(worlds[0]);
        assert(lru.discoveryRevision() == revMru + 1u);
        assert(lru.discoveryRecord(63).worldId == worlds[0].second);
        assert(lru.discoveryRecord(0).worldId == worlds[1].second);

        // Landing on 6 more worlds evicts worlds 1..6 while keeping promoted world #0.
        for (unsigned i = 64u; i < 70u; ++i) touchWorld(worlds[i]);
        assert(lru.discoveryCount() == maxDiscoveryRecords);
        assert(lru.worldRecords(worlds[0].second) == 1u);
        for (unsigned i = 1u; i <= 6u; ++i) assert(lru.worldRecords(worlds[i].second) == 0u);
        for (unsigned i = 7u; i < 70u; ++i) assert(lru.worldRecords(worlds[i].second) == 1u);

        UniverseSave fullSave{};
        lru.exportSave(fullSave, true);
        std::uint8_t blob[maxUniverseSaveBytes]{};
        const std::size_t n = encodeUniverseSave(fullSave, blob, sizeof(blob));
        assert(n == maxUniverseSaveBytes);
        UniverseSave decoded{};
        assert(decodeUniverseSave(blob, n, decoded));
        assert(decoded.recordCount == maxDiscoveryRecords);
        Survey reloaded;
        assert(reloaded.loadSave(decoded));
        assert(reloaded.discoveryCount() == maxDiscoveryRecords);
        assert(reloaded.worldRecords(worlds[0].second) == 1u);
        assert(reloaded.worldRecords(worlds[1].second) == 0u);
        assert(reloaded.worldRecords(worlds[69].second) == 1u);
        assert(reloaded.world().id == worlds[69].second);
    }

    // 3. Blank, legacy ("records", "parking-v1", "parking-v2"), and corrupt/malformed blobs must be
    //    cleanly rejected without mutating destination UniverseSave or Survey state.
    {
        Survey valid(0, customSeed, currentGenVersion);
        const Vec n0 = unit(valid.world(0).site);
        const Vec e0 = unit(cross(n0, {0, 0, 1}), {1, 0, 0});
        valid.teleport(valid.surface(n0, 0) + n0 * (eyeHeight + 0.5f), unit(e0 * 0.45f - n0 * 0.89f));
        for (int i = 0; i < 80 && valid.mode() != Mode::walking; ++i) valid.step(tick, {true, 0.0f, 0.0f});
        assert(valid.mode() == Mode::walking && valid.discoveryCount() == 1u);
        UniverseSave validSave{};
        valid.exportSave(validSave, true);
        std::uint8_t validBlob[maxUniverseSaveBytes]{};
        const std::size_t validLen = encodeUniverseSave(validSave, validBlob, sizeof(validBlob));
        assert(validLen == minUniverseSaveBytes + 9u);

        UniverseSave sentinel = validSave;
        const auto assertSentinelUntouched = [&]() {
            assert(sentinel.universeSeed == validSave.universeSeed);
            assert(sentinel.genVersion == validSave.genVersion);
            assert(sentinel.hasLanding == validSave.hasLanding);
            assert(sentinel.landing.worldId == validSave.landing.worldId);
            assert(sentinel.clockSeconds == validSave.clockSeconds);
            assert(sentinel.recordCount == validSave.recordCount);
            assert(sentinel.recordIds[0] == validSave.recordIds[0]);
            assert(sentinel.recordFlags[0] == validSave.recordFlags[0]);
        };

        // Blank & legacy NVS blobs ("records", "parking-v1", "parking-v2", "universe-v2").
        const std::uint8_t legacyRecords[1]{0x3fu};
        const std::uint8_t legacyParkingV1[28]{};
        const std::uint8_t legacyParkingV2[64]{};
        std::uint8_t legacyUniverseV2[84]{};
        putU32(legacyUniverseV2 + 0, 0x32554446u); // "FDU2"
        putU32(legacyUniverseV2 + 4, 2u);
        patchCrc(legacyUniverseV2, sizeof(legacyUniverseV2));
        assert(!decodeUniverseSave(nullptr, 0u, sentinel));
        assert(!decodeUniverseSave(validBlob, 0u, sentinel));
        assert(!decodeUniverseSave(legacyRecords, sizeof(legacyRecords), sentinel));
        assert(!decodeUniverseSave(legacyParkingV1, sizeof(legacyParkingV1), sentinel));
        assert(!decodeUniverseSave(legacyParkingV2, sizeof(legacyParkingV2), sentinel));
        assert(!decodeUniverseSave(legacyUniverseV2, sizeof(legacyUniverseV2), sentinel));
        assert(!decodeUniverseSave(validBlob, minUniverseSaveBytes - 1u, sentinel));
        assert(!decodeUniverseSave(validBlob, validLen - 1u, sentinel));
        assert(!decodeUniverseSave(validBlob, validLen + 1u, sentinel));
        std::vector<std::uint8_t> oversized(maxUniverseSaveBytes + 1u, 0u);
        assert(!decodeUniverseSave(oversized.data(), oversized.size(), sentinel));
        assertSentinelUntouched();

        // Single-bit CRC flip across header, clockSeconds, payload, and CRC trailer.
        for (std::size_t pos : {std::size_t{0}, std::size_t{16}, std::size_t{80}, std::size_t{88}, validLen - 1u}) {
            std::vector<std::uint8_t> bad(validBlob, validBlob + validLen);
            bad[pos] ^= 0x01u;
            assert(!decodeUniverseSave(bad.data(), bad.size(), sentinel));
            assertSentinelUntouched();
        }

        // Valid-CRC semantic rejections in decodeUniverseSave.
        auto testBadWire = [&](auto mutate) {
            std::vector<std::uint8_t> bad(validBlob, validBlob + validLen);
            mutate(bad);
            patchCrc(bad.data(), bad.size());
            assert(!decodeUniverseSave(bad.data(), bad.size(), sentinel));
            assertSentinelUntouched();
        };
        auto putF64 = [&](std::uint8_t* p, double v) {
            std::uint64_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            putU64(p, bits);
        };
        testBadWire([&](auto& b) { putU32(b.data() + 0, universeSaveMagic ^ 1u); }); // bad magic
        testBadWire([&](auto& b) { putU32(b.data() + 4, 2u); });                     // old version
        testBadWire([&](auto& b) { putU32(b.data() + 4, 4u); });                     // future version
        testBadWire([&](auto& b) { putU32(b.data() + 16, currentGenVersion + 1u); });// genVersion mismatch
        testBadWire([&](auto& b) { b[20] = 0x02u; });                                // reserved flag bit
        testBadWire([&](auto& b) { b[21] = static_cast<std::uint8_t>(maxDiscoveryRecords + 1u); }); // >64 count
        testBadWire([&](auto& b) { b[22] = 0x01u; });                                // reserved header byte
        testBadWire([&](auto& b) { putU64(b.data() + 48, 0ull); });                  // hasLanding with worldId==0
        testBadWire([&](auto& b) { putU32(b.data() + 56, 0x7fc00000u); });           // NaN normal.x
        testBadWire([&](auto& b) {
            putU32(b.data() + 56, 0u); putU32(b.data() + 60, 0u); putU32(b.data() + 64, 0u);
        });                                                                          // zero normal
        testBadWire([&](auto& b) {
            std::memcpy(b.data() + 68, b.data() + 56, 12u);
        });                                                                          // collinear forward == normal
        testBadWire([&](auto& b) { putF64(b.data() + 80, -0.5); });                  // negative clockSeconds
        testBadWire([&](auto& b) { putF64(b.data() + 80, std::numeric_limits<double>::quiet_NaN()); });
        testBadWire([&](auto& b) { putF64(b.data() + 80, std::numeric_limits<double>::infinity()); });
        testBadWire([&](auto& b) { putF64(b.data() + 80, maxSavedClockSeconds * 2.0); });
        testBadWire([&](auto& b) { putU64(b.data() + 88, 0ull); });                  // zero discovery BodyId
        testBadWire([&](auto& b) { b[96] = 0u; });                                   // zero discovery flags
        testBadWire([&](auto& b) { b[96] = 8u; });                                   // out-of-range discovery flags

        // Duplicate discovery BodyId with valid CRC.
        {
            std::vector<std::uint8_t> dup(minUniverseSaveBytes + 2u * 9u, 0u);
            std::memcpy(dup.data(), validBlob, 88u);
            dup[21] = 2u;
            std::memcpy(dup.data() + 88u, validBlob + 88u, 9u);
            std::memcpy(dup.data() + 97u, validBlob + 88u, 9u);
            patchCrc(dup.data(), dup.size());
            assert(!decodeUniverseSave(dup.data(), dup.size(), sentinel));
            assertSentinelUntouched();
        }

        // Survey::loadSave atomic rejection: target Survey remains untouched on failure.
        const SectorPos beforePos = valid.position();
        const BodyId beforeWorld = valid.world().id;
        const unsigned beforeDisc = valid.discoveryCount();
        const std::uint32_t beforeRev = valid.discoveryRevision();
        const double beforeClock = valid.clock();

        UniverseSave badGen = validSave;
        badGen.genVersion = currentGenVersion + 1u;
        assert(!valid.loadSave(badGen));

        UniverseSave badClock = validSave;
        badClock.clockSeconds = -1.0;
        assert(encodeUniverseSave(badClock, validBlob, sizeof(validBlob)) == 0u);
        assert(!valid.loadSave(badClock));
        badClock.clockSeconds = std::numeric_limits<double>::quiet_NaN();
        assert(encodeUniverseSave(badClock, validBlob, sizeof(validBlob)) == 0u);
        assert(!valid.loadSave(badClock));

        UniverseSave missingWorld = validSave;
        missingWorld.landing.worldId = 0xdeadbeefcafebabeull;
        assert(!valid.loadSave(missingWorld));

        UniverseSave badCount = validSave;
        badCount.recordCount = maxDiscoveryRecords + 1u;
        assert(!valid.loadSave(badCount));

        UniverseSave dupStruct = validSave;
        dupStruct.recordCount = 2u;
        dupStruct.recordIds[1] = dupStruct.recordIds[0];
        dupStruct.recordFlags[1] = 1u;
        assert(!valid.loadSave(dupStruct));

        assert(valid.universeSeed() == customSeed);
        assert(valid.world().id == beforeWorld);
        assert(valid.clock() == beforeClock);
        assert(magnitude(valid.position() - beforePos) == 0.0f);
        assert(valid.discoveryCount() == beforeDisc);
        assert(valid.discoveryRevision() == beforeRev);
    }
}

void checkPlanetaryRotationAndOrbits(SpaceMaps& space, View& view,
                                     std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    constexpr double twoPiD = 6.28318530717958647692;
    const SectorCoord originSec{0, 0, 0};
    const SectorCoord glacierSec{1, 0, 1};
    std::vector<std::uint16_t> frameB(width * height), depthB(width * height);
    std::vector<std::uint16_t> frameC(width * height), depthC(width * height);

    // 1. t = 0 exact parity, full-orbit sector confinement, 2-planet radial clearance, curated orbit safety,
    //    and yellowG free rotation vs redM tidal locking across curated + 512 procedural sectors.
    {
        const Survey s0;
        assert(s0.clock() == 0.0);
        const auto& copper = s0.world(requireWorldById(s0, curatedCopperId));
        const auto& saffron = s0.world(requireWorldById(s0, curatedRingedId));
        const auto& glacier = s0.world(requireWorldById(s0, curatedGlacierId));
        assert(copper.homeSector == originSec);
        assert(copper.center.sector == originSec);
        assert(copper.center.local.x == 0.0f && copper.center.local.y == 0.0f && copper.center.local.z == 0.0f);
        assert(!copper.tidallyLocked);
        assert(std::abs(copper.orbitRate - static_cast<float>(twoPiD / 900.0)) < 1e-5f);
        assert(std::abs(copper.spinRate - static_cast<float>(twoPiD / 240.0)) < 1e-5f);

        assert(saffron.homeSector == originSec);
        assert(saffron.kind == WorldKind::gasGiant && hasWorldRings(saffron));
        assert(!saffron.tidallyLocked);
        assert(std::abs(saffron.orbitRate - static_cast<float>(twoPiD / 1140.0)) < 1e-5f);
        assert(std::abs(saffron.spinRate - static_cast<float>(twoPiD / 180.0)) < 1e-5f);

        assert(glacier.homeSector == glacierSec);
        assert(glacier.tidallyLocked && glacier.spinRate == glacier.orbitRate);
        assert(std::abs(glacier.orbitRate - static_cast<float>(twoPiD / 720.0)) < 1e-5f);

        // Curated planets (including Saffron Ring's outer ring edge) never collide with each other,
        // either host star's exclusion zone, or the dust cloud.
        const SectorPos amberC = s0.star(0).center;
        const SectorPos emberC = s0.star(1).center;
        const SectorPos dustC = s0.dust();
        for (int k = 0; k < 72; ++k) {
            const float a0 = static_cast<float>(k) * static_cast<float>(twoPiD / 72.0);
            const SectorPos p0 = normalize(amberC + copper.orbitRight * std::cos(a0) + copper.orbitForward * std::sin(a0));
            const SectorPos pR = normalize(amberC + saffron.orbitRight * std::cos(a0) + saffron.orbitForward * std::sin(a0));
            assert(magnitude(p0 - amberC) > s0.star(0).exclusionRadius + copper.radius + 5000.0f);
            assert(magnitude(p0 - emberC) > s0.star(1).exclusionRadius + copper.radius + 5000.0f);
            assert(magnitude(p0 - dustC) > dustRadius + copper.radius + 600.0f);
            assert(magnitude(pR - amberC) > s0.star(0).exclusionRadius + saffron.ringOuterRadius + 5000.0f);
            assert(magnitude(pR - emberC) > s0.star(1).exclusionRadius + saffron.ringOuterRadius + 5000.0f);
            assert(magnitude(pR - dustC) > dustRadius + saffron.ringOuterRadius + 1000.0f);
            for (int j = 0; j < 72; ++j) {
                const float a1 = static_cast<float>(j) * static_cast<float>(twoPiD / 72.0);
                const SectorPos p1 = normalize(emberC + glacier.orbitRight * std::cos(a1) + glacier.orbitForward * std::sin(a1));
                const SectorPos p0j = normalize(amberC + copper.orbitRight * std::cos(a1) + copper.orbitForward * std::sin(a1));
                if (k == 0) {
                    assert(magnitude(p1 - emberC) > s0.star(1).exclusionRadius + glacier.radius + 5000.0f);
                    assert(magnitude(p1 - amberC) > s0.star(0).exclusionRadius + glacier.radius + 5000.0f);
                    assert(magnitude(p1 - dustC) > dustRadius + glacier.radius + 600.0f);
                }
                assert(magnitude(p0 - p1) > copper.radius + glacier.radius + 1000.0f);
                assert(magnitude(pR - p0j) > saffron.ringOuterRadius + copper.radius + 1000.0f);
                assert(magnitude(pR - p1) > saffron.ringOuterRadius + glacier.radius + 1000.0f);
            }
        }

        // Curated orbits (including Saffron Ring's outer ring edge and curated moons Ash Moon / Ivory Moon)
        // stay > 1 km clear of the full procedural star+planet+ring+moon envelope
        // (star in [-1400,+1400]^3, outer reach <= 14900 m) of every non-suppressed neighbor sector.
        const auto checkNeighborEnvelopeClearance = [](const SectorPos& starC, const World& w, float extraExt) {
            const float bodyExt = std::max({w.radius, w.ringOuterRadius, extraExt});
            for (int k = 0; k < 72; ++k) {
                const float ang = static_cast<float>(k) * static_cast<float>(twoPiD / 72.0);
                const SectorPos p = normalize(starC + w.orbitRight * std::cos(ang) + w.orbitForward * std::sin(ang));
                for (int sz = -2; sz <= 2; ++sz) {
                    for (int sy = -2; sy <= 2; ++sy) {
                        for (int sx = -2; sx <= 2; ++sx) {
                            const int dOrigin = std::abs(sx) + std::abs(sy) + std::abs(sz);
                            const int dGlacier = std::abs(sx - 1) + std::abs(sy) + std::abs(sz - 1);
                            if (dOrigin <= 1 || dGlacier <= 1) continue;
                            const Vec rel = p - SectorPos{{sx, sy, sz}, {0.0f, 0.0f, 0.0f}};
                            const Vec closestStar{
                                std::clamp(rel.x, -1400.0f, 1400.0f),
                                std::clamp(rel.y, -1400.0f, 1400.0f),
                                std::clamp(rel.z, -1400.0f, 1400.0f),
                            };
                            assert(magnitude(rel - closestStar) - 14900.0f - bodyExt > 1000.0f);
                        }
                    }
                }
            }
        };
        checkNeighborEnvelopeClearance(amberC, copper, 920.0f + 42.0f);
        checkNeighborEnvelopeClearance(amberC, saffron, 1240.0f + 48.0f);
        checkNeighborEnvelopeClearance(emberC, glacier, 0.0f);

        // Regression: find a universe seed that places a procedural ringed gas-giant system in diagonal
        // neighbor (-1,0,1) under currentGenVersion and verify Saffron Ring (+ Ivory Moon) clears it.
        SectorData diagNeighbor{};
        for (std::uint64_t probe = 1; probe < 50000; ++probe) {
            const SectorData cand = generateSector(probe, currentGenVersion, {-1, 0, 1});
            if (cand.hasSystem && cand.worldCount == 2u && cand.worlds[1].kind == WorldKind::gasGiant &&
                cand.worlds[1].ringOuterRadius > cand.worlds[1].ringInnerRadius) {
                diagNeighbor = cand;
                break;
            }
        }
        assert(diagNeighbor.hasSystem);
        const float saffronSysExt = 1240.0f + 48.0f;
        for (int k = 0; k < 72; ++k) {
            const float a0 = static_cast<float>(k) * static_cast<float>(twoPiD / 72.0);
            const SectorPos pR = normalize(amberC + saffron.orbitRight * std::cos(a0) + saffron.orbitForward * std::sin(a0));
            assert(magnitude(pR - diagNeighbor.star.center) >
                   diagNeighbor.star.exclusionRadius + saffronSysExt + 1000.0f);
            for (unsigned wi = 0; wi < diagNeighbor.worldCount; ++wi) {
                const auto& nw = diagNeighbor.worlds[wi];
                float nExt = std::max(nw.radius, nw.ringOuterRadius);
                for (unsigned mi = 0; mi < diagNeighbor.moonCount; ++mi) {
                    if (diagNeighbor.moons[mi].parentWorldIndex == wi) {
                        nExt = std::max(nExt, diagNeighbor.moons[mi].orbitRadius + diagNeighbor.moons[mi].radius);
                    }
                }
                for (int j = 0; j < 36; ++j) {
                    const float a1 = static_cast<float>(j) * static_cast<float>(twoPiD / 36.0);
                    const SectorPos pN = normalize(diagNeighbor.star.center +
                                                   nw.orbitRight * std::cos(a1) +
                                                   nw.orbitForward * std::sin(a1));
                    assert(magnitude(pR - pN) > saffronSysExt + nExt + 1000.0f);
                }
            }
        }

        // Scan an 8x8x8 distant procedural block (512 sectors) for orbit confinement, separation & tidal lock.
        const SectorCoord blockOrigin{99996, -50004, 74996};
        unsigned checkedYellow = 0, checkedRed = 0, checkedTwoWorld = 0;
        for (int dz = 0; dz < 8; ++dz) {
            for (int dy = 0; dy < 8; ++dy) {
                for (int dx = 0; dx < 8; ++dx) {
                    const SectorCoord c{blockOrigin.x + dx, blockOrigin.y + dy, blockOrigin.z + dz};
                    const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                    if (!sec.hasSystem) continue;
                    const bool yellow = sec.star.kind == StarKind::yellowG;
                    for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
                        const auto& w = sec.worlds[wi];
                        assert(w.homeSector == c);
                        assert(w.orbitRadius >= 10450.0f - 1.0f && w.orbitRadius <= 13400.0f + 1.0f);
                        assert(std::abs(magnitude(w.orbitRight) - w.orbitRadius) < 0.05f);
                        assert(std::abs(magnitude(w.orbitForward) - w.orbitRadius) < 0.05f);
                        assert(std::abs(dot(w.orbitRight, w.orbitForward)) < 1e-3f * w.orbitRadius * w.orbitRadius);
                        assert(std::asin(w.radius / w.orbitRadius) <
                               (w.kind == WorldKind::gasGiant ? 0.042f : 0.035f));
                        if (yellow || w.kind == WorldKind::gasGiant) {
                            assert(!w.tidallyLocked && w.spinRate > w.orbitRate);
                            if (yellow) ++checkedYellow;
                        } else {
                            assert(w.tidallyLocked && w.spinRate == w.orbitRate && w.orbitRate > 0.0f);
                            ++checkedRed;
                        }
                        float extent = std::max(w.radius, w.ringOuterRadius);
                        for (unsigned mi = 0; mi < sec.moonCount; ++mi) {
                            if (sec.moons[mi].parentWorldIndex == wi) {
                                extent = std::max(extent, sec.moons[mi].orbitRadius + sec.moons[mi].radius);
                            }
                        }
                        for (int k = 0; k < 36; ++k) {
                            const float ang = static_cast<float>(k) * static_cast<float>(twoPiD / 36.0);
                            const SectorPos p = normalize(sec.star.center + w.orbitRight * std::cos(ang) +
                                                          w.orbitForward * std::sin(ang));
                            assert(p.sector == c);
                            assert(std::abs(p.local.x) + extent < halfSector &&
                                   std::abs(p.local.y) + extent < halfSector &&
                                   std::abs(p.local.z) + extent < halfSector);
                        }
                    }
                    if (sec.worldCount == 2u) {
                        const float radialSep = std::abs(sec.worlds[1].orbitRadius - sec.worlds[0].orbitRadius);
                        assert(radialSep >= 2450.0f - 1.0f);
                        float innerReach = sec.worlds[0].radius;
                        float outerReach = std::max(sec.worlds[1].radius, sec.worlds[1].ringOuterRadius);
                        for (unsigned mi = 0; mi < sec.moonCount; ++mi) {
                            const auto& sm = sec.moons[mi];
                            if (sm.parentWorldIndex == 0u) innerReach = std::max(innerReach, sm.orbitRadius + sm.radius);
                            if (sm.parentWorldIndex == 1u) outerReach = std::max(outerReach, sm.orbitRadius + sm.radius);
                        }
                        assert(radialSep - innerReach - outerReach > 300.0f);
                        ++checkedTwoWorld;
                    }
                }
            }
        }
        assert(checkedYellow >= 8u && checkedRed >= 8u && checkedTwoWorld >= 4u);
    }

    // 2. Free G-type rotation vs M-dwarf tidal locking (curated + procedural redM) & orbital visual rotation.
    {
        auto surveyAtClock = [](double clockSec, SectorCoord teleportSec) {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = clockSec;
            Survey s;
            assert(s.loadSave(sv));
            if (teleportSec != SectorCoord{0, 0, 0}) {
                s.teleport({teleportSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            }
            return s;
        };

        // Copper Canyon (yellowG): synodic solar day = 1 / (1/240 - 1/900) = 327.27 s;
        // starLightBody sweeps to the opposite hemisphere at half a solar day and orbital surface visibly rotates.
        const Survey c0 = surveyAtClock(0.0, {0, 0, 0});
        const Survey c60 = surveyAtClock(60.0, {0, 0, 0});
        const Survey cHalfDay = surveyAtClock(163.64, {0, 0, 0});
        const Survey cFullDay = surveyAtClock(327.27, {0, 0, 0});
        assert(dot(c0.starLightBody(0), cHalfDay.starLightBody(0)) < -0.70f);
        assert(dot(c0.starLightBody(0), cFullDay.starLightBody(0)) > 0.70f);
        auto makeOrbitCam = [](const Survey& s, unsigned wi) {
            const auto& w = s.world(wi);
            const Vec sun = s.starLight(wi);
            const Vec side = unit(cross({0.0f, 1.0f, 0.0f}, sun), {1.0f, 0.0f, 0.0f});
            const Vec offset = unit(sun * 0.72f + side * 0.69f) * (w.radius + 540.0f);
            const SectorPos camPos = w.center + offset;
            const Vec fwd = unit(w.center - camPos);
            const Vec right = unit(cross({0.0f, 1.0f, 0.0f}, fwd), {1.0f, 0.0f, 0.0f});
            return scene::Camera{camPos, fwd, right, cross(fwd, right)};
        };
        drawSpace(c0, makeOrbitCam(c0, 0), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(c60, makeOrbitCam(c60, 0), space, frameB.data(), {}, nullptr, SpaceBakeMode::full);
        int rotatedPx = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++rotatedPx;
        }
        assert(rotatedPx > 3000);

        // Glacier Basin (curated redM): tidally locked over full 720 s orbit — subsolar longitude stays locked
        // within < 6 deg (with natural obliquity libration) while world-space starLight flips 180 deg.
        auto horizDir = [](Vec v) { return unit({v.x, 0.0f, v.z}, {1.0f, 0.0f, 0.0f}); };
        const BodyId glacierId = makeBodyId({1, 0, 1}, 16u);
        const Survey g0 = surveyAtClock(0.0, {1, 0, 1});
        const int g0Idx = findWorldById(g0, glacierId);
        assert(g0Idx >= 0);
        const Vec g0BodyLight = g0.starLightBody(static_cast<unsigned>(g0Idx));
        const Vec g0WorldLight = g0.starLight(static_cast<unsigned>(g0Idx));
        for (int k = 1; k <= 24; ++k) {
            const double t = 720.0 * static_cast<double>(k) / 24.0;
            const Survey gt = surveyAtClock(t, {1, 0, 1});
            const int gi = findWorldById(gt, glacierId);
            assert(gi >= 0);
            const Vec gBody = gt.starLightBody(static_cast<unsigned>(gi));
            assert(dot(gBody, g0BodyLight) > 0.55f);
            assert(dot(horizDir(gBody), horizDir(g0BodyLight)) > 0.995f);
            if (k == 12) assert(dot(gt.starLight(static_cast<unsigned>(gi)), g0WorldLight) < -0.95f);
        }

        // Procedural redM world: tidally locked across full orbit even with procedural orbital inclination.
        SectorCoord redSec{};
        BodyId redId = 0ull;
        float redPeriod = 0.0f;
        for (int dz = -8; dz <= 8 && redId == 0ull; ++dz) {
            for (int dx = -8; dx <= 8 && redId == 0ull; ++dx) {
                const SectorCoord c{50 + dx, 10, -40 + dz};
                const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                if (sec.hasSystem && sec.star.kind == StarKind::redM && sec.worldCount > 0u &&
                    isLandableWorld(sec.worlds[0].kind)) {
                    redSec = c;
                    redId = sec.worlds[0].id;
                    redPeriod = static_cast<float>(twoPiD) / sec.worlds[0].orbitRate;
                }
            }
        }
        assert(redId != 0ull && redPeriod > 100.0f);
        const Survey r0 = surveyAtClock(0.0, redSec);
        const int r0Idx = findWorldById(r0, redId);
        assert(r0Idx >= 0);
        const Vec r0BodyLight = r0.starLightBody(static_cast<unsigned>(r0Idx));
        const Vec r0WorldLight = r0.starLight(static_cast<unsigned>(r0Idx));
        for (int k = 1; k <= 24; ++k) {
            const Survey rt = surveyAtClock(static_cast<double>(redPeriod) * static_cast<double>(k) / 24.0, redSec);
            const int ri = findWorldById(rt, redId);
            assert(ri >= 0);
            const Vec rBody = rt.starLightBody(static_cast<unsigned>(ri));
            assert(dot(rBody, r0BodyLight) > 0.50f);
            assert(dot(horizDir(rBody), horizDir(r0BodyLight)) > 0.99f);
            if (k == 12) assert(dot(rt.starLight(static_cast<unsigned>(ri)), r0WorldLight) < -0.95f);
        }
    }

    // 3. Zero SpaceMaps re-bakes and zero TerrainCache clears under continuous rotation & orbits,
    //    plus bit-exact serial / parallel / reverse-order / SRAM-banded / direct parity at clock > 0.
    {
        Survey orbit;
        auto camForOrbit = [&]() {
            const auto& w = orbit.world(0);
            const SectorPos p = w.center + Vec{0.0f, 120.0f, -(w.radius + 540.0f)};
            const Vec fwd = unit(w.center - p);
            const Vec right = unit(cross({0.0f, 1.0f, 0.0f}, fwd), {1.0f, 0.0f, 0.0f});
            return scene::Camera{p, fwd, right, cross(fwd, right)};
        };
        drawSpace(orbit, camForOrbit(), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const std::uint32_t bakeRowsBefore = space.worldBakeRowsTotal;
        for (int burst = 0; burst < 6; ++burst) {
            for (int i = 0; i < 125; ++i) orbit.step(tick, {});
            drawSpace(orbit, camForOrbit(), space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        }
        assert(space.worldBakeRowsTotal == bakeRowsBefore);

        Survey walk;
        const Vec n0 = unit(walk.world(0).site);
        const Vec e0 = unit(cross(n0, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
        assert(walk.restore(makePose(walk, 0, walk.surface(n0, 0) + n0 * eyeHeight, e0)));
        view.draw(walk, frame.data(), depth.data(), true);
        const std::uint32_t clearsBefore = view.terrainCacheClears();
        for (int burst = 0; burst < 12; ++burst) {
            for (int i = 0; i < 250; ++i) walk.step(tick, {});
            view.draw(walk, frame.data(), depth.data(), true);
        }
        assert(walk.clock() >= 119.5);
        assert(view.terrainCacheClears() == clearsBefore);

        // Non-zero spin & orbit parity across serial, dual-core, reverse-order, SRAM-banded, and direct paths.
        UniverseSave paritySave{};
        paritySave.universeSeed = defaultUniverseSeed;
        paritySave.genVersion = currentGenVersion;
        paritySave.clockSeconds = 73.6;
        Survey rotated;
        assert(rotated.loadSave(paritySave));
        const Vec rn = unit(rotated.bodyToWorld(rotated.world(0).site, 0));
        const Vec re = unit(cross(rn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
        assert(rotated.restore(makePose(rotated, 0, rotated.surface(rn, 0) + rn * eyeHeight, re)));
        assert(rotated.world().spinAngle > 1.5f);

        HostParallelRunner runner;
        const auto exec = runner.executor();
        const scene::ParallelExecutor revExec{
            [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
            },
            nullptr
        };
        auto parView = std::make_unique<View>(space, exec);
        auto revView = std::make_unique<View>(space, revExec);
        view.draw(rotated, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        parView->draw(rotated, frameB.data(), depthB.data(), true);
        revView->draw(rotated, frameC.data(), depthC.data(), true);
        assert(frameB == frame && depthB == depth);
        assert(frameC == frame && depthC == depth);
        view.drawDirect(rotated, frameB.data(), depthB.data());
        assert(frameB == frame && depthB == depth);

        const auto& rw = rotated.world(0);
        const SectorPos spCamPos = rw.center + Vec{0.0f, 80.0f, -(rw.radius + 520.0f)};
        const Vec spFwd = unit(rw.center - spCamPos);
        const Vec spRight = unit(cross({0.0f, 1.0f, 0.0f}, spFwd), {1.0f, 0.0f, 0.0f});
        const scene::Camera spCam{spCamPos, spFwd, spRight, cross(spFwd, spRight)};
        std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
        std::uint16_t* const bands[2]{band0.data(), band1.data()};
        drawSpace(rotated, spCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(rotated, spCam, space, frameB.data(), exec);
        assert(frameB == frame);
        drawSpace(rotated, spCam, space, frameB.data(), revExec);
        assert(frameB == frame);
        drawSpace(rotated, spCam, space, frameB.data(), exec, bands);
        assert(frameB == frame);
    }

    // 4. Two-tier SOI reference frame (orbital hover, mid-atmosphere transition, low co-rotation)
    //    and zero-drift walking across a full 2*pi spin wrap near origin and in a distant 64-bit sector.
    {
        // Tier 1 only (altitude ~ 141 m > 120 m): ship rides orbit, keeps inertial heading, planet spins below.
        Survey hoverOrbit;
        const SectorPos initCenter = hoverOrbit.world(0).center;
        const Vec initPosRel = hoverOrbit.position() - initCenter;
        const float initDist = magnitude(initPosRel);
        const Vec initFwd = hoverOrbit.forward();
        const Vec initUp = hoverOrbit.up();
        for (int i = 0; i < 500; ++i) hoverOrbit.step(tick, {});
        assert(hoverOrbit.mode() == Mode::flying);
        assert(magnitude(hoverOrbit.world(0).center - initCenter) > 1500.0f);
        assert(std::abs(magnitude(hoverOrbit.position() - hoverOrbit.world(0).center) - initDist) < 1.0f);
        assert(dot(hoverOrbit.forward(), initFwd) > 0.9999f);
        assert(dot(hoverOrbit.up(), initUp) > 0.9999f);
        // Planet visibly rotated underneath the inertially hovering ship.
        assert(magnitude(hoverOrbit.worldToBody(hoverOrbit.position() - hoverOrbit.world(0).center, 0) - initPosRel) > 60.0f);
        assert(magnitude(hoverOrbit.bodyToWorld({350.0f, 0.0f, 0.0f}, 0) - Vec{350.0f, 0.0f, 0.0f}) > 150.0f);

        // Tier 2 mid-transition (altitude ~ 75 m: 0 < wSpin < 1): smooth partial spin carry, zero velocity blowup.
        Survey hoverMid;
        const Vec eqN = unit({1.0f, 0.0f, 0.0f});
        const SectorPos midPos = hoverMid.surface(eqN, 0) + eqN * 75.0f;
        hoverMid.teleport(midPos, {0.0f, 0.0f, 1.0f});
        const Vec midRel0 = hoverMid.position() - hoverMid.world(0).center;
        for (int i = 0; i < 250; ++i) hoverMid.step(tick, {});
        const Vec midRel1 = hoverMid.position() - hoverMid.world(0).center;
        const Vec midBody1 = hoverMid.worldToBody(midRel1, 0);
        assert(hoverMid.mode() == Mode::flying && hoverMid.speed() == 0.0f);
        assert(std::abs(magnitude(midRel1) - magnitude(midRel0)) < 0.05f);
        assert(hoverMid.altitude() > 20.0f && hoverMid.altitude() < 140.0f);
        // Rotated strictly more than 0 (inertial) and strictly less than full planet spin (body-fixed).
        assert(magnitude(midRel1 - midRel0) > 10.0f);
        assert(magnitude(midBody1 - midRel0) > 10.0f);

        // Tier 2 full atmospheric co-rotation (altitude ~ 25 m < 40 m: wSpin == 1): zero drift in body frame.
        Survey hoverLow;
        const SectorPos lowPos = hoverLow.surface(eqN, 0) + eqN * 25.0f;
        hoverLow.teleport(lowPos, {0.0f, 0.0f, 1.0f});
        const SectorPos lowCenter0 = hoverLow.world(0).center;
        const Vec lowBody0 = hoverLow.worldToBody(hoverLow.position() - lowCenter0, 0);
        const Vec lowFwdBody0 = hoverLow.worldToBody(hoverLow.forward(), 0);
        for (int i = 0; i < 250; ++i) hoverLow.step(tick, {});
        assert(hoverLow.mode() == Mode::flying && hoverLow.speed() == 0.0f);
        assert(magnitude(hoverLow.world(0).center - lowCenter0) > 800.0f);
        assert(magnitude(hoverLow.worldToBody(hoverLow.position() - hoverLow.world(0).center, 0) - lowBody0) < 0.5f);
        assert(dot(hoverLow.worldToBody(hoverLow.forward(), 0), lowFwdBody0) > 0.999f);

        // Zero-drift walking across full 240 s spin period (2*pi wrap) near origin and in a distant 64-bit sector.
        auto checkWalkFullWrap = [](Survey& s, unsigned wi, double durationSec) {
            const Vec nBody = unit(s.world(wi).site);
            const Vec fBody = unit(cross(nBody, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
            const Vec nW = s.bodyToWorld(nBody, wi);
            const Vec fW = s.bodyToWorld(fBody, wi);
            assert(s.restore(makePose(s, wi, s.surface(nW, wi) + nW * eyeHeight, fW)));
            const BodyId id = s.world().id;
            const Vec body0 = s.worldToBody(s.position() - s.world().center, s.planet());
            const Vec fwd0 = s.worldToBody(s.forward(), s.planet());
            const int steps = static_cast<int>(durationSec / 0.1);
            for (int i = 0; i < steps; ++i) {
                s.step(0.1f, {});
                assert(s.mode() == Mode::walking && s.world().id == id);
                assert(std::abs(s.altitude() - eyeHeight) < 0.01f);
            }
            const Vec body1 = s.worldToBody(s.position() - s.world().center, s.planet());
            const Vec fwd1 = s.worldToBody(s.forward(), s.planet());
            assert(magnitude(body1 - body0) < 0.002f);
            assert(dot(fwd1, fwd0) > 0.9999f);
        };
        Survey originWalk;
        checkWalkFullWrap(originWalk, 0, 260.0);

        SectorCoord farCoord{};
        BodyId farId = 0ull;
        for (int dx = 0; dx < 64 && farId == 0ull; ++dx) {
            const SectorCoord c{100000 + dx, -50000, 75000};
            const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
            if (sec.hasSystem && sec.worldCount > 0u && isLandableWorld(sec.worlds[0].kind)) {
                farCoord = c;
                farId = sec.worlds[0].id;
            }
        }
        assert(farId != 0ull);
        Survey farWalk;
        farWalk.teleport({farCoord, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        const int farIdx = findWorldById(farWalk, farId);
        assert(farIdx >= 0);
        farWalk.ensureTerrain(static_cast<unsigned>(farIdx));
        checkWalkFullWrap(farWalk, static_cast<unsigned>(farIdx), 260.0);
    }

    // 5. Atmospheric day-night cycle (noon -> twilight -> midnight) + night cloud veil darkening.
    {
        const Vec eqBody = unit({1.0f, 0.0f, 0.0f});
        const Vec fwdBody = unit({0.0f, 0.0f, 1.0f});
        double noonT = -1.0, twilightT = -1.0, nightT = -1.0;
        float bestTwilAbs = 1e9f;
        for (int k = 0; k < 340; ++k) {
            const double t = static_cast<double>(k);
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = t;
            Survey probe;
            assert(probe.loadSave(sv));
            const float elev = dot(probe.starLightBody(0), eqBody);
            if (noonT < 0.0 && elev > 0.55f) noonT = t;
            if (nightT < 0.0 && elev < -0.55f) nightT = t;
            if (std::abs(elev) < bestTwilAbs) {
                bestTwilAbs = std::abs(elev);
                twilightT = t;
            }
        }
        assert(noonT >= 0.0 && nightT >= 0.0 && bestTwilAbs < 0.05f);

        struct CycleStats { double skyLuma, terrainLuma, skyRminusB, cloudLuma; };
        auto measureAt = [&](double t) -> CycleStats {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = t;
            Survey s;
            assert(s.loadSave(sv));
            const Vec nw = s.bodyToWorld(eqBody, 0);
            const Vec fw = s.bodyToWorld(fwdBody, 0);
            assert(s.restore(makePose(s, 0, s.surface(nw, 0) + nw * eyeHeight, fw)));
            view.draw(s, frame.data(), depth.data(), true);
            double skySum = 0.0, terrSum = 0.0, rbSum = 0.0;
            int skyN = 0, terrN = 0, horN = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const int i = y * width + x;
                    const int luma = pixelLuma(frame[i]);
                    if (depth[i] == 0) {
                        skySum += luma;
                        ++skyN;
                        if (y >= height / 3 && y < height * 2 / 3) {
                            const std::uint16_t raw = __builtin_bswap16(frame[i]);
                            const int r = ((raw >> 11) & 31) << 3;
                            const int b = (raw & 31) << 3;
                            rbSum += static_cast<double>(r - b);
                            ++horN;
                        }
                    } else {
                        terrSum += luma;
                        ++terrN;
                    }
                }
            }
            assert(skyN > 2000 && terrN > 2000 && horN > 500);
            s.teleport(s.surface(nw, 0) + nw * 120.0f, fw);
            assert(std::abs(s.altitude() - 120.0f) < 0.25f);
            view.draw(s, frameB.data(), depthB.data(), true);
            const int cloudLuma = pixelLuma(frameB[10 * width + 10]);
            return {skySum / skyN, terrSum / terrN, rbSum / horN, static_cast<double>(cloudLuma)};
        };

        const CycleStats noon = measureAt(noonT);
        const CycleStats twilight = measureAt(twilightT);
        const CycleStats midnight = measureAt(nightT);
        assert(noon.skyLuma > twilight.skyLuma && twilight.skyLuma > midnight.skyLuma);
        assert(midnight.skyLuma < noon.skyLuma * 0.55);
        assert(midnight.terrainLuma < noon.terrainLuma * 0.60);
        assert(twilight.skyRminusB > 40.0);
        assert(midnight.cloudLuma < noon.cloudLuma * 0.40);

        // Two-sided community facets must not receive full underground sunlight at midnight (daylight == 0).
        auto commLumaAtDaylight = [&](double t, float dayVal) {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = t;
            Survey s;
            assert(s.loadSave(sv));
            const auto& comm = s.community(0, 0);
            const Vec cn = s.bodyToWorld(comm.normal, 0);
            const Vec ce = unit(cross(cn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
            const SectorPos cPos = s.surface(unit(cn * s.world(0).radius + ce * 14.0f), 0) + cn * eyeHeight;
            const Vec cFwd = unit(commSite(s, 0, 0) + cn * 2.0f - cPos);
            const Vec cRight = unit(cross(cn, cFwd), {1.0f, 0.0f, 0.0f});
            const scene::Camera cCam{cPos, cFwd, cRight, cross(cFwd, cRight)};
            const std::uint16_t bg = scene::pixel({0, 0, 0});
            std::fill(frameB.begin(), frameB.end(), bg);
            std::fill(depthB.begin(), depthB.end(), std::uint16_t{0});
            drawCommunities(s, cCam, {15, 19, 34}, frameB.data(), depthB.data(), dayVal);
            double sum = 0.0;
            int cnt = 0;
            for (int i = 0; i < width * height; ++i) {
                if (depthB[i] != 0) {
                    sum += pixelLuma(frameB[i]);
                    ++cnt;
                }
            }
            assert(cnt > 200);
            return sum / cnt;
        };
        const double commDayLuma = commLumaAtDaylight(noonT, 1.0f);
        const double commNightLuma = commLumaAtDaylight(nightT, 0.0f);
        assert(commNightLuma < commDayLuma * 0.65);
    }

    // 6. universe-v3 sector-seam orbit save/restore (Copper Canyon orbited out of (0,0,0) into adjacent sector),
    //    -0.0 clockSeconds canonicalization, and extreme valid clockSeconds (1e11 s) UB-free live rendering.
    {
        UniverseSave seedSave{};
        seedSave.universeSeed = defaultUniverseSeed;
        seedSave.genVersion = currentGenVersion;
        seedSave.clockSeconds = 450.0; // Half of Copper Canyon's 900 s orbit -> crosses sector boundary.
        Survey seam;
        assert(seam.loadSave(seedSave));
        const Vec nw = seam.bodyToWorld(unit(seam.world(0).site), 0);
        const Vec fw = seam.bodyToWorld(unit(cross(unit(seam.world(0).site), {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f}), 0);
        assert(seam.restore(makePose(seam, 0, seam.surface(nw, 0) + nw * eyeHeight, fw)));
        assert(seam.world().homeSector == originSec);
        assert(seam.position().sector != originSec);
        assert(seam.sector() == seam.position().sector);

        const LandingPose lp = seam.landingPose();
        assert(lp.sector == originSec);
        assert(lp.worldId == seam.world().id);

        UniverseSave exp{};
        seam.exportSave(exp, true);
        assert(exp.hasLanding && exp.landing.sector == originSec && exp.clockSeconds == 450.0);
        std::uint8_t blob[maxUniverseSaveBytes]{};
        const std::size_t len = encodeUniverseSave(exp, blob, sizeof(blob));
        assert(len == minUniverseSaveBytes + exp.recordCount * 9u);
        UniverseSave dec{};
        assert(decodeUniverseSave(blob, len, dec));
        assert(dec.clockSeconds == 450.0);

        Survey restored;
        assert(restored.loadSave(dec));
        assert(restored.clock() == seam.clock());
        assert(restored.world().id == seam.world().id);
        assert(restored.world().homeSector == originSec);
        assert(restored.sector() == seam.sector());
        assert(restored.mode() == Mode::walking);
        assert(magnitude(restored.position() - seam.position()) < 0.001f);
        assert(dot(restored.forward(), seam.forward()) > 0.99999f);
        view.draw(seam, frame.data(), depth.data(), true);
        view.draw(restored, frameB.data(), depthB.data(), true);
        int seamRestoreDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++seamRestoreDiff;
        }
        assert(seamRestoreDiff <= 256);
        Survey restoredAgain;
        assert(restoredAgain.loadSave(dec));
        auto freshSeamView = std::make_unique<View>(space);
        freshSeamView->draw(restoredAgain, frameC.data(), depthC.data(), true);
        assert(frameB == frameC && depthB == depthC);

        // -0.0 clockSeconds canonicalizes to +0.0 on wire encode/decode.
        UniverseSave negZero{};
        negZero.universeSeed = defaultUniverseSeed;
        negZero.genVersion = currentGenVersion;
        negZero.clockSeconds = -0.0;
        const std::size_t nzLen = encodeUniverseSave(negZero, blob, sizeof(blob));
        assert(nzLen == minUniverseSaveBytes);
        UniverseSave nzDec{};
        assert(decodeUniverseSave(blob, nzLen, nzDec));
        assert(nzDec.clockSeconds == 0.0 && !std::signbit(nzDec.clockSeconds));

        // Extreme valid clockSeconds (1e11 s <= maxSavedClockSeconds): vent mist, wildlife, terrain,
        // and star photosphere rotation must render cleanly (no int overflow UB) and keep animating.
        UniverseSave hugeClock{};
        hugeClock.universeSeed = defaultUniverseSeed;
        hugeClock.genVersion = currentGenVersion;
        hugeClock.clockSeconds = 1e11;
        Survey hugeIce;
        assert(hugeIce.loadSave(hugeClock));
        hugeIce.teleport({glacierSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        const int gi = findWorldById(hugeIce, makeBodyId(glacierSec, 16u));
        assert(gi >= 0);
        const unsigned gu = static_cast<unsigned>(gi);
        hugeIce.ensureTerrain(gu);
        const auto& gComm = hugeIce.community(gu, 0);
        const Vec gn = hugeIce.bodyToWorld(gComm.normal, gu);
        const Vec ge = unit(cross(gn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
        const SectorPos gEye = hugeIce.surface(unit(gn * hugeIce.world(gu).radius + ge * 16.0f), gu) + gn * eyeHeight;
        const Vec gFwd = unit(commSite(hugeIce, gu, 0) + gn * 2.5f - gEye);
        assert(hugeIce.restore(makePose(hugeIce, gu, gEye, gFwd)));
        view.draw(hugeIce, frame.data(), depth.data(), true);
        assert(!view.lastBandOverflowed());
        for (int i = 0; i < 15; ++i) hugeIce.step(0.1f, {});
        view.draw(hugeIce, frameB.data(), depthB.data(), true);
        int hugeAnimDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++hugeAnimDiff;
        }
        assert(hugeAnimDiff > 40);

        // Star photosphere rotation at clockSeconds = 1e11 must remain live across a 20 s step.
        Survey hugeStar;
        assert(hugeStar.loadSave(hugeClock));
        const auto& st = hugeStar.star(0);
        const SectorPos stCamPos = st.center + Vec{0.0f, 0.0f, -(st.radius * 3.6f)};
        const scene::Camera stCam{stCamPos, {0.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
        drawSpace(hugeStar, stCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        for (int i = 0; i < 200; ++i) hugeStar.step(0.1f, {});
        drawSpace(hugeStar, stCam, space, frameB.data(), {}, nullptr, SpaceBakeMode::full);
        int starRotDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (frame[i] != frameB[i]) ++starRotDiff;
        }
        assert(starRotDiff > 200);
    }
}

void checkRingedGasGiants(SpaceMaps& space, View& view,
                          std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    // 0. Starting region immediately includes a curated ringed gas giant (Saffron Ring) alongside
    //    both star types, both landable world archetypes, and the dust cloud, with sunlit rings
    //    visibly angled toward Copper Canyon at startup.
    {
        Survey start;
        const unsigned ri = requireWorldById(start, curatedRingedId);
        const auto& sr = start.world(ri);
        assert(std::strcmp(sr.name, "Saffron Ring") == 0);
        assert(sr.kind == WorldKind::gasGiant && hasWorldRings(sr));
        assert(sr.hostStar == 0u && start.hostStar(ri).kind == StarKind::yellowG);
        assert(sr.exclusionRadius >= sr.radius + 145.0f - 0.01f);
        assert(sr.ringInnerRadius > sr.exclusionRadius + 25.0f);
        assert(sr.ringOuterRadius > sr.ringInnerRadius + 200.0f);
        const Vec sunDir = start.starLight(ri);
        const Vec viewFromCopper = unit(start.world(0).center - sr.center);
        const float sunElev = dot(sunDir, sr.ringNormal);
        const float viewElev = dot(viewFromCopper, sr.ringNormal);
        assert(sunElev * viewElev > 0.0f);
        assert(std::abs(sunElev) >= 0.24f && std::abs(sunElev) <= 0.45f);
        assert(std::abs(viewElev) >= 0.35f && std::abs(viewElev) <= 0.70f);
        const SectorPos approachPos = sr.center + viewFromCopper * (sr.ringOuterRadius + 850.0f);
        const Vec fwd = unit(sr.center - approachPos);
        const Vec right = unit(cross(up, fwd), {1, 0, 0});
        const scene::Camera cam{approachPos, fwd, right, cross(fwd, right)};
        drawSpace(start, cam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        int litPx = 0;
        for (int i = 0; i < width * height; ++i) {
            if (pixelLuma(frame[i]) > 35) ++litPx;
        }
        assert(litPx > 4000);
    }

    // 1. Find procedural ringed and unringed gas giants and verify non-landable invariants,
    // atomic save/restore rejection, exclusion, ring-plane crossing, SOI carry, and flyby discovery.
    SectorCoord ringedCoord{};
    SectorData ringedSec{};
    bool foundRinged = false;
    bool foundUnringed = false;
    for (int dz = -6; dz <= 6 && (!foundRinged || !foundUnringed); ++dz) {
        for (int dy = -6; dy <= 6 && (!foundRinged || !foundUnringed); ++dy) {
            for (int dx = -6; dx <= 6 && (!foundRinged || !foundUnringed); ++dx) {
                const SectorCoord c{dx, dy, dz};
                const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                if (!sec.hasSystem || sec.worldCount < 2u) continue;
                const auto& w = sec.worlds[1];
                if (w.kind != WorldKind::gasGiant) continue;
                if (!foundRinged && w.ringOuterRadius > w.ringInnerRadius) {
                    ringedCoord = c;
                    ringedSec = sec;
                    foundRinged = true;
                } else if (!foundUnringed && w.ringOuterRadius == 0.0f) {
                    foundUnringed = true;
                }
            }
        }
    }
    assert(foundRinged && foundUnringed);
    const auto& genGiant = ringedSec.worlds[1];
    assert(!isLandableWorld(genGiant.kind));
    assert(genGiant.radius >= 400.0f && genGiant.radius <= 510.0f);
    assert(genGiant.exclusionRadius > genGiant.radius + 144.0f);
    assert(genGiant.ringInnerRadius > genGiant.exclusionRadius + 25.0f);
    assert(genGiant.ringOuterRadius > genGiant.ringInnerRadius + 200.0f);
    assert(!genGiant.tidallyLocked && genGiant.spinRate > genGiant.orbitRate);

    // Non-landable terrain no-op + atomic rejection of gas-giant landings in loadSave & restore.
    {
        Survey sim;
        const unsigned callsBefore = sim.prepareTerrainCalls();
        const SectorPos approach = genGiant.center + Vec{0.0f, 320.0f, -(genGiant.ringOuterRadius + 450.0f)};
        sim.teleport(approach, unit(genGiant.center - approach));
        const int gi = findWorldById(sim, genGiant.id);
        assert(gi >= 0);
        const unsigned gu = static_cast<unsigned>(gi);
        assert(sim.planet() == gu);
        assert(sim.world(gu).kind == WorldKind::gasGiant);
        assert(hasWorldRings(sim.world(gu)));
        sim.ensureTerrain(gu);
        assert(sim.prepareTerrainCalls() == callsBefore);
        assert(!sim.terrainPrepared(gu) && sim.communityCount(gu) == 0u);
        assert(sim.terrain({0.0f, 1.0f, 0.0f}, gu).elevation == 0.0f);
        assert(sim.terrainMacroElevation({0.0f, 1.0f, 0.0f}, gu) == 0.0f);
        assert(sim.landingPose().worldId == 0ull);
        assert(dot(sim.up(), {0.0f, 1.0f, 0.0f}) > 0.9999f);

        // Atomic rejection of GroundPose restore targeting a streaming gas giant.
        const SectorPos savedPos = sim.position();
        const Mode savedMode = sim.mode();
        const GroundPose badGround{
            ringedCoord, genGiant.id, {0.0f, genGiant.radius + 1.7f, 0.0f}, {0.0f, 0.0f, 1.0f}, gu
        };
        assert(!sim.restore(badGround));
        assert(sim.mode() == savedMode && magnitude(sim.position() - savedPos) < 1e-4f);

        // Atomic rejection of UniverseSave targeting a gas giant landing pose.
        UniverseSave badSave{};
        badSave.universeSeed = defaultUniverseSeed;
        badSave.genVersion = currentGenVersion;
        badSave.hasLanding = true;
        badSave.landing = {ringedCoord, genGiant.id, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
        assert(!sim.loadSave(badSave));
        assert(sim.mode() == savedMode && magnitude(sim.position() - savedPos) < 1e-4f);

        // High-speed dive straight into the gas giant: swept exclusion keeps camera outside exclusionRadius,
        // triggers nearWorldExclusion, records flyby BodyId discovery once, and never enters Mode::walking.
        const Vec diveFrom = unit(Vec{0.35f, 0.15f, -0.92f});
        const SectorPos diveStart = sim.world(gu).center + diveFrom * (genGiant.ringOuterRadius + 900.0f);
        sim.teleport(diveStart, diveFrom * -1.0f);
        assert(sim.worldRecords(genGiant.id) == 0u);
        bool sawNearExcl = false;
        std::uint32_t revAfterDiscovery = 0u;
        for (int i = 0; i < 320; ++i) {
            sim.step(tick, {true, 0.0f, 0.0f});
            const int cur = findWorldById(sim, genGiant.id);
            assert(cur >= 0);
            const unsigned cu = static_cast<unsigned>(cur);
            assert(sim.mode() == Mode::flying);
            assert(sim.worldExclusionClearance(sim.position(), cu) >= -0.05f);
            if (sim.nearWorldExclusion(cu)) sawNearExcl = true;
            if (revAfterDiscovery == 0u && sim.worldRecords(genGiant.id) == 1u) {
                revAfterDiscovery = sim.discoveryRevision();
            }
        }
        assert(sawNearExcl);
        assert(sim.worldRecords(genGiant.id) == 1u);
        assert(sim.discoveryRevision() == revAfterDiscovery);
        assert(sim.prepareTerrainCalls() == callsBefore);

        // Tangential skimming around the upper-atmosphere boundary stays smooth (~65 m/s) without sticking.
        const unsigned cu = static_cast<unsigned>(findWorldById(sim, genGiant.id));
        const Vec radOut = unit(sim.position() - sim.world(cu).center);
        const Vec skimDir = unit(cross({0.0f, 1.0f, 0.0f}, radOut), {1.0f, 0.0f, 0.0f});
        sim.teleport(sim.world(cu).center + radOut * (genGiant.exclusionRadius + 4.0f), skimDir);
        const SectorPos skimStart = sim.position();
        for (int i = 0; i < 60; ++i) {
            sim.step(tick, {true, 0.0f, 0.0f});
            assert(sim.mode() == Mode::flying);
            assert(sim.worldExclusionClearance(sim.position(), cu) >= -0.05f);
        }
        assert(sim.speed() > 45.0f && magnitude(sim.position() - skimStart) > 80.0f);

        // Fly freely across the ring plane (through Cassini gap and through the inner ring-cloud gap).
        const auto& gw = sim.world(cu);
        const Vec rn = unit(gw.ringNormal);
        const Vec rU = unit(cross(rn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
        const float cassiniR = gw.ringInnerRadius + (gw.ringOuterRadius - gw.ringInnerRadius) * 0.65f;
        const SectorPos aboveCassini = gw.center + rU * cassiniR + rn * 90.0f;
        sim.teleport(aboveCassini, rn * -1.0f);
        for (int i = 0; i < 80; ++i) sim.step(tick, {true, 0.0f, 0.0f});
        assert(dot(sim.position() - sim.world(cu).center, rn) < -30.0f);
        assert(sim.mode() == Mode::flying);
        assert(dot(sim.up(), {0.0f, 1.0f, 0.0f}) > 0.9999f);

        // Tier 1 orbital translation carry keeps hover fixed relative to orbiting giant without Tier 2 spin carry.
        const float gapR = 0.5f * (gw.exclusionRadius + gw.ringInnerRadius);
        const SectorPos gapHover = sim.world(cu).center + rU * gapR;
        sim.teleport(gapHover, unit(sim.world(cu).center - gapHover));
        const Vec relBefore = sim.position() - sim.world(cu).center;
        const SectorPos centerBefore = sim.world(cu).center;
        const Vec fwdBefore = sim.forward();
        for (int i = 0; i < 120; ++i) sim.step(tick, {});
        assert(magnitude(sim.world(cu).center - centerBefore) > 5.0f);
        assert(magnitude((sim.position() - sim.world(cu).center) - relBefore) < 0.25f);
        assert(dot(sim.forward(), fwdBefore) > 0.9999f);

        // Flyby discovery round-trips cleanly through universe-v3 save encoding/decoding.
        UniverseSave exported{};
        sim.exportSave(exported, false);
        assert(!exported.hasLanding);
        std::uint8_t wire[maxUniverseSaveBytes]{};
        const std::size_t bytes = encodeUniverseSave(exported, wire, sizeof(wire));
        assert(bytes >= minUniverseSaveBytes);
        UniverseSave decoded{};
        assert(decodeUniverseSave(wire, bytes, decoded));
        Survey reloaded;
        assert(reloaded.loadSave(decoded));
        assert(reloaded.worldRecords(genGiant.id) == 1u);

        // Stale genVersion = 1u saves are rejected cleanly under the generator version contract.
        UniverseSave legacyGen = decoded;
        legacyGen.genVersion = 1u;
        assert(!reloaded.loadSave(legacyGen));
    }

    // 2. Synthetic ringed vs unringed gas giant: verify analytic vs baked maps, rotation without re-bakes,
    // measurable planet-on-ring shadow, ring-on-planet shadow with sunlit Cassini gap, edge-case cameras,
    // and bit-exact serial / dual-core / reverse-order / SRAM-banded parity.
    {
        const Vec ringN = unit({0.0f, 0.90f, 0.43589f}); // ~25.8 deg axial tilt
        const Vec starDir = unit({0.55f, 0.0f, 0.835f}); // realistic ecliptic star (~21.3 deg above ring plane)
        const StarSpec stars[1]{{
            "Helios", StarKind::yellowG, 71001ull, {{0, 0, 0}, starDir * 12000.0f},
            960.0f, 1392.0f, 0.04f, 0x11223344u
        }};
        WorldSpec ringedSpec{
            "Kronos II", "Helios", "Gas giant", "Upper cloud bands",
            WorldKind::gasGiant, 71002ull, 0u, {{0, 0, 0}, {0.0f, 0.0f, 0.0f}},
            480.0f, 0x2468ace0u, 0.35f, {0.0f, 1.0f, 0.0f}, 0.0f, {0, 0, 0},
            {12000.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -12000.0f}, 0.0f, 0.0f, 0.035f, false,
            625.0f, ringN, 720.0f, 1040.0f
        };
        WorldSpec unringedSpec = ringedSpec;
        unringedSpec.id = 71003ull;
        unringedSpec.ringInnerRadius = 0.0f;
        unringedSpec.ringOuterRadius = 0.0f;

        Survey ringedSim(stars, 1, &ringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau);
        Survey unringedSim(stars, 1, &unringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau);
        // Synthetic slot-0 gas giant spawns safely outside exclusion & rings with zero terrain prep.
        assert(ringedSim.mode() == Mode::flying && ringedSim.prepareTerrainCalls() == 0u);
        assert(ringedSim.worldExclusionClearance(ringedSim.position(), 0) > 100.0f);
        assert(!ringedSim.restore({{0, 0, 0}, 71002ull, {0.0f, 481.7f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u}));

        const auto makeLookCam = [](SectorPos eye, SectorPos target) {
            const Vec fwd = unit(target - eye);
            const Vec right = unit(cross({0.0f, 1.0f, 0.0f}, fwd), {1.0f, 0.0f, 0.0f});
            return scene::Camera{eye, fwd, right, cross(fwd, right)};
        };
        const auto projectPixel = [](const scene::Camera& cam, SectorPos p, int& sx, int& sy) {
            const auto pt = cam.project(p);
            assert(pt.depth > 0.0f);
            sx = pt.x;
            sy = pt.y;
            assert(sx >= 2 && sx < width - 2 && sy >= 2 && sy < height - 2);
        };
        const auto patchMeanLuma = [](const std::vector<std::uint16_t>& img, int cx, int cy, int halfR) {
            double sum = 0.0;
            int cnt = 0;
            for (int y = std::max(0, cy - halfR); y <= std::min(height - 1, cy + halfR); ++y) {
                for (int x = std::max(0, cx - halfR); x <= std::min(width - 1, cx + halfR); ++x) {
                    sum += pixelLuma(img[y * width + x]);
                    ++cnt;
                }
            }
            return cnt > 0 ? sum / static_cast<double>(cnt) : 0.0;
        };

        // Oblique camera looking down at the tilted ring system from the sunlit side.
        const Vec ringX = unit(cross(ringN, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
        const Vec sunInPlane = unit(starDir - ringN * dot(starDir, ringN));
        const Vec sunPerp = cross(ringN, sunInPlane);
        const SectorPos camObliquePos = ringedSim.world(0).center + sunPerp * 1800.0f + ringN * 980.0f + sunInPlane * 420.0f;
        const scene::Camera camOblique = makeLookCam(camObliquePos, ringedSim.world(0).center);

        auto localMaps = std::make_unique<SpaceMaps>();
        std::vector<std::uint16_t> analyticFrame(width * height), bakedFrame(width * height), unringedFrame(width * height);
        drawSpace(ringedSim, camOblique, *localMaps, analyticFrame.data(), {}, nullptr, SpaceBakeMode::none);
        assert(localMaps->worldBakeRowsTotal == 0u);
        drawSpace(ringedSim, camOblique, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        assert(localMaps->worldReady(ringedSpec.id));
        const std::uint32_t bakeRowsAfterFull = localMaps->worldBakeRowsTotal;
        assert(bakeRowsAfterFull == static_cast<std::uint32_t>(SpaceMaps::surfaceSize));
        assert(analyticFrame != bakedFrame);

        // Verify planet-on-ring shadow: sunward B-ring point is far brighter than antisolar umbra B-ring point.
        const float bMidR = 720.0f + (1040.0f - 720.0f) * 0.42f;
        const SectorPos sunlitRingPt = ringedSim.world(0).center + sunInPlane * bMidR;
        const SectorPos shadowRingPt = ringedSim.world(0).center - sunInPlane * bMidR;
        int sxSun = 0, sySun = 0, sxShad = 0, syShad = 0;
        projectPixel(camOblique, sunlitRingPt, sxSun, sySun);
        projectPixel(camOblique, shadowRingPt, sxShad, syShad);
        const double sunlitRingLuma = patchMeanLuma(bakedFrame, sxSun, sySun, 2);
        const double shadowRingLuma = patchMeanLuma(bakedFrame, sxShad, syShad, 2);
        assert(sunlitRingLuma > 90.0);
        assert(sunlitRingLuma > shadowRingLuma * 2.5);

        // Verify ring-on-planet shadow & sunlit Cassini gap by comparing ringed vs unringed at the exact surface hits!
        // Choose a camera viewing the sunlit hemisphere cleanly where the southern hemisphere is under the ring shadow.
        const SectorPos camShadowPos = ringedSim.world(0).center + sunInPlane * 1350.0f - ringN * 360.0f + sunPerp * 340.0f;
        const scene::Camera camShadow = makeLookCam(camShadowPos, ringedSim.world(0).center);
        drawSpace(ringedSim, camShadow, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(unringedSim, camShadow, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);

        // Compute exact surface points on the sunlit southern hemisphere (same side as camShadow, unobstructed by rings):
        // (a) unshadowed equatorial point (sun ray clears inside rIn), (b) B-ring (u = 0.42), (c) Cassini gap (u = 0.655).
        const float sunDotN = dot(starDir, ringN);
        assert(sunDotN > 0.30f && sunDotN < 0.45f);
        auto shadowSurfacePoint = [&](float targetRatio) -> SectorPos {
            // Pick surface normal N in the (sunInPlane, -ringN) plane so ray N + u*starDir hits ring at radius targetRatio.
            // Using bisection on latitude angle phi in (0, pi/2): N = cos(phi)*sunInPlane - sin(phi)*ringN.
            float lo = 0.05f, hi = 1.45f;
            for (int it = 0; it < 32; ++it) {
                const float mid = 0.5f * (lo + hi);
                const Vec n = sunInPlane * std::cos(mid) - ringN * std::sin(mid);
                const float uRay = -dot(n, ringN) / sunDotN;
                const float hitR = std::sqrt(std::max(0.0f, 1.0f + uRay * (2.0f * dot(n, starDir) + uRay)));
                if (hitR < targetRatio) lo = mid;
                else hi = mid;
            }
            const float phi = 0.5f * (lo + hi);
            const Vec n = unit(sunInPlane * std::cos(phi) - ringN * std::sin(phi));
            return ringedSim.world(0).center + n * ringedSpec.radius;
        };
        const float rInRatio = ringedSpec.ringInnerRadius / ringedSpec.radius;
        const float rSpanRatio = (ringedSpec.ringOuterRadius - ringedSpec.ringInnerRadius) / ringedSpec.radius;
        const SectorPos litEqPt =
            ringedSim.world(0).center + unit(sunInPlane * std::cos(0.05f) - ringN * std::sin(0.05f)) * ringedSpec.radius;
        const SectorPos bShadowPt = shadowSurfacePoint(rInRatio + rSpanRatio * 0.42f);
        const SectorPos cassiniPt = shadowSurfacePoint(rInRatio + rSpanRatio * 0.655f);

        int lx = 0, ly = 0, bx = 0, by = 0, cx = 0, cy = 0;
        projectPixel(camShadow, litEqPt, lx, ly);
        projectPixel(camShadow, bShadowPt, bx, by);
        projectPixel(camShadow, cassiniPt, cx, cy);
        const double unshRinged = patchMeanLuma(bakedFrame, lx, ly, 2);
        const double unshPlain = patchMeanLuma(unringedFrame, lx, ly, 2);
        assert(std::abs(unshRinged - unshPlain) < 2.0);
        const double bShadRinged = patchMeanLuma(bakedFrame, bx, by, 1);
        const double bShadPlain = patchMeanLuma(unringedFrame, bx, by, 1);
        const double casRinged = patchMeanLuma(bakedFrame, cx, cy, 1);
        assert(bShadPlain > 90.0);
        assert(bShadRinged < bShadPlain * 0.62);
        assert(casRinged > bShadRinged * 1.45);

        // Rotation advances cloud surface pixels visibly on the SAME camera with ZERO SpaceMaps re-bakes.
        std::vector<std::uint16_t> beforeRotFrame(width * height);
        drawSpace(ringedSim, camOblique, *localMaps, beforeRotFrame.data(), {}, nullptr, SpaceBakeMode::incremental);
        const std::uint32_t rowsBeforeRot = localMaps->worldBakeRowsTotal;
        for (int i = 0; i < 600; ++i) {
            ringedSim.step(0.1f, {});
            unringedSim.step(0.1f, {});
        }
        drawSpace(ringedSim, camOblique, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::incremental);
        assert(localMaps->worldBakeRowsTotal == rowsBeforeRot);
        int rotDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (bakedFrame[i] != beforeRotFrame[i]) ++rotDiff;
        }
        assert(rotDiff > 250);

        // Edge-case cameras: exact ring plane, backlit underside, and planet off-screen with visible ring wing.
        const scene::Camera camEdgeOn = makeLookCam(ringedSim.world(0).center + ringX * 1900.0f, ringedSim.world(0).center);
        const scene::Camera camUnderside = makeLookCam(
            ringedSim.world(0).center + sunPerp * 1800.0f - ringN * 820.0f + sunInPlane * 400.0f,
            ringedSim.world(0).center);
        // Aim squarely at the sunward ring wing tip while placing the planet disk completely off-screen.
        const SectorPos wingCamPos = ringedSim.world(0).center + sunInPlane * 1120.0f + ringN * 480.0f + sunPerp * 1150.0f;
        const SectorPos wingTarget = ringedSim.world(0).center + sunInPlane * 1480.0f;
        const scene::Camera camWingOnly = makeLookCam(wingCamPos, wingTarget);

        drawSpace(ringedSim, camEdgeOn, *localMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(ringedSim, camUnderside, *localMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        int ux = 0, uy = 0;
        projectPixel(camUnderside, sunlitRingPt, ux, uy);
        assert(patchMeanLuma(frame, ux, uy, 2) > 55.0); // Backlit translucent ring stays visibly illuminated!

        drawSpace(ringedSim, camWingOnly, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(unringedSim, camWingOnly, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        int wingDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (bakedFrame[i] != unringedFrame[i]) ++wingDiff;
        }
        assert(wingDiff > 800); // Ring wing renders cleanly even when the planet sphere is off-screen!

        // Ringed gas giant strictly off the left/right/top/bottom frustum edges must cull cleanly with zero border artifacts.
        const SectorPos offPos = ringedSim.world(0).center + sunPerp * 2600.0f;
        for (const Vec offTarget : {sunInPlane * 7500.0f, sunInPlane * -7500.0f,
                                    ringN * 7500.0f, ringN * -7500.0f}) {
            const scene::Camera camOff = makeLookCam(offPos, ringedSim.world(0).center + offTarget);
            drawSpace(ringedSim, camOff, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camOff, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            assert(bakedFrame == unringedFrame);
        }

        // Millimeter-close grazing camera with zero roll relative to ringN (eqN.x == 0, absD < 1e-2):
        // single-pass (u, v) ring renderer must keep visible ring scanlines intact across the inner hole.
        const float grazeH = 0.0022f;
        const float grazePitch = 0.5f / scene::focal - grazeH / 1900.0f;
        const Vec grazeFwd = unit(sunPerp * (-std::cos(grazePitch)) + ringN * std::sin(grazePitch));
        const Vec grazeRight = unit(cross(ringN, grazeFwd));
        const scene::Camera camGrazeZeroRoll{
            ringedSim.world(0).center + sunPerp * 2600.0f + ringN * grazeH,
            grazeFwd, grazeRight, cross(grazeFwd, grazeRight)
        };
        drawSpace(ringedSim, camGrazeZeroRoll, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(unringedSim, camGrazeZeroRoll, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
        int grazeZeroRollDiff = 0;
        for (int i = 0; i < width * height; ++i) {
            if (bakedFrame[i] != unringedFrame[i]) ++grazeZeroRollDiff;
        }
        assert(grazeZeroRollDiff >= 80);

        // Normal-distance zero-roll and tiny-roll (~0.01 deg) cameras produce tiny non-zero |eqN.x| (~1e-7..1.5e-4)
        // with large maxW (~2600): renderRing scanline clipping must clamp rx before floor/ceil/int conversion
        // (no float-cast-overflow UB or vanished ring) and solve near-parabolic quadratics without cancellation.
        const SectorPos highRollEye = ringedSim.world(0).center + sunPerp * 1100.0f + ringN * 660.0f;
        const Vec highRollFwd = unit(ringedSim.world(0).center + sunInPlane * 300.0f - highRollEye);
        const Vec highRollR0 = unit(cross(ringN, highRollFwd));
        const Vec highRollU0 = cross(highRollFwd, highRollR0);
        const scene::Camera camZeroRollHigh{highRollEye, highRollFwd, highRollR0, highRollU0};
        const Vec tinyRollR = unit(highRollR0 * std::cos(0.00017f) + highRollU0 * std::sin(0.00017f));
        const scene::Camera camTinyRoll{highRollEye, highRollFwd, tinyRollR, cross(highRollFwd, tinyRollR)};
        {
            const std::uint16_t spaceBg = scene::pixel({3, 5, 13});
            auto verifyExactRingCoverage = [&](const scene::Camera& cam, int minLiveRingPx) {
                drawSpace(ringedSim, cam, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
                drawSpace(unringedSim, cam, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
                const Vec cView = cam.toView(ringedSim.world(0).center - cam.position);
                const Vec eqUp = cam.toView(ringN);
                const double planeD = cView.x * eqUp.x + cView.y * eqUp.y + cView.z * eqUp.z;
                const double sgn = planeD > 0.0 ? 1.0 : -1.0;
                const double nx = eqUp.x * sgn, ny = eqUp.y * sgn, nz = eqUp.z * sgn;
                const double absD = std::abs(planeD);
                const double rInSq = static_cast<double>(ringedSpec.ringInnerRadius) * ringedSpec.ringInnerRadius;
                const double rOutSq = static_cast<double>(ringedSpec.ringOuterRadius) * ringedSpec.ringOuterRadius;
                const double invSpan = static_cast<double>(SpaceMaps::ringLutSize) / (rOutSq - rInSq);
                const Vec sunView = cam.toView(ringedSim.starLight(0));
                const double dSq = static_cast<double>(cView.x) * cView.x +
                                   static_cast<double>(cView.y) * cView.y +
                                   static_cast<double>(cView.z) * cView.z;
                const double globeTerm = static_cast<double>(ringedSpec.radius) * ringedSpec.radius - dSq;
                int liveRingPx = 0, missingRingPx = 0, backBleedPx = 0;
                for (int y = 0; y < height; ++y) {
                    const double ry = (height * 0.5 - (y + 0.5)) / scene::focal;
                    for (int x = 0; x < width; ++x) {
                        const double rx = (x + 0.5 - width * 0.5) / scene::focal;
                        const double w = rx * nx + ry * ny + nz;
                        if (w <= 1e-4) continue;
                        const double t = absD / w;
                        if (t <= scene::nearPlane + 1.0) continue;
                        const double hx = rx * t - cView.x, hy = ry * t - cView.y, hz = t - cView.z;
                        const double rSq = hx * hx + hy * hy + hz * hz;
                        if (rSq < rInSq * 1.08 || rSq > rOutSq * 0.92) continue;
                        const int lutIdx = std::clamp(static_cast<int>((rSq - rInSq) * invSpan), 0, SpaceMaps::ringLutSize - 1);
                        if (localMaps->ringLuts[0].texels[lutIdx].alpha < 120) continue;
                        const int idx = y * width + x;
                        const double q = rx * rx + ry * ry + 1.0;
                        const double d = rx * cView.x + ry * cView.y + cView.z;
                        const double body = d * d + globeTerm * q;
                        if (d > 0.0 && body > 5000.0 && absD * q > d * w + 1.0) {
                            if (bakedFrame[idx] != unringedFrame[idx]) {
                                const std::uint16_t rawR = __builtin_bswap16(bakedFrame[idx]);
                                const std::uint16_t rawU = __builtin_bswap16(unringedFrame[idx]);
                                const int dr = std::abs((((rawR >> 11) & 31) << 3) - (((rawU >> 11) & 31) << 3));
                                const int dg = std::abs((((rawR >> 5) & 63) << 2) - (((rawU >> 5) & 63) << 2));
                                const int db = std::abs(((rawR & 31) << 3) - ((rawU & 31) << 3));
                                // Exclude planet-surface ring shadow differences (unringed is brighter); back ring bleed brightens or shifts beyond shadow.
                                if (std::max({dr, dg, db}) > 24 &&
                                    ((((rawR >> 11) & 31) << 3) + (((rawR >> 5) & 63) << 2) + ((rawR & 31) << 3)) >
                                    ((((rawU >> 11) & 31) << 3) + (((rawU >> 5) & 63) << 2) + ((rawU & 31) << 3)) + 24) {
                                    ++backBleedPx;
                                }
                            }
                            continue;
                        }
                        if (unringedFrame[idx] != spaceBg) continue;
                        if (hx * sunView.x + hy * sunView.y + hz * sunView.z <= 0.0) continue; // sunlit side guaranteed > spaceBg
                        ++liveRingPx;
                        if (bakedFrame[idx] == spaceBg) ++missingRingPx;
                    }
                }
                assert(liveRingPx >= minLiveRingPx);
                assert(missingRingPx == 0);
                assert(backBleedPx == 0);
            };
            verifyExactRingCoverage(camZeroRollHigh, 4000);
            const std::vector<std::uint16_t> zeroRollFrame = bakedFrame;
            verifyExactRingCoverage(camTinyRoll, 4000);
            int tinyRollBigDiff = 0;
            for (int i = 0; i < width * height; ++i) {
                const std::uint16_t rawA = __builtin_bswap16(bakedFrame[i]);
                const std::uint16_t rawB = __builtin_bswap16(zeroRollFrame[i]);
                const int dr = std::abs((((rawA >> 11) & 31) << 3) - (((rawB >> 11) & 31) << 3));
                const int dg = std::abs((((rawA >> 5) & 63) << 2) - (((rawB >> 5) & 63) << 2));
                const int db = std::abs(((rawA & 31) << 3) - ((rawB & 31) << 3));
                if (std::max({dr, dg, db}) > 32) ++tinyRollBigDiff;
            }
            assert(tinyRollBigDiff < 400);

            // Sweep near-parabolic ring rolls and off-center wide-FOV planet limbs (small |aOut| / |qa| / grazing h=0).
            for (const float roll : {-0.45f, -0.18f, -0.002f, 0.002f, 0.22f, 0.55f}) {
                const Vec rVec = unit(highRollR0 * std::cos(roll) + highRollU0 * std::sin(roll));
                const scene::Camera camSweep{highRollEye, highRollFwd, rVec, cross(highRollFwd, rVec)};
                verifyExactRingCoverage(camSweep, 3000);
            }

            // Close-up off-center cameras with qa = c.x^2 + shell > 0 (planet center beside the camera)
            // exercise both positive and negative c.x branches of renderRing's scanline sphere occlusion.
            const float rAtm = ringedSpec.radius * 1.024f;
            const SectorPos closeYawEye = ringedSim.world(0).center + sunInPlane * 816.0f + ringN * 90.0f;
            const Vec toCenter = unit(ringedSim.world(0).center - closeYawEye);
            const Vec closeR0 = unit(cross(ringN, toCenter));
            for (const float yaw : {-1.15f, 1.15f}) {
                const Vec fwd = unit(toCenter * std::cos(yaw) + closeR0 * std::sin(yaw));
                const Vec right = unit(cross(ringN, fwd));
                const scene::Camera camQaPos{closeYawEye, fwd, right, cross(fwd, right)};
                const Vec cView = camQaPos.toView(ringedSim.world(0).center - camQaPos.position);
                const float shell = rAtm * rAtm - dot(cView, cView);
                assert(shell < -1e3f && cView.x * cView.x + shell > 1e4f);
                verifyExactRingCoverage(camQaPos, 4000);
            }

            // Ultra-narrow custom ring exercises the q16Safe fallback without signed int32 overflow.
            WorldSpec narrowSpec = ringedSpec;
            narrowSpec.id = 71019ull;
            narrowSpec.ringOuterRadius = narrowSpec.ringInnerRadius + 2.0f;
            Survey narrowSim(stars, 1, &narrowSpec, 1, {{0, 0, 0}, {9000, 9000, 9000}}, 0x55aa55aau);
            drawSpace(narrowSim, camOblique, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camOblique, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            assert(bakedFrame != unringedFrame);
        }

        // Close-up and far wide-FOV corner planet limbs (exercising 8x8, 4x4, and 2x2 culling tiers)
        // must never clip live solid-body or atmosphere-halo pixels under conservative atmosphere culling.
        {
            struct CornerLimbCase { float dist; float yaw; float pitch; bool expect8x8; bool expectTight; };
            for (const auto& lc : {CornerLimbCase{895.0f, 0.58f, 0.0f, true, false},
                                   CornerLimbCase{895.0f, 1.10f, 0.0f, false, true},
                                   CornerLimbCase{2000.0f, 0.62f, 0.36f, false, false},
                                   CornerLimbCase{5000.0f, 0.64f, 0.42f, false, false}}) {
                const Vec baseFwd = unit(sunInPlane * (-std::cos(lc.yaw)) + sunPerp * std::sin(lc.yaw));
                const Vec baseRight = unit(cross(ringN, baseFwd));
                const Vec baseUp = cross(baseFwd, baseRight);
                const Vec limbFwd = unit(baseFwd * std::cos(lc.pitch) + baseUp * std::sin(lc.pitch));
                const Vec limbRight = unit(cross(baseUp, limbFwd), baseRight);
                const scene::Camera camOffCenterLimb{
                    unringedSim.world(0).center + sunInPlane * lc.dist,
                    limbFwd, limbRight, cross(limbFwd, limbRight)
                };
                const Vec cView = camOffCenterLimb.toView(unringedSim.world(0).center - camOffCenterLimb.position);
                const float rAtm = ringedSpec.radius * 1.024f;
                const auto limbBox = scene::sphereBounds(cView, rAtm);
                if (lc.expect8x8) {
                    assert(limbBox.right - limbBox.left >= 192 && limbBox.bottom - limbBox.top >= 192);
                } else {
                    assert(!limbBox.empty());
                    if (lc.expectTight) {
                        assert(limbBox.right - limbBox.left < 192);
                    }
                }
                drawSpace(unringedSim, camOffCenterLimb, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
                const float dSq = dot(cView, cView);
                const float globeTerm = ringedSpec.radius * ringedSpec.radius - dSq;
                const float shellTerm = rAtm * rAtm - dSq;
                const Vec sunView = camOffCenterLimb.toView(unringedSim.starLight(0));
                const std::uint16_t spaceBg = scene::pixel({3, 5, 13});
                int clippedBody = 0, clippedAir = 0, livePx = 0;
                for (int y = 0; y < height; ++y) {
                    for (int x = 0; x < width; ++x) {
                        const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                        const float q = dot(ray, ray);
                        const float d = dot(ray, cView);
                        if (d <= 0.0f) continue;
                        const float body = d * d + globeTerm * q;
                        const float air = d * d + shellTerm * q;
                        if (body > 0.0f) {
                            ++livePx;
                            if (unringedFrame[y * width + x] == spaceBg) ++clippedBody;
                        } else if (air > 0.0f) {
                            const Vec tangent = ray * (d / q) - cView;
                            const float day = std::clamp(0.35f + dot(tangent, sunView) / ringedSpec.radius, 0.08f, 1.0f);
                            const int glare = static_cast<int>(std::clamp(std::sqrt(air) / ringedSpec.radius * 1.85f * day, 0.0f, 1.0f) * 256);
                            if (glare / 4 >= 4 && unringedFrame[y * width + x] == spaceBg) ++clippedAir;
                        }
                    }
                }
                assert(livePx >= 100);
                assert(clippedBody == 0 && clippedAir == 0);
            }
        }

        // Rolled oblique view where horizontal scanlines graze the outer B-ring parabola minimum next to
        // the Cassini division: exact 2nd-order r^2 = u^2 + v^2 stepping in renderRing must preserve
        // bright sunlit B-ring crest pixels rather than flattening across the turning point into Cassini.
        const Vec crestDir = unit(sunInPlane * (std::cos(5.7125f) * std::cos(0.1767f)) +
                                  sunPerp * (std::sin(5.7125f) * std::cos(0.1767f)) +
                                  ringN * std::sin(0.1767f));
        const SectorPos crestPos = ringedSim.world(0).center + crestDir * 4037.4f;
        const Vec crestLook0 = crestDir * -1.0f;
        const Vec crestR0 = unit(cross(ringN, crestLook0));
        const Vec crestU0 = cross(crestLook0, crestR0);
        const Vec crestFYaw = unit(crestLook0 * std::cos(0.5919f) + crestR0 * std::sin(0.5919f));
        const Vec crestRYaw = unit(cross(crestU0, crestFYaw));
        const Vec crestFwd = unit(crestFYaw * std::cos(0.2900f) + crestU0 * std::sin(0.2900f));
        const Vec crestRBase = unit(cross(crestU0, crestFwd), crestRYaw);
        const Vec crestUBase = cross(crestFwd, crestRBase);
        const Vec crestRight = unit(crestRBase * std::cos(2.3419f) + crestUBase * std::sin(2.3419f));
        const scene::Camera camCrest{crestPos, crestFwd, crestRight, cross(crestFwd, crestRight)};
        {
            drawSpace(ringedSim, camCrest, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camCrest, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            const auto* ringLut = localMaps->ringLuts[0].texels.data();
            const Vec cView = camCrest.toView(ringedSim.world(0).center - camCrest.position);
            const Vec eqUp = camCrest.toView(ringN);
            const Vec sunView = camCrest.toView(ringedSim.starLight(0));
            const double planeD = static_cast<double>(cView.x) * eqUp.x +
                                  static_cast<double>(cView.y) * eqUp.y +
                                  static_cast<double>(cView.z) * eqUp.z;
            const double sgn = planeD > 0.0 ? 1.0 : -1.0;
            const double nx = eqUp.x * sgn, ny = eqUp.y * sgn, nz = eqUp.z * sgn;
            const double absD = std::abs(planeD);
            const double rInSq = static_cast<double>(ringedSpec.ringInnerRadius) * ringedSpec.ringInnerRadius;
            const double rOutSq = static_cast<double>(ringedSpec.ringOuterRadius) * ringedSpec.ringOuterRadius;
            const double invRSqScale = static_cast<double>(SpaceMaps::ringLutSize) / (rOutSq - rInSq);
            const std::uint16_t spaceBg = scene::pixel({3, 5, 13});
            int checkedCrestPx = 0, minX = width, maxX = -1;
            for (int y = 0; y < height; ++y) {
                const double ry = (height * 0.5 - (y + 0.5)) / scene::focal;
                for (int x = 0; x < width; ++x) {
                    const double rx = (x + 0.5 - width * 0.5) / scene::focal;
                    const double uDen = rx * nx + ry * ny + nz;
                    if (uDen <= 1e-6) continue;
                    const double tRing = absD / uDen;
                    if (tRing <= scene::nearPlane) continue;
                    const double hx = rx * tRing - cView.x;
                    const double hy = ry * tRing - cView.y;
                    const double hz = tRing - cView.z;
                    const double rSq = hx * hx + hy * hy + hz * hz;
                    if (rSq < rInSq || rSq > rOutSq) continue;
                    if (x < minX) minX = x;
                    if (x > maxX) maxX = x;
                    const int i = y * width + x;
                    if (unringedFrame[i] != spaceBg) continue;
                    const int idx = std::clamp(static_cast<int>((rSq - rInSq) * invRSqScale),
                                               0, SpaceMaps::ringLutSize - 1);
                    const double sunProj = hx * sunView.x + hy * sunView.y + hz * sunView.z;
                    const bool unshadowed = sunProj >= 0.0 ||
                        (rSq - sunProj * sunProj) > 1.10 * static_cast<double>(ringedSpec.radius) * ringedSpec.radius;
                    // Focus on unshadowed outer B-ring crest texels bordering Cassini where fast-run sagitta peaks.
                    if (unshadowed && idx >= 124 && idx <= 146 && ringLut[idx].alpha >= 180) {
                        assert(pixelLuma(bakedFrame[i]) > 75.0);
                        ++checkedCrestPx;
                    }
                }
            }
            assert(maxX - minX > 48); // Must exercise the 8-pixel affine + 2nd-order forward-differencing path.
            assert(checkedCrestPx >= 16);
        }

        // Close-up >= 192 px disk view of the ring-shadowed southern hemisphere: pure geometric
        // 3-state shadow classification and 1x1 interior shadow blocks must isolate the sunlit
        // Cassini valley from dark B/A walls without hardcoded radii or LUT zone heuristics.
        const Vec casDir = unit(sunInPlane * (std::cos(0.25f) * std::cos(-0.38f)) +
                                sunPerp * (std::sin(0.25f) * std::cos(-0.38f)) +
                                ringN * std::sin(-0.38f));
        const SectorPos casEye = ringedSim.world(0).center + casDir * 810.0f;
        const Vec casFwd = casDir * -1.0f;
        const Vec casR0 = unit(cross(ringN, casFwd));
        const Vec casU0 = cross(casFwd, casR0);
        const Vec casRight = unit(casR0 * std::cos(0.40f) + casU0 * std::sin(0.40f));
        const scene::Camera camCloseCassini{casEye, casFwd, casRight, cross(casFwd, casRight)};
        {
            const Vec cView = camCloseCassini.toView(ringedSim.world(0).center - camCloseCassini.position);
            const auto casBox = scene::sphereBounds(cView, ringedSpec.radius * 1.024f);
            assert(casBox.right - casBox.left >= 192 && casBox.bottom - casBox.top >= 192);
            drawSpace(ringedSim, camCloseCassini, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camCloseCassini, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            const Vec sunView = camCloseCassini.toView(ringedSim.starLight(0));
            const Vec eqUp = camCloseCassini.toView(ringN);
            const float sunDotEqUp = dot(sunView, eqUp);
            const float rCasMidLo = rInRatio + 0.645f * rSpanRatio;
            const float rCasMidHi = rInRatio + 0.670f * rSpanRatio;
            const float dSq = dot(cView, cView);
            const float globeTerm = ringedSpec.radius * ringedSpec.radius - dSq;
            const float planeD = dot(cView, eqUp);
            int checkedCasPx = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray);
                    const float d = dot(ray, cView);
                    if (d <= 0.0f) continue;
                    const float body = d * d + globeTerm * q;
                    if (body <= 0.0f) continue;
                    const float tSurf = (d - std::sqrt(body)) / q;
                    const float uDen = dot(ray, eqUp);
                    if (std::abs(uDen) > 1e-5f) {
                        const float tRing = planeD / uDen;
                        if (tRing > scene::nearPlane && tRing < tSurf) {
                            const Vec h = ray * tRing - cView;
                            const float rSq = dot(h, h);
                            if (rSq >= ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius &&
                                rSq <= ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius) continue;
                        }
                    }
                    const Vec n = (ray * tSurf - cView) * (1.0f / ringedSpec.radius);
                    const float day = dot(n, sunView);
                    if (day < 0.25f) continue;
                    const float uRay = -dot(n, eqUp) / sunDotEqUp;
                    if (uRay <= 0.0f) continue;
                    const float qR = std::sqrt(std::max(0.0f, 1.0f + uRay * (2.0f * day + uRay)));
                    if (qR >= rCasMidLo && qR <= rCasMidHi) {
                        const std::uint16_t rawR = __builtin_bswap16(bakedFrame[y * width + x]);
                        const std::uint16_t rawU = __builtin_bswap16(unringedFrame[y * width + x]);
                        const int dr = std::abs((((rawR >> 11) & 31) << 3) - (((rawU >> 11) & 31) << 3));
                        const int dg = std::abs((((rawR >> 5) & 63) << 2) - (((rawU >> 5) & 63) << 2));
                        const int db = std::abs(((rawR & 31) << 3) - ((rawU & 31) << 3));
                        assert(std::max({dr, dg, db}) <= 36);
                        ++checkedCasPx;
                    }
                }
            }
            assert(checkedCasPx >= 200);
            // High-obliquity (sunEl = 0.45) close-up ringed planet must also preserve crisp 1x1
            // B-ring shadow darkening, sunlit Cassini contrast, and bit-exact banded == direct parity.
            {
                const float hiEl = 0.45f;
                const Vec hiSunDir = unit(sunInPlane * std::sqrt(1.0f - hiEl * hiEl) + ringN * hiEl);
                StarSpec hiStar = stars[0];
                hiStar.center = ringedSpec.center + hiSunDir * 18800.0f;
                Survey hiRingSim(&hiStar, 1, &ringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau);
                Survey hiUnringSim(&hiStar, 1, &unringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau);
                const Vec hiDir = unit(sunInPlane * 0.92f - ringN * 0.39f);
                const scene::Camera camHiObl = makeLookCam(ringedSpec.center + hiDir * 810.0f, ringedSpec.center);
                std::vector<std::uint16_t> hiBanded(width * height);
                std::vector<std::uint16_t> hiBandBuf(width * scene::bandHeight);
                std::uint16_t* hiBands[1]{hiBandBuf.data()};
                drawSpace(hiRingSim, camHiObl, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
                drawSpace(hiRingSim, camHiObl, *localMaps, hiBanded.data(), {}, hiBands, SpaceBakeMode::full);
                assert(bakedFrame == hiBanded);
                drawSpace(hiUnringSim, camHiObl, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
                const Vec cViewHi = camHiObl.toView(hiRingSim.world(0).center - camHiObl.position);
                const auto hiBox = scene::sphereBounds(cViewHi, ringedSpec.radius * 1.024f);
                assert(hiBox.right - hiBox.left >= 224 && hiBox.bottom - hiBox.top >= 224);
                const Vec sunViewHi = camHiObl.toView(hiRingSim.starLight(0));
                const Vec eqUpHi = camHiObl.toView(ringN);
                const float sunDotHi = dot(sunViewHi, eqUpHi);
                const float dSqHi = dot(cViewHi, cViewHi);
                const float globeHi = ringedSpec.radius * ringedSpec.radius - dSqHi;
                const float planeDHi = dot(cViewHi, eqUpHi);
                const float bMidLo = rInRatio + 0.25f * rSpanRatio;
                const float bMidHi = rInRatio + 0.55f * rSpanRatio;
                int hiCasPx = 0, hiBShadPx = 0;
                for (int y = 0; y < height; ++y) {
                    for (int x = 0; x < width; ++x) {
                        const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                        const float q = dot(ray, ray), d = dot(ray, cViewHi);
                        if (d <= 0.0f) continue;
                        const float body = d * d + globeHi * q;
                        if (body <= 2000.0f) continue;
                        const float tSurf = (d - std::sqrt(body)) / q;
                        const float uDen = dot(ray, eqUpHi);
                        if (std::abs(uDen) > 1e-5f) {
                            const float tRing = planeDHi / uDen;
                            if (tRing > scene::nearPlane && tRing < tSurf) {
                                const Vec h = ray * tRing - cViewHi;
                                const float rSq = dot(h, h);
                                if (rSq >= ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius * 0.95f &&
                                    rSq <= ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius * 1.05f) continue;
                            }
                        }
                        const Vec n = (ray * tSurf - cViewHi) * (1.0f / ringedSpec.radius);
                        const float day = dot(n, sunViewHi);
                        if (day < 0.25f) continue;
                        const float uRay = -dot(n, eqUpHi) / sunDotHi;
                        if (uRay <= 0.0f) continue;
                        const float qR = std::sqrt(std::max(0.0f, 1.0f + uRay * (2.0f * day + uRay)));
                        const std::uint16_t rawR = __builtin_bswap16(bakedFrame[y * width + x]);
                        const std::uint16_t rawU = __builtin_bswap16(unringedFrame[y * width + x]);
                        const int diffMax = std::max({
                            std::abs((((rawR >> 11) & 31) << 3) - (((rawU >> 11) & 31) << 3)),
                            std::abs((((rawR >> 5) & 63) << 2) - (((rawU >> 5) & 63) << 2)),
                            std::abs(((rawR & 31) << 3) - ((rawU & 31) << 3))
                        });
                        if (qR >= rCasMidLo && qR <= rCasMidHi) {
                            assert(diffMax <= 36);
                            ++hiCasPx;
                        } else if (day >= 0.40f && qR >= bMidLo && qR <= bMidHi) {
                            assert(diffMax >= 24 && pixelLuma(bakedFrame[y * width + x]) < pixelLuma(unringedFrame[y * width + x]) * 0.70);
                            ++hiBShadPx;
                        }
                    }
                }
                assert(hiCasPx >= 80 && hiBShadPx >= 200);
            }
        }

        // Near-equinox close-up >= 192 px disk views (|sunDotEqUp| = 0.015 and 0.030): pure geometric
        // 3-state shadow zones trigger 1x1 shadow rendering whenever corners straddle or enter [rIn, rOut],
        // keeping even ~1 px grazing shadows unbroken across all sunlit columns.
        const auto buildEquinoxSim = [&](float sunEl) {
            const Vec eqSunDir = unit(sunInPlane * std::sqrt(1.0f - sunEl * sunEl) + ringN * sunEl);
            StarSpec eqStar = stars[0];
            eqStar.center = ringedSpec.center + eqSunDir * 18800.0f;
            return std::tuple<Survey, Survey, scene::Camera>{
                Survey(&eqStar, 1, &ringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau),
                Survey(&eqStar, 1, &unringedSpec, 1, {{0, 0, 0}, {9000.0f, 9000.0f, 9000.0f}}, 0x55aa55aau),
                makeLookCam(ringedSpec.center + unit(eqSunDir * 0.96f - ringN * 0.18f) * 850.0f, ringedSpec.center)
            };
        };
        auto [eqRinged, eqUnringed, camCloseEquinox] = buildEquinoxSim(0.030f);
        for (const float sunEl : {0.015f, 0.030f}) {
            auto [simR, simU, camEq] = buildEquinoxSim(sunEl);
            const Vec cView = camEq.toView(simR.world(0).center - camEq.position);
            const auto eqBox = scene::sphereBounds(cView, ringedSpec.radius * 1.024f);
            assert(eqBox.right - eqBox.left >= 192 && eqBox.bottom - eqBox.top >= 192);

            drawSpace(simR, camEq, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(simU, camEq, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);

            const Vec sunView = camEq.toView(simR.starLight(0));
            const Vec eqUp = camEq.toView(ringN);
            const float sunDotEqUp = dot(sunView, eqUp);
            const float bLo = rInRatio + 0.25f * rSpanRatio;
            const float bHi = rInRatio + 0.55f * rSpanRatio;
            const float dSq = dot(cView, cView);
            const float globeTerm = ringedSpec.radius * ringedSpec.radius - dSq;
            const float planeD = dot(cView, eqUp);
            int expectedShadowPx = 0, erasedShadowPx = 0;
            int expectedCols = 0, brokenCols = 0;
            for (int x = 0; x < width; ++x) {
                bool colExpected = false;
                bool colDarkened = false;
                for (int y = 0; y < height; ++y) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray);
                    const float d = dot(ray, cView);
                    if (d <= 0.0f) continue;
                    const float body = d * d + globeTerm * q;
                    if (body <= 2000.0f) continue;
                    const float tSurf = (d - std::sqrt(body)) / q;
                    const float uDen = dot(ray, eqUp);
                    if (std::abs(uDen) > 1e-5f) {
                        const float tRing = planeD / uDen;
                        if (tRing > scene::nearPlane && tRing < tSurf) {
                            const Vec h = ray * tRing - cView;
                            const float rSq = dot(h, h);
                            if (rSq >= ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius * 0.95f &&
                                rSq <= ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius * 1.05f) continue;
                        }
                    }
                    const Vec n = (ray * tSurf - cView) * (1.0f / ringedSpec.radius);
                    const float day = dot(n, sunView);
                    if (day < 0.35f) continue;
                    const float uRay = -dot(n, eqUp) / sunDotEqUp;
                    if (uRay <= 0.0f) continue;
                    const float qSq = 1.0f + uRay * (2.0f * day + uRay);
                    if (qSq >= bLo * bLo && qSq <= bHi * bHi) {
                        ++expectedShadowPx;
                        colExpected = true;
                        const std::uint16_t rawR = __builtin_bswap16(bakedFrame[y * width + x]);
                        const std::uint16_t rawU = __builtin_bswap16(unringedFrame[y * width + x]);
                        const int dr = std::abs((((rawR >> 11) & 31) << 3) - (((rawU >> 11) & 31) << 3));
                        const int dg = std::abs((((rawR >> 5) & 63) << 2) - (((rawU >> 5) & 63) << 2));
                        const int db = std::abs(((rawR & 31) << 3) - ((rawU & 31) << 3));
                        if (std::max({dr, dg, db}) >= 24) colDarkened = true;
                        else ++erasedShadowPx;
                    }
                }
                if (colExpected) {
                    ++expectedCols;
                    if (!colDarkened) ++brokenCols;
                }
            }
            assert(expectedCols >= 180);
            assert(expectedShadowPx >= 180);
            if (sunEl >= 0.030f) {
                assert(brokenCols == 0);
            } else {
                // At sunEl = 0.015 (~1 px shadow), at most extreme limb-adjacent 2x2 cells may miss.
                assert(brokenCols * 50 <= expectedCols);
            }
            assert(erasedShadowPx * 50 <= expectedShadowPx);
        }

        // Behind-limb atmosphere-halo pixels overlapping the back ring must composite the back ring
        // underneath the limb glow rather than overwriting or skipping it in single-pass rendering.
        {
            drawSpace(ringedSim, camOblique, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camOblique, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            const Vec cView = camOblique.toView(ringedSim.world(0).center - camOblique.position);
            const Vec eqUp = camOblique.toView(ringN);
            const float dSq = dot(cView, cView);
            const float globeTerm = ringedSpec.radius * ringedSpec.radius - dSq;
            const float rAtm = ringedSpec.radius * 1.024f;
            const float shellTerm = rAtm * rAtm - dSq;
            const float planeD = dot(cView, eqUp);
            int haloBackPx = 0, haloBackLitPx = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray), d = dot(ray, cView);
                    if (d <= 0.0f) continue;
                    const float body = d * d + globeTerm * q;
                    const float air = d * d + shellTerm * q;
                    if (body >= 0.0f || air <= 0.0f) continue;
                    const float uDen = dot(ray, eqUp);
                    if (std::abs(uDen) <= 1e-5f) continue;
                    const float tRing = planeD / uDen;
                    if (tRing <= scene::nearPlane || tRing * q <= d) continue; // strictly behind limb
                    const Vec h = ray * tRing - cView;
                    const float rSq = dot(h, h);
                    if (rSq < ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius ||
                        rSq > ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius) continue;
                    const int idx = std::clamp(static_cast<int>((rSq - ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius) *
                        (static_cast<float>(SpaceMaps::ringLutSize) /
                         (ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius -
                          ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius))), 0, SpaceMaps::ringLutSize - 1);
                    if (localMaps->ringLuts[0].texels[idx].alpha < 150) continue;
                    ++haloBackPx;
                    const std::uint16_t rawR = __builtin_bswap16(bakedFrame[y * width + x]);
                    const std::uint16_t rawU = __builtin_bswap16(unringedFrame[y * width + x]);
                    const int dr = std::abs((((rawR >> 11) & 31) << 3) - (((rawU >> 11) & 31) << 3));
                    const int dg = std::abs((((rawR >> 5) & 63) << 2) - (((rawU >> 5) & 63) << 2));
                    const int db = std::abs(((rawR & 31) << 3) - ((rawU & 31) << 3));
                    if (std::max({dr, dg, db}) >= 16) ++haloBackLitPx;
                }
            }
            assert(haloBackPx >= 12);
            assert(haloBackLitPx * 4 >= haloBackPx * 3);
        }

        // Outer-halo boundary regression: pixels strictly outside the atmosphere (air <= 0) adjacent to
        // the limb where a translucent back ring is visible must be blended once by renderRing, never
        // double-blended by planetDrawCellBackRing (verifies conservative airMargin2 guard).
        {
            const scene::Camera camCloseHalo = makeLookCam(
                ringedSim.world(0).center + sunPerp * (ringedSpec.radius + 320.0f) + ringN * 260.0f,
                ringedSim.world(0).center);
            const Vec cView = camCloseHalo.toView(ringedSim.world(0).center - camCloseHalo.position);
            const float rAtm = ringedSpec.radius * 1.024f;
            const auto closeBox = scene::sphereBounds(cView, rAtm);
            assert(closeBox.right - closeBox.left >= 224 && closeBox.bottom - closeBox.top >= 224);
            drawSpace(ringedSim, camCloseHalo, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camCloseHalo, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            const Vec eqUp = camCloseHalo.toView(ringN);
            const Vec sunView = camCloseHalo.toView(ringedSim.starLight(0));
            const float dSq = dot(cView, cView);
            const float shellTerm = rAtm * rAtm - dSq;
            const float planeD = dot(cView, eqUp);
            const float rInSq = ringedSpec.ringInnerRadius * ringedSpec.ringInnerRadius;
            const float rOutSq = ringedSpec.ringOuterRadius * ringedSpec.ringOuterRadius;
            const float invSpan = static_cast<float>(SpaceMaps::ringLutSize) / (rOutSq - rInSq);
            const std::uint16_t spaceBg = scene::pixel({3, 5, 13});
            int checkedEdgePx = 0, doubleBlendedPx = 0;
            for (int y = std::max(0, closeBox.top); y < std::min(height, closeBox.bottom); ++y) {
                for (int x = std::max(0, closeBox.left); x < std::min(width, closeBox.right); ++x) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray), d = dot(ray, cView);
                    if (d <= 0.0f) continue;
                    const float air = d * d + shellTerm * q;
                    if (air > 0.0f || air < -2.5e5f) continue;
                    if (unringedFrame[y * width + x] != spaceBg) continue; // skip background stars
                    const float uDen = dot(ray, eqUp);
                    if (std::abs(uDen) <= 1e-5f) continue;
                    const float tRing = planeD / uDen;
                    if (tRing <= scene::nearPlane || tRing * q <= d) continue; // strictly behind limb
                    const Vec h = ray * tRing - cView;
                    const float rSq = dot(h, h);
                    if (rSq < rInSq || rSq > rOutSq) continue;
                    const int idx = std::clamp(static_cast<int>((rSq - rInSq) * invSpan), 0, SpaceMaps::ringLutSize - 1);
                    const auto tex = localMaps->ringLuts[0].texels[idx];
                    if (tex.alpha < 40 || tex.alpha > 190) continue;
                    if (dot(h, sunView) <= 0.0f) continue;
                    ++checkedEdgePx;
                    // Upper bound for a single blend over space at max phase (1.08) + Bayer dither tolerance.
                    const int maxR = std::min(255, 8 + ((tex.r * tex.alpha) >> 8) + 24);
                    const int maxG = std::min(255, 8 + ((tex.g * tex.alpha) >> 8) + 24);
                    const int maxB = std::min(255, 16 + ((tex.b * tex.alpha) >> 8) + 24);
                    const std::uint16_t raw = __builtin_bswap16(bakedFrame[y * width + x]);
                    const int r = ((raw >> 11) & 31) << 3;
                    const int g = ((raw >> 5) & 63) << 2;
                    const int b = (raw & 31) << 3;
                    if (r > maxR || g > maxG || b > maxB) ++doubleBlendedPx;
                }
            }
            assert(checkedEdgePx >= 10);
            assert(doubleBlendedPx == 0);
        }

        // Close-up foreshortened sharp penumbra regression: rolled close-up camera slicing across the
        // B-ring planet-shadow boundary exercises hasMid && smallSpan spans in drawRingSpanPenumbra;
        // rendered penumbra luma must stay aligned with analytical per-pixel shadow (no linear-(u,v)
        // perspective shift).
        const float penEdgeS = -1.55f;
        const float penEdgeP = std::sqrt(std::max(0.0f, 1.0f - (penEdgeS * sunDotN) * (penEdgeS * sunDotN)));
        const SectorPos penEdgePt = ringedSim.world(0).center
            + sunInPlane * (penEdgeS * ringedSpec.radius)
            + sunPerp * (penEdgeP * ringedSpec.radius);
        const SectorPos penEye = penEdgePt + sunPerp * 420.0f - sunInPlane * 260.0f + ringN * 50.0f;
        const Vec penFwd = unit((penEdgePt - sunPerp * 60.0f) - penEye);
        const Vec penR0 = unit(cross(ringN, penFwd));
        const Vec penU0 = cross(penFwd, penR0);
        const Vec penRight = unit(penR0 * std::cos(1.75f) + penU0 * std::sin(1.75f));
        const scene::Camera camClosePenumbra{penEye, penFwd, penRight, cross(penFwd, penRight)};
        {
            drawSpace(ringedSim, camClosePenumbra, *localMaps, bakedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(unringedSim, camClosePenumbra, *localMaps, unringedFrame.data(), {}, nullptr, SpaceBakeMode::full);
            const Vec cView = camClosePenumbra.toView(ringedSim.world(0).center - camClosePenumbra.position);
            const Vec eqUp = camClosePenumbra.toView(ringN);
            const Vec sunView = camClosePenumbra.toView(ringedSim.starLight(0));
            const double planeD = cView.x * eqUp.x + cView.y * eqUp.y + cView.z * eqUp.z;
            const double sgn = planeD > 0.0 ? 1.0 : -1.0;
            const double nx = eqUp.x * sgn, ny = eqUp.y * sgn, nz = eqUp.z * sgn;
            const double absD = std::abs(planeD);
            const double sunDotEqUp = sunView.x * eqUp.x + sunView.y * eqUp.y + sunView.z * eqUp.z;
            const double sunInc = 0.38 + 0.62 * std::min(1.0, std::abs(sunDotEqUp) * 2.4);
            const double sideFactor = (sunDotEqUp * planeD <= 0.0) ? 1.0 : 0.62;
            const double ringBaseLight = 0.95 * sunInc * sideFactor;
            const double R = static_cast<double>(ringedSpec.radius);
            const double rInSq = static_cast<double>(ringedSpec.ringInnerRadius) * ringedSpec.ringInnerRadius;
            const double rOutSq = static_cast<double>(ringedSpec.ringOuterRadius) * ringedSpec.ringOuterRadius;
            const double invSpan = static_cast<double>(SpaceMaps::ringLutSize) / (rOutSq - rInSq);
            const std::uint16_t spaceBg = scene::pixel({3, 5, 13});
            int checkedPenumbraPx = 0;
            int shiftedPenumbraPx = 0;
            double maxPenumbraErr = 0.0;
            for (int y = 0; y < height; ++y) {
                const double ry = (height * 0.5 - (y + 0.5)) / scene::focal;
                for (int x = 0; x < width; ++x) {
                    if (unringedFrame[y * width + x] != spaceBg) continue;
                    const double rx = (x + 0.5 - width * 0.5) / scene::focal;
                    const double w = rx * nx + ry * ny + nz;
                    if (w <= 1e-4) continue;
                    const double t = absD / w;
                    if (t <= scene::nearPlane + 1.0) continue;
                    const double hx = rx * t - cView.x, hy = ry * t - cView.y, hz = t - cView.z;
                    const double rSq = hx * hx + hy * hy + hz * hz;
                    if (rSq < rInSq * 1.08 || rSq > rOutSq * 0.92) continue;
                    const int lutIdx = std::clamp(static_cast<int>((rSq - rInSq) * invSpan), 0, SpaceMaps::ringLutSize - 1);
                    const auto tex = localMaps->ringLuts[0].texels[lutIdx];
                    if (tex.alpha < 150) continue;
                    const double sp = hx * sunView.x + hy * sunView.y + hz * sunView.z;
                    if (sp >= 0.0) continue;
                    const double perpSq = (rSq - sp * sp) / (R * R);
                    if (perpSq < 0.88 || perpSq > 1.12) continue;
                    const double st = std::clamp((perpSq - 0.93) / 0.14, 0.0, 1.0);
                    const double sunLit = 0.06 + 0.94 * st * st * (3.0 - 2.0 * st);
                    const double sdot = rx * sunView.x + ry * sunView.y + sunView.z;
                    const double phase = sdot > 0.0
                        ? (0.90 + 0.18 * sdot / std::sqrt(rx * rx + ry * ry + 1.0)) : 0.90;
                    const double litF = std::clamp((0.05 + ringBaseLight * sunLit) * phase, 0.04, 1.0);
                    const double a = tex.alpha / 255.0;
                    const double er = 3.0 * (1.0 - a) + tex.r * a * litF;
                    const double eg = 5.0 * (1.0 - a) + tex.g * a * litF;
                    const double eb = 13.0 * (1.0 - a) + tex.b * a * litF;
                    const double expLuma = 0.299 * er + 0.587 * eg + 0.114 * eb;
                    const double err = std::abs(pixelLuma(bakedFrame[y * width + x]) - expLuma);
                    ++checkedPenumbraPx;
                    if (err > maxPenumbraErr) maxPenumbraErr = err;
                    if (err > 18.0) ++shiftedPenumbraPx;
                }
            }
            assert(checkedPenumbraPx >= 100);
            assert(shiftedPenumbraPx == 0 && maxPenumbraErr <= 18.0);
        }

        // Bit-exact serial / dual-core / reverse-order / SRAM-banded parity across oblique, shadow, wing-only,
        // close-up inside-ring (8x8 planet + clipped spans), grazing, near-edge-on, zero-roll grazing, crest,
        // close-up Cassini, near-equinox 8x8 shadow, and far cameras.
        const scene::Camera camCloseInRing = makeLookCam(
            ringedSim.world(0).center + sunPerp * (ringedSpec.radius + 178.0f) + ringN * 140.0f,
            ringedSim.world(0).center);
        const scene::Camera camGraze = makeLookCam(
            ringedSim.world(0).center + ringX * 840.0f + ringN * 85.0f,
            ringedSim.world(0).center);
        const scene::Camera camNearEdgeOn = makeLookCam(
            ringedSim.world(0).center + ringX * 2200.0f + ringN * 5.0f,
            ringedSim.world(0).center);
        const scene::Camera camFarOffCenter = makeLookCam(
            ringedSim.world(0).center + sunPerp * 12000.0f,
            ringedSim.world(0).center + sunInPlane * 4200.0f);
        const SectorPos closeYawParEye = ringedSim.world(0).center + sunInPlane * 816.0f + ringN * 90.0f;
        const Vec closeYawParFwd0 = unit(ringedSim.world(0).center - closeYawParEye);
        const Vec closeYawParR0 = unit(cross(ringN, closeYawParFwd0));
        const Vec closeYawParFwd = unit(closeYawParFwd0 * std::cos(1.15f) + closeYawParR0 * std::sin(1.15f));
        const Vec closeYawParR = unit(cross(ringN, closeYawParFwd));
        const scene::Camera camCloseYawPos{closeYawParEye, closeYawParFwd, closeYawParR, cross(closeYawParFwd, closeYawParR)};
        HostParallelRunner pool;
        const scene::ParallelExecutor revExec{
            [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
            },
            nullptr
        };
        std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
        std::uint16_t* const bands[2]{band0.data(), band1.data()};
        std::vector<std::uint16_t> serialOut(width * height), parOut(width * height), revOut(width * height);
        for (const auto& cam : {camOblique, camShadow, camWingOnly, camCloseInRing, camGraze,
                                camNearEdgeOn, camGrazeZeroRoll, camZeroRollHigh, camTinyRoll,
                                camCrest, camCloseCassini, camFarOffCenter, camCloseYawPos,
                                camClosePenumbra}) {
            drawSpace(ringedSim, cam, *localMaps, serialOut.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(ringedSim, cam, *localMaps, parOut.data(), pool.executor(), bands, SpaceBakeMode::full);
            drawSpace(ringedSim, cam, *localMaps, revOut.data(), revExec, bands, SpaceBakeMode::full);
            assert(serialOut == parOut);
            assert(serialOut == revOut);
        }
        drawSpace(eqRinged, camCloseEquinox, *localMaps, serialOut.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(eqRinged, camCloseEquinox, *localMaps, parOut.data(), pool.executor(), bands, SpaceBakeMode::full);
        drawSpace(eqRinged, camCloseEquinox, *localMaps, revOut.data(), revExec, bands, SpaceBakeMode::full);
        assert(serialOut == parOut);
        assert(serialOut == revOut);
        assert(localMaps->ringLuts[0].key.valid && localMaps->ringLuts[0].key.seed == ringedSpec.seed);

        // View::draw stays in space rendering for a gas giant even when altitude <= 120 m (no rocky/ice cloud veil).
        Survey closeGiant = ringedSim;
        closeGiant.teleport(closeGiant.world(0).center + Vec{0.0f, 0.0f, -(ringedSpec.radius + 115.0f)}, {0.0f, 0.0f, 1.0f});
        view.draw(closeGiant, frame.data(), depth.data());
        int distinct = 0;
        const std::uint16_t firstPx = frame[0];
        for (int i = 1; i < width * height; ++i) {
            if (frame[i] != firstPx) ++distinct;
        }
        assert(distinct > width * height / 6);
    }
    (void)space;
}

void checkOrbitingMoons(SpaceMaps& space, View& view,
                        std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    static_assert(sizeof(SpaceMaps) <= 832u * 1024u, "SpaceMaps must fit within 832 KiB PSRAM budget");
    constexpr double twoPiD = 6.28318530717958647692;
    auto makeLookCam = [](SectorPos eye, SectorPos target) {
        const Vec fwd = unit(target - eye);
        const Vec refUp = std::abs(fwd.y) > 0.92f ? Vec{0.0f, 0.0f, 1.0f} : up;
        const Vec right = unit(cross(refUp, fwd), {1.0f, 0.0f, 0.0f});
        return scene::Camera{eye, fwd, right, cross(fwd, right)};
    };
    auto findMoonById = [](const Survey& s, BodyId id) -> int {
        for (unsigned i = 0; i < s.activeMoonCount(); ++i) {
            if (s.moon(i).id == id) return static_cast<int>(i);
        }
        return -1;
    };

    // 1. Curated (0,0,0) moons (Ash Moon on Copper Canyon, Ivory Moon on Saffron Ring) and moonless Glacier Basin.
    {
        Survey start;
        const BodyId ashId = makeBodyId({0, 0, 0}, 32u);
        const BodyId ivoryId = makeBodyId({0, 0, 0}, 34u);
        assert(start.activeMoonCount() >= 2u);
        const int ai = findMoonById(start, ashId);
        const int ii = findMoonById(start, ivoryId);
        assert(ai >= 0 && ii >= 0);
        const auto& ash = start.moon(static_cast<unsigned>(ai));
        const auto& ivory = start.moon(static_cast<unsigned>(ii));
        assert(std::strcmp(ash.name, "Ash Moon") == 0 && ash.kind == MoonKind::basaltic);
        assert(std::strcmp(ivory.name, "Ivory Moon") == 0 && ivory.kind == MoonKind::icy);
        assert(ash.parentWorldId == curatedCopperId && ivory.parentWorldId == curatedRingedId);
        assert(ash.exclusionRadius > ash.radius + 20.0f);
        assert(ash.orbitRadius - ash.exclusionRadius > start.world(ash.parentWorld).radius + 120.0f);
        assert(ivory.orbitRadius > start.world(ivory.parentWorld).ringOuterRadius + ivory.exclusionRadius + 100.0f);
        assert(magnitude(ash.center - start.position()) > 500.0f);
        // Ash Moon at t=0 is ~93.5 deg from Amber Sun (clear half phase, no startup solar transit).
        const float ashSunCos = dot(unit(ash.center - start.world(ash.parentWorld).center),
                                    start.starLight(ash.parentWorld));
        assert(std::abs(ashSunCos) < 0.20f);
        // Glacier Basin in (1,0,1) remains moonless.
        const SectorData glacierSec = generateSector(defaultUniverseSeed, currentGenVersion, {1, 0, 1});
        assert(glacierSec.moonCount == 0u);
    }

    // 2. Procedural 1,024-sector scan: moon occurrence, stable BodyIds, confinement, zero collisions, tidal lock.
    {
        unsigned basalticSeen = 0, icySeen = 0, rockyMoonSeen = 0, giant1MoonSeen = 0, giant2MoonSeen = 0;
        const SectorCoord origin{123456, -78912, 34567};
        for (int dz = 0; dz < 16; ++dz) {
            for (int dy = 0; dy < 8; ++dy) {
                for (int dx = 0; dx < 8; ++dx) {
                    const SectorCoord c{origin.x + dx, origin.y + dy, origin.z + dz};
                    const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                    if (!sec.hasSystem) {
                        assert(sec.moonCount == 0u);
                        continue;
                    }
                    assert(sec.moonCount <= maxMoonsPerSector);
                    unsigned perWorld[maxWorldsPerSector]{};
                    const SectorMoon* worldMoons[maxWorldsPerSector][maxMoonsPerWorld]{};
                    for (unsigned mi = 0; mi < sec.moonCount; ++mi) {
                        const auto& sm = sec.moons[mi];
                        assert(sm.homeSector == c);
                        assert(sm.parentWorldIndex < sec.worldCount);
                        assert(sm.parentWorldId == sec.worlds[sm.parentWorldIndex].id);
                        assert(sm.id != 0ull && sm.id != sec.star.id);
                        for (unsigned wi = 0; wi < sec.worldCount; ++wi) assert(sm.id != sec.worlds[wi].id);
                        for (unsigned mj = 0; mj < mi; ++mj) assert(sm.id != sec.moons[mj].id);
                        assert(sm.radius >= 34.0f && sm.radius <= 56.0f);
                        assert(sm.exclusionRadius >= sm.radius + 20.0f - 0.01f);
                        assert(sm.orbitRate > 0.0f && sm.orbitRadius > 0.0f);
                        assert(std::abs(magnitude(sm.orbitNormal) - 1.0f) < 1e-4f);
                        assert(std::abs(magnitude(sm.orbitRight) - sm.orbitRadius) < 0.05f);
                        assert(std::abs(magnitude(sm.orbitForward) - sm.orbitRadius) < 0.05f);
                        assert(std::abs(dot(sm.orbitRight, sm.orbitForward)) < 1e-3f * sm.orbitRadius * sm.orbitRadius);
                        assert(std::abs(dot(sm.orbitRight, sm.orbitNormal)) < 1e-3f * sm.orbitRadius);
                        assert(std::abs(dot(sm.orbitForward, sm.orbitNormal)) < 1e-3f * sm.orbitRadius);
                        // Verify right-handed cross(uRight, uForward) == orbitNormal.
                        const Vec uR = sm.orbitRight * (1.0f / sm.orbitRadius);
                        const Vec uF = sm.orbitForward * (1.0f / sm.orbitRadius);
                        assert(dot(cross(uR, uF), sm.orbitNormal) > 0.999f);
                        const auto& pw = sec.worlds[sm.parentWorldIndex];
                        const float innerObstacle = std::max({pw.radius, pw.exclusionRadius, pw.ringOuterRadius});
                        assert(sm.orbitRadius - sm.exclusionRadius > innerObstacle + 40.0f);
                        if (sm.kind == MoonKind::basaltic) ++basalticSeen;
                        else ++icySeen;
                        assert(perWorld[sm.parentWorldIndex] < maxMoonsPerWorld);
                        worldMoons[sm.parentWorldIndex][perWorld[sm.parentWorldIndex]++] = &sm;
                    }
                    for (unsigned wi = 0; wi < sec.worldCount; ++wi) {
                        const auto& pw = sec.worlds[wi];
                        if (pw.kind == WorldKind::gasGiant) {
                            if (perWorld[wi] == 1u) ++giant1MoonSeen;
                            else if (perWorld[wi] == 2u) ++giant2MoonSeen;
                        } else if (perWorld[wi] == 1u) {
                            ++rockyMoonSeen;
                        }
                        if (perWorld[wi] == 2u) {
                            const auto* m0 = worldMoons[wi][0];
                            const auto* m1 = worldMoons[wi][1];
                            assert(m1->orbitRadius - m0->orbitRadius > m0->exclusionRadius + m1->exclusionRadius + 30.0f);
                        }
                        for (unsigned k = 0; k < perWorld[wi]; ++k) {
                            const auto* sm = worldMoons[wi][k];
                            // Full planet + moon orbit confinement strictly inside homeSector.
                            const float worstReach = pw.orbitRadius + sm->orbitRadius + sm->radius;
                            assert(std::abs(sec.star.center.local.x) + worstReach < halfSector &&
                                   std::abs(sec.star.center.local.y) + worstReach < halfSector &&
                                   std::abs(sec.star.center.local.z) + worstReach < halfSector);
                        }
                    }
                }
            }
        }
        assert(basalticSeen >= 20u && icySeen >= 20u);
        assert(rockyMoonSeen >= 15u && giant1MoonSeen >= 3u && giant2MoonSeen >= 3u);

        // Exact tidal lock at arbitrary clocks up to 1e9 s on both curated moons.
        for (double clk : {0.0, 37.5, 110.0, 275.0, 1e6, 1e9}) {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = clk;
            Survey s;
            assert(s.loadSave(sv));
            for (unsigned mi = 0; mi < s.activeMoonCount(); ++mi) {
                const auto& m = s.moon(mi);
                const auto& pw = s.world(m.parentWorld);
                const Vec rel = m.center - pw.center;
                assert(std::abs(magnitude(rel) - m.orbitRadius) < 0.05f);
                const Vec toParentBody = s.moonWorldToBody(unit(pw.center - m.center), mi);
                assert(magnitude(toParentBody - Vec{-1.0f, 0.0f, 0.0f}) < 1e-4f);
                assert(std::abs(dot(m.bodyRight, m.bodyUp)) < 1e-4f);
                assert(std::abs(dot(m.bodyRight, m.bodyForward)) < 1e-4f);
                assert(std::abs(dot(m.bodyUp, m.bodyForward)) < 1e-4f);
                assert(dot(cross(m.bodyRight, m.bodyUp), m.bodyForward) > 0.999f);
            }
        }
    }

    // 3. Space rendering: host-star phases (crescent/quarter/full), finite-star parent eclipses (total + penumbra),
    //    and host-star solar transit silhouette.
    {
        auto localMaps = std::make_unique<SpaceMaps>();
        const StarSpec stars[1]{{
            "Test Star", StarKind::yellowG, makeBodyId({50, 0, 0}, 0u),
            {{50, 0, 0}, {0.0f, 0.0f, 15000.0f}}, 900.0f, 1305.0f, 0.04f, 0x101u
        }};
        const WorldSpec worlds[1]{{
            "Test Planet", "Test Star", "Plateau", "Calm",
            WorldKind::canyonRocky, makeBodyId({50, 0, 0}, 16u), 0u,
            {{50, 0, 0}, {0.0f, 0.0f, 0.0f}}, 340.0f, 0x202u, 0.25f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {50, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.0f, 0.0f, 0.0f, false, 0.0f,
            {0.0f, 1.0f, 0.0f}, 0.0f, 0.0f
        }};
        auto makeMoonSim = [&](Vec relPos, MoonKind kind, std::uint32_t seed) {
            const float rad = magnitude(relPos);
            const Vec uR = unit(relPos);
            const Vec n = std::abs(uR.y) < 0.9f ? unit(cross(uR, cross(up, uR))) : Vec{0.0f, 0.0f, 1.0f};
            const Vec uF = unit(cross(n, uR));
            const MoonSpec ms[1]{{
                "Test Moon", kind, makeBodyId({50, 0, 0}, 32u), 0u, {50, 0, 0},
                uR * rad, uF * rad, n, rad, 0.0f, 0.0f, 45.0f, 68.0f, seed
            }};
            return Survey(stars, 1u, worlds, 1u, {{50, 0, 0}, {8000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, 1u);
        };
        auto measureDiscLuma = [&](const Survey& sim, const scene::Camera& cam, double& meanLuma, int& litPx, int& discPx) {
            drawSpace(sim, cam, *localMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
            const auto& m = sim.moon(0);
            const Vec cView = cam.toView(m.center - cam.position);
            const float globe = m.radius * m.radius - dot(cView, cView);
            double sum = 0.0;
            litPx = 0;
            discPx = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray), d = dot(ray, cView);
                    if (d > 0.0f && d * d + globe * q > 0.0f) {
                        const double l = pixelLuma(frame[y * width + x]);
                        sum += l;
                        if (l > 12.0) ++litPx;
                        ++discPx;
                    }
                }
            }
            meanLuma = discPx > 0 ? sum / discPx : 0.0;
        };

        // Moon on sunlit side (+X from planet, star at +Z): exact full, 90 deg quarter, and ~136 deg crescent views.
        const Survey phaseSim = makeMoonSim({920.0f, 0.0f, 0.0f}, MoonKind::basaltic, 0x7711u);
        const SectorPos mc = phaseSim.moon(0).center;
        const Vec toSun = phaseSim.moonStarLight(0);
        const Vec ortho = unit(cross(up, toSun));
        double fullLuma = 0.0, quarterLuma = 0.0, crescentLuma = 0.0;
        int fullLit = 0, quarterLit = 0, crescentLit = 0, fullDisc = 0, quarterDisc = 0, crescentDisc = 0;
        measureDiscLuma(phaseSim, makeLookCam(mc + toSun * 220.0f, mc), fullLuma, fullLit, fullDisc);
        measureDiscLuma(phaseSim, makeLookCam(mc + ortho * 220.0f, mc), quarterLuma, quarterLit, quarterDisc);
        measureDiscLuma(phaseSim, makeLookCam(mc + unit(ortho * 0.72f - toSun * 0.69f) * 220.0f, mc),
                        crescentLuma, crescentLit, crescentDisc);
        assert(fullDisc > 4000 && quarterDisc > 4000 && crescentDisc > 4000);
        assert(fullLuma > quarterLuma * 1.45 && quarterLuma > crescentLuma * 1.45);
        assert(fullLit > fullDisc * 9 / 10);
        assert(quarterLit > quarterDisc * 35 / 100 && quarterLit < quarterDisc * 65 / 100);
        assert(crescentLit > crescentDisc / 20 && crescentLit < crescentDisc * 35 / 100);

        // Parent-planet eclipse test (star at +Z 15000, planet R=340 at origin, d=900 behind planet):
        // tanAlpha = 900/15000 = 0.06 -> rUmbra = 340 - 54 = 286, rPenumbra = 340 + 54 = 394.
        // Compare same camera-to-moon offset (220 m toward +Z, slightly off-axis so planet doesn't block camera):
        //   un-eclipsed at (520, 0, -900) vs penumbra at (340, 0, -900) vs total umbra at (0, 0, -900).
        const Survey umbraSim = makeMoonSim({0.0f, 0.0f, -900.0f}, MoonKind::icy, 0x8822u);
        const Survey penumbraSim = makeMoonSim({340.0f, 0.0f, -900.0f}, MoonKind::icy, 0x8822u);
        const Survey unEclipsedSim = makeMoonSim({520.0f, 0.0f, -900.0f}, MoonKind::icy, 0x8822u);
        double umbraLuma = 0.0, penumbraLuma = 0.0, unEclipsedLuma = 0.0;
        int uLit = 0, pLit = 0, nLit = 0, eDisc = 0;
        measureDiscLuma(umbraSim, makeLookCam(umbraSim.moon(0).center + Vec{60.0f, 0.0f, 220.0f}, umbraSim.moon(0).center),
                        umbraLuma, uLit, eDisc);
        measureDiscLuma(penumbraSim, makeLookCam(penumbraSim.moon(0).center + Vec{60.0f, 0.0f, 220.0f}, penumbraSim.moon(0).center),
                        penumbraLuma, pLit, eDisc);
        measureDiscLuma(unEclipsedSim, makeLookCam(unEclipsedSim.moon(0).center + Vec{60.0f, 0.0f, 220.0f}, unEclipsedSim.moon(0).center),
                        unEclipsedLuma, nLit, eDisc);
        assert(unEclipsedLuma > 130.0);
        assert(umbraLuma < unEclipsedLuma * 0.25);
        assert(penumbraLuma > umbraLuma * 1.8 && penumbraLuma < unEclipsedLuma * 0.85);

        // Solar transit in space: moon directly between camera and host star punches dark circular silhouette over star.
        // Star R=900 at z=15000 (apparent r~13 px from z=500); moon R=45 at z=1850 (apparent r~7 px from z=500).
        const Survey transitSim = makeMoonSim({0.0f, 0.0f, 1850.0f}, MoonKind::basaltic, 0x9933u);
        const scene::Camera camTransit = makeLookCam({{50, 0, 0}, {0.0f, 0.0f, 500.0f}}, stars[0].center);
        drawSpace(transitSim, camTransit, *localMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const double centerLuma = pixelLuma(frame[(height / 2) * width + (width / 2)]);
        const double starRimLuma = pixelLuma(frame[(height / 2) * width + (width / 2 + 10)]);
        assert(centerLuma < 35.0 && starRimLuma > 140.0);
    }

    // 4. Ringed gas giant front/back & node-straddling ring occultation + bit-exact parallel/banded parity.
    {
        auto localMaps = std::make_unique<SpaceMaps>();
        const StarSpec stars[1]{{
            "Ring Star", StarKind::yellowG, makeBodyId({60, 0, 0}, 0u),
            {{60, 0, 0}, {12000.0f, 5500.0f, 10000.0f}}, 980.0f, 1421.0f, 0.04f, 0x301u
        }};
        const WorldSpec ringedWorld[1]{{
            "Ring Giant", "Ring Star", "Gas giant", "Upper cloud bands",
            WorldKind::gasGiant, makeBodyId({60, 0, 0}, 16u), 0u,
            {{60, 0, 0}, {0.0f, 0.0f, 0.0f}}, 460.0f, 0x54321u, 0.30f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {60, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.0f, 0.0f, 0.0f, false, 605.0f,
            {0.0f, 1.0f, 0.0f}, 690.0f, 975.0f
        }};
        WorldSpec unringedWorld[1] = {ringedWorld[0]};
        unringedWorld[0].ringInnerRadius = 0.0f;
        unringedWorld[0].ringOuterRadius = 0.0f;

        auto makeRingMoonSims = [&](Vec moonPos) {
            const float rad = magnitude(moonPos);
            const Vec uR = unit(moonPos);
            const Vec n = std::abs(uR.y) < 0.9f ? unit(cross(uR, cross(up, uR))) : Vec{0.0f, 0.0f, 1.0f};
            const Vec uF = unit(cross(n, uR));
            const MoonSpec ms[1]{{
                "Ring Moon", MoonKind::icy, makeBodyId({60, 0, 0}, 32u), 0u, {60, 0, 0},
                uR * rad, uF * rad, n, rad, 0.0f, 0.0f, 52.0f, 74.0f, 0x4444u
            }};
            return std::make_pair(
                Survey(stars, 1u, ringedWorld, 1u, {{60, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, 1u),
                Survey(stars, 1u, unringedWorld, 1u, {{60, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, 1u));
        };

        std::vector<std::uint16_t> withRing(width * height), noRing(width * height);
        auto countMoonDiffs = [&](const Survey& rSim, const Survey& uSim, const scene::Camera& cam,
                                  int& topDiff, int& topTotal, int& botDiff, int& botTotal) {
            drawSpace(rSim, cam, *localMaps, withRing.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(uSim, cam, *localMaps, noRing.data(), {}, nullptr, SpaceBakeMode::full);
            const auto& m = rSim.moon(0);
            const Vec cView = cam.toView(m.center - cam.position);
            const float globe = m.radius * m.radius - dot(cView, cView);
            const float midY = height * 0.5f - (cView.y / cView.z) * scene::focal;
            topDiff = topTotal = botDiff = botTotal = 0;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const Vec ray = scene::rayAt(x + 0.5f, y + 0.5f);
                    const float q = dot(ray, ray), d = dot(ray, cView);
                    if (d > 0.0f && d * d + globe * q > 0.0f) {
                        const bool diff = (withRing[y * width + x] != noRing[y * width + x]);
                        if (static_cast<float>(y) < midY - 1.0f) {
                            ++topTotal;
                            if (diff) ++topDiff;
                        } else if (static_cast<float>(y) > midY + 1.0f) {
                            ++botTotal;
                            if (diff) ++botDiff;
                        }
                    }
                }
            }
        };

        // Case 4A: Moon behind far ring (camera at +Y/+Z looking toward -Z; moon at -Y/-Z behind B-ring at r~845).
        auto [behindR, behindU] = makeRingMoonSims({960.0f, -260.0f, -780.0f});
        const scene::Camera camBehind = makeLookCam({{60, 0, 0}, {660.0f, 420.0f, 1200.0f}}, behindR.moon(0).center);
        int tD = 0, tT = 0, bD = 0, bT = 0;
        countMoonDiffs(behindR, behindU, camBehind, tD, tT, bD, bT);
        assert(tT + bT > 30 && tD + bD > (tT + bT) / 2);

        // Case 4B: Moon strictly in front of near ring (camera at +Y/+Z; moon above ring plane in foreground).
        auto [frontR, frontU] = makeRingMoonSims({420.0f, 420.0f, 1080.0f});
        const scene::Camera camFront = makeLookCam({{60, 0, 0}, {520.0f, 760.0f, 1950.0f}}, frontR.moon(0).center);
        countMoonDiffs(frontR, frontU, camFront, tD, tT, bD, bT);
        assert(tT + bT > 200 && tD == 0 && bD == 0);

        // Case 4C: Foreground moon straddling the ring plane (powerDist(M)=616 < powerDist(P)=652, camera at y=+50
        // looking down across A-ring [r~890..970] at moon centered on y=0 at r=1060 -> upper half sits above ring
        // plane [0 diffs], lower half sits behind front ring [composited cleanly via blendBackRingPixel]).
        auto [straddleR, straddleU] = makeRingMoonSims({1060.0f, 0.0f, 0.0f});
        const scene::Camera camStraddle = makeLookCam({{60, 0, 0}, {650.0f, 50.0f, 460.0f}}, straddleR.moon(0).center);
        countMoonDiffs(straddleR, straddleU, camStraddle, tD, tT, bD, bT);
        assert(tT > 100 && bT > 100);
        assert(tD == 0);
        assert(bD > bT / 2);

        // Bit-exact serial / dual-core / reverse-order / SRAM-banded parity across all ring-moon geometries
        // and adaptive moon patch tiers (2x2, 4x4, 8x8, 16x16), including close-up moon in front of ring.
        const scene::Camera camMed8 = makeLookCam(
            frontR.moon(0).center + Vec{0.0f, 30.0f, 195.0f}, frontR.moon(0).center);
        const scene::Camera camClose16 = makeLookCam(
            frontR.moon(0).center + Vec{0.0f, 20.0f, 92.0f}, frontR.moon(0).center);
        HostParallelRunner pool;
        const scene::ParallelExecutor revExec{
            [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
            },
            nullptr
        };
        std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
        std::uint16_t* const bands[2]{band0.data(), band1.data()};
        std::vector<std::uint16_t> serialOut(width * height), parOut(width * height), revOut(width * height);
        for (const auto& pair : std::array<std::pair<const Survey*, scene::Camera>, 5>{{
                 {&behindR, camBehind}, {&frontR, camFront}, {&straddleR, camStraddle},
                 {&frontR, camMed8}, {&frontR, camClose16}}}) {
            drawSpace(*pair.first, pair.second, *localMaps, serialOut.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(*pair.first, pair.second, *localMaps, parOut.data(), pool.executor(), bands, SpaceBakeMode::full);
            drawSpace(*pair.first, pair.second, *localMaps, revOut.data(), revExec, bands, SpaceBakeMode::full);
            assert(serialOut == parOut);
            assert(serialOut == revOut);
        }
        // Close-up moon well outside the ring disk (ringMinDist >= |hitPt|) must match unringed world bit-for-bit.
        countMoonDiffs(frontR, frontU, camClose16, tD, tT, bD, bT);
        assert(tT > 15000 && bT > 15000 && tD == 0 && bD == 0);
    }

    // 5. Parent-planet atmospheric sky projection: position/size continuity across altitude=120 m,
    //    lunar eclipse from surface, solar transit over host star, foreground terrain clipping, and draw==drawDirect parity.
    {
        auto localMaps = std::make_unique<SpaceMaps>();
        HostParallelRunner pool;
        auto localView = std::make_unique<View>(*localMaps, pool.executor());
        const StarSpec stars[1]{{
            "Sky Star", StarKind::yellowG, makeBodyId({70, 0, 0}, 0u),
            {{70, 0, 0}, {0.0f, 15000.0f, 0.0f}}, 900.0f, 1305.0f, 0.04f, 0x701u
        }};
        const WorldSpec worlds[1]{{
            "Sky World", "Sky Star", "Plateau", "Calm",
            WorldKind::canyonRocky, makeBodyId({70, 0, 0}, 16u), 0u,
            {{70, 0, 0}, {0.0f, 0.0f, 0.0f}}, 340.0f, 0x702u, 0.25f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {70, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.0f, 0.0f, 0.0f, false, 0.0f,
            {0.0f, 1.0f, 0.0f}, 0.0f, 0.0f
        }};
        auto makeSkySim = [&](Vec moonRel, bool withMoon) {
            if (!withMoon) {
                return Survey(stars, 1u, worlds, 1u, {{70, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u);
            }
            const float rad = magnitude(moonRel);
            const Vec uR = unit(moonRel);
            const Vec n = std::abs(uR.y) < 0.9f ? unit(cross(uR, cross(up, uR))) : Vec{0.0f, 0.0f, 1.0f};
            const Vec uF = unit(cross(n, uR));
            const MoonSpec ms[1]{{
                "Sky Moon", MoonKind::icy, makeBodyId({70, 0, 0}, 32u), 0u, {70, 0, 0},
                uR * rad, uF * rad, n, rad, 0.0f, 0.0f, 54.0f, 76.0f, 0x703u
            }};
            return Survey(stars, 1u, worlds, 1u, {{70, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, 1u);
        };

        std::vector<std::uint16_t> withM(width * height), noM(width * height), directOut(width * height);
        std::vector<std::uint16_t> zWith(width * height), zNo(width * height), zDirect(width * height);

        // 5A. Nighttime full moon vs lunar eclipse from the night-side hemisphere (-Y, star at +Y 15000).
        // Moon at (420, -860, 0) is un-eclipsed & brightly lit; moon at (0, -900, 0) is deep in planet umbra!
        Survey nightFull = makeSkySim({420.0f, -860.0f, 0.0f}, true);
        Survey nightNone = makeSkySim({420.0f, -860.0f, 0.0f}, false);
        Survey nightEclipse = makeSkySim({0.0f, -900.0f, 0.0f}, true);
        const SectorPos nightObs = nightFull.surface({0.0f, -1.0f, 0.0f}, 0) + Vec{0.0f, -12.0f, 0.0f};
        const Vec toFullMoon = unit(nightFull.moon(0).center - nightObs);
        nightFull.teleport(nightObs, toFullMoon);
        nightNone.teleport(nightObs, toFullMoon);
        localView->draw(nightFull, withM.data(), zWith.data());
        localView->drawDirect(nightFull, directOut.data(), zDirect.data());
        assert(withM == directOut);
        assert(zWith == zDirect);
        // Verify read-only prepareSky did not allocate or bake any moon slots.
        assert(localMaps->moonBakeRowsTotal == 0u);
        localView->draw(nightNone, noM.data(), zNo.data());
        assert(zWith == zNo);
        int moonSkyPx = 0, terrainDiff = 0;
        double fullSkyLuma = 0.0, bgSkyLuma = 0.0;
        for (int i = 0; i < width * height; ++i) {
            if (zWith[i] != 0) {
                if (withM[i] != noM[i]) ++terrainDiff;
            } else if (withM[i] != noM[i]) {
                ++moonSkyPx;
                fullSkyLuma += pixelLuma(withM[i]);
                bgSkyLuma += pixelLuma(noM[i]);
            }
        }
        assert(terrainDiff == 0);
        assert(moonSkyPx > 350);
        assert(fullSkyLuma / moonSkyPx > bgSkyLuma / moonSkyPx + 95.0);

        // Same night hemisphere looking straight down (-Y) at eclipsed moon in planet umbra.
        const Vec toEclMoon = unit(nightEclipse.moon(0).center - nightObs);
        nightEclipse.teleport(nightObs, toEclMoon);
        nightNone.teleport(nightObs, toEclMoon);
        localView->draw(nightEclipse, withM.data(), zWith.data());
        localView->draw(nightNone, noM.data(), zNo.data());
        int eclPx = 0;
        double eclSum = 0.0;
        for (int i = 0; i < width * height; ++i) {
            if (zWith[i] == 0 && withM[i] != noM[i]) {
                ++eclPx;
                eclSum += pixelLuma(withM[i]);
            }
        }
        assert(eclPx > 100);
        assert(eclSum / eclPx < (fullSkyLuma / moonSkyPx) * 0.45);

        // 5B. Daytime solar transit from parent surface (+Y hemisphere, star at +Y 15000, moon at (0, +900, 0)):
        // Moon punches a crisp dark circular silhouette right through the blinding daytime host star!
        Survey dayTransit = makeSkySim({0.0f, 900.0f, 0.0f}, true);
        Survey daySunOnly = makeSkySim({0.0f, 900.0f, 0.0f}, false);
        const SectorPos dayObs = dayTransit.surface({0.0f, 1.0f, 0.0f}, 0) + Vec{0.0f, 15.0f, 0.0f};
        const Vec lookSun = unit(stars[0].center - dayObs);
        dayTransit.teleport(dayObs, lookSun);
        daySunOnly.teleport(dayObs, lookSun);
        localView->draw(dayTransit, withM.data(), zWith.data());
        localView->draw(daySunOnly, noM.data(), zNo.data());
        // Sample (+4, +4) off the center HUD reticle crosshair, well inside both the star disc (r~13 px) and moon (r~21 px).
        const int sampleIdx = (height / 2 + 4) * width + (width / 2 + 4);
        const double sunCenterNoMoon = pixelLuma(noM[sampleIdx]);
        const double sunCenterTransit = pixelLuma(withM[sampleIdx]);
        assert(sunCenterNoMoon > 200.0);
        assert(sunCenterTransit < sunCenterNoMoon - 120.0);
        // Parity after baking the moon in SpaceMaps too (read-only cached surface path in prepareSky!).
        drawSpace(dayTransit, makeLookCam(dayObs, dayTransit.moon(0).center), *localMaps, frame.data(),
                  {}, nullptr, SpaceBakeMode::full);
        assert(localMaps->moonReady(dayTransit.moon(0).id));
        const std::uint32_t bakeBeforeSky = localMaps->moonBakeRowsTotal;
        localView->draw(dayTransit, withM.data(), zWith.data());
        localView->drawDirect(dayTransit, directOut.data(), zDirect.data());
        assert(withM == directOut && zWith == zDirect);
        assert(localMaps->moonBakeRowsTotal == bakeBeforeSky);

        // 5C. Continuity across altitude = 120 m: moon apparent screen center & radius match between
        // atmospheric sky view (altitude ~95 m, below cloud transition veil) and space view (altitude ~145 m).
        Survey contSim = makeSkySim({480.0f, 820.0f, 0.0f}, true);
        Survey contNone = makeSkySim({480.0f, 820.0f, 0.0f}, false);
        const SectorPos posBelow = contSim.surface({0.0f, 1.0f, 0.0f}, 0) + Vec{0.0f, 92.0f, 0.0f};
        const SectorPos posAbove = contSim.surface({0.0f, 1.0f, 0.0f}, 0) + Vec{0.0f, 148.0f, 0.0f};
        const Vec lookM = unit(contSim.moon(0).center - posBelow);
        contSim.teleport(posBelow, lookM);
        contNone.teleport(posBelow, lookM);
        assert(contSim.altitude() < 100.0f);
        localView->draw(contSim, withM.data(), zWith.data());
        localView->draw(contNone, noM.data(), zNo.data());
        double cxAtmo = 0.0, cyAtmo = 0.0;
        int nAtmo = 0;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const int i = y * width + x;
                if (zWith[i] == 0 && withM[i] != noM[i]) {
                    cxAtmo += x;
                    cyAtmo += y;
                    ++nAtmo;
                }
            }
        }
        assert(nAtmo > 200);
        cxAtmo /= nAtmo;
        cyAtmo /= nAtmo;
        const Vec lookMAbove = unit(contSim.moon(0).center - posAbove);
        contSim.teleport(posAbove, lookMAbove);
        contNone.teleport(posAbove, lookMAbove);
        assert(contSim.altitude() > 140.0f);
        localView->draw(contSim, withM.data(), zWith.data());
        localView->draw(contNone, noM.data(), zNo.data());
        double cxSpace = 0.0, cySpace = 0.0;
        int nSpace = 0;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                if (withM[y * width + x] != noM[y * width + x]) {
                    cxSpace += x;
                    cySpace += y;
                    ++nSpace;
                }
            }
        }
        assert(nSpace > 200);
        cxSpace /= nSpace;
        cySpace /= nSpace;
        assert(std::abs(cxAtmo - width * 0.5) < 6.0 && std::abs(cyAtmo - height * 0.5) < 6.0);
        assert(std::abs(cxSpace - width * 0.5) < 6.0 && std::abs(cySpace - height * 0.5) < 6.0);
        // Moon is ~56 m closer at posAbove (~755 m vs ~805 m), so area ratio matches expected inverse-square scaling.
        const double areaRatio = static_cast<double>(nSpace) / static_cast<double>(nAtmo);
        assert(areaRatio > 0.90 && areaRatio < 1.35);
    }

    // 6. Flight exclusion, close-approach speed cap, moon SOI orbital carry, flyby BodyId discovery,
    //    universe-v3 round-trip, atomic rejection of moon landing targets, and genVersion = 2 rejection.
    {
        Survey sim;
        const BodyId ashId = makeBodyId({0, 0, 0}, 32u);
        const int ai0 = findMoonById(sim, ashId);
        assert(ai0 >= 0);
        const unsigned au = static_cast<unsigned>(ai0);
        const auto& ash = sim.moon(au);
        assert(sim.worldRecords(ashId) == 0u);

        // Approach from 240 m outside exclusion shell directly toward Ash Moon center.
        const SectorPos startPos = ash.center + Vec{0.0f, 0.0f, -(ash.exclusionRadius + 240.0f)};
        sim.teleport(startPos, {0.0f, 0.0f, 1.0f});
        float peakSpeedNear = 0.0f;
        bool sawDecel = false;
        for (int step = 0; step < 320; ++step) {
            const int curIdx = findMoonById(sim, ashId);
            assert(curIdx >= 0);
            const auto& m = sim.moon(static_cast<unsigned>(curIdx));
            const float clearBefore = sim.moonExclusionClearance(sim.position(), static_cast<unsigned>(curIdx));
            sim.step(tick, toward(sim, m.center, true));
            const float clearAfter = sim.moonExclusionClearance(sim.position(), static_cast<unsigned>(curIdx));
            assert(clearAfter >= -0.05f);
            if (clearBefore < 60.0f) {
                peakSpeedNear = std::max(peakSpeedNear, sim.speed());
                if (sim.speed() < 75.0f) sawDecel = true;
            }
        }
        assert(sim.mode() == Mode::flying);
        assert(sawDecel && peakSpeedNear < 160.0f);
        assert(sim.nearMoonExclusion(static_cast<unsigned>(findMoonById(sim, ashId))));
        assert((sim.worldRecords(ashId) & 1u) == 1u);

        // Tangential skim around the moon keeps sliding rather than pinning.
        {
            const unsigned mi = static_cast<unsigned>(findMoonById(sim, ashId));
            const auto& m = sim.moon(mi);
            const Vec rHat = unit(sim.position() - m.center);
            const Vec tang = unit(cross(up, rHat), {1.0f, 0.0f, 0.0f});
            const SectorPos skimPos = m.center + rHat * (m.exclusionRadius + 3.0f);
            sim.teleport(skimPos, unit(tang - rHat * 0.25f));
            const Vec initRel = sim.position() - m.center;
            for (int step = 0; step < 40; ++step) {
                sim.step(tick, {true, 0.0f, 0.0f});
                assert(sim.moonExclusionClearance(sim.position(), mi) >= -0.05f);
            }
            const Vec finalRel = sim.position() - sim.moon(mi).center;
            assert(magnitude(finalRel - initRel) > 20.0f);
        }

        // Moon SOI orbital carry: hovering stationary at 60 m outside Ash Moon's exclusion shell
        // tracks Ash Moon's orbital motion with near-zero relative drift.
        {
            const unsigned mi = static_cast<unsigned>(findMoonById(sim, ashId));
            const auto& m0 = sim.moon(mi);
            const Vec rel0{0.0f, 0.0f, -(m0.exclusionRadius + 60.0f)};
            sim.teleport(m0.center + rel0, {0.0f, 0.0f, 1.0f});
            const SectorPos moonStart = m0.center;
            for (int step = 0; step < 100; ++step) { // 4.0 seconds of orbital travel (~105 m!)
                sim.step(tick, {});
            }
            const auto& m1 = sim.moon(static_cast<unsigned>(findMoonById(sim, ashId)));
            assert(magnitude(m1.center - moonStart) > 50.0f);
            const Vec rel1 = sim.position() - m1.center;
            assert(magnitude(rel1 - rel0) < 1.5f);
        }

        // universe-v3 save/load round-trip preserves moon flyby BodyId discovery.
        UniverseSave exported{};
        sim.exportSave(exported, false);
        std::uint8_t wire[maxUniverseSaveBytes]{};
        const std::size_t nBytes = encodeUniverseSave(exported, wire, sizeof(wire));
        assert(nBytes >= minUniverseSaveBytes && nBytes <= maxUniverseSaveBytes);
        UniverseSave decoded{};
        assert(decodeUniverseSave(wire, nBytes, decoded));
        Survey reloaded;
        assert(reloaded.loadSave(decoded));
        assert((reloaded.worldRecords(ashId) & 1u) == 1u);

        // Atomic rejection of moon BodyId landing targets in both loadSave and restore.
        const SectorPos snapPos = reloaded.position();
        const Mode snapMode = reloaded.mode();
        const double snapClock = reloaded.clock();
        UniverseSave badMoonSave = decoded;
        badMoonSave.hasLanding = true;
        badMoonSave.landing = {{0, 0, 0}, ashId, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
        assert(!reloaded.loadSave(badMoonSave));
        assert(reloaded.mode() == snapMode && reloaded.clock() == snapClock &&
               magnitude(reloaded.position() - snapPos) < 1e-4f);

        const GroundPose badMoonGround{{0, 0, 0}, ashId, {0.0f, 43.7f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u};
        assert(!reloaded.restore(badMoonGround));
        assert(reloaded.mode() == snapMode && magnitude(reloaded.position() - snapPos) < 1e-4f);

        // Stale genVersion = 2 save is cleanly rejected.
        UniverseSave oldGenSave = decoded;
        oldGenSave.genVersion = 2u;
        assert(encodeUniverseSave(oldGenSave, wire, sizeof(wire)) == 0u);
        assert(!reloaded.loadSave(oldGenSave));
    }

    // 7. SpaceMaps moon LRU budget, apparent-size gating, incremental completion, zero rebake, and eviction.
    {
        auto lruMaps = std::make_unique<SpaceMaps>();
        const StarSpec stars[1]{{
            "LRU Star", StarKind::yellowG, makeBodyId({80, 0, 0}, 0u),
            {{80, 0, 0}, {0.0f, 0.0f, 15000.0f}}, 900.0f, 1305.0f, 0.04f, 0x801u
        }};
        const WorldSpec worlds[1]{{
            "LRU World", "LRU Star", "Plateau", "Calm",
            WorldKind::canyonRocky, makeBodyId({80, 0, 0}, 16u), 0u,
            {{80, 0, 0}, {0.0f, 0.0f, 0.0f}}, 340.0f, 0x802u, 0.25f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {80, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.0f, 0.0f, 0.0f, false, 0.0f,
            {0.0f, 1.0f, 0.0f}, 0.0f, 0.0f
        }};
        MoonSpec ms[maxActiveMoons]{};
        for (unsigned i = 0; i < maxActiveMoons; ++i) {
            const float ang = static_cast<float>(i) * static_cast<float>(twoPiD / maxActiveMoons);
            const Vec uR{std::cos(ang), 0.0f, std::sin(ang)};
            const Vec uF = cross(up, uR);
            ms[i] = {
                "LRU Moon", (i & 1u) ? MoonKind::icy : MoonKind::basaltic,
                makeBodyId({80, 0, 0}, static_cast<std::uint8_t>(32u + i)), 0u, {80, 0, 0},
                uR * 1200.0f, uF * 1200.0f, up, 1200.0f, 0.0f, 0.0f, 42.0f, 64.0f, 0x9000u + i * 17u
            };
        }
        Survey lruSim(stars, 1u, worlds, 1u, {{80, 0, 0}, {-9000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, maxActiveMoons);

        // Distant moon (< 16 px apparent diameter) must NOT allocate or bake a moon cache slot.
        const auto& m0 = lruSim.moon(0);
        const scene::Camera camFar = makeLookCam(m0.center + Vec{0.0f, 2200.0f, 0.0f}, m0.center);
        drawSpace(lruSim, camFar, *lruMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
        assert(!lruMaps->moonReady(m0.id) && lruMaps->moonBakeRowsTotal == 0u);

        // Close-up moon (>= 16 px) looking radially outward (all other bodies strictly behind camera)
        // completes within 2 incremental frames (64 rows / 32 rows per frame = 2), then hits with zero rebake.
        const scene::Camera camNear0 = makeLookCam(m0.center - Vec{240.0f, 0.0f, 0.0f}, m0.center);
        drawSpace(lruSim, camNear0, *lruMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
        assert(lruMaps->moonBakeRowsTotal == 32u && !lruMaps->moonReady(m0.id));
        drawSpace(lruSim, camNear0, *lruMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
        assert(lruMaps->moonBakeRowsTotal == 64u && lruMaps->moonReady(m0.id));
        const std::uint32_t hitsBefore = lruMaps->moonHits;
        drawSpace(lruSim, camNear0, *lruMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
        assert(lruMaps->moonBakeRowsTotal == 64u && lruMaps->moonHits == hitsBefore + 1u);

        // Viewing all 8 distinct moons (> 6 moonCacheSlots) triggers bounded LRU eviction cleanly.
        for (unsigned i = 1; i < maxActiveMoons; ++i) {
            const auto& mi = lruSim.moon(i);
            const scene::Camera camI = makeLookCam(mi.center + Vec{0.0f, 240.0f, 0.0f}, mi.center);
            drawSpace(lruSim, camI, *lruMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
            assert(lruMaps->moonReady(mi.id));
        }
        assert(lruMaps->moonEvictions >= 2u);

        // Regression: all 8 distinct moons simultaneously visible in one frame (maxActiveMoons > moonCacheSlots)
        // must never alias or poison a cache slot: top 6 largest apparent-size moons get distinct ready slots
        // whose texels match independent single-moon bakes bit-for-bit, with zero same-frame evictions.
        {
            auto freshMaps = std::make_unique<SpaceMaps>();
            const SectorPos eyeAll{{80, 0, 0}, {-4500.0f, 300.0f, 210.0f}};
            const scene::Camera camAll = makeLookCam(eyeAll, {{80, 0, 0}, {0.0f, 0.0f, 0.0f}});
            drawSpace(lruSim, camAll, *freshMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
            assert(freshMaps->moonEvictions == 0u);
            std::array<unsigned, maxActiveMoons> byDist{};
            for (unsigned i = 0; i < maxActiveMoons; ++i) byDist[i] = i;
            std::sort(byDist.begin(), byDist.end(), [&](unsigned a, unsigned b) {
                return magnitude(lruSim.moon(a).center - eyeAll) < magnitude(lruSim.moon(b).center - eyeAll);
            });
            bool seenSlot[SpaceMaps::moonCacheSlots]{};
            for (unsigned r = 0; r < SpaceMaps::moonCacheSlots; ++r) {
                const auto& m = lruSim.moon(byDist[r]);
                const int slot = freshMaps->findMoonSlot(m.id);
                assert(slot >= 0 && !seenSlot[static_cast<unsigned>(slot)]);
                seenSlot[static_cast<unsigned>(slot)] = true;
                assert(freshMaps->moonReady(m.id));
                auto refMaps = std::make_unique<SpaceMaps>();
                const scene::Camera camRef = makeLookCam(m.center + Vec{0.0f, 240.0f, 0.0f}, m.center);
                drawSpace(lruSim, camRef, *refMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
                const int refSlot = refMaps->findMoonSlot(m.id);
                assert(refSlot >= 0 && refMaps->moonReady(m.id));
                assert(freshMaps->moons[static_cast<unsigned>(slot)] ==
                       refMaps->moons[static_cast<unsigned>(refSlot)]);
            }
            for (unsigned r = SpaceMaps::moonCacheSlots; r < maxActiveMoons; ++r) {
                assert(!freshMaps->moonReady(lruSim.moon(byDist[r]).id));
            }
        }

        // Regression: 6 small pre-baked distant moons (< 16 px) in FOV must NOT starve a 7th large
        // close-up moon (>= 16 px) during incremental baking; the close-up moon displaces only the
        // smallest distant moon cleanly without aliasing or thrashing.
        {
            MoonSpec starveSpecs[7]{};
            for (unsigned i = 0; i < 6; ++i) {
                const float xOff = -450.0f + static_cast<float>(i) * 180.0f;
                const float zOff = -3400.0f - static_cast<float>(i) * 140.0f;
                const Vec rel{xOff, 0.0f, zOff};
                const float rad = magnitude(rel);
                const Vec uR = unit(rel);
                const Vec uF = cross(up, uR);
                starveSpecs[i] = {
                    "Far Moon", (i & 1u) ? MoonKind::icy : MoonKind::basaltic,
                    makeBodyId({81, 0, 0}, static_cast<std::uint8_t>(32u + i)), 0u, {80, 0, 0},
                    uR * rad, uF * rad, up, rad, 0.0f, 0.0f, 38.0f, 58.0f, 0xa000u + i * 31u
                };
            }
            starveSpecs[6] = {
                "Close Moon", MoonKind::basaltic,
                makeBodyId({81, 0, 0}, 38u), 0u, {80, 0, 0},
                {0.0f, 0.0f, -1260.0f}, {1260.0f, 0.0f, 0.0f}, up, 1260.0f, 0.0f, 0.0f, 44.0f, 66.0f, 0xb123u
            };
            Survey starveSim(stars, 1u, worlds, 1u, {{80, 0, 0}, {9000.0f, 0.0f, 9000.0f}}, 1u, 0u, starveSpecs, 7u);
            auto starveMaps = std::make_unique<SpaceMaps>();
            // Pre-bake all 6 distant moons into all 6 cache slots individually.
            for (unsigned i = 0; i < 6; ++i) {
                const auto& fm = starveSim.moon(i);
                const scene::Camera camFm = makeLookCam(fm.center + Vec{0.0f, 220.0f, 0.0f}, fm.center);
                drawSpace(starveSim, camFm, *starveMaps, frame.data(), {}, nullptr, SpaceBakeMode::full);
                assert(starveMaps->moonReady(fm.id));
            }
            assert(starveMaps->moonEvictions == 0u);
            // View all 7 moons at once looking -Z (world, star, and dust are strictly behind camera).
            const scene::Camera camStarve = makeLookCam({{80, 0, 0}, {0.0f, 20.0f, -1000.0f}},
                                                        {{80, 0, 0}, {0.0f, 0.0f, -3600.0f}});
            const auto& closeM = starveSim.moon(6);
            drawSpace(starveSim, camStarve, *starveMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
            assert(starveMaps->moonEvictions == 1u);
            assert(!starveMaps->moonReady(starveSim.moon(5).id)); // farthest / smallest distant moon displaced
            assert(!starveMaps->moonReady(closeM.id));
            drawSpace(starveSim, camStarve, *starveMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
            assert(starveMaps->moonEvictions == 1u);
            assert(starveMaps->moonReady(closeM.id));
            // Verify close moon surface matches independent fresh bake bit-for-bit, and next frame hits with 0 rebake.
            auto closeRef = std::make_unique<SpaceMaps>();
            drawSpace(starveSim, makeLookCam(closeM.center + Vec{0.0f, 220.0f, 0.0f}, closeM.center),
                      *closeRef, frame.data(), {}, nullptr, SpaceBakeMode::full);
            assert(starveMaps->moons[static_cast<unsigned>(starveMaps->findMoonSlot(closeM.id))] ==
                   closeRef->moons[static_cast<unsigned>(closeRef->findMoonSlot(closeM.id))]);
            const std::uint32_t rowsAfterBake = starveMaps->moonBakeRowsTotal;
            const std::uint32_t hitsAfterBake = starveMaps->moonHits;
            drawSpace(starveSim, camStarve, *starveMaps, frame.data(), {}, nullptr, SpaceBakeMode::incremental);
            assert(starveMaps->moonEvictions == 1u);
            assert(starveMaps->moonBakeRowsTotal == rowsAfterBake);
            assert(starveMaps->moonHits == hitsAfterBake + SpaceMaps::moonCacheSlots);
        }
    }
    (void)space;
    (void)view;
    (void)depth;
}

void checkComets(SpaceMaps& space, View& view,
                 std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    static_assert(sizeof(SpaceMaps) <= 832u * 1024u, "SpaceMaps must fit within 832 KiB PSRAM budget");
    constexpr double twoPiD = 6.28318530717958647692;
    auto makeLookCam = [](SectorPos eye, SectorPos target) {
        const Vec fwd = unit(target - eye);
        const Vec refUp = std::abs(fwd.y) > 0.92f ? Vec{0.0f, 0.0f, 1.0f} : up;
        const Vec right = unit(cross(refUp, fwd), {1.0f, 0.0f, 0.0f});
        return scene::Camera{eye, fwd, right, cross(fwd, right)};
    };
    auto unpackSwapped = [](std::uint16_t swapped, int& r, int& g, int& b) {
        const std::uint16_t p = __builtin_bswap16(swapped);
        r = static_cast<int>(((p >> 11) & 0x1fu) << 3);
        g = static_cast<int>(((p >> 5) & 0x3fu) << 2);
        b = static_cast<int>((p & 0x1fu) << 3);
    };
    auto findCometById = [](const Survey& s, BodyId id) -> int {
        for (unsigned i = 0; i < s.activeCometCount(); ++i) {
            if (s.comet(i).id == id) return static_cast<int>(i);
        }
        return -1;
    };

    // 1. Curated (0,0,0) Opal Comet metadata, all-phase clearances, startup sightline exclusion,
    //    and comet-free (1,0,1) companion sector.
    {
        Survey start;
        const BodyId opalId = makeBodyId({0, 0, 0}, 48u);
        assert(start.activeCometCount() >= 1u);
        const int ci = findCometById(start, opalId);
        assert(ci >= 0);
        const auto& opal = start.comet(static_cast<unsigned>(ci));
        assert(std::strcmp(opal.name, "Opal Comet") == 0);
        assert(opal.hostStar == 0u);
        assert((opal.homeSector == SectorCoord{0, 0, 0}));
        assert(std::abs(opal.radius - 18.0f) < 1e-3f);
        assert(std::abs(opal.exclusionRadius - 46.0f) < 1e-3f);
        assert(std::abs(magnitude(opal.periDir) - 1.0f) < 1e-4f);
        assert(std::abs(magnitude(opal.orbPerp) - 1.0f) < 1e-4f);
        assert(std::abs(dot(opal.periDir, opal.orbPerp)) < 1e-4f);

        // Curated (1,0,1) remains comet-free.
        const SectorData glacierSec = generateSector(defaultUniverseSeed, currentGenVersion, {1, 0, 1});
        assert(!glacierSec.hasComet);

        // Startup camera at t=0 does not frame Opal Comet (preserves baseline opening view).
        const Vec right0 = unit(cross(start.up(), start.forward()), {1.0f, 0.0f, 0.0f});
        const scene::Camera startCam{start.position(), start.forward(), right0, cross(start.forward(), right0)};
        const Vec opalView0 = startCam.toView(opal.center - startCam.position);
        assert(scene::sphereBounds(opalView0, 1100.0f).empty());

        // All-phase clearances around Amber Sun vs stars, worlds+moons, dust, and neighbor envelopes.
        const SectorPos amberC = start.star(0).center;
        const SectorPos emberC = start.star(1).center;
        const SectorPos dustC = start.dust();
        const float bAxis = opal.semiMajor * std::sqrt(1.0f - opal.eccentricity * opal.eccentricity);
        for (int k = 0; k < 72; ++k) {
            const float eccA = static_cast<float>(k) * static_cast<float>(twoPiD / 72.0);
            const SectorPos p = normalize(
                amberC + opal.periDir * (opal.semiMajor * (std::cos(eccA) - opal.eccentricity)) +
                opal.orbPerp * (bAxis * std::sin(eccA)));
            const float rAmber = magnitude(p - amberC);
            assert(rAmber > start.star(0).exclusionRadius + 2000.0f);
            assert(std::abs(rAmber - 16000.0f) > 962.0f + 2500.0f); // Copper Canyon + Ash Moon
            assert(std::abs(rAmber - 18800.0f) > 1288.0f + 4500.0f); // Saffron Ring + Ivory Moon
            assert(magnitude(p - emberC) > start.star(1).exclusionRadius + 5000.0f);
            assert(magnitude(p - dustC) > dustRadius + 5000.0f);
            for (int sz = -2; sz <= 2; ++sz) {
                for (int sy = -2; sy <= 2; ++sy) {
                    for (int sx = -2; sx <= 2; ++sx) {
                        const int dOrigin = std::abs(sx) + std::abs(sy) + std::abs(sz);
                        const int dGlacier = std::abs(sx - 1) + std::abs(sy) + std::abs(sz - 1);
                        if (dOrigin <= 1 || dGlacier <= 1) continue;
                        const Vec rel = p - SectorPos{{sx, sy, sz}, {0.0f, 0.0f, 0.0f}};
                        const Vec closestStar{
                            std::clamp(rel.x, -1400.0f, 1400.0f),
                            std::clamp(rel.y, -1400.0f, 1400.0f),
                            std::clamp(rel.z, -1400.0f, 1400.0f),
                        };
                        assert(magnitude(rel - closestStar) - 14900.0f - 1100.0f > 1000.0f);
                    }
                }
            }
        }
    }

    // 2. Procedural 1,024-sector scan: deterministic comet spawn, stable BodyIds, confinement,
    //    perihelion corona clearance, and all-phase disjoint radial separation from planet+moon shells.
    {
        unsigned cometSystems = 0, cometFreeSystems = 0;
        bool hasSampleProc = false;
        SectorCoord sampleProcSector{};
        BodyId sampleProcId = 0ull;
        const SectorCoord origin{123456, -78912, 34567};
        for (int dz = 0; dz < 16; ++dz) {
            for (int dy = 0; dy < 8; ++dy) {
                for (int dx = 0; dx < 8; ++dx) {
                    const SectorCoord c{origin.x + dx, origin.y + dy, origin.z + dz};
                    const SectorData sec = generateSector(defaultUniverseSeed, currentGenVersion, c);
                    if (!sec.hasSystem) {
                        assert(!sec.hasComet);
                        continue;
                    }
                    if (!sec.hasComet) {
                        ++cometFreeSystems;
                        continue;
                    }
                    ++cometSystems;
                    const auto& cm = sec.comet;
                    if (!hasSampleProc) {
                        hasSampleProc = true;
                        sampleProcSector = c;
                        sampleProcId = cm.id;
                    }
                    assert(cm.homeSector == c);
                    assert(cm.id == makeBodyId(c, 48u) && cm.id != 0ull && cm.id != sec.star.id);
                    for (unsigned wi = 0; wi < sec.worldCount; ++wi) assert(cm.id != sec.worlds[wi].id);
                    for (unsigned mi = 0; mi < sec.moonCount; ++mi) assert(cm.id != sec.moons[mi].id);
                    assert(cm.name[0] == 'C' && cm.name[1] == '/');
                    assert(cm.radius >= 14.0f && cm.radius <= 22.0f);
                    assert(cm.exclusionRadius >= std::max(cm.radius * 2.4f, cm.radius + 28.0f) - 0.01f);
                    assert(cm.tailScale >= 0.85f && cm.tailScale <= 1.20f);
                    assert(cm.semiMajor >= 6050.0f && cm.semiMajor <= 6250.0f);
                    assert(cm.eccentricity >= 0.35f && cm.eccentricity <= 0.39f);
                    assert(cm.orbitRate > 0.0f);
                    assert(std::abs(magnitude(cm.periDir) - 1.0f) < 1e-4f);
                    assert(std::abs(magnitude(cm.orbPerp) - 1.0f) < 1e-4f);
                    assert(std::abs(dot(cm.periDir, cm.orbPerp)) < 1e-4f);

                    const float periDist = cm.semiMajor * (1.0f - cm.eccentricity);
                    const float aphelDist = cm.semiMajor * (1.0f + cm.eccentricity);
                    assert(periDist > sec.star.exclusionRadius + 2000.0f);
                    assert(periDist > sec.star.radius * 3.2f);
                    assert(aphelDist < 9454.0f - 700.0f); // Disjoint inside world0 + moon shell.
                    // Full orbit + full tail remains strictly inside homeSector.
                    const float maxReach = aphelDist + 1100.0f;
                    assert(std::abs(sec.star.center.local.x) + maxReach < halfSector &&
                           std::abs(sec.star.center.local.y) + maxReach < halfSector &&
                           std::abs(sec.star.center.local.z) + maxReach < halfSector);
                }
            }
        }
        assert(cometSystems > 10u && cometFreeSystems > 10u && hasSampleProc);

        // Verify streaming refreshActiveWindow() activates procedural comets across sector crossings.
        Survey procSim;
        procSim.teleport({sampleProcSector, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        const int pci = findCometById(procSim, sampleProcId);
        assert(pci >= 0);
        const auto& pc = procSim.comet(static_cast<unsigned>(pci));
        assert(pc.homeSector == sampleProcSector);
        assert(pc.hostStar < procSim.activeStarCount());
        assert(std::abs(magnitude(procSim.cometStarLight(static_cast<unsigned>(pci))) - 1.0f) < 1e-4f);
        const scene::Camera procCam = makeLookCam(pc.center + Vec{0.0f, 0.0f, -500.0f}, pc.center);
        drawSpace(procSim, procCam, space, frame.data(), {}, nullptr, SpaceBakeMode::full);
        const std::size_t cIdx = static_cast<std::size_t>(height / 2) * width + static_cast<std::size_t>(width / 2);
        assert(pixelLuma(frame[cIdx]) > 20.0);
    }

    // 3. Analytical Keplerian motion, exact tangent velocity, perihelion/aphelion activity scaling,
    //    and UB-free smooth precision at clockSeconds = 1e11 s and 1e12 s.
    {
        const BodyId opalId = makeBodyId({0, 0, 0}, 48u);
        auto loadAt = [&](double clk) {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = clk;
            Survey s;
            assert(s.loadSave(sv));
            return s;
        };
        // Opal Comet: M0 = 3*pi/2, T = 780 s -> perihelion at t = 195 s, aphelion at t = 585 s.
        const Survey sPeri = loadAt(195.0);
        const Survey sAph = loadAt(585.0);
        const auto& cPeri = sPeri.comet(static_cast<unsigned>(findCometById(sPeri, opalId)));
        const auto& cAph = sAph.comet(static_cast<unsigned>(findCometById(sAph, opalId)));
        const float rPeri = magnitude(cPeri.center - sPeri.star(cPeri.hostStar).center);
        const float rAph = magnitude(cAph.center - sAph.star(cAph.hostStar).center);
        const float expPeri = cPeri.semiMajor * (1.0f - cPeri.eccentricity);
        const float expAph = cAph.semiMajor * (1.0f + cAph.eccentricity);
        assert(std::abs(rPeri - expPeri) < 0.25f);
        assert(std::abs(rAph - expAph) < 0.25f);
        assert(cPeri.activity > 0.99f && cAph.activity < 0.48f);
        assert(cPeri.speed > cAph.speed * 2.5f);

        // Verify analytical velocityDir * speed matches finite-difference displacement across multiple phases.
        for (double tCheck : {40.0, 195.0, 310.0, 585.0}) {
            const double dtFd = 0.05;
            const Survey sMid = loadAt(tCheck);
            const Survey sPrev = loadAt(tCheck - dtFd);
            const Survey sNext = loadAt(tCheck + dtFd);
            const auto& cm = sMid.comet(static_cast<unsigned>(findCometById(sMid, opalId)));
            const auto& cp = sPrev.comet(static_cast<unsigned>(findCometById(sPrev, opalId)));
            const auto& cn = sNext.comet(static_cast<unsigned>(findCometById(sNext, opalId)));
            const Vec fdVel = (cn.center - cp.center) * static_cast<float>(1.0 / (2.0 * dtFd));
            const float fdSpd = magnitude(fdVel);
            assert(dot(unit(fdVel), cm.velocityDir) > 0.9995f);
            assert(std::abs(fdSpd - cm.speed) / std::max(1.0f, fdSpd) < 0.005f);
        }

        // Large-clock stability at 1e11 s and 1e12 s (finite, orthonormal, smooth step).
        for (double hugeClk : {1e11, 1e12 - 1.0}) {
            Survey sHuge = loadAt(hugeClk);
            const unsigned idx = static_cast<unsigned>(findCometById(sHuge, opalId));
            const Comet before = sHuge.comet(idx);
            assert(std::isfinite(before.center.local.x) && std::isfinite(before.center.local.y) &&
                   std::isfinite(before.center.local.z));
            assert(std::isfinite(before.velocityDir.x) && std::isfinite(before.speed) &&
                   std::isfinite(before.activity));
            assert(std::abs(magnitude(before.bodyRight) - 1.0f) < 1e-4f &&
                   std::abs(magnitude(before.bodyUp) - 1.0f) < 1e-4f &&
                   std::abs(magnitude(before.bodyForward) - 1.0f) < 1e-4f);
            assert(dot(cross(before.bodyRight, before.bodyUp), before.bodyForward) > 0.999f);
            sHuge.step(0.05f, {false, 0.0f, 0.0f});
            const Comet after = sHuge.comet(static_cast<unsigned>(findCometById(sHuge, opalId)));
            const float stepDist = magnitude(after.center - before.center);
            assert(std::abs(stepDist - before.speed * 0.05f) < 1.0f);
        }
    }

    // 4. Flight close-approach speed cap, swept nucleus exclusion, comet SOI carry,
    //    flyby BodyId discovery, universe-v3 persistence, landing rejection, and space HUD.
    {
        const BodyId opalId = makeBodyId({0, 0, 0}, 48u);
        UniverseSave sv{};
        sv.universeSeed = defaultUniverseSeed;
        sv.genVersion = currentGenVersion;
        sv.clockSeconds = 195.0; // perihelion: speed ~103 m/s
        Survey sim;
        assert(sim.loadSave(sv));
        const unsigned ci = static_cast<unsigned>(findCometById(sim, opalId));
        const Comet c0 = sim.comet(ci);
        assert((sim.worldRecords(opalId) & 1u) == 0u);

        // Aimed comet HUD readout from 900 m away.
        sim.teleport(c0.center + Vec{0.0f, 0.0f, -900.0f}, {0.0f, 0.0f, 1.0f});
        const HudText aimedHud = describeHud(sim);
        assert(std::string(aimedHud.hint) == "Comet");
        assert(std::string(aimedHud.detail).find("Opal Comet") != std::string::npos);

        // Inside coma HUD readout (35 m outside exclusion shell).
        sim.teleport(c0.center + Vec{0.0f, 0.0f, -(c0.exclusionRadius + 35.0f)}, {0.0f, 0.0f, 1.0f});
        const HudText comaHud = describeHud(sim);
        assert(std::string(comaHud.hint) == "Inside comet coma");
        assert(std::string(comaHud.detail).find("Opal Comet") != std::string::npos);

        // Close nucleus clearance HUD readout (8 m outside exclusion shell).
        sim.teleport(c0.center + Vec{0.0f, 0.0f, -(c0.exclusionRadius + 8.0f)}, {0.0f, 0.0f, 1.0f});
        const HudText exclHud = describeHud(sim);
        assert(std::string(exclHud.hint) == "Comet nucleus clearance");

        // Close-approach speed adaptation + 2-pass swept exclusion + flyby discovery.
        sim.teleport(c0.center + Vec{0.0f, 0.0f, -(c0.exclusionRadius + 160.0f)}, {0.0f, 0.0f, 1.0f});
        const std::uint32_t revBefore = sim.discoveryRevision();
        float minExcl = 1e9f;
        float maxNearSpeed = 0.0f;
        for (int step = 0; step < 90; ++step) {
            const auto& cur = sim.comet(static_cast<unsigned>(findCometById(sim, opalId)));
            const Vec toComet = unit(cur.center - sim.position(), {0.0f, 0.0f, 1.0f});
            const Vec right = unit(cross(sim.up(), sim.forward()), {1.0f, 0.0f, 0.0f});
            const float turn = std::clamp(dot(toComet, right) * 2.5f, -1.0f, 1.0f);
            const float pitch = std::clamp(dot(toComet, sim.up()) * 2.5f, -1.0f, 1.0f);
            sim.step(0.05f, {true, turn, pitch});
            const unsigned curIdx = static_cast<unsigned>(findCometById(sim, opalId));
            const float ec = sim.cometExclusionClearance(sim.position(), curIdx);
            minExcl = std::min(minExcl, ec);
            if (ec < 40.0f) maxNearSpeed = std::max(maxNearSpeed, sim.speed());
        }
        assert(minExcl >= -0.05f);
        assert(maxNearSpeed < 95.0f);
        assert((sim.worldRecords(opalId) & 1u) == 1u);
        assert(sim.discoveryRevision() > revBefore);

        // Comet SOI orbital carry: stationary hover at 60 m outside exclusion tracks ~103 m/s comet with <1.5 m drift.
        const auto& cHover0 = sim.comet(static_cast<unsigned>(findCometById(sim, opalId)));
        const Vec rel0{0.0f, 0.0f, -(cHover0.exclusionRadius + 60.0f)};
        sim.teleport(cHover0.center + rel0, {0.0f, 0.0f, 1.0f});
        const SectorPos cometStart = cHover0.center;
        for (int s = 0; s < 16; ++s) sim.step(0.05f, {false, 0.0f, 0.0f});
        const auto& cHover1 = sim.comet(static_cast<unsigned>(findCometById(sim, opalId)));
        assert(magnitude(cHover1.center - cometStart) > 65.0f);
        assert(magnitude((sim.position() - cHover1.center) - rel0) < 1.5f);

        // universe-v3 save/load round-trip preserves comet discovery and atomically rejects comet landing pose.
        UniverseSave exported{};
        sim.exportSave(exported, false);
        std::uint8_t wire[maxUniverseSaveBytes]{};
        const std::size_t nBytes = encodeUniverseSave(exported, wire, sizeof(wire));
        assert(nBytes >= minUniverseSaveBytes && nBytes <= maxUniverseSaveBytes);
        UniverseSave decoded{};
        assert(decodeUniverseSave(wire, nBytes, decoded));
        Survey reloaded;
        assert(reloaded.loadSave(decoded));
        assert((reloaded.worldRecords(opalId) & 1u) == 1u);

        const SectorPos snapPos = reloaded.position();
        const Mode snapMode = reloaded.mode();
        const double snapClk = reloaded.clock();
        UniverseSave badCometSave = decoded;
        badCometSave.hasLanding = true;
        badCometSave.landing = {{0, 0, 0}, opalId, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
        assert(!reloaded.loadSave(badCometSave));
        assert(reloaded.mode() == snapMode && reloaded.clock() == snapClk &&
               magnitude(reloaded.position() - snapPos) < 1e-4f);
        const GroundPose badCometGround{{0, 0, 0}, opalId, {0.0f, 20.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0u};
        assert(!reloaded.restore(badCometGround));
        assert(reloaded.mode() == snapMode && magnitude(reloaded.position() - snapPos) < 1e-4f);
    }

    // 5. Dual-tail rendering physics (distinct blue ion vs curved warm dust, perihelion vs aphelion
    //    activity scaling, opaque occlusion in both depth orders, head-on & inside-tail safety,
    //    and bit-exact serial / 2-thread / reverse-order / SRAM-banded parity).
    {
        // Synthetic star at (0,0,0), comet at (+4000, 0, 0) at perihelion moving along +Y:
        // anti-solar ionDir = +X (right), wakeDir = -Y (down) -> curved dust tail sweeps down-right.
        const StarSpec stars[1]{{
            "Comet Star", StarKind::yellowG, makeBodyId({90, 0, 0}, 0u),
            {{90, 0, 0}, {0.0f, 0.0f, 0.0f}}, 850.0f, 1232.0f, 0.04f, 0x901u
        }};
        const WorldSpec worlds[1]{{
            "Test World", "Comet Star", "Plateau", "Calm",
            WorldKind::canyonRocky, makeBodyId({90, 0, 0}, 16u), 0u,
            {{90, 0, 0}, {0.0f, 0.0f, -12000.0f}}, 320.0f, 0x902u, 0.2f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {90, 0, 0}
        }};
        const CometSpec cometPeri[1]{{
            "Test Comet", makeBodyId({90, 0, 0}, 48u), 0u, {90, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
            7600.0f, 0.48f, static_cast<float>(twoPiD / 780.0), 0.0f,
            18.0f, 46.0f, 1.05f, 0x903u
        }};
        const CometSpec cometAph[1]{{
            "Test Comet", makeBodyId({90, 0, 0}, 48u), 0u, {90, 0, 0},
            {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
            7600.0f, 0.48f, static_cast<float>(twoPiD / 780.0), static_cast<float>(twoPiD * 0.5),
            18.0f, 46.0f, 1.05f, 0x903u
        }};
        Survey simPeri(stars, 1u, worlds, 1u, {{90, 0, 0}, {0.0f, 9000.0f, 0.0f}}, 1u, 0u, nullptr, 0u, cometPeri, 1u);
        Survey simAph(stars, 1u, worlds, 1u, {{90, 0, 0}, {0.0f, 9000.0f, 0.0f}}, 1u, 0u, nullptr, 0u, cometAph, 1u);

        const auto& cP = simPeri.comet(0);
        const auto& cA = simAph.comet(0);
        // Side-on camera facing comet + tail midpoint from -Z (so +X is right, +Y is up, -Y is down).
        const scene::Camera sideCamPeri =
            makeLookCam(cP.center + Vec{220.0f, -60.0f, -680.0f}, cP.center + Vec{220.0f, -60.0f, 0.0f});
        const scene::Camera sideCamAph =
            makeLookCam(cA.center + Vec{-220.0f, 60.0f, -680.0f}, cA.center + Vec{-220.0f, 60.0f, 0.0f});

        drawSpace(simPeri, sideCamPeri, space, frame.data(), {}, nullptr, SpaceBakeMode::full);

        // Project points along straight ion axis (+X) vs curved dust centerline (down-right) and verify distinct hues.
        const scene::Point pIon = sideCamPeri.project(cP.center + Vec{320.0f, 0.0f, 0.0f});
        const scene::Point pDust = sideCamPeri.project(cP.center + Vec{220.0f, -106.0f, 0.0f});
        assert(pIon.depth > 0.0f && pDust.depth > 0.0f);
        auto samplePatchRgb = [&](int cx, int cy, int half, double& avgR, double& avgG, double& avgB) {
            long sr = 0, sg = 0, sb = 0, cnt = 0;
            for (int y = std::max(0, cy - half); y <= std::min(height - 1, cy + half); ++y) {
                for (int x = std::max(0, cx - half); x <= std::min(width - 1, cx + half); ++x) {
                    int r, g, b;
                    unpackSwapped(frame[static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x)], r, g, b);
                    sr += r; sg += g; sb += b; ++cnt;
                }
            }
            avgR = static_cast<double>(sr) / static_cast<double>(cnt);
            avgG = static_cast<double>(sg) / static_cast<double>(cnt);
            avgB = static_cast<double>(sb) / static_cast<double>(cnt);
        };
        double ionR = 0, ionG = 0, ionB = 0;
        double dustR = 0, dustG = 0, dustB = 0;
        samplePatchRgb(pIon.x, pIon.y, 4, ionR, ionG, ionB);
        samplePatchRgb(pDust.x, pDust.y, 6, dustR, dustG, dustB);
        assert(ionB > ionR + 40.0 && ionB > 70.0);    // Straight anti-solar blue ion tail
        assert(dustR > dustB + 15.0 && dustR > 35.0); // Curved warm dust tail in orbital wake

        long periLuma = 0;
        for (auto px : frame) periLuma += pixelLuma(px);

        // Aphelion comet is visibly dimmer / shorter than perihelion comet.
        std::vector<std::uint16_t> aphFrame(width * height);
        drawSpace(simAph, sideCamAph, space, aphFrame.data(), {}, nullptr, SpaceBakeMode::full);
        long aphLuma = 0;
        for (auto px : aphFrame) aphLuma += pixelLuma(px);
        assert(periLuma > aphLuma + 50000L);

        // Depth sorting & occlusion against an opaque planet: place planet behind vs in front of comet.
        const WorldSpec occWorld[1]{{
            "Occ World", "Comet Star", "Plateau", "Calm",
            WorldKind::canyonRocky, makeBodyId({90, 0, 0}, 16u), 0u,
            cP.center + Vec{0.0f, 0.0f, 650.0f}, 240.0f, 0x904u, 0.2f,
            {0.0f, 1.0f, 0.0f}, 0.0f, {90, 0, 0}
        }};
        Survey simOcc(stars, 1u, occWorld, 1u, {{90, 0, 0}, {0.0f, 9000.0f, 0.0f}}, 1u, 0u, nullptr, 0u, cometPeri, 1u);
        // Camera at +Z looking through planet toward comet: planet is strictly nearer -> occludes comet.
        const auto camPlanetFront = makeLookCam(cP.center + Vec{0.0f, 0.0f, 1300.0f}, cP.center);
        // Camera at -Z looking through comet toward planet: comet is strictly nearer -> visible over planet.
        const auto camCometFront = makeLookCam(cP.center + Vec{0.0f, 0.0f, -260.0f}, cP.center);
        Survey simNoComet(stars, 1u, occWorld, 1u, {{90, 0, 0}, {0.0f, 9000.0f, 0.0f}}, 1u, 0u);
        std::vector<std::uint16_t> withC(width * height), noC(width * height);
        drawSpace(simOcc, camPlanetFront, space, withC.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(simNoComet, camPlanetFront, space, noC.data(), {}, nullptr, SpaceBakeMode::full);
        // Center pixel lies strictly behind the nearer opaque planet globe -> unchanged by comet.
        const std::size_t midIdx = static_cast<std::size_t>(height / 2) * width + static_cast<std::size_t>(width / 2);
        assert(withC[midIdx] == noC[midIdx]);

        drawSpace(simOcc, camCometFront, space, withC.data(), {}, nullptr, SpaceBakeMode::full);
        drawSpace(simNoComet, camCometFront, space, noC.data(), {}, nullptr, SpaceBakeMode::full);
        int cometFrontDiffs = 0;
        for (std::size_t i = 0; i < withC.size(); ++i) {
            if (withC[i] != noC[i]) ++cometFrontDiffs;
        }
        assert(cometFrontDiffs > 4000);

        // Bit-exact serial / 2-thread / reverse-order / SRAM-banded parity across all viewing geometries
        // including head-on tail view, close-up nucleus, inside coma, and inside tail looking down-tail.
        auto makeParExec = []() -> scene::ParallelExecutor {
            return {+[](void*, int count, void (*fn)(void*, int, int), void* ctx) {
                std::atomic<int> next{0};
                auto worker = [&](int wid) {
                    for (;;) {
                        const int idx = next.fetch_add(1, std::memory_order_relaxed);
                        if (idx >= count) break;
                        fn(ctx, idx, wid);
                    }
                };
                std::thread t0(worker, 0);
                worker(1);
                t0.join();
            }, nullptr};
        };
        auto makeRevExec = []() -> scene::ParallelExecutor {
            return {+[](void*, int count, void (*fn)(void*, int, int), void* ctx) {
                for (int i = count - 1; i >= 0; --i) fn(ctx, i, i & 1);
            }, nullptr};
        };
        std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
        std::uint16_t* bands2[2]{band0.data(), band1.data()};
        std::uint16_t* bands1[2]{band0.data(), nullptr};
        const scene::Camera parityCams[]{
            sideCamPeri,
            makeLookCam(cP.center + Vec{-55.0f, 0.0f, -65.0f}, cP.center + Vec{12.0f, 0.0f, 0.0f}), // close-up nucleus
            makeLookCam(cP.center + Vec{260.0f, -30.0f, -40.0f}, cP.center),                        // head-on tail
            makeLookCam(cP.center + Vec{-40.0f, 0.0f, -32.0f}, cP.center + Vec{60.0f, 0.0f, 0.0f}), // inside coma
            makeLookCam(cP.center + Vec{180.0f, 0.0f, 0.0f}, cP.center + Vec{700.0f, 0.0f, 0.0f}),  // inside ion tail looking forward
            makeLookCam(cP.center + Vec{220.0f, -60.0f, -3200.0f}, cP.center + Vec{220.0f, -60.0f, 0.0f}), // distant landmark
        };
        const auto parExec = makeParExec();
        const auto revExec = makeRevExec();
        std::vector<std::uint16_t> refDir(width * height), serBand(width * height),
            parDir(width * height), parBand(width * height), revBand(width * height);
        for (const auto& cam : parityCams) {
            drawSpace(simPeri, cam, space, refDir.data(), {}, nullptr, SpaceBakeMode::full);
            drawSpace(simPeri, cam, space, serBand.data(), {}, bands1, SpaceBakeMode::none);
            drawSpace(simPeri, cam, space, parDir.data(), parExec, nullptr, SpaceBakeMode::none);
            drawSpace(simPeri, cam, space, parBand.data(), parExec, bands2, SpaceBakeMode::none);
            drawSpace(simPeri, cam, space, revBand.data(), revExec, bands2, SpaceBakeMode::none);
            assert(serBand == refDir);
            assert(parDir == refDir);
            assert(parBand == refDir);
            assert(revBand == refDir);
        }
        // Inside ion tail looking straight down-tail (k=+1) and straight back toward nucleus (k=-1):
        // verify continuous volumetric ray integration with no collinear center pinhole discontinuity.
        drawSpace(simPeri, parityCams[4], space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        int inR = 0, inG = 0, inB = 0, adjR = 0, adjG = 0, adjB = 0;
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        unpackSwapped(refDir[midIdx + 10], adjR, adjG, adjB);
        assert(inB > inR + 40 && inB > 150);
        assert(std::abs(inB - adjB) <= 24);

        const scene::Camera backTailCam =
            makeLookCam(cP.center + Vec{180.0f, 15.0f, 0.0f}, cP.center + Vec{0.0f, 15.0f, 0.0f});
        drawSpace(simPeri, backTailCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        unpackSwapped(refDir[midIdx + 10], adjR, adjG, adjB);
        assert(inB > inR + 30 && inB > 100);
        assert(std::abs(inB - adjB) <= 24);

        // Off-axis inside ion tail looking at the fading far tip: tapered-cone volumetric
        // quadrature preserves foreground plasma continuity with no tip-vanishing-point pinhole.
        const scene::Camera ionTipCam =
            makeLookCam(cP.center + Vec{200.0f, 12.0f, 0.0f}, cP.center + Vec{945.0f, 0.0f, 0.0f});
        drawSpace(simPeri, ionTipCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        unpackSwapped(refDir[midIdx + 16], adjR, adjG, adjB);
        assert(inB > 90 && std::abs(inB - adjB) <= 24);

        // Inside curved dust tail looking along its local tangent and outside on the convex side
        // aiming directly at P(0.45): orthogonal chord/bow cone quadrature prevents black holes.
        const float dustLenP = (240.0f + 440.0f * cP.activity) * cP.tailScale;
        const Vec d0P = unit(Vec{0.94f, -0.34f, 0.0f});
        const Vec d1P = unit(Vec{0.56f, -0.83f, 0.0f});
        const Vec dustAP = d0P * dustLenP;
        const Vec dustBP = (d1P - d0P) * (0.5f * dustLenP);
        const SectorPos pDust35 = cP.center + dustAP * 0.35f + dustBP * (0.35f * 0.35f);
        const Vec tDust35 = unit(dustAP + dustBP * 0.70f);
        const scene::Camera inDustCam = makeLookCam(pDust35, pDust35 + tDust35 * 100.0f);
        drawSpace(simPeri, inDustCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        unpackSwapped(refDir[midIdx + 16], adjR, adjG, adjB);
        assert(inR > 48 && std::abs(inR - adjR) <= 24);

        const SectorPos pDust45 = cP.center + dustAP * 0.45f + dustBP * (0.45f * 0.45f);
        const scene::Camera outDustCam = makeLookCam(cP.center + Vec{180.0f, -70.0f, 0.0f}, pDust45);
        drawSpace(simPeri, outDustCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        assert(inR > 36 && inR > inB + 10);

        // Inside curved dust tail at s=0.50 looking back toward the comet head across the curved bow:
        // volumetric chord/bow integration preserves full bright foreground dust.
        const SectorPos pDust50 = cP.center + dustAP * 0.50f + dustBP * 0.25f;
        const scene::Camera inDustBackCam = makeLookCam(pDust50, cP.center);
        drawSpace(simPeri, inDustBackCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
        unpackSwapped(refDir[midIdx], inR, inG, inB);
        assert(inR > 80);

        // Broadside crossings (dot(ionDir, center) == 0 and dot(dustChordDir, center) == 0):
        // per-pixel t <= tNucDist foreground clipping avoids single-frame nucleus brightness flashes.
        {
            const Vec dustChordP = unit(d0P + d1P);
            Vec dustPerpP{-dustChordP.y, dustChordP.x, 0.0f};
            if (dustPerpP.x > 0.0f) dustPerpP = dustPerpP * -1.0f;
            const std::pair<scene::Camera, scene::Camera> broadPairs[]{
                {makeLookCam(cP.center + Vec{-0.1f, 0.0f, -100.0f}, cP.center),
                 makeLookCam(cP.center + Vec{+0.1f, 0.0f, -100.0f}, cP.center)},
                {makeLookCam(cP.center + Vec{-0.2f, 100.0f, 0.0f}, cP.center),
                 makeLookCam(cP.center + Vec{+0.2f, 100.0f, 0.0f}, cP.center)},
                {makeLookCam(cP.center + dustPerpP * 100.0f - dustChordP * 0.2f, cP.center),
                 makeLookCam(cP.center + dustPerpP * 100.0f + dustChordP * 0.2f, cP.center)},
            };
            for (const auto& [camA, camB] : broadPairs) {
                drawSpace(simPeri, camA, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
                drawSpace(simPeri, camB, space, serBand.data(), {}, nullptr, SpaceBakeMode::none);
                int rA = 0, gA = 0, bA = 0, rB = 0, gB = 0, bB = 0;
                unpackSwapped(refDir[midIdx], rA, gA, bA);
                unpackSwapped(serBand[midIdx], rB, gB, bB);
                assert(std::abs(rA - rB) <= 8 && std::abs(gA - gB) <= 8 && std::abs(bA - bB) <= 8);
            }
        }

        // Backward-looking off-axis inside outer ion tail (k = -1, offY > ionBaseR):
        // isolate ion layer so neither host star nor coma masks an up-tail center pinhole.
        {
            const scene::Camera outerIonBackCam =
                makeLookCam(cP.center + Vec{850.0f, 22.0f, 0.0f}, cP.center + Vec{0.0f, 22.0f, 0.0f});
            space_detail::CometSetup cs{};
            space_detail::prepareComet(outerIonBackCam, simPeri, 0u, cs);
            assert(cs.visible && cs.ionVisible);
            cs.comaVisible = false;
            cs.dustVisible = false;
            cs.nucleusVisible = false;
            std::fill(refDir.begin(), refDir.end(), scene::pixel(space_detail::spaceColor));
            space_detail::renderCometSwapped(cs, refDir.data(), 0, height, 0);
            unpackSwapped(refDir[midIdx], inR, inG, inB);
            assert(inB > inR + 24 && inB >= 40);
        }

        // Frustum-grazing ion tail whose centerline stays outside bottom frustum while its tube skin
        // pokes into the bottom edge: exact 5-plane convex frustum clipping keeps the tail unclipped
        // and preserves bit-exact SRAM-banded/parallel parity.
        {
            const scene::Camera grazeCam =
                makeLookCam(cP.center + Vec{199.1f, 301.4f, 55.0f}, cP.center + Vec{106.7f, -647.9f, 681.3f});
            drawSpace(simPeri, grazeCam, space, refDir.data(), {}, nullptr, SpaceBakeMode::none);
            drawSpace(simPeri, grazeCam, space, parBand.data(), parExec, bands2, SpaceBakeMode::none);
            assert(parBand == refDir);
            const std::size_t edgeIdx = static_cast<std::size_t>(height - 1) * width + 36u;
            unpackSwapped(refDir[edgeIdx], inR, inG, inB);
            assert(inB > inR + 24 && inB >= 48);
        }

        // Cone-wall grazing ray (view direction parallel to ion cone slope kIonTan = 0.042 so A -> 0)
        // and off-screen near-plane crossing (tight 5-plane frustum clipping keeps ionBox narrow):
        {
            const scene::Camera wallGrazeCam =
                makeLookCam(cP.center + Vec{-220.0f, 0.0f, -9.24f}, cP.center + Vec{280.0f, 0.0f, 11.76f});
            space_detail::CometSetup cs{};
            space_detail::prepareComet(wallGrazeCam, simPeri, 0u, cs);
            assert(cs.visible && cs.ionVisible);
            cs.comaVisible = false;
            cs.dustVisible = false;
            cs.nucleusVisible = false;
            std::fill(refDir.begin(), refDir.end(), scene::pixel(space_detail::spaceColor));
            space_detail::renderCometSwapped(cs, refDir.data(), 0, height, 0);
            unpackSwapped(refDir[midIdx], inR, inG, inB);
            unpackSwapped(refDir[midIdx + 4], adjR, adjG, adjB);
            assert(inB > inR + 30 && inB >= 100);
            assert(std::abs(inB - adjB) <= 24);

            // Tail extending upward past nearPlane well above screen top must not blow ionBox to full width.
            const scene::Camera nearAboveCam =
                makeLookCam(cP.center + Vec{120.0f, -20.0f, -180.0f}, cP.center + Vec{80.0f, 0.0f, 0.0f});
            space_detail::CometSetup csTight{};
            space_detail::prepareComet(nearAboveCam, simPeri, 0u, csTight);
            assert(csTight.visible && csTight.ionVisible);
            assert(csTight.ionBox.right - csTight.ionBox.left < width);
        }
    }
    (void)view;
    (void)depth;
}

void checkAsteroidBelts(SpaceMaps& space, View& view,
                        std::vector<std::uint16_t>& frame, std::vector<std::uint16_t>& depth)
{
    static_assert(sizeof(SpaceMaps) <= 832u * 1024u, "SpaceMaps must fit within 832 KiB PSRAM budget");

    auto unpackSwapped = [](std::uint16_t raw, int& r, int& g, int& b) {
        const std::uint16_t p = __builtin_bswap16(raw);
        r = static_cast<int>(((p >> 11) & 31u) << 3);
        g = static_cast<int>(((p >> 5) & 63u) << 2);
        b = static_cast<int>((p & 31u) << 3);
    };
    auto makeLookCam = [](SectorPos eye, SectorPos target) {
        const Vec fwd = unit(target - eye, {0.0f, 0.0f, 1.0f});
        const Vec ref = std::abs(fwd.y) < 0.92f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
        const Vec right = unit(cross(ref, fwd), {1.0f, 0.0f, 0.0f});
        return scene::Camera{eye, fwd, right, cross(fwd, right)};
    };

    // 1. Curated (0,0,0) and (1,0,1) remain belt-free at t = 0 and never bleed into startup views.
    {
        const SectorData origin = generateSector(defaultUniverseSeed, currentGenVersion, {0, 0, 0});
        const SectorData comp = generateSector(defaultUniverseSeed, currentGenVersion, {1, 0, 1});
        assert(origin.beltCount == 0u);
        assert(comp.beltCount == 0u);

        Survey start;
        assert(!start.inBelt());
        const Vec f = start.forward();
        const Vec r = unit(cross(start.up(), f), {1.0f, 0.0f, 0.0f});
        const scene::Camera cam{start.position(), f, r, cross(f, r)};
        drawSpace(start, cam, space, frame.data(), {}, nullptr, SpaceBakeMode::none);
        const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(space.jobScratch.bytes);
        assert(job.beltFragmentCount == 0u && job.beltSpeckCount == 0u);
    }

    // 2. Scan 1,024 procedural sectors verifying outer-orbit, ring-edge, and mid-belt confinement,
    //    disjoint radial clearances, unique BodyIds, and #52 broken-arc clump reuse.
    unsigned outerCount = 0u, ringEdgeCount = 0u, midCount = 0u;
    SectorCoord sampleRingSec{};
    bool foundRingSec = false;
    for (int z = -4; z < 4; ++z) {
        for (int y = -4; y < 4; ++y) {
            for (int x = -8; x < 8; ++x) {
                if ((x == 0 && y == 0 && z == 0) || (x == 1 && y == 0 && z == 1)) continue;
                const SectorCoord c{x, y, z};
                const SectorData s = generateSector(defaultUniverseSeed, currentGenVersion, c);
                if (!s.hasSystem) {
                    assert(s.beltCount == 0u);
                    continue;
                }
                for (unsigned bi = 0u; bi < s.beltCount; ++bi) {
                    const auto& b = s.belts[bi];
                    assert(b.name[0] != '\0');
                    assert(b.id != 0ull && b.id != s.star.id);
                    assert(b.homeSector == c);
                    assert(b.outerRadius > b.innerRadius && b.innerRadius > 0.0f);
                    assert(b.halfThickness > 0.0f && b.cellSize > 1.0f);
                    assert(std::abs(magnitude(b.planeRight) - 1.0f) < 1e-3f);
                    assert(std::abs(magnitude(b.planeForward) - 1.0f) < 1e-3f);
                    assert(std::abs(magnitude(b.planeNormal) - 1.0f) < 1e-3f);
                    assert(std::abs(dot(b.planeRight, b.planeForward)) < 1e-3f);
                    assert(std::abs(dot(b.planeRight, b.planeNormal)) < 1e-3f);
                    assert(std::abs(dot(b.planeForward, b.planeNormal)) < 1e-3f);
                    for (unsigned wi = 0u; wi < s.worldCount; ++wi) assert(b.id != s.worlds[wi].id);
                    for (unsigned mi = 0u; mi < s.moonCount; ++mi) assert(b.id != s.moons[mi].id);
                    if (s.hasComet) assert(b.id != s.comet.id);

                    const float starMaxAxis = std::max({std::abs(s.star.center.local.x),
                                                        std::abs(s.star.center.local.y),
                                                        std::abs(s.star.center.local.z)});
                    if (b.kind == BeltKind::ringEdge) {
                        ++ringEdgeCount;
                        assert(b.parentWorldIndex >= 0 && static_cast<unsigned>(b.parentWorldIndex) < s.worldCount);
                        const auto& pw = s.worlds[static_cast<unsigned>(b.parentWorldIndex)];
                        assert(pw.kind == WorldKind::gasGiant && pw.ringOuterRadius > pw.radius);
                        assert(b.parentWorldId == pw.id);
                        assert(b.innerRadius > pw.exclusionRadius + 250.0f);
                        assert(b.outerRadius <= pw.ringOuterRadius + 45.0f);
                        for (unsigned mi = 0u; mi < s.moonCount; ++mi) {
                            if (s.moons[mi].parentWorldIndex == static_cast<unsigned>(b.parentWorldIndex)) {
                                assert(s.moons[mi].orbitRadius - s.moons[mi].exclusionRadius > b.outerRadius + 15.0f);
                            }
                        }
                        assert(starMaxAxis + pw.orbitRadius + b.outerRadius + b.halfThickness < halfSector);
                        if (!foundRingSec) {
                            sampleRingSec = c;
                            foundRingSec = true;
                        }
                    } else {
                        assert(b.parentWorldIndex == -1 && b.parentWorldId == 0ull);
                        assert(starMaxAxis + b.outerRadius + b.halfThickness < halfSector);
                        if (b.innerRadius > 11800.0f) {
                            ++outerCount;
                            assert(s.worldCount == 1u);
                            assert(b.innerRadius > s.worlds[0].orbitRadius + 1050.0f);
                        } else {
                            ++midCount;
                            assert(s.worldCount == 2u);
                            assert(b.innerRadius > 8800.0f && b.outerRadius < 9350.0f);
                        }
                    }
                }
            }
        }
    }
    assert(outerCount >= 20u && ringEdgeCount >= 4u && midCount >= 5u && foundRingSec);

    // Reusable #52 broken tidal-arc clumping mode creates both true zero gaps and dense arcs.
    {
        bool hasGap = false, hasDenseArc = false;
        for (int k = 0; k < 180; ++k) {
            const float a = static_cast<float>(k) * (6.2831853f / 180.0f);
            const float cf = beltClumpFactor(0x13579bdfu, 0.94f, std::cos(a), std::sin(a));
            if (cf <= 1e-4f) hasGap = true;
            if (cf >= 0.90f) hasDenseArc = true;
        }
        assert(hasGap && hasDenseArc);
    }

    // 3. Approach-order determinism (6-axis entry), strict non-overlap, rocky+icy mix, and 1e11/1e12 s drift.
    {
        const SectorCoord beltSec{1, -1, 2}; // Pyxis-9A Belt
        const BodyId pyxisBeltId = makeBodyId(beltSec, 64u);
        const SectorCoord offsets[6]{
            { 1,  0,  0}, {-1,  0,  0},
            { 0,  1,  0}, { 0, -1,  0},
            { 0,  0,  1}, { 0,  0, -1},
        };
        Belt refBelt{};
        std::vector<BeltFragment> refFrags;
        for (int dir = 0; dir < 6; ++dir) {
            Survey s;
            const SectorCoord approach{
                beltSec.x + offsets[dir].x,
                beltSec.y + offsets[dir].y,
                beltSec.z + offsets[dir].z,
            };
            s.teleport({approach, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            s.teleport({beltSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            unsigned bi = s.activeBeltCount();
            for (unsigned i = 0; i < s.activeBeltCount(); ++i) {
                if (s.belt(i).id == pyxisBeltId) { bi = i; break; }
            }
            assert(bi < s.activeBeltCount());
            const auto& b = s.belt(bi);
            if (dir == 0) {
                refBelt = b;
                const float rMid = 0.5f * (b.innerRadius + b.outerRadius);
                const float a = 3.51f;
                const int cx0 = belt_detail::beltFloorInt(std::cos(a) * rMid / b.cellSize);
                const int cy0 = belt_detail::beltFloorInt(std::sin(a) * rMid / b.cellSize);
                unsigned icyCnt = 0u, rockCnt = 0u;
                for (int cz = -2; cz <= 2; ++cz) {
                    for (int cy = cy0 - 4; cy <= cy0 + 4; ++cy) {
                        for (int cx = cx0 - 4; cx <= cx0 + 4; ++cx) {
                            BeltFragment f{};
                            if (evalBeltCellFragment(b, cx, cy, cz, f)) {
                                refFrags.push_back(f);
                                if (f.icy) ++icyCnt;
                                else ++rockCnt;
                            }
                        }
                    }
                }
                assert(refFrags.size() >= 25u && icyCnt >= 5u && rockCnt >= 5u);
                // Verify strict non-overlap across all cell fragment pairs.
                for (std::size_t i = 0; i < refFrags.size(); ++i) {
                    for (std::size_t j = i + 1; j < refFrags.size(); ++j) {
                        const float d = magnitude(refFrags[i].beltLocalPos - refFrags[j].beltLocalPos);
                        assert(d > refFrags[i].boundRadius + refFrags[j].boundRadius + 0.5f);
                    }
                }
            } else {
                assert(b.id == refBelt.id && b.seed == refBelt.seed && b.innerRadius == refBelt.innerRadius);
                assert(magnitude(b.curRight - refBelt.curRight) < 1e-5f);
                assert(magnitude(b.curForward - refBelt.curForward) < 1e-5f);
            }
        }

        // Large-clock UB-free drift at 1e11 s and 1e12 s.
        for (double clk : {1e11, 1e12}) {
            UniverseSave sv{};
            sv.universeSeed = defaultUniverseSeed;
            sv.genVersion = currentGenVersion;
            sv.clockSeconds = clk;
            Survey late;
            assert(late.loadSave(sv));
            late.teleport({beltSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            assert(late.activeBeltCount() >= 1u);
            const auto& b0 = late.belt(0);
            const Vec r0 = b0.curRight;
            assert(std::isfinite(r0.x) && std::isfinite(r0.y) && std::isfinite(r0.z));
            assert(std::abs(magnitude(r0) - 1.0f) < 1e-3f);
            assert(std::abs(dot(b0.curRight, b0.curForward)) < 1e-3f);
            assert(std::abs(dot(b0.curRight, b0.planeNormal)) < 1e-3f);
            late.step(0.25f, {false, 0.0f, 0.0f});
            const Vec r1 = late.belt(0).curRight;
            assert(magnitude(r1 - r0) > 1e-6f && magnitude(r1 - r0) < 0.05f);
        }
    }

    // 4. Close-range flight deflection, dt = 0.25 s no-clip, belt SOI carry, discovery, and HUD cues.
    {
        const SectorCoord beltSec{1, -1, 2};
        const BodyId pyxisBeltId = makeBodyId(beltSec, 64u);
        Survey sim;
        sim.teleport({beltSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        unsigned bi = sim.activeBeltCount();
        for (unsigned i = 0; i < sim.activeBeltCount(); ++i) {
            if (sim.belt(i).id == pyxisBeltId) { bi = i; break; }
        }
        assert(bi < sim.activeBeltCount());
        const Belt b = sim.belt(bi);

        // Locate a large boulder in the cluster and fly straight at it to verify deflection & no-clip.
        const float rMid = 0.5f * (b.innerRadius + b.outerRadius);
        const int cx0 = belt_detail::beltFloorInt(std::cos(3.51f) * rMid / b.cellSize);
        const int cy0 = belt_detail::beltFloorInt(std::sin(3.51f) * rMid / b.cellSize);
        BeltFragment targetFrag{};
        bool foundBig = false;
        for (int cz = -1; cz <= 1 && !foundBig; ++cz) {
            for (int cy = cy0 - 3; cy <= cy0 + 3 && !foundBig; ++cy) {
                for (int cx = cx0 - 3; cx <= cx0 + 3 && !foundBig; ++cx) {
                    BeltFragment cand{};
                    if (evalBeltCellFragment(b, cx, cy, cz, cand) && cand.boundRadius >= 4.5f) {
                        targetFrag = cand;
                        foundBig = true;
                    }
                }
            }
        }
        assert(foundBig);

        const Vec tangentDirL = unit({-targetFrag.beltLocalPos.y, targetFrag.beltLocalPos.x, 0.0f}, {1.0f, 0.0f, 0.0f});
        const SectorPos fragPos0 = b.center + beltLocalToWorldOffset(b, targetFrag.beltLocalPos);
        const Vec approachDir = beltLocalToWorldOffset(b, tangentDirL);
        sim.teleport(fragPos0 - approachDir * 55.0f, approachDir);
        assert(sim.inBelt());

        // HUD cue inside outer-orbit asteroid belt.
        const HudText beltHud = describeHud(sim);
        assert(std::string(beltHud.hint) == "Crossing asteroid belt");

        // Verify smooth belt SOI carry when hovering (c.move = false) with sub-centimeter radial stability.
        const Vec localBeforeCarry =
            worldOffsetToBeltLocal(sim.belt(bi), sim.position() - sim.belt(bi).center);
        for (int i = 0; i < 15; ++i) sim.step(1.0f / 30.0f, {false, 0.0f, 0.0f});
        const Vec localAfterCarry =
            worldOffsetToBeltLocal(sim.belt(bi), sim.position() - sim.belt(bi).center);
        assert(magnitude(localAfterCarry - localBeforeCarry) < 0.05f);

        // Discovery recorded upon entering belt and survives universe-v3 save roundtrip.
        assert((sim.worldRecords(pyxisBeltId) & 1u) != 0u);
        UniverseSave exp{};
        sim.exportSave(exp, false);
        std::uint8_t wire[maxUniverseSaveBytes]{};
        const std::size_t nBytes = encodeUniverseSave(exp, wire, sizeof(wire));
        assert(nBytes >= minUniverseSaveBytes);
        UniverseSave dec{};
        assert(decodeUniverseSave(wire, nBytes, dec));
        Survey reloaded;
        assert(reloaded.loadSave(dec));
        assert((reloaded.worldRecords(pyxisBeltId) & 1u) != 0u);

        // Fly head-on toward the boulder across normal and dt = 0.25 s catch-up steps.
        const float hardR = targetFrag.boundRadius + 2.4f;
        float minDistToBoulder = 1e6f;
        float minSpeedNearBoulder = 1e6f;
        bool approached = false;
        for (int stepIdx = 0; stepIdx < 45; ++stepIdx) {
            const float dtStep = (stepIdx == 18 || stepIdx == 24) ? 0.25f : (1.0f / 30.0f);
            sim.step(dtStep, {true, 0.0f, 0.0f});
            const auto& curB = sim.belt(bi);
            const SectorPos curFragPos = curB.center + beltLocalToWorldOffset(curB, targetFrag.beltLocalPos);
            const float d = magnitude(sim.position() - curFragPos);
            minDistToBoulder = std::min(minDistToBoulder, d);
            if (d < hardR + 12.0f) {
                approached = true;
                minSpeedNearBoulder = std::min(minSpeedNearBoulder, sim.speed());
            }
        }
        assert(approached);
        assert(minDistToBoulder >= hardR - 0.05f);
        assert(minSpeedNearBoulder > 15.0f); // Deflected smoothly without jarring zero-speed stop.

        // Verify ring-edge debris belt HUD cue in sampleRingSec.
        Survey ringSim;
        ringSim.teleport({sampleRingSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        unsigned rbi = ringSim.activeBeltCount();
        for (unsigned i = 0; i < ringSim.activeBeltCount(); ++i) {
            if (ringSim.belt(i).kind == BeltKind::ringEdge) { rbi = i; break; }
        }
        assert(rbi < ringSim.activeBeltCount());
        const auto& rb = ringSim.belt(rbi);
        const float rRingMid = 0.5f * (rb.innerRadius + rb.outerRadius);
        const SectorPos inRingPos = rb.center + beltLocalToWorldOffset(rb, {rRingMid, 0.0f, 0.0f});
        ringSim.teleport(inRingPos, beltLocalToWorldOffset(rb, {0.0f, 1.0f, 0.0f}));
        assert(ringSim.inBelt());
        assert(std::string(describeHud(ringSim).hint) == "Crossing debris belt");
    }

    // 5. Rendering: distant route markers, close-up rocky/icy 3D fragments, near-plane clipping,
    //    opaque-planet + ring-edge occlusion, and bit-exact serial / 2-thread / reverse / banded parity.
    {
        auto makeThreadedExec = []() {
            return scene::ParallelExecutor{
                [](void*, int count, scene::ParallelExecutor::TaskFn task, void* taskCtx) {
                    std::atomic<int> next{0};
                    auto workerFn = [&](int workerId) {
                        for (;;) {
                            const int idx = next.fetch_add(1, std::memory_order_relaxed);
                            if (idx >= count) break;
                            task(taskCtx, idx, workerId);
                        }
                    };
                    std::thread t0(workerFn, 1);
                    workerFn(0);
                    t0.join();
                },
                nullptr
            };
        };
        auto makeReverseExec = []() {
            return scene::ParallelExecutor{
                [](void*, int count, scene::ParallelExecutor::TaskFn task, void* taskCtx) {
                    for (int idx = count - 1; idx >= 0; --idx) task(taskCtx, idx, 0);
                },
                nullptr
            };
        };

        auto paritySpace = std::make_unique<SpaceMaps>();
        auto serView = std::make_unique<View>(*paritySpace);
        auto parView = std::make_unique<View>(*paritySpace, makeThreadedExec());
        auto revView = std::make_unique<View>(*paritySpace, makeReverseExec());
        std::vector<std::uint16_t> fSer(width * height), fPar(width * height),
            fRev(width * height), fDir(width * height), dTmp(width * height);
        auto assertBitExactSpace = [&](const Survey& s) {
            // Finish SpaceMaps baking once for this viewpoint so all four render paths
            // (serial, dual-core, reverse-order, drawDirect) compare identical map state.
            const Vec r = unit(cross(s.up(), s.forward()), {1.0f, 0.0f, 0.0f});
            const scene::Camera cam{s.position(), s.forward(), r, cross(s.forward(), r)};
            drawSpace(s, cam, *paritySpace, fDir.data(), {}, nullptr, SpaceBakeMode::full);
            serView->draw(s, fSer.data(), dTmp.data(), false);
            parView->draw(s, fPar.data(), dTmp.data(), false);
            revView->draw(s, fRev.data(), dTmp.data(), false);
            serView->drawDirect(s, fDir.data(), dTmp.data());
            assert(fSer == fDir);
            assert(fPar == fDir);
            assert(fRev == fDir);
        };

        // 5a. Distant route markers + close-up 3D rocky/icy shading + near-plane clipping.
        const SectorCoord beltSec{1, -1, 2};
        Survey beltSim;
        beltSim.teleport({beltSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        const auto& b = beltSim.belt(0);
        const float rMid = 0.5f * (b.innerRadius + b.outerRadius);

        // Distant view ~2,200 m above belt plane looking down across the belt arc.
        const SectorPos distEye = b.center + beltLocalToWorldOffset(b, {rMid * std::cos(3.51f), rMid * std::sin(3.51f), 2200.0f});
        const SectorPos distTarget = b.center + beltLocalToWorldOffset(b, {rMid * std::cos(3.51f), rMid * std::sin(3.51f), 0.0f});
        beltSim.teleport(distEye, unit(distTarget - distEye));
        assertBitExactSpace(beltSim);
        {
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(job.beltSpeckCount >= 8u);
        }

        // Close-up inside cluster core: rocky + icy sunlit pixels and bit-exact parity.
        const Vec radL{std::cos(3.45f), std::sin(3.45f), 0.0f};
        const Vec tanL{-std::sin(3.45f), std::cos(3.45f), 0.0f};
        const SectorPos closeEye = b.center + beltLocalToWorldOffset(b, radL * rMid);
        const Vec closeAim = unit(beltLocalToWorldOffset(b, unit(tanL * 0.80f - radL * 0.59f)));
        beltSim.teleport(closeEye, closeAim);
        assertBitExactSpace(beltSim);
        {
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(job.beltFragmentCount >= 8u && job.beltSpeckCount >= 8u);
            unsigned warmRockPx = 0u, coolIcePx = 0u;
            for (std::uint16_t raw : fDir) {
                int r, g, bCh;
                unpackSwapped(raw, r, g, bCh);
                if (r > 55 && r > bCh + 16) ++warmRockPx;
                if (bCh > 80 && bCh > r + 16) ++coolIcePx;
            }
            assert(warmRockPx >= 40u && coolIcePx >= 40u);
        }

        // Near-plane straddling boulder test: place camera right beside a boulder with z < boundR + nearPlane.
        const int cx0 = belt_detail::beltFloorInt(std::cos(3.51f) * rMid / b.cellSize);
        const int cy0 = belt_detail::beltFloorInt(std::sin(3.51f) * rMid / b.cellSize);
        BeltFragment grazeFrag{};
        bool foundGraze = false;
        for (int cz = -1; cz <= 1 && !foundGraze; ++cz) {
            for (int cy = cy0 - 3; cy <= cy0 + 3 && !foundGraze; ++cy) {
                for (int cx = cx0 - 3; cx <= cx0 + 3 && !foundGraze; ++cx) {
                    BeltFragment cand{};
                    if (evalBeltCellFragment(b, cx, cy, cz, cand) && cand.boundRadius >= 4.0f) {
                        grazeFrag = cand;
                        foundGraze = true;
                    }
                }
            }
        }
        assert(foundGraze);
        const SectorPos gfPos = b.center + beltLocalToWorldOffset(b, grazeFrag.beltLocalPos);
        const Vec gfFwd = unit(beltLocalToWorldOffset(b, {0.0f, 1.0f, 0.0f}));
        const Vec gfRight = unit(cross({0.0f, 1.0f, 0.0f}, gfFwd), {1.0f, 0.0f, 0.0f});
        // Center sits at x = +(boundR + 2.5 m), z = +0.5 * boundR -> min vertex z < nearPlane while outside rock!
        const SectorPos grazeEye = gfPos - gfRight * (grazeFrag.boundRadius + 2.5f) - gfFwd * (grazeFrag.boundRadius * 0.45f);
        beltSim.teleport(grazeEye, gfFwd);
        assertBitExactSpace(beltSim);
        {
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(job.beltClippedTriCount > 0u);
        }

        // 5b. Depth occlusion: synthetic single-belt system verifying opaque planet occlusion and
        //     ringed gas giant foreground ring occlusion (checkFrontRing + blendBackRingPixel).
        StarSpec sSpec{"BeltStar", StarKind::yellowG, 101ull, {{0, 0, 0}, {-12000.0f, 2000.0f, 0.0f}},
                       900.0f, 1300.0f, 0.04f, 11u};
        WorldSpec wSpec{};
        wSpec.name = "RingHost";
        wSpec.star = "BeltStar";
        wSpec.habitat = "Gas giant";
        wSpec.behavior = "Gas giant";
        wSpec.kind = WorldKind::gasGiant;
        wSpec.id = 202ull;
        wSpec.hostStar = 0u;
        wSpec.center = {{0, 0, 0}, {0.0f, 0.0f, 0.0f}};
        wSpec.radius = 420.0f;
        wSpec.exclusionRadius = 565.0f;
        wSpec.seed = 0x44556677u;
        wSpec.phase = 0.25f;
        wSpec.habitatNormal = {0.0f, 1.0f, 0.0f};
        wSpec.ringNormal = unit({0.0f, 0.94f, -0.34f});
        wSpec.ringInnerRadius = 620.0f;
        wSpec.ringOuterRadius = 900.0f;

        BeltSpec bSpec{};
        bSpec.name = "RingHost Debris";
        bSpec.kind = BeltKind::ringEdge;
        bSpec.id = 303ull;
        bSpec.hostStar = 0u;
        bSpec.parentWorld = 0;
        bSpec.planeNormal = wSpec.ringNormal;
        bSpec.planeRight = {1.0f, 0.0f, 0.0f};
        bSpec.planeForward = unit(cross(wSpec.ringNormal, bSpec.planeRight));
        bSpec.innerRadius = 882.0f;
        bSpec.outerRadius = 940.0f;
        bSpec.halfThickness = 18.0f;
        bSpec.cellSize = 14.0f;
        bSpec.orbitRate = 0.025f;
        bSpec.icyFraction = 0.85f;
        bSpec.density = 0.85f;
        bSpec.clumpStrength = 0.35f;
        bSpec.seed = 0xabcdef12u;

        Survey ringNoBelt(&sSpec, 1u, &wSpec, 1u, {{0, 0, 0}, {9000.0f, 0.0f, 9000.0f}}, 9u);
        Survey ringWithBelt(&sSpec, 1u, &wSpec, 1u, {{0, 0, 0}, {9000.0f, 0.0f, 9000.0f}}, 9u,
                            0, nullptr, 0, nullptr, 0, &bSpec, 1u);

        // View 1: Front-edge close-up looking toward the ringed planet so belt fragments sit in front
        //         of the planet & partially behind the tilted ring plane (triggering checkFrontRing).
        const Vec ringN = wSpec.ringNormal;
        const Vec ringU = ringWithBelt.belt(0).curRight;
        const Vec ringV = ringWithBelt.belt(0).curForward;
        const SectorPos frontRingEye = wSpec.center + ringV * 990.0f + ringN * 38.0f;
        const Vec frontRingAim = unit(wSpec.center - frontRingEye);
        ringNoBelt.teleport(frontRingEye, frontRingAim);
        ringWithBelt.teleport(frontRingEye, frontRingAim);
        assertBitExactSpace(ringWithBelt);
        const auto withBeltFront = fDir;
        {
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(job.beltFragmentCount >= 4u);
            bool anyFrontRingFlag = false;
            for (unsigned i = 0; i < job.beltFragmentCount; ++i) {
                if (job.beltFragments[i].checkFrontRing) anyFrontRingFlag = true;
            }
            // Place a fragment explicitly behind the tilted front ring plane to verify checkFrontRing flag.
            const SectorPos behindRingEye = wSpec.center + ringU * 1020.0f - ringN * 95.0f;
            const Vec behindRingAim = unit(wSpec.center + ringU * 650.0f - behindRingEye);
            ringWithBelt.teleport(behindRingEye, behindRingAim);
            assertBitExactSpace(ringWithBelt);
            const auto& job2 = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            for (unsigned i = 0; i < job2.beltFragmentCount; ++i) {
                if (job2.beltFragments[i].checkFrontRing) anyFrontRingFlag = true;
            }
            for (unsigned i = 0; i < job2.beltSpeckCount; ++i) {
                if (job2.beltSpecks[i].checkFrontRing) anyFrontRingFlag = true;
            }
            assert(anyFrontRingFlag);
        }
        serView->drawDirect(ringNoBelt, fSer.data(), dTmp.data());
        assert(withBeltFront != fSer);

        // View 2: Opaque planet occlusion — fragment directly behind the gas giant globe must not leak through center.
        {
            // Look straight through the planet center from close range so the planet globe fills the center;
            // no far-side belt speck or fragment may overwrite the opaque planet disc center pixels.
            const SectorPos occEye = wSpec.center + ringV * 620.0f;
            const Vec occAim = unit(wSpec.center - occEye);
            ringNoBelt.teleport(occEye, occAim);
            ringWithBelt.teleport(occEye, occAim);
            serView->drawDirect(ringNoBelt, fSer.data(), dTmp.data());
            serView->drawDirect(ringWithBelt, fDir.data(), dTmp.data());
            const int midIdx = (height / 2) * width + (width / 2);
            assert(fSer[midIdx] == fDir[midIdx]);
            assert(fSer[midIdx + 12] == fDir[midIdx + 12]);
            assert(fSer[midIdx - 12] == fDir[midIdx - 12]);
        }

        // 5c. Procedural ringed gas giant sector parity check.
        Survey procRingSim;
        procRingSim.teleport({sampleRingSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
        unsigned prbi = procRingSim.activeBeltCount();
        for (unsigned i = 0; i < procRingSim.activeBeltCount(); ++i) {
            if (procRingSim.belt(i).kind == BeltKind::ringEdge) { prbi = i; break; }
        }
        assert(prbi < procRingSim.activeBeltCount());
        const auto& prb = procRingSim.belt(prbi);
        const SectorPos procEye = prb.center + beltLocalToWorldOffset(prb, {prb.outerRadius + 95.0f, 0.0f, 45.0f});
        procRingSim.teleport(procEye, unit(prb.center - procEye));
        assertBitExactSpace(procRingSim);

        // 5d. Front-lit vs backlit boulder lighting polarity (proves right-handed rock orientation
        //     and outward front-face normals rather than inside-out back faces).
        {
            const Vec starDir = unit(beltSim.star(b.hostStar).center - gfPos);
            auto measureCenterLuma = [&](const SectorPos& eyePos) {
                beltSim.teleport(eyePos, unit(gfPos - eyePos));
                serView->drawDirect(beltSim, fDir.data(), dTmp.data());
                long sumLuma = 0;
                int count = 0;
                for (int y = height / 2 - 20; y <= height / 2 + 20; ++y) {
                    for (int x = width / 2 - 20; x <= width / 2 + 20; ++x) {
                        int r, g, bCh;
                        unpackSwapped(fDir[y * width + x], r, g, bCh);
                        const int luma = r + g + bCh;
                        if (luma > 24) { sumLuma += luma; ++count; }
                    }
                }
                assert(count >= 80);
                return static_cast<double>(sumLuma) / static_cast<double>(count);
            };
            // Star behind camera -> full front-lit phase.
            const double frontLitLuma = measureCenterLuma(gfPos + starDir * (grazeFrag.boundRadius * 3.8f));
            // Star directly behind boulder -> backlit night side.
            const double backLitLuma = measureCenterLuma(gfPos - starDir * (grazeFrag.boundRadius * 3.8f));
            assert(frontLitLuma > backLitLuma * 2.0);
        }

        // 5e. Off-screen parent-planet umbra: when the ringed gas giant sits strictly behind the camera
        //     (!visible && !ringVisible), sunlit fragments stay bright (no phantom camera-eye shadow)
        //     while antisolar fragments inside the real planet umbra still dim.
        {
            const auto& rb = ringWithBelt.belt(0);
            const Vec toStar = unit(sSpec.center - wSpec.center); // approx (-0.986, +0.164, 0)
            // Find one sunlit outer fragment at ~60 deg off the antisolar axis (|perp_real| > 700 m > 420 m,
            // so outside real planet shadow, yet dot(posView, toStar) < 0 so a buggy {0,0,0} center would
            // wrongly cast a phantom shadow!) and one fragment deep inside the real cylindrical umbra (+X).
            BeltFragment dayFrag{}, umbraFrag{};
            bool foundDay = false, foundUmbra = false;
            const int rMidCell = belt_detail::beltFloorInt(0.5f * (rb.innerRadius + rb.outerRadius) / rb.cellSize);
            for (int cz = -1; cz <= 1 && (!foundDay || !foundUmbra); ++cz) {
                for (int cy = -rMidCell - 4; cy <= rMidCell + 4 && (!foundDay || !foundUmbra); ++cy) {
                    for (int cx = -rMidCell - 4; cx <= rMidCell + 4 && (!foundDay || !foundUmbra); ++cx) {
                        BeltFragment cand{};
                        if (!evalBeltCellFragment(rb, cx, cy, cz, cand) || cand.boundRadius < 1.3f) continue;
                        const SectorPos fw = rb.center + beltLocalToWorldOffset(rb, cand.beltLocalPos);
                        const Vec relP = fw - wSpec.center;
                        const float r = magnitude(relP);
                        if (r < wSpec.ringOuterRadius + 16.0f) continue; // Keep camera outside ringOuterRadius.
                        const float along = dot(relP, toStar);
                        const Vec perp = relP - toStar * along;
                        const float perpDist = magnitude(perp);
                        if (!foundDay && along < -150.0f && along > -550.0f && perpDist > wSpec.radius + 200.0f) {
                            dayFrag = cand;
                            foundDay = true;
                        }
                        if (!foundUmbra && along < -600.0f && perpDist < wSpec.radius * 0.65f) {
                            umbraFrag = cand;
                            foundUmbra = true;
                        }
                    }
                }
            }
            assert(foundDay && foundUmbra);
            auto renderOffscreenParentFrag = [&](const BeltFragment& frag) {
                const SectorPos fw = rb.center + beltLocalToWorldOffset(rb, frag.beltLocalPos);
                // Place camera just outside ringOuterRadius looking straight outward toward frag:
                // planet + full ring sit strictly behind nearPlane (!visible && !ringVisible).
                const Vec outDir = unit(fw - wSpec.center);
                const SectorPos eye = fw - outDir * (frag.boundRadius * 3.8f);
                ringWithBelt.teleport(eye, outDir);
                assertBitExactSpace(ringWithBelt);
                const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
                assert(!job.planets[0].visible && !job.planets[0].ringVisible);
                long sumLuma = 0;
                int count = 0;
                for (int y = height / 2 - 20; y <= height / 2 + 20; ++y) {
                    for (int x = width / 2 - 20; x <= width / 2 + 20; ++x) {
                        int r, g, bCh;
                        unpackSwapped(fDir[y * width + x], r, g, bCh);
                        const int luma = r + g + bCh;
                        if (luma > 24) { sumLuma += luma; ++count; }
                    }
                }
                assert(count >= 40);
                return static_cast<double>(sumLuma) / static_cast<double>(count);
            };
            const double dayLuma = renderOffscreenParentFrag(dayFrag);
            const double umbraLuma = renderOffscreenParentFrag(umbraFrag);
            assert(dayLuma > umbraLuma * 1.4);
        }

        // 5f. High-speed chord crossing across a thin belt: a >1,000 m/s 0.10 s step (>100 m) whose
        //     start and end both lie outside margin = 1.6*cellSize (22.4 m) must not tunnel through a boulder.
        {
            BeltSpec thinSpec = bSpec;
            thinSpec.name = "Thin Chord Belt";
            thinSpec.id = 304ull;
            thinSpec.parentWorld = -1;
            thinSpec.planeNormal = {0.0f, 1.0f, 0.0f};
            thinSpec.planeRight = {1.0f, 0.0f, 0.0f};
            thinSpec.planeForward = {0.0f, 0.0f, -1.0f};
            thinSpec.innerRadius = 11000.0f;
            thinSpec.outerRadius = 11060.0f;
            thinSpec.halfThickness = 15.0f;
            thinSpec.cellSize = 14.0f;
            thinSpec.orbitRate = 0.0f;
            Survey fastBelt(&sSpec, 1u, &wSpec, 1u, {{0, 0, 0}, {9000.0f, 0.0f, 9000.0f}}, 9u,
                            0, nullptr, 0, nullptr, 0, &thinSpec, 1u);
            const auto& tb = fastBelt.belt(0);
            BeltFragment targetFrag{};
            bool foundTarget = false;
            // Pick a boulder on the -X side of thinSpec (~23 km from wSpec and ~11 km from sSpec,
            // so deep-space cruise reaches full 1,500 m/s) and fly horizontally (+X) straight across
            // the 60 m radial belt width dead-center through targetFrag.
            const int rMidCell = belt_detail::beltFloorInt(0.5f * (tb.innerRadius + tb.outerRadius) / tb.cellSize);
            for (int cy = -4; cy <= 4 && !foundTarget; ++cy) {
                for (int dx = -1; dx <= 1 && !foundTarget; ++dx) {
                    BeltFragment cand{};
                    if (evalBeltCellFragment(tb, -rMidCell + dx, cy, 0, cand) && cand.boundRadius >= 1.6f) {
                        targetFrag = cand;
                        foundTarget = true;
                    }
                }
            }
            assert(foundTarget);
            const SectorPos tfPos = tb.center + beltLocalToWorldOffset(tb, targetFrag.beltLocalPos);
            const Vec diveDir{1.0f, 0.0f, 0.0f}; // Pure horizontal (+X), no pitch clamp in orient().
            fastBelt.teleport(tfPos - diveDir * 2400.0f, diveDir);
            float minDistToTarget = 1e9f;
            float maxStepLen = 0.0f;
            bool crossedBelt = false;
            for (int step = 0; step < 60; ++step) {
                const SectorPos prevPos = fastBelt.position();
                fastBelt.step(0.10f, {true, 0.0f, 0.0f});
                const SectorPos curPos = fastBelt.position();
                const Vec curLoc = worldOffsetToBeltLocal(fastBelt.belt(0), curPos - fastBelt.belt(0).center);
                const Vec seg = curPos - prevPos;
                maxStepLen = std::max(maxStepLen, magnitude(seg));
                const float segSq = dot(seg, seg);
                const float t = segSq > 1e-6f ? std::clamp(dot(tfPos - prevPos, seg) / segSq, 0.0f, 1.0f) : 0.0f;
                const float segDist = magnitude((prevPos + seg * t) - tfPos);
                minDistToTarget = std::min(minDistToTarget, segDist);
                if (curLoc.x > -tb.innerRadius + 25.0f) crossedBelt = true;
            }
            assert(crossedBelt);
            assert(maxStepLen >= 100.0f); // Ship arrives at >1,000 m/s (>100 m per 0.10 s step) and does not tunnel.
            assert(minDistToTarget >= targetFrag.boundRadius + 1.2f);
        }

        // 5g. Translucent speck behind dense front gas-giant ring must attenuate cleanly by keep5/32
        //     without double-compositing the front ring onto already-rendered ring pixels.
        {
            const SectorPos behindRingEye = wSpec.center + ringU * 1020.0f - ringN * 95.0f;
            const Vec behindRingAim = unit(wSpec.center + ringU * 650.0f - behindRingEye);
            ringWithBelt.teleport(behindRingEye, behindRingAim);
            assertBitExactSpace(ringWithBelt);
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(job.planets[0].hasRing && job.planets[0].ringVisible && job.planets[0].ringLutSlot >= 0);
            const auto& p = job.planets[0];
            const auto& ringSlot = paritySpace->ringLuts[static_cast<unsigned>(p.ringLutSlot)];
            // Find a pixel covered by the dense front B-ring (keep5 <= 10) and draw a black speck strictly behind it.
            const Vec ringEqN = p.eqUp * (p.planeD > 0.0f ? 1.0f : -1.0f);
            const float ringAbsD = std::abs(p.planeD);
            int testX = -1, testY = -1;
            Vec behindPosView{};
            for (int y = p.ringBox.top; y < p.ringBox.bottom && testX < 0; ++y) {
                const float ry = (height * 0.5f - (static_cast<float>(y) + 0.5f)) * scene::pixelAngle;
                for (int x = p.ringBox.left; x < p.ringBox.right; ++x) {
                    const float rx = (static_cast<float>(x) + 0.5f - width * 0.5f) * scene::pixelAngle;
                    const float w = rx * ringEqN.x + ry * ringEqN.y + ringEqN.z;
                    if (w <= 1e-4f) continue;
                    const float tRing = ringAbsD / w;
                    if (tRing <= scene::nearPlane + 10.0f) continue;
                    const Vec ray{rx, ry, 1.0f};
                    const float tR = tRing * p.inverseRadius;
                    const float u = dot(ray, p.eqRight) * tR - p.ringCenterU;
                    const float v = dot(ray, p.eqFwd) * tR - p.ringCenterV;
                    const float rSq = u * u + v * v;
                    if (rSq < p.rInRatioSq || rSq > p.rOutRatioSq) continue;
                    const int idx = std::clamp(
                        static_cast<int>((rSq - p.rInRatioSq) * p.invRingRatioSqScale),
                        0, SpaceMaps::ringLutSize - 1);
                    if (ringSlot.blend[idx].keep5 <= 10u) {
                        testX = x;
                        testY = y;
                        behindPosView = ray * (tRing + 60.0f);
                        break;
                    }
                }
            }
            assert(testX >= 0);
            std::vector<std::uint16_t> ringBuf(width * height);
            const std::uint16_t baseRingNative = scene::packNative({140, 120, 90});
            std::fill(ringBuf.begin(), ringBuf.end(), baseRingNative);
            space_detail::BeltSpeckSetup darkSpeck{};
            darkSpeck.center = behindPosView;
            darkSpeck.depth = magnitude(behindPosView);
            darkSpeck.x = static_cast<std::int16_t>(testX);
            darkSpeck.y = static_cast<std::int16_t>(testY);
            darkSpeck.colorNative = scene::packNative({0, 0, 0});
            darkSpeck.alpha = 180u;
            darkSpeck.size = 1u;
            darkSpeck.parentWorld = 0;
            darkSpeck.checkFrontRing = true;
            space_detail::renderBeltSpeckNative(darkSpeck, &p, &ringSlot, ringBuf.data(), 0, height, 0);
            // A black speck behind a front ring must NEVER brighten the ring pixel (double-blend would add ring brightness).
            const std::uint16_t after = ringBuf[testY * width + testX];
            const int rBefore = ((baseRingNative >> 11) & 31u) << 3;
            const int gBefore = ((baseRingNative >> 5) & 63u) << 2;
            const int bBefore = (baseRingNative & 31u) << 3;
            const int rAfter = ((after >> 11) & 31u) << 3;
            const int gAfter = ((after >> 5) & 63u) << 2;
            const int bAfter = (after & 31u) << 3;
            assert(rAfter <= rBefore && gAfter <= gBefore && bAfter <= bBefore);
            // And the attenuation through dense keep5 <= 10 must stay subtle (not full alpha=180 darkening).
            assert(rAfter >= rBefore - 32);
        }

        // 5h. Tier 2 mid-range speck outer fade continuity: crossing an exact coarse-cell boundary
        //     (cxMid jump by 1) in a 1 m step must not pop any high-alpha Tier 2 speck in/out.
        {
            const float coarseCs = b.cellSize * 4.0f;
            const float tier2Range = 2600.0f;
            const Vec radL{std::cos(3.45f), std::sin(3.45f), 0.0f};
            const Vec tanL{-std::sin(3.45f), std::cos(3.45f), 0.0f};
            Vec baseLocal = radL * rMid;
            // Snap baseLocal.x to an exact coarseCs boundary so +-0.5 m flips cxMid by 1.
            baseLocal.x = std::round(baseLocal.x / coarseCs) * coarseCs;
            const Vec aim = unit(beltLocalToWorldOffset(b, tanL));
            const SectorPos eyeBefore = b.center + beltLocalToWorldOffset(b, {baseLocal.x - 0.5f, baseLocal.y, 0.0f});
            const SectorPos eyeAfter = b.center + beltLocalToWorldOffset(b, {baseLocal.x + 0.5f, baseLocal.y, 0.0f});
            beltSim.teleport(eyeBefore, aim);
            assertBitExactSpace(beltSim);
            const auto jobBefore = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(jobBefore.beltSpeckCount >= 16u);
            beltSim.teleport(eyeAfter, aim);
            assertBitExactSpace(beltSim);
            const auto jobAfter = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            assert(jobAfter.beltSpeckCount >= 16u);
            // Every speck within the outer Tier 2 fade zone [0.92*tier2Range, tier2Range] must already be dim,
            // and every bright Tier 2 speck in [0.60*tier2Range, 0.90*tier2Range] in jobBefore must remain in jobAfter.
            for (unsigned i = 0; i < jobBefore.beltSpeckCount; ++i) {
                const auto& sp = jobBefore.beltSpecks[i];
                if (sp.depth >= tier2Range * 0.60f && sp.depth <= tier2Range * 0.90f && sp.alpha >= 70u) {
                    bool matched = false;
                    for (unsigned j = 0; j < jobAfter.beltSpeckCount; ++j) {
                        const auto& sp2 = jobAfter.beltSpecks[j];
                        if (std::abs(sp2.x - sp.x) <= 2 && std::abs(sp2.y - sp.y) <= 2 &&
                            std::abs(sp2.depth - sp.depth) <= 5.0f) {
                            matched = true;
                            break;
                        }
                    }
                    assert(matched);
                }
            }
        }

        // 5i. Smooth far-edge handoff & pan stability: even the largest boulder (boundR >= 6 m)
        //     entering across nearRange must enter via the speck pool (not beltFragments 3D polyhedra),
        //     and dense-tangent pans must keep the 48-slot 3D polyhedron pool unsaturated.
        {
            BeltFragment bigFrag{};
            for (int cz = -2; cz <= 2; ++cz) {
                for (int cy = cy0 - 8; cy <= cy0 + 8; ++cy) {
                    for (int cx = cx0 - 8; cx <= cx0 + 8; ++cx) {
                        BeltFragment cand{};
                        if (evalBeltCellFragment(b, cx, cy, cz, cand) && cand.boundRadius > bigFrag.boundRadius) {
                            bigFrag = cand;
                        }
                    }
                }
            }
            assert(bigFrag.boundRadius >= 6.0f);
            const SectorPos bigPos = b.center + beltLocalToWorldOffset(b, bigFrag.beltLocalPos);
            // Look straight down at bigFrag from 0.953 * nearRange (~186.6 m inside 195.8 m nearRange)
            // along -planeNormal so bigFrag is visible as an alpha-faded speck (appPx < 2.6 px)
            // rather than popping straight into an opaque 3D polyhedron.
            const float handoffDist = b.cellSize * 4.45f * 0.953f;
            const Vec lookDown = b.planeNormal * -1.0f;
            beltSim.teleport(bigPos - lookDown * handoffDist, lookDown);
            assertBitExactSpace(beltSim);
            const auto& job = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
            bool sawBigAsPoly = false;
            for (unsigned i = 0; i < job.beltFragmentCount; ++i) {
                const auto& f = job.beltFragments[i];
                if (std::abs(f.center.x) < 6.0f && std::abs(f.center.y) < 6.0f &&
                    f.center.z > handoffDist - 10.0f && f.center.z < handoffDist + 10.0f) {
                    sawBigAsPoly = true;
                }
            }
            assert(!sawBigAsPoly);
            bool sawBigAsSpeck = false;
            for (unsigned i = 0; i < job.beltSpeckCount; ++i) {
                const auto& sp = job.beltSpecks[i];
                if (std::abs(sp.center.x) < 6.0f && std::abs(sp.center.y) < 6.0f &&
                    sp.center.z > handoffDist - 10.0f && sp.center.z < handoffDist + 10.0f && sp.alpha > 0u) {
                    sawBigAsSpeck = true;
                }
            }
            assert(sawBigAsSpeck);

            // Dense-tangent pan stability inside Pyxis-9A Belt core (44 m cells) AND a dense
            // procedural innerMid belt (40 m cells): panning 1 deg per step across dense tangent
            // angles must keep the 48-slot 3D polyhedron pool unsaturated and never drop any
            // central >= 4x4 px 3D boulder.
            auto checkDensePan = [&](Survey& sim, const Belt& targetBelt, float baseAz) {
                const float midR = 0.5f * (targetBelt.innerRadius + targetBelt.outerRadius);
                const SectorPos panEye = targetBelt.center +
                    beltLocalToWorldOffset(targetBelt, {midR * std::cos(baseAz), midR * std::sin(baseAz), 0.0f});
                space_detail::SpaceJob prevPanJob{};
                bool hasPrevPan = false;
                for (int step = 0; step < 180; ++step) {
                    const float ang = (1.5707963f) + static_cast<float>(step) * (3.14159265f / 180.0f);
                    const Vec panAim = unit(beltLocalToWorldOffset(targetBelt, {std::cos(ang), std::sin(ang), 0.0f}));
                    sim.teleport(panEye, panAim);
                    serView->drawDirect(sim, fDir.data(), dTmp.data());
                    const auto curPanJob = *reinterpret_cast<const space_detail::SpaceJob*>(paritySpace->jobScratch.bytes);
                    assert(curPanJob.beltFragmentCount < space_detail::maxActiveBeltFragments);
                    assert(curPanJob.beltSpeckCount < space_detail::maxActiveBeltSpecks);
                    if (hasPrevPan) {
                        for (unsigned i = 0; i < prevPanJob.beltFragmentCount; ++i) {
                            const auto& pf = prevPanJob.beltFragments[i];
                            if (pf.box.right - pf.box.left < 4 || pf.box.bottom - pf.box.top < 4) continue;
                            if (pf.box.left < 28 || pf.box.right > width - 28 || pf.box.top < 28 || pf.box.bottom > height - 28) continue;
                            bool stayedPoly = false;
                            for (unsigned j = 0; j < curPanJob.beltFragmentCount; ++j) {
                                const auto& cf = curPanJob.beltFragments[j];
                                if (std::abs(cf.surfaceDist - pf.surfaceDist) < 6.0f &&
                                    std::abs((cf.box.left + cf.box.right) - (pf.box.left + pf.box.right)) < 24 &&
                                    std::abs((cf.box.top + cf.box.bottom) - (pf.box.top + pf.box.bottom)) < 24) {
                                    stayedPoly = true;
                                    break;
                                }
                            }
                            assert(stayedPoly);
                        }
                        const float farSpeckMinDepth = targetBelt.cellSize * 4.45f * 1.15f;
                        for (unsigned i = 0; i < prevPanJob.beltSpeckCount; ++i) {
                            const auto& ps = prevPanJob.beltSpecks[i];
                            if (ps.alpha < 80u || ps.depth < farSpeckMinDepth) continue;
                            if (ps.x < 24 || ps.x > width - 24 || ps.y < 24 || ps.y > height - 24) continue;
                            bool stayedSpeck = false;
                            for (unsigned j = 0; j < curPanJob.beltSpeckCount; ++j) {
                                const auto& cs = curPanJob.beltSpecks[j];
                                if (std::abs(cs.depth - ps.depth) < 12.0f &&
                                    std::abs(cs.x - ps.x) < 16 && std::abs(cs.y - ps.y) < 16) {
                                    stayedSpeck = true;
                                    break;
                                }
                            }
                            assert(stayedSpeck);
                        }
                    }
                    prevPanJob = curPanJob;
                    hasPrevPan = true;
                }
            };
            checkDensePan(beltSim, b, 3.48f);

            // Also verify dense outer-orbit clump peak (7, 3, 2) (formerly saturated 128-slot speck pool)
            // and dense innerMid belt (-1, -2, 1) (cellSize = 40 m, peak clump density = 0.87).
            auto checkPeakBeltSector = [&](SectorCoord sec, bool expectSmallCells) {
                Survey s;
                s.teleport({sec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
                const BodyId bid = makeBodyId(sec, 64u);
                unsigned idx = s.activeBeltCount();
                for (unsigned i = 0; i < s.activeBeltCount(); ++i) {
                    if (s.belt(i).id == bid) { idx = i; break; }
                }
                assert(idx < s.activeBeltCount());
                const Belt tb = s.belt(idx);
                if (expectSmallCells) assert(tb.cellSize < 42.0f);
                const BeltClumpBasis cb = makeBeltClumpBasis(tb.seed);
                float peakAng = 0.0f, peakClump = 0.0f;
                for (int a = 0; a < 360; ++a) {
                    const float ang = static_cast<float>(a) * (6.2831853f / 360.0f);
                    const float cf = beltClumpFactor(cb, tb.clumpStrength, std::cos(ang), std::sin(ang));
                    if (cf > peakClump) { peakClump = cf; peakAng = ang; }
                }
                checkDensePan(s, tb, peakAng);
            };
            checkPeakBeltSector({7, 3, 2}, false);
            checkPeakBeltSector({-1, -2, 1}, true);
        }

        // 5j. Energy-conserving boulder deflection: grazing a boulder at full belt cruise speed
        //     must never slingshot the ship above innerCap.
        {
            Survey glideSim;
            glideSim.teleport({beltSec, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
            const auto& gb = glideSim.belt(0);
            const SectorPos gPos = gb.center + beltLocalToWorldOffset(gb, grazeFrag.beltLocalPos);
            const Vec dir = unit(beltLocalToWorldOffset(gb, {0.0f, 1.0f, 0.0f}));
            const Vec side = unit(cross(gb.planeNormal, dir), {1.0f, 0.0f, 0.0f});
            const float offsetSide = (grazeFrag.boundRadius + 2.4f) * 0.70f;
            glideSim.teleport(gPos - dir * 240.0f + side * offsetSide, dir);
            float peakSpeed = 0.0f;
            for (int s = 0; s < 80; ++s) {
                glideSim.step(0.05f, {true, 0.0f, 0.0f});
                if (glideSim.inBelt()) peakSpeed = std::max(peakSpeed, glideSim.speed());
            }
            assert(peakSpeed <= 125.5f);
        }
        (void)makeLookCam;
    }

    (void)view;
    (void)depth;
}

void checkHudAndSavePolicy()
{
    // 1. Space orbit HUD: default world, ringed gas giant, star, moon, and exclusion zones.
    Survey spaceSim;
    const auto initialHud = describeHud(spaceSim);
    assert(initialHud.hint[0] != '\0' && initialHud.detail[0] != '\0');

    const auto& copper = spaceSim.world(0);
    spaceSim.teleport(copper.center + Vec{0.0f, 0.0f, -(copper.radius + 260.0f)}, {0.0f, 0.0f, 1.0f});
    const auto copperHud = describeHud(spaceSim);
    assert(std::string(copperHud.detail).find(copper.name) != std::string::npos);

    const unsigned ringedIdx = requireWorldById(spaceSim, curatedRingedId);
    const auto& ringed = spaceSim.world(ringedIdx);
    const SectorPos ringedViewPos =
        ringed.center + Vec{0.0f, 0.0f, -(ringed.exclusionRadius + ringed.radius * 0.5f + 200.0f)};
    spaceSim.teleport(ringedViewPos, {0.0f, 0.0f, 1.0f});
    const auto ringedHud = describeHud(spaceSim);
    assert(std::string(ringedHud.hint) == "Ringed gas giant");
    assert(std::string(ringedHud.detail).find(ringed.name) != std::string::npos);

    // Near gas giant exclusion boundary.
    const SectorPos nearRingedExcl = ringed.center + Vec{0.0f, 0.0f, -(ringed.exclusionRadius + 10.0f)};
    spaceSim.teleport(nearRingedExcl, {0.0f, 0.0f, 1.0f});
    const auto exclWorldHud = describeHud(spaceSim);
    assert(std::string(exclWorldHud.hint) == "Upper atmosphere limit");

    // Looking directly at the host star and inside star exclusion.
    const auto& star0 = spaceSim.star(0);
    spaceSim.teleport(
        star0.center + Vec{0.0f, 0.0f, -(star0.exclusionRadius + star0.radius + 500.0f)}, {0.0f, 0.0f, 1.0f});
    const auto starHud = describeHud(spaceSim);
    assert(std::string(starHud.hint) == "G-type yellow star");
    assert(std::string(starHud.detail).find(star0.name) != std::string::npos);

    spaceSim.teleport(star0.center + Vec{0.0f, 0.0f, -(star0.exclusionRadius + 20.0f)}, {0.0f, 0.0f, 1.0f});
    const auto starExclHud = describeHud(spaceSim);
    assert(std::string(starExclHud.hint) == "Corona thermal limit");

    // Looking directly at a moon and inside moon exclusion.
    assert(spaceSim.activeMoonCount() > 0u);
    const auto& moon0 = spaceSim.moon(0);
    const float moonSafeDist = moon0.exclusionRadius + std::max(100.0f, moon0.radius * 1.5f);
    spaceSim.teleport(moon0.center + Vec{0.0f, 0.0f, -moonSafeDist}, {0.0f, 0.0f, 1.0f});
    const auto moonHud = describeHud(spaceSim);
    assert(std::string(moonHud.hint) == (moon0.kind == MoonKind::basaltic ? "Basaltic moon" : "Icy moon"));
    assert(std::string(moonHud.detail).find(moon0.name) != std::string::npos);

    spaceSim.teleport(moon0.center + Vec{0.0f, 0.0f, -(moon0.exclusionRadius + 8.0f)}, {0.0f, 0.0f, 1.0f});
    const auto moonExclHud = describeHud(spaceSim);
    assert(std::string(moonExclHud.hint) == "Moon surface clearance");

    // Deep space (empty sector with no active worlds/stars/moons).
    Survey deepSim;
    const SectorPos emptyPos{{9, 9, 9}, {0.0f, 0.0f, 0.0f}};
    deepSim.teleport(emptyPos, {0.0f, 0.0f, 1.0f});
    if (deepSim.activeWorldCount() == 0u && deepSim.activeStarCount() == 0u) {
        const auto deepHud = describeHud(deepSim);
        assert(std::string(deepHud.hint) == "Deep space");
    }

    // 2. Atmospheric flight HUD and walking HUD (away from habitat vs near habitat).
    Survey groundSim;
    const Vec groundN = unit(groundSim.world(0).site);
    const Vec flyPos = groundSim.surfaceRel(groundN, 0) + groundN * 40.0f;
    const Vec tangent = unit(cross(groundN, {0.0f, 1.0f, 0.0f}), {1.0f, 0.0f, 0.0f});
    groundSim.teleport(groundSim.world(0).center + groundSim.bodyToWorld(flyPos, 0),
                       groundSim.bodyToWorld(tangent, 0));
    const auto atmoHud = describeHud(groundSim);
    assert(std::string(atmoHud.hint) == "Descend to walk / release to brake");
    assert(std::string(atmoHud.detail).find("ALT") != std::string::npos);
    assert(std::string(atmoHud.detail).find("habitat") != std::string::npos);

    // Land near habitat and verify walking HUD strings.
    Survey walkSim;
    const Vec walkSite = walkSim.world(0).site;
    const Vec walkN = unit(walkSite);
    const Vec walkFwd = unit(cross(walkN, {0.0f, 1.0f, 0.0f}), {1.0f, 0.0f, 0.0f});
    assert(walkSim.restore(makePose(walkSim, 0, walkSim.surface(walkN, 0) + walkN * eyeHeight, walkFwd)));
    assert(walkSim.mode() == Mode::walking && walkSim.nearHabitat());
    const auto walkHabHud = describeHud(walkSim);
    assert(std::string(walkHabHud.hint) == "Hold to walk / drag up to lift off");
    assert(std::string(walkHabHud.detail) == walkSim.world().habitat);

    // Land away from habitat and verify world name fallback.
    Survey awaySim;
    const Vec awayN = unit(walkN * -1.0f);
    const Vec awayFwd = unit(cross(awayN, {0.0f, 1.0f, 0.0f}), {1.0f, 0.0f, 0.0f});
    assert(awaySim.restore(makePose(awaySim, 0, awaySim.surface(awayN, 0) + awayN * eyeHeight, awayFwd)));
    assert(awaySim.mode() == Mode::walking && !awaySim.nearHabitat());
    const auto walkAwayHud = describeHud(awaySim);
    assert(std::string(walkAwayHud.hint) == "Hold to walk / drag up to lift off");
    assert(std::string(walkAwayHud.detail) == awaySim.world().name);

    // 3. SaveTracker trigger policy: quiet flight, touchdown, 30 s walking checkpoint, failure backoff.
    SaveTracker tracker;
    Survey saveSim;
    tracker.initialize(saveSim.discoveryRevision(), false, {}, 1000000);
    assert(!tracker.hasLastLanding() && tracker.lastLanding() == nullptr);
    // Routine cruise without discovery change should not trigger NVS write.
    assert(!tracker.observeStep(saveSim, Mode::flying, 2000000));
    // Touchdown (flying -> walking) must capture landing pose and trigger save.
    assert(tracker.observeStep(walkSim, Mode::flying, 3000000));
    assert(tracker.hasLastLanding() && tracker.lastLanding() != nullptr &&
           tracker.lastLanding()->worldId == walkSim.world().id);
    // Save failure backs off for 2 s before retrying.
    tracker.markFailed(3000000);
    assert(!tracker.observeStep(walkSim, Mode::walking, 3000000 + SaveTracker::retryBackoffUs - 1));
    assert(tracker.observeStep(walkSim, Mode::walking, 3000000 + SaveTracker::retryBackoffUs));
    tracker.markSaved(walkSim.discoveryRevision(), 5000000);
    // Walking before 30 s interval stays quiet; at 30 s triggers checkpoint save.
    assert(!tracker.observeStep(walkSim, Mode::walking, 5000000 + SaveTracker::walkingSaveIntervalUs - 1));
    assert(tracker.observeStep(walkSim, Mode::walking, 5000000 + SaveTracker::walkingSaveIntervalUs));
    tracker.markSaved(walkSim.discoveryRevision(), 5000000 + SaveTracker::walkingSaveIntervalUs);
    assert(!tracker.observeStep(walkSim, Mode::walking, 5000000 + SaveTracker::walkingSaveIntervalUs + 1000));

    // Discovery revision change while flying triggers save without clobbering the stored landing pose.
    SaveTracker discoveryTracker;
    discoveryTracker.initialize(saveSim.discoveryRevision() + 1u, false, {}, 1000000);
    assert(discoveryTracker.observeStep(saveSim, Mode::flying, 1500000));
    assert(!discoveryTracker.hasLastLanding() && discoveryTracker.lastLanding() == nullptr);
    discoveryTracker.markSaved(saveSim.discoveryRevision(), 1500000);
    assert(!discoveryTracker.observeStep(saveSim, Mode::flying, 2000000));

    // 4. Bounded motion-aware coalescing in SaveTracker: active drag defers non-touchdown saves
    //    until touch release or maxDeferUs, while touchdown persists immediately even during drag.
    {
        SaveTracker dragTracker;
        dragTracker.initialize(saveSim.discoveryRevision() + 1u, false, {}, 1000000);
        // Active drag defers discovery commit until touch is released.
        assert(!dragTracker.observeStep(saveSim, Mode::flying, 1500000, true));
        assert(!dragTracker.observeStep(saveSim, Mode::flying, 1500000 + SaveTracker::maxDeferUs - 1, true));
        // Releasing touch flushes the coalesced discovery immediately.
        assert(dragTracker.observeStep(saveSim, Mode::flying, 1500000 + SaveTracker::maxDeferUs - 1, false));
        dragTracker.markSaved(saveSim.discoveryRevision(), 1500000 + SaveTracker::maxDeferUs);
        assert(!dragTracker.observeStep(saveSim, Mode::flying, 1500000 + SaveTracker::maxDeferUs + 1000, false));

        // Continuous touch hold cannot starve persistence past maxDeferUs (5 s bounded cap).
        SaveTracker capTracker;
        capTracker.initialize(saveSim.discoveryRevision() + 1u, false, {}, 1000000);
        assert(!capTracker.observeStep(saveSim, Mode::flying, 2000000, true));
        assert(!capTracker.observeStep(saveSim, Mode::flying, 2000000 + SaveTracker::maxDeferUs - 1, true));
        assert(capTracker.observeStep(saveSim, Mode::flying, 2000000 + SaveTracker::maxDeferUs, true));
        capTracker.markSaved(saveSim.discoveryRevision(), 2000000 + SaveTracker::maxDeferUs);
        assert(!capTracker.observeStep(saveSim, Mode::flying, 2000000 + SaveTracker::maxDeferUs + 1000, true));

        // Touchdown persists immediately even when touch input is still active, including retry after failure.
        SaveTracker touchDownTracker;
        touchDownTracker.initialize(walkSim.discoveryRevision(), false, {}, 1000000);
        assert(touchDownTracker.observeStep(walkSim, Mode::flying, 3000000, true));
        touchDownTracker.markFailed(3000000);
        assert(!touchDownTracker.observeStep(walkSim, Mode::walking, 3000000 + SaveTracker::retryBackoffUs - 1, true));
        assert(touchDownTracker.observeStep(walkSim, Mode::walking, 3000000 + SaveTracker::retryBackoffUs, true));
        touchDownTracker.markSaved(walkSim.discoveryRevision(), 3000000 + SaveTracker::retryBackoffUs);

        // Walking 30 s checkpoint coalesces during active walking drag and flushes on release.
        const std::int64_t tCheck = 3000000 + SaveTracker::retryBackoffUs + SaveTracker::walkingSaveIntervalUs;
        assert(!touchDownTracker.observeStep(walkSim, Mode::walking, tCheck, true));
        assert(!touchDownTracker.observeStep(walkSim, Mode::walking, tCheck + 1000000, true));
        assert(touchDownTracker.observeStep(walkSim, Mode::walking, tCheck + 1000001, false));
        touchDownTracker.markSaved(walkSim.discoveryRevision(), tCheck + 1000001);
        assert(!touchDownTracker.observeStep(walkSim, Mode::walking, tCheck + 1000002, false));
    }
}

std::atomic<std::int64_t> gTestProfileClock{1000};
std::int64_t syntheticProfileClock()
{
    return gTestProfileClock.fetch_add(100, std::memory_order_relaxed);
}

void checkRenderProfilingAndParity(SpaceMaps& space, View& serialView)
{
    HostParallelRunner runner;
    const auto parExec = runner.executor();
    const scene::ParallelExecutor revAltExec{
        [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
            for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
        },
        nullptr
    };
    auto parallelView = std::make_unique<View>(space, parExec);
    auto revAltView = std::make_unique<View>(space, revAltExec);
    std::vector<std::uint16_t> refFrame(width * height), refDepth(width * height);
    std::vector<std::uint16_t> profFrame(width * height), profDepth(width * height);

    // 1. Space frame profiling + bit-exactness across serial, multi-thread (TSan), and reverse-alt executors.
    Survey spaceSim;
    serialView.draw(spaceSim, refFrame.data(), refDepth.data(), true);
    scene::RenderProfile prof{};

    prof.clockUs = syntheticProfileClock;
    serialView.draw(spaceSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame);
    assert(prof.mode == scene::RenderProfile::Mode::space);
    assert(prof.prepareMapsUs > 0u && prof.spaceSetupUs > 0u && prof.bandReplayUs > 0u);
    assert(prof.fadeUs == 0u);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount) && prof.workerBands[1] == 0u);

    prof.clockUs = syntheticProfileClock;
    parallelView->draw(spaceSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame);
    assert(prof.mode == scene::RenderProfile::Mode::space);
    assert(prof.workerBands[0] + prof.workerBands[1] == static_cast<std::uint32_t>(scene::bandCount));

    prof.clockUs = syntheticProfileClock;
    revAltView->draw(spaceSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount / 2) &&
           prof.workerBands[1] == static_cast<std::uint32_t>(scene::bandCount / 2));

    // 2. Atmospheric frame profiling + bit-exactness.
    Survey atmoSim;
    const Vec groundN = unit(atmoSim.world(0).site);
    const Vec flyRel = atmoSim.surfaceRel(groundN, 0) + groundN * 45.0f;
    const Vec fwd = unit(cross(groundN, {0.0f, 1.0f, 0.0f}), {1.0f, 0.0f, 0.0f});
    atmoSim.teleport(atmoSim.world(0).center + atmoSim.bodyToWorld(flyRel, 0),
                     atmoSim.bodyToWorld(fwd, 0));
    serialView.draw(atmoSim, refFrame.data(), refDepth.data(), true);

    prof.clockUs = syntheticProfileClock;
    serialView.draw(atmoSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame && profDepth == refDepth);
    assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
    assert(prof.terrainUs > 0u && prof.commUs > 0u && prof.skyUs > 0u && prof.bandReplayUs > 0u);
    assert(prof.fadeUs == 0u);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount) && prof.workerBands[1] == 0u);

    prof.clockUs = syntheticProfileClock;
    parallelView->draw(atmoSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame && profDepth == refDepth);
    assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
    assert(prof.terrainUs > 0u && prof.commUs > 0u && prof.skyUs > 0u && prof.bandReplayUs > 0u);
    assert(prof.workerBands[0] + prof.workerBands[1] == static_cast<std::uint32_t>(scene::bandCount));

    prof.clockUs = syntheticProfileClock;
    revAltView->draw(atmoSim, profFrame.data(), profDepth.data(), true, &prof);
    assert(profFrame == refFrame && profDepth == refDepth);
    assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
    assert(prof.terrainUs > 0u && prof.commUs > 0u && prof.skyUs > 0u && prof.bandReplayUs > 0u);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount / 2) &&
           prof.workerBands[1] == static_cast<std::uint32_t>(scene::bandCount / 2));

    // 2b. Glacier Basin landed close-up (active geothermal vent mist + articulated communities + terrain):
    //     verify bit-exact parity across drawDirect, serial, parallel fork2 (TSan), and reverse-order fork2.
    {
        Survey glacierSim;
        const unsigned gi = requireWorldById(glacierSim, curatedGlacierId);
        const Vec gSiteN = unit(glacierSim.world(gi).site);
        const Vec gFwd = unit(cross(gSiteN, {0.0f, 1.0f, 0.0f}), {1.0f, 0.0f, 0.0f});
        assert(glacierSim.restore(makePose(glacierSim, gi, glacierSim.surface(gSiteN, gi) + gSiteN * eyeHeight, gFwd)));
        assert(glacierSim.mode() == Mode::walking);
        serialView.drawDirect(glacierSim, refFrame.data(), refDepth.data());
        for (View* v : {&serialView, parallelView.get(), revAltView.get()}) {
            prof.clockUs = syntheticProfileClock;
            v->draw(glacierSim, profFrame.data(), profDepth.data(), true, &prof);
            assert(profFrame == refFrame && profDepth == refDepth);
            assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
            assert(prof.terrainUs > 0u && prof.commUs > 0u && prof.skyUs > 0u && prof.bandReplayUs > 0u);
            assert(prof.fadeUs == 0u);
        }
    }

    // 2c. Parallel vs serial vs reverse SpaceMaps prepareMaps() baking parity (both incremental and full modes)
    //     across landable planet, gas giant, star, moon, and interstellar dust cloud, verifying bit-exact
    //     frames, baked texels, and deterministic LRU counters.
    {
        auto verifyBakeParity = [&](const Survey& sim, const scene::Camera& cam, SpaceBakeMode mode, int frames) {
            auto mapsSerial = std::make_unique<SpaceMaps>();
            auto mapsPar = std::make_unique<SpaceMaps>();
            auto mapsRev = std::make_unique<SpaceMaps>();
            std::vector<std::uint16_t> fSerial(width * height), fPar(width * height), fRev(width * height);
            std::vector<std::uint16_t> b0(width * scene::bandHeight), b1(width * scene::bandHeight);
            std::uint16_t* const dual[2]{b0.data(), b1.data()};
            for (int f = 0; f < frames; ++f) {
                drawSpace(sim, cam, *mapsSerial, fSerial.data(), {}, nullptr, mode);
                drawSpace(sim, cam, *mapsPar, fPar.data(), parExec, dual, mode);
                drawSpace(sim, cam, *mapsRev, fRev.data(), revAltExec, dual, mode);
                assert(fPar == fSerial);
                assert(fRev == fSerial);
            }
            for (const SpaceMaps* m : {mapsPar.get(), mapsRev.get()}) {
                assert(m->worldBakeRowsTotal == mapsSerial->worldBakeRowsTotal);
                assert(m->starBakeRowsTotal == mapsSerial->starBakeRowsTotal);
                assert(m->moonBakeRowsTotal == mapsSerial->moonBakeRowsTotal);
                assert(m->dustBakeSlicesTotal == mapsSerial->dustBakeSlicesTotal);
                assert(m->worldHits == mapsSerial->worldHits);
                assert(m->starHits == mapsSerial->starHits);
                assert(m->moonHits == mapsSerial->moonHits);
                assert(m->worldEvictions == mapsSerial->worldEvictions);
                assert(m->starEvictions == mapsSerial->starEvictions);
                assert(m->moonEvictions == mapsSerial->moonEvictions);
                assert(m->dustBakedSlices == mapsSerial->dustBakedSlices);
                for (unsigned s = 0; s < SpaceMaps::worldCacheSlots; ++s) {
                    assert(m->worldSlots[s].bakedRows == mapsSerial->worldSlots[s].bakedRows);
                    if (m->worldSlots[s].bakedRows > 0) {
                        const std::size_t px =
                            static_cast<std::size_t>(m->worldSlots[s].bakedRows) * SpaceMaps::surfaceSize;
                        assert(std::memcmp(m->surfaces[s].data(), mapsSerial->surfaces[s].data(),
                                           px * sizeof(std::uint16_t)) == 0);
                    }
                }
                for (unsigned s = 0; s < SpaceMaps::starCacheSlots; ++s) {
                    assert(m->starSlots[s].bakedRows == mapsSerial->starSlots[s].bakedRows);
                    if (m->starSlots[s].bakedRows > 0) {
                        const std::size_t px =
                            static_cast<std::size_t>(m->starSlots[s].bakedRows) * SpaceMaps::starSurfaceSize;
                        assert(std::memcmp(m->stars[s].data(), mapsSerial->stars[s].data(), px) == 0);
                    }
                }
                for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
                    assert(m->moonSlots[s].bakedRows == mapsSerial->moonSlots[s].bakedRows);
                    if (m->moonSlots[s].bakedRows > 0) {
                        const std::size_t px =
                            static_cast<std::size_t>(m->moonSlots[s].bakedRows) * SpaceMaps::moonSurfaceSize;
                        assert(std::memcmp(m->moons[s].data(), mapsSerial->moons[s].data(),
                                           px * sizeof(std::uint16_t)) == 0);
                    }
                }
                if (m->dustBakedSlices > 0) {
                    const std::size_t vox = static_cast<std::size_t>(m->dustBakedSlices) *
                                            SpaceMaps::dustSize * SpaceMaps::dustSize;
                    assert(std::memcmp(m->dust.data(), mapsSerial->dust.data(), vox) == 0);
                }
            }
            return std::array<std::uint32_t, 4>{
                mapsSerial->worldBakeRowsTotal, mapsSerial->starBakeRowsTotal,
                mapsSerial->moonBakeRowsTotal, mapsSerial->dustBakeSlicesTotal
            };
        };

        // View 1: Start space view (landable Copper Canyon + moon + host star + dust cloud).
        Survey bakeSim;
        const Vec sf = bakeSim.forward();
        const Vec sr = unit(cross(bakeSim.up(), sf), {1.0f, 0.0f, 0.0f});
        const scene::Camera startCam{bakeSim.position(), sf, sr, cross(sf, sr)};
        const auto incCounts = verifyBakeParity(bakeSim, startCam, SpaceBakeMode::incremental, 10);
        assert(incCounts[0] > 0u);
        const auto fullCounts = verifyBakeParity(bakeSim, startCam, SpaceBakeMode::full, 1);
        assert(fullCounts[0] >= static_cast<std::uint32_t>(SpaceMaps::surfaceSize));

        // View 2: Close-up ringed gas giant + orbiting moon + star + dust (covers gas giant + moon + dust + star baking).
        Survey gasSim;
        const unsigned rIdx = requireWorldById(gasSim, curatedRingedId);
        const auto& gasW = gasSim.world(rIdx);
        const SectorPos gasEye = gasW.center + Vec{0.0f, gasW.radius * 0.6f, -gasW.radius * 3.8f};
        const Vec gasFwd = unit(gasW.center - gasEye);
        const Vec gasRight = unit(cross({0.0f, 1.0f, 0.0f}, gasFwd), {1.0f, 0.0f, 0.0f});
        const scene::Camera gasCam{gasEye, gasFwd, gasRight, cross(gasFwd, gasRight)};
        const auto gasInc = verifyBakeParity(gasSim, gasCam, SpaceBakeMode::incremental, 12);
        assert(gasInc[0] > 0u);
        const auto gasFull = verifyBakeParity(gasSim, gasCam, SpaceBakeMode::full, 1);
        assert(gasFull[0] >= static_cast<std::uint32_t>(SpaceMaps::surfaceSize));

        // View 3: Explicitly look at host star and dust cloud to guarantee star & dust parallel bake coverage.
        const auto& star0 = bakeSim.star(0);
        const SectorPos starEye = star0.center + Vec{0.0f, 0.0f, -star0.radius * 4.5f};
        const Vec starFwd = unit(star0.center - starEye);
        const Vec starRight = unit(cross({0.0f, 1.0f, 0.0f}, starFwd), {1.0f, 0.0f, 0.0f});
        const scene::Camera starCam{starEye, starFwd, starRight, cross(starFwd, starRight)};
        const auto starInc = verifyBakeParity(bakeSim, starCam, SpaceBakeMode::incremental, 36);
        assert(starInc[1] >= static_cast<std::uint32_t>(SpaceMaps::starSurfaceSize));
        const auto starFull = verifyBakeParity(bakeSim, starCam, SpaceBakeMode::full, 1);
        assert(starFull[1] >= static_cast<std::uint32_t>(SpaceMaps::starSurfaceSize));

        if (bakeSim.hasDust()) {
            const SectorPos dustEye = bakeSim.dust() + Vec{0.0f, 0.0f, -dustRadius * 1.9f};
            const Vec dustFwd = unit(bakeSim.dust() - dustEye);
            const Vec dustRight = unit(cross({0.0f, 1.0f, 0.0f}, dustFwd), {1.0f, 0.0f, 0.0f});
            const scene::Camera dustCam{dustEye, dustFwd, dustRight, cross(dustFwd, dustRight)};
            const auto dustInc = verifyBakeParity(bakeSim, dustCam, SpaceBakeMode::incremental, 10);
            assert(dustInc[3] >= static_cast<std::uint32_t>(SpaceMaps::dustSize));
            const auto dustFull = verifyBakeParity(bakeSim, dustCam, SpaceBakeMode::full, 1);
            assert(dustFull[3] >= static_cast<std::uint32_t>(SpaceMaps::dustSize));
        }

        const auto& moon0 = bakeSim.moon(0);
        const Vec fromParent = unit(moon0.center - bakeSim.world(moon0.parentWorld).center);
        const SectorPos moonEye = moon0.center - fromParent * (moon0.radius * 3.0f);
        const Vec moonFwd = fromParent;
        const Vec moonRight = unit(cross({0.0f, 1.0f, 0.0f}, moonFwd), {1.0f, 0.0f, 0.0f});
        const scene::Camera moonCam{moonEye, moonFwd, moonRight, cross(moonFwd, moonRight)};
        const auto moonInc = verifyBakeParity(bakeSim, moonCam, SpaceBakeMode::incremental, 6);
        assert(moonInc[2] >= static_cast<std::uint32_t>(SpaceMaps::moonSurfaceSize));
        const auto moonFull = verifyBakeParity(bakeSim, moonCam, SpaceBakeMode::full, 1);
        assert(moonFull[2] >= static_cast<std::uint32_t>(SpaceMaps::moonSurfaceSize));
    }

    // 3. Partial cloud-veil transition on atmospheric (alt = 112 m) and space (alt = 128 m) sides:
    //    blending and reticle run inside internal-SRAM band export, so post-join fadeUs stays 0.
    Survey veilSim;
    const Vec veilRel = veilSim.surfaceRel(groundN, 0) + groundN * 112.0f;
    veilSim.teleport(veilSim.world(0).center + veilSim.bodyToWorld(veilRel, 0),
                     veilSim.bodyToWorld(fwd, 0));
    serialView.drawDirect(veilSim, refFrame.data(), refDepth.data());
    prof.clockUs = syntheticProfileClock;
    parallelView->draw(veilSim, profFrame.data(), profDepth.data(), false, &prof);
    assert(profFrame == refFrame);
    assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
    assert(prof.bandReplayUs > 0u && prof.fadeUs == 0u);

    Survey veilSpaceSim;
    const Vec veilSpaceRel = veilSpaceSim.surfaceRel(groundN, 0) + groundN * 128.0f;
    veilSpaceSim.teleport(veilSpaceSim.world(0).center + veilSpaceSim.bodyToWorld(veilSpaceRel, 0),
                          veilSpaceSim.bodyToWorld(fwd, 0));
    serialView.drawDirect(veilSpaceSim, refFrame.data(), refDepth.data());
    prof.clockUs = syntheticProfileClock;
    parallelView->draw(veilSpaceSim, profFrame.data(), profDepth.data(), false, &prof);
    assert(profFrame == refFrame);
    assert(prof.mode == scene::RenderProfile::Mode::space);
    assert(prof.bandReplayUs > 0u && prof.fadeUs == 0u);

    // 4. Exhaustive cloud-weight & reticle parity matrix: 7-bit 0..128 weights on both sides + walking.
    const auto expectedCloud = [](float alt) {
        const float raw = std::clamp(1.0f - std::abs(alt - 120.0f) * (1.0f / 21.0f), 0.0f, 1.0f);
        const float cover = raw * raw * (2.0f - raw);
        constexpr float opaqueCover = 31.5f / 32.0f;
        if (cover >= opaqueCover) return 128;
        return std::min(127, static_cast<int>(cover * (128.0f / opaqueCover) + 0.5f));
    };
    struct CloudCase {
        float alt;
        int wantCloud;
        scene::RenderProfile::Mode wantMode;
    };
    const CloudCase cloudCases[]{
        {45.0f, 0, scene::RenderProfile::Mode::atmospheric},
        {99.65625f, 0, scene::RenderProfile::Mode::atmospheric},
        {100.375f, 1, scene::RenderProfile::Mode::atmospheric},
        {101.75f, 4, scene::RenderProfile::Mode::atmospheric},
        {111.5f, 65, scene::RenderProfile::Mode::atmospheric},
        {119.55f, 127, scene::RenderProfile::Mode::atmospheric},
        {120.0f, 128, scene::RenderProfile::Mode::cloudOpaque},
        {120.45f, 127, scene::RenderProfile::Mode::space},
        {128.5f, 65, scene::RenderProfile::Mode::space},
        {138.25f, 4, scene::RenderProfile::Mode::space},
        {139.625f, 1, scene::RenderProfile::Mode::space},
        {140.34375f, 0, scene::RenderProfile::Mode::space},
        {150.0f, 0, scene::RenderProfile::Mode::space},
    };
    std::size_t spaceClearBgCount = 0u;
    for (const auto& tc : cloudCases) {
        Survey sim;
        const Vec rel = sim.surfaceRel(groundN, 0) + groundN * tc.alt;
        sim.teleport(sim.world(0).center + sim.bodyToWorld(rel, 0), sim.bodyToWorld(fwd, 0));
        assert(sim.mode() == Mode::flying);
        assert(expectedCloud(sim.altitude()) == tc.wantCloud);
        serialView.drawDirect(sim, refFrame.data(), refDepth.data());
        // Confirm cloud == 0 preserves unblended spaceColor backdrop pixels, cloud == 1 dithers 1/4 of
        // backdrop pixels, and cloud >= 4 blends all 4 Bayer phases off pure spaceColor.
        if (tc.wantMode == scene::RenderProfile::Mode::space) {
            const std::uint16_t spaceBgPx = scene::pixel(space_detail::spaceColor);
            const std::size_t bgCount = static_cast<std::size_t>(
                std::count(refFrame.begin(), refFrame.end(), spaceBgPx));
            if (tc.wantCloud == 0) {
                assert(bgCount > 0u);
                if (tc.alt == 140.34375f) spaceClearBgCount = bgCount;
            } else if (tc.wantCloud < 4) {
                assert(bgCount > 0u && bgCount < static_cast<std::size_t>(width * height));
            } else {
                assert(bgCount == 0u);
            }
        }
        for (View* v : {&serialView, parallelView.get(), revAltView.get()}) {
            prof.clockUs = syntheticProfileClock;
            v->draw(sim, profFrame.data(), profDepth.data(), false, &prof);
            assert(profFrame == refFrame);
            assert(prof.mode == tc.wantMode);
            assert(prof.fadeUs == 0u);
            if (tc.wantCloud == 128) {
                assert(prof.workerBands[0] == 0u && prof.workerBands[1] == 0u);
            } else {
                assert(prof.workerBands[0] + prof.workerBands[1] == static_cast<std::uint32_t>(scene::bandCount));
            }
        }
        // Verify reticle pixel is present and unfaded in flying mode across all cloud weights.
        const std::uint16_t reticlePx = scene::pixel({197, 222, 226});
        assert(refFrame[(height / 2) * width + (width / 2)] == reticlePx);
        assert(refFrame[(height / 2 - 6) * width + (width / 2)] == reticlePx);
        assert(refFrame[(height / 2 + 6) * width + (width / 2)] == reticlePx);
        assert(refFrame[(height / 2) * width + (width / 2 - 6)] == reticlePx);
        assert(refFrame[(height / 2) * width + (width / 2 + 6)] == reticlePx);
    }
    assert(spaceClearBgCount > 0u);

    // Walking mode (no reticle, cloud == 0): verify bit-exact parity across serial, parallel, reverse-alt.
    {
        Survey walkSim;
        assert(walkSim.restore(makePose(walkSim, 0, walkSim.surface(groundN, 0) + groundN * eyeHeight, fwd)));
        assert(walkSim.mode() == Mode::walking);
        serialView.drawDirect(walkSim, refFrame.data(), refDepth.data());
        for (View* v : {&serialView, parallelView.get(), revAltView.get()}) {
            prof.clockUs = syntheticProfileClock;
            v->draw(walkSim, profFrame.data(), profDepth.data(), true, &prof);
            assert(profFrame == refFrame && profDepth == refDepth);
            assert(prof.mode == scene::RenderProfile::Mode::atmospheric && prof.fadeUs == 0u);
        }
    }

    // 5. Direct drawSpace() with BandPostOp across cloud = 0, 1, 64, 127, 128 with/without reticle on all 5 paths.
    const Vec f = spaceSim.forward();
    const Vec r = unit(cross(spaceSim.up(), f), {1.0f, 0.0f, 0.0f});
    const scene::Camera directCam{spaceSim.position(), f, r, cross(f, r)};
    std::vector<std::uint16_t> band0(width * scene::bandHeight), band1(width * scene::bandHeight);
    std::uint16_t* const dualBands[2]{band0.data(), band1.data()};
    std::uint16_t* const singleBand[2]{band0.data(), nullptr};
    drawSpace(spaceSim, directCam, space, refFrame.data(), {}, nullptr, SpaceBakeMode::incremental);
    for (int weight : {0, 1, 64, 127, 128}) {
        for (bool withReticle : {false, true}) {
            scene::BandPostOp op{};
            if (weight > 0) {
                op.blendTargetPacked = scene::expandRgb565(scene::packNative({208, 128, 92}));
                op.blendWeight = static_cast<std::uint8_t>(weight);
            }
            if (withReticle) {
                op.crosshairPixel = scene::pixel({197, 222, 226});
                op.crosshairX = static_cast<std::int16_t>(width / 2);
                op.crosshairY = static_cast<std::int16_t>(height / 2);
                op.crosshairRadius = 6u;
            }
            std::vector<std::uint16_t> expected = refFrame;
            scene::applySwappedPostOp(expected.data(), 0, height, op);

            drawSpace(spaceSim, directCam, space, profFrame.data(), {}, nullptr, SpaceBakeMode::incremental, nullptr, op);
            assert(profFrame == expected);
            drawSpace(spaceSim, directCam, space, profFrame.data(), parExec, nullptr, SpaceBakeMode::incremental, nullptr, op);
            assert(profFrame == expected);
            drawSpace(spaceSim, directCam, space, profFrame.data(), parExec, singleBand, SpaceBakeMode::incremental, nullptr, op);
            assert(profFrame == expected);
            drawSpace(spaceSim, directCam, space, profFrame.data(), parExec, dualBands, SpaceBakeMode::incremental, nullptr, op);
            assert(profFrame == expected);
            drawSpace(spaceSim, directCam, space, profFrame.data(), revAltExec, dualBands, SpaceBakeMode::incremental, nullptr, op);
            assert(profFrame == expected);
        }
    }

    // 6. Direct drawSpace() reuse resets stale profile fields and does not accumulate workerBands.
    prof.clockUs = syntheticProfileClock;
    prof.terrainUs = 999u;
    prof.fadeUs = 888u;
    prof.workerBands[0] = 7u;
    prof.workerBands[1] = 5u;
    drawSpace(spaceSim, directCam, space, profFrame.data(), {}, nullptr, SpaceBakeMode::incremental, &prof);
    assert(prof.mode == scene::RenderProfile::Mode::space);
    assert(prof.terrainUs == 0u && prof.fadeUs == 0u);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount) && prof.workerBands[1] == 0u);
    drawSpace(spaceSim, directCam, space, profFrame.data(), {}, nullptr, SpaceBakeMode::incremental, &prof);
    assert(prof.workerBands[0] == static_cast<std::uint32_t>(scene::bandCount) && prof.workerBands[1] == 0u);
}
}

int main()
{
    checkFpsMeter();
    checkHudAndSavePolicy();
    checkSlowFrameInput();
    checkSouthernHorizon();
    checkPoleCrossing();
    Survey game(0x80);
    Survey duplicate(0,0x46a4d9u), alternate(0,42);
    const unsigned gameGlacier=requireWorldById(game,curatedGlacierId);
    const unsigned dupGlacier=requireWorldById(duplicate,curatedGlacierId);
    const unsigned altGlacier=requireWorldById(alternate,curatedGlacierId);
    const unsigned gameRinged=requireWorldById(game,curatedRingedId);
    const unsigned altRinged=requireWorldById(alternate,curatedRingedId);
    assert(magnitude(game.world(gameGlacier).center-duplicate.world(dupGlacier).center)<0.001f);
    assert(magnitude(game.world(gameGlacier).center-alternate.world(altGlacier).center)>1);
    assert(game.world(gameRinged).seed!=alternate.world(altRinged).seed);
    assert(magnitude(game.world(0).site-duplicate.world(0).site)<0.001f);
    assert(game.discoveries()==0);

    auto space=std::make_unique<SpaceMaps>();
    auto view=std::make_unique<View>(*space);
    std::vector<std::uint16_t> frame(width*height), depth(width*height);
    checkArchetypeDecoupling(*space,*view,frame,depth);
    checkSectorUniverse(*space,*view,frame,depth);
    checkSpaceMapsLruAndIncremental(frame);
    checkUniverseV3Persistence(*view,frame,depth);
    checkPlanetaryRotationAndOrbits(*space,*view,frame,depth);
    checkRingedGasGiants(*space,*view,frame,depth);
    checkOrbitingMoons(*space,*view,frame,depth);
    checkComets(*space,*view,frame,depth);
    checkAsteroidBelts(*space,*view,frame,depth);
    checkRenderBoundaries(*space,*view,frame,depth);
    checkRealisticStars(*space,*view,frame,depth);
    checkRenderMathAndCulling(*view,frame,depth);
    checkWorldFixedTerrain(*space,*view,frame,depth);
    checkCommunities(*view,frame,depth);
    checkParallelParity(*space,*view);
    checkRenderProfilingAndParity(*space,*view);
    view->draw(game,frame.data(),depth.data());
    const auto orbit=frame;
    const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
    const scene::Camera orbitCamera{game.position(),game.forward(),right,cross(game.forward(),right)};
    drawSpace(game,orbitCamera,*space,frame.data(),{},nullptr,SpaceBakeMode::full);
    const auto seededSky=frame;
    drawSpace(alternate,orbitCamera,*space,frame.data(),{},nullptr,SpaceBakeMode::full);
    assert(frame!=seededSky);
    drawSpace(game,orbitCamera,*space,frame.data(),{},nullptr,SpaceBakeMode::full);
    assert(frame==seededSky);
    const BodyId copperId=curatedCopperId;
    const BodyId glacierId=curatedGlacierId;
    const Vec firstBodySite=game.world(requireWorldById(game,copperId)).site;
    const Vec secondBodySite=game.world(requireWorldById(game,glacierId)).site;
    land(game,copperId,firstBodySite);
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
    // Explicitly pilot to the dust cloud and out toward the second world (tracking its live orbital position).
    flyToward(game,game.dust(),1800,130);
    assert(game.inCloud());
    view->draw(game,frame.data(),depth.data());
    assert(frame!=orbit);
    for (int i=0;i<2400;++i) {
        const int gi=findWorldById(game,glacierId);
        assert(gi>=0);
        const unsigned gu=static_cast<unsigned>(gi);
        const SectorPos entry=worldSite(game,gu)+up*160.0f;
        if (magnitude(entry-game.position())<=22.0f) break;
        game.step(tick,toward(game,entry,true));
    }
    const SectorCoord glacierSec{1,0,1};
    const SectorCoord originSec{0,0,0};
    assert(game.world().id==glacierId);
    assert(game.world().homeSector==glacierSec);
    assert(!game.inCloud());
    land(game,glacierId,secondBodySite);
    observe(game,*view,frame,depth);
    takeOff(game);
    // No habitat lock on a different patch of the same globe.
    const unsigned glacierSlot=game.planet();
    const Vec secondRelBody=game.world(glacierSlot).site;
    Vec otherBody=secondRelBody;
    float lowest=3;
    for (int i=0;i<72;++i) {
        const float angle=i*0.0872665f;
        const Vec direction=unit(secondRelBody+Vec{100*std::cos(angle),0,100*std::sin(angle)});
        const Vec candidate=game.surfaceRel(direction,glacierSlot);
        bool nearAny=false;
        for (unsigned c=0;c<game.communityCount(glacierSlot);++c) {
            if (magnitude(candidate-game.community(glacierSlot,c).site)<50.0f) {
                nearAny=true;
                break;
            }
        }
        if (nearAny) continue;
        const auto slope=game.landingGrade(direction,glacierSlot);
        if (slope < lowest) {
            lowest=slope;
            otherBody=candidate;
        }
    }
    assert(lowest < 0.45f);
    assert(magnitude(otherBody-secondRelBody)>70);
    land(game,glacierId,otherBody);
    assert(!game.nearHabitat());
    assert(game.discoveries()==0x3f);
    Survey resumed(game.discoveries());
    auto pose=game.pose();
    assert(resumed.restore(pose));
    assert(resumed.world().id==glacierId && resumed.world().homeSector==glacierSec && resumed.mode()==Mode::walking);
    assert(magnitude(resumed.worldToBody(resumed.position()-resumed.world().center,resumed.planet()) -
                     game.worldToBody(game.position()-game.world().center,game.planet()))<0.001f &&
           resumed.records()==7);
    assert(dot(resumed.worldToBody(resumed.forward(),resumed.planet()),
               game.worldToBody(game.forward(),game.planet()))>0.9999f);
    auto badId=pose;
    badId.worldId=0xdeadbeefull;
    assert(!resumed.restore(badId));
    auto badSlot=pose;
    badSlot.worldId=0ull;
    badSlot.world=resumed.activeWorldCount();
    assert(!resumed.restore(badSlot));

    // Cross-sector restore back to Copper Canyon (previous terrain placed the habitat at the reference radius).
    const Survey originRef;
    const auto& start=originRef.world(0);
    const Vec legacyOff=start.habitatNormal*(start.radius+1.5f);
    assert(resumed.restore({{0,0,0},copperId,legacyOff,{0,0,1},0}));
    assert(resumed.world().id==copperId && resumed.sector()==originSec);
    assert(std::abs(resumed.altitude()-eyeHeight)<0.01f);
    assert(magnitude(unit(resumed.position()-start.center)-start.habitatNormal)<0.0001f);
    assert(!resumed.restore({{0,0,0},copperId,legacyOff+start.habitatNormal*120,{0,0,1},0}));
    const Vec verticalOff=resumed.surfaceRel({1,0,0},resumed.planet())+Vec{1,0,0}*eyeHeight;
    assert(!resumed.restore({{0,0,0},copperId,verticalOff,{1,0,0},0}));
    assert(!resumed.restore({{0,0,0},copperId,{std::numeric_limits<float>::quiet_NaN(),0,0},{0,0,1},0}));

    // A shallow climb across a canyon wall can still close on the ground.
    Survey cliff;
    const Vec normal=unit(cliff.world().site+Vec{-75,0,-75});
    const Vec bearing{0.9238795f,0,0.3826834f};
    const Vec heading=unit(bearing-normal*dot(bearing,normal));
    assert(cliff.restore(makePose(cliff,0,cliff.surface(normal,0)+normal*eyeHeight,heading)));
    for (int i=0;i<22;++i) {
        const float pitch=std::asin(std::clamp(dot(cliff.forward(),cliff.up()),-1.0f,1.0f));
        const float target=cliff.mode()==Mode::walking ? 0.66f : 0.34f;
        cliff.step(0.075f,{true,0,std::clamp((target-pitch)*7,-1.0f,1.0f)});
        assert(cliff.altitude()>=eyeHeight-0.01f);
    }
    assert(cliff.mode()==Mode::flying);

    // #71 regression checks: celestial_traits completeness, clearance() deep-space fast path & continuity,
    // integer HUD formatting, and StoneCache/CommunityCache + BandQueue telemetry parity across A1/A2/A3.
    {
        // 1. celestial_traits completeness across every enum value.
        for (WorldKind wk : {WorldKind::canyonRocky, WorldKind::geothermalIce, WorldKind::gasGiant}) {
            const auto& wt = worldTraits(wk);
            assert(wt.habitatLabel != nullptr && wt.habitatLabel[0] != '\0');
            assert(wt.behaviorLabel != nullptr && wt.behaviorLabel[0] != '\0');
            assert(wt.landable == isLandableWorld(wk));
            assert(wt.orbitAtmosphereScale > 1.0f);
        }
        for (StarKind sk : {StarKind::yellowG, StarKind::redM}) {
            const auto& st = starTraits(sk);
            assert(st.hudHint != nullptr && st.hudHint[0] != '\0');
            assert(st.spaceTilt > 0.0f && st.analyticTemp > 0.0f && st.analyticTemp <= 1.0f);
        }
        for (MoonKind mk : {MoonKind::basaltic, MoonKind::icy}) {
            const auto& mt = moonTraits(mk);
            assert(mt.hudHint != nullptr && mt.hudHint[0] != '\0');
            assert(mt.craterDepthMacro > 0.0f && mt.craterRimMacro > 0.0f);
        }

        // 2. Survey::clearance() exactness <= 320m, monotonic C0 ramp [320, 400]m, and fast path >= 400m.
        Survey clr;
        clr.ensureTerrain(0);
        const auto& w0 = clr.world(0);
        const Vec dirWorld = unit({0.4f, 0.7f, -0.55f});
        float prev = -1e9f;
        for (float rClr = 10.0f; rClr <= 500.0f; rClr += 5.0f) {
            const SectorPos p = w0.center + dirWorld * (w0.radius + rClr);
            const Vec actualOffset = p - w0.center;
            const float actualRadius = magnitude(actualOffset);
            const float actualRClr = actualRadius - w0.radius;
            const Vec normalWorld = actualOffset * (1.0f / actualRadius);
            const float actualElev = clr.terrain(clr.worldToBody(normalWorld, 0), 0).elevation;
            const float got = clr.clearance(p, 0);
            assert(got > prev);
            prev = got;
            if (actualRClr <= 320.0f) {
                assert(std::abs(got - (actualRClr - actualElev)) < 1e-4f);
            } else if (actualRClr >= 400.0f) {
                assert(std::abs(got - actualRClr) < 1e-4f);
            } else {
                const float w = (400.0f - actualRClr) * (1.0f / 80.0f);
                assert(std::abs(got - (actualRClr - actualElev * w)) < 1e-4f);
            }
        }

        // 3. Integer HUD formatting checks (space km tenths, space meters, atmospheric ALT).
        {
            Survey hudSim;
            hudSim.ensureTerrain(0);
            const auto& hw = hudSim.world(0);
            const Vec polar{0.0f, 1.0f, 0.0f};
            hudSim.teleport(hw.center + polar * (hw.radius + 12560.0f), polar * (-1.0f));
            const HudText hKm = describeHud(hudSim);
            assert(std::string(hKm.detail).find("12.6 km / 0 m/s") != std::string::npos);
            hudSim.teleport(hw.center + polar * (hw.radius + 450.0f), polar * (-1.0f));
            const HudText hM = describeHud(hudSim);
            assert(std::string(hM.detail).find("450 m / 0 m/s") != std::string::npos);
            hudSim.teleport(hudSim.surface(polar, 0) + polar * 45.0f, {1.0f, 0.0f, 0.0f});
            const HudText hAtmo = describeHud(hudSim);
            assert(std::string(hAtmo.detail).find("ALT 45  SPD 0") != std::string::npos);
        }

        // 4. Cached stones & CommunityCache bit-exact parity vs uncached drawDirect + BandQueue telemetry.
        {
            auto testSpace = std::make_unique<SpaceMaps>();
            auto testView = std::make_unique<View>(*testSpace);
            std::vector<std::uint16_t> directFb(width * height);
            std::vector<std::uint16_t> bandedFb(width * height);
            std::vector<std::uint16_t> directDepth(width * height);
            std::vector<std::uint16_t> bandedDepth(width * height);

            auto verifySurfaceParity = [&](const Survey& s, bool expectComm) {
                scene::RenderProfile prof{};
                // Draw twice so second draw hits StoneCache + CommunityCache, and compare both against drawDirect.
                for (int pass = 0; pass < 2; ++pass) {
                    testView->draw(s, bandedFb.data(), bandedDepth.data(), false, &prof);
                    assert(!testView->lastBandOverflowed());
                    assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
                    assert(prof.bandTris > 0u && prof.bandPreparedGouraud > 0u);
                    assert(prof.bandPreparedGouraud < scene::BandQueue::maxPreparedGouraud);
                    assert(prof.bandGouraudFallbacks <= 16u);
                    if (expectComm) assert(prof.bandCommTris > 0u);
                    assert(prof.bandTris <= scene::BandQueue::maxTris + scene::BandQueue::maxPreparedGouraud);
                    assert(prof.bandCommTris <= scene::BandQueue::maxCommTris);
                    testView->drawDirect(s, directFb.data(), directDepth.data());
                    assert(bandedFb == directFb);
                }
            };

            // A1: Copper Canyon low flight (25 m)
            Survey lowFlight;
            const unsigned lci = requireWorldById(lowFlight, curatedCopperId);
            lowFlight.ensureTerrain(lci);
            const Vec lSiteW = lowFlight.bodyToWorld(lowFlight.world(lci).site, lci);
            const Vec ln = unit(lSiteW);
            const Vec lf = unit(cross(ln, {0, 0, 1}), {1, 0, 0});
            const Vec lnBack = unit(lSiteW + lf * (-25.0f));
            lowFlight.teleport(lowFlight.surface(lnBack, lci) + lnBack * 25.0f, unit(lf - ln * 0.25f));
            verifySurfaceParity(lowFlight, false);

            // A2: Copper Canyon walking near primary habitat community
            Survey copper;
            const unsigned ci = requireWorldById(copper, curatedCopperId);
            copper.ensureTerrain(ci);
            const Vec cSiteW = copper.bodyToWorld(copper.world(ci).site, ci);
            const Vec cn = unit(cSiteW);
            const Vec cf = unit(cross(cn, {0, 0, 1}), {1, 0, 0});
            const Vec cnBack = unit(cSiteW + cf * (-12.0f));
            assert(copper.restore(makePose(copper, ci, copper.surface(cnBack, ci) + cnBack * eyeHeight, cf)));
            verifySurfaceParity(copper, true);
            // Step clock forward to verify animated fauna/fronds stay bit-exact with cached static placements.
            copper.step(0.4f, {false, 0.25f, 0.0f});
            verifySurfaceParity(copper, true);

            // A3: Glacier Basin walking near vent community (tests WorldSig invalidation across worlds)
            Survey glacier;
            const unsigned gi = requireWorldById(glacier, curatedGlacierId);
            glacier.ensureTerrain(gi);
            const Vec gSiteW = glacier.bodyToWorld(glacier.world(gi).site, gi);
            const Vec gn = unit(gSiteW);
            const Vec gf = unit(cross(gn, {0, 0, 1}), {1, 0, 0});
            const Vec gnBack = unit(gSiteW + gf * (-12.0f));
            assert(glacier.restore(makePose(glacier, gi, glacier.surface(gnBack, gi) + gnBack * eyeHeight, gf)));
            verifySurfaceParity(glacier, true);

            // Switch back to Copper Canyon to confirm cache invalidates cleanly in reverse too.
            verifySurfaceParity(copper, true);

            // 5. High-clock (31466.5 s > 4096 s) communityPhase continuity + cold/warm parallel front-end parity
            //    (serial == 2-thread dual-core == reverse-order == View::drawDirect) on landed (-1,0,1) & A1-A3.
            {
                auto makeThreadedExec = []() -> scene::ParallelExecutor {
                    return scene::ParallelExecutor{
                        [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                            std::atomic<int> next{0};
                            std::thread worker([&]() {
                                for (;;) {
                                    const int idx = next.fetch_add(1, std::memory_order_relaxed);
                                    if (idx >= count) break;
                                    fn(job, idx, 1);
                                }
                            });
                            for (;;) {
                                const int idx = next.fetch_add(1, std::memory_order_relaxed);
                                if (idx >= count) break;
                                fn(job, idx, 0);
                            }
                            worker.join();
                        },
                        nullptr
                    };
                };
                auto makeReverseExec = []() -> scene::ParallelExecutor {
                    return scene::ParallelExecutor{
                        [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                            for (int idx = count - 1; idx >= 0; --idx) fn(job, idx, idx & 1);
                        },
                        nullptr
                    };
                };

                // Verify communityPhase step continuity across the former 4096 s boundary and at 31466.5 s.
                for (double baseClk : {4095.95, 31466.5}) {
                    UniverseSave sv{};
                    sv.universeSeed = defaultUniverseSeed;
                    sv.genVersion = currentGenVersion;
                    sv.clockSeconds = baseClk;
                    Survey sA, sB;
                    assert(sA.loadSave(sv));
                    sv.clockSeconds = baseClk + 0.1;
                    assert(sB.loadSave(sv));
                    const unsigned wIdx = requireWorldById(sA, curatedCopperId);
                    sA.ensureTerrain(wIdx);
                    sB.ensureTerrain(wIdx);
                    const float period = sA.community(wIdx, 0).traits.cyclePeriod;
                    float du = sB.communityPhase(wIdx, 0) - sA.communityPhase(wIdx, 0);
                    if (du < 0.0f) du += 1.0f;
                    assert(std::abs(du - (0.1f / period)) < 1e-4f);
                }

                // Exact hardware telemetry sector (-1,0,1) Cinder-2D I at clk=31466.5 s.
                const SectorCoord hwSec{-1, 0, 1};
                const SectorData hwSd = generateSector(defaultUniverseSeed, currentGenVersion, hwSec);
                assert(hwSd.hasSystem && hwSd.worldCount > 0u);
                UniverseSave hwSave{};
                hwSave.universeSeed = defaultUniverseSeed;
                hwSave.genVersion = currentGenVersion;
                hwSave.hasLanding = true;
                hwSave.clockSeconds = 31466.5;
                hwSave.landing.sector = hwSec;
                hwSave.landing.worldId = hwSd.worlds[0].id;
                const Vec hn = unit(hwSd.worlds[0].habitatNormal);
                const Vec he = unit(cross(hn, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
                const Vec hno = cross(he, hn);
                const Vec hSiteN = unit(hn * hwSd.worlds[0].radius - he * 18.0f);
                hwSave.landing.normal = hSiteN;
                hwSave.landing.forward = unit(he - hSiteN * dot(he, hSiteN), hno);
                Survey hwIce;
                assert(hwIce.loadSave(hwSave));

                std::vector<std::uint16_t> parallelFb(width * height);
                std::vector<std::uint16_t> reverseFb(width * height);
                const Survey* parityScenes[]{&hwIce, &lowFlight, &copper, &glacier};
                for (const Survey* sc : parityScenes) {
                    // Fresh Views guarantee cold TerrainCache parallel buildPatch + warm cache second pass.
                    auto serView = std::make_unique<View>(*testSpace);
                    auto parView = std::make_unique<View>(*testSpace, makeThreadedExec());
                    auto revView = std::make_unique<View>(*testSpace, makeReverseExec());
                    for (int pass = 0; pass < 2; ++pass) {
                        scene::RenderProfile pPar{};
                        serView->draw(*sc, bandedFb.data(), bandedDepth.data(), false);
                        parView->draw(*sc, parallelFb.data(), bandedDepth.data(), false, &pPar);
                        revView->draw(*sc, reverseFb.data(), bandedDepth.data(), false);
                        serView->drawDirect(*sc, directFb.data(), directDepth.data());
                        assert(!serView->lastBandOverflowed() && !parView->lastBandOverflowed());
                        assert(pPar.mode == scene::RenderProfile::Mode::atmospheric);
                        assert(pPar.bandTris > 0u && pPar.bandPreparedGouraud > 0u && pPar.bandNodes > 0u);
                        if (sc == &hwIce) assert(pPar.bandMists > 0u && pPar.bandMists <= 36u);
                        assert(bandedFb == directFb);
                        assert(parallelFb == directFb);
                        assert(reverseFb == directFb);
                    }
                }

                // Verify SpaceMaps::reset() and shared Layer 3 BenchmarkRunner across all 14 canonical scenes.
                {
                    assert(BenchmarkRunner::sceneCount() == 14u);
                    assert(BenchmarkRunner::findSceneById("S1-SPACE") == 0);
                    assert(BenchmarkRunner::findSceneById("S4-BAKE") == 3);
                    assert(BenchmarkRunner::findSceneById("T1-CLOUD") == 4);
                    assert(BenchmarkRunner::findSceneById("A-WALK") == 8);
                    assert(BenchmarkRunner::findSceneById("A-LOD") == 9);
                    assert(BenchmarkRunner::findSceneById("S5-COMET") == 10);
                    assert(BenchmarkRunner::findSceneById("S6-BELT") == 11);
                    assert(BenchmarkRunner::findSceneById("S7-EMIT") == 12);
                    assert(BenchmarkRunner::findSceneById("S8-REMNANT") == 13);
                    assert(BenchmarkRunner::findSceneById("UNKNOWN") == -1);
                    assert(BenchmarkRunner::findSceneById(nullptr) == -1);

                    auto benchSpace = std::make_unique<SpaceMaps>();
                    auto benchView = std::make_unique<View>(*benchSpace);
                    Survey benchGame;
                    BenchmarkRunner runner;

                    // 1. Verify SpaceMaps::reset() clears LRU slots, ring LUT keys, dust state, and counters.
                    runner.beginScene(1u, benchGame, benchSpace.get()); // S2-RING
                    runner.stepFrame(benchGame);
                    benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                    assert(benchSpace->lruClock > 0u);
                    benchSpace->reset();
                    assert(benchSpace->lruClock == 0u && !benchSpace->dustValid &&
                           benchSpace->dustBakedSlices == 0 && benchSpace->worldBakeRowsTotal == 0u &&
                           benchSpace->starBakeRowsTotal == 0u && benchSpace->moonBakeRowsTotal == 0u);
                    for (const auto& ws : benchSpace->worldSlots) assert(!ws.key.valid && ws.bakedRows == 0);
                    for (const auto& rl : benchSpace->ringLuts) assert(!rl.key.valid);

                    // 2. Verify S4-BAKE cold-resets SpaceMaps and performs real incremental baking.
                    runner.beginScene(3u, benchGame, benchSpace.get());
                    assert(runner.currentSpec().resetSpaceMaps && !runner.inWarmup() && runner.inMeasure());
                    for (unsigned f = 0; f < 12u; ++f) {
                        runner.stepFrame(benchGame);
                        scene::RenderProfile prof{};
                        benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                        assert(prof.mode == scene::RenderProfile::Mode::space);
                        assert(!benchView->lastBandOverflowed());
                        runner.advanceFrame();
                    }
                    assert(benchSpace->worldBakeRowsTotal > 0u);

                    // 3. Verify T1-CLOUD warms Copper Canyon before diving across 120 m cloud seam and
                    //    traverses space -> cloudOpaque -> atmospheric -> back to space (> 141 m) without world/star bake leakage.
                    runner.beginScene(4u, benchGame, benchSpace.get());
                    assert(runner.inWarmup());
                    unsigned t1Space = 0u, t1Atmo = 0u, t1Cloud = 0u;
                    bool t1EnteredAtmo = false, t1ExitedBackToSpace = false;
                    std::uint32_t t1WorldBakeStart = 0u, t1StarBakeStart = 0u;
                    bool t1MeasureSnap = false;
                    while (!runner.sceneComplete()) {
                        if (!t1MeasureSnap && runner.inMeasure()) {
                            t1WorldBakeStart = benchSpace->worldBakeRowsTotal;
                            t1StarBakeStart = benchSpace->starBakeRowsTotal;
                            t1MeasureSnap = true;
                        }
                        runner.stepFrame(benchGame);
                        const float alt = benchGame.altitude();
                        const bool sampleDraw = runner.inWarmup() ||
                                                (runner.measureFrameIndex() % 3u == 0u) ||
                                                (alt >= 115.0f && alt <= 125.0f) ||
                                                (runner.measureFrameIndex() + 1u == runner.currentSpec().measureFrames);
                        if (sampleDraw) {
                            scene::RenderProfile prof{};
                            benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                            assert(!benchView->lastBandOverflowed());
                            if (runner.inMeasure()) {
                                if (prof.mode == scene::RenderProfile::Mode::space) {
                                    ++t1Space;
                                    if (t1EnteredAtmo && alt > 141.0f) t1ExitedBackToSpace = true;
                                } else if (prof.mode == scene::RenderProfile::Mode::atmospheric) {
                                    ++t1Atmo;
                                    t1EnteredAtmo = true;
                                } else if (prof.mode == scene::RenderProfile::Mode::cloudOpaque) {
                                    ++t1Cloud;
                                }
                            }
                        }
                        runner.advanceFrame();
                    }
                    assert(t1MeasureSnap);
                    assert(benchSpace->worldBakeRowsTotal == t1WorldBakeStart);
                    assert(benchSpace->starBakeRowsTotal == t1StarBakeStart);
                    assert(t1Space > 0u && t1Atmo > 0u && t1Cloud > 0u && t1ExitedBackToSpace);

                    // 4. Verify S3-BACKLIT warmup finishes Amber Sun star baking before measure starts.
                    runner.beginScene(2u, benchGame, benchSpace.get());
                    while (runner.inWarmup()) {
                        runner.stepFrame(benchGame);
                        benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                        runner.advanceFrame();
                    }
                    const std::uint32_t s3StarBefore = benchSpace->starBakeRowsTotal;
                    const std::uint32_t s3WorldBefore = benchSpace->worldBakeRowsTotal;
                    for (unsigned f = 0; f < 10u && !runner.sceneComplete(); ++f) {
                        runner.stepFrame(benchGame);
                        benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                        runner.advanceFrame();
                    }
                    assert(benchSpace->starBakeRowsTotal == s3StarBefore);
                    assert(benchSpace->worldBakeRowsTotal == s3WorldBefore);

                    // 5. Verify A-WALK stays in Mode::walking on Copper Canyon and travels >= 25 m.
                    runner.beginScene(8u, benchGame, benchSpace.get());
                    const Vec walkStart = benchGame.worldToBody(
                        benchGame.position() - benchGame.world().center, benchGame.planet());
                    float walkPathM = 0.0f;
                    Vec walkPrev = walkStart;
                    while (!runner.sceneComplete()) {
                        runner.stepFrame(benchGame);
                        assert(benchGame.mode() == Mode::walking);
                        const Vec cur = benchGame.worldToBody(
                            benchGame.position() - benchGame.world().center, benchGame.planet());
                        walkPathM += magnitude(cur - walkPrev);
                        walkPrev = cur;
                        runner.advanceFrame();
                    }
                    assert(walkPathM >= 25.0f);

                    // 6. Verify A-LOD spans 29 m stone fade and 125 m -> 55 m vent-mist LOD tiers with active mist.
                    runner.beginScene(9u, benchGame, benchSpace.get());
                    float lodMinAlt = 1e6f, lodMaxAlt = -1e6f;
                    float lodMinComm = 1e6f, lodMaxComm = 0.0f;
                    std::uint16_t lodPeakMists = 0u;
                    while (!runner.sceneComplete()) {
                        runner.stepFrame(benchGame);
                        if (runner.inMeasure()) {
                            const float alt = benchGame.altitude();
                            lodMinAlt = std::min(lodMinAlt, alt);
                            lodMaxAlt = std::max(lodMaxAlt, alt);
                            const unsigned wi = benchGame.planet();
                            const unsigned ci = benchGame.nearestCommunity();
                            const SectorPos site = benchGame.world(wi).center +
                                benchGame.bodyToWorld(benchGame.community(wi, ci).site, wi);
                            const float cd = magnitude(site - benchGame.position());
                            lodMinComm = std::min(lodMinComm, cd);
                            lodMaxComm = std::max(lodMaxComm, cd);
                            if (runner.measureFrameIndex() % 15u == 0u ||
                                runner.measureFrameIndex() + 1u == runner.currentSpec().measureFrames) {
                                scene::RenderProfile prof{};
                                benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                assert(!benchView->lastBandOverflowed());
                                lodPeakMists = std::max(lodPeakMists, prof.bandMists);
                            }
                        }
                        runner.advanceFrame();
                    }
                    assert(lodMinAlt < 25.0f && lodMaxAlt > 65.0f);
                    assert(lodMaxComm > 125.0f && lodMinComm < 55.0f);
                    assert(lodPeakMists >= 10u);

                    // 7. Verify all 11 scenes initialize cleanly, format compact HUD, and match draw == drawDirect
                    //    from identical pre-frame SpaceMaps state without perturbing incremental baking.
                    auto paritySpace = std::make_unique<SpaceMaps>();
                    auto parityView = std::make_unique<View>(*paritySpace);
                    char hudTop[40]{};
                    char hudBot[92]{};
                    for (unsigned si = 0u; si < BenchmarkRunner::sceneCount(); ++si) {
                        runner.beginScene(si, benchGame, benchSpace.get());
                        const auto& sp = runner.currentSpec();
                        assert(BenchmarkRunner::findSceneById(sp.id) == static_cast<int>(si));
                        if (sp.warmupFrames > 0u) {
                            runner.formatHud(hudTop, sizeof(hudTop), hudBot, sizeof(hudBot), 1u, 30.0, 24.5);
                            assert(std::string(hudTop).find(sp.id) != std::string::npos);
                            assert(std::string(hudBot).find("WARM") != std::string::npos);
                            assert(std::strlen(hudBot) <= 36u);
                        }
                        if (si == 7u) { // A3-ICEMIST telemetry clock & world kind
                            assert(benchGame.clock() >= 31466.5);
                            assert(benchGame.mode() == Mode::walking);
                            assert(benchGame.world().kind == WorldKind::geothermalIce);
                        }
                        runner.stepFrame(benchGame);
                        *paritySpace = *benchSpace;
                        scene::RenderProfile prof{};
                        benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                        parityView->drawDirect(benchGame, directFb.data(), directDepth.data());
                        assert(!benchView->lastBandOverflowed());
                        assert(bandedFb == directFb);
                        runner.advanceFrame();
                        while (runner.inWarmup()) {
                            runner.stepFrame(benchGame);
                            runner.advanceFrame();
                        }
                        runner.formatHud(hudTop, sizeof(hudTop), hudBot, sizeof(hudBot), 2u, 31.2, 22.1);
                        assert(std::string(hudTop).find("C2") != std::string::npos);
                        assert(std::string(hudBot).find("31.2fps") != std::string::npos);
                        assert(std::string(hudBot).find("22.1ms") != std::string::npos);
                        assert(std::strlen(hudBot) <= 28u);
                    }

                    // 7b. Verify S5-COMET frames Opal Comet at perihelion and flies smoothly into its coma in space mode.
                    {
                        runner.beginScene(10u, benchGame, benchSpace.get());
                        assert(benchGame.activeCometCount() >= 1u);
                        const BodyId opalId = makeBodyId({0, 0, 0}, 48u);
                        unsigned opalIdx = benchGame.activeCometCount();
                        for (unsigned i = 0; i < benchGame.activeCometCount(); ++i) {
                            if (benchGame.comet(i).id == opalId) { opalIdx = i; break; }
                        }
                        assert(opalIdx < benchGame.activeCometCount());
                        float minExcl = 1e6f, maxExcl = 0.0f;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                const float ec = benchGame.cometExclusionClearance(benchGame.position(), opalIdx);
                                minExcl = std::min(minExcl, ec);
                                maxExcl = std::max(maxExcl, ec);
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 0u || mf == 60u || mf + 1u == runner.currentSpec().measureFrames) {
                                    scene::RenderProfile prof{};
                                    benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                    assert(prof.mode == scene::RenderProfile::Mode::space);
                                    assert(!benchView->lastBandOverflowed());
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(maxExcl > 140.0f && minExcl < 95.0f && minExcl >= -0.05f);
                    }

                    // 7c. Verify S6-BELT flies inside Pyxis-9A Belt in space mode with sunlit fragments & specks.
                    {
                        runner.beginScene(11u, benchGame, benchSpace.get());
                        assert(benchGame.activeBeltCount() >= 1u && benchGame.inBelt());
                        unsigned peakFrags = 0u, peakSpecks = 0u;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                assert(benchGame.inBelt());
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 0u || mf == 60u || mf + 1u == runner.currentSpec().measureFrames) {
                                    scene::RenderProfile prof{};
                                    benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                    assert(prof.mode == scene::RenderProfile::Mode::space);
                                    assert(!benchView->lastBandOverflowed());
                                    const auto& job =
                                        *reinterpret_cast<const space_detail::SpaceJob*>(benchSpace->jobScratch.bytes);
                                    peakFrags = std::max(peakFrags, job.beltFragmentCount);
                                    peakSpecks = std::max(peakSpecks, job.beltSpeckCount);
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(peakFrags >= 12u && peakSpecks >= 12u);
                    }

                    // 7d. Verify S7-EMIT cold-bakes an emission nebula on approach, renders edge star
                    //     landmarks, and flies into the layered filament core in space mode.
                    {
                        runner.beginScene(12u, benchGame, benchSpace.get());
                        assert(runner.currentSpec().resetSpaceMaps && !runner.inWarmup() && runner.inMeasure());
                        assert(benchGame.hasDust() && benchGame.dustKind() == NebulaKind::emissionFilament);
                        assert(!benchSpace->dustValid && benchSpace->dustBakeSlicesTotal == 0u);
                        bool enteredEmitCloud = false;
                        int peakEdgeStars = 0;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (benchGame.inCloud()) enteredEmitCloud = true;
                            const unsigned mf = runner.measureFrameIndex();
                            if (mf < 10u || mf == 60u || mf + 1u == runner.currentSpec().measureFrames) {
                                scene::RenderProfile prof{};
                                benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                assert(prof.mode == scene::RenderProfile::Mode::space);
                                assert(!benchView->lastBandOverflowed());
                                const auto& job =
                                    *reinterpret_cast<const space_detail::SpaceJob*>(benchSpace->jobScratch.bytes);
                                peakEdgeStars = std::max(peakEdgeStars, job.nebulaEdgeStarCount);
                            }
                            runner.advanceFrame();
                        }
                        assert(benchSpace->dustReadyFor(benchGame.dustSeed(), NebulaKind::emissionFilament));
                        assert(benchSpace->dustBakeSlicesTotal == static_cast<std::uint32_t>(SpaceMaps::dustSize));
                        assert(enteredEmitCloud && peakEdgeStars >= 2);
                    }

                    // 7e. Verify S8-REMNANT cold-bakes a thin-shell supernova remnant on approach and
                    //     crosses the shock shell into the hollow interior cavity.
                    {
                        runner.beginScene(13u, benchGame, benchSpace.get());
                        assert(runner.currentSpec().resetSpaceMaps && !runner.inWarmup() && runner.inMeasure());
                        assert(benchGame.hasDust() && benchGame.dustKind() == NebulaKind::thinShellRemnant);
                        assert(!benchSpace->dustValid && benchSpace->dustBakeSlicesTotal == 0u);
                        bool enteredRemnant = false;
                        float minDistRatio = 10.0f;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (benchGame.inCloud()) enteredRemnant = true;
                            minDistRatio = std::min(minDistRatio,
                                magnitude(benchGame.position() - benchGame.dust()) / benchGame.nebulaRadius());
                            const unsigned mf = runner.measureFrameIndex();
                            if (mf < 10u || mf == 60u || mf + 1u == runner.currentSpec().measureFrames) {
                                scene::RenderProfile prof{};
                                benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                assert(prof.mode == scene::RenderProfile::Mode::space);
                                assert(!benchView->lastBandOverflowed());
                            }
                            runner.advanceFrame();
                        }
                        assert(benchSpace->dustReadyFor(benchGame.dustSeed(), NebulaKind::thinShellRemnant));
                        assert(benchSpace->dustBakeSlicesTotal == static_cast<std::uint32_t>(SpaceMaps::dustSize));
                        assert(enteredRemnant && minDistRatio < 0.75f);
                    }

                    // 8. Verify opaque nearer-planet occlusion in renderStarImpl skips occluded star tiles
                    //    while producing bit-exact output after the nearer planet overwrites them (Native,
                    //    Swapped, strip-banded, full-box early-out, <48x48 small-box, and 2-planet narrow gap).
                    {
                        runner.beginScene(2u, benchGame, benchSpace.get()); // S3-BACKLIT
                        while (runner.inWarmup()) {
                            runner.stepFrame(benchGame);
                            benchView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                            runner.advanceFrame();
                        }
                        for (unsigned f = 0; f < 42u; ++f) {
                            runner.stepFrame(benchGame);
                            runner.advanceFrame();
                        }
                        const Vec f = benchGame.forward();
                        const Vec r = unit(cross(benchGame.up(), f), {1, 0, 0});
                        const scene::Camera cam{benchGame.position(), f, r, cross(f, r)};
                        const auto sSetup = space_detail::prepareStar(cam, benchGame.star(0), benchGame.clock());
                        assert(sSetup.visible);
                        const float sRelSq = dot(benchGame.star(0).center - cam.position,
                                                 benchGame.star(0).center - cam.position);
                        space_detail::StarOccluders occ{};
                        space_detail::PlanetSetup pSetups[maxActiveWorlds]{};
                        for (unsigned wi = 0; wi < benchGame.activeWorldCount(); ++wi) {
                            const auto& w = benchGame.world(wi);
                            pSetups[wi] = space_detail::preparePlanet(cam, w, benchGame.starLight(wi));
                            const Vec wRel = w.center - cam.position;
                            if (pSetups[wi].visible && pSetups[wi].globe < -1.0f &&
                                dot(wRel, wRel) < sRelSq) {
                                occ.planets[occ.count++] = &pSetups[wi];
                            }
                        }
                        assert(occ.count >= 1u);
                        const SpaceMaps::StarSurface* starMap = nullptr;
                        for (const auto& sl : benchSpace->starSlots) {
                            if (sl.key.valid && sl.key.seed == benchGame.star(0).seed) {
                                starMap = &benchSpace->stars[static_cast<std::size_t>(&sl - benchSpace->starSlots.data())];
                                break;
                            }
                        }
                        assert(starMap != nullptr);
                        const space_detail::StarOccluders noOcc{};
                        std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                        std::fill(directFb.begin(), directFb.end(), 0u);
                        space_detail::renderStarNative(sSetup, starMap, noOcc, bandedFb.data(), 0, height, 0);
                        space_detail::renderStarNative(sSetup, starMap, occ, directFb.data(), 0, height, 0);
                        // Occlusion must actually skip shaded star pixels behind the nearer planet globe.
                        assert(bandedFb != directFb);
                        for (unsigned oi = 0; oi < occ.count; ++oi) {
                            space_detail::planetNative(*occ.planets[oi], nullptr, nullptr, bandedFb.data(), 0, height, 0);
                            space_detail::planetNative(*occ.planets[oi], nullptr, nullptr, directFb.data(), 0, height, 0);
                        }
                        assert(bandedFb == directFb);

                        // Strip-banded (16-row strips) occluded Native must also match unoccluded full-frame.
                        std::fill(directFb.begin(), directFb.end(), 0u);
                        for (int y0 = 0; y0 < height; y0 += scene::bandHeight) {
                            const int y1 = std::min(height, y0 + scene::bandHeight);
                            space_detail::renderStarNative(sSetup, starMap, occ, directFb.data(), y0, y1, 0);
                            for (unsigned oi = 0; oi < occ.count; ++oi) {
                                space_detail::planetNative(*occ.planets[oi], nullptr, nullptr, directFb.data(), y0, y1, 0);
                            }
                        }
                        assert(bandedFb == directFb);

                        std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                        std::fill(directFb.begin(), directFb.end(), 0u);
                        space_detail::renderStarSwapped(sSetup, starMap, noOcc, bandedFb.data(), 0, height, 0);
                        space_detail::renderStarSwapped(sSetup, starMap, occ, directFb.data(), 0, height, 0);
                        assert(bandedFb != directFb);
                        for (unsigned oi = 0; oi < occ.count; ++oi) {
                            space_detail::planetSwapped(*occ.planets[oi], nullptr, nullptr, bandedFb.data(), 0, height, 0);
                            space_detail::planetSwapped(*occ.planets[oi], nullptr, nullptr, directFb.data(), 0, height, 0);
                        }
                        assert(bandedFb == directFb);

                        // Synthetic edge cases: (a) full-box early-out, (b) <48x48 small-box per-pixel path,
                        // and (c) 2 side-by-side planets with a narrow gap straddling an 8x8 tile (must not skip gap).
                        const scene::Camera synthCam{SectorPos{{0, 0, 0}, {0, 0, 0}}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
                        auto checkSyntheticOcc = [&](float starDist, float starR, bool expectSmallBox, bool expectAllZeroBeforePlanet,
                                                     std::initializer_list<std::pair<Vec, float>> pList) {
                            Star synStar{};
                            synStar.center = SectorPos{{0, 0, 0}, {0.0f, 0.0f, starDist}};
                            synStar.radius = starR;
                            synStar.kind = StarKind::yellowG;
                            synStar.seed = 0x51a7u;
                            const auto synSetup = space_detail::prepareStar(synthCam, synStar, 10.0);
                            assert(synSetup.visible);
                            const bool isSmall = (synSetup.box.right - synSetup.box.left < 48) ||
                                                 (synSetup.box.bottom - synSetup.box.top < 48);
                            assert(isSmall == expectSmallBox);
                            space_detail::StarOccluders synOcc{};
                            space_detail::PlanetSetup synPlanets[maxActiveWorlds]{};
                            unsigned idx = 0u;
                            for (const auto& [pos, rad] : pList) {
                                World pw{};
                                pw.center = SectorPos{{0, 0, 0}, pos};
                                pw.radius = rad;
                                pw.kind = WorldKind::canyonRocky;
                                pw.seed = 0x7000u + idx;
                                pw.ringNormal = {0.0f, 1.0f, 0.0f};
                                pw.spinCos = 1.0f;
                                synPlanets[idx] = space_detail::preparePlanet(synthCam, pw, {0.0f, 0.0f, 1.0f});
                                assert(synPlanets[idx].visible && synPlanets[idx].globe < -1.0f);
                                synOcc.planets[synOcc.count++] = &synPlanets[idx++];
                            }
                            std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            space_detail::renderStarNative(synSetup, nullptr, noOcc, bandedFb.data(), 0, height, 0);
                            space_detail::renderStarNative(synSetup, nullptr, synOcc, directFb.data(), 0, height, 0);
                            assert(bandedFb != directFb);
                            if (expectAllZeroBeforePlanet) {
                                assert(std::all_of(directFb.begin(), directFb.end(), [](std::uint16_t px) { return px == 0u; }));
                            }
                            for (unsigned oi = 0; oi < synOcc.count; ++oi) {
                                space_detail::planetNative(*synOcc.planets[oi], nullptr, nullptr, bandedFb.data(), 0, height, 0);
                                space_detail::planetNative(*synOcc.planets[oi], nullptr, nullptr, directFb.data(), 0, height, 0);
                            }
                            assert(bandedFb == directFb);
                        };
                        checkSyntheticOcc(50000.0f, 3000.0f, false, true, {{{0.0f, 0.0f, 1200.0f}, 900.0f}});
                        checkSyntheticOcc(100000.0f, 1800.0f, true, false, {{{35.0f, 10.0f, 3000.0f}, 240.0f}});
                        checkSyntheticOcc(40000.0f, 6000.0f, false, false,
                                          {{{-405.0f, 0.0f, 2000.0f}, 395.0f}, {{405.0f, 0.0f, 2000.0f}, 395.0f}});
                    }

                    // 9. Verify A-WALK and A2-COMM stay on the parallel terrain front-end (never falling back
                    //    to 2-task fork2) and preserve bit-exact draw == drawDirect parity with zero overflows.
                    {
                        struct CountingExec {
                            scene::ParallelExecutor base;
                            std::vector<int> counts;
                            static void run(void* raw, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                                auto& self = *static_cast<CountingExec*>(raw);
                                self.counts.push_back(count);
                                self.base.run(self.base.ctx, count, fn, job);
                            }
                        };
                        CountingExec counter{makeThreadedExec(), {}};
                        const scene::ParallelExecutor countedExec{&CountingExec::run, &counter};
                        auto walkSpace = std::make_unique<SpaceMaps>();
                        auto walkView = std::make_unique<View>(*walkSpace, countedExec);
                        auto walkDirect = std::make_unique<View>(*walkSpace);
                        for (unsigned sceneIdx : {6u, 8u}) { // A2-COMM, A-WALK
                            runner.beginScene(sceneIdx, benchGame, walkSpace.get());
                            for (unsigned f = 0; f < 30u && !runner.sceneComplete(); ++f) {
                                runner.stepFrame(benchGame);
                                counter.counts.clear();
                                scene::RenderProfile prof{};
                                walkView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                assert(!walkView->lastBandOverflowed());
                                assert(prof.mode == scene::RenderProfile::Mode::atmospheric);
                                // First dispatch is the atmospheric front-end (1 + patchChunks > 2); fallback fork2 uses count == 2.
                                assert(counter.counts.size() >= 2u);
                                assert(counter.counts[0] > 2);
                                if (f == 0u || f == 10u || f == 20u || f == 29u) {
                                    walkDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                }
                                runner.advanceFrame();
                            }
                        }
                    }

                    // 10. Verify T1-CLOUD cloudOpaque (cloud == 128) actually prewarms TerrainCache in parallel
                    //     before the first post-cloud atmospheric frame without double-clearing or parity drift.
                    {
                        struct PrewarmCounter {
                            scene::ParallelExecutor base;
                            int firstCount = 0;
                            int lastCount = 0;
                            int dispatchCalls = 0;
                            static void run(void* raw, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                                auto& self = *static_cast<PrewarmCounter*>(raw);
                                if (self.dispatchCalls == 0) self.firstCount = count;
                                self.lastCount = count;
                                ++self.dispatchCalls;
                                self.base.run(self.base.ctx, count, fn, job);
                            }
                        };
                        PrewarmCounter prewarmCounter{makeThreadedExec(), 0, 0, 0};
                        const scene::ParallelExecutor countedExec{&PrewarmCounter::run, &prewarmCounter};
                        auto cloudSpace = std::make_unique<SpaceMaps>();
                        auto cloudView = std::make_unique<View>(*cloudSpace, countedExec);
                        auto cloudDirectSpace = std::make_unique<SpaceMaps>();
                        auto cloudDirectView = std::make_unique<View>(*cloudDirectSpace);
                        runner.beginScene(4u, benchGame, cloudSpace.get());
                        bool sawCloudPrewarm = false;
                        bool sawFirstAtmo = false;
                        while (!runner.sceneComplete() && !sawFirstAtmo) {
                            runner.stepFrame(benchGame);
                            const std::uint32_t clearsBefore = cloudView->terrainCacheClears();
                            prewarmCounter.dispatchCalls = 0;
                            prewarmCounter.firstCount = 0;
                            prewarmCounter.lastCount = 0;
                            scene::RenderProfile prof{};
                            cloudView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                            assert(!cloudView->lastBandOverflowed());
                            if (prof.mode == scene::RenderProfile::Mode::cloudOpaque) {
                                assert(clearsBefore == 0u);
                                assert(cloudView->terrainCacheClears() == 1u);
                                // Prewarm must dispatch multiple 4-patch chunks in parallel (>= 64 patches on T1-CLOUD).
                                assert(prewarmCounter.dispatchCalls == 1);
                                assert(prewarmCounter.lastCount >= 16);
                                sawCloudPrewarm = true;
                            } else if (sawCloudPrewarm && prof.mode == scene::RenderProfile::Mode::atmospheric) {
                                assert(cloudView->terrainCacheClears() == 1u);
                                // Keep the first post-cloud atmospheric frame within the 128-patch prewarm cap
                                // (<= 32 4-patch chunks + 1 Phase-1 job) so f043 avoids a cold-build spike.
                                assert(prewarmCounter.dispatchCalls == 2);
                                assert(prewarmCounter.firstCount <= 33);
                                assert(prof.bandTris <= 450u);
                                *cloudDirectSpace = *cloudSpace;
                                cloudDirectView->drawDirect(benchGame, directFb.data(), directDepth.data());
                                assert(bandedFb == directFb);
                                sawFirstAtmo = true;
                            }
                            runner.advanceFrame();
                        }
                        assert(sawCloudPrewarm && sawFirstAtmo);
                    }

                    // 11. Verify A-WALK overhead sun produces zero false full-screen sphereBounds boxes
                    //     and A3-ICEMIST on-screen incremental atmosphereSunBand keeps bit-exact parity.
                    {
                        auto sunSpace = std::make_unique<SpaceMaps>();
                        auto sunView = std::make_unique<View>(*sunSpace, makeThreadedExec());
                        auto sunDirect = std::make_unique<View>(*sunSpace);
                        // A-WALK: overhead sun must never produce a non-empty sunBox across all 180 measured frames.
                        runner.beginScene(8u, benchGame, sunSpace.get());
                        unsigned nonEmptySunFrames = 0u;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (!runner.inWarmup()) {
                                const Vec fwd = benchGame.forward();
                                const Vec right = unit(cross(benchGame.up(), fwd), {1.0f, 0.0f, 0.0f});
                                const scene::Camera cam{benchGame.position(), fwd, right, cross(fwd, right)};
                                const float density = std::clamp((135.0f - benchGame.altitude()) * (1.0f / 125.0f), 0.0f, 1.0f);
                                const auto& host = benchGame.hostStar();
                                const float haloR = host.radius * (3.2f + 0.5f * density);
                                const auto sunBox = scene::sphereBounds(cam.toView(host.center - cam.position), haloR);
                                if (!sunBox.empty()) ++nonEmptySunFrames;
                            }
                            runner.advanceFrame();
                        }
                        assert(nonEmptySunFrames == 0u);

                        // A3-ICEMIST: exercise visible sun disc + corona glow across bands vs drawDirect.
                        runner.beginScene(7u, benchGame, sunSpace.get());
                        unsigned checkedVisibleSun = 0u;
                        for (unsigned f = 0u; f < 160u && !runner.sceneComplete(); ++f) {
                            runner.stepFrame(benchGame);
                            if (!runner.inWarmup() && (f % 15u) == 0u) {
                                const Vec fwd = benchGame.forward();
                                const Vec right = unit(cross(benchGame.up(), fwd), {1.0f, 0.0f, 0.0f});
                                const scene::Camera cam{benchGame.position(), fwd, right, cross(fwd, right)};
                                const float density = std::clamp((135.0f - benchGame.altitude()) * (1.0f / 125.0f), 0.0f, 1.0f);
                                const auto& host = benchGame.hostStar();
                                const float haloR = host.radius * (3.2f + 0.5f * density);
                                const auto sunBox = scene::sphereBounds(cam.toView(host.center - cam.position), haloR);
                                if (!sunBox.empty()) {
                                    sunView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    assert(!sunView->lastBandOverflowed());
                                    sunDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                    ++checkedVisibleSun;
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedVisibleSun >= 2u);
                    }

                    // 12. Verify visual-quality regressions fixed in #81:
                    //     - S4-BAKE bake-completion frame (f0006 -> f0007) stays smooth (MAD < 3.0) and planetTier16
                    //       edge-midpoint validation (f0069) keeps bit-exact 2-thread draw == drawDirect parity.
                    //     - T1-CLOUD cloud-veil exit (f0138 -> f0139) eliminates the harsh flash (MAD < 5.0).
                    //     - A-LOD altitude-adaptive flight CDLOD keeps bit-exact parity across high & descending flight.
                    {
                        auto frameMad = [](const std::vector<std::uint16_t>& a, const std::vector<std::uint16_t>& b) {
                            std::uint64_t sum = 0u;
                            for (std::size_t i = 0; i < a.size(); ++i) {
                                const std::uint16_t pa = __builtin_bswap16(a[i]);
                                const std::uint16_t pb = __builtin_bswap16(b[i]);
                                const int ra = static_cast<int>((pa >> 11) * 255u / 31u);
                                const int ga = static_cast<int>(((pa >> 5) & 63u) * 255u / 63u);
                                const int ba = static_cast<int>((pa & 31u) * 255u / 31u);
                                const int rb = static_cast<int>((pb >> 11) * 255u / 31u);
                                const int gb = static_cast<int>(((pb >> 5) & 63u) * 255u / 63u);
                                const int bb = static_cast<int>((pb & 31u) * 255u / 31u);
                                sum += static_cast<std::uint64_t>(std::abs(ra - rb) + std::abs(ga - gb) + std::abs(ba - bb));
                            }
                            return static_cast<double>(sum) / (3.0 * static_cast<double>(a.size()));
                        };
                        auto visSpace = std::make_unique<SpaceMaps>();
                        auto visDirectSpace = std::make_unique<SpaceMaps>();
                        auto visView = std::make_unique<View>(*visSpace, makeThreadedExec());
                        auto visDirect = std::make_unique<View>(*visDirectSpace);
                        std::vector<std::uint16_t> prevFb(width * height);

                        // S4-BAKE: smooth analytic->baked handoff at f0007, smooth f0064..f0071 approach
                        // across 224 px (no planetTier8->planetTier16 grid-phase pop), and bit-exact parity at f0069.
                        runner.beginScene(3u, benchGame, visSpace.get());
                        bool checkedBakeHandoff = false;
                        bool checkedTier16Parity = false;
                        bool checkedNo224Pop = false;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf <= 8u || (mf >= 66u && mf <= 69u)) {
                                    if (mf == 69u) *visDirectSpace = *visSpace;
                                    visView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    if (mf == 6u) prevFb = bandedFb;
                                    if (mf == 7u) {
                                        const double mad = frameMad(prevFb, bandedFb);
                                        assert(mad < 3.0);
                                        checkedBakeHandoff = true;
                                    }
                                    if (mf == 67u) prevFb = bandedFb;
                                    if (mf == 68u) {
                                        const double mad = frameMad(prevFb, bandedFb);
                                        assert(mad < 1.5);
                                        checkedNo224Pop = true;
                                    }
                                    if (mf == 69u) {
                                        visDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                        assert(bandedFb == directFb);
                                        checkedTier16Parity = true;
                                    }
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedBakeHandoff && checkedNo224Pop && checkedTier16Parity);

                        // T1-CLOUD: smooth C1 cloud-veil exit at f0138 -> f0139 without dark-brown->black flash.
                        runner.beginScene(4u, benchGame, visSpace.get());
                        bool checkedCloudExit = false;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 138u || mf == 139u) {
                                    visView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    if (mf == 138u) prevFb = bandedFb;
                                    else {
                                        const double mad = frameMad(prevFb, bandedFb);
                                        assert(mad < 5.0);
                                        checkedCloudExit = true;
                                    }
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedCloudExit);

                        // A-LOD: verify altitude-adaptive flight CDLOD stays within aerial triangle budget
                        // and keeps bit-exact parity at high and descending altitude.
                        runner.beginScene(9u, benchGame, visSpace.get());
                        unsigned checkedFlightParity = 0u;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 10u || mf == 45u || mf == 75u || mf == 150u) {
                                    *visDirectSpace = *visSpace;
                                    scene::RenderProfile prof{};
                                    visView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false, &prof);
                                    assert(!visView->lastBandOverflowed());
                                    assert(prof.bandTris <= 900u);
                                    visDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                    ++checkedFlightParity;
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedFlightParity == 4u);
                    }

                    // 13. Verify clipped close-up celestial tier dispatch & thin-sliver band/direct parity (#83):
                    //     - T1-CLOUD (f0000) and S3-BACKLIT (f0022/f0035/f0039) keep unclipped tierPx >= 224 even when
                    //       p.box is clipped below 224/192 px, with bit-exact 2-thread View::draw == View::drawDirect.
                    //     - Thin edge/corner-clipped close-up planets, moons, and stars stay bounds-safe and bit-exact
                    //       between 16-px bands and full-frame direct rendering.
                    {
                        auto tierSpace = std::make_unique<SpaceMaps>();
                        auto tierDirectSpace = std::make_unique<SpaceMaps>();
                        auto tierView = std::make_unique<View>(*tierSpace, makeThreadedExec());
                        auto tierDirect = std::make_unique<View>(*tierDirectSpace);

                        // T1-CLOUD f0000: planet clipped below horizon (h < 192), unclipped apparentPx >= 224.
                        runner.beginScene(4u, benchGame, tierSpace.get());
                        bool checkedT1Clipped = false;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure() && runner.measureFrameIndex() == 0u) {
                                const Vec fwd = benchGame.forward();
                                const Vec right = unit(cross(benchGame.up(), fwd), {1.0f, 0.0f, 0.0f});
                                const scene::Camera cam{benchGame.position(), fwd, right, cross(fwd, right)};
                                const auto p = space_detail::preparePlanet(cam, benchGame.world(0), benchGame.starLight(0));
                                assert(p.visible);
                                const int bw = p.box.right - p.box.left;
                                const int bh = p.box.bottom - p.box.top;
                                assert(std::min(bw, bh) < 192 && p.apparentPx >= 224.0f);
                                *tierDirectSpace = *tierSpace;
                                tierView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                tierDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                assert(bandedFb == directFb);
                                checkedT1Clipped = true;
                                break;
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedT1Clipped);

                        // S3-BACKLIT f0022, f0035, f0039: side-clipped ringed gas giant maintains tierPx >= 224 & parity.
                        runner.beginScene(2u, benchGame, tierSpace.get());
                        unsigned checkedS3Clipped = 0u;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure()) {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 22u || mf == 35u || mf == 39u) {
                                    const Vec fwd = benchGame.forward();
                                    const Vec right = unit(cross(benchGame.up(), fwd), {1.0f, 0.0f, 0.0f});
                                    const scene::Camera cam{benchGame.position(), fwd, right, cross(fwd, right)};
                                    bool foundClippedGiant = false;
                                    for (unsigned wi = 0; wi < benchGame.activeWorldCount(); ++wi) {
                                        const auto p = space_detail::preparePlanet(cam, benchGame.world(wi), benchGame.starLight(wi));
                                        if (!p.visible || !p.hasRing) continue;
                                        const int bw = p.box.right - p.box.left;
                                        const int bh = p.box.bottom - p.box.top;
                                        const float tierPx = std::max(p.apparentPx, static_cast<float>(std::max(bw, bh)));
                                        assert(bw < 224 && tierPx >= 224.0f);
                                        if (mf >= 35u) assert(bw < 192 && p.apparentPx >= 224.0f);
                                        foundClippedGiant = true;
                                    }
                                    assert(foundClippedGiant);
                                    *tierDirectSpace = *tierSpace;
                                    tierView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    tierDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                    ++checkedS3Clipped;
                                    if (mf == 39u) break;
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedS3Clipped == 3u);

                        // Synthetic thin edge/corner slivers for planetTier16, moonTier16, and star 8x8 path.
                        const scene::Camera synthCam{{{0, 0, 0}, {0.0f, 0.0f, 0.0f}}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
                        auto countNonZero = [](const std::vector<std::uint16_t>& buf) {
                            return std::count_if(buf.begin(), buf.end(), [](std::uint16_t px) { return px != 0u; });
                        };
                        struct SliverCase { Vec pos; float radius; };
                        const SliverCase planetCases[2]{
                            {{798.0f, 0.0f, 250.0f}, 420.0f},
                            {{782.0f, -682.0f, 140.0f}, 560.0f},
                        };
                        for (const auto& sc : planetCases) {
                            World pw{};
                            pw.center = SectorPos{{0, 0, 0}, sc.pos};
                            pw.radius = sc.radius;
                            pw.kind = WorldKind::canyonRocky;
                            pw.seed = 0x8316u;
                            pw.ringNormal = {0.0f, 1.0f, 0.0f};
                            pw.spinCos = 1.0f;
                            const auto p = space_detail::preparePlanet(synthCam, pw, unit({-0.6f, 0.4f, -0.7f}));
                            assert(p.visible && p.apparentPx >= 224.0f);
                            const int bw = p.box.right - p.box.left;
                            const int bh = p.box.bottom - p.box.top;
                            assert(bw > 0 && bh > 0 && std::min(bw, bh) < 64);
                            std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            for (int y0 = 0; y0 < height; y0 += scene::bandHeight) {
                                space_detail::planetNative(p, nullptr, nullptr, bandedFb.data(), y0, y0 + scene::bandHeight, 0);
                            }
                            space_detail::planetNative(p, nullptr, nullptr, directFb.data(), 0, height, 0);
                            assert(countNonZero(bandedFb) > 0);
                            assert(bandedFb == directFb);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            space_detail::planetSwapped(p, nullptr, nullptr, directFb.data(), 0, height, 0);
                            for (std::size_t i = 0; i < bandedFb.size(); ++i) {
                                assert(__builtin_bswap16(bandedFb[i]) == directFb[i]);
                            }
                        }

                        // Clipped close-up moon (apparentPx >= 144, narrow edge box).
                        {
                            Survey moonGame;
                            assert(moonGame.activeMoonCount() > 0u);
                            const auto& mn = moonGame.moon(0);
                            const float dist = mn.radius * 2.2f;
                            const Vec aim = unit({0.91f, 0.0f, 0.415f});
                            const SectorPos camPos = mn.center - Vec{0.0f, 0.0f, dist};
                            const Vec fwd = unit(aim);
                            const Vec right = unit(cross({0.0f, 1.0f, 0.0f}, fwd), {1.0f, 0.0f, 0.0f});
                            const scene::Camera mCam{camPos, fwd, right, cross(fwd, right)};
                            const auto ms = space_detail::prepareMoon(mCam, moonGame, 0u);
                            assert(ms.visible && ms.patchSafe && ms.apparentPx >= 144.0f);
                            assert(ms.box.right - ms.box.left < 64);
                            std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            for (int y0 = 0; y0 < height; y0 += scene::bandHeight) {
                                space_detail::renderMoonNative(ms, nullptr, nullptr, nullptr, bandedFb.data(), y0, y0 + scene::bandHeight, 0);
                            }
                            space_detail::renderMoonNative(ms, nullptr, nullptr, nullptr, directFb.data(), 0, height, 0);
                            assert(countNonZero(bandedFb) > 0);
                            assert(bandedFb == directFb);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            space_detail::renderMoonSwapped(ms, nullptr, nullptr, nullptr, directFb.data(), 0, height, 0);
                            for (std::size_t i = 0; i < bandedFb.size(); ++i) {
                                assert(__builtin_bswap16(bandedFb[i]) == directFb[i]);
                            }
                        }

                        // Clipped close-up star (coronaApparentPx >= 48, narrow edge box).
                        {
                            Star st{};
                            st.center = SectorPos{{0, 0, 0}, {4750.0f, 0.0f, 3200.0f}};
                            st.radius = 600.0f;
                            st.kind = StarKind::yellowG;
                            st.seed = 0x8357u;
                            const auto ss = space_detail::prepareStar(synthCam, st, 12.0);
                            assert(ss.visible && ss.coronaApparentPx >= 48.0f);
                            assert(ss.box.right - ss.box.left < 48);
                            const space_detail::StarOccluders noOcc{};
                            std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            for (int y0 = 0; y0 < height; y0 += scene::bandHeight) {
                                space_detail::renderStarNative(ss, nullptr, noOcc, bandedFb.data(), y0, y0 + scene::bandHeight, 0);
                            }
                            space_detail::renderStarNative(ss, nullptr, noOcc, directFb.data(), 0, height, 0);
                            assert(countNonZero(bandedFb) > 0);
                            assert(bandedFb == directFb);
                            std::fill(directFb.begin(), directFb.end(), 0u);
                            space_detail::renderStarSwapped(ss, nullptr, noOcc, directFb.data(), 0, height, 0);
                            for (std::size_t i = 0; i < bandedFb.size(); ++i) {
                                assert(__builtin_bswap16(bandedFb[i]) == directFb[i]);
                            }
                        }
                    }

                    // 14. Verify Issue #85 rendering-quality fixes:
                    //     - S2-RING builds monotonic shadowAlphaPrefix, computes positive ringShadowHalfU,
                    //       and preserves bit-exact 2-thread draw == drawDirect parity across planetTier8.
                    //     - Near-equinox distant ringed planet avoids float-to-int UB and high-latitude ghost shadows.
                    //     - T1-CLOUD 7-bit Bayer-dithered cloud blend eliminates full-screen 1-LSB jumps at
                    //       f0027->f0028 and f0112->f0113 (both MAD < 4.5) with bit-exact parity.
                    //     - A1-CANYON sky/below-horizon gradient is dithered, varies smoothly below horizon,
                    //       keeps night below-horizon pixels dark, matches below-horizon atmospheric moon scatter,
                    //       and preserves bit-exact parity.
                    {
                        auto frameMad85 = [](const std::vector<std::uint16_t>& a, const std::vector<std::uint16_t>& b) {
                            std::uint64_t sum = 0u;
                            for (std::size_t i = 0; i < a.size(); ++i) {
                                const std::uint16_t pa = __builtin_bswap16(a[i]);
                                const std::uint16_t pb = __builtin_bswap16(b[i]);
                                const int ra = static_cast<int>((pa >> 11) * 255u / 31u);
                                const int ga = static_cast<int>(((pa >> 5) & 63u) * 255u / 63u);
                                const int ba = static_cast<int>((pa & 31u) * 255u / 31u);
                                const int rb = static_cast<int>((pb >> 11) * 255u / 31u);
                                const int gb = static_cast<int>(((pb >> 5) & 63u) * 255u / 63u);
                                const int bb = static_cast<int>((pb & 31u) * 255u / 31u);
                                sum += static_cast<std::uint64_t>(std::abs(ra - rb) + std::abs(ga - gb) + std::abs(ba - bb));
                            }
                            return static_cast<double>(sum) / (3.0 * static_cast<double>(a.size()));
                        };
                        auto qSpace = std::make_unique<SpaceMaps>();
                        auto qDirectSpace = std::make_unique<SpaceMaps>();
                        auto qView = std::make_unique<View>(*qSpace, makeThreadedExec());
                        auto qDirect = std::make_unique<View>(*qDirectSpace);
                        std::vector<std::uint16_t> prevFb(width * height);

                        // S2-RING: shadowAlphaPrefix integrity + grazing shadow & planetTier8 parity.
                        runner.beginScene(1u, benchGame, qSpace.get());
                        unsigned checkedS2 = 0u;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inWarmup()) {
                                qView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                            } else {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 4u || mf == 19u) {
                                    *qDirectSpace = *qSpace;
                                    qView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    qDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                    const Vec fwd = benchGame.forward();
                                    const Vec right = unit(cross(benchGame.up(), fwd), {1.0f, 0.0f, 0.0f});
                                    const scene::Camera cam{benchGame.position(), fwd, right, cross(fwd, right)};
                                    bool foundRingWorld = false;
                                    for (unsigned wi = 0u; wi < benchGame.activeWorldCount(); ++wi) {
                                        if (!hasWorldRings(benchGame.world(wi))) continue;
                                        const auto p = space_detail::preparePlanet(cam, benchGame.world(wi), benchGame.starLight(wi));
                                        assert(p.hasRing && p.ringShadowHalfU > 0.0f);
                                        if (mf == 19u) {
                                            assert(p.apparentPx >= 192.0f);
                                            // Welded 8x8/4x4 shared edges and edge-midpoint validation in strip-aligned
                                            // planetTier16 eliminate vertical T-junction seams on bright cloud bands.
                                            unsigned xSeams40 = 0u;
                                            for (int sy = p.box.top + 8; sy < p.box.bottom - 8; ++sy) {
                                                if (sy > 165 && sy < 218) continue; // skip equatorial ring shadow
                                                for (int sx = p.box.left + 8; sx < p.box.right - 8; ++sx) {
                                                    if ((sx & 7) != 0) continue;
                                                    const std::uint16_t a = __builtin_bswap16(bandedFb[sy * width + sx - 1]);
                                                    const std::uint16_t b = __builtin_bswap16(bandedFb[sy * width + sx]);
                                                    const int ra = static_cast<int>((a >> 11) * 255u / 31u);
                                                    const int ga = static_cast<int>(((a >> 5) & 63u) * 255u / 63u);
                                                    const int ba = static_cast<int>((a & 31u) * 255u / 31u);
                                                    const int rb = static_cast<int>((b >> 11) * 255u / 31u);
                                                    const int gb = static_cast<int>(((b >> 5) & 63u) * 255u / 63u);
                                                    const int bb = static_cast<int>((b & 31u) * 255u / 31u);
                                                    if (ra + ga + ba < 220 || rb + gb + bb < 220) continue;
                                                    if (std::abs(ra - rb) + std::abs(ga - gb) + std::abs(ba - bb) >= 40) {
                                                        ++xSeams40;
                                                    }
                                                }
                                            }
                                            assert(xSeams40 <= 12u);
                                        }
                                        const auto& slot = qSpace->ringLuts[wi];
                                        assert(slot.key.valid && slot.shadowAlphaPrefix[0] == 0u);
                                        std::uint32_t running = 0u;
                                        for (int k = 0; k < SpaceMaps::ringLutSize; ++k) {
                                            running += slot.texels[k].alpha;
                                            assert(slot.shadowAlphaPrefix[k + 1] == running);
                                        }
                                        assert(running > 0u);
                                        foundRingWorld = true;
                                    }
                                    assert(foundRingWorld);
                                    ++checkedS2;
                                    if (mf == 19u) break;
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedS2 == 2u);

                        // T1-CLOUD: 7-bit Bayer-dithered cloud blend eliminates full-screen 1-LSB jumps.
                        runner.beginScene(4u, benchGame, qSpace.get());
                        bool checkedT1Enter = false;
                        bool checkedT1Mid = false;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inWarmup()) {
                                qView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                            } else {
                                const unsigned mf = runner.measureFrameIndex();
                                if (mf == 27u || mf == 28u || mf == 112u || mf == 113u) {
                                    *qDirectSpace = *qSpace;
                                    qView->draw(benchGame, bandedFb.data(), bandedDepth.data(), false);
                                    qDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                    assert(bandedFb == directFb);
                                    if (mf == 27u || mf == 112u) {
                                        prevFb = bandedFb;
                                    } else if (mf == 28u) {
                                        assert(frameMad85(prevFb, bandedFb) < 4.5);
                                        checkedT1Enter = true;
                                    } else if (mf == 113u) {
                                        assert(frameMad85(prevFb, bandedFb) < 4.5);
                                        checkedT1Mid = true;
                                        break;
                                    }
                                }
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedT1Enter && checkedT1Mid);

                        // A1-CANYON: dithered sky + below-horizon haze gradient + parity, plus night darkness check.
                        runner.beginScene(5u, benchGame, qSpace.get());
                        bool checkedA1Sky = false;
                        while (!runner.sceneComplete()) {
                            runner.stepFrame(benchGame);
                            if (runner.inMeasure() && runner.measureFrameIndex() == 45u) {
                                *qDirectSpace = *qSpace;
                                qView->draw(benchGame, bandedFb.data(), bandedDepth.data(), true);
                                qDirect->drawDirect(benchGame, directFb.data(), directDepth.data());
                                assert(bandedFb == directFb && bandedDepth == directDepth);
                                // Confirm at least one sky row uses 2x2 even/odd Bayer dithering and that
                                // unoccluded below-horizon rows are not stuck on one flat constant color.
                                bool sawEvenOddDither = false;
                                std::uint16_t firstBelowPx = 0u;
                                bool hasBelowPx = false;
                                bool belowVaries = false;
                                for (int y = 0; y < height; ++y) {
                                    int skyRun = 0;
                                    for (int x = 0; x + 1 < width; x += 2) {
                                        if (bandedDepth[y * width + x] == 0u && bandedDepth[y * width + x + 1] == 0u) {
                                            ++skyRun;
                                            if (bandedFb[y * width + x] != bandedFb[y * width + x + 1]) {
                                                sawEvenOddDither = true;
                                            }
                                        }
                                    }
                                    if (y >= height / 2 && y < (height * 3) / 4 && skyRun >= width / 4) {
                                        const std::uint16_t samplePx = bandedFb[y * width + 16];
                                        if (bandedDepth[y * width + 16] == 0u) {
                                            if (!hasBelowPx) {
                                                firstBelowPx = samplePx;
                                                hasBelowPx = true;
                                            } else if (samplePx != firstBelowPx) {
                                                belowVaries = true;
                                            }
                                        }
                                    }
                                }
                                assert(sawEvenOddDither && hasBelowPx && belowVaries);
                                checkedA1Sky = true;
                                break;
                            }
                            runner.advanceFrame();
                        }
                        assert(checkedA1Sky);

                        // Night below-horizon ground haze must stay dark (eff.ground modulated by daylight).
                        {
                            Survey nightGame;
                            nightGame.ensureTerrain(0u);
                            const auto& w0 = nightGame.world(0u);
                            const Vec sunBody = nightGame.starLightBody(0u);
                            const Vec nightN = unit(sunBody * -1.0f);
                            const Vec upW = unit(nightGame.bodyToWorld(nightN, 0u), {0.0f, 1.0f, 0.0f});
                            const Vec tangW = unit(cross(upW, {0.0f, 0.0f, 1.0f}), {1.0f, 0.0f, 0.0f});
                            const SectorPos surf = w0.center + nightGame.bodyToWorld(nightGame.surfaceRel(nightN, 0u), 0u);
                            nightGame.teleport(surf + upW * 45.0f, unit(tangW * 0.98f - upW * 0.20f, tangW));
                            qView->draw(nightGame, bandedFb.data(), bandedDepth.data(), true);
                            qDirect->drawDirect(nightGame, directFb.data(), directDepth.data());
                            assert(bandedFb == directFb);
                            unsigned nightSkyPx = 0u;
                            for (int y = height / 2; y < height; ++y) {
                                for (int x = 0; x < width; ++x) {
                                    if (bandedDepth[y * width + x] != 0u) continue;
                                    // Skip bright flight reticle pixels at screen center.
                                    if (std::abs(x - width / 2) <= 6 && std::abs(y - height / 2) <= 6) continue;
                                    const std::uint16_t raw = __builtin_bswap16(bandedFb[y * width + x]);
                                    const int r8 = static_cast<int>((raw >> 11) * 255u / 31u);
                                    const int g8 = static_cast<int>(((raw >> 5) & 63u) * 255u / 63u);
                                    const int b8 = static_cast<int>((raw & 31u) * 255u / 31u);
                                    assert(r8 < 48 && g8 < 48 && b8 < 64);
                                    ++nightSkyPx;
                                }
                            }
                            assert(nightSkyPx > 1000u);
                        }

                        // Near-equinox distant ringed planet: exact quadratic [qSqLo, qSqHi] rejects high-latitude
                        // rays cleanly without float-to-int overflow UB or false ghost shadows.
                        {
                            const scene::Camera eqCam{SectorPos{{0, 0, 0}, {0.0f, 0.0f, 0.0f}},
                                                      {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
                            struct EqCase { float zDist; float sunY; bool checkHighLatNoGhost; };
                            const EqCase eqCases[2]{
                                {14000.0f, 1.2e-4f, false}, // apparentPx ~ 3, |invRingSunDot| ~ 8333 (would overflow int fIdx)
                                {1600.0f,  0.002f,  true},  // apparentPx ~ 26, |invRingSunDot| ~ 500 (high-lat outside ring)
                            };
                            for (const auto& ec : eqCases) {
                                World rw{};
                                rw.center = SectorPos{{0, 0, 0}, {0.0f, 0.0f, ec.zDist}};
                                rw.radius = 120.0f;
                                rw.kind = WorldKind::gasGiant;
                                rw.seed = 0x8501u;
                                rw.ringNormal = {0.0f, 1.0f, 0.0f};
                                rw.spinCos = 1.0f;
                                rw.ringInnerRadius = 120.0f * 1.4f;
                                rw.ringOuterRadius = 120.0f * 2.4f;
                                std::array<space_detail::PlanetSetup, maxActiveWorlds> setups{};
                                const Vec sunDir = unit({0.0f, ec.sunY, -1.0f});
                                setups[0] = space_detail::preparePlanet(eqCam, rw, sunDir);
                                assert(setups[0].visible && setups[0].hasRing && setups[0].ringShadowHalfU > 0.0f);
                                space_detail::prepareRingLuts(*qSpace, setups, 1u);
                                assert(setups[0].ringLutSlot >= 0);
                                const auto* rSlot = &qSpace->ringLuts[setups[0].ringLutSlot];
                                std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                                std::fill(directFb.begin(), directFb.end(), 0u);
                                space_detail::planetNative(setups[0], nullptr, rSlot, bandedFb.data(), 0, height, 0);
                                space_detail::planetSwapped(setups[0], nullptr, rSlot, directFb.data(), 0, height, 0);
                                unsigned litPx = 0u;
                                for (std::size_t i = 0; i < bandedFb.size(); ++i) {
                                    assert(__builtin_bswap16(bandedFb[i]) == directFb[i]);
                                    if (bandedFb[i] != 0u) ++litPx;
                                }
                                assert(litPx > 0u);
                                if (ec.checkHighLatNoGhost) {
                                    // Compare high southern latitude (bodyNormal.y ~ -0.6, qSqLo >> rOutRatioSq)
                                    // against an unringed render: must have zero ghost shadow attenuation.
                                    std::fill(prevFb.begin(), prevFb.end(), 0u);
                                    space_detail::planetNative(setups[0], nullptr, nullptr, prevFb.data(), 0, height, 0);
                                    const int checkY = height / 2 + 8;
                                    const int checkX = width / 2;
                                    assert(bandedFb[checkY * width + checkX] != 0u);
                                    assert(bandedFb[checkY * width + checkX] == prevFb[checkY * width + checkX]);
                                }
                            }
                            // Sub-pixel equator crossing at grazing solar elevation: uHi <= 0 check avoids an abrupt
                            // 50% shadow pop when a pixel straddling the equator crosses uRay == 0.
                            {
                                World rw{};
                                rw.radius = 120.0f;
                                rw.kind = WorldKind::gasGiant;
                                rw.seed = 0x8501u;
                                rw.ringNormal = {0.0f, 1.0f, 0.0f};
                                rw.spinCos = 1.0f;
                                rw.ringInnerRadius = 120.0f * 1.4f;
                                rw.ringOuterRadius = 120.0f * 2.4f;
                                constexpr float zDist = 600.0f;
                                constexpr float pxWorld = zDist / scene::focal;
                                const Vec sunDir = unit({0.0f, 0.015f, -1.0f});
                                double prevEqLuma = -1.0;
                                double maxStepJump = 0.0;
                                bool sawShadow = false;
                                for (int step = 0; step <= 5; ++step) {
                                    rw.center = SectorPos{{0, 0, 0}, {0.0f, static_cast<float>(step) * 0.1f * pxWorld, zDist}};
                                    std::array<space_detail::PlanetSetup, maxActiveWorlds> setups{};
                                    setups[0] = space_detail::preparePlanet(eqCam, rw, sunDir);
                                    space_detail::prepareRingLuts(*qSpace, setups, 1u);
                                    const auto* rSlot = &qSpace->ringLuts[setups[0].ringLutSlot];
                                    std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                                    space_detail::planetNative(setups[0], nullptr, rSlot, bandedFb.data(), 0, height, 0);
                                    const std::uint16_t pxSwapped = __builtin_bswap16(bandedFb[(height / 2 - 1) * width + width / 2]);
                                    const double curLuma = pixelLuma(pxSwapped);
                                    if (prevEqLuma >= 0.0) {
                                        maxStepJump = std::max(maxStepJump, std::abs(curLuma - prevEqLuma));
                                    }
                                    if (curLuma < 185.0) sawShadow = true;
                                    prevEqLuma = curLuma;
                                }
                                assert(sawShadow && maxStepJump < 22.0);
                            }
                            // Near-equinox planetTier4 with halfU > 2.0 (where -halfU < uRay < -2*day):
                            // uMid = max(0, uRay) keeps shadowTag monotonic across the equator without
                            // parabolic wraparound to outerShadowZone on the unshadowed side.
                            {
                                World rw{};
                                rw.center = SectorPos{{0, 0, 0}, {0.0f, 0.0f, 550.0f}};
                                rw.radius = 120.0f;
                                rw.kind = WorldKind::gasGiant;
                                rw.seed = 0x8501u;
                                rw.ringNormal = {0.0f, 1.0f, 0.0f};
                                rw.spinCos = 1.0f;
                                rw.ringInnerRadius = 120.0f * 1.4f;
                                rw.ringOuterRadius = 120.0f * 2.4f;
                                std::array<space_detail::PlanetSetup, maxActiveWorlds> setups{};
                                const Vec sunDir = unit({0.0f, 0.004f, -1.0f});
                                setups[0] = space_detail::preparePlanet(eqCam, rw, sunDir);
                                assert(setups[0].visible && setups[0].apparentPx >= 64.0f && setups[0].ringShadowHalfU > 2.0f);
                                space_detail::prepareRingLuts(*qSpace, setups, 1u);
                                const auto* rSlot = &qSpace->ringLuts[setups[0].ringLutSlot];
                                std::fill(bandedFb.begin(), bandedFb.end(), 0u);
                                std::fill(directFb.begin(), directFb.end(), 0u);
                                space_detail::planetNative(setups[0], nullptr, rSlot, bandedFb.data(), 0, height, 0);
                                space_detail::planetSwapped(setups[0], nullptr, rSlot, directFb.data(), 0, height, 0);
                                for (std::size_t i = 0; i < bandedFb.size(); ++i) {
                                    assert(__builtin_bswap16(bandedFb[i]) == directFb[i]);
                                }
                                // North of the equator (y = height/2 - 10, lat > 0, uRay < -halfU) must stay unshadowed.
                                std::fill(prevFb.begin(), prevFb.end(), 0u);
                                space_detail::planetNative(setups[0], nullptr, nullptr, prevFb.data(), 0, height, 0);
                                assert(bandedFb[(height / 2 - 10) * width + width / 2] ==
                                       prevFb[(height / 2 - 10) * width + width / 2]);
                            }
                        }

                        // Below-horizon atmospheric moon scatter must match evalSkyRgbF's ground-haze darkening
                        // so dark/unlit moon limbs below elevation=0 never glow brighter than the sky behind them.
                        {
                            const StarSpec stars[1]{{
                                "Horizon Star", StarKind::yellowG, makeBodyId({85, 0, 0}, 0u),
                                {{85, 0, 0}, {-2500.0f, 15000.0f, 0.0f}}, 900.0f, 1305.0f, 0.04f, 0x851u
                            }};
                            const WorldSpec worlds[1]{{
                                "Horizon World", "Horizon Star", "Mesa", "Clear",
                                WorldKind::canyonRocky, makeBodyId({85, 0, 0}, 16u), 0u,
                                {{85, 0, 0}, {0.0f, 0.0f, 0.0f}}, 340.0f, 0x852u, 0.25f,
                                {0.0f, 1.0f, 0.0f}, 0.0f, {85, 0, 0},
                                {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.0f, 0.0f, 0.0f, false, 0.0f,
                                {0.0f, 1.0f, 0.0f}, 0.0f, 0.0f
                            }};
                            const Vec moonRel{1200.0f, 140.0f, 0.0f};
                            const float mRad = magnitude(moonRel);
                            const Vec uR = unit(moonRel);
                            const Vec mNorm = unit(cross(uR, cross(Vec{0.0f, 1.0f, 0.0f}, uR)));
                            const Vec uF = unit(cross(mNorm, uR));
                            const MoonSpec ms[1]{{
                                "Dark Horizon Moon", MoonKind::basaltic, makeBodyId({85, 0, 0}, 32u), 0u, {85, 0, 0},
                                uR * mRad, uF * mRad, mNorm, mRad, 0.0f, 0.0f, 100.0f, 130.0f, 0x853u
                            }};
                            Survey withMoonSim(stars, 1u, worlds, 1u, {{85, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u, ms, 1u);
                            Survey noMoonSim(stars, 1u, worlds, 1u, {{85, 0, 0}, {9000.0f, 0.0f, 0.0f}}, 1u, 0u);
                            const SectorPos obs = withMoonSim.surface({0.0f, 1.0f, 0.0f}, 0) + Vec{0.0f, 75.0f, 0.0f};
                            const Vec toMoon = unit(withMoonSim.moon(0).center - obs);
                            assert(toMoon.y < -0.20f);
                            withMoonSim.teleport(obs, toMoon);
                            noMoonSim.teleport(obs, toMoon);
                            qView->draw(withMoonSim, bandedFb.data(), bandedDepth.data(), true);
                            qDirect->drawDirect(withMoonSim, directFb.data(), directDepth.data());
                            assert(bandedFb == directFb && bandedDepth == directDepth);
                            qView->draw(noMoonSim, prevFb.data(), directDepth.data(), true);
                            unsigned brightCrescentPx = 0u;
                            unsigned darkMoonPx = 0u;
                            // Top rim (dy <= -8) receives direct sunlight; lower limb (dy >= 12 inside the
                            // ~21 px disc) has dot(n, sun) < 0 and parentSunlit == 0 (zero sunlight/planetshine).
                            for (int y = height / 2 - 22; y <= height / 2 + 20; ++y) {
                                for (int x = width / 2 - 22; x <= width / 2 + 22; ++x) {
                                    if (std::abs(x - width / 2) <= 6 && std::abs(y - height / 2) <= 6) continue;
                                    const int dx = x - width / 2;
                                    const int dy = y - height / 2;
                                    if (dx * dx + dy * dy > 18 * 18) continue;
                                    const int idx = y * width + x;
                                    if (bandedDepth[idx] != 0u) continue;
                                    if (dy <= -8 && pixelLuma(bandedFb[idx]) > pixelLuma(prevFb[idx]) + 10.0) {
                                        ++brightCrescentPx;
                                    }
                                    if (dy >= 12) {
                                        // Unlit dark moon pixels below elevation=0 must never glow brighter
                                        // than the darkened below-horizon sky behind them.
                                        assert(pixelLuma(bandedFb[idx]) <= pixelLuma(prevFb[idx]) + 1.0);
                                        ++darkMoonPx;
                                    }
                                }
                            }
                            assert(brightCrescentPx > 20u && darkMoonPx > 50u);
                        }

                        // Issue #50: filamentary emission nebulae, thin-shell supernova remnants,
                        // regional coarseField clustering, edge star groupings, distant nebula landmarks,
                        // (seed, NebulaKind) SpaceMaps keying, HUD hints, and 4-way bit-exact parity.
                        {
                            static_assert(sizeof(SpaceMaps) <= 832u * 1024u,
                                          "SpaceMaps must stay within the 832 KiB PSRAM budget");
                            const auto makeNebCam = [](SectorPos pos, SectorPos target) {
                                const Vec fwd = unit(target - pos);
                                const Vec right = unit(cross({0.0f, 1.0f, 0.0f}, fwd), {1.0f, 0.0f, 0.0f});
                                return scene::Camera{pos, fwd, right, cross(fwd, right)};
                            };
                            const auto nebExec = makeThreadedExec();
                            const auto nebRevExec = makeReverseExec();
                            std::vector<std::uint16_t> nebBand0(width * scene::bandHeight);
                            std::vector<std::uint16_t> nebBand1(width * scene::bandHeight);
                            std::uint16_t* const nebBands[2]{nebBand0.data(), nebBand1.data()};

                            // 1. Curated (0,0,0) dark dust stays bit-exact; regional 1,024-sector scan
                            //    produces all three NebulaKinds with continuous spatial coherence & clearances.
                            const SectorData cur0 = generateSector(defaultUniverseSeed, currentGenVersion, {0, 0, 0});
                            assert(cur0.hasDust && cur0.dust.kind == NebulaKind::darkDust &&
                                   cur0.dust.radius == dustRadius && cur0.dust.hueShift == 128u);

                            unsigned kindCounts[nebulaKindCount]{};
                            unsigned adjSame = 0u, adjTotal = 0u;
                            double hueDiffSum = 0.0;
                            for (int z = -4; z < 4; ++z) {
                                for (int y = -4; y < 4; ++y) {
                                    for (int x = -8; x < 8; ++x) {
                                        if (x == 0 && y == 0 && z == 0) continue;
                                        const SectorData sec = generateSector(
                                            defaultUniverseSeed, currentGenVersion, {x, y, z});
                                        if (!sec.hasDust) continue;
                                        assert(!sec.hasSystem);
                                        ++kindCounts[nebulaKindIndex(sec.dust.kind)];
                                        if (sec.dust.kind == NebulaKind::darkDust) {
                                            assert(sec.dust.radius == dustRadius);
                                        } else if (sec.dust.kind == NebulaKind::emissionFilament) {
                                            assert(sec.dust.radius >= 3000.0f && sec.dust.radius <= 3800.0f);
                                        } else {
                                            assert(sec.dust.radius >= 2800.0f && sec.dust.radius <= 3600.0f);
                                        }
                                        assert(std::abs(sec.dust.center.local.x) + sec.dust.radius < halfSector - 4000.0f);
                                        assert(std::abs(sec.dust.center.local.y) + sec.dust.radius < halfSector - 4000.0f);
                                        assert(std::abs(sec.dust.center.local.z) + sec.dust.radius < halfSector - 4000.0f);
                                        for (int dz = -1; dz <= 1; ++dz) {
                                            for (int dy = -1; dy <= 1; ++dy) {
                                                for (int dx = -1; dx <= 1; ++dx) {
                                                    if ((dx | dy | dz) == 0) continue;
                                                    if (x + dx == 0 && y + dy == 0 && z + dz == 0) continue;
                                                    const SectorData nb = generateSector(
                                                        defaultUniverseSeed, currentGenVersion, {x + dx, y + dy, z + dz});
                                                    if (!nb.hasDust) continue;
                                                    ++adjTotal;
                                                    if (nb.dust.kind == sec.dust.kind) ++adjSame;
                                                    hueDiffSum += std::abs(static_cast<int>(nb.dust.hueShift) -
                                                                           static_cast<int>(sec.dust.hueShift));
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            assert(kindCounts[nebulaKindIndex(NebulaKind::darkDust)] >= 20u);
                            assert(kindCounts[nebulaKindIndex(NebulaKind::emissionFilament)] >= 20u);
                            assert(kindCounts[nebulaKindIndex(NebulaKind::thinShellRemnant)] >= 20u);
                            assert(adjTotal >= 50u && adjSame * 100u >= adjTotal * 55u);
                            assert(hueDiffSum / static_cast<double>(adjTotal) < 45.0);

                            // Approach-order determinism for active & distant nebulae.
                            Survey directEmit, steppedEmit;
                            directEmit.teleport({{0, 0, -2}, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
                            steppedEmit.teleport({{0, 0, -1}, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, -1.0f});
                            steppedEmit.teleport({{0, 0, -2}, {0.0f, 0.0f, 0.0f}}, {0.0f, 0.0f, 1.0f});
                            assert(directEmit.hasDust() && steppedEmit.hasDust());
                            assert(directEmit.dustKind() == NebulaKind::emissionFilament &&
                                   directEmit.dustKind() == steppedEmit.dustKind());
                            assert(directEmit.dustSeed() == steppedEmit.dustSeed() &&
                                   directEmit.nebulaRadius() == steppedEmit.nebulaRadius() &&
                                   directEmit.dustHueShift() == steppedEmit.dustHueShift());
                            assert(directEmit.distantNebulaCount() == steppedEmit.distantNebulaCount());
                            for (unsigned i = 0; i < directEmit.distantNebulaCount(); ++i) {
                                const auto a = directEmit.distantNebula(i);
                                const auto b = steppedEmit.distantNebula(i);
                                assert(a.center.sector == b.center.sector && a.seed == b.seed &&
                                       a.kind == b.kind && a.hueShift == b.hueShift);
                            }

                            // 2. Distant nebula landmarks visible from curated (0,0,0) without disturbing dark dust.
                            {
                                Survey originSim;
                                assert(originSim.hasDust() && originSim.dustKind() == NebulaKind::darkDust);
                                assert(originSim.distantNebulaCount() >= 1u);
                                const DistantNebula dn = originSim.distantNebula(0);
                                assert(dn.kind != NebulaKind::darkDust);
                                const SectorPos viewPos{{0, 0, 0}, {0.0f, 0.0f, 0.0f}};
                                originSim.teleport(viewPos, unit(dn.center - viewPos));
                                auto dnMaps = std::make_unique<SpaceMaps>();
                                std::vector<std::uint16_t> dnFrame(width * height, 0u);
                                drawSpace(originSim, makeNebCam(viewPos, dn.center), *dnMaps, dnFrame.data(),
                                          {}, nullptr, SpaceBakeMode::none);
                                const std::uint16_t spaceBg = scene::pixel({2, 3, 9});
                                unsigned landmarkPx = 0u;
                                for (int y = height / 2 - 48; y <= height / 2 + 48; ++y) {
                                    for (int x = width / 2 - 48; x <= width / 2 + 48; ++x) {
                                        if (dnFrame[y * width + x] != spaceBg) ++landmarkPx;
                                    }
                                }
                                assert(landmarkPx >= 40u);
                            }

                            // 3. SpaceMaps::dust keying by (seed, NebulaKind) & incremental vs full bake parity.
                            const StarSpec nebStars[1]{{
                                "Far Ref", StarKind::yellowG, makeBodyId({92, 0, 0}, 0u),
                                {{92, 0, 0}, {0.0f, 0.0f, -24000.0f}}, 700.0f, 1020.0f, 0.04f, 0x9201u
                            }};
                            const WorldSpec nebWorlds[1]{{
                                "Far World", "Far Ref", "Mesa", "Clear",
                                WorldKind::canyonRocky, makeBodyId({92, 0, 0}, 16u), 0u,
                                {{92, 0, 0}, {0.0f, 0.0f, -21000.0f}}, 320.0f, 0x9202u, 0.2f,
                                {0.0f, 1.0f, 0.0f}, 0.1f
                            }};
                            const SectorPos nebCenter{{92, 0, 0}, {0.0f, 0.0f, 0.0f}};
                            constexpr std::uint32_t sharedSeed = 0x50cafe12u;
                            Survey emitSim(nebStars, 1u, nebWorlds, 1u, nebCenter, sharedSeed, 0u,
                                           nullptr, 0u, nullptr, 0u, nullptr, 0u,
                                           NebulaKind::emissionFilament, 3400.0f, 160u);
                            Survey remSim(nebStars, 1u, nebWorlds, 1u, nebCenter, sharedSeed, 0u,
                                          nullptr, 0u, nullptr, 0u, nullptr, 0u,
                                          NebulaKind::thinShellRemnant, 3200.0f, 110u);
                            Survey darkSim(nebStars, 1u, nebWorlds, 1u, nebCenter, sharedSeed, 0u,
                                           nullptr, 0u, nullptr, 0u, nullptr, 0u,
                                           NebulaKind::darkDust, dustRadius, 128u);

                            // Space HUD hints for all three nebula archetypes.
                            {
                                emitSim.teleport(nebCenter, {0.0f, 0.0f, 1.0f});
                                remSim.teleport(nebCenter, {0.0f, 0.0f, 1.0f});
                                darkSim.teleport(nebCenter, {0.0f, 0.0f, 1.0f});
                                assert(emitSim.inCloud() && remSim.inCloud() && darkSim.inCloud());
                                assert(std::string(describeHud(emitSim).hint) == "Inside emission nebula");
                                assert(std::string(describeHud(remSim).hint) == "Crossing supernova remnant");
                                assert(std::string(describeHud(darkSim).hint) == "Crossing the dust cloud");
                            }

                            auto nebMaps = std::make_unique<SpaceMaps>();
                            auto fullMaps = std::make_unique<SpaceMaps>();
                            std::vector<std::uint16_t> nebSerial(width * height, 0u);
                            std::vector<std::uint16_t> nebFull(width * height, 0u);
                            std::vector<std::uint16_t> nebPar(width * height, 0u);
                            std::vector<std::uint16_t> nebRev(width * height, 0u);
                            std::vector<std::uint16_t> nebUnaligned(width * height + 2u, 0u);

                            const auto assertNebulaParity = [&](const Survey& sim, const scene::Camera& cam,
                                                                SpaceMaps& maps, SpaceBakeMode mode) {
                                drawSpace(sim, cam, maps, nebSerial.data(), {}, nullptr, mode);
                                drawSpace(sim, cam, maps, nebPar.data(), nebExec, nebBands, mode);
                                assert(nebPar == nebSerial);
                                drawSpace(sim, cam, maps, nebRev.data(), nebRevExec, nebBands, mode);
                                assert(nebRev == nebSerial);
                                drawSpace(sim, cam, maps, nebUnaligned.data() + 1, {}, nullptr, mode);
                                assert(std::equal(nebSerial.begin(), nebSerial.end(), nebUnaligned.begin() + 1));
                                drawSpace(sim, cam, maps, nebUnaligned.data() + 1, nebExec, nebBands, mode);
                                assert(std::equal(nebSerial.begin(), nebSerial.end(), nebUnaligned.begin() + 1));
                            };
                            const auto assertDustGridTier = [](const SpaceMaps& maps, std::uint8_t expectStepX,
                                                               std::uint8_t expectStepY) {
                                const auto& j =
                                    *reinterpret_cast<const space_detail::SpaceJob*>(maps.jobScratch.bytes);
                                assert(j.dust.visible);
                                assert(j.dust.gridStepX == expectStepX && j.dust.gridStepY == expectStepY);
                                assert(j.dust.gridRowCount >= 2 && j.dust.gridRowStride >= 2);
                                assert(static_cast<int>(j.dust.gridRowCount) * j.dust.gridRowStride <=
                                       SpaceMaps::nebulaGridMaxSamples);
                            };

                            // Incremental bake of emissionFilament -> cache key mismatch on same seed with thinShellRemnant.
                            const scene::Camera emitOutCam = makeNebCam(nebCenter + Vec{0.0f, 0.0f, -5400.0f}, nebCenter);
                            assertNebulaParity(emitSim, emitOutCam, *nebMaps, SpaceBakeMode::none); // cold analytic 16x8 parity
                            assertDustGridTier(*nebMaps, 16u, 8u);
                            unsigned bakeFrames = 0u;
                            while (!nebMaps->dustReadyFor(sharedSeed, NebulaKind::emissionFilament) && bakeFrames < 16u) {
                                drawSpace(emitSim, emitOutCam, *nebMaps, nebSerial.data(), nebExec, nebBands,
                                          SpaceBakeMode::incremental);
                                ++bakeFrames;
                            }
                            assert(nebMaps->dustReadyFor(sharedSeed, NebulaKind::emissionFilament));
                            assert(!nebMaps->dustReadyFor(sharedSeed, NebulaKind::thinShellRemnant));
                            assert(bakeFrames == 8u);
                            drawSpace(emitSim, emitOutCam, *fullMaps, nebFull.data(), {}, nullptr, SpaceBakeMode::full);
                            drawSpace(emitSim, emitOutCam, *nebMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::none);
                            assert(nebSerial == nebFull);
                            assertNebulaParity(emitSim, emitOutCam, *nebMaps, SpaceBakeMode::none); // baked outside 8x8 parity
                            assertDustGridTier(*nebMaps, 8u, 8u);
                            assertNebulaParity(emitSim, makeNebCam(nebCenter + Vec{300.0f, -200.0f, -1400.0f}, nebCenter),
                                               *nebMaps, SpaceBakeMode::none); // baked inside 16x8 parity
                            assertDustGridTier(*nebMaps, 16u, 8u);
                            assertNebulaParity(emitSim, makeNebCam(nebCenter + Vec{0.0f, 0.0f, -22000.0f}, nebCenter),
                                               *nebMaps, SpaceBakeMode::none); // small silhouette 4x4 parity
                            assertDustGridTier(*nebMaps, 4u, 4u);

                            // 4. Visual checks for emissionFilament: embedded OB star cluster, warm crimson/rose
                            //    H-alpha curtains, cool teal/cyan OB-cavity glow, and dark absorbing dust rifts.
                            {
                                const auto& job =
                                    *reinterpret_cast<const space_detail::SpaceJob*>(fullMaps->jobScratch.bytes);
                                assert(job.nebulaEdgeStarCount >= 8);
                                unsigned warmCurtainPx = 0u, coolCavityPx = 0u;
                                const auto decode8 = [](std::uint16_t raw, int& r8, int& g8, int& b8) {
                                    const std::uint16_t n = __builtin_bswap16(raw);
                                    r8 = ((n >> 11) & 31) * 255 / 31;
                                    g8 = ((n >> 5) & 63) * 255 / 63;
                                    b8 = (n & 31) * 255 / 31;
                                };
                                for (const std::uint16_t raw : nebFull) {
                                    int r8 = 0, g8 = 0, b8 = 0;
                                    decode8(raw, r8, g8, b8);
                                    if (r8 > g8 + 24 && r8 > 50) ++warmCurtainPx;
                                    if ((g8 + b8) / 2 > r8 + 16 && b8 > 55) ++coolCavityPx;
                                }
                                assert(warmCurtainPx >= 2500u && coolCavityPx >= 1200u);
                                // Verify baked octahedral map contains both luminous filaments (ch0) and dark dust lanes (ch1).
                                unsigned gasTexels = 0u, darkLaneTexels = 0u, voidTexels = 0u;
                                constexpr int mapN = SpaceMaps::nebulaMapSize;
                                for (int i = 0; i < mapN * mapN; ++i) {
                                    const std::uint8_t g = fullMaps->dust[i * 2 + 0];
                                    const std::uint8_t d = fullMaps->dust[i * 2 + 1];
                                    if (g >= 80u) ++gasTexels;
                                    if (d >= 120u) ++darkLaneTexels;
                                    if (g == 0u && d == 0u) ++voidTexels;
                                }
                                assert(gasTexels >= 2000u && darkLaneTexels >= 500u && voidTexels >= 2000u);
                                // Verify full 4-edge octahedral border seam invariance for emissionFilament.
                                const auto emitTex = [&](int x, int y, int ch) {
                                    return fullMaps->dust[((y * mapN + x) << 1) + ch];
                                };
                                for (int ch = 0; ch < 2; ++ch) {
                                    for (int i = 0; i < mapN; ++i) {
                                        assert(emitTex(i, 0, ch) == emitTex(mapN - 1 - i, 0, ch));
                                        assert(emitTex(i, mapN - 1, ch) == emitTex(mapN - 1 - i, mapN - 1, ch));
                                        assert(emitTex(0, i, ch) == emitTex(0, mapN - 1 - i, ch));
                                        assert(emitTex(mapN - 1, i, ch) == emitTex(mapN - 1, mapN - 1 - i, ch));
                                    }
                                }
                                // Regression check: inside an emission nebula looking away from the embedded OB
                                // cluster (projCl < 0), cradleGlow must stay 0 so deep-space voids remain pitch-black
                                // with no uniform rear-hemisphere teal sky wash.
                                const auto emitLayout = space_detail::nebulaShellLayout(sharedSeed);
                                const Vec awayDir = unit(emitLayout.cluster * (-1.0f), {0.0f, 0.0f, 1.0f});
                                const SectorPos rearPos = nebCenter + emitLayout.cluster * 3400.0f
                                                        + awayDir * (0.20f * 3400.0f);
                                const scene::Camera rearCam = makeNebCam(rearPos, rearPos + awayDir * 1000.0f);
                                drawSpace(emitSim, rearCam, *fullMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::none);
                                unsigned rearBlackPx = 0u, rearTealWashPx = 0u;
                                for (const std::uint16_t raw : nebSerial) {
                                    int r8 = 0, g8 = 0, b8 = 0;
                                    decode8(raw, r8, g8, b8);
                                    if (r8 <= 8 && g8 <= 12 && b8 <= 16) ++rearBlackPx;
                                    if (b8 >= 55 && g8 >= 45 && b8 > r8 + 20) ++rearTealWashPx;
                                }
                                assert(rearBlackPx >= 1500u && rearTealWashPx <= 250u);
                            }

                            // 5. Switch to thinShellRemnant under identical seed: verify cache invalidation,
                            //    hollow baked interior, luminous outer arc from inside, and exterior star attenuation.
                            const Vec arcAxis = space_detail::nebulaRemnantArcAxis(sharedSeed);
                            const Vec remSide = unit(cross(arcAxis, std::abs(arcAxis.y) < 0.85f
                                ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f}));
                            const Vec remApproach = unit(arcAxis * 0.55f + remSide * 0.835f, arcAxis);
                            const scene::Camera remOutCam = makeNebCam(nebCenter - remApproach * 5200.0f, nebCenter);
                            assertNebulaParity(remSim, remOutCam, *nebMaps, SpaceBakeMode::none); // cold analytic 16x8 parity
                            assertDustGridTier(*nebMaps, 16u, 8u);
                            unsigned remBakeFrames = 0u;
                            while (!nebMaps->dustReadyFor(sharedSeed, NebulaKind::thinShellRemnant) && remBakeFrames < 16u) {
                                drawSpace(remSim, remOutCam, *nebMaps, nebSerial.data(), nebExec, nebBands,
                                          SpaceBakeMode::incremental);
                                ++remBakeFrames;
                            }
                            assert(nebMaps->dustReadyFor(sharedSeed, NebulaKind::thinShellRemnant));
                            assert(!nebMaps->dustReadyFor(sharedSeed, NebulaKind::emissionFilament));
                            assert(remBakeFrames == 8u);
                            drawSpace(remSim, remOutCam, *fullMaps, nebFull.data(), {}, nullptr, SpaceBakeMode::full);
                            drawSpace(remSim, remOutCam, *nebMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::none);
                            assert(nebSerial == nebFull);
                            assertNebulaParity(remSim, remOutCam, *nebMaps, SpaceBakeMode::none);
                            assertDustGridTier(*nebMaps, 8u, 8u);

                            // Baked 128x128x2 octahedral shell invariants: crisp peak shock knots (>= 175),
                            // strong inner O-III filaments (>= 110), generous pitch-black gaps between threads,
                            // and exact border-inclusive octahedral 4-edge seam invariance.
                            constexpr int remMapN = SpaceMaps::nebulaMapSize;
                            std::uint8_t outerPeak = 0u, innerPeak = 0u;
                            unsigned blackGaps = 0u;
                            for (int i = 0; i < remMapN * remMapN; ++i) {
                                const std::uint8_t v0 = nebMaps->dust[i * 2 + 0];
                                const std::uint8_t v1 = nebMaps->dust[i * 2 + 1];
                                if (v0 > outerPeak) outerPeak = v0;
                                if (v1 > innerPeak) innerPeak = v1;
                                if (v0 < 8u && v1 < 8u) ++blackGaps;
                            }
                            assert(outerPeak >= 175u && innerPeak >= 110u && blackGaps >= 5000u);
                            const auto remTex = [&](int x, int y, int ch) {
                                return nebMaps->dust[((y * remMapN + x) << 1) + ch];
                            };
                            for (int ch = 0; ch < 2; ++ch) {
                                for (int i = 0; i < remMapN; ++i) {
                                    assert(remTex(i, 0, ch) == remTex(remMapN - 1 - i, 0, ch));
                                    assert(remTex(i, remMapN - 1, ch) == remTex(remMapN - 1 - i, remMapN - 1, ch));
                                    assert(remTex(0, i, ch) == remTex(0, remMapN - 1 - i, ch));
                                    assert(remTex(remMapN - 1, i, ch) == remTex(remMapN - 1, remMapN - 1 - i, ch));
                                }
                            }

                            // Inside hollow cavity looking toward bright outer arc: clear center + bright sweeping arc.
                            const scene::Camera remInCam = makeNebCam(nebCenter - arcAxis * 450.0f,
                                                                      nebCenter + arcAxis * 2600.0f);
                            assertNebulaParity(remSim, remInCam, *nebMaps, SpaceBakeMode::none);
                            assertDustGridTier(*nebMaps, 8u, 8u);
                            unsigned litInsideArcPx = 0u;
                            for (const std::uint16_t px : nebSerial) {
                                if (pixelLuma(px) > 36) ++litInsideArcPx;
                            }
                            assert(litInsideArcPx >= 2000u);

                            // Exterior star attenuation: a background star directly behind a dense shock
                            // filament ribbon (ch0 in the H-alpha filament band, avoiding clear lacy gaps)
                            // must be attenuated compared to clear space.
                            {
                                Vec denseDir = arcAxis;
                                int bestRibbon = -1;
                                for (int ry = 0; ry < remMapN; ++ry) {
                                    for (int rx = 0; rx < remMapN; ++rx) {
                                        const int v0 = nebMaps->dust[(ry * remMapN + rx) * 2 + 0];
                                        if (v0 >= 110 && v0 <= 165 && v0 > bestRibbon) {
                                            const Vec cand = space_detail::nebulaMapNormal(rx, ry);
                                            if (dot(cand, arcAxis) > 0.20f) {
                                                bestRibbon = v0;
                                                denseDir = cand;
                                            }
                                        }
                                    }
                                }
                                assert(bestRibbon >= 110);
                                const SectorPos camPos = nebCenter - denseDir * 5600.0f;
                                const SectorPos behindStarPos = nebCenter + denseDir * 20000.0f;
                                const StarSpec attStars[1]{{
                                    "Backdrop Star", StarKind::yellowG, makeBodyId({93, 0, 0}, 0u),
                                    behindStarPos, 850.0f, 1200.0f, 0.04f, 0x9301u
                                }};
                                const WorldSpec attWorlds[1]{{
                                    "Side World", "Backdrop Star", "Mesa", "Clear",
                                    WorldKind::canyonRocky, makeBodyId({93, 0, 0}, 16u), 0u,
                                    nebCenter + Vec{0.0f, 0.0f, -20000.0f}, 300.0f, 0x9302u, 0.1f,
                                    {0.0f, 1.0f, 0.0f}, 0.0f
                                }};
                                Survey withShell(attStars, 1u, attWorlds, 1u, nebCenter, sharedSeed, 0u,
                                                 nullptr, 0u, nullptr, 0u, nullptr, 0u,
                                                 NebulaKind::thinShellRemnant, 3200.0f, 110u);
                                Survey clearSky(attStars, 1u, attWorlds, 1u,
                                                nebCenter + Vec{0.0f, 0.0f, -20000.0f}, sharedSeed, 0u,
                                                nullptr, 0u, nullptr, 0u, nullptr, 0u,
                                                NebulaKind::darkDust, dustRadius, 128u);
                                const scene::Camera starCam = makeNebCam(camPos, behindStarPos);
                                auto clearMaps = std::make_unique<SpaceMaps>();
                                drawSpace(clearSky, starCam, *clearMaps, nebFull.data(), {}, nullptr, SpaceBakeMode::full);
                                drawSpace(withShell, starCam, *nebMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::full);
                                assertNebulaParity(withShell, starCam, *nebMaps, SpaceBakeMode::none);
                                const int cx = width / 2, cy = height / 2;
                                const int clearCenter = pixelLuma(nebFull[cy * width + cx]);
                                const int shellCenter = pixelLuma(nebSerial[cy * width + cx]);
                                assert(clearCenter > 180 && shellCenter < clearCenter - 15);
                            }

                            // 6. Edge-star grazing continuity: when an emission nebula sphere just leaves
                            //    the viewport (dust.visible == false) while an outer-rim OB star (0.90..1.14 R)
                            //    remains on-screen, drawSpace must still render the edge star without popping.
                            {
                                // Camera at 5,400 m (sphere half-angle ~39 deg; horizontal half-FOV ~42.4 deg),
                                // so aiming ~80-88 deg away from center puts the nebula sphere strictly off-screen
                                // while outer-rim stars (> 1.0 R) remain inside the frustum.
                                const SectorPos camPos = nebCenter + Vec{0.0f, 0.0f, -5400.0f};
                                bool verifiedGrazingStar = false;
                                for (int az = 0; az < 16 && !verifiedGrazingStar; ++az) {
                                    const float phi = static_cast<float>(az) * (6.2831853f / 16.0f);
                                    const Vec perp{std::cos(phi), std::sin(phi), 0.0f};
                                    for (int deg = 76; deg <= 92 && !verifiedGrazingStar; deg += 1) {
                                        const float rad = static_cast<float>(deg) * (3.14159265f / 180.0f);
                                        const Vec aimDir = unit(perp * std::sin(rad) + Vec{0.0f, 0.0f, std::cos(rad)});
                                        const scene::Camera grazeCam = makeNebCam(camPos, camPos + aimDir * 1000.0f);
                                        drawSpace(emitSim, grazeCam, *nebMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::none);
                                        const auto& gj =
                                            *reinterpret_cast<const space_detail::SpaceJob*>(nebMaps->jobScratch.bytes);
                                        if (!gj.dust.visible && gj.nebulaEdgeStarCount > 0) {
                                            for (int si = 0; si < gj.nebulaEdgeStarCount; ++si) {
                                                const auto& es = gj.nebulaEdgeStars[si];
                                                if (es.x >= 2 && es.x < width - 2 && es.y >= 2 && es.y < height - 2) {
                                                    const std::uint16_t spaceBg = scene::pixel({2, 3, 9});
                                                    assert(nebSerial[es.y * width + es.x] != spaceBg);
                                                    assertNebulaParity(emitSim, grazeCam, *nebMaps, SpaceBakeMode::none);
                                                    verifiedGrazingStar = true;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                }
                                assert(verifiedGrazingStar);
                            }

                            // 7. Distant thin-shell remnant pole-on visibility (front & back blast poles)
                            //    plus time-capped 1-slice/frame incremental baking convergence.
                            {
                                Survey originSim;
                                const SectorPos remSecCenter = generateSector(
                                    defaultUniverseSeed, currentGenVersion, {0, 0, 1}).dust.center;
                                const std::uint32_t remSecSeed = generateSector(
                                    defaultUniverseSeed, currentGenVersion, {0, 0, 1}).dust.seed;
                                const Vec remAxis = space_detail::nebulaRemnantArcAxis(remSecSeed);
                                // Confirm (0,0,1) thin-shell remnant is in origin's distantNebulae_ list.
                                bool foundRemLandmark = false;
                                for (unsigned i = 0; i < originSim.distantNebulaCount(); ++i) {
                                    const auto dn = originSim.distantNebula(i);
                                    if (dn.seed == remSecSeed && dn.kind == NebulaKind::thinShellRemnant) {
                                        foundRemLandmark = true;
                                        break;
                                    }
                                }
                                assert(foundRemLandmark);
                                auto poleMaps = std::make_unique<SpaceMaps>();
                                std::vector<std::uint16_t> poleFrame(width * height, 0u);
                                const std::uint16_t spaceBg = scene::pixel({2, 3, 9});
                                // View the distant remnant along +arcAxis (behind blast front) and -arcAxis (facing blast front).
                                for (const float sign : {-1.0f, 1.0f}) {
                                    const SectorPos poleCamPos = remSecCenter + remAxis * (sign * 42000.0f);
                                    const scene::Camera poleCam = makeNebCam(poleCamPos, remSecCenter);
                                    drawSpace(originSim, poleCam, *poleMaps,
                                              poleFrame.data(), {}, nullptr, SpaceBakeMode::none);
                                    const auto& pj =
                                        *reinterpret_cast<const space_detail::SpaceJob*>(poleMaps->jobScratch.bytes);
                                    const space_detail::DistantNebulaProj* match = nullptr;
                                    for (int di = 0; di < pj.distantNebulaCount; ++di) {
                                        const auto& p = pj.distantNebulae[di];
                                        if (p.kind == NebulaKind::thinShellRemnant &&
                                            std::abs(static_cast<int>(p.x) - width / 2) <= 2 &&
                                            std::abs(static_cast<int>(p.y) - height / 2) <= 2) {
                                            match = &p;
                                            break;
                                        }
                                    }
                                    assert(match != nullptr);
                                    if (sign < 0.0f) assert(match->arcNz >= 120);
                                    else assert(match->arcNz <= -120);
                                    // Render the projected remnant alone on a clean background so background stars cannot mask a vanish.
                                    std::fill(poleFrame.begin(), poleFrame.end(), spaceBg);
                                    space_detail::renderDistantNebulaeSwapped(match, 1, poleFrame.data(), 0, height, 0);
                                    unsigned lit = 0u;
                                    for (const std::uint16_t px : poleFrame) {
                                        if (px != spaceBg) ++lit;
                                    }
                                    assert(lit >= 150u);
                                    assertNebulaParity(originSim, poleCam, *poleMaps, SpaceBakeMode::none);
                                }

                                // Time-capped (maxBakeUs = 1) 1-slice/frame incremental baking for thinShellRemnant.
                                auto capMaps = std::make_unique<SpaceMaps>();
                                scene::RenderProfile capProf{};
                                capProf.clockUs = []() -> std::int64_t {
                                    static std::int64_t ticks = 0;
                                    ticks += 100;
                                    return ticks;
                                };
                                capProf.maxBakeUs = 1u;
                                unsigned capFrames = 0u;
                                while (!capMaps->dustReadyFor(sharedSeed, NebulaKind::thinShellRemnant) && capFrames < 40u) {
                                    const std::uint32_t before = capMaps->dustBakeSlicesTotal;
                                    drawSpace(remSim, remOutCam, *capMaps, nebSerial.data(), nebExec, nebBands,
                                              SpaceBakeMode::incremental, &capProf);
                                    assert(capMaps->dustBakeSlicesTotal - before == 1u);
                                    ++capFrames;
                                }
                                assert(capMaps->dustReadyFor(sharedSeed, NebulaKind::thinShellRemnant) &&
                                       capFrames == static_cast<unsigned>(SpaceMaps::dustSize));
                                drawSpace(remSim, remOutCam, *capMaps, nebSerial.data(), {}, nullptr, SpaceBakeMode::none);
                                drawSpace(remSim, remOutCam, *fullMaps, nebFull.data(), {}, nullptr, SpaceBakeMode::full);
                                assert(nebSerial == nebFull);
                            }
                        }
                    }
                }
            }
        }
    }
}
