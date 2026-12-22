#include "space_internal.h"

#include <cassert>

namespace far_daylight::space_detail {
namespace {
using namespace scene;
using namespace procedural;

void projectStarsImpl(const Camera& cam,ProjectedStar* stars,int& count,bool& overflow)
{
    count=0;
    overflow=false;
    std::uint32_t seed=0xa305c81u;
    const auto sample=[&] {
        seed=seed*1664525u+1013904223u;
        return (seed>>8)*(2.0f/16777216.0f)-1.0f;
    };
    constexpr Color tints[]{{166,194,249},{223,235,255},{255,226,175},{218,200,255}};
    for (int i=0;i<1400;++i) {
        const Vec direction{sample(),sample(),sample()};
        const float length=dot(direction,direction);
        if (length>1 || length<0.005f) continue;
        const Vec view=cam.toView(direction);
        if (view.z<=0.0001f) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (static_cast<unsigned>(sx)>=width || static_cast<unsigned>(sy)>=height) continue;
        const unsigned brightness=(seed>>14)&255u;
        const unsigned tint=(seed>>4)&3u;
        const int exposure=brightness>246 ? 242 : 34+static_cast<int>(brightness*brightness/380);
        const std::uint16_t color=packNative(mix({2,3,9},tints[tint],exposure));
        std::uint16_t halo=0;
        if (brightness>249 && sx>0 && sx+1<width && sy>0 && sy+1<height) {
            halo=packNative(mix(spaceColor,tints[tint],32));
        }
        if (count<maxProjectedStars) {
            stars[count++]={static_cast<std::int16_t>(sx),static_cast<std::int16_t>(sy),color,halo};
        } else {
            overflow=true;
            return;
        }
    }
}

template<bool Native>
void stampStar(std::uint16_t* dst,int sx,int sy,std::uint16_t nativeColor,std::uint16_t nativeHalo,
               int stripY0,int stripY1,int yOffset)
{
    const std::uint16_t c=Native ? nativeColor : __builtin_bswap16(nativeColor);
    if (sy>=stripY0 && sy<stripY1) {
        dst[(sy-yOffset)*width+sx]=c;
    }
    if (nativeHalo) {
        const std::uint16_t h=Native ? nativeHalo : __builtin_bswap16(nativeHalo);
        if (sy>=stripY0 && sy<stripY1) {
            auto* row=dst+(sy-yOffset)*width;
            row[sx-1]=h;
            row[sx+1]=h;
        }
        if (sy-1>=stripY0 && sy-1<stripY1) dst[(sy-1-yOffset)*width+sx]=h;
        if (sy+1>=stripY0 && sy+1<stripY1) dst[(sy+1-yOffset)*width+sx]=h;
    }
}

template<bool Native>
void starfieldStripImpl(const Camera& cam,const ProjectedStar* stars,int starCount,bool overflow,
                    std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    const int pixelCount=(stripY1-stripY0)*width;
    auto* stripDst=dst+(stripY0-yOffset)*width;
    const std::uint16_t bg=encodeColor<Native>(spaceColor);
    if ((reinterpret_cast<std::uintptr_t>(stripDst)&3u)==0 && (pixelCount&1)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(stripDst,4));
        const std::uint32_t bgPair=static_cast<std::uint32_t>(bg)|(static_cast<std::uint32_t>(bg)<<16);
        for (int i=0;i<(pixelCount>>1);++i) out32[i]=bgPair;
    } else {
        std::fill_n(stripDst,pixelCount,bg);
    }
    if (!overflow) {
        const int yMin=stripY0-1, yMax=stripY1;
        for (int i=0;i<starCount;++i) {
            const auto& st=stars[i];
            if (st.y<yMin || st.y>yMax) continue;
            stampStar<Native>(dst,st.x,st.y,st.color,st.halo,stripY0,stripY1,yOffset);
        }
        return;
    }
    std::uint32_t seed=0xa305c81u;
    const auto sample=[&] {
        seed=seed*1664525u+1013904223u;
        return (seed>>8)*(2.0f/16777216.0f)-1.0f;
    };
    constexpr Color tints[]{{166,194,249},{223,235,255},{255,226,175},{218,200,255}};
    for (int i=0;i<1400;++i) {
        const Vec direction{sample(),sample(),sample()};
        const float length=dot(direction,direction);
        if (length>1 || length<0.005f) continue;
        const Vec view=cam.toView(direction);
        if (view.z<=0.0001f) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (static_cast<unsigned>(sx)>=width || static_cast<unsigned>(sy)>=height) continue;
        if (sy<stripY0-1 || sy>stripY1) continue;
        const unsigned brightness=(seed>>14)&255u;
        const unsigned tint=(seed>>4)&3u;
        const int exposure=brightness>246 ? 242 : 34+static_cast<int>(brightness*brightness/380);
        const std::uint16_t color=packNative(mix({2,3,9},tints[tint],exposure));
        std::uint16_t halo=0;
        if (brightness>249 && sx>0 && sx+1<width && sy>0 && sy+1<height) {
            halo=packNative(mix(spaceColor,tints[tint],32));
        }
        stampStar<Native>(dst,sx,sy,color,halo,stripY0,stripY1,yOffset);
    }
}

inline Vec nebulaShellSampleDir(Vec n, std::uint8_t shell, NebulaKind kind)
{
    if (kind == NebulaKind::thinShellRemnant || shell == 0u) return n;
    return {n.y, -n.z, n.x};
}

inline void analyticNebulaOct(const DustSetup& dust, Vec dir, std::uint8_t shell, float& ch0, float& ch1)
{
    // Seed-matched single-noise cold-frame fallback before the 128x128x2 octahedral map finishes baking:
    // matches each nebula's macroscopic wings/voids and perceived luminance at 8x8 without 16x16 stairsteps
    // or a jarring pop when the baked map becomes ready on ESP32-S3's 1-slice/frame budget.
    if (dust.kind == NebulaKind::thinShellRemnant) {
        const float arc = 0.04f + 0.96f * smooth(-0.18f, 0.46f, dot(dir, dust.arcAxis));
        const float wisp = 0.62f + 0.38f * noise(dir * 2.7f, dust.seed ^ 0x1a2b3cu);
        ch0 = arc * wisp * 0.16f;
        ch1 = arc * (1.20f - 0.50f * wisp) * 0.14f;
        return;
    }
    const Vec sdir = nebulaShellSampleDir(dir, shell, dust.kind);
    if (dust.kind == NebulaKind::emissionFilament) {
        const float macro = noise(sdir * 1.65f, dust.seed);
        const float mask = smooth(-0.18f, 0.44f, macro);
        ch0 = mask * 0.25f;
        ch1 = mask * smooth(0.08f, 0.54f, macro) * 0.28f;
        return;
    }
    const float m0 = noise(sdir * 1.95f, dust.seed);
    ch0 = smooth(0.10f, 0.52f, m0) * 0.85f;
    ch1 = smooth(-0.18f, 0.14f, m0) * (1.0f - smooth(0.16f, 0.50f, m0)) * 0.52f;
}

constexpr DustSample clearDust{0,spaceRed*256,spaceGreen*256,spaceBlue*256};

inline DustSample packDustSample(float rawR,float rawG,float rawB,float transmission,float toneK)
{
    const float peak=std::max(rawR,std::max(rawG,rawB))*(1.0f/255.0f);
    const float tone=fastRecipPos(1.0f+toneK*peak);
    const int emitR=std::clamp(static_cast<int>(rawR*tone*32.0f),0,31*256);
    const int emitG=std::clamp(static_cast<int>(rawG*tone*64.0f),0,63*256);
    const int emitB=std::clamp(static_cast<int>(rawB*tone*32.0f),0,31*256);
    int alpha=weight(1.0f-transmission);
    if ((emitR|emitG|emitB)!=0 && alpha==0) alpha=1;
    const int keep=256-alpha;
    return {static_cast<std::int16_t>(alpha),
            static_cast<std::int16_t>(std::min(31*256,emitR+spaceRed*keep)),
            static_cast<std::int16_t>(std::min(63*256,emitG+spaceGreen*keep)),
            static_cast<std::int16_t>(std::min(31*256,emitB+spaceBlue*keep))};
}

struct RemnantHit {
    float t;
    std::uint8_t shell;
};

template<bool Baked>
[[gnu::noinline]] void sampleDustRowRemnant(const Camera& cam,const SpaceMaps& maps,const DustSetup& dust,
                                            DustSample* row,int stepX,int chunkStart,int chunkW,int y)
{
    const float dx=static_cast<float>(stepX)*pixelAngle;
    const Vec dBeam=cam.side*dx;
    const auto& sh0=dust.shells[0];
    const auto& sh1=dust.shells[1];
    const float dProj=sh0.viewCenter.x*dx;
    const float rx0=(static_cast<float>(chunkStart*stepX)-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
    const float rySq1=ry*ry+1.0f;
    float rx=rx0;
    const Vec ray0{rx0,ry,1.0f};
    Vec beam=fromView(cam,ray0);
    float proj=dot(ray0,sh0.viewCenter);
    const float h=static_cast<float>(dust.hueShift)*(1.0f/255.0f);
    const float outG=76.0f-18.0f*h, outB=46.0f+42.0f*h;
    const float inR=44.0f+24.0f*h, inG=208.0f-18.0f*h;
    for (int c=0;c<=chunkW;++c, rx+=dx, beam=beam+dBeam, proj+=dProj) {
        const float square=rx*rx+rySq1;
        const float disc0=proj*proj+sh0.radiusTerm*square;
        if (disc0<=0.0f) { row[c]=clearDust; continue; }
        const float invRayLen=invSqrt(square);
        const float invSq=invRayLen*invRayLen;
        const float half0=fastSqrtPos(disc0);
        const float t0n=(proj-half0)*invSq;
        const float t0f=(proj+half0)*invSq;
        if (t0f<=0.0f) { row[c]=clearDust; continue; }

        // Dual concentric hollow shells (S1 < S0 < 1.0 R): proj is shared and hits are strictly ordered.
        float cosVal[2]{std::min(1.0f,half0*invRayLen*sh0.invRadius), 0.0f};
        RemnantHit hits[4];
        int nh=0;
        if (t0n>0.0f) hits[nh++]={t0n,0u};
        const float disc1=proj*proj+sh1.radiusTerm*square;
        if (disc1>0.0f) {
            const float half1=fastSqrtPos(disc1);
            const float t1n=(proj-half1)*invSq;
            const float t1f=(proj+half1)*invSq;
            cosVal[1]=std::min(1.0f,half1*invRayLen*sh1.invRadius);
            if (t1n>0.0f) hits[nh++]={t1n,1u};
            if (t1f>0.0f) hits[nh++]={t1f,1u};
        }
        hits[nh++]={t0f,0u};

        float transmission=1.0f, outerAcc=0.0f, innerAcc=0.0f, knotAcc=0.0f;
        float limb[2]{-1.0f, -1.0f};
        for (int hi=0;hi<nh && transmission>=0.02f;++hi) {
            const std::uint8_t si=hits[hi].shell;
            const NebulaShell& sh=dust.shells[si];
            const float t=hits[hi].t;
            float nearFade=1.0f;
            const float nfRaw=t*sh.nearFadeInv;
            if (nfRaw<1.0f) {
                nearFade=nfRaw*nfRaw*(3.0f-2.0f*nfRaw);
                if (nearFade<=0.002f) continue;
            }
            const Vec p=sh.worldOffset+beam*t;
            float ch=0.0f;
            if constexpr (Baked) {
                const int c8=sampleNebulaOctSingle(maps,p,si);
                if (c8<=1) continue;
                ch=static_cast<float>(c8)*(1.0f/255.0f);
            } else {
                float a0=0.0f, a1=0.0f;
                analyticNebulaOct(dust,p*sh.invRadius,si,a0,a1);
                ch=si ? a1 : a0;
                if (ch<=0.004f) continue;
            }
            const float v=ch*nearFade;
            if (limb[si]<0.0f) {
                limb[si]=smooth(0.0f,0.28f,cosVal[si])*fastRecipPos(0.28f+0.72f*cosVal[si]);
            }
            const float lb=limb[si];
            if (si==0u) {
                const float glow=transmission*std::min(1.30f,v*lb*1.10f);
                if (ch>0.70f) {
                    const float knotT=smooth(0.70f,0.94f,ch);
                    outerAcc+=glow*(1.0f-0.50f*knotT)*1.38f;
                    knotAcc+=glow*knotT*1.32f;
                } else {
                    outerAcc+=glow*1.38f;
                }
                const float att=std::min(0.76f,v*lb*0.72f);
                transmission*=1.0f-att;
            } else {
                const float glow=transmission*std::min(1.25f,v*lb*1.04f);
                innerAcc+=glow*1.26f;
                const float att=std::min(0.50f,v*lb*0.42f);
                transmission*=1.0f-att;
            }
        }
        if (transmission>=0.998f && (outerAcc+innerAcc+knotAcc)<=0.001f) { row[c]=clearDust; continue; }
        const float rawR=outerAcc*248.0f+innerAcc*inR+knotAcc*255.0f;
        const float rawG=outerAcc*outG+innerAcc*inG+knotAcc*232.0f;
        const float rawB=outerAcc*outB+innerAcc*250.0f+knotAcc*186.0f;
        row[c]=packDustSample(rawR,rawG,rawB,transmission,0.46f);
    }
}

struct ShellHit {
    const NebulaShell* sh;
    float ef;
    float t;
    std::uint8_t si;
};

template<bool Baked>
[[gnu::noinline]] void sampleDustRowDark(const Camera& cam,const SpaceMaps& maps,const DustSetup& dust,
                                         DustSample* row,int stepX,int chunkStart,int chunkW,int y)
{
    const float dx=static_cast<float>(stepX)*pixelAngle;
    const Vec dBeam=cam.side*dx;
    const auto& sh0=dust.shells[0];
    const auto& sh1=dust.shells[1];
    const float dProj0=sh0.viewCenter.x*dx;
    const float dProj1=sh1.viewCenter.x*dx;
    const float rx0=(static_cast<float>(chunkStart*stepX)-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
    const float rySq1=ry*ry+1.0f;
    float rx=rx0;
    const Vec ray0{rx0,ry,1.0f};
    Vec beam=fromView(cam,ray0);
    float proj0=dot(ray0,sh0.viewCenter);
    float proj1=dot(ray0,sh1.viewCenter);
    for (int c=0;c<=chunkW;++c, rx+=dx, beam=beam+dBeam, proj0+=dProj0, proj1+=dProj1) {
        const float square=rx*rx+rySq1;
        const float disc0=proj0*proj0+sh0.radiusTerm*square;
        if (disc0<=0.0f) { row[c]=clearDust; continue; }
        const float invSq=fastRecipPos(square);
        const float half0=fastSqrtPos(disc0);
        const float t0n=(proj0-half0)*invSq;
        const float t0f=(proj0+half0)*invSq;
        if (t0f<=0.0f) { row[c]=clearDust; continue; }
        const float ef0=std::min(1.0f,disc0*invSq*sh0.invRadiusSq);

        const float disc1=proj1*proj1+sh1.radiusTerm*square;
        ShellHit hits[4];
        int nh=0;
        if (t0n>0.0f) hits[nh++]={&sh0,ef0,t0n,0u};
        if (disc1>0.0f) {
            const float half1=fastSqrtPos(disc1);
            const float t1n=(proj1-half1)*invSq;
            const float t1f=(proj1+half1)*invSq;
            const float ef1=std::min(1.0f,disc1*invSq*sh1.invRadiusSq);
            if (t1n>0.0f) hits[nh++]={&sh1,ef1,t1n,1u};
            if (t1f>0.0f) hits[nh++]={&sh1,ef1,t1f,1u};
        }
        hits[nh++]={&sh0,ef0,t0f,0u};

        float transmission=1.0f, litRimAcc=0.0f, shadeRimAcc=0.0f;
        for (int hi=0;hi<nh && transmission>=0.02f;++hi) {
            const NebulaShell& sh=*hits[hi].sh;
            const float t=hits[hi].t;
            float fade=hits[hi].ef;
            const float nfRaw=t*sh.nearFadeInv;
            if (nfRaw<1.0f) {
                fade*=nfRaw*nfRaw*(3.0f-2.0f*nfRaw);
                if (fade<=0.002f) continue;
            }
            const Vec p=sh.worldOffset+beam*t;
            float opaque=0.0f, rim=0.0f;
            if constexpr (Baked) {
                int o8=0, r8=0;
                sampleNebulaOct(maps,hits[hi].si ? Vec{p.y,-p.z,p.x} : p,o8,r8);
                if ((o8|r8)<=1) continue;
                opaque=static_cast<float>(o8)*(1.0f/255.0f);
                rim=static_cast<float>(r8)*(1.0f/255.0f);
            } else {
                analyticNebulaOct(dust,p*sh.invRadius,hits[hi].si,opaque,rim);
                if (opaque<=0.004f && rim<=0.004f) continue;
            }
            if (rim>0.004f) {
                const float lit=0.20f+0.80f*smooth(-0.30f,0.68f,dot(p,dust.lightDir)*sh.invRadius);
                const float edgeWeight=transmission*rim*fade*(1.0f-opaque*0.86f);
                litRimAcc+=edgeWeight*lit*0.50f;
                shadeRimAcc+=edgeWeight*(1.0f-lit)*0.16f;
            }
            const float att=std::min(0.92f,(opaque*1.05f+rim*0.22f)*fade);
            transmission*=1.0f-att;
        }
        if (transmission>=0.998f && (litRimAcc+shadeRimAcc)<=0.001f) { row[c]=clearDust; continue; }
        const float rawR=litRimAcc*136.0f+shadeRimAcc*38.0f;
        const float rawG=litRimAcc*76.0f+shadeRimAcc*36.0f;
        const float rawB=litRimAcc*44.0f+shadeRimAcc*48.0f;
        row[c]=packDustSample(rawR,rawG,rawB,transmission,0.35f);
    }
}

template<bool Baked>
[[gnu::noinline]] void sampleDustRowEmit(const Camera& cam,const SpaceMaps& maps,const DustSetup& dust,
                                         DustSample* row,int stepX,int chunkStart,int chunkW,int y)
{
    const float dx=static_cast<float>(stepX)*pixelAngle;
    const Vec dBeam=cam.side*dx;
    const auto& sh0=dust.shells[0];
    const auto& sh1=dust.shells[1];
    const float dProj0=sh0.viewCenter.x*dx;
    const float dProj1=sh1.viewCenter.x*dx;
    const float dProjCl=dust.clusterView.x*dx;
    const float rx0=(static_cast<float>(chunkStart*stepX)-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
    const float rySq1=ry*ry+1.0f;
    float rx=rx0;
    const Vec ray0{rx0,ry,1.0f};
    Vec beam=fromView(cam,ray0);
    float proj0=dot(ray0,sh0.viewCenter);
    float proj1=dot(ray0,sh1.viewCenter);
    float projCl=dot(ray0,dust.clusterView);
    const float clOffSq=dust.clusterOffSq;
    const float invR2=dust.invRadius*dust.invRadius;
    const float invCradleFwd=dust.invRadius*(1.0f/0.42f);
    const float h=static_cast<float>(dust.hueShift)*(1.0f/255.0f);
    const float hotR=84.0f+24.0f*h, hotG=212.0f-16.0f*h, hotB=252.0f-14.0f*h;
    const float midR=244.0f-18.0f*h, midG=58.0f-14.0f*h, midB=112.0f+64.0f*h;
    const float outR=176.0f-18.0f*h, outG=26.0f-8.0f*h, outB=68.0f+48.0f*h;
    for (int c=0;c<=chunkW;++c, rx+=dx, beam=beam+dBeam, proj0+=dProj0, proj1+=dProj1, projCl+=dProjCl) {
        const float square=rx*rx+rySq1;
        const float disc0=proj0*proj0+sh0.radiusTerm*square;
        if (disc0<=0.0f) { row[c]=clearDust; continue; }
        const float invSq=fastRecipPos(square);
        const float half0=fastSqrtPos(disc0);
        const float t0n=(proj0-half0)*invSq;
        const float t0f=(proj0+half0)*invSq;
        if (t0f<=0.0f) { row[c]=clearDust; continue; }
        const float ef0=std::min(1.0f,disc0*invSq*sh0.invRadiusSq);

        const float disc1=proj1*proj1+sh1.radiusTerm*square;
        ShellHit hits[4];
        int nh=0;
        if (t0n>0.0f) hits[nh++]={&sh0,ef0,t0n,0u};
        if (disc1>0.0f) {
            const float half1=fastSqrtPos(disc1);
            const float t1n=(proj1-half1)*invSq;
            const float t1f=(proj1+half1)*invSq;
            const float ef1=std::min(1.0f,disc1*invSq*sh1.invRadiusSq);
            if (t1n>0.0f) hits[nh++]={&sh1,ef1,t1n,1u};
            if (t1f>0.0f) hits[nh++]={&sh1,ef1,t1f,1u};
        }
        hits[nh++]={&sh0,ef0,t0f,0u};

        float transmission=1.0f, hotAcc=0.0f, midAcc=0.0f, outerAcc=0.0f;
        float clProj=0.0f, cradleGlow=0.0f;
        if (projCl>0.0f) {
            clProj=projCl*invSq;
            const float clDist2=(clOffSq-projCl*clProj)*invR2;
            if (clDist2<0.38f) {
                const float rt=std::max(0.0f,clDist2*(1.0f/0.38f));
                const float radial=1.0f-rt*rt*(3.0f-2.0f*rt);
                const float ft=std::min(1.0f,clProj*invCradleFwd);
                const float fwdFade=ft*ft*(3.0f-2.0f*ft);
                cradleGlow=radial*radial*fwdFade*0.36f;
            }
        }
        bool addedCradle=false;
        for (int hi=0;hi<nh && transmission>=0.02f;++hi) {
            const NebulaShell& sh=*hits[hi].sh;
            const float t=hits[hi].t;
            if (!addedCradle && cradleGlow>0.0f && t>clProj) {
                hotAcc+=transmission*cradleGlow;
                addedCradle=true;
            }
            float fade=hits[hi].ef;
            const float nfRaw=t*sh.nearFadeInv;
            if (nfRaw<1.0f) {
                fade*=nfRaw*nfRaw*(3.0f-2.0f*nfRaw);
                if (fade<=0.002f) continue;
            }
            const Vec p=sh.worldOffset+beam*t;
            float gas=0.0f, darkDust=0.0f;
            if constexpr (Baked) {
                int g8=0, d8=0;
                sampleNebulaOct(maps,hits[hi].si ? Vec{p.y,-p.z,p.x} : p,g8,d8);
                if ((g8|d8)<=1) continue;
                gas=static_cast<float>(g8)*(1.0f/255.0f);
                darkDust=static_cast<float>(d8)*(1.0f/255.0f);
            } else {
                analyticNebulaOct(dust,p*sh.invRadius,hits[hi].si,gas,darkDust);
                if (gas<=0.004f && darkDust<=0.004f) continue;
            }
            const float dustAbs=std::min(0.90f,darkDust*fade*1.24f);
            if (gas>0.004f) {
                const float dCl2=(clOffSq+t*(t*square-2.0f*projCl))*invR2;
                const float hotW=std::clamp((0.68f-dCl2)*(1.0f/0.62f),0.0f,1.0f);
                const float outerW=std::clamp((dCl2-0.30f)*(1.0f/0.64f),0.0f,1.0f);
                const float midW=std::max(0.0f,1.0f-hotW*0.85f-outerW*0.55f);
                const float gasGlow=transmission*(1.0f-dustAbs*0.84f)*std::min(1.30f,gas*fade*1.38f);
                hotAcc+=gasGlow*hotW*1.86f;
                midAcc+=gasGlow*midW*1.48f;
                outerAcc+=gasGlow*outerW*1.28f;
            }
            const float gasAtt=std::min(0.54f,gas*fade*0.48f);
            transmission*=(1.0f-dustAbs)*(1.0f-gasAtt);
        }
        if (!addedCradle && cradleGlow>0.0f) {
            hotAcc+=transmission*cradleGlow;
        }
        if (transmission>=0.998f && (hotAcc+midAcc+outerAcc)<=0.001f) { row[c]=clearDust; continue; }
        const float rawR=hotAcc*hotR+midAcc*midR+outerAcc*outR;
        const float rawG=hotAcc*hotG+midAcc*midG+outerAcc*outG;
        const float rawB=hotAcc*hotB+midAcc*midB+outerAcc*outB;
        row[c]=packDustSample(rawR,rawG,rawB,transmission,0.46f);
    }
}

template<int stepX,int stepY,bool Native>
[[gnu::noinline]] void dustSpanBlended(SpaceU32* out32,const DustSample& sa,const DustSample& sb,
                                       const DustSample& sc,const DustSample& sd,
                                       int lr,int lg,int lb,int rr,int rg,int rb,int dy,int iy)
{
    static_assert((stepX==4 && stepY==4) || (stepX==8 && stepY==8) || (stepX==16 && stepY==8),
                  "unexpected dust tile geometry");
    constexpr int shift=(stepX*stepY==128) ? 7 : ((stepX*stepY==64) ? 6 : 4);
    const std::uint16_t background=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(background)|
                               (static_cast<std::uint32_t>(background)<<16);
    const int la=sa.alpha*stepY+dy*(sc.alpha-sa.alpha);
    const int ra=sb.alpha*stepY+dy*(sd.alpha-sb.alpha);
    int fa=la*stepX, fr=lr*stepX, fg=lg*stepX, fb=lb*stepX;
    const int da=ra-la, dr=rr-lr, dg=rg-lg, db=rb-lb;
    const int d0=(iy&1) ? 224 : 32;
    const int d1=(iy&1) ? 96 : 160;
    constexpr int pairs=stepX>>1;
    for (int k=0;k<pairs;++k) {
        const std::uint32_t pair=out32[k];
        if (pair==bgPair) {
            const int r0=(static_cast<unsigned>(fr)>>shift)+d0;
            const int g0=(static_cast<unsigned>(fg)>>shift)+d0;
            const int b0=(static_cast<unsigned>(fb)>>shift)+d0;
            const std::uint16_t p0=encodeRgb565<Native>(r0>>8,g0>>8,b0>>8);
            fa+=da; fr+=dr; fg+=dg; fb+=db;
            const int r1=(static_cast<unsigned>(fr)>>shift)+d1;
            const int g1=(static_cast<unsigned>(fg)>>shift)+d1;
            const int b1=(static_cast<unsigned>(fb)>>shift)+d1;
            const std::uint16_t p1=encodeRgb565<Native>(r1>>8,g1>>8,b1>>8);
            fa+=da; fr+=dr; fg+=dg; fb+=db;
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        } else {
            const auto blendOne=[&](std::uint16_t base,int rounding) -> std::uint16_t {
                int r=(static_cast<unsigned>(fr)>>shift)+rounding;
                int g=(static_cast<unsigned>(fg)>>shift)+rounding;
                int b=(static_cast<unsigned>(fb)>>shift)+rounding;
                if (base!=background) {
                    // Stars and planets behind the dust need their own transmitted light.
                    const int keep=256-(static_cast<unsigned>(fa)>>shift);
                    const int rgb=decodeRgb565<Native>(base);
                    r=std::clamp(r+((rgb>>11)-spaceRed)*keep,0,31*256+255);
                    g=std::clamp(g+(((rgb>>5)&63)-spaceGreen)*keep,0,63*256+255);
                    b=std::clamp(b+((rgb&31)-spaceBlue)*keep,0,31*256+255);
                }
                fa+=da; fr+=dr; fg+=dg; fb+=db;
                return encodeRgb565<Native>(r>>8,g>>8,b>>8);
            };
            const std::uint16_t p0=blendOne(static_cast<std::uint16_t>(pair&0xffffu),d0);
            const std::uint16_t p1=blendOne(static_cast<std::uint16_t>(pair>>16),d1);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
    }
}

template<int stepX,int stepY,bool Native>
[[gnu::noinline]] void dustTileUnaligned(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                                         const DustSample& sc,const DustSample& sd,
                                         int x,int y,int yEnd,int yOffset)
{
    constexpr int shift=(stepX*stepY==128) ? 7 : ((stepX*stepY==64) ? 6 : 4);
    const std::uint16_t background=encodeColor<Native>(spaceColor);
    int la=sa.alpha*stepY, lr=sa.red*stepY, lg=sa.green*stepY, lb=sa.blue*stepY;
    int ra=sb.alpha*stepY, rr=sb.red*stepY, rg=sb.green*stepY, rb=sb.blue*stepY;
    const int dla=sc.alpha-sa.alpha, dlr=sc.red-sa.red, dlg=sc.green-sa.green, dlb=sc.blue-sa.blue;
    const int dra=sd.alpha-sb.alpha, drr=sd.red-sb.red, drg=sd.green-sb.green, drb=sd.blue-sb.blue;
    for (int iy=y;iy<yEnd;++iy, la+=dla, lr+=dlr, lg+=dlg, lb+=dlb, ra+=dra, rr+=drr, rg+=drg, rb+=drb) {
        auto* const pixels=dst+(iy-yOffset)*width+x;
        int fa=la*stepX, fr=lr*stepX, fg=lg*stepX, fb=lb*stepX;
        const int da=ra-la, dr=rr-lr, dg=rg-lg, db=rb-lb;
        const int d0=(iy&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
        const int d1=(iy&1) ? ((x&1) ? 224 : 96) : ((x&1) ? 32 : 160);
        for (int i=0;i<stepX;++i, fa+=da, fr+=dr, fg+=dg, fb+=db) {
            const int rounding=(i&1) ? d1 : d0;
            int r=(static_cast<unsigned>(fr)>>shift)+rounding;
            int g=(static_cast<unsigned>(fg)>>shift)+rounding;
            int b=(static_cast<unsigned>(fb)>>shift)+rounding;
            const auto base=pixels[i];
            if (base!=background) {
                const int keep=256-(static_cast<unsigned>(fa)>>shift);
                const int rgb=decodeRgb565<Native>(base);
                r=std::clamp(r+((rgb>>11)-spaceRed)*keep,0,31*256+255);
                g=std::clamp(g+(((rgb>>5)&63)-spaceGreen)*keep,0,63*256+255);
                b=std::clamp(b+((rgb&31)-spaceBlue)*keep,0,31*256+255);
            }
            pixels[i]=encodeRgb565<Native>(r>>8,g>>8,b>>8);
        }
    }
}

template<int stepX,int stepY,bool Native>
inline void dustTileImpl(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                         const DustSample& sc,const DustSample& sd,int x,int y,int yEnd,int yOffset)
{
    static_assert((stepX==4 && stepY==4) || (stepX==8 && stepY==8) || (stepX==16 && stepY==8),
                  "unexpected dust tile geometry");
    static_assert((width&1)==0 && (stepX&1)==0, "dust rows must preserve 4-byte alignment");
    if (__builtin_expect((reinterpret_cast<std::uintptr_t>(dst)&3u)!=0u || (x&1)!=0, 0)) {
        dustTileUnaligned<stepX,stepY,Native>(dst,sa,sb,sc,sd,x,y,yEnd,yOffset);
        return;
    }
    constexpr int shift=(stepX*stepY==128) ? 7 : ((stepX*stepY==64) ? 6 : 4);
    constexpr int totalShift=shift+8;
    constexpr int pairs=stepX>>1;
    const std::uint16_t background=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(background)|
                               (static_cast<std::uint32_t>(background)<<16);
    int lr=sa.red*stepY, lg=sa.green*stepY, lb=sa.blue*stepY;
    int rr=sb.red*stepY, rg=sb.green*stepY, rb=sb.blue*stepY;
    const int dlr=sc.red-sa.red, dlg=sc.green-sa.green, dlb=sc.blue-sa.blue;
    const int drr=sd.red-sb.red, drg=sd.green-sb.green, drb=sd.blue-sb.blue;
    auto* rowPtr=dst+(y-yOffset)*width+x;
    for (int iy=y;iy<yEnd;++iy, rowPtr+=width, lr+=dlr, lg+=dlg, lb+=dlb, rr+=drr, rg+=drg, rb+=drb) {
        auto* const out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(rowPtr,4));
        std::uint32_t bgDiff=0u;
        for (int k=0;k<pairs;++k) bgDiff|=(out32[k]^bgPair);
        if (__builtin_expect(bgDiff!=0u, 0)) {
            dustSpanBlended<stepX,stepY,Native>(out32,sa,sb,sc,sd,lr,lg,lb,rr,rg,rb,iy-y,iy);
            continue;
        }
        // Fast all-background row (>98% of rows): pre-biased single shift matches ((fog>>shift)+d)>>8 bit-exact,
        // skips alpha stepping, and runs inside a compact Xtensa hardware loop without blended-row overhead.
        const int d0=(iy&1) ? (224<<shift) : (32<<shift);
        const int dDelta=(iy&1) ? -(128<<shift) : (128<<shift);
        int r=lr*stepX+d0;
        int g=lg*stepX+d0;
        int b=lb*stepX+d0;
        const int dr=rr-lr, dg=rg-lg, db=rb-lb;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (int k=0;k<pairs;++k) {
            const std::uint32_t p0=encodeRgb565<Native>(
                static_cast<int>(static_cast<unsigned>(r)>>totalShift),
                static_cast<int>(static_cast<unsigned>(g)>>totalShift),
                static_cast<int>(static_cast<unsigned>(b)>>totalShift));
            r+=dr; g+=dg; b+=db;
            const std::uint32_t p1=encodeRgb565<Native>(
                static_cast<int>(static_cast<unsigned>(r+dDelta)>>totalShift),
                static_cast<int>(static_cast<unsigned>(g+dDelta)>>totalShift),
                static_cast<int>(static_cast<unsigned>(b+dDelta)>>totalShift));
            r+=dr; g+=dg; b+=db;
            out32[k]=p0|(p1<<16);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void dustTile16x8Native(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                        const DustSample& sc,const DustSample& sd,int x,int y,int yEnd,int yOffset)
{
    dustTileImpl<16,8,true>(dst,sa,sb,sc,sd,x,y,yEnd,yOffset);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void dustTile8Native(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                     const DustSample& sc,const DustSample& sd,int x,int y,int yEnd,int yOffset)
{
    dustTileImpl<8,8,true>(dst,sa,sb,sc,sd,x,y,yEnd,yOffset);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void dustTile4Native(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                     const DustSample& sc,const DustSample& sd,int x,int y,int yEnd,int yOffset)
{
    dustTileImpl<4,4,true>(dst,sa,sb,sc,sd,x,y,yEnd,yOffset);
}

template<int stepX,int stepY,bool Native>
inline void blitDustTile(std::uint16_t* dst,const DustSample& sa,const DustSample& sb,
                         const DustSample& sc,const DustSample& sd,
                         int x,int y,int stripY1,int yOffset)
{
    if (!(sa.alpha|sb.alpha|sc.alpha|sd.alpha)) return;
    const int tileYEnd=std::min(y+stepY,stripY1);
    if constexpr (Native && stepX==16 && stepY==8) {
        dustTile16x8Native(dst,sa,sb,sc,sd,x,y,tileYEnd,yOffset);
    } else if constexpr (Native && stepX==8 && stepY==8) {
        dustTile8Native(dst,sa,sb,sc,sd,x,y,tileYEnd,yOffset);
    } else if constexpr (Native && stepX==4 && stepY==4) {
        dustTile4Native(dst,sa,sb,sc,sd,x,y,tileYEnd,yOffset);
    } else {
        dustTileImpl<stepX,stepY,Native>(dst,sa,sb,sc,sd,x,y,tileYEnd,yOffset);
    }
}

inline void sampleDustRow(const Camera& cam,const SpaceMaps& maps,const DustSetup& dust,
                          DustSample* row,int stepX,int chunkStart,int chunkW,int y)
{
    if (dust.kind==NebulaKind::thinShellRemnant) {
        if (dust.bakedReady) sampleDustRowRemnant<true>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
        else sampleDustRowRemnant<false>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
    } else if (dust.kind==NebulaKind::darkDust) {
        if (dust.bakedReady) sampleDustRowDark<true>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
        else sampleDustRowDark<false>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
    } else {
        if (dust.bakedReady) sampleDustRowEmit<true>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
        else sampleDustRowEmit<false>(cam,maps,dust,row,stepX,chunkStart,chunkW,y);
    }
}

template<int stepX,int stepY,bool Native>
void blitNebulaGrid(const DustSetup& dust,const DustSample* grid,
                    std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    static_assert((stepX==4 && stepY==4) || (stepX==8 && stepY==8) || (stepX==16 && stepY==8),
                  "unexpected uniform dust tile geometry");
    static_assert(bandHeight%stepY==0 && width%stepX==0, "dust grid must divide strip and framebuffer");
    const int firstY=std::max(static_cast<int>(dust.gridY0),stripY0);
    const int endY=std::min(dust.box.bottom,stripY1);
    if (firstY>=endY) return;
    const int cols=dust.gridEndX-dust.gridFirstX;
    const int stride=dust.gridRowStride;
    int rowIdx=(firstY-dust.gridY0)/stepY;
    for (int y=firstY;y<endY;y+=stepY,++rowIdx) {
        assert(rowIdx>=0 && rowIdx+1<dust.gridRowCount);
        const DustSample* const r0=grid+rowIdx*stride;
        const DustSample* const r1=r0+stride;
        for (int c=0;c<cols;++c) {
            blitDustTile<stepX,stepY,Native>(dst,r0[c],r0[c+1],r1[c],r1[c+1],
                                             (dust.gridFirstX+c)*stepX,y,stripY1,yOffset);
        }
    }
}

template<bool Native>
void nebulaImpl(const DustSetup& dust,const SpaceMaps& maps,std::uint16_t* dst,
                int stripY0,int stripY1,int yOffset)
{
    if (!dust.visible || dust.gridRowCount<=0 || dust.box.bottom<=stripY0 || dust.box.top>=stripY1) return;
    const DustSample* const grid=maps.dustGrid.data();
    if (dust.gridStepX==4u) {
        blitNebulaGrid<4,4,Native>(dust,grid,dst,stripY0,stripY1,yOffset);
    } else if (dust.gridStepX==16u) {
        blitNebulaGrid<16,8,Native>(dust,grid,dst,stripY0,stripY1,yOffset);
    } else {
        blitNebulaGrid<8,8,Native>(dust,grid,dst,stripY0,stripY1,yOffset);
    }
}

StarSetup prepareStarImpl(const Camera& cam,const Star& star,double clock)
{
    const Vec center=cam.toView(star.center-cam.position);
    const float coronaRadius=star.radius*starCoronaScale;
    const auto box=sphereBounds(center,coronaRadius);
    if (box.empty()) return {{},{},{},{},box,0,0,0,0,0,0,0,0,0,star.kind,false,-1};
    const float distSq=dot(center,center);
    const float dist=std::sqrt(distSq);
    const float coronaApparentPx=apparentDiameterPx(distSq,coronaRadius);
    const float photoR2=star.radius*star.radius;
    const float coronaR2=coronaRadius*coronaRadius;
    const float tilt=starTraits(star.kind).spaceTilt;
    const float ct=std::cos(tilt), st=std::sin(tilt);
    const float angF=wrapAngleRad(clock,star.rotationRate);
    const float ca=std::cos(angF), sa=std::sin(angF);
    const Vec starX{ca,-st*sa,ct*sa};
    const Vec starY{0.0f,ct,st};
    const Vec starZ{-sa,-st*ca,ct*ca};
    const Vec starRight{dot(cam.side,starX),dot(cam.side,starY),dot(cam.side,starZ)};
    const Vec starUp{dot(cam.up,starX),dot(cam.up,starY),dot(cam.up,starZ)};
    const Vec starFwd{dot(cam.forward,starX),dot(cam.forward,starY),dot(cam.forward,starZ)};
    const float scale=dist*star.radius*pixelAngle;
    return {center,starRight,starUp,starFwd,box,distSq,coronaApparentPx,photoR2,1.0f/star.radius,photoR2-distSq,
            1.0f/coronaRadius,1.0f/coronaR2,coronaR2-distSq,8.5f*scale,star.kind,true,-1};
}

Color shadeStarPhotosphere(const StarSetup& s,const SpaceMaps::StarSurface* map,
                           Vec ray,float d,float invLen,float body)
{
    const float hit=fastSqrtPos(body);
    float temp;
    if (map) {
        const float invQ=invLen*invLen;
        const Vec viewNormal=(ray*((d-hit)*invQ)-s.center)*s.invRadius;
        const Vec starNormal=s.starRight*viewNormal.x+s.starUp*viewNormal.y+s.starFwd*viewNormal.z;
        temp=sampleStarTemp(*map,starNormal);
    } else {
        temp=starTraits(s.kind).analyticTemp;
    }
    const float mu=std::clamp(hit*s.invRadius*invLen,0.0f,1.0f);
    const float oneMinusMu=1.0f-mu;
    const unsigned kindIdx=starKindIndex(s.kind);
    const auto& style=starTraits(s.kind);
    const float limb=1.0f-style.spaceU1*oneMinusMu-style.spaceU2*oneMinusMu*oneMinusMu;
    const float facularLift=std::max(0.0f,temp-0.78f)*oneMinusMu*0.58f;
    const float chromo=(1.0f-smooth(0.0f,0.14f,mu))*style.spaceChromo;
    const float radiance=std::clamp(temp*(0.30f+0.86f*limb)+facularLift+chromo,0.0f,1.0f);
    const auto& c=starBlackbody[kindIdx][static_cast<int>(radiance*255.0f+0.5f)];
    return {c.r,c.g,c.b};
}

Color shadeStarCorona(const StarSetup& s,Vec ray,float d,float invLen,float coronaDisc)
{
    if (coronaDisc<=0.0f) return {0,0,0};
    const float s0=d*invLen;
    const float halfChord=fastSqrtPos(coronaDisc)*invLen;
    const float sExit=s0+halfChord;
    if (sExit<=0.0f) return {0,0,0};
    const float sEnter=std::max(0.0f,s0-halfChord);
    const float pathLen=sExit-sEnter;
    const float invQ=invLen*invLen;
    const float bSq=d>=0.0f ? std::max(s.photoR2,s.distSq-d*d*invQ) : s.distSq;
    const float taper=std::clamp(1.0f-bSq*s.invCoronaR2,0.0f,1.0f);
    if (taper<=0.0f) return {0,0,0};
    const float invU=s.photoR2*fastRecipPos(bSq);
    const float pathWeight=std::min(1.0f,pathLen*s.invCoronaR*0.65f);
    const Vec pClose=d>=0.0f ? (ray*(d*invQ)-s.center) : (s.center*-1.0f);
    const float invB=invSqrt(bSq);
    const Vec dirStar=(s.starRight*pClose.x+s.starUp*pClose.y+s.starFwd*pClose.z)*invB;
    const float eqWeight=std::max(0.0f,1.0f-dirStar.y*dirStar.y);
    const float eq2=eqWeight*eqWeight;
    const float eqLenSq=dirStar.x*dirStar.x+dirStar.z*dirStar.z;
    float azim=0.0f;
    if (eqLenSq>1e-4f) {
        const float invEq=invSqrt(eqLenSq);
        const float ex=dirStar.x*invEq;
        const float ez=dirStar.z*invEq;
        const float cos2=ex*ex-ez*ez;
        const float sin3=(3.0f*ex*ex-ez*ez)*ez;
        azim=0.20f*cos2+0.12f*sin3;
    }
    const float streamer=1.0f+eq2*(0.36f+azim);
    const float radial=taper*taper*(0.20f*invU+0.80f*invU*invU);
    const float intensity=std::clamp(radial*pathWeight*streamer,0.0f,1.0f);
    const int w=static_cast<int>(intensity*256.0f);
    if (w<=0) return {0,0,0};
    const auto& style=starTraits(s.kind);
    const Color tint=mix(toColor(style.coronaOuter),toColor(style.coronaInner),
                         static_cast<int>(std::clamp(invU*1.15f,0.0f,1.0f)*256.0f));
    return {(tint.r*w)>>8,(tint.g*w)>>8,(tint.b*w)>>8};
}

inline std::uint8_t starPointOccludedMask(const StarOccluders& occluders, float rx, float ry, float q)
{
    static_assert(maxActiveWorlds <= 8u, "starPointOccludedMask bitmask requires <= 8 worlds");
    std::uint8_t mask = 0u;
    const float qBound = 0.5f + 0.5f * q;
    for (unsigned oi = 0; oi < occluders.count; ++oi) {
        const auto& p = *occluders.planets[oi];
        const float dp = rx * p.center.x + ry * p.center.y + p.center.z;
        if (dp <= p.alongMargin2) continue;
        const float m2 = p.edgeMargin2 * qBound + p.alongMargin2 * p.alongMargin2;
        if (dp * dp + p.globe * q > m2) {
            mask = static_cast<std::uint8_t>(mask | (1u << oi));
        }
    }
    return mask;
}

// kind: 0 = empty space, 1 = photosphere interior, 2 = smooth outer corona,
//       3 = limb/photosphere detail, 4 = occluded by nearer opaque planet globe.
struct StarCorner { std::uint8_t r, g, b, kind, occ; };

StarCorner evalStarCorner(const StarSetup& s,const SpaceMaps::StarSurface* map,
                          float rx,float ry,float q,float d,float edgeMargin,std::uint8_t occ)
{
    const float body=d*d+s.photoTerm*q;
    if (d>0.0f && body>edgeMargin) {
        const Color c=shadeStarPhotosphere(s,map,{rx,ry,1.0f},d,invSqrt(q),body);
        return {static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                static_cast<std::uint8_t>(c.b),1,occ};
    }
    if (d<=0.0f || body<-edgeMargin) {
        const float coronaDisc=d*d+s.coronaTerm*q;
        if (coronaDisc<=0.0f) return {0,0,0,0,occ};
        const Color emit=shadeStarCorona(s,{rx,ry,1.0f},d,invSqrt(q),coronaDisc);
        const std::uint8_t k=(emit.r|emit.g|emit.b) ? 2 : 0;
        return {static_cast<std::uint8_t>(emit.r),static_cast<std::uint8_t>(emit.g),
                static_cast<std::uint8_t>(emit.b),k,occ};
    }
    return {0,0,0,3,occ};
}

StarCorner evalStarCornerAt(const StarSetup& s,const SpaceMaps::StarSurface* map,
                            int px,int py,float edgeMargin,std::uint8_t occ)
{
    const float rx=(px-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-py)*pixelAngle;
    const float q=rx*rx+(ry*ry+1.0f);
    const float d=rx*s.center.x+(ry*s.center.y+s.center.z);
    return evalStarCorner(s,map,rx,ry,q,d,edgeMargin,occ);
}

template<bool Native>
void renderStarImpl(const StarSetup& s,const SpaceMaps::StarSurface* map,const StarOccluders& occluders,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!s.visible || s.box.bottom<=stripY0 || s.box.top>=stripY1) return;
    const Rect box=s.box;
    if (occluders.count > 0u) {
        const int yLo = std::max(stripY0, box.top);
        const int yHi = std::min(stripY1, box.bottom);
        const auto cornerOcc = [&](int px, int py) {
            const float rx = (px - width * 0.5f) * pixelAngle;
            const float ry = (height * 0.5f - py) * pixelAngle;
            return starPointOccludedMask(occluders, rx, ry, rx * rx + ry * ry + 1.0f);
        };
        if ((cornerOcc(box.left, yLo) & cornerOcc(box.right, yLo) &
             cornerOcc(box.left, yHi) & cornerOcc(box.right, yHi)) != 0u) {
            return;
        }
    }
    const auto samplePixel=[&](int x,int y) {
        const Vec ray=rayAt(x+0.5f,y+0.5f);
        const float q=dot(ray,ray);
        const float d=dot(ray,s.center);
        const float body=d*d+s.photoTerm*q;
        const float invLen=invSqrt(q);
        auto& out=dst[(y-yOffset)*width+x];
        if (d>0.0f && body>=0.0f) {
            out=encodeColor<Native>(shadeStarPhotosphere(s,map,ray,d,invLen,body));
            return;
        }
        const float coronaDisc=d*d+s.coronaTerm*q;
        if (coronaDisc<=0.0f) return;
        const Color emit=shadeStarCorona(s,ray,d,invLen,coronaDisc);
        const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
        addCoronaPixel<Native>(out,emit.r,emit.g,emit.b,round);
    };

    const float tierPx=std::max(s.coronaApparentPx,
                                static_cast<float>(std::max(box.right-box.left,box.bottom-box.top)));
    if (tierPx>=48.0f) {
        constexpr int step=8;
        const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
        const int yEnd=std::min(box.bottom,stripY1);
        if (yStart>=yEnd) return;
        std::array<StarCorner,width/step+2> rows[2];
        const int columns=(box.right-box.left+step-1)/step;
        const float edgeMargin8=2.0f*s.edgeMargin4;
        const auto evalPoint=[&](int px,int py) -> StarCorner {
            return evalStarCornerAt(s,map,px,py,s.edgeMargin4,0u);
        };
        const auto evalRow=[&](auto& samples,int y) {
            const float ry=(height*0.5f-y)*pixelAngle;
            const float qy=ry*ry+1.0f;
            const float dyz=ry*s.center.y+s.center.z;
            for (int i=0;i<=columns;++i) {
                const float rx=(box.left+i*step-width*0.5f)*pixelAngle;
                const float q=rx*rx+qy;
                if (occluders.count>0u) {
                    const std::uint8_t occ=starPointOccludedMask(occluders,rx,ry,q);
                    if (occ!=0u) {
                        samples[i]={0,0,0,4,occ};
                        continue;
                    }
                }
                samples[i]=evalStarCorner(s,map,rx,ry,q,rx*s.center.x+dyz,edgeMargin8,0u);
            }
        };
        const auto drawSub4=[&](StarCorner a,StarCorner b,StarCorner c,StarCorner d,int x,int y,int endX,int endY) {
            const int dy0=std::max(0,stripY0-y);
            const int dy1=std::min(endY,stripY1-y);
            if (dy0>=dy1 || endX<=0) return;
            if (a.kind==1 && b.kind==1 && c.kind==1 && d.kind==1) {
                const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                for (int dy=dy0;dy<dy1;++dy) {
                    const Color left=mix(ca,cc,32+dy*64);
                    const Color right=mix(cb,cd,32+dy*64);
                    auto* span=dst+(y+dy-yOffset)*width+x;
                    const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                    int pr=left.r*8+dr, pg=left.g*8+dg, pb=left.b*8+db;
                    for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db) {
                        span[dx]=encodeRgb565<Native>(pr>>6,pg>>5,pb>>6);
                    }
                }
            } else if ((a.kind==0 || a.kind==2) && (b.kind==0 || b.kind==2) &&
                       (c.kind==0 || c.kind==2) && (d.kind==0 || d.kind==2)) {
                if (!(a.kind|b.kind|c.kind|d.kind)) return;
                const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                for (int dy=dy0;dy<dy1;++dy) {
                    const int gy=y+dy;
                    const int dEven=(gy&1) ? 224 : 32;
                    const int dOdd=(gy&1) ? 96 : 160;
                    const int dToggle=dEven^dOdd;
                    int round=(x&1) ? dOdd : dEven;
                    const Color left=mix(ca,cc,32+dy*64);
                    const Color right=mix(cb,cd,32+dy*64);
                    auto* span=dst+(gy-yOffset)*width+x;
                    const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                    int pr=left.r*8+dr, pg=left.g*8+dg, pb=left.b*8+db;
                    for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db,round^=dToggle) {
                        addCoronaPixel<Native>(span[dx],pr>>3,pg>>3,pb>>3,round);
                    }
                }
            } else {
                for (int dy=dy0;dy<dy1;++dy) {
                    for (int dx=0;dx<endX;++dx) samplePixel(x+dx,y+dy);
                }
            }
        };
        int near=0, far=1;
        evalRow(rows[near],yStart);
        for (int y=yStart;y<yEnd;y+=step) {
            evalRow(rows[far],y+step);
            const int dy0=std::max(0,stripY0-y);
            const int endY=std::min(step,box.bottom-y);
            const int dy1=std::min(endY,stripY1-y);
            for (int i=0;i<columns;++i) {
                const int x=box.left+i*step;
                auto& ra=rows[near][i];
                auto& rb=rows[near][i+1];
                auto& rc=rows[far][i];
                auto& rd=rows[far][i+1];
                if ((ra.occ & rb.occ & rc.occ & rd.occ)!=0u) continue;
                // Cache resolved limb-straddling corners back into rows[] while preserving .occ
                // so neighboring occluded tiles still skip and shared limb corners evaluate once.
                if (ra.kind==4u) ra=evalStarCornerAt(s,map,x,y,edgeMargin8,ra.occ);
                if (rb.kind==4u) rb=evalStarCornerAt(s,map,x+step,y,edgeMargin8,rb.occ);
                if (rc.kind==4u) rc=evalStarCornerAt(s,map,x,y+step,edgeMargin8,rc.occ);
                if (rd.kind==4u) rd=evalStarCornerAt(s,map,x+step,y+step,edgeMargin8,rd.occ);
                const StarCorner a=ra, b=rb, c=rc, d=rd;
                const int endX=std::min(step,box.right-x);
                if ((a.kind==0 || a.kind==2) && (b.kind==0 || b.kind==2) &&
                    (c.kind==0 || c.kind==2) && (d.kind==0 || d.kind==2)) {
                    if (!(a.kind|b.kind|c.kind|d.kind)) continue;
                    const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                    for (int dy=dy0;dy<dy1;++dy) {
                        const int gy=y+dy;
                        const int dEven=(gy&1) ? 224 : 32;
                        const int dOdd=(gy&1) ? 96 : 160;
                        const int dToggle=dEven^dOdd;
                        int round=(x&1) ? dOdd : dEven;
                        const Color left=mix(ca,cc,16+dy*32);
                        const Color right=mix(cb,cd,16+dy*32);
                        auto* span=dst+(gy-yOffset)*width+x;
                        const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                        int pr=left.r*16+dr, pg=left.g*16+dg, pb=left.b*16+db;
                        for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db,round^=dToggle) {
                            addCoronaPixel<Native>(span[dx],pr>>4,pg>>4,pb>>4,round);
                        }
                    }
                    continue;
                }
                const int w0=std::min(4,endX), w1=endX-w0;
                const int h0=std::min(4,endY), h1=endY-h0;
                const StarCorner a4=(a.kind==3) ? evalPoint(x,y) : a;
                const StarCorner b4=(w1>0 && b.kind==3) ? evalPoint(x+8,y) : b;
                const StarCorner c4=(h1>0 && c.kind==3) ? evalPoint(x,y+8) : c;
                const StarCorner d4=(w1>0 && h1>0 && d.kind==3) ? evalPoint(x+8,y+8) : d;
                const StarCorner topM=evalPoint(x+4,y);
                const StarCorner leftM=evalPoint(x,y+4);
                const StarCorner midM=evalPoint(x+4,y+4);
                const StarCorner rightM=(w1>0) ? evalPoint(x+8,y+4) : StarCorner{0,0,0,0,0};
                const StarCorner botM=(h1>0) ? evalPoint(x+4,y+8) : StarCorner{0,0,0,0,0};
                drawSub4(a4,topM,leftM,midM,x,y,w0,h0);
                if (w1>0) drawSub4(topM,b4,midM,rightM,x+4,y,w1,h0);
                if (h1>0) {
                    drawSub4(leftM,midM,c4,botM,x,y+4,w0,h1);
                    if (w1>0) drawSub4(midM,rightM,botM,d4,x+4,y+4,w1,h1);
                }
            }
            std::swap(near,far);
        }
        return;
    }

    const int y0=std::max(stripY0,box.top);
    const int y1=std::min(stripY1,box.bottom);
    for (int y=y0;y<y1;++y) {
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        for (int x=box.left;x<box.right;++x) {
            if (occluders.count>0u) {
                const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
                if (starPointOccludedMask(occluders,rx,ry,rx*rx+qy)!=0u) continue;
            }
            samplePixel(x,y);
        }
    }
}

Rect ringScreenBounds(Vec center,Vec uAxis,Vec vAxis,float outerR)
{
    // Regular octagon circumscribing the outer ring circle (R8 = outerR / cos(pi/8)) clipped to z >= nearPlane.
    constexpr float kOctScale = 1.0823922f;
    constexpr float kDiag = 0.70710678f;
    constexpr float cosOct[8]{1.0f, kDiag, 0.0f, -kDiag, -1.0f, -kDiag, 0.0f, kDiag};
    constexpr float sinOct[8]{0.0f, kDiag, 1.0f, kDiag, 0.0f, -kDiag, -1.0f, -kDiag};
    const float r8 = outerR * kOctScale;
    Vec verts[8];
    for (int i=0;i<8;++i) {
        verts[i]=center+uAxis*(r8*cosOct[i])+vAxis*(r8*sinOct[i]);
    }
    float minX=1e9f, maxX=-1e9f;
    float minY=1e9f, maxY=-1e9f;
    bool any=false;
    auto include=[&](Vec p) {
        const float invZ=focal/p.z;
        const float sx=std::clamp(width*0.5f+p.x*invZ,-2.0f,static_cast<float>(width)+2.0f);
        const float sy=std::clamp(height*0.5f-p.y*invZ,-2.0f,static_cast<float>(height)+2.0f);
        minX=std::min(minX,sx);
        maxX=std::max(maxX,sx);
        minY=std::min(minY,sy);
        maxY=std::max(maxY,sy);
        any=true;
    };
    for (int i=0;i<8;++i) {
        const Vec a=verts[i];
        const Vec b=verts[(i+1)&7];
        const bool aIn=a.z>=nearPlane;
        const bool bIn=b.z>=nearPlane;
        if (aIn) include(a);
        if (aIn!=bIn) {
            const float t=(nearPlane-a.z)/(b.z-a.z);
            include({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,nearPlane});
        }
    }
    if (!any) return {0,0,0,0};
    const int left=std::clamp(static_cast<int>(std::floor(minX))-1,0,width);
    const int right=std::clamp(static_cast<int>(std::ceil(maxX))+1,0,width);
    const int top=std::clamp(static_cast<int>(std::floor(minY))-1,0,height);
    const int bottom=std::clamp(static_cast<int>(std::ceil(maxY))+1,0,height);
    if (left>=right || top>=bottom) return {0,0,0,0};
    return {left,top,right,bottom};
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
Color analyticPlanetAlbedo(const PlanetSetup& p,Vec bodyNormal)
{
    const auto& wt=worldTraits(p.kind);
    const float absLat=std::abs(bodyNormal.y);
    switch (p.kind) {
    case WorldKind::gasGiant: {
        const auto& pal=gasGiantPalette(p.seed);
        const float wave=0.50f+0.38f*fastWave(absLat*5.0f+0.35f);
        const int tone=static_cast<int>(std::clamp(wave,0.0f,1.0f)*255.0f);
        Color albedo=tone<128 ? mix(pal.belt,pal.band,tone*2)
                              : mix(pal.band,pal.zone,(tone-128)*2);
        const float polar=smooth(0.60f,0.96f,absLat);
        if (polar>0.0f) albedo=mix(albedo,pal.pole,weight(polar*0.80f));
        return albedo;
    }
    case WorldKind::canyonRocky: {
        const float region=noise(bodyNormal*5.2f,p.seed);
        const float across=dot(bodyNormal,p.channelAcross);
        const float bank=smooth(0.024f,0.118f,std::abs(across-0.108f-region*0.095f));
        const float mesa=smooth(-0.26f,0.42f,region);
        const float slope=-13.0f+bank*(33.0f+mesa*19.0f)+region*10.0f;
        const float toneF=0.26f+slope*0.016f;
        const int tone=static_cast<int>(std::clamp(toneF,0.0f,1.0f)*255.0f);
        return tone<128 ? mix(toColor(wt.orbitBasin),toColor(wt.orbitPlain),tone*2)
                        : mix(toColor(wt.orbitPlain),toColor(wt.orbitRidge),(tone-128)*2);
    }
    case WorldKind::geothermalIce: {
        const float region=noise(bodyNormal*5.2f,p.seed);
        const float across=dot(bodyNormal,p.channelAcross);
        const float basin=smooth(0.030f,0.205f,std::abs(across+0.03f+region*0.092f));
        const float shelf=smooth(-0.28f,0.49f,region);
        // Substitute spatial mean fissure density (~0.14) so the single-octave fallback stays smooth without 18x folds aliasing.
        const float cover=std::clamp(0.31f+basin*0.49f+shelf*0.21f-0.14f*0.49f,0.0f,1.0f);
        const float frost=smooth(0.61f,0.93f,absLat);
        const float toneF=0.07f+0.76f*cover+0.21f*frost;
        const int tone=static_cast<int>(std::clamp(toneF,0.0f,1.0f)*255.0f);
        return tone<128 ? mix(toColor(wt.orbitBasin),toColor(wt.orbitPlain),tone*2)
                        : mix(toColor(wt.orbitPlain),toColor(wt.orbitRidge),(tone-128)*2);
    }
    }
    return toColor(wt.orbitPlain);
}

struct PlanetShadeExtra {
    // Packed lat (bits 0..11, signed Q11), day (bits 12..23, signed Q11), limb (bits 24..31, Q9).
    std::uint32_t geom;
    std::uint16_t albedo565;
};

FAR_DAYLIGHT_ALWAYS_INLINE float sampleRingShadowAlpha(const SpaceMaps::RingLutSlot& ringSlot,
                                                       float fIdx,float loF,float hiF)
{
    constexpr float lutNf=static_cast<float>(SpaceMaps::ringLutSize);
    const float spanF=hiF-loF;
    if (spanF<=1.0f) {
        if (fIdx<0.0f || fIdx>=lutNf) return 0.0f;
        return static_cast<float>(ringSlot.texels[static_cast<int>(fIdx)].alpha);
    }
    if (hiF<=0.0f || loF>=lutNf) return 0.0f;
    const auto* prefix=ringSlot.shadowAlphaPrefix.data();
    const auto* texels=ringSlot.texels.data();
    auto evalPrefix=[prefix,texels](float pos) -> float {
        if (pos<=0.0f) return 0.0f;
        if (pos>=lutNf) return static_cast<float>(prefix[SpaceMaps::ringLutSize]);
        const int k=static_cast<int>(pos);
        return static_cast<float>(prefix[k])+(pos-static_cast<float>(k))*static_cast<float>(texels[k].alpha);
    };
    return (evalPrefix(hiF)-evalPrefix(loF))*fastRecipPos(spanF);
}

FAR_DAYLIGHT_ALWAYS_INLINE float evalRingShadow(const SpaceMaps::RingLutSlot& ringSlot,
                                                float lat,float day,float invRingSunDot,
                                                float rInRatioSq,float rOutRatioSq,
                                                float invScale,float halfU,
                                                std::uint8_t* shadowTag=nullptr)
{
    const float uRay=-lat*invRingSunDot;
    const float uHi=uRay+halfU;
    if (uHi<=0.0f) return 1.0f;
    const float uLo=std::max(0.0f,uRay-halfU);
    const float twoDay=2.0f*day;
    const float qSqLo=1.0f+uLo*(twoDay+uLo);
    const float qSqHi=1.0f+uHi*(twoDay+uHi);
    if (qSqHi>rInRatioSq && qSqLo<rOutRatioSq) {
        const float uMid=std::max(0.0f,uRay);
        const float qSq=1.0f+uMid*(twoDay+uMid);
        const float fIdx=(qSq-rInRatioSq)*invScale;
        const float loF=(qSqLo-rInRatioSq)*invScale;
        const float hiF=(qSqHi-rInRatioSq)*invScale;
        float alpha=sampleRingShadowAlpha(ringSlot,fIdx,loF,hiF);
        if (uRay<halfU) {
            alpha*=uHi*fastRecipPos(2.0f*halfU);
        }
        if (shadowTag) *shadowTag=2u;
        return 1.0f-alpha*(0.88f/256.0f);
    }
    if (shadowTag && qSqLo>=rOutRatioSq) {
        *shadowTag=3u;
    }
    return 1.0f;
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
Color shadePlanetSurface(const PlanetSetup& p,const SpaceMaps::Surface* map,
                         const SpaceMaps::RingLutSlot* ringSlot,
                         Vec ray,float projected,float square,float body,float air,
                         std::uint8_t* shadowTag=nullptr,PlanetShadeExtra* extra=nullptr)
{
    const float invHit=(body>1e-12f) ? invSqrt(body) : 0.0f;
    const float hit=body*invHit;
    const Vec normal=(ray*((projected-hit)*fastRecipPos(square))-p.center)*p.inverseRadius;
    const Vec bodyNormal{dot(normal,p.eqRight),dot(normal,p.eqUp),dot(normal,p.eqFwd)};
    const Color albedo=map ? surfaceLight(*map,bodyNormal) : analyticPlanetAlbedo(p,bodyNormal);
    const float rawDay=dot(normal,p.sun);
    float day=std::clamp(rawDay,0.0f,1.0f);
    // Pure geometric ring-shadow zone tags (low 2 bits): 1 = unshadowed inner/night,
    // 2 = active ring-shadow footprint [rIn, rOut], 3 = unshadowed outer.
    if (shadowTag) *shadowTag=1u;
    if (p.hasRing && ringSlot && day>0.0f && p.invRingSunDot!=0.0f) {
        day*=evalRingShadow(*ringSlot,bodyNormal.y,day,p.invRingSunDot,p.rInRatioSq,p.rOutRatioSq,
                            p.invRingRatioSqScale,p.ringShadowHalfU,shadowTag);
    }
    const Color lit=mix(p.nightColor,albedo,weight(0.055f+0.945f*day));
    const float airDiff=air-body;
    const float uAir=airDiff*(invHit*invHit);
    const float limb=(invHit>0.0f && uAir<=0.25f)
        ? (airDiff*invHit*(0.5f-uAir*(0.125f-0.0625f*uAir)))*p.inverseRadius
        : (fastSqrtPos(air)-hit)*p.inverseRadius;
    if (extra) {
        const int latQ11=std::clamp(static_cast<int>(std::clamp(bodyNormal.y,-1.0f,1.0f)*2047.0f),-2047,2047);
        const int dayQ11=std::clamp(static_cast<int>(std::clamp(rawDay,-1.0f,1.0f)*2047.0f),-2047,2047);
        const unsigned limbQ9=static_cast<unsigned>(std::clamp(static_cast<int>(limb*512.0f+0.5f),0,255));
        extra->geom=(static_cast<std::uint32_t>(latQ11)&0xfffu) |
                    ((static_cast<std::uint32_t>(dayQ11)&0xfffu)<<12) |
                    (limbQ9<<24);
        extra->albedo565=packNative(albedo);
    }
    return mix(lit,p.airColor,weight(limb*(0.25f+2.6f*day)));
}

PlanetSetup preparePlanetImpl(const Camera& cam,const World& world,Vec starLight)
{
    PlanetSetup p{};
    p.kind=world.kind;
    p.seed=world.seed;
    p.cacheSlot=-1;
    p.ringLutSlot=-1;
    const Vec center=cam.toView(world.center-cam.position);
    const auto& wt=worldTraits(world.kind);
    const float atmosphereRadius=world.radius*wt.orbitAtmosphereScale;
    const Rect box=sphereBounds(center,atmosphereRadius);
    const bool visible=!box.empty();
    const bool hasRing=hasWorldRings(world);

    // Orthonormal equatorial basis aligned with ringNormal and rotated by spinAngle (matches worldToBody for +Y).
    const Vec axisY=unit(world.ringNormal,{0.0f,1.0f,0.0f});
    const Vec baseX=unit(cross(axisY,{0.0f,0.0f,1.0f}),{1.0f,0.0f,0.0f});
    const Vec baseZ=cross(baseX,axisY);
    const Vec axisX=baseX*world.spinCos-baseZ*world.spinSin;
    const Vec axisZ=baseX*world.spinSin+baseZ*world.spinCos;
    const Vec eqRight=cam.toView(axisX);
    const Vec eqUp=cam.toView(axisY);
    const Vec eqFwd=cam.toView(axisZ);

    Rect ringBox{0,0,0,0};
    if (hasRing) ringBox=ringScreenBounds(center,eqRight,eqFwd,world.ringOuterRadius);
    const bool ringVisible=hasRing && !ringBox.empty();
    if (!visible && !ringVisible) return p;

    const float distanceSquared=dot(center,center);
    const float globe=world.radius*world.radius-distanceSquared;
    const float shell=atmosphereRadius*atmosphereRadius-distanceSquared;
    const float dist=std::sqrt(distanceSquared);
    const float scale=dist*world.radius*pixelAngle;
    const float invR=1.0f/world.radius;
    const Vec sun=cam.toView(starLight);
    // Exact conservative atmosphere culling bounds for 2x2 half-diagonal a2 = 0.5*sqrt(2)*|C|*pixelAngle;
    // 4x4 (1.5*sqrt(2)) and 8x8 (3.5*sqrt(2)) scale linearly by 3x and 7x (quad terms by 9x and 49x).
    const float a2=0.70710678f*dist*pixelAngle;

    p.center=center;
    p.sun=sun;
    p.eqRight=eqRight;
    p.eqUp=eqUp;
    p.eqFwd=eqFwd;
    p.channelAcross=world.channelAcross;
    p.box=box;
    p.ringBox=ringBox;
    p.globe=globe;
    p.shell=shell;
    p.inverseRadius=invR;
    p.apparentPx=apparentDiameterPx(distanceSquared,atmosphereRadius);
    // 2x2 limb guard scales by exact AM-GM q bound (0.5 + 0.5*q >= sqrt(q)) in drawCell;
    // 4x4/8x8 are limb-glow smoothness guards (convex sphere corners already guarantee interior containment).
    p.edgeMargin2=1.44f*scale;
    p.edgeMargin4=2.8f*scale;
    p.edgeMargin8=6.5f*scale;
    p.edgeMargin16=14.0f*scale;
    p.outerLin2=2.08f*atmosphereRadius*a2;
    p.outerQuad2=(1.04f*a2)*(1.04f*a2);
    p.alongMargin2=a2;
    p.nightColor=toColor(wt.orbitNight);
    p.airColor=world.kind==WorldKind::gasGiant ? gasGiantPalette(world.seed).air : toColor(wt.orbitAir);
    p.visible=visible;
    p.ringVisible=ringVisible;
    p.hasRing=hasRing;
    if (hasRing) {
        p.planeD=dot(center,eqUp);
        const float sunDotEqUp=dot(sun,eqUp);
        p.invRingSunDot=std::abs(sunDotEqUp)>1e-4f ? (1.0f/sunDotEqUp) : 0.0f;
        p.rInRatio=world.ringInnerRadius*invR;
        p.rInRatioSq=p.rInRatio*p.rInRatio;
        p.rOutRatio=world.ringOuterRadius*invR;
        p.rOutRatioSq=p.rOutRatio*p.rOutRatio;
        p.invRingRatioSqScale=static_cast<float>(SpaceMaps::ringLutSize)/(p.rOutRatioSq-p.rInRatioSq);
        p.ringShadowHalfU=std::abs(p.invRingSunDot)/std::max(p.apparentPx,1.0f);
        const Vec centerR=center*invR;
        p.ringCenterU=dot(centerR,eqRight);
        p.ringCenterV=dot(centerR,eqFwd);
        p.ringSunU=dot(sun,eqRight);
        p.ringSunV=dot(sun,eqFwd);
        const float sunInc=0.38f+0.62f*std::min(1.0f,std::abs(sunDotEqUp)*2.4f);
        // Camera-from-center is -center, so dot(-center, eqUp) = -planeD; same sign as sunDotEqUp means front-lit.
        const float sideFactor=(sunDotEqUp*p.planeD<=0.0f) ? 1.0f : 0.62f;
        p.ringBaseLight=0.95f*sunInc*sideFactor;
    }
    return p;
}

template<int Step,bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void fillPlanetPatchImpl(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                                                    std::uint32_t c,std::uint32_t d)
{
    static_assert(Step==4 || Step==8 || Step==16, "unexpected planet patch step");
    if (a==b && a==c && a==d) {
        const Color ca{static_cast<int>((a>>16)&255u),static_cast<int>((a>>8)&255u),static_cast<int>(a&255u)};
        const std::uint16_t flat=encodeColor<Native>(ca);
        if ((reinterpret_cast<std::uintptr_t>(span)&3u)==0) {
            const std::uint32_t pair=static_cast<std::uint32_t>(flat)|(static_cast<std::uint32_t>(flat)<<16);
            for (int dy=0;dy<Step;++dy,span+=width) {
                auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span,4));
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int k=0;k<(Step>>1);++k) out32[k]=pair;
            }
            return;
        }
        for (int dy=0;dy<Step;++dy,span+=width) {
            for (int dx=0;dx<Step;++dx) span[dx]=flat;
        }
        return;
    }
    const int ar=static_cast<int>((a>>16)&255u), ag=static_cast<int>((a>>8)&255u), ab=static_cast<int>(a&255u);
    const int br=static_cast<int>((b>>16)&255u), bg=static_cast<int>((b>>8)&255u), bb=static_cast<int>(b&255u);
    const int cr=static_cast<int>((c>>16)&255u), cg=static_cast<int>((c>>8)&255u), cb=static_cast<int>(c&255u);
    const int dr0=static_cast<int>((d>>16)&255u), dg0=static_cast<int>((d>>8)&255u), db0=static_cast<int>(d&255u);
    constexpr int axisScale=2*Step;
    const int dlr=cr-ar, dlg=cg-ag, dlb=cb-ab;
    const int drr=dr0-br, drg=dg0-bg, drb=db0-bb;
    int lr=ar*axisScale+dlr;
    int lg=ag*axisScale+dlg;
    int lb=ab*axisScale+dlb;
    int rr=br*axisScale+drr;
    int rg=bg*axisScale+drg;
    int rb=bb*axisScale+drb;
    const int stepLr=2*dlr, stepLg=2*dlg, stepLb=2*dlb;
    const int stepRr=2*drr, stepRg=2*drg, stepRb=2*drb;
    for (int dy=0;dy<Step;++dy,lr+=stepLr,lg+=stepLg,lb+=stepLb,rr+=stepRr,rg+=stepRg,rb+=stepRb,span+=width) {
        int pr, pg, pb, sr, sg, sb;
        if constexpr (Step==16) {
            const int lrs=lr>>2, lgs=lg>>2, lbs=lb>>2;
            const int rrs=rr>>2, rgs=rg>>2, rbs=rb>>2;
            const int dr=rrs-lrs, dg=rgs-lgs, db=rbs-lbs;
            pr=(lrs<<5)+dr; pg=(lgs<<5)+dg; pb=(lbs<<5)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        } else if constexpr (Step==8) {
            const int dr=rr-lr, dg=rg-lg, db=rb-lb;
            pr=(lr<<4)+dr; pg=(lg<<4)+dg; pb=(lb<<4)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        } else {
            const int dr=(rr-lr)*4, dg=(rg-lg)*4, db=(rb-lb)*4;
            pr=(lr<<5)+dr; pg=(lg<<5)+dg; pb=(lb<<5)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        }
        if constexpr (Native) {
            if ((reinterpret_cast<std::uintptr_t>(span)&3u)==0) {
                // Exact 2's-complement packed RB stepping: pb stays in [0..65280], so negative sb carry cancels -1 borrow.
                std::uint32_t rbPack=(static_cast<std::uint32_t>(pr)<<16)|static_cast<std::uint32_t>(pb);
                const std::uint32_t drbPack=(static_cast<std::uint32_t>(sr)<<16)+static_cast<std::uint32_t>(sb);
                auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span,4));
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int k=0;k<(Step>>1);++k) {
                    const std::uint32_t p0=((rbPack>>16)&0xf800u)|
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u)|
                                           ((rbPack>>11)&0x001fu);
                    rbPack+=drbPack; pg+=sg;
                    const std::uint32_t p1=((rbPack>>16)&0xf800u)|
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u)|
                                           ((rbPack>>11)&0x001fu);
                    rbPack+=drbPack; pg+=sg;
                    out32[k]=p0|(p1<<16);
                }
                continue;
            }
            for (int dx=0;dx<Step;++dx,pr+=sr,pg+=sg,pb+=sb) {
                span[dx]=static_cast<std::uint16_t>(
                    (static_cast<std::uint32_t>(pr)&0xf800u) |
                    ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                    (static_cast<std::uint32_t>(pb)>>11));
            }
        } else {
            for (int dx=0;dx<Step;++dx,pr+=sr,pg+=sg,pb+=sb) {
                const auto raw=static_cast<std::uint16_t>(
                    (static_cast<std::uint32_t>(pr)&0xf800u) |
                    ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                    (static_cast<std::uint32_t>(pb)>>11));
                span[dx]=__builtin_bswap16(raw);
            }
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void fillPlanetPatch8Native(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                            std::uint32_t c,std::uint32_t d)
{
    fillPlanetPatchImpl<8,true>(span,a,b,c,d);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void fillPlanetPatch16Native(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                             std::uint32_t c,std::uint32_t d)
{
    fillPlanetPatchImpl<16,true>(span,a,b,c,d);
}

template<int Step,bool Native>
inline void fillPlanetPatch(Color ca,Color cb,Color cc,Color cd,
                            std::uint16_t* dst,int x,int y,int yOffset)
{
    auto pack=[](Color c) -> std::uint32_t {
        return (static_cast<std::uint32_t>(c.r)<<16)|(static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
    };
    auto* span=dst+(y-yOffset)*width+x;
    const std::uint32_t pa=pack(ca), pb=pack(cb), pc=pack(cc), pd=pack(cd);
    if constexpr (Native && Step==8) {
        fillPlanetPatch8Native(span,pa,pb,pc,pd);
    } else if constexpr (Native && Step==16) {
        fillPlanetPatch16Native(span,pa,pb,pc,pd);
    } else {
        fillPlanetPatchImpl<Step,Native>(span,pa,pb,pc,pd);
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t shadeShadowCell(float lat,float dayRaw,int ar,int ag,int ab,float limb,
                                                         float invRingSunDot,float rInRatioSq,float rOutRatioSq,
                                                         float invScale,float halfU,
                                                         const SpaceMaps::RingLutSlot& ringSlot,
                                                         Color nightCol,Color airCol)
{
    float day=std::clamp(dayRaw,0.0f,1.0f);
    if (day>0.0f) {
        day*=evalRingShadow(ringSlot,lat,day,invRingSunDot,rInRatioSq,rOutRatioSq,invScale,halfU);
    }
    const Color lit=mix(nightCol,{ar,ag,ab},weight(0.055f+0.945f*day));
    return encodeColor<Native>(mix(lit,airCol,weight(limb*(0.25f+2.6f*day))));
}

struct PlanetShadowBlockDesc {
    std::uint32_t ga, gb, gc, gd;
    std::uint16_t aa, ab, ac, ad;
    std::uint16_t* dst;
    int x, y, yOffset;
};

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawPlanetShadowBlock8Impl(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                                           const PlanetShadowBlockDesc& b)
{
    const Color nightCol=p.nightColor;
    const Color airCol=p.airColor;
    constexpr float kInvQ11=1.0f/2047.0f;
    constexpr float kInvQ9=1.0f/512.0f;
    auto dec12=[](std::uint32_t u) -> float {
        const int v=static_cast<int>(u&0xfffu);
        return static_cast<float>(v>=2048 ? v-4096 : v)*kInvQ11;
    };
    const float latA=dec12(b.ga), latB=dec12(b.gb), latC=dec12(b.gc), latD=dec12(b.gd);
    const float dayA=dec12(b.ga>>12), dayB=dec12(b.gb>>12), dayC=dec12(b.gc>>12), dayD=dec12(b.gd>>12);
    const float limbA=static_cast<float>(b.ga>>24)*kInvQ9, limbB=static_cast<float>(b.gb>>24)*kInvQ9;
    const float limbC=static_cast<float>(b.gc>>24)*kInvQ9, limbD=static_cast<float>(b.gd>>24)*kInvQ9;
    const float invRingSunDot=p.invRingSunDot;
    const float rInRatioSq=p.rInRatioSq, rOutRatioSq=p.rOutRatioSq, invScale=p.invRingRatioSqScale;
    const float halfU=p.ringShadowHalfU;
    const auto& ringLutRef=*ringSlot;

    const int arA=((b.aa>>11)&31)<<3, agA=((b.aa>>5)&63)<<2, abA=(b.aa&31)<<3;
    const int arB=((b.ab>>11)&31)<<3, agB=((b.ab>>5)&63)<<2, abB=(b.ab&31)<<3;
    const int arC=((b.ac>>11)&31)<<3, agC=((b.ac>>5)&63)<<2, abC=(b.ac&31)<<3;
    const int arD=((b.ad>>11)&31)<<3, agD=((b.ad>>5)&63)<<2, abD=(b.ad&31)<<3;
    auto* dst=b.dst;
    const int x=b.x, y=b.y, yOffset=b.yOffset;

    for (int dy=0;dy<8;++dy) {
        const float fy=(static_cast<float>(dy)+0.5f)*0.125f;
        const int wy=2*dy+1; // out of 16
        const int lr=arA*16+(arC-arA)*wy, lg=agA*16+(agC-agA)*wy, lb=abA*16+(abC-abA)*wy;
        const int rr=arB*16+(arD-arB)*wy, rg=agB*16+(agD-agB)*wy, rb=abB*16+(abD-abB)*wy;
        const float latL=latA+(latC-latA)*fy, latR=latB+(latD-latB)*fy;
        const float dayL=dayA+(dayC-dayA)*fy, dayR=dayB+(dayD-dayB)*fy;
        const float lmbL=limbA+(limbC-limbA)*fy, lmbR=limbB+(limbD-limbB)*fy;
        const float dLat=(latR-latL)*0.125f, dDay=(dayR-dayL)*0.125f, dLmb=(lmbR-lmbL)*0.125f;
        float lat=latL+0.5f*dLat, day=dayL+0.5f*dDay, lmb=lmbL+0.5f*dLmb;
        const int dr=rr-lr, dg=rg-lg, db=rb-lb;
        int pr=lr*16+dr, pg=lg*16+dg, pb=lb*16+db;
        const int sr=2*dr, sg=2*dg, sb=2*db;
        auto* row=dst+(y+dy-yOffset)*width+x;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (int dx=0;dx<8;++dx,lat+=dLat,day+=dDay,lmb+=dLmb,pr+=sr,pg+=sg,pb+=sb) {
            row[dx]=shadeShadowCell<Native>(lat,day,pr>>8,pg>>8,pb>>8,lmb,
                                            invRingSunDot,rInRatioSq,rOutRatioSq,invScale,halfU,
                                            ringLutRef,nightCol,airCol);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawPlanetShadowBlock8Native(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                  const PlanetShadowBlockDesc& b)
{
    drawPlanetShadowBlock8Impl<true>(p,ringSlot,b);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawPlanetShadowBlock8Swapped(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                   const PlanetShadowBlockDesc& b)
{
    drawPlanetShadowBlock8Impl<false>(p,ringSlot,b);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawPlanetShadowBlock8(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                                       const PlanetShadowBlockDesc& b)
{
    if constexpr (Native) drawPlanetShadowBlock8Native(p,ringSlot,b);
    else drawPlanetShadowBlock8Swapped(p,ringSlot,b);
}

struct PatchCorner { std::uint8_t r, g, b, inside; };

inline PatchCorner unpackCorner(std::uint32_t packed)
{
    return {static_cast<std::uint8_t>((packed>>16)&255u),
            static_cast<std::uint8_t>((packed>>8)&255u),
            static_cast<std::uint8_t>(packed&255u),
            static_cast<std::uint8_t>(packed>>24)};
}

// True iff all four corners lie cleanly outside the ring-shadow band on the same side
// (all inner/night = 1 or all outer = 3), guaranteeing zero ring shadow inside the tile.
inline bool sameUnshadowedZone(std::uint8_t c0,std::uint8_t c1,std::uint8_t c2,std::uint8_t c3)
{
    return (c0==1u || c0==3u) && c0==c1 && c0==c2 && c0==c3;
}

struct PlanetCtx {
    const PlanetSetup* p;
    const SpaceMaps::Surface* map;
    const SpaceMaps::RingLutSlot* ringSlot;
    const SpaceMaps::RingBlendEntry* ringBlend;
    std::uint16_t* dst;
    Vec ringEqN;
    float ringAbsD, ringHaloMargin, a2Sq;
    float outerLin4, outerQuad4, alongMargin4;
    float outerLin8, outerQuad8, alongMargin8;
    float outerLin16, outerQuad16, alongMargin16;
    int stripY0, stripY1, yOffset;
    bool hasRingHalo, hasRingShadow, thinRingShadow;
};

struct Sub4Tile {
    PatchCorner a, b, c, d;
    int x, y;
};

struct Sub8Tile {
    PatchCorner a, b, c, d;
    PlanetShadeExtra ea, eb, ec, ed;
    int x, y;
};

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
std::uint32_t planetEvalCorner(const PlanetCtx& ctx,int px,int py,PlanetShadeExtra* extraOut=nullptr)
{
    const auto& p=*ctx.p;
    const float rx=(px-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-py)*pixelAngle;
    const float q=rx*rx+ry*ry+1.0f;
    const float d=rx*p.center.x+ry*p.center.y+p.center.z;
    const float body=d*d+p.globe*q;
    if (d<=0.0f || body<=p.edgeMargin4) return 0u;
    std::uint8_t tag=1u;
    const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,&tag,extraOut);
    const std::uint8_t flags=static_cast<std::uint8_t>(
        tag | (body>p.edgeMargin8 ? 0x40u : 0u) | (body>p.edgeMargin16 ? 0x80u : 0u));
    return (static_cast<std::uint32_t>(flags)<<24)|(static_cast<std::uint32_t>(c.r)<<16)|
           (static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetSampleImpl(const PlanetCtx& ctx,int x,int y)
{
    const auto& p=*ctx.p;
    const Vec ray=rayAt(x+0.5f,y+0.5f);
    const float q=dot(ray,ray), d=dot(ray,p.center);
    const float body=d*d+p.globe*q, air=d*d+p.shell*q;
    if (air<=0 || d<=0) return;
    auto& pixelOut=ctx.dst[(y-ctx.yOffset)*width+x];
    if (body>=0) {
        pixelOut=encodeColor<Native>(shadePlanetSurface(p,ctx.map,ctx.ringSlot,ray,d,q,body,air));
    } else {
        if (ctx.hasRingHalo && x>=p.ringBox.left && x<p.ringBox.right &&
            y>=p.ringBox.top && y<p.ringBox.bottom) {
            const float w=dot(ray,ctx.ringEqN);
            if (w>1e-6f && ctx.ringAbsD*q>d*w) {
                blendBackRingPixel<Native>(p,ctx.ringBlend,ray,q,w,x,y,pixelOut);
            }
        }
        const Vec tangent=ray*(d*fastRecipPos(q))-p.center;
        const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
        const int glare=weight(fastSqrtPos(air)*p.inverseRadius*1.85f*day);
        pixelOut=composite<Native>(pixelOut,mix({0,0,0},p.airColor,glare),glare/4);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void planetSampleNative(const PlanetCtx& ctx,int x,int y)
{
    planetSampleImpl<true>(ctx,x,y);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void planetSampleSwapped(const PlanetCtx& ctx,int x,int y)
{
    planetSampleImpl<false>(ctx,x,y);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetSample(const PlanetCtx& ctx,int x,int y)
{
    if constexpr (Native) planetSampleNative(ctx,x,y);
    else planetSampleSwapped(ctx,x,y);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawCellBackRing(const PlanetCtx& ctx,int x,int y,float rx,float ry,float q,float d,float air)
{
    const auto& p=*ctx.p;
    const Vec tangent=Vec{rx,ry,1.0f}*(d*fastRecipPos(q))-p.center;
    const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
    const int glare=weight(fastSqrtPos(air)*p.inverseRadius*1.85f*day);
    const int alpha=glare/4;
    const Color emit=mix({0,0,0},p.airColor,glare);
    for (int py=y;py<y+2;++py) {
        auto* r=ctx.dst+(py-ctx.yOffset)*width+x;
        for (int dx=0;dx<2;++dx) {
            const Vec rP=rayAt(x+dx+0.5f,py+0.5f);
            const float qP=dot(rP,rP), dP=dot(rP,p.center), wP=dot(rP,ctx.ringEqN);
            if (wP>1e-6f && ctx.ringAbsD*qP>dP*wP) {
                blendBackRingPixel<Native>(p,ctx.ringBlend,rP,qP,wP,x+dx,py,r[dx]);
            }
            if (alpha>0) r[dx]=composite<Native>(r[dx],emit,alpha);
        }
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetDrawCellImpl(const PlanetCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    const auto& p=*ctx.p;
    const float q=rx*rx+qy;
    const float body=d*d+p.globe*q, air=d*d+p.shell*q;
    const float qBound=0.5f+0.5f*q;
    const float airMargin2=p.outerLin2*qBound+p.outerQuad2;
    if (air<-airMargin2 || d<=-p.alongMargin2) return;
    const float m2=p.edgeMargin2*qBound+ctx.a2Sq;
    if (body>m2) {
        const auto color=encodeColor<Native>(
            shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,air));
        auto* r0=ctx.dst+(y-ctx.yOffset)*width+x;
        r0[0]=r0[1]=color;
        auto* r1=r0+width;
        r1[0]=r1[1]=color;
        return;
    }
    if (body<-m2) {
        const bool cellBackRing=ctx.hasRingHalo &&
            x+1>=p.ringBox.left && x<p.ringBox.right && y+1>=p.ringBox.top && y<p.ringBox.bottom &&
            [&]() {
                const float w=rx*ctx.ringEqN.x+ry*ctx.ringEqN.y+ctx.ringEqN.z;
                return w>-pixelAngle && ctx.ringAbsD*q+ctx.ringHaloMargin+std::abs(d)*pixelAngle>d*w;
            }();
        const bool cellInAir=(air>airMargin2 && d>p.alongMargin2);
        if (!cellBackRing && (cellInAir || d>0.0f)) {
            const Vec tangent=Vec{rx,ry,1.0f}*(d*fastRecipPos(q))-p.center;
            const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
            const float scale=p.inverseRadius*1.85f*day;
            if (cellInAir) {
                const int glare=weight(fastSqrtPos(air)*scale);
                const int alpha=glare/4;
                if (alpha<=0) return;
                const Color emit=mix({0,0,0},p.airColor,glare);
                const std::uint16_t bg=encodeColor<Native>(spaceColor);
                const std::uint16_t haloBg=composite<Native>(bg,emit,alpha);
                for (int dy=0;dy<2;++dy) {
                    auto* r=ctx.dst+(y+dy-ctx.yOffset)*width+x;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                    for (int dx=0;dx<2;++dx) {
                        r[dx]=(r[dx]==bg) ? haloBg : composite<Native>(r[dx],emit,alpha);
                    }
                }
                return;
            }
            constexpr float halfStep=0.5f*pixelAngle;
            const float rxP[2]={rx-halfStep,rx+halfStep};
            const float rxSq[2]={rxP[0]*rxP[0],rxP[1]*rxP[1]};
            const float dxC[2]={rxP[0]*p.center.x,rxP[1]*p.center.x};
            for (int dy=0;dy<2;++dy) {
                const float ryP=(dy==0) ? (ry+halfStep) : (ry-halfStep);
                const float qyP=ryP*ryP+1.0f;
                const float cyzP=ryP*p.center.y+p.center.z;
                auto* r=ctx.dst+(y+dy-ctx.yOffset)*width+x;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int dx=0;dx<2;++dx) {
                    const float dP=dxC[dx]+cyzP;
                    const float aP=dP*dP+p.shell*(rxSq[dx]+qyP);
                    if (aP>0.0f && dP>0.0f) {
                        const int g=weight(fastSqrtPos(aP)*scale);
                        const int a=g>>2;
                        if (a>0) r[dx]=composite<Native>(r[dx],mix({0,0,0},p.airColor,g),a);
                    }
                }
            }
            return;
        }
        if (cellInAir) {
            planetDrawCellBackRing<Native>(ctx,x,y,rx,ry,q,d,air);
            return;
        }
    }
    planetSample<Native>(ctx,x,y);
    planetSample<Native>(ctx,x+1,y);
    planetSample<Native>(ctx,x,y+1);
    planetSample<Native>(ctx,x+1,y+1);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void planetDrawCellNative(const PlanetCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    planetDrawCellImpl<true>(ctx,x,y,rx,ry,qy,d);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void planetDrawCellSwapped(const PlanetCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    planetDrawCellImpl<false>(ctx,x,y,rx,ry,qy,d);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetDrawCell(const PlanetCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    if constexpr (Native) planetDrawCellNative(ctx,x,y,rx,ry,qy,d);
    else planetDrawCellSwapped(ctx,x,y,rx,ry,qy,d);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawSub4(const PlanetCtx& ctx,const Sub4Tile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    const std::uint8_t c0=a.inside&3u, c1=b.inside&3u, c2=c.inside&3u, c3=d.inside&3u;
    if (sameUnshadowedZone(c0,c1,c2,c3)) {
        fillPlanetPatch<4,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,ctx.yOffset);
        return;
    }
    const auto& p=*ctx.p;
    const Vec ray=rayAt(x+2.0f,y+2.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,p.center);
    if (along*along+p.shell*q<-(ctx.outerLin4*(0.5f+0.5f*q)+ctx.outerQuad4) || along<=-ctx.alongMargin4) return;
    const std::uint8_t orC=static_cast<std::uint8_t>(c0|c1|c2|c3);
    if (ctx.hasRingShadow && orC!=0u) {
        const std::uint8_t minC=std::min({static_cast<std::uint8_t>(c0?c0:255u),
                                          static_cast<std::uint8_t>(c1?c1:255u),
                                          static_cast<std::uint8_t>(c2?c2:255u),
                                          static_cast<std::uint8_t>(c3?c3:255u)});
        const std::uint8_t maxC=std::max({c0,c1,c2,c3});
        if (ctx.thinRingShadow || minC!=maxC || minC==2u) {
            for (int dy=0;dy<4;++dy)
                for (int dx=0;dx<4;++dx) planetSample<Native>(ctx,x+dx,y+dy);
            return;
        }
    }
    for (int dy=0;dy<4;dy+=2) {
        const float ry=(height*0.5f-(y+dy+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*p.center.y+p.center.z;
        for (int dx=0;dx<4;dx+=2) {
            const float rx=(x+dx+1.0f-width*0.5f)*pixelAngle;
            planetDrawCell<Native>(ctx,x+dx,y+dy,rx,ry,qy,rx*p.center.x+cyz);
        }
    }
}

// Weld interior 8x8/4x4 shared edge midpoints when both endpoints share the same unshadowed
// interior zone (body > edgeMargin8 and identical tag in {1, 3}) so subdivided limb tiles match
// adjacent fillPlanetPatch<8> tiles with zero T-junction seams and fewer rays.
inline PatchCorner weldPlanetEdge8(const PlanetCtx& ctx,PatchCorner p0,PatchCorner p1,int ex,int ey)
{
    const std::uint8_t z0=p0.inside&3u;
    if ((p0.inside&0x40u) && (z0==1u || z0==3u) && ((p0.inside^p1.inside)&0x43u)==0u) {
        return {static_cast<std::uint8_t>((p0.r+p1.r+1)>>1),
                static_cast<std::uint8_t>((p0.g+p1.g+1)>>1),
                static_cast<std::uint8_t>((p0.b+p1.b+1)>>1),
                p0.inside};
    }
    return (p0.inside|p1.inside) ? unpackCorner(planetEvalCorner(ctx,ex,ey)) : PatchCorner{0,0,0,0};
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawSub8(const PlanetCtx& ctx,const Sub8Tile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    if ((a.inside&b.inside&c.inside&d.inside)&0x40u) {
        if (sameUnshadowedZone(a.inside&3u,b.inside&3u,c.inside&3u,d.inside&3u)) {
            fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                      ctx.dst,x,y,ctx.yOffset);
            return;
        }
        drawPlanetShadowBlock8<Native>(*ctx.p,ctx.ringSlot,{
            t.ea.geom,t.eb.geom,t.ec.geom,t.ed.geom,
            t.ea.albedo565,t.eb.albedo565,t.ec.albedo565,t.ed.albedo565,
            ctx.dst,x,y,ctx.yOffset});
        return;
    }
    const auto& p=*ctx.p;
    const Vec ray=rayAt(x+4.0f,y+4.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,p.center);
    if (along*along+p.shell*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) return;
    if (!(a.inside|b.inside|c.inside|d.inside)) {
        constexpr PatchCorner empty{0,0,0,0};
        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y});
        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y});
        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4});
        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4});
        return;
    }
    const PatchCorner topM=weldPlanetEdge8(ctx,a,b,x+4,y);
    const PatchCorner leftM=weldPlanetEdge8(ctx,a,c,x,y+4);
    const PatchCorner midM=unpackCorner(planetEvalCorner(ctx,x+4,y+4));
    const PatchCorner rightM=weldPlanetEdge8(ctx,b,d,x+8,y+4);
    const PatchCorner botM=weldPlanetEdge8(ctx,c,d,x+4,y+8);
    planetDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y});
    planetDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y});
    planetDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4});
    planetDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4});
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier16(const PlanetCtx& ctx)
{
    // Strip-aligned 16x16 adaptive interior tier for large close-up disks (>= 192 px):
    // aligns grid to multiples of 16 (matching bandHeight) for 2 corner rows/strip and always-aligned
    // 32-bit stores, subdividing high-contrast features, ring shadows, and limbs to 8x8 -> 4x4 -> 2x2 -> 1x1.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    constexpr int step=16;
    constexpr int smooth16Thresh=36;
    constexpr int twist16Thresh=12;
    constexpr int mid16ErrThresh=4;
    const int xGrid0=box.left&~15;
    const int xGrid1=std::min(width,(box.right+15)&~15);
    const int yGridTop=box.top&~15;
    const int yGridBot=std::min(height,(box.bottom+15)&~15);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>4;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*p.center.x;
    const float rx0=(xGrid0-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/16+2> rows16[2];
    std::array<PlanetShadeExtra,width/16+2> extra16[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows16[buf];
        auto* sExtra=ctx.hasRingShadow ? extra16[buf].data() : nullptr;
        const float ry=(height*0.5f-y)*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+p.globe*q;
            if (d>0.0f && body>p.edgeMargin4) {
                std::uint8_t tag=1u;
                PlanetShadeExtra extra{};
                const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,
                                                 &tag,sExtra ? &extra : nullptr);
                if (sExtra) sExtra[i]=extra;
                const std::uint8_t flags=static_cast<std::uint8_t>(
                    tag | (body>p.edgeMargin8 ? 0x40u : 0u) | (body>p.edgeMargin16 ? 0x80u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
                if (sExtra) sExtra[i]={0u,0u};
            }
        }
    };
    auto smooth16=[](PatchCorner a,PatchCorner b,PatchCorner c,PatchCorner d) -> bool {
        const int rMin=std::min({a.r,b.r,c.r,d.r}), rMax=std::max({a.r,b.r,c.r,d.r});
        if (rMax-rMin>smooth16Thresh || std::abs((a.r+d.r)-(b.r+c.r))>twist16Thresh) return false;
        const int gMin=std::min({a.g,b.g,c.g,d.g}), gMax=std::max({a.g,b.g,c.g,d.g});
        if (gMax-gMin>smooth16Thresh || std::abs((a.g+d.g)-(b.g+c.g))>twist16Thresh) return false;
        const int bMin=std::min({a.b,b.b,c.b,d.b}), bMax=std::max({a.b,b.b,c.b,d.b});
        return bMax-bMin<=smooth16Thresh && std::abs((a.b+d.b)-(b.b+c.b))<=twist16Thresh;
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        PlanetShadeExtra prevRightE{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<4);
            const auto a=rows16[near][i], b=rows16[near][i+1], c=rows16[far][i], d=rows16[far][i+1];
            PlanetShadeExtra eMid{}, eTop{}, eLeft{}, eRight{}, eBot{};
            PatchCorner midM{0,0,0,0}, topM{0,0,0,0}, leftM{0,0,0,0}, rightM{0,0,0,0}, botM{0,0,0,0};
            bool haveMid=false, haveEdges=false;
            auto edgeMidOk=[&](PatchCorner m,PatchCorner p0,PatchCorner p1) -> bool {
                return m.inside==a.inside &&
                       std::abs(static_cast<int>(m.r)-((p0.r+p1.r+1)>>1))<=mid16ErrThresh &&
                       std::abs(static_cast<int>(m.g)-((p0.g+p1.g+1)>>1))<=mid16ErrThresh &&
                       std::abs(static_cast<int>(m.b)-((p0.b+p1.b+1)>>1))<=mid16ErrThresh;
            };
            if ((a.inside&0x80u) && ((a.inside&3u)!=2u) &&
                a.inside==b.inside && a.inside==c.inside && a.inside==d.inside &&
                smooth16(a,b,c,d)) {
                midM=unpackCorner(planetEvalCorner(ctx,x+8,y+8,ctx.hasRingShadow ? &eMid : nullptr));
                haveMid=true;
                const int ar=(a.r+b.r+c.r+d.r+2)>>2;
                const int ag=(a.g+b.g+c.g+d.g+2)>>2;
                const int ab=(a.b+b.b+c.b+d.b+2)>>2;
                if (midM.inside==a.inside &&
                    std::abs(static_cast<int>(midM.r)-ar)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.g)-ag)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.b)-ab)<=mid16ErrThresh) {
                    const int peakLuma=std::max({a.r,a.g,a.b,b.r,b.g,b.b,c.r,c.g,c.b,d.r,d.g,d.b});
                    if (peakLuma<=64) {
                        fillPlanetPatch<16,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                                   ctx.dst,x,y,ctx.yOffset);
                        continue;
                    }
                    // Verify edge midpoints on lit high-contrast worlds to eliminate 16x16 T-junction mosaic seams;
                    // any rejected tile reuses all four evaluated midpoints in planetDrawSub8 below.
                    topM=unpackCorner(planetEvalCorner(ctx,x+8,y,ctx.hasRingShadow ? &eTop : nullptr));
                    if (rightValidI==i) { leftM=prevRightM; eLeft=prevRightE; }
                    else leftM=unpackCorner(planetEvalCorner(ctx,x,y+8,ctx.hasRingShadow ? &eLeft : nullptr));
                    rightM=unpackCorner(planetEvalCorner(ctx,x+16,y+8,ctx.hasRingShadow ? &eRight : nullptr));
                    prevRightM=rightM;
                    prevRightE=eRight;
                    rightValidI=i+1;
                    botM=unpackCorner(planetEvalCorner(ctx,x+8,y+16,ctx.hasRingShadow ? &eBot : nullptr));
                    haveEdges=true;
                    if (edgeMidOk(topM,a,b) && edgeMidOk(leftM,a,c) &&
                        edgeMidOk(rightM,b,d) && edgeMidOk(botM,c,d)) {
                        fillPlanetPatch<16,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                                   ctx.dst,x,y,ctx.yOffset);
                        continue;
                    }
                }
            }
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                const Vec ray=rayAt(x+8.0f,y+8.0f);
                const float q=dot(ray,ray);
                const float along=dot(ray,p.center);
                if (along*along+p.shell*q<-(ctx.outerLin16*(0.5f+0.5f*q)+ctx.outerQuad16) || along<=-ctx.alongMargin16) continue;
            }
            const PlanetShadeExtra ea=ctx.hasRingShadow ? extra16[near][i] : PlanetShadeExtra{};
            const PlanetShadeExtra eb=ctx.hasRingShadow ? extra16[near][i+1] : PlanetShadeExtra{};
            const PlanetShadeExtra ec=ctx.hasRingShadow ? extra16[far][i] : PlanetShadeExtra{};
            const PlanetShadeExtra ed=ctx.hasRingShadow ? extra16[far][i+1] : PlanetShadeExtra{};
            if (!haveEdges) {
                topM=(a.inside|b.inside)
                    ? unpackCorner(planetEvalCorner(ctx,x+8,y,ctx.hasRingShadow ? &eTop : nullptr))
                    : PatchCorner{0,0,0,0};
                if (a.inside|c.inside) {
                    if (rightValidI==i) { leftM=prevRightM; eLeft=prevRightE; }
                    else leftM=unpackCorner(planetEvalCorner(ctx,x,y+8,ctx.hasRingShadow ? &eLeft : nullptr));
                }
                if (b.inside|d.inside) {
                    rightM=unpackCorner(planetEvalCorner(ctx,x+16,y+8,ctx.hasRingShadow ? &eRight : nullptr));
                    prevRightM=rightM;
                    prevRightE=eRight;
                    rightValidI=i+1;
                }
                botM=(c.inside|d.inside)
                    ? unpackCorner(planetEvalCorner(ctx,x+8,y+16,ctx.hasRingShadow ? &eBot : nullptr))
                    : PatchCorner{0,0,0,0};
            }
            if (!haveMid && (a.inside|b.inside|c.inside|d.inside)) {
                midM=unpackCorner(planetEvalCorner(ctx,x+8,y+8,ctx.hasRingShadow ? &eMid : nullptr));
            }
            planetDrawSub8<Native>(ctx,{a,topM,leftM,midM,ea,eTop,eLeft,eMid,x,y});
            planetDrawSub8<Native>(ctx,{topM,b,midM,rightM,eTop,eb,eMid,eRight,x+8,y});
            planetDrawSub8<Native>(ctx,{leftM,midM,c,botM,eLeft,eMid,ec,eBot,x,y+8});
            planetDrawSub8<Native>(ctx,{midM,rightM,botM,d,eMid,eRight,eBot,ed,x+8,y+8});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier4(const PlanetCtx& ctx)
{
    // Strip-aligned 4x4 adaptive tier for medium disks ([64, 192) px); nested power-of-2
    // screen coordinates share vertices with planetTier16/planetTier2 with zero box-motion jitter.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    constexpr int step=4;
    const int xGrid0=box.left&~3;
    const int xGrid1=std::min(width,(box.right+3)&~3);
    const int yGridTop=box.top&~3;
    const int yGridBot=std::min(height,(box.bottom+3)&~3);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>2;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*p.center.x;
    const float rx0=(xGrid0-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/4+2> rows[2];
    const auto row=[&](auto& samples,int y) {
        const float ry=(height*0.5f-y)*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+p.globe*q;
            if (d>0.0f && body>p.edgeMargin4) {
                std::uint8_t tag=1u;
                const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,&tag);
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),tag};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(rows[near],yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(rows[far],y+step);
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<2);
            planetDrawSub4<Native>(ctx,{rows[near][i],rows[near][i+1],rows[far][i],rows[far][i+1],x,y});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier2(const PlanetCtx& ctx)
{
    // Strip-aligned 2x2 tier for small disks (< 64 px), resolving limbs per pixel.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    const int xGrid0=box.left&~1;
    const int xGrid1=std::min(width,(box.right+1)&~1);
    const int yGridTop=box.top&~1;
    const int yGridBot=std::min(height,(box.bottom+1)&~1);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    constexpr float rxStep2=2.0f*pixelAngle;
    const float dStep2=rxStep2*p.center.x;
    const float rxStart=(xGrid0+1.0f-width*0.5f)*pixelAngle;
    for (int y=yStart;y<yEnd;y+=2) {
        const float ry=(height*0.5f-(y+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rxStart;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int x=xGrid0;x<xGrid1;x+=2,rx+=rxStep2,d+=dStep2) {
            planetDrawCell<Native>(ctx,x,y,rx,ry,qy,d);
        }
    }
}

template<bool Native>
void planetImpl(const PlanetSetup& p,const SpaceMaps::Surface* map,const SpaceMaps::RingLutSlot* ringSlot,
            std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    static_assert(width%16==0 && height%16==0 && bandHeight==16,
                  "planet tiers require 16-aligned viewport and bands");
    assert((stripY0&15)==0 && (stripY1&15)==0);
    if (!p.visible || p.box.bottom<=stripY0 || p.box.top>=stripY1) return;
    const SpaceMaps::RingBlendEntry* ringBlend=ringSlot ? ringSlot->blend.data() : nullptr;
    const bool hasRingShadow=(p.hasRing && ringSlot!=nullptr && p.invRingSunDot!=0.0f);
    const PlanetCtx ctx{
        &p,map,ringSlot,ringBlend,dst,
        p.eqUp*(p.planeD>0.0f ? 1.0f : -1.0f),
        std::abs(p.planeD),
        p.alongMargin2*5.7f,
        p.alongMargin2*p.alongMargin2,
        3.0f*p.outerLin2,9.0f*p.outerQuad2,3.0f*p.alongMargin2,
        7.0f*p.outerLin2,49.0f*p.outerQuad2,7.0f*p.alongMargin2,
        15.0f*p.outerLin2,225.0f*p.outerQuad2,15.0f*p.alongMargin2,
        stripY0,stripY1,yOffset,
        p.ringVisible && ringBlend!=nullptr && std::abs(p.planeD)>=1e-5f,
        hasRingShadow,
        hasRingShadow && std::abs(p.invRingSunDot)>10.0f,
    };
    const int w=p.box.right-p.box.left, h=p.box.bottom-p.box.top;
    const float tierPx=std::max(p.apparentPx,static_cast<float>(std::max(w,h)));
    if (tierPx>=192.0f) planetTier16<Native>(ctx);
    else if (tierPx>=64.0f) planetTier4<Native>(ctx);
    else planetTier2<Native>(ctx);
}

void projectDistantNebulaeImpl(const Survey& game,const Camera& cam,DistantNebulaProj* out,int& count)
{
    count=0;
    const unsigned n=game.distantNebulaCount();
    for (unsigned i=0;i<n && count<static_cast<int>(maxDistantNebulae);++i) {
        const DistantNebula dn=game.distantNebula(i);
        if (dn.kind==NebulaKind::darkDust) continue;
        const Vec rel=dn.center-cam.position;
        const Vec view=cam.toView(rel);
        if (view.z<=nearPlane) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        const float dist=magnitude(rel);
        const float angR=dn.radius*focal/std::max(dist,1.0f);
        const int rad=static_cast<int>(std::clamp(angR,3.0f,56.0f)+0.5f);
        if (sx+rad<0 || sx-rad>=width || sy+rad<0 || sy-rad>=height) continue;
        // Subtle atmospheric landmark brightness at 1-2 sector distances, strengthening naturally on approach.
        const float bright=std::clamp(0.14f+std::min(angR,36.0f)*0.0085f,0.14f,0.44f);
        const float h=static_cast<float>(dn.hueShift)*(1.0f/255.0f);
        std::uint8_t rOut=0, gOut=0, bOut=0, rIn=0, gIn=0, bIn=0;
        std::int8_t arcNx=0, arcNy=0, arcNz=0;
        if (dn.kind==NebulaKind::emissionFilament) {
            rOut=static_cast<std::uint8_t>(std::clamp((220.0f-16.0f*h)*bright,0.0f,255.0f));
            gOut=static_cast<std::uint8_t>(std::clamp((62.0f-14.0f*h)*bright,0.0f,255.0f));
            bOut=static_cast<std::uint8_t>(std::clamp((72.0f+76.0f*h)*bright,0.0f,255.0f));
            rIn=static_cast<std::uint8_t>(std::clamp((34.0f+22.0f*h)*bright,0.0f,255.0f));
            gIn=static_cast<std::uint8_t>(std::clamp((170.0f-16.0f*h)*bright,0.0f,255.0f));
            bIn=static_cast<std::uint8_t>(std::clamp((196.0f-20.0f*h)*bright,0.0f,255.0f));
        } else {
            const float remBright=bright*1.25f;
            rOut=static_cast<std::uint8_t>(std::clamp(232.0f*remBright,0.0f,255.0f));
            gOut=static_cast<std::uint8_t>(std::clamp((104.0f-26.0f*h)*remBright,0.0f,255.0f));
            bOut=static_cast<std::uint8_t>(std::clamp((62.0f+42.0f*h)*remBright,0.0f,255.0f));
            rIn=static_cast<std::uint8_t>(std::clamp((60.0f+22.0f*h)*remBright,0.0f,255.0f));
            gIn=static_cast<std::uint8_t>(std::clamp((188.0f-16.0f*h)*remBright,0.0f,255.0f));
            bIn=static_cast<std::uint8_t>(std::clamp(236.0f*remBright,0.0f,255.0f));
            // Keep raw view-space unit components (no 2D renormalization) so rotating across the arc pole stays smooth.
            const Vec av=cam.toView(nebulaRemnantArcAxis(dn.seed));
            arcNx=static_cast<std::int8_t>(std::clamp(static_cast<int>(av.x*127.0f),-127,127));
            arcNy=static_cast<std::int8_t>(std::clamp(static_cast<int>(-av.y*127.0f),-127,127));
            arcNz=static_cast<std::int8_t>(std::clamp(static_cast<int>(av.z*127.0f),-127,127));
        }
        out[count++]={
            static_cast<std::int16_t>(sx),
            static_cast<std::int16_t>(sy),
            static_cast<std::uint8_t>(rad),
            dn.kind,
            rOut,gOut,bOut,
            rIn,gIn,bIn,
            arcNx,arcNy,arcNz,
        };
    }
}

template<bool Native>
void renderDistantNebulaeImpl(const DistantNebulaProj* nebulae,int count,std::uint16_t* dst,
                              int stripY0,int stripY1,int yOffset)
{
    for (int i=count-1;i>=0;--i) {
        const auto& n=nebulae[i];
        const int r=static_cast<int>(n.radius);
        if (n.y+r<stripY0 || n.y-r>=stripY1) continue;
        const int y0=std::max(stripY0,static_cast<int>(n.y)-r);
        const int y1=std::min(stripY1,static_cast<int>(n.y)+r+1);
        const int x0=std::max(0,static_cast<int>(n.x)-r);
        const int x1=std::min(width,static_cast<int>(n.x)+r+1);
        const int r2=r*r;
        const int invR2Q16=(65536+(r2>>1))/r2;
        if (n.kind==NebulaKind::emissionFilament) {
            for (int y=y0;y<y1;++y) {
                auto* row=dst+(y-yOffset)*width;
                const int dy=y-n.y;
                const int dy2=dy*dy;
                for (int x=x0;x<x1;++x) {
                    const int dx=x-n.x;
                    const int d2=dx*dx+dy2;
                    if (d2>=r2) continue;
                    const int q=(d2*invR2Q16)>>8;
                    const int env=256-q;
                    const int falloff=(env*env)>>8;
                    const int rimW=q>68 ? std::min(256,((q-68)*410)>>8) : 0;
                    const int coreW=256-rimW;
                    const int er=(((n.rInner*coreW+n.rOuter*rimW)>>8)*falloff)>>8;
                    const int eg=(((n.gInner*coreW+n.gOuter*rimW)>>8)*falloff)>>8;
                    const int eb=(((n.bInner*coreW+n.bOuter*rimW)>>8)*falloff)>>8;
                    const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
                    addCoronaPixel<Native>(row[x],er,eg,eb,round);
                }
            }
        } else {
            const int innerCut=(r2*3)>>4;
            const int invRQ8=(256+(r>>1))/r;
            // Translucent shells stay softly visible from either pole (|arcNz| ~ 127) while
            // side-on views (|arcNz| ~ 0) taper cleanly into open crescent arcs.
            const int zBias=10+((std::abs(static_cast<int>(n.arcNz))*44)>>7);
            for (int y=y0;y<y1;++y) {
                auto* row=dst+(y-yOffset)*width;
                const int dy=y-n.y;
                const int dy2=dy*dy;
                for (int x=x0;x<x1;++x) {
                    const int dx=x-n.x;
                    const int d2=dx*dx+dy2;
                    if (d2>=r2 || d2<innerCut) continue;
                    // Taper to zero on the counter-arc side so distant remnants read as open crescent arcs.
                    const int dotQ7=((dx*static_cast<int>(n.arcNx)+dy*static_cast<int>(n.arcNy))*invRQ8)>>8;
                    const int arcSignal=dotQ7+zBias;
                    if (arcSignal<=0) continue;
                    const int q=(d2*invR2Q16)>>8;
                    const int distShell=std::abs(q-162);
                    if (distShell>=94) continue;
                    int shellW=std::min(256,((94-distShell)*697)>>8);
                    shellW=(shellW*shellW)>>8;
                    int arcW=std::min(256,(arcSignal*244)>>7);
                    arcW=(arcW*arcW)>>8;
                    const int w=(shellW*arcW)>>8;
                    if (w<=0) continue;
                    const int outW=q>148 ? std::min(256,((q-148)*606)>>8) : 0;
                    const int inW=256-outW;
                    const int er=(((n.rInner*inW+n.rOuter*outW)>>8)*w)>>8;
                    const int eg=(((n.gInner*inW+n.gOuter*outW)>>8)*w)>>8;
                    const int eb=(((n.bInner*inW+n.bOuter*outW)>>8)*w)>>8;
                    const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
                    addCoronaPixel<Native>(row[x],er,eg,eb,round);
                }
            }
        }
    }
}

void projectNebulaEdgeStarsImpl(const Survey& game,const Camera& cam,DistantStarProj* out,
                                int& backCount,int& totalCount)
{
    backCount=0;
    totalCount=0;
    if (!game.hasDust() || game.dustKind()!=NebulaKind::emissionFilament) return;
    const Vec dustRel=game.dust()-cam.position;
    const float dustDistSq=dot(dustRel,dustRel);
    const float r=game.nebulaRadius();
    const NebulaShellLayout layout=nebulaShellLayout(game.dustSeed());
    const Vec clusterCenter=layout.cluster*r;
    std::uint32_t s=game.dustSeed()^0x510e527fu;
    const auto next=[&]() {
        s=s*1664525u+1013904223u;
        return static_cast<float>(s>>8)*(1.0f/16777216.0f);
    };
    const Vec e0=unit({next()*2.0f-1.0f,next()*1.4f-0.7f,next()*2.0f-1.0f},{0.82f,0.28f,-0.50f});
    const Vec ref=std::abs(e0.y)<0.85f ? Vec{0.0f,1.0f,0.0f} : Vec{1.0f,0.0f,0.0f};
    const Vec e1=unit(cross(e0,ref),{1.0f,0.0f,0.0f});
    const Vec e2=cross(e0,e1);
    const Vec anchors[2]{
        unit(e0*0.92f+e1*0.39f,e0),
        unit(e0*(-0.78f)-e1*0.42f+e2*0.46f,e1),
    };
    constexpr Color starTints[4]{{184,228,255},{222,246,255},{255,232,196},{162,216,255}};
    DistantStarProj frontBuf[maxNebulaEdgeStars]{};
    int frontCount=0;
    // 16 embedded OB stars clustered inside the off-center ionized cavity + 12 newborn rim/edge stars.
    for (unsigned idx=0;idx<maxNebulaEdgeStars;++idx) {
        Vec starOffset{};
        float sizeFactor=0.0f;
        if (idx<16u) {
            const Vec dir=unit({next()*2.0f-1.0f,next()*2.0f-1.0f,next()*2.0f-1.0f},{0.5f,0.5f,0.7f});
            const float u=next();
            const float spread=(0.06f+0.38f*u*u)*r;
            starOffset=clusterCenter+dir*spread;
            sizeFactor=(idx<4u) ? (1.08f+next()*0.48f) : (0.52f+next()*0.54f);
        } else {
            const Vec anchor=anchors[idx>=22u ? 1u : 0u];
            const Vec jitter{
                (next()-0.5f)*0.48f,
                (next()-0.5f)*0.48f,
                (next()-0.5f)*0.48f,
            };
            const float radial=(0.74f+next()*0.38f)*r;
            starOffset=unit(anchor+jitter,anchor)*radial;
            sizeFactor=0.62f+next()*0.58f;
        }
        const Vec rel=dustRel+starOffset;
        const Vec view=cam.toView(rel);
        const unsigned tintIdx=static_cast<unsigned>(s>>20)&3u;
        if (view.z<=nearPlane) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (sx<-4 || sx>=width+4 || sy<-4 || sy>=height+4) continue;
        const float distSq=dot(rel,rel);
        const float dist=std::sqrt(distSq);
        const float angularPx=sizeFactor*145.0f*focal/std::max(dist,1.0f);
        const float lum=std::clamp(0.46f+angularPx*0.18f,0.46f,1.0f);
        const Color base=starTints[tintIdx];
        const Color coreC=mix(spaceColor,base,static_cast<int>(lum*256.0f));
        const int haloScale=static_cast<int>(lum*235.0f);
        const std::uint8_t rad=angularPx>=3.1f ? 3u : (angularPx>=1.5f ? 2u : 1u);
        const DistantStarProj proj{
            static_cast<std::int16_t>(sx),
            static_cast<std::int16_t>(sy),
            packNative(coreC),
            static_cast<std::uint8_t>((base.r*haloScale)>>8),
            static_cast<std::uint8_t>((base.g*haloScale)>>8),
            static_cast<std::uint8_t>((base.b*haloScale)>>8),
            rad,
        };
        if (distSq>dustDistSq) {
            out[backCount++]=proj;
        } else {
            frontBuf[frontCount++]=proj;
        }
    }
    totalCount=backCount;
    for (int i=0;i<frontCount;++i) out[totalCount++]=frontBuf[i];
}

void projectDistantStarsImpl(const Survey& game,const Camera& cam,DistantStarProj* out,int& count)
{
    count=0;
    const unsigned n=game.distantStarCount();
    for (unsigned i=0;i<n && count<static_cast<int>(maxDistantStars);++i) {
        const DistantStar ds=game.distantStar(i);
        const Vec rel=ds.center-cam.position;
        const Vec view=cam.toView(rel);
        if (view.z<=nearPlane) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (sx<-4 || sx>=width+4 || sy<-4 || sy>=height+4) continue;
        const float dist=magnitude(rel);
        const float angularPx=ds.radius*focal/std::max(dist,1.0f);
        const float lum=std::clamp(0.45f+angularPx*0.22f,0.45f,1.0f);
        const auto& st=starTraits(ds.kind);
        const Color baseCore=toColor(st.distantCore);
        const Color baseHalo=toColor(st.distantHalo);
        const Color coreC=mix(spaceColor,baseCore,static_cast<int>(lum*256.0f));
        const int haloScale=static_cast<int>(lum*210.0f);
        const std::uint8_t rad=angularPx>=3.2f ? 3u : (angularPx>=1.8f ? 2u : 1u);
        out[count++]={
            static_cast<std::int16_t>(sx),
            static_cast<std::int16_t>(sy),
            packNative(coreC),
            static_cast<std::uint8_t>((baseHalo.r*haloScale)>>8),
            static_cast<std::uint8_t>((baseHalo.g*haloScale)>>8),
            static_cast<std::uint8_t>((baseHalo.b*haloScale)>>8),
            rad,
        };
    }
}

template<bool Native>
void renderDistantStarsImpl(const DistantStarProj* stars,int count,std::uint16_t* dst,
                        int stripY0,int stripY1,int yOffset)
{
    // Draw back-to-front (distantStars_ is sorted nearest-first) so closer landmarks overwrite farther ones.
    for (int i=count-1;i>=0;--i) {
        const auto& s=stars[i];
        const int r=static_cast<int>(s.radius);
        if (s.y+r<stripY0 || s.y-r>=stripY1) continue;
        const int y0=std::max(stripY0,static_cast<int>(s.y)-r);
        const int y1=std::min(stripY1,static_cast<int>(s.y)+r+1);
        const int x0=std::max(0,static_cast<int>(s.x)-r);
        const int x1=std::min(width,static_cast<int>(s.x)+r+1);
        const int r2=r*r;
        const std::uint16_t corePx=Native ? s.coreColor : __builtin_bswap16(s.coreColor);
        for (int y=y0;y<y1;++y) {
            auto* row=dst+(y-yOffset)*width;
            const int dy=y-s.y;
            const int dy2=dy*dy;
            for (int x=x0;x<x1;++x) {
                const int dx=x-s.x;
                const int d2=dx*dx+dy2;
                if (d2==0) {
                    row[x]=corePx;
                } else if (d2<=r2) {
                    const int w=((r2+1-d2)*256)/(r2+1);
                    const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
                    addCoronaPixel<Native>(row[x],(s.hr*w)>>8,(s.hg*w)>>8,(s.hb*w)>>8,round);
                }
            }
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
Color analyticMoonAlbedoFastImpl(MoonKind kind,std::uint32_t seed,Vec bodyNormal)
{
    const auto& mt=moonTraits(kind);
    const float macro=noise(bodyNormal*3.1f,seed^0x13579bdfu);
    const float mid=noise(bodyNormal*8.5f,seed^0x2468ace1u);
    float tone=0.5f;
    switch (kind) {
    case MoonKind::icy:
        tone=0.56f+(macro-0.5f)*0.30f+(mid-0.5f)*0.18f;
        break;
    case MoonKind::basaltic: {
        const float maria=smooth(0.38f,0.62f,macro*0.72f+mid*0.28f);
        tone=0.24f+0.52f*maria+(mid-0.5f)*0.16f;
        break;
    }
    }
    const int t=static_cast<int>(std::clamp(tone,0.0f,1.0f)*255.0f);
    return t<128 ? mix(toColor(mt.dark),toColor(mt.mid),t*2)
                 : mix(toColor(mt.mid),toColor(mt.bright),(t-128)*2);
}

FAR_DAYLIGHT_ALWAYS_INLINE Color shadeMoonCore(MoonKind kind,std::uint32_t seed,const SpaceMaps::MoonSurface* map,
                                               Vec worldNormalView,Vec bodyNormal,Vec hitPointView,Vec sunDirView,
                                               Vec parentDirView,float planetshineStrength,
                                               const MoonEclipseParams& eclipse,std::uint8_t* zoneTagOut=nullptr)
{
    const Color albedo=map ? sampleMoonSurfaceFast(*map,bodyNormal) : analyticMoonAlbedoFastImpl(kind,seed,bodyNormal);
    const auto& pal=moonTraits(kind);
    const float ndotl=dot(worldNormalView,sunDirView);
    const float rawDay=std::max(0.0f,ndotl);
    // Airless regolith scatters softly across the lit hemisphere while keeping a crisp night terminator.
    const float regolithDay=rawDay>0.0f ? std::min(1.0f,0.20f*fastSqrtPos(rawDay)+0.88f*rawDay) : 0.0f;
    std::uint8_t tag=1u;
    if (ndotl>0.0f) tag|=0x02u;
    if (ndotl>0.06f) tag|=0x04u;
    float eclipseLit=1.0f;
    float umbraFactor=0.0f;
    if (eclipse.active && regolithDay>0.0f) {
        const Vec pRel=hitPointView-eclipse.parentCenterView;
        const float dBehind=-dot(pRel,eclipse.sunDirView);
        if (dBehind>0.0f) {
            const Vec perpVec=pRel+eclipse.sunDirView*dBehind;
            const float perp=fastSqrtPos(dot(perpVec,perpVec));
            const float rPenumbra=eclipse.parentRadius+dBehind*eclipse.tanStarAngle;
            if (perp<rPenumbra) {
                const float rUmbra=std::max(0.0f,eclipse.parentRadius-dBehind*eclipse.tanStarAngle);
                const float litT=smooth(rUmbra,rPenumbra,perp);
                eclipseLit=0.035f+0.965f*litT;
                umbraFactor=1.0f-litT;
                tag|=(perp<=rUmbra) ? 0x10u : 0x08u;
            }
        }
    }
    if (zoneTagOut) *zoneTagOut=tag;
    const float pShine=planetshineStrength>0.0f
        ? (std::max(0.0f,dot(worldNormalView,parentDirView))*planetshineStrength)
        : 0.0f;
    const float direct=regolithDay*eclipseLit+pShine;
    int r=pal.night.r+static_cast<int>(static_cast<float>(albedo.r)*direct+0.5f);
    int g=pal.night.g+static_cast<int>(static_cast<float>(albedo.g)*direct+0.5f);
    int b=pal.night.b+static_cast<int>(static_cast<float>(albedo.b)*direct+0.5f);
    if (eclipse.atmosphericParent && umbraFactor>0.01f && regolithDay>0.0f) {
        const float glow=regolithDay*umbraFactor;
        r+=static_cast<int>(static_cast<float>(albedo.r)*glow*0.14f);
        g+=static_cast<int>(static_cast<float>(albedo.g)*glow*0.045f);
        b+=static_cast<int>(static_cast<float>(albedo.b)*glow*0.02f);
    }
    return {std::min(255,r),std::min(255,g),std::min(255,b)};
}

MoonSetup prepareMoonImpl(const Camera& cam,const Survey& game,unsigned moonIndex)
{
    const auto& moon=game.moon(moonIndex);
    const auto& parent=game.world(moon.parentWorld);
    const auto& hostStar=game.star(moon.hostStar);
    const Vec center=cam.toView(moon.center-cam.position);
    const Rect box=sphereBounds(center,moon.radius);
    if (box.empty()) {
        return {{},{},{},{},{},{},box,0,0,0,0,0,0,{},moon.seed,moon.kind,
                static_cast<std::uint8_t>(moon.parentWorld),false,false,false,-1};
    }
    const float distSq=dot(center,center);
    const float dist=std::sqrt(distSq);
    const float apparentPx=apparentDiameterPx(distSq,moon.radius);
    const Vec sun=cam.toView(game.moonStarLight(moonIndex));
    const Vec parentDir=cam.toView(unit(parent.center-moon.center));
    const float parentSunlit=std::max(0.0f,dot(parentDir*-1.0f,sun));
    const float planetshine=parentSunlit*worldTraits(parent.kind).moonPlanetshineCoeff;
    const MoonEclipseParams eclipse=prepareMoonEclipse(cam,parent,hostStar,center,moon.radius);
    return {
        center,
        sun,
        parentDir,
        cam.toView(moon.bodyRight),
        cam.toView(moon.bodyUp),
        cam.toView(moon.bodyForward),
        box,
        moon.radius*moon.radius-distSq,
        1.0f/moon.radius,
        apparentPx,
        planetshine,
        dist*moon.radius*pixelAngle,
        0.70710678f*dist*pixelAngle,
        eclipse,
        moon.seed,
        moon.kind,
        static_cast<std::uint8_t>(moon.parentWorld),
        true,
        false,
        dist>moon.radius+nearPlane*2.0f,
        -1,
    };
}

struct MoonCtx {
    const MoonSetup* m;
    const SpaceMaps::MoonSurface* map;
    std::uint16_t* dst;
    float edgeMargin2, edgeMargin4, edgeMargin8, edgeMargin16;
    float alongMargin2, a2Sq;
    float outerLin4, outerQuad4, alongMargin4;
    float outerLin8, outerQuad8, alongMargin8;
    float outerLin16, outerQuad16, alongMargin16;
    int stripY0, stripY1, yOffset;
};

struct MoonTile {
    PatchCorner a, b, c, d;
    int x, y;
};

inline bool smoothMoonPatch(PatchCorner a,PatchCorner b,PatchCorner c,PatchCorner d,int maxDelta,int maxTwist)
{
    const int rMin=std::min({a.r,b.r,c.r,d.r}), rMax=std::max({a.r,b.r,c.r,d.r});
    if (rMax-rMin>maxDelta || std::abs((a.r+d.r)-(b.r+c.r))>maxTwist) return false;
    const int gMin=std::min({a.g,b.g,c.g,d.g}), gMax=std::max({a.g,b.g,c.g,d.g});
    if (gMax-gMin>maxDelta || std::abs((a.g+d.g)-(b.g+c.g))>maxTwist) return false;
    const int bMin=std::min({a.b,b.b,c.b,d.b}), bMax=std::max({a.b,b.b,c.b,d.b});
    return bMax-bMin<=maxDelta && std::abs((a.b+d.b)-(b.b+c.b))<=maxTwist;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
std::uint32_t moonEvalCorner(const MoonCtx& ctx,int px,int py)
{
    const auto& m=*ctx.m;
    const float rx=(static_cast<float>(px)-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-static_cast<float>(py))*pixelAngle;
    const float q=rx*rx+ry*ry+1.0f;
    const float d=rx*m.center.x+ry*m.center.y+m.center.z;
    const float body=d*d+m.globe*q;
    if (d<=0.0f || body<=ctx.edgeMargin4) return 0u;
    const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
    if (tMoon<=nearPlane) return 0u;
    const Vec ray{rx,ry,1.0f};
    const Vec hitPt=ray*tMoon;
    const Vec nView=(hitPt-m.center)*m.invRadius;
    const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
    std::uint8_t tag=1u;
    const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
    const std::uint8_t flags=static_cast<std::uint8_t>(
        tag | (body>ctx.edgeMargin8 ? 0x40u : 0u) | (body>ctx.edgeMargin16 ? 0x80u : 0u));
    return (static_cast<std::uint32_t>(flags)<<24)|(static_cast<std::uint32_t>(c.r)<<16)|
           (static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
}

template<bool Native>
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void moonSample(const MoonCtx& ctx,int x,int y)
{
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+0.5f,static_cast<float>(y)+0.5f);
    const float q=dot(ray,ray);
    const float d=dot(ray,m.center);
    if (d<=0.0f) return;
    const float body=d*d+m.globe*q;
    if (body<0.0f) return;
    const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
    if (tMoon<=nearPlane) return;
    const Vec hitPt=ray*tMoon;
    const Vec nView=(hitPt-m.center)*m.invRadius;
    const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
    const Color col=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                  m.sun,m.parentDir,m.planetshine,m.eclipse);
    ctx.dst[(y-ctx.yOffset)*width+x]=encodeColor<Native>(col);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void moonDrawCell(const MoonCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    const auto& m=*ctx.m;
    const float q=rx*rx+qy;
    const float body=d*d+m.globe*q;
    const float qBound=0.5f+0.5f*q;
    const float m2=ctx.edgeMargin2*qBound+ctx.a2Sq;
    if (d<=-ctx.alongMargin2 || body<-m2) return;
    if (d>ctx.alongMargin2 && body>m2) {
        const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
        const Vec ray{rx,ry,1.0f};
        const Vec hitPt=ray*tMoon;
        const Vec nView=(hitPt-m.center)*m.invRadius;
        const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
        const std::uint16_t px=encodeColor<Native>(
            shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                          m.sun,m.parentDir,m.planetshine,m.eclipse));
        auto* r0=ctx.dst+(y-ctx.yOffset)*width+x;
        r0[0]=r0[1]=px;
        auto* r1=r0+width;
        r1[0]=r1[1]=px;
        return;
    }
    moonSample<Native>(ctx,x,y);
    moonSample<Native>(ctx,x+1,y);
    moonSample<Native>(ctx,x,y+1);
    moonSample<Native>(ctx,x+1,y+1);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonDrawSub4(const MoonCtx& ctx,const MoonTile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    const std::uint8_t c0=a.inside&0x3fu, c1=b.inside&0x3fu, c2=c.inside&0x3fu, c3=d.inside&0x3fu;
    if (c0 && c0==c1 && c0==c2 && c0==c3) {
        fillPlanetPatch<4,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,ctx.yOffset);
        return;
    }
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+2.0f,static_cast<float>(y)+2.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,m.center);
    if (along*along+m.globe*q<-(ctx.outerLin4*(0.5f+0.5f*q)+ctx.outerQuad4) || along<=-ctx.alongMargin4) return;
    for (int dy=0;dy<4;dy+=2) {
        const float ry=(height*0.5f-(static_cast<float>(y+dy)+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*m.center.y+m.center.z;
        for (int dx=0;dx<4;dx+=2) {
            const float rx=(static_cast<float>(x+dx)+1.0f-width*0.5f)*pixelAngle;
            moonDrawCell<Native>(ctx,x+dx,y+dy,rx,ry,qy,rx*m.center.x+cyz);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonDrawSub8(const MoonCtx& ctx,const MoonTile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    if ((a.inside&0x40u) &&
        ((a.inside^b.inside)&0x7fu)==0 &&
        ((a.inside^c.inside)&0x7fu)==0 &&
        ((a.inside^d.inside)&0x7fu)==0 &&
        smoothMoonPatch(a,b,c,d,48,16)) {
        fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,ctx.yOffset);
        return;
    }
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+4.0f,static_cast<float>(y)+4.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,m.center);
    if (along*along+m.globe*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) return;
    if (!(a.inside|b.inside|c.inside|d.inside)) {
        constexpr PatchCorner empty{0,0,0,0};
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4});
        return;
    }
    const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
    const PatchCorner leftM=(a.inside|c.inside) ? unpackCorner(moonEvalCorner(ctx,x,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner midM=unpackCorner(moonEvalCorner(ctx,x+4,y+4));
    const PatchCorner rightM=(b.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
    moonDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y});
    moonDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y});
    moonDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4});
    moonDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4});
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier16(const MoonCtx& ctx)
{
    static_assert(width%16==0 && height%16==0 && bandHeight==16, "moonTier16 requires 16-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=16;
    constexpr int mid16ErrThresh=6;
    const int xGrid0=box.left&~15;
    const int xGrid1=std::min(width,(box.right+15)&~15);
    const int yGridTop=box.top&~15;
    const int yGridBot=std::min(height,(box.bottom+15)&~15);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>4;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/16+2> rows16[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows16[buf];
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                const std::uint8_t flags=static_cast<std::uint8_t>(
                    tag | (body>ctx.edgeMargin8 ? 0x40u : 0u) | (body>ctx.edgeMargin16 ? 0x80u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<4);
            const auto a=rows16[near][i], b=rows16[near][i+1], c=rows16[far][i], d=rows16[far][i+1];
            PatchCorner midM{0,0,0,0};
            bool haveMid=false;
            if ((a.inside&0x80u) &&
                a.inside==b.inside && a.inside==c.inside && a.inside==d.inside &&
                smoothMoonPatch(a,b,c,d,48,16)) {
                midM=unpackCorner(moonEvalCorner(ctx,x+8,y+8));
                haveMid=true;
                const int ar=(a.r+b.r+c.r+d.r+2)>>2;
                const int ag=(a.g+b.g+c.g+d.g+2)>>2;
                const int ab=(a.b+b.b+c.b+d.b+2)>>2;
                if (midM.inside==a.inside &&
                    std::abs(static_cast<int>(midM.r)-ar)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.g)-ag)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.b)-ab)<=mid16ErrThresh) {
                    fillPlanetPatch<16,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                               ctx.dst,x,y,ctx.yOffset);
                    continue;
                }
            }
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                const Vec ray=rayAt(static_cast<float>(x)+8.0f,static_cast<float>(y)+8.0f);
                const float q=dot(ray,ray);
                const float along=dot(ray,m.center);
                if (along*along+m.globe*q<-(ctx.outerLin16*(0.5f+0.5f*q)+ctx.outerQuad16) ||
                    along<=-ctx.alongMargin16) continue;
            }
            const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y)) : PatchCorner{0,0,0,0};
            PatchCorner leftM{0,0,0,0};
            if (a.inside|c.inside) {
                leftM=(rightValidI==i) ? prevRightM : unpackCorner(moonEvalCorner(ctx,x,y+8));
            }
            if (!haveMid && (a.inside|b.inside|c.inside|d.inside)) {
                midM=unpackCorner(moonEvalCorner(ctx,x+8,y+8));
            }
            PatchCorner rightM{0,0,0,0};
            if (b.inside|d.inside) {
                rightM=unpackCorner(moonEvalCorner(ctx,x+16,y+8));
                prevRightM=rightM;
                rightValidI=i+1;
            }
            const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y+16)) : PatchCorner{0,0,0,0};
            moonDrawSub8<Native>(ctx,{a,topM,leftM,midM,x,y});
            moonDrawSub8<Native>(ctx,{topM,b,midM,rightM,x+8,y});
            moonDrawSub8<Native>(ctx,{leftM,midM,c,botM,x,y+8});
            moonDrawSub8<Native>(ctx,{midM,rightM,botM,d,x+8,y+8});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier8(const MoonCtx& ctx)
{
    static_assert(width%8==0 && height%8==0 && bandHeight%8==0, "moonTier8 requires 8-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=8;
    const int xGrid0=box.left&~7;
    const int xGrid1=std::min(width,(box.right+7)&~7);
    const int yGridTop=box.top&~7;
    const int yGridBot=std::min(height,(box.bottom+7)&~7);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>3;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/8+2> rows8[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows8[buf];
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                const std::uint8_t flags=static_cast<std::uint8_t>(tag|(body>ctx.edgeMargin8 ? 0x40u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<3);
            const auto a=rows8[near][i], b=rows8[near][i+1], c=rows8[far][i], d=rows8[far][i+1];
            if ((a.inside&0x40u) &&
                ((a.inside^b.inside)&0x7fu)==0 &&
                ((a.inside^c.inside)&0x7fu)==0 &&
                ((a.inside^d.inside)&0x7fu)==0 &&
                smoothMoonPatch(a,b,c,d,48,16)) {
                fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                          ctx.dst,x,y,ctx.yOffset);
                continue;
            }
            const Vec ray=rayAt(static_cast<float>(x)+4.0f,static_cast<float>(y)+4.0f);
            const float q=dot(ray,ray);
            const float along=dot(ray,m.center);
            if (along*along+m.globe*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) continue;
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                constexpr PatchCorner empty{0,0,0,0};
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4});
                continue;
            }
            const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
            const PatchCorner leftM=(a.inside|c.inside)
                ? ((rightValidI==i) ? prevRightM : unpackCorner(moonEvalCorner(ctx,x,y+4)))
                : PatchCorner{0,0,0,0};
            const PatchCorner midM=unpackCorner(moonEvalCorner(ctx,x+4,y+4));
            PatchCorner rightM{0,0,0,0};
            if (b.inside|d.inside) {
                rightM=unpackCorner(moonEvalCorner(ctx,x+8,y+4));
                prevRightM=rightM;
                rightValidI=i+1;
            }
            const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
            moonDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y});
            moonDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y});
            moonDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4});
            moonDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier4(const MoonCtx& ctx)
{
    static_assert(width%4==0 && height%4==0 && bandHeight%4==0, "moonTier4 requires 4-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=4;
    const int xGrid0=box.left&~3;
    const int xGrid1=std::min(width,(box.right+3)&~3);
    const int yGridTop=box.top&~3;
    const int yGridBot=std::min(height,(box.bottom+3)&~3);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>2;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/4+2> rows4[2];
    const auto row=[&](auto& samples,int y) {
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),tag};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(rows4[near],yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(rows4[far],y+step);
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<2);
            moonDrawSub4<Native>(ctx,{rows4[near][i],rows4[near][i+1],rows4[far][i],rows4[far][i+1],x,y});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier2(const MoonCtx& ctx)
{
    static_assert(width%2==0 && height%2==0 && bandHeight%2==0, "moonTier2 requires 2-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    const int xGrid0=box.left&~1;
    const int xGrid1=std::min(width,(box.right+1)&~1);
    const int yGridTop=box.top&~1;
    const int yGridBot=std::min(height,(box.bottom+1)&~1);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    constexpr float rxStep2=2.0f*pixelAngle;
    const float dStep2=rxStep2*m.center.x;
    const float rxStart=(static_cast<float>(xGrid0)+1.0f-width*0.5f)*pixelAngle;
    for (int y=yStart;y<yEnd;y+=2) {
        const float ry=(height*0.5f-(static_cast<float>(y)+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rxStart;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int x=xGrid0;x<xGrid1;x+=2,rx+=rxStep2,d+=dStep2) {
            moonDrawCell<Native>(ctx,x,y,rx,ry,qy,d);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void renderMoonFrontRing(const MoonSetup& m,const PlanetSetup& parent,
                         const SpaceMaps::RingBlendEntry* ringBlend,
                         std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    const int y0=std::max({stripY0,m.box.top,parent.ringBox.top});
    const int y1=std::min({stripY1,m.box.bottom,parent.ringBox.bottom});
    const int x0=std::max(m.box.left,parent.ringBox.left);
    const int x1=std::min(m.box.right,parent.ringBox.right);
    if (y0>=y1 || x0>=x1) return;
    const Vec ringEqN=parent.eqUp*(parent.planeD>0.0f ? 1.0f : -1.0f);
    const float ringAbsD=std::abs(parent.planeD);
    for (int y=y0;y<y1;++y) {
        auto* row=dst+(y-yOffset)*width;
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*m.center.y+m.center.z;
        const float wy=ry*ringEqN.y+ringEqN.z;
        for (int x=x0;x<x1;++x) {
            const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
            const float w=rx*ringEqN.x+wy;
            if (w<=1e-6f) continue;
            const float d=rx*m.center.x+cyz;
            if (d<=0.0f) continue;
            const float q=rx*rx+qy;
            if (ringAbsD*q>=d*w) continue;
            const float body=d*d+m.globe*q;
            if (body<0.0f) continue;
            const float dmh=d-fastSqrtPos(body);
            if (dmh<=nearPlane*q || ringAbsD*q>=dmh*w) continue;
            blendBackRingPixel<Native>(parent,ringBlend,{rx,ry,1.0f},q,w,x,y,row[x]);
        }
    }
}

template<bool Native>
void renderMoonImpl(const MoonSetup& m,const SpaceMaps::MoonSurface* map,
                const PlanetSetup* parent,const SpaceMaps::RingLutSlot* parentRingSlot,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!m.visible || m.box.bottom<=stripY0 || m.box.top>=stripY1) return;
    if (m.patchSafe) {
        const float outerLin2=1.4707821f*m.edgeScale;
        const float outerQuad2=(1.04f*m.alongMargin2)*(1.04f*m.alongMargin2);
        const MoonCtx ctx{
            &m,map,dst,
            1.48f*m.edgeScale,2.8f*m.edgeScale,6.5f*m.edgeScale,14.0f*m.edgeScale,
            m.alongMargin2,m.alongMargin2*m.alongMargin2,
            3.0f*outerLin2,9.0f*outerQuad2,3.0f*m.alongMargin2,
            7.0f*outerLin2,49.0f*outerQuad2,7.0f*m.alongMargin2,
            15.0f*outerLin2,225.0f*outerQuad2,15.0f*m.alongMargin2,
            stripY0,stripY1,yOffset,
        };
        const int w=m.box.right-m.box.left, h=m.box.bottom-m.box.top;
        const float tierPx=std::max(m.apparentPx,static_cast<float>(std::max(w,h)));
        if (tierPx>=144.0f) moonTier16<Native>(ctx);
        else if (tierPx>=80.0f) moonTier8<Native>(ctx);
        else if (tierPx>=28.0f) moonTier4<Native>(ctx);
        else moonTier2<Native>(ctx);
    } else {
        const int y0=std::max(m.box.top,stripY0);
        const int y1=std::min(m.box.bottom,stripY1);
        for (int y=y0;y<y1;++y) {
            auto* row=dst+(y-yOffset)*width;
            const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
            const float qy=ry*ry+1.0f;
            const float cyz=ry*m.center.y+m.center.z;
            for (int x=m.box.left;x<m.box.right;++x) {
                const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
                const float q=rx*rx+qy;
                const float d=rx*m.center.x+cyz;
                if (d<=0.0f) continue;
                const float body=d*d+m.globe*q;
                if (body<0.0f) continue;
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                if (tMoon<=nearPlane) continue;
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                const Color col=shadeMoonCore(m.kind,m.seed,map,nView,bn,hitPt,
                                              m.sun,m.parentDir,m.planetshine,m.eclipse);
                row[x]=encodeColor<Native>(col);
            }
        }
    }
    if (m.checkFrontRing && parent!=nullptr && parentRingSlot!=nullptr) {
        renderMoonFrontRing<Native>(m,*parent,parentRingSlot->blend.data(),dst,stripY0,stripY1,yOffset);
    }
}
} // namespace

void projectStars(const Camera& cam, ProjectedStar* stars, int& count, bool& overflow)
{
    projectStarsImpl(cam, stars, count, overflow);
}

void starfieldStripNative(const Camera& cam, const ProjectedStar* stars, int count, bool overflow,
                          std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    starfieldStripImpl<true>(cam, stars, count, overflow, dst, stripY0, stripY1, yOffset);
}

void starfieldStripSwapped(const Camera& cam, const ProjectedStar* stars, int count, bool overflow,
                           std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    starfieldStripImpl<false>(cam, stars, count, overflow, dst, stripY0, stripY1, yOffset);
}

void prepareNebulaGrid(DustSetup& dust)
{
    if (!dust.visible) {
        dust.gridRowCount = 0;
        return;
    }
    const int boxW = dust.box.right - dust.box.left;
    const int boxH = dust.box.bottom - dust.box.top;
    int stepX = 8, stepY = 8;
    // Match screen sampling to octahedral texel footprint: 4x4 on small distant silhouettes,
    // 16x8 for low-frequency cold-bake placeholders and soft cloud interiors (< 1.05 R) to halve
    // horizontal ray evaluations while keeping 8 px vertical smoothness, and 8x8 on baked exterior
    // approaches and thin-shell remnants to keep curved rims, braided filaments, and knots crisp.
    const float closeRadius = dust.radius * 1.05f;
    if (boxW <= 128 && boxH <= 128) {
        stepX = 4;
        stepY = 4;
    } else if (!dust.bakedReady ||
               (dust.kind != NebulaKind::thinShellRemnant && dust.distanceSquared < closeRadius * closeRadius)) {
        stepX = 16;
        stepY = 8;
    }
    const int firstX = dust.box.left / stepX;
    const int endX = (dust.box.right + stepX - 1) / stepX;
    const int gridY0 = (dust.box.top / stepY) * stepY;
    const int gridYEnd = ((dust.box.bottom + stepY - 1) / stepY) * stepY;
    const int rowCount = (gridYEnd - gridY0) / stepY + 1;
    const int rowStride = (endX - firstX) + 1;
    assert(firstX >= 0 && endX <= width / stepX && firstX < endX);
    assert(gridY0 >= 0 && gridYEnd <= height && rowCount >= 2);
    assert(rowCount * rowStride <= SpaceMaps::nebulaGridMaxSamples);
    dust.gridStepX = static_cast<std::uint8_t>(stepX);
    dust.gridStepY = static_cast<std::uint8_t>(stepY);
    dust.gridFirstX = static_cast<std::int16_t>(firstX);
    dust.gridEndX = static_cast<std::int16_t>(endX);
    dust.gridY0 = static_cast<std::int16_t>(gridY0);
    dust.gridRowCount = static_cast<std::int16_t>(rowCount);
    dust.gridRowStride = static_cast<std::int16_t>(rowStride);
}

void sampleNebulaGrid(const DustSetup& dust, const Camera& cam, SpaceMaps& maps, ParallelExecutor parallel)
{
    if (!dust.visible || dust.gridRowCount <= 0) return;
    DustSample* const grid = maps.dustGrid.data();
    const int stepX = dust.gridStepX;
    const int stepY = dust.gridStepY;
    const int firstX = dust.gridFirstX;
    const int cols = dust.gridEndX - dust.gridFirstX;
    const int rowStride = dust.gridRowStride;
    const int rowCount = dust.gridRowCount;
    const int gridY0 = dust.gridY0;
    if (!parallel.run || rowCount <= 1) {
        for (int ri = 0; ri < rowCount; ++ri) {
            sampleDustRow(cam, maps, dust, grid + ri * rowStride, stepX, firstX, cols, gridY0 + ri * stepY);
        }
        return;
    }
    struct NebulaGridJob {
        const Camera* cam;
        const SpaceMaps* maps;
        const DustSetup* dust;
        DustSample* grid;
        int stepX, stepY, firstX, cols, rowStride, gridY0;
    };
    NebulaGridJob job{&cam, &maps, &dust, grid, stepX, stepY, firstX, cols, rowStride, gridY0};
    parallel.dispatch(rowCount, [](void* raw, int ri, int) {
        const auto& j = *static_cast<const NebulaGridJob*>(raw);
        sampleDustRow(*j.cam, *j.maps, *j.dust, j.grid + ri * j.rowStride,
                      j.stepX, j.firstX, j.cols, j.gridY0 + ri * j.stepY);
    }, &job);
}

void nebulaNative(const DustSetup& dust, const SpaceMaps& maps,
                  std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    nebulaImpl<true>(dust, maps, dst, stripY0, stripY1, yOffset);
}

void nebulaSwapped(const DustSetup& dust, const SpaceMaps& maps,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    nebulaImpl<false>(dust, maps, dst, stripY0, stripY1, yOffset);
}

StarSetup prepareStar(const Camera& cam, const Star& star, double clock)
{
    return prepareStarImpl(cam, star, clock);
}

void renderStarNative(const StarSetup& s, const SpaceMaps::StarSurface* map, const StarOccluders& occluders,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderStarImpl<true>(s, map, occluders, dst, stripY0, stripY1, yOffset);
}

void renderStarSwapped(const StarSetup& s, const SpaceMaps::StarSurface* map, const StarOccluders& occluders,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderStarImpl<false>(s, map, occluders, dst, stripY0, stripY1, yOffset);
}

PlanetSetup preparePlanet(const Camera& cam, const World& world, Vec starLight)
{
    return preparePlanetImpl(cam, world, starLight);
}

void planetNative(const PlanetSetup& p, const SpaceMaps::Surface* map, const SpaceMaps::RingLutSlot* ringSlot,
                  std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    planetImpl<true>(p, map, ringSlot, dst, stripY0, stripY1, yOffset);
}

void planetSwapped(const PlanetSetup& p, const SpaceMaps::Surface* map, const SpaceMaps::RingLutSlot* ringSlot,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    planetImpl<false>(p, map, ringSlot, dst, stripY0, stripY1, yOffset);
}

void projectDistantStars(const Survey& game, const Camera& cam, DistantStarProj* out, int& count)
{
    projectDistantStarsImpl(game, cam, out, count);
}

void renderDistantStarsNative(const DistantStarProj* stars, int count, std::uint16_t* dst,
                              int stripY0, int stripY1, int yOffset)
{
    renderDistantStarsImpl<true>(stars, count, dst, stripY0, stripY1, yOffset);
}

void renderDistantStarsSwapped(const DistantStarProj* stars, int count, std::uint16_t* dst,
                               int stripY0, int stripY1, int yOffset)
{
    renderDistantStarsImpl<false>(stars, count, dst, stripY0, stripY1, yOffset);
}

void projectDistantNebulae(const Survey& game, const Camera& cam, DistantNebulaProj* out, int& count)
{
    projectDistantNebulaeImpl(game, cam, out, count);
}

void renderDistantNebulaeNative(const DistantNebulaProj* nebulae, int count, std::uint16_t* dst,
                                int stripY0, int stripY1, int yOffset)
{
    renderDistantNebulaeImpl<true>(nebulae, count, dst, stripY0, stripY1, yOffset);
}

void renderDistantNebulaeSwapped(const DistantNebulaProj* nebulae, int count, std::uint16_t* dst,
                                 int stripY0, int stripY1, int yOffset)
{
    renderDistantNebulaeImpl<false>(nebulae, count, dst, stripY0, stripY1, yOffset);
}

void projectNebulaEdgeStars(const Survey& game, const Camera& cam, DistantStarProj* out,
                            int& backCount, int& totalCount)
{
    projectNebulaEdgeStarsImpl(game, cam, out, backCount, totalCount);
}

Color analyticMoonAlbedoFast(MoonKind kind, std::uint32_t seed, Vec bodyNormal)
{
    return analyticMoonAlbedoFastImpl(kind, seed, bodyNormal);
}

Color shadeMoonCorePublic(MoonKind kind, std::uint32_t seed, const SpaceMaps::MoonSurface* map,
                          Vec worldNormalView, Vec bodyNormal, Vec hitPointView, Vec sunDirView,
                          Vec parentDirView, float planetshineStrength,
                          const MoonEclipseParams& eclipse)
{
    return shadeMoonCore(kind, seed, map, worldNormalView, bodyNormal, hitPointView,
                         sunDirView, parentDirView, planetshineStrength, eclipse);
}

MoonSetup prepareMoon(const Camera& cam, const Survey& game, unsigned moonIndex)
{
    return prepareMoonImpl(cam, game, moonIndex);
}

void renderMoonNative(const MoonSetup& m, const SpaceMaps::MoonSurface* map, const PlanetSetup* parent,
                      const SpaceMaps::RingLutSlot* parentRingSlot,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderMoonImpl<true>(m, map, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

void renderMoonSwapped(const MoonSetup& m, const SpaceMaps::MoonSurface* map, const PlanetSetup* parent,
                       const SpaceMaps::RingLutSlot* parentRingSlot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderMoonImpl<false>(m, map, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

} // namespace far_daylight::space_detail
