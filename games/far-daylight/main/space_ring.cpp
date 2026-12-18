#include "space_internal.h"

namespace far_daylight::space_detail {
namespace {
using namespace scene;
using namespace procedural;

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void prepareRingLutsImpl(SpaceMaps& maps,std::array<PlanetSetup,maxActiveWorlds>& planets,unsigned wc)
{
    auto bakeRingTable=[](const std::array<SpaceMaps::RingBlendEntry,SpaceMaps::ringLutSize+1>& blend,
                          std::array<SpaceMaps::RingBakedEntry,SpaceMaps::ringLutSize+1>& out,
                          std::uint32_t lit) {
        static_assert(spaceRed==0 && spaceGreen==1 && spaceBlue==1, "spaceColor shortcut assumes (0,1,1) RGB565");
        const std::uint16_t bgNative=encodeColor<true>(spaceColor);
        const std::uint32_t bgPairNative=static_cast<std::uint32_t>(bgNative)|(static_cast<std::uint32_t>(bgNative)<<16);
        auto onSpaceNative=[](std::uint32_t emit32,std::uint32_t keep5,std::uint32_t round5) -> std::uint16_t {
            const std::uint32_t dither32=(round5<<21)|(round5<<11)|round5;
            const std::uint32_t res=((keep5<<21)+keep5+emit32+dither32)>>5;
            const std::uint32_t m=res&0x07e0f81fu;
            return static_cast<std::uint16_t>(m|(m>>16));
        };
        for (int k=0;k<SpaceMaps::ringLutSize;++k) {
            const auto& e=blend[k];
            if (e.keep5==32u) {
                out[k]={0u,32u,{bgPairNative,bgPairNative}};
            } else {
                const std::uint32_t rb=e.rbPremul*lit;
                const std::uint32_t g=static_cast<std::uint32_t>(e.gPremul)*lit;
                const std::uint32_t emit32=((g<<16)&0xffe00000u) |
                                           ((rb>>11)&0x001ff800u) |
                                           ((rb>>6)&0x000003ffu);
                const std::uint32_t row0=static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,4u)) |
                                         (static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,20u))<<16);
                const std::uint32_t row1=static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,28u)) |
                                         (static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,12u))<<16);
                out[k]={emit32,e.keep5,{row0,row1}};
            }
        }
        out[SpaceMaps::ringLutSize]={0u,32u,{bgPairNative,bgPairNative}};
    };
    for (unsigned i=0;i<wc;++i) {
        auto& p=planets[i];
        p.ringLutSlot=-1;
        if (!p.hasRing || (!p.visible && !p.ringVisible)) continue;
        auto& slot=maps.ringLuts[i];
        const bool match=slot.key.valid && slot.key.seed==p.seed &&
                         slot.key.rInRatio==p.rInRatio && slot.key.rOutRatio==p.rOutRatio;
        if (!match) {
            const auto& pal=gasGiantPalette(p.seed);
            const float invSpan=1.0f/(p.rOutRatio-p.rInRatio);
            const float rSqSpan=p.rOutRatioSq-p.rInRatioSq;
            for (int k=0;k<SpaceMaps::ringLutSize;++k) {
                const float rNormSq=p.rInRatioSq+((static_cast<float>(k)+0.5f)/SpaceMaps::ringLutSize)*rSqSpan;
                const float u=std::clamp((std::sqrt(rNormSq)-p.rInRatio)*invSpan,0.0f,1.0f);
                const auto rs=ringProfile(u,p.seed);
                if (rs.opacity<=0.004f) {
                    slot.texels[k]={0,0,0,0};
                    slot.blend[k]={0u,0u,32u,0u};
                } else {
                    const Color baseCol=mix(pal.ringDust,pal.ringBright,weight(rs.tone));
                    const int alpha=std::clamp(weight(rs.opacity),0,255);
                    slot.texels[k]={
                        static_cast<std::uint8_t>(std::clamp(baseCol.r,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.g,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.b,0,255)),
                        static_cast<std::uint8_t>(alpha)
                    };
                    if (alpha==0) {
                        slot.blend[k]={0u,0u,32u,0u};
                    } else {
                        // Floor keep5 = (256-alpha)>>3 ensures alpha <= 8*(32-keep5), so packed 0x07e0f81f
                        // base*keep5 + emit32 + dither32 never overflows any channel lane for any lit in [0..256].
                        const unsigned ua=static_cast<unsigned>(alpha);
                        const unsigned rA=(static_cast<unsigned>(std::clamp(baseCol.r,0,248))*ua)>>8;
                        const unsigned gA=(static_cast<unsigned>(std::clamp(baseCol.g,0,252))*ua)>>8;
                        const unsigned bA=(static_cast<unsigned>(std::clamp(baseCol.b,0,248))*ua)>>8;
                        const std::uint8_t keep5=static_cast<std::uint8_t>((256u-ua)>>3);
                        slot.blend[k]={
                            (rA<<16)|bA,
                            static_cast<std::uint16_t>(gA),
                            keep5,
                            0u
                        };
                    }
                }
            }
            slot.blend[SpaceMaps::ringLutSize]={0u,0u,32u,0u};
            static_assert(SpaceMaps::ringLutSize*255u<=65535u, "shadowAlphaPrefix must fit in uint16_t");
            std::uint16_t alphaSum=0u;
            slot.shadowAlphaPrefix[0]=0u;
            for (int idx=0;idx<SpaceMaps::ringLutSize;++idx) {
                alphaSum=static_cast<std::uint16_t>(alphaSum+slot.texels[idx].alpha);
                slot.shadowAlphaPrefix[idx+1]=alphaSum;
            }
            // Segment 7-texel smoothed ring opacity into structural monotonic zones (2..outer-1)
            // with one split per major opacity jump (>= 96), biased toward low-opacity gaps so
            // broad plateaus (C/B/Cassini/A) merge in 16x16/8x8/4x4, single edges use 2x2, and narrow
            // shadows or skipped gaps (zone jump >= 2) automatically subdivide to 1x1.
            constexpr int lutN=SpaceMaps::ringLutSize;
            std::uint8_t sm[lutN];
            for (int k=0;k<lutN;++k) {
                int sum=0, cnt=0;
                const int j0=std::max(0,k-3), j1=std::min(lutN-1,k+3);
                for (int j=j0;j<=j1;++j) { sum+=slot.texels[j].alpha; ++cnt; }
                sm[k]=static_cast<std::uint8_t>((sum+(cnt>>1))/cnt);
            }
            constexpr int splitThresh=96;
            constexpr int settleDrop=14;
            std::uint8_t splits[64];
            int splitCount=0;
            int k=0, pMin=sm[0], pMax=sm[0];
            while (k<lutN) {
                const int a=sm[k];
                const int dir=((a-pMin>splitThresh) && (a>pMax)) ? 1
                            : (((pMax-a>splitThresh) && (a<pMin)) ? -1 : 0);
                if (dir==0) {
                    pMin=std::min(pMin,a);
                    pMax=std::max(pMax,a);
                    ++k;
                    continue;
                }
                const int fromVal=(dir>0) ? pMin : pMax;
                int startK=k;
                while (startK>0 && (static_cast<int>(sm[startK])-static_cast<int>(sm[startK-1]))*dir>=0 &&
                       (static_cast<int>(sm[startK-1])-fromVal)*dir>8) {
                    --startK;
                }
                int extK=k, extVal=a;
                for (int j=k+1;j<lutN;++j) {
                    const int d=(static_cast<int>(sm[j])-extVal)*dir;
                    if (d>=0) { extVal=sm[j]; extK=j; }
                    else if (-d>=settleDrop || (j-extK>=6 && -d<=6)) break;
                }
                // Bias split toward the lower-opacity side (0.25*high + 0.75*low) so gap zones never absorb dark walls.
                const int splitVal=(dir<0) ? ((fromVal+3*extVal)/4) : ((3*fromVal+extVal)/4);
                int splitK=startK;
                for (int m=startK;m<=extK;++m) {
                    if ((static_cast<int>(sm[m])-splitVal)*dir>=0) { splitK=m; break; }
                }
                if (splitK>0 && (splitCount==0 || splitK>splits[splitCount-1]) && splitCount<58) {
                    splits[splitCount++]=static_cast<std::uint8_t>(splitK);
                }
                k=extK+1;
                pMin=pMax=extVal;
            }
            std::uint8_t zone=2u;
            for (int idx=0, si=0;idx<lutN;++idx) {
                if (si<splitCount && idx>=splits[si]) { ++zone; ++si; }
                slot.shadowZones[idx]=zone;
            }
            // Merge a trailing fade-to-0 taper into outerShadowZone so the outer shadow edge stays a single 2x2 step.
            slot.outerShadowZone=(splitCount>0 && sm[lutN-1]<=24) ? zone : static_cast<std::uint8_t>(zone+1u);
            slot.key={p.seed,p.rInRatio,p.rOutRatio,true};
            slot.bakedLitVal=0xffffffffu;
            slot.bakedUmbraVal=0xffffffffu;
        }
        const std::uint32_t litFull0=static_cast<std::uint32_t>(
            std::clamp((0.05f+p.ringBaseLight)*0.90f,0.04f,1.0f)*256.0f);
        const std::uint32_t litUmbra0=static_cast<std::uint32_t>(
            std::clamp((0.05f+p.ringBaseLight*0.06f)*0.90f,0.04f,1.0f)*256.0f);
        if (slot.bakedLitVal!=litFull0) {
            bakeRingTable(slot.blend,slot.bakedLit,litFull0);
            slot.bakedLitVal=litFull0;
        }
        if (slot.bakedUmbraVal!=litUmbra0) {
            bakeRingTable(slot.blend,slot.bakedUmbra,litUmbra0);
            slot.bakedUmbraVal=litUmbra0;
        }
        p.ringLutSlot=static_cast<std::int8_t>(i);
    }
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t ringDither32(std::uint32_t round5)
{
    return (round5<<21)|(round5<<11)|round5;
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t ringEmit32(const SpaceMaps::RingBlendEntry& e,std::uint32_t lit)
{
    const std::uint32_t rb=e.rbPremul*lit;
    const std::uint32_t g=static_cast<std::uint32_t>(e.gPremul)*lit;
    return ((g>>5)<<21)|((rb>>22)<<11)|((rb>>6)&0x000003ffu);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingBaked(std::uint16_t base,const SpaceMaps::RingBakedEntry& e,
                                                        std::uint32_t dither32)
{
    const std::uint32_t k=e.keep5;
    if (k==32u) return base;
    const std::uint32_t rgb=decodeRgb565<Native>(base);
    const std::uint32_t s=(rgb|(rgb<<16))&0x07e0f81fu;
    const std::uint32_t res=(s*k+e.emit32+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingEntryOnSpace(const SpaceMaps::RingBlendEntry& e,
                                                               std::uint32_t lit,std::uint32_t dither32)
{
    static_assert(spaceRed==0 && spaceGreen==1 && spaceBlue==1, "spaceColor shortcut assumes (0,1,1) RGB565");
    const std::uint32_t k=e.keep5;
    const std::uint32_t res=((k<<21)+k+ringEmit32(e,lit)+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingEntry(std::uint16_t base,const SpaceMaps::RingBlendEntry& e,
                                                        std::uint32_t lit,std::uint32_t dither32)
{
    const std::uint32_t k=e.keep5;
    if (k==32u) return base;
    const std::uint32_t rgb=decodeRgb565<Native>(base);
    const std::uint32_t s=(rgb|(rgb<<16))&0x07e0f81fu;
    const std::uint32_t res=(s*k+ringEmit32(e,lit)+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void writeRingPair(std::uint16_t* row,SpaceU32* out32,int k,int px,
                                              const SpaceMaps::RingBlendEntry& e0,std::uint32_t l0,
                                              const SpaceMaps::RingBlendEntry& e1,std::uint32_t l1,
                                              std::uint32_t dEven32,std::uint32_t dOdd32,std::uint32_t bgPair)
{
    if (out32) {
        const std::uint32_t pair=out32[k];
        if (pair==bgPair) {
            const std::uint16_t p0=blendRingEntryOnSpace<Native>(e0,l0,dEven32);
            const std::uint16_t p1=blendRingEntryOnSpace<Native>(e1,l1,dOdd32);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        } else {
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,l0,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,l1,dOdd32);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
    } else {
        if (e0.keep5!=32u) row[px]=blendRingEntry<Native>(row[px],e0,l0,dEven32);
        if (e1.keep5!=32u) row[px+1]=blendRingEntry<Native>(row[px+1],e1,l1,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void blendBackRingPixelImpl(const PlanetSetup& p,const SpaceMaps::RingBlendEntry* blendLut,
                        Vec ray,float q,float w,int x,int y,std::uint16_t& pixelOut)
{
    const float tRing=std::abs(p.planeD)*fastRecipPos(w);
    if (tRing<=nearPlane) return;
    const float tR=tRing*p.inverseRadius;
    const float u=dot(ray,p.eqRight)*tR-p.ringCenterU;
    const float v=dot(ray,p.eqFwd)*tR-p.ringCenterV;
    const float rSq=u*u+v*v;
    if (rSq<p.rInRatioSq || rSq>p.rOutRatioSq) return;
    const auto& entry=blendLut[std::clamp(static_cast<int>((rSq-p.rInRatioSq)*p.invRingRatioSqScale),
                                          0,SpaceMaps::ringLutSize-1)];
    if (entry.keep5==32u) return;
    const float sunProj=u*p.ringSunU+v*p.ringSunV;
    float sunLit=1.0f;
    if (sunProj<0.0f) {
        sunLit=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj));
    }
    const float sdot=dot(ray,p.sun);
    const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
    const float litF=std::clamp((0.05f+p.ringBaseLight*sunLit)*phase,0.04f,1.0f);
    const std::uint32_t round5=static_cast<std::uint32_t>((y&1) ? ((x&1) ? 12u : 28u) : ((x&1) ? 20u : 4u));
    pixelOut=blendRingEntry<Native>(pixelOut,entry,static_cast<std::uint32_t>(litF*256.0f),ringDither32(round5));
}

inline float rxToPixelClamped(float rx)
{
    const float px=rx*focal+width*0.5f-0.5f;
    if (!(px>=-4.0f)) return -4.0f;
    return px>static_cast<float>(width)+4.0f ? static_cast<float>(width)+4.0f : px;
}

// Numerically stable Citardauq roots for a*x^2 + 2*b*x + c = 0 (a != 0, invA = 1/a), sorted rLo <= rHi.
// Conservative mode keeps grazing tangent scanlines from dropping on 1-ULP FP rounding.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
bool solveQuadHalfB(float a,float invA,float b,float c,bool conservative,float& rLo,float& rHi)
{
    float disc=b*b-a*c;
    if (conservative) {
        const float tol=1e-5f*(b*b+std::abs(a*c));
        if (disc<-tol) return false;
        if (disc<0.0f) disc=0.0f;
    } else if (disc<=0.0f) {
        return false;
    }
    const float sq=fastSqrtPos(disc);
    const float q=(b>=0.0f) ? -(b+sq) : (-b+sq);
    float r1=0.0f, r2=0.0f;
    if (std::abs(q)>1e-30f) {
        r1=q*invA;
        r2=c*fastRecipSigned(q);
    }
    if (r1<=r2) { rLo=r1; rHi=r2; }
    else { rLo=r2; rHi=r1; }
    return true;
}

struct RingRowCtx {
    const PlanetSetup* p;
    const SpaceMaps::RingLutSlot* ringSlot;
    const SpaceMaps::RingBlendEntry* blendLut;
    std::uint16_t* row;
    Vec eqN;
    float absD, absDR, nearR, invRingScaleQ16;
    float qy, wY, pUY, pVY, dY, sunYz;
    int atmX0, atmX1;
    int oddRow;
    bool q16Safe;
    bool rowConstPhase;
};

struct RingSpanDesc {
    float rxa;
    float au0, av0, arSq;
    float bu0, bv0, brSq;
    float mu0, mv0, mrSq;
    int bx, len;
    bool hasMid;
};

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16BakedImpl(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                                                     int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    const int pairs=pairsAndParity>>1;
    const int oddRow=pairsAndParity&1;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    const std::uint16_t bgEncoded=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(bgEncoded)|(static_cast<std::uint32_t>(bgEncoded)<<16);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const auto& e0=lut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=lut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            if (pair==bgPair) {
                if constexpr (Native) {
                    *out32=(e0.spaceRow[oddRow]&0xffffu)|(e1.spaceRow[oddRow]&0xffff0000u);
                } else {
                    const std::uint16_t p0=__builtin_bswap16(static_cast<std::uint16_t>(e0.spaceRow[oddRow]&0xffffu));
                    const std::uint16_t p1=__builtin_bswap16(static_cast<std::uint16_t>(e1.spaceRow[oddRow]>>16));
                    *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
                }
            } else {
                const std::uint16_t p0=blendRingBaked<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,dEven32);
                const std::uint16_t p1=blendRingBaked<Native>(static_cast<std::uint16_t>(pair>>16),e1,dOdd32);
                *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
            }
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const auto& e0=lut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingBaked<Native>(dst[k<<1],e0,dEven32);
        const auto& e1=lut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingBaked<Native>(dst[(k<<1)+1],e1,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16BakedNative(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                            int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    drawRingQ16BakedImpl<true>(dst,lut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16BakedSwapped(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                             int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    drawRingQ16BakedImpl<false>(dst,lut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16LitImpl(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                                                   int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,
                                                   std::uint32_t lit)
{
    const int pairs=pairsAndParity>>1;
    const bool oddRow=(pairsAndParity&1)!=0;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,lit,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,lit,dOdd32);
            *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingEntry<Native>(dst[k<<1],e0,lit,dEven32);
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingEntry<Native>(dst[(k<<1)+1],e1,lit,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16LitNative(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                          int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    drawRingQ16LitImpl<true>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16LitSwapped(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                           int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    drawRingQ16LitImpl<false>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16RampImpl(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                                                    int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,
                                                    int litQ8,int dLitQ8)
{
    const int pairs=pairsAndParity>>1;
    const bool oddRow=(pairsAndParity&1)!=0;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const std::uint32_t la=static_cast<std::uint32_t>(litQ8)>>8;
            litQ8+=dLitQ8;
            const std::uint32_t lb=static_cast<std::uint32_t>(litQ8)>>8;
            litQ8+=dLitQ8;
            const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,la,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,lb,dOdd32);
            *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const std::uint32_t la=static_cast<std::uint32_t>(litQ8)>>8;
        litQ8+=dLitQ8;
        const std::uint32_t lb=static_cast<std::uint32_t>(litQ8)>>8;
        litQ8+=dLitQ8;
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingEntry<Native>(dst[k<<1],e0,la,dEven32);
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingEntry<Native>(dst[(k<<1)+1],e1,lb,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16RampNative(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                           int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,int litQ8,int dLitQ8)
{
    drawRingQ16RampImpl<true>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,litQ8,dLitQ8);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16RampSwapped(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                            int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,int litQ8,int dLitQ8)
{
    drawRingQ16RampImpl<false>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,litQ8,dLitQ8);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void dispatchRingQ16Const(const RingRowCtx& rc,std::uint16_t* dst,int pairsAndParity,
                                                     int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    const auto* slot=rc.ringSlot;
    if (lit==slot->bakedLitVal) {
        if constexpr (Native) drawRingQ16BakedNative(dst,slot->bakedLit.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
        else drawRingQ16BakedSwapped(dst,slot->bakedLit.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
    } else if (lit==slot->bakedUmbraVal) {
        if constexpr (Native) drawRingQ16BakedNative(dst,slot->bakedUmbra.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
        else drawRingQ16BakedSwapped(dst,slot->bakedUmbra.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
    } else {
        if constexpr (Native) drawRingQ16LitNative(dst,rc.blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
        else drawRingQ16LitSwapped(dst,rc.blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void shadeRingExactImpl(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    const auto& p=*rc.p;
    const Vec c=p.center, sun=p.sun, eqRight=p.eqRight, eqFwd=p.eqFwd, eqN=rc.eqN;
    const float absD=rc.absD, absDR=rc.absDR, nearR=rc.nearR;
    const float qy=rc.qy, wY=rc.wY, pUY=rc.pUY, pVY=rc.pVY, dY=rc.dY, sunYz=rc.sunYz;
    const float cU=p.ringCenterU, cV=p.ringCenterV, sunU=p.ringSunU, sunV=p.ringSunV;
    const float rInSq=p.rInRatioSq, rOutSq=p.rOutRatioSq, invScale=p.invRingRatioSqScale;
    const float baseLight=p.ringBaseLight, shell=p.shell;
    const auto* blendLut=rc.blendLut;
    auto* row=rc.row;
    const std::uint32_t dEven32=ringDither32(rc.oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(rc.oddRow ? 12u : 20u);

    const bool constPhase=(xe-xs<=8);
    float sharedPhase=0.90f;
    if (constPhase && xs<xe) {
        const float rxM=(0.5f*static_cast<float>(xs+xe)-width*0.5f)*pixelAngle;
        const float sdot=rxM*sun.x+sunYz;
        if (sdot>0.0f) sharedPhase=0.90f+0.18f*sdot*invSqrt(rxM*rxM+qy);
    }
    for (int x=xs;x<xe;++x) {
        const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
        const float w=rx*eqN.x+wY;
        if (w<=1e-6f) continue;
        const float tR=absDR*fastRecipPos(w);
        if (tR<=nearR) continue;
        const float u=(rx*eqRight.x+pUY)*tR-cU, v=(rx*eqFwd.x+pVY)*tR-cV;
        const float rSq=u*u+v*v;
        if (rSq<rInSq || rSq>rOutSq) continue;
        const float q=rx*rx+qy;
        if (checkOcc && x>=rc.atmX0 && x<rc.atmX1) {
            const float d=rx*c.x+dY;
            if (d>0.0f && absD*q>d*w && d*d+shell*q>0.0f) continue;
        }
        const auto& e=blendLut[std::clamp(static_cast<int>((rSq-rInSq)*invScale),0,SpaceMaps::ringLutSize-1)];
        if (e.keep5==32u) continue;
        const float sunProj=u*sunU+v*sunV;
        const float sunLit=(sunProj<0.0f)
            ? (0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj))) : 1.0f;
        float phase=sharedPhase;
        if (!constPhase) {
            const float sdot=rx*sun.x+sunYz;
            phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
        }
        const float litF=std::clamp((0.05f+baseLight*sunLit)*phase,0.04f,1.0f);
        row[x]=blendRingEntry<Native>(row[x],e,static_cast<std::uint32_t>(litF*256.0f),(x&1) ? dOdd32 : dEven32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void shadeRingExactNative(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    shadeRingExactImpl<true>(rc,xs,xe,checkOcc);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void shadeRingExactSwapped(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    shadeRingExactImpl<false>(rc,xs,xe,checkOcc);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void shadeRingExact(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    if constexpr (Native) shadeRingExactNative(rc,xs,xe,checkOcc);
    else shadeRingExactSwapped(rc,xs,xe,checkOcc);
}

inline std::uint32_t ringPenumbraLit(float u,float v,float rSq,float sunU,float sunV,
                                     float baseLitPhase,float sunLitPhase,std::uint32_t litFull)
{
    const float sp=u*sunU+v*sunV;
    if (sp>=0.0f) return litFull;
    const float sl=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sp*sp));
    return static_cast<std::uint32_t>(std::clamp(baseLitPhase+sunLitPhase*sl,0.04f,1.0f)*256.0f);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void drawRingSpanPenumbra(const RingRowCtx& rc,const RingSpanDesc& sp,float invLen,
                          int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    const auto& p=*rc.p;
    const int bx=sp.bx, len=sp.len;
    const float au0=sp.au0, av0=sp.av0, arSq=sp.arSq;
    const float bu0=sp.bu0, bv0=sp.bv0, brSq=sp.brSq;
    const bool hasMid=sp.hasMid;
    const float mu0=sp.mu0, mv0=sp.mv0, mrSq=sp.mrSq;
    const float sunU=p.ringSunU, sunV=p.ringSunV;
    const float duS=bu0-au0, dvS=bv0-av0;
    const float rxM=sp.rxa+static_cast<float>(len-1)*(0.5f*pixelAngle);
    const float sdot=rc.rowConstPhase ? -1.0f : (rxM*p.sun.x+rc.sunYz);
    const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(rxM*rxM+rc.qy)) : 0.90f;
    const float baseLitPhase=0.05f*phase, sunLitPhase=p.ringBaseLight*phase;
    const std::uint32_t litConst=static_cast<std::uint32_t>(std::clamp(
        baseLitPhase+sunLitPhase,0.04f,1.0f)*256.0f);
    // Penumbra transition: sample endpoints + midpoint; smooth ramps dispatch into IRAM integer Q8 ramp.
    const std::uint32_t l0=ringPenumbraLit(au0,av0,arSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const float mu=hasMid ? mu0 : (0.5f*(au0+bu0));
    const float mv=hasMid ? mv0 : (0.5f*(av0+bv0));
    const float mSq=hasMid ? mrSq : (mu*mu+mv*mv);
    const std::uint32_t lM=ringPenumbraLit(mu,mv,mSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const std::uint32_t l1=ringPenumbraLit(bu0,bv0,brSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const bool smallSpan=(duS*duS+dvS*dvS<0.25f);
    if (smallSpan && l0==lM && lM==l1) {
        dispatchRingQ16Const<Native>(rc,rc.row+bx,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,l0);
        return;
    }
    if (smallSpan &&
        std::abs(static_cast<int>(lM)-static_cast<int>(l0))<=48 &&
        std::abs(static_cast<int>(l1)-static_cast<int>(lM))<=48) {
        const int errMid=std::abs(static_cast<int>(l0+l1)-2*static_cast<int>(lM));
        if (errMid<=6) {
            const int fullScale=(len==32) ? 8 : ((len==16) ? 16 : ((len==8) ? 32 : 64));
            const int dLit=(static_cast<int>(l1)-static_cast<int>(l0))*fullScale;
            if constexpr (Native) {
                drawRingQ16RampNative(rc.row+bx,rc.blendLut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                      static_cast<int>(l0)<<8,dLit);
            } else {
                drawRingQ16RampSwapped(rc.row+bx,rc.blendLut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                       static_cast<int>(l0)<<8,dLit);
            }
            return;
        }
        if (errMid<=24) {
            const int halfLen=len>>1;
            const int stepScale=(len==32) ? 16 : ((len==16) ? 32 : ((len==8) ? 64 : 128));
            const int dLitA=(static_cast<int>(lM)-static_cast<int>(l0))*stepScale;
            const int dLitB=(static_cast<int>(l1)-static_cast<int>(lM))*stepScale;
            const int idxMid=static_cast<int>(
                static_cast<std::int64_t>(idxQ16)+
                static_cast<std::int64_t>(halfLen)*static_cast<std::int64_t>(dIdxQ16)+
                static_cast<std::int64_t>((halfLen*(halfLen-1))>>1)*static_cast<std::int64_t>(ddIdxQ16));
            const int dIdxMid=static_cast<int>(
                static_cast<std::int64_t>(dIdxQ16)+
                static_cast<std::int64_t>(halfLen)*static_cast<std::int64_t>(ddIdxQ16));
            if constexpr (Native) {
                drawRingQ16RampNative(rc.row+bx,rc.blendLut,halfLen|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                      static_cast<int>(l0)<<8,dLitA);
                drawRingQ16RampNative(rc.row+bx+halfLen,rc.blendLut,halfLen|rc.oddRow,idxMid,dIdxMid,ddIdxQ16,
                                      static_cast<int>(lM)<<8,dLitB);
            } else {
                drawRingQ16RampSwapped(rc.row+bx,rc.blendLut,halfLen|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                       static_cast<int>(l0)<<8,dLitA);
                drawRingQ16RampSwapped(rc.row+bx+halfLen,rc.blendLut,halfLen|rc.oddRow,idxMid,dIdxMid,ddIdxQ16,
                                       static_cast<int>(lM)<<8,dLitB);
            }
            return;
        }
    }
    if (hasMid) {
        shadeRingExact<Native>(rc,bx,bx+len,false);
        return;
    }
    const int pairs=len>>1;
    const std::uint32_t dEven32=ringDither32(rc.oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(rc.oddRow ? 12u : 20u);
    const std::uint16_t bgEncoded=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(bgEncoded)|(static_cast<std::uint32_t>(bgEncoded)<<16);
    auto* dst=rc.row+bx;
    SpaceU32* out32=((reinterpret_cast<std::uintptr_t>(dst)&3u)==0)
        ? reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4)) : nullptr;
    const auto* blendLut=rc.blendLut;
    const float du=duS*invLen, dv=dvS*invLen;
    float pu=au0, pv=av0;
    std::uint32_t lCur=l0;
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const float nu=pu+2.0f*du, nv=pv+2.0f*dv;
        const std::uint32_t lNext=ringPenumbraLit(nu,nv,nu*nu+nv*nv,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if ((e0.keep5&e1.keep5)!=32u) {
            const std::uint32_t lMid=(std::abs(static_cast<int>(lNext)-static_cast<int>(lCur))>48)
                ? ringPenumbraLit(pu+du,pv+dv,(pu+du)*(pu+du)+(pv+dv)*(pv+dv),
                                  sunU,sunV,baseLitPhase,sunLitPhase,litConst)
                : ((lCur+lNext)>>1);
            writeRingPair<Native>(dst,out32,k,k<<1,e0,lCur,e1,lMid,dEven32,dOdd32,bgPair);
        }
        pu=nu; pv=nv; lCur=lNext;
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingSpanImpl(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    const auto& p=*rc.p;
    const int bx=sp.bx, len=sp.len;
    const float au0=sp.au0, av0=sp.av0, arSq=sp.arSq;
    const float bu0=sp.bu0, bv0=sp.bv0, brSq=sp.brSq;
    const bool hasMid=sp.hasMid;
    const float mu0=sp.mu0, mv0=sp.mv0, mrSq=sp.mrSq;
    const float rInSq=p.rInRatioSq, rOutSqQuadLimit=p.rOutRatioSq*4.0f;
    if (!rc.q16Safe || arSq>=rOutSqQuadLimit || brSq>=rOutSqQuadLimit || (hasMid && mrSq>=rOutSqQuadLimit)) {
        shadeRingExact<Native>(rc,bx,bx+len,false);
        return;
    }
    const float sunU=p.ringSunU, sunV=p.ringSunV;
    const float s0=au0*sunU+av0*sunV, s1=bu0*sunU+bv0*sunV;
    const float duS=bu0-au0, dvS=bv0-av0;
    bool fullLit=false, fullUmbra=false;
    if (!hasMid) {
        if (s0>=0.0f && s1>=0.0f) {
            fullLit=true;
        } else {
            const float f0=arSq-s0*s0, f1=brSq-s1*s1;
            if (f0>=1.075f && f1>=1.075f) {
                const float dsS=s1-s0;
                const float dF0=au0*duS+av0*dvS-s0*dsS;
                const float aF=duS*duS+dvS*dvS-dsS*dsS;
                fullLit=(dF0>=0.0f || dF0+aF<=0.0f || (f0-1.075f)*aF>=dF0*dF0);
            }
            fullUmbra=!fullLit && (s0<0.0f && s1<0.0f) && (f0<0.93f) && (f1<0.93f);
        }
    } else {
        const float sM=mu0*sunU+mv0*sunV;
        if (s0>=0.0f && sM>=0.0f && s1>=0.0f) {
            fullLit=true;
        } else {
            const float cS0=au0*sunV-av0*sunU, cSM=mu0*sunV-mv0*sunU, cS1=bu0*sunV-bv0*sunU;
            fullLit=(cS0>1.045f && cSM>1.045f && cS1>1.045f) ||
                    (cS0<-1.045f && cSM<-1.045f && cS1<-1.045f);
            if (!fullLit && s0<0.0f && sM<0.0f && s1<0.0f) {
                const float f0=arSq-s0*s0, fM=mrSq-sM*sM, f1=brSq-s1*s1;
                fullUmbra=(f0<0.93f) && (fM<0.93f) && (f1<0.93f);
            }
        }
    }
    const float invLen=(len==32) ? 0.03125f : ((len==16) ? 0.0625f : ((len==8) ? 0.125f : 0.25f));
    const float sScale=rc.invRingScaleQ16;
    const float idxF0=(arSq-rInSq)*sScale;
    int idxQ16=(idxF0<0.0f) ? (static_cast<int>(idxF0)-1) : static_cast<int>(idxF0);
    int dIdxQ16, ddIdxQ16;
    if (!hasMid) {
        const float du=duS*invLen, dv=dvS*invLen;
        const float dStepSq=du*du+dv*dv;
        dIdxQ16=static_cast<int>((2.0f*(au0*du+av0*dv)+dStepSq)*sScale);
        ddIdxQ16=static_cast<int>(2.0f*dStepSq*sScale);
    } else {
        // 3-point Lagrange quadratic fit P(t) through (0, r0Sq), (0.5, rMSq), (1, r1Sq) captures perspective r^2 curvature.
        const float c2=2.0f*(arSq-2.0f*mrSq+brSq);
        const float c1=-3.0f*arSq+4.0f*mrSq-brSq;
        const float dt2=invLen*invLen;
        dIdxQ16=static_cast<int>((c1*invLen+c2*dt2)*sScale);
        ddIdxQ16=static_cast<int>((2.0f*c2*dt2)*sScale);
    }
    if (fullLit || fullUmbra) {
        if (rc.rowConstPhase) {
            const auto* lut=fullUmbra ? rc.ringSlot->bakedUmbra.data() : rc.ringSlot->bakedLit.data();
            if constexpr (Native) drawRingQ16BakedNative(rc.row+bx,lut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16);
            else drawRingQ16BakedSwapped(rc.row+bx,lut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16);
            return;
        }
        const float rxM=sp.rxa+static_cast<float>(len-1)*(0.5f*pixelAngle);
        const float sdot=rxM*p.sun.x+rc.sunYz;
        const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(rxM*rxM+rc.qy)) : 0.90f;
        const std::uint32_t litConst=static_cast<std::uint32_t>(std::clamp(
            (0.05f+p.ringBaseLight*(fullUmbra ? 0.06f : 1.0f))*phase,0.04f,1.0f)*256.0f);
        dispatchRingQ16Const<Native>(rc,rc.row+bx,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,litConst);
        return;
    }
    drawRingSpanPenumbra<Native>(rc,sp,invLen,idxQ16,dIdxQ16,ddIdxQ16);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingSpanNative(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    drawRingSpanImpl<true>(rc,sp);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingSpanSwapped(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    drawRingSpanImpl<false>(rc,sp);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingSpan(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    if constexpr (Native) drawRingSpanNative(rc,sp);
    else drawRingSpanSwapped(rc,sp);
}

template<bool Native>
void renderRingImpl(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!p.ringVisible || !ringSlot || p.ringBox.bottom<=stripY0 || p.ringBox.top>=stripY1) return;
    const SpaceMaps::RingBlendEntry* blendLut=ringSlot->blend.data();
    const float planeD=p.planeD;
    if (std::abs(planeD)<1e-5f) return;
    const int y0=std::max(stripY0,p.ringBox.top), y1=std::min(stripY1,p.ringBox.bottom);
    const int x0=p.ringBox.left, x1=p.ringBox.right;
    if (y0>=y1 || x0>=x1) return;

    // Single-pass perspective ring renderer in ring-plane coordinates (u, v) = (pU, pV) * (absDR / w) - (cU, cV).
    // Conservative O(1) per-scanline bounds clip to w in (0, maxW) and r <= rOut and skip empty inner-hole /
    // behind-planet spans (for all qa); 32/16/8/4-px blocks evaluate per-pixel r^2 via Q16 2nd-order differencing
    // (affine or 3-point Lagrange quadratic) with pre-baked IRAM compositing and zero crest flattening.
    const Vec c=p.center, sun=p.sun, eqRight=p.eqRight, eqFwd=p.eqFwd;
    const Vec eqN=p.eqUp*(planeD>0.0f ? 1.0f : -1.0f);
    const float absD=std::abs(planeD), invR=p.inverseRadius;
    const float absDR=absD*invR, nearR=nearPlane*invR, maxW=absDR*(1.0f/nearR)*1.0001f;
    const float shell=p.shell, qa=c.x*c.x+shell;
    const float cU=p.ringCenterU, cV=p.ringCenterV;
    const float rInSq=p.rInRatioSq, rOutSq=p.rOutRatioSq, rOutSqQuadLimit=rOutSq*4.0f;
    const bool q16Safe=(rOutSqQuadLimit*p.invRingRatioSqScale<4096.0f);

    const float au=eqRight.x*absDR-cU*eqN.x, av=eqFwd.x*absDR-cV*eqN.x;
    const float aUV=au*au+av*av, aW=eqN.x*eqN.x;
    const float aOut=aUV-rOutSq*aW, aIn=aUV-rInSq*aW;
    const float invEqX=(std::abs(eqN.x)>1e-8f) ? (1.0f/eqN.x) : 0.0f;
    const float invAOut=(std::abs(aOut)>1e-8f) ? (1.0f/aOut) : 0.0f;
    const float invAIn=(aIn>1e-8f) ? (1.0f/aIn) : 0.0f;
    const float invQa=(std::abs(qa)>1e-6f) ? (1.0f/qa) : 0.0f;
    constexpr float kBlockSpan8=7.0f*pixelAngle;
    constexpr float kBlockSpan16=15.0f*pixelAngle;
    constexpr float kBlockSpan32=31.0f*pixelAngle;
    // Exact quadratic sagitta of h(rx) = aH*rx^2 + bH*rx + cH over L is 0.25*|aH|*L^2.
    constexpr float kSagFactor8=0.26f*kBlockSpan8*kBlockSpan8;
    constexpr float kSagFactor16=0.26f*kBlockSpan16*kBlockSpan16;
    constexpr float kSagFactor32=0.26f*kBlockSpan32*kBlockSpan32;
    const float aH=absD-c.x*eqN.x;
    const float invAH=(aH>1e-8f) ? (1.0f/aH) : 0.0f;
    const float sagHPos8=std::max(0.0f,aH)*kSagFactor8;
    const float sagHNeg8=std::max(0.0f,-aH)*kSagFactor8;
    const float sagHPos16=std::max(0.0f,aH)*kSagFactor16;
    const float sagHNeg16=std::max(0.0f,-aH)*kSagFactor16;
    const float sagHPos32=std::max(0.0f,aH)*kSagFactor32;
    const float sagHNeg32=std::max(0.0f,-aH)*kSagFactor32;

    RingRowCtx rc{};
    rc.p=&p;
    rc.ringSlot=ringSlot;
    rc.blendLut=blendLut;
    rc.eqN=eqN;
    rc.absD=absD;
    rc.absDR=absDR;
    rc.nearR=nearR;
    rc.invRingScaleQ16=p.invRingRatioSqScale*65536.0f;
    rc.q16Safe=q16Safe;

    auto evalEnd=[&](float we,float pUe,float pVe,float& ue,float& ve,float& rSqe) -> bool {
        if (we<=1e-6f || we>=maxW) return false;
        const float tR=absDR*fastRecipPos(we);
        if (tR<=nearR) return false;
        ue=pUe*tR-cU; ve=pVe*tR-cV; rSqe=ue*ue+ve*ve;
        return true;
    };

    for (int y=y0;y<y1;++y) {
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float wY=ry*eqN.y+eqN.z;

        // O(1) clip to forward ray-plane interval 1e-6 < w(x) < maxW.
        int rowX0=x0, rowX1=x1;
        if (invEqX==0.0f) {
            if (wY<=1e-6f || wY>=maxW) continue;
        } else {
            float rxLo=(1e-6f-wY)*invEqX, rxHi=(maxW-wY)*invEqX;
            if (rxLo>rxHi) std::swap(rxLo,rxHi);
            const float xLo=rxToPixelClamped(rxLo), xHi=rxToPixelClamped(rxHi);
            rowX0=std::clamp(fastFloorInt(xLo)-1,x0,x1);
            rowX1=std::clamp(fastCeilInt(xHi)+2,rowX0,x1);
            if (rowX0>=rowX1) continue;
        }

        const float pUY=ry*eqRight.y+eqRight.z, pVY=ry*eqFwd.y+eqFwd.z;
        int skipA0=0, skipA1=0, skipB0=0, skipB1=0;
        if (rowX1-rowX0>32) {
            // Conservative O(1) clip to outer ring circle r^2 <= rOutSq and strict inner-hole / hyperbola skips.
            const float bu=pUY*absDR-cU*wY, bv=pVY*absDR-cV*wY;
            const float bUV=au*bu+av*bv, cUV=bu*bu+bv*bv;
            const float bW=eqN.x*wY, cW=wY*wY;
            const float bOut=bUV-rOutSq*bW, cOut=cUV-rOutSq*cW;
            float rLo=0.0f, rHi=0.0f;
            if (aOut>1e-8f) {
                if (!solveQuadHalfB(aOut,invAOut,bOut,cOut,true,rLo,rHi)) continue;
                rowX0=std::max(rowX0,fastFloorInt(rxToPixelClamped(rLo))-2);
                rowX1=std::min(rowX1,fastCeilInt(rxToPixelClamped(rHi))+3);
                if (rowX0>=rowX1) continue;
            } else if (aOut<-1e-8f) {
                if (solveQuadHalfB(aOut,invAOut,bOut,cOut,false,rLo,rHi)) {
                    skipA0=std::clamp(fastCeilInt(rxToPixelClamped(rLo))+2,rowX0,rowX1);
                    skipA1=std::clamp(fastFloorInt(rxToPixelClamped(rHi))-2,skipA0,rowX1);
                }
            }
            if (aIn>1e-8f) {
                const float bIn=bUV-rInSq*bW, cIn=cUV-rInSq*cW;
                if (solveQuadHalfB(aIn,invAIn,bIn,cIn,false,rLo,rHi)) {
                    skipB0=std::clamp(fastCeilInt(rxToPixelClamped(rLo))+2,rowX0,rowX1);
                    skipB1=std::clamp(fastFloorInt(rxToPixelClamped(rHi))-2,skipB0,rowX1);
                }
            }
        }

        const float dY=ry*c.y+c.z, sunYz=ry*sun.y+sun.z;
        int atmX0=0, atmX1=0, atmIn0=0, atmIn1=0, occX0=0, occX1=0;
        if (p.visible && y>=p.box.top && y<p.box.bottom) {
            if (shell<-1e-6f && qa<-1e-6f) {
                float rLo=0.0f, rHi=0.0f;
                if (solveQuadHalfB(qa,invQa,c.x*dY,dY*dY+shell*qy,true,rLo,rHi)) {
                    if (0.5f*(rLo+rHi)*c.x+dY>0.0f) {
                        const float xL=rxToPixelClamped(rLo);
                        const float xR=rxToPixelClamped(rHi);
                        atmX0=std::clamp(fastFloorInt(xL)-1,p.box.left,p.box.right);
                        atmX1=std::clamp(fastCeilInt(xR)+2,atmX0,p.box.right);
                        atmIn0=std::max(std::max(rowX0,p.box.left),fastCeilInt(xL)+1);
                        atmIn1=std::min(std::min(rowX1,p.box.right),fastFloorInt(xR)-1);
                    }
                }
            } else if (shell<-1e-6f && qa>1e-6f) {
                float rLo=0.0f, rHi=0.0f;
                if (solveQuadHalfB(qa,invQa,c.x*dY,dY*dY+shell*qy,false,rLo,rHi)) {
                    if (c.x>0.0f) {
                        const float xEdge=rxToPixelClamped(rHi);
                        atmX0=std::clamp(fastFloorInt(xEdge)-1,p.box.left,p.box.right);
                        atmX1=p.box.right;
                        atmIn0=std::clamp(fastCeilInt(xEdge)+1,
                                          std::max(rowX0,p.box.left),std::min(rowX1,p.box.right));
                        atmIn1=std::min(rowX1,p.box.right);
                    } else {
                        const float xEdge=rxToPixelClamped(rLo);
                        atmX0=p.box.left;
                        atmX1=std::clamp(fastCeilInt(xEdge)+2,p.box.left,p.box.right);
                        atmIn0=std::max(rowX0,p.box.left);
                        atmIn1=std::clamp(fastFloorInt(xEdge)-1,
                                          atmIn0,std::min(rowX1,p.box.right));
                    }
                } else {
                    atmX0=p.box.left;
                    atmX1=p.box.right;
                }
            } else {
                atmX0=p.box.left;
                atmX1=p.box.right;
            }
            if (atmIn0<atmIn1) {
                const float rxA=(static_cast<float>(atmIn0)+0.5f-width*0.5f)*pixelAngle;
                const float rxB=(static_cast<float>(atmIn1-1)+0.5f-width*0.5f)*pixelAngle;
                if (rxA*c.x+dY>0.0f && rxB*c.x+dY>0.0f) {
                    const float bH=-(c.x*wY+dY*eqN.x), cH=absD*qy-dY*wY;
                    if ((aH*rxA+bH)*rxA+cH>1e-4f && (aH*rxB+bH)*rxB+cH>1e-4f) {
                        const float rxV=(invAH!=0.0f) ? (-0.5f*bH*invAH) : rxA;
                        if (invAH==0.0f || rxV<=rxA || rxV>=rxB || (0.5f*bH*rxV+cH)>1e-4f) {
                            occX0=atmIn0; occX1=atmIn1;
                        }
                    }
                } else {
                    atmIn0=atmIn1=0;
                }
            }
        }
        if (occX0<=rowX0 && occX1>=rowX1) continue;
        const bool rowHasAtm=(atmX0<atmX1);
        rc.row=dst+(y-yOffset)*width;
        rc.qy=qy;
        rc.wY=wY;
        rc.pUY=pUY;
        rc.pVY=pVY;
        rc.dY=dY;
        rc.sunYz=sunYz;
        rc.atmX0=atmX0;
        rc.atmX1=atmX1;
        rc.oddRow=y&1;
        const float rxMin=(static_cast<float>(rowX0)+0.5f-width*0.5f)*pixelAngle;
        const float rxMax=(static_cast<float>(rowX1-1)+0.5f-width*0.5f)*pixelAngle;
        rc.rowConstPhase=(rxMin*sun.x+sunYz<=0.0f && rxMax*sun.x+sunYz<=0.0f);

        if (rowX1-rowX0<=32) {
            shadeRingExact<Native>(rc,rowX0,rowX1,rowHasAtm);
            continue;
        }
        int x=rowX0;
        if (x&1) { shadeRingExact<Native>(rc,x,x+1,rowHasAtm); ++x; }

        auto drawSeg4=[&](int bx,float rxa,float wa,float au0,float av0,float arSq,
                          float wb,float bu0,float bv0,float brSq) {
            const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
            if (dw<=0.11f*minW) {
                drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,4,false});
            } else if (dw<=0.50f*minW) {
                const float rx2=rxa+2.0f*pixelAngle;
                float u2=0.0f, v2=0.0f, r2Sq=0.0f;
                if (evalEnd(rx2*eqN.x+wY,rx2*eqRight.x+pUY,rx2*eqFwd.x+pVY,u2,v2,r2Sq)) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,u2,v2,r2Sq,bx,4,true});
                } else {
                    shadeRingExact<Native>(rc,bx,bx+4,false);
                }
            } else {
                shadeRingExact<Native>(rc,bx,bx+4,false);
            }
        };

        auto drawSeg8=[&](int bx,float rxa,float wa,bool oka,float au0,float av0,float arSq,
                          float wb,bool okb,float bu0,float bv0,float brSq) {
            if (!oka && !okb) {
                if (!((wa<=1e-6f && wb<=1e-6f) || (wa>=maxW && wb>=maxW))) shadeRingExact<Native>(rc,bx,bx+8,rowHasAtm);
                return;
            }
            if (!(oka && okb)) {
                shadeRingExact<Native>(rc,bx,bx+8,rowHasAtm);
                return;
            }
            if (arSq<rInSq && brSq<rInSq) return;
            if (arSq>rOutSq && brSq>rOutSq) {
                const float du=bu0-au0, dv=bv0-av0, cr=au0*bv0-av0*bu0;
                if (au0*du+av0*dv>=0.0f || bu0*du+bv0*dv<=0.0f ||
                    (arSq<1e12f && brSq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) return;
            }
            if (rowHasAtm && bx+8>atmX0 && bx<atmX1) {
                const float rx7=rxa+kBlockSpan8;
                const float d0=rxa*c.x+dY, q0=rxa*rxa+qy, h0=absD*q0-d0*wa;
                const float w7=rx7*eqN.x+wY, d7=rx7*c.x+dY, q7=rx7*rx7+qy, h7=absD*q7-d7*w7;
                if (bx>=atmIn0 && bx+8<=atmIn1 && h0>sagHPos8 && h7>sagHPos8) return;
                if (!(h0<=-sagHNeg8 && h7<=-sagHNeg8)) {
                    shadeRingExact<Native>(rc,bx,bx+8,true);
                    return;
                }
            }
            const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
            if (dw<=0.10f*minW) {
                drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,8,false});
            } else {
                const float rxM=rxa+4.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                if (evalEnd(wM,pUM,pVM,uM,vM,rMSq)) {
                    if (dw<=0.50f*minW) {
                        drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,uM,vM,rMSq,bx,8,true});
                    } else {
                        drawSeg4(bx,rxa,wa,au0,av0,arSq,wM,uM,vM,rMSq);
                        drawSeg4(bx+4,rxM,wM,uM,vM,rMSq,wb,bu0,bv0,brSq);
                    }
                } else {
                    shadeRingExact<Native>(rc,bx,bx+8,false);
                }
            }
        };

        auto drawSeg16=[&](int bx,float rxa,float wa,bool oka,float au0,float av0,float arSq,
                           float wb,bool okb,float bu0,float bv0,float brSq) {
            if (!oka && !okb) {
                if (!((wa<=1e-6f && wb<=1e-6f) || (wa>=maxW && wb>=maxW))) shadeRingExact<Native>(rc,bx,bx+16,rowHasAtm);
                return;
            }
            if (oka && okb) {
                if (arSq<rInSq && brSq<rInSq) return;
                if (arSq>rOutSq && brSq>rOutSq) {
                    const float du=bu0-au0, dv=bv0-av0, cr=au0*bv0-av0*bu0;
                    if (au0*du+av0*dv>=0.0f || bu0*du+bv0*dv<=0.0f ||
                        (arSq<1e12f && brSq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) return;
                }
                bool split8=false;
                if (rowHasAtm && bx+16>atmX0 && bx<atmX1) {
                    const float rx15=rxa+kBlockSpan16;
                    const float d0=rxa*c.x+dY, q0=rxa*rxa+qy, h0=absD*q0-d0*wa;
                    const float w15=rx15*eqN.x+wY, d15=rx15*c.x+dY, q15=rx15*rx15+qy, h15=absD*q15-d15*w15;
                    if (bx>=atmIn0 && bx+16<=atmIn1 && h0>sagHPos16 && h15>sagHPos16) return;
                    if (!(h0<=-sagHNeg16 && h15<=-sagHNeg16)) split8=true;
                }
                const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
                if (!split8 && dw<=0.08f*minW) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,16,false});
                    return;
                }
                const float rxM=rxa+8.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                if (!split8 && okM && dw<=0.45f*minW) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,uM,vM,rMSq,bx,16,true});
                    return;
                }
                drawSeg8(bx,rxa,wa,oka,au0,av0,arSq,wM,okM,uM,vM,rMSq);
                drawSeg8(bx+8,rxM,wM,okM,uM,vM,rMSq,wb,okb,bu0,bv0,brSq);
                return;
            }
            const float rxM=rxa+8.0f*pixelAngle;
            const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
            float uM=0.0f, vM=0.0f, rMSq=0.0f;
            const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
            drawSeg8(bx,rxa,wa,oka,au0,av0,arSq,wM,okM,uM,vM,rMSq);
            drawSeg8(bx+8,rxM,wM,okM,uM,vM,rMSq,wb,okb,bu0,bv0,brSq);
        };

        float rx0=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
        float w0=rx0*eqN.x+wY, pU0=rx0*eqRight.x+pUY, pV0=rx0*eqFwd.x+pVY;
        float u0=0.0f, v0=0.0f, r0Sq=0.0f;
        bool ok0=false, have0=false;

        while (x+32<=rowX1) {
            int skipEnd=0;
            if (x>=occX0 && x+2<=occX1) skipEnd=std::max(skipEnd,occX1);
            if (x>=skipB0 && x+2<=skipB1) skipEnd=std::max(skipEnd,skipB1);
            if (x>=skipA0 && x+2<=skipA1) skipEnd=std::max(skipEnd,skipA1);
            const int alignedSkip=skipEnd&~1;
            if (alignedSkip>x) {
                x=std::min(alignedSkip,rowX1&~1);
                rx0=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
                w0=rx0*eqN.x+wY; pU0=rx0*eqRight.x+pUY; pV0=rx0*eqFwd.x+pVY;
                have0=false;
                continue;
            }
            const float rx1=(static_cast<float>(x+32)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);

            if (!ok0 && !ok1) {
                if (!((w0<=1e-6f && w1<=1e-6f) || (w0>=maxW && w1>=maxW))) shadeRingExact<Native>(rc,x,x+32,rowHasAtm);
            } else if (ok0 && ok1) {
                bool skipBlock=(r0Sq<rInSq && r1Sq<rInSq);
                if (!skipBlock && r0Sq>rOutSq && r1Sq>rOutSq) {
                    const float du=u1-u0, dv=v1-v0, cr=u0*v1-v0*u1;
                    if (u0*du+v0*dv>=0.0f || u1*du+v1*dv<=0.0f ||
                        (r0Sq<1e12f && r1Sq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) skipBlock=true;
                }
                if (!skipBlock) {
                    bool split16=false;
                    if (rowHasAtm && x+32>atmX0 && x<atmX1) {
                        const float rx31=rx0+kBlockSpan32;
                        const float d0=rx0*c.x+dY, q0=rx0*rx0+qy, h0=absD*q0-d0*w0;
                        const float w31=rx31*eqN.x+wY, d31=rx31*c.x+dY, q31=rx31*rx31+qy, h31=absD*q31-d31*w31;
                        if (x>=atmIn0 && x+32<=atmIn1 && h0>sagHPos32 && h31>sagHPos32) {
                            skipBlock=true;
                        } else if (!(h0<=-sagHNeg32 && h31<=-sagHNeg32)) {
                            split16=true;
                        }
                    }
                    if (!skipBlock) {
                        const float dw=std::abs(w1-w0), minW=std::min(w0,w1);
                        if (!split16 && dw<=0.05f*minW) {
                            drawRingSpan<Native>(rc,{rx0,u0,v0,r0Sq,u1,v1,r1Sq,0.0f,0.0f,0.0f,x,32,false});
                        } else {
                            const float rxM=rx0+16.0f*pixelAngle;
                            const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                            float uM=0.0f, vM=0.0f, rMSq=0.0f;
                            const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                            if (!split16 && okM && dw<=0.35f*minW) {
                                drawRingSpan<Native>(rc,{rx0,u0,v0,r0Sq,u1,v1,r1Sq,uM,vM,rMSq,x,32,true});
                            } else {
                                drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,wM,okM,uM,vM,rMSq);
                                drawSeg16(x+16,rxM,wM,okM,uM,vM,rMSq,w1,ok1,u1,v1,r1Sq);
                            }
                        }
                    }
                }
            } else {
                const float rxM=rx0+16.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,wM,okM,uM,vM,rMSq);
                drawSeg16(x+16,rxM,wM,okM,uM,vM,rMSq,w1,ok1,u1,v1,r1Sq);
            }
            x+=32;
            rx0=rx1; w0=w1; pU0=pU1; pV0=pV1; ok0=ok1; u0=u1; v0=v1; r0Sq=r1Sq;
        }
        if (x+16<=rowX1) {
            const float rx1=(static_cast<float>(x+16)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);
            drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,w1,ok1,u1,v1,r1Sq);
            x+=16;
            rx0=rx1; w0=w1; pU0=pU1; pV0=pV1; ok0=ok1; u0=u1; v0=v1; r0Sq=r1Sq;
        }
        if (x+8<=rowX1) {
            const float rx1=(static_cast<float>(x+8)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);
            drawSeg8(x,rx0,w0,ok0,u0,v0,r0Sq,w1,ok1,u1,v1,r1Sq);
            x+=8;
        }
        if (x<rowX1) shadeRingExact<Native>(rc,x,rowX1,rowHasAtm);
    }
}
} // namespace

void prepareRingLuts(SpaceMaps& maps, std::array<PlanetSetup, maxActiveWorlds>& planets, unsigned wc)
{
    prepareRingLutsImpl(maps, planets, wc);
}

void blendBackRingPixelNative(const PlanetSetup& p, const SpaceMaps::RingBlendEntry* blendLut,
                              Vec ray, float q, float w, int x, int y, std::uint16_t& pixelOut)
{
    blendBackRingPixelImpl<true>(p, blendLut, ray, q, w, x, y, pixelOut);
}

void blendBackRingPixelSwapped(const PlanetSetup& p, const SpaceMaps::RingBlendEntry* blendLut,
                               Vec ray, float q, float w, int x, int y, std::uint16_t& pixelOut)
{
    blendBackRingPixelImpl<false>(p, blendLut, ray, q, w, x, y, pixelOut);
}

void renderRingNative(const PlanetSetup& p, const SpaceMaps::RingLutSlot* slot,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderRingImpl<true>(p, slot, dst, stripY0, stripY1, yOffset);
}

void renderRingSwapped(const PlanetSetup& p, const SpaceMaps::RingLutSlot* slot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderRingImpl<false>(p, slot, dst, stripY0, stripY1, yOffset);
}

} // namespace far_daylight::space_detail
