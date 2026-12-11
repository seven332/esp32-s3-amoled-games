#pragma once
#include "scene.h"

namespace far_daylight {
class View {
public:
    void draw(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth);

private:
    static constexpr int sectors = 48;
    struct GroundVertex { Vec position; float cover, grain; };
    using Ring = std::array<GroundVertex,sectors>;
    using LitRing = std::array<scene::LitVertex,sectors>;

    void drawTerrain(const Survey& game,const scene::Camera& cam,scene::Color fog,
                     std::uint16_t* pixels,std::uint16_t* depth);
    std::array<Ring,3> rings_;
    std::array<LitRing,2> lit_;
};
}
