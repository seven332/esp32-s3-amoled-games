#pragma once
#include "space_view.h"

namespace far_daylight {
void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     std::uint16_t* pixels, std::uint16_t* depth);

class View {
public:
    explicit View(SpaceMaps& space) : space_(space) {}
    void draw(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth);

private:
    static constexpr int sectors = 48;
    struct GroundVertex { Vec position; float cover, grain; };
    using Ring = std::array<GroundVertex,sectors>;
    using LitRing = std::array<scene::LitVertex,sectors>;

    void drawTerrain(const Survey& game,const scene::Camera& cam,scene::Color fog,
                     std::uint16_t* pixels,std::uint16_t* depth);
    SpaceMaps& space_;
    std::array<Ring,3> rings_;
    std::array<LitRing,2> lit_;
};
}
