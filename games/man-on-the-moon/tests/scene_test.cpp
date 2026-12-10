#include "scene.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <memory>
#include <vector>

using namespace moon_demo;

namespace {

void checkTimeline()
{
    constexpr std::array<unsigned, 6> starts{0, 12000, 18000, 26000, 37000, loopDurationMs};
    constexpr std::array<Scene, 5> scenes{Scene::earth, Scene::transit, Scene::moon, Scene::mars, Scene::jupiter};
    for (unsigned i = 0; i < scenes.size(); ++i) {
        const auto start = shotAt(starts[i]);
        const auto middle = shotAt((starts[i] + starts[i + 1]) / 2);
        const auto end = shotAt(starts[i + 1] - 1);
        assert(start.scene == scenes[i] && end.scene == scenes[i]);
        assert(start.opacity == 0 && middle.opacity == 32 && end.opacity == 0);
        assert(shotAt(1000000ull * loopDurationMs + starts[i]).scene == start.scene);
        if (start.scene == Scene::transit) {
            assert(start.diameter == 0 && middle.streak > 0.9f);
        } else {
            assert(start.diameter > 0 && end.diameter > start.diameter);
            assert(end.centerX + end.diameter / 2 < viewportSize);
        }
    }
    assert(shotAt(loopDurationMs).scene == Scene::earth);
    assert(shotAt(loopDurationMs).starTravel == 0.0f);
    assert(shotAt(loopDurationMs - 1).starTravel > 0.99f);
    assert(shotAt(4500).longitude < 200);
    assert(shotAt(7000).longitude > 16000);
}

void checkImages()
{
    constexpr std::array<std::uint16_t, static_cast<unsigned>(Texture::count)> colors{
        0xf800, 0x07e0, 0x001f, 0xffe0, 0xf81f,
    };
    std::array<std::vector<std::uint16_t>, colors.size()> maps;
    Textures textures{};
    for (unsigned i = 0; i < maps.size(); ++i) {
        maps[i].assign(textureWidth * textureHeight, colors[i]);
        textures[i] = maps[i].data();
    }
    auto renderer = std::make_unique<Renderer>(textures);
    std::vector<std::uint16_t> image(viewportSize * viewportSize);
    std::vector<std::uint16_t> bands(image.size());
    std::vector<std::uint16_t> repeat(image.size());
    for (unsigned time : {0u, 4500u, 6000u, 7000u, 15000u, 22000u, 31000u, 42000u, 49999u}) {
        renderer->beginFrame(time);
        renderer->drawBand(0, viewportSize, image.data());
        for (int row = 0; row < viewportSize; row += 16) {
            renderer->drawBand(row, 16, bands.data() + row * viewportSize);
        }
        assert(image == bands);
        renderer->beginFrame(time + loopDurationMs);
        renderer->drawBand(0, viewportSize, repeat.data());
        assert(image == repeat);
        assert(std::any_of(image.begin(), image.end(), [](auto pixel) { return pixel != 0; }));

        if (time == 6000) {
            const auto shot = shotAt(time);
            const auto* equator = image.data() + (viewportSize / 2) * viewportSize;
            const auto day = equator[shot.centerX - shot.diameter / 4];
            const auto night = equator[shot.centerX + shot.diameter / 3];
            assert((day >> 11) > 20 && ((day >> 5) & 63) < 8);
            assert(night == colors[1]);
        }
    }

    // The center of each fully visible planet must be shaded from its own map.
    for (unsigned time : {22000u, 31000u, 42000u}) {
        renderer->beginFrame(time);
        renderer->drawBand(viewportSize / 2, 1, image.data());
        const auto center = image[shotAt(time).centerX];
        assert(center != 0);
        if (time == 22000) {
            assert((center & 0xffe0) == 0);
        } else if (time == 31000) {
            assert((center & 0x001f) == 0 && (center & 0x07e0) != 0);
        } else {
            assert((center & 0x07e0) == 0 && (center & 0xf800) != 0);
        }
    }

    // Give the two sides of Jupiter's texture seam distinct colors. As the
    // seam rotates into the lit part of the globe, both must contribute.
    auto& jupiter = maps[static_cast<unsigned>(Texture::jupiter)];
    std::fill(jupiter.begin(), jupiter.end(), 0);
    for (int row = 0; row < textureHeight; ++row) {
        jupiter[row * textureWidth] = 0x07e0;
        jupiter[row * textureWidth + textureWidth - 1] = 0xf800;
    }
    bool crossedSeam = false;
    for (unsigned time = 46750; time < 48250; time += 17) {
        renderer->beginFrame(time);
        renderer->drawBand(viewportSize / 2, 1, image.data());
        crossedSeam |= std::any_of(image.begin(), image.begin() + viewportSize, [](auto pixel) {
            return (pixel >> 11) >= 5 && ((pixel >> 5) & 63) >= 10 && (pixel & 31) == 0;
        });
    }
    assert(crossedSeam);
}

} // namespace

int main()
{
    checkTimeline();
    checkImages();
}
