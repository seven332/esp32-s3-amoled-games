#pragma once

#include <array>
#include <cstdint>

namespace moon_demo {

inline constexpr int viewportSize = 384;
inline constexpr int textureWidth = 512;
inline constexpr int textureHeight = 256;
inline constexpr unsigned loopDurationMs = 50000;

enum class Scene { earth, transit, moon, mars, jupiter };
enum class Texture { earthDay, earthNight, moon, mars, jupiter, count };

struct Shot {
    Scene scene;
    int diameter;
    int centerX;
    int longitude;
    int opacity;
    float starTravel;
    float streak;
};

Shot shotAt(std::uint64_t elapsedMs);
const char* sceneName(Scene scene);

using Textures = std::array<const std::uint16_t*, static_cast<unsigned>(Texture::count)>;

class Renderer {
public:
    explicit Renderer(Textures textures);
    Scene beginFrame(std::uint64_t elapsedMs);
    void drawBand(int firstRow, int rows, std::uint16_t* output) const;

private:
    static constexpr int sphereSize = 288;
    static constexpr int starCount = 320;

    struct SurfacePoint {
        std::uint16_t longitude;
        std::uint8_t latitude;
        std::uint8_t light;
        std::uint8_t night;
        std::uint8_t haze;
        std::uint8_t coverage;
    };

    struct Span {
        int first;
        int end;
    };

    struct Star {
        float x;
        float y;
        float depth;
        float brightness;
        std::uint16_t color;
    };

    struct ProjectedStar {
        int x;
        int y;
        int tailX;
        int tailY;
        std::uint16_t color;
    };

    void buildSphere();
    void drawStars(int firstRow, int rows, std::uint16_t* output) const;
    void drawPlanet(int firstRow, int rows, std::uint16_t* output) const;

    Textures textures_;
    std::array<Span, sphereSize> spans_;
    std::array<SurfacePoint, sphereSize * sphereSize> sphere_;
    std::array<Star, starCount> stars_;
    std::array<ProjectedStar, starCount> projectedStars_;
    Shot shot_{};
};

} // namespace moon_demo
