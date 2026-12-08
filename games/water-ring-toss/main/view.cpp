#include "view.h"

#include <algorithm>
#include <array>

#include "esp_timer.h"
#include "panel_window.h"

namespace water_ring {
namespace {

constexpr std::uint16_t rgb(int r, int g, int b)
{
    return ((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3);
}

constexpr std::array<std::uint16_t, ringCount> ringColors{
    rgb(255, 126, 113), rgb(255, 194, 93), rgb(123, 244, 194),
    rgb(118, 184, 255), rgb(218, 160, 255), rgb(246, 228, 128),
};
constexpr auto bezel = rgb(234, 213, 179);
constexpr auto ink = rgb(8, 22, 37);
constexpr auto light = rgb(223, 251, 241);
constexpr auto faded = rgb(119, 188, 183);
constexpr auto brass = rgb(244, 193, 126);
constexpr int drawSegments = 24;
constexpr int centerX = screenSize / 2;
constexpr int floorY = 332;
constexpr float xScale = 40;
constexpr float yScale = 30;
constexpr float depthScale = 5;
constexpr int glassLeft = 54;
constexpr int glassTop = 49;
constexpr int glassRight = 412;
constexpr int glassBottom = 362;
constexpr int pegTop = floorY - static_cast<int>(pegTip * yScale);
constexpr int pegWidth = 14;

struct ScreenPoint {
    int x;
    int y;
};

ScreenPoint project(const btVector3& point)
{
    return {centerX + static_cast<int>(point.x() * xScale),
            floorY + static_cast<int>(point.z() * depthScale - point.y() * yScale)};
}

float depth(const btVector3& point)
{
    return point.z() + point.y() * (depthScale / yScale);
}

struct Stroke {
    btVector3 from;
    btVector3 to;
    float depth;
    std::uint16_t color;
    std::uint8_t radius;
};

void drawStroke(lgfx::LGFX_Sprite& canvas, const Stroke& stroke)
{
    const auto a = project(stroke.from);
    const auto b = project(stroke.to);
    const int dx = b.x - a.x;
    const int dy = b.y - a.y;
    const float length = btSqrt(dx * dx + dy * dy);
    if (length > 0) {
        const int x = static_cast<int>(-dy * stroke.radius / length);
        const int y = static_cast<int>(dx * stroke.radius / length);
        canvas.fillTriangle(a.x + x, a.y + y, a.x - x, a.y - y, b.x + x, b.y + y, stroke.color);
        canvas.fillTriangle(a.x - x, a.y - y, b.x - x, b.y - y, b.x + x, b.y + y, stroke.color);
    }
    canvas.fillCircle(b.x, b.y, stroke.radius - 1, stroke.color);
    canvas.drawLine(a.x - 1, a.y - 2, b.x - 1, b.y - 2, light);
}

void drawHousing(lgfx::LGFX_Sprite& canvas)
{
    canvas.fillScreen(ink);
    canvas.fillRoundRect(28, 28, 410, 418, 40, rgb(84, 70, 57));
    canvas.fillRoundRect(28, 20, 410, 417, 40, bezel);
    canvas.drawRoundRect(30, 22, 406, 413, 38, rgb(255, 239, 209));
    canvas.fillRoundRect(45, 39, 376, 332, 33, rgb(104, 95, 83));
}

void drawTankBackground(lgfx::LGFX_Sprite& canvas)
{
    // Repaint the entire changed glass area, including pixels vacated by moving parts.
    canvas.fillRect(glassLeft, glassTop, glassRight - glassLeft, glassBottom - glassTop,
                    rgb(7, 43, 82));
    for (int y = glassTop + 12; y < glassBottom; y += 12) {
        const int shade = (y - glassTop) / 12;
        canvas.fillRect(glassLeft, y, glassRight - glassLeft, std::min(12, glassBottom - y),
                        rgb(12 - shade / 4, 76 - shade, 118 - shade));
    }
    canvas.drawRect(glassLeft, glassTop, glassRight - glassLeft, glassBottom - glassTop,
                    rgb(53, 119, 160));
    canvas.drawFastHLine(glassLeft + 1, glassTop + 12, glassRight - glassLeft - 2, rgb(125, 199, 217));
    canvas.drawFastVLine(glassLeft + 7, glassTop + 22, 230, rgb(37, 104, 146));
    canvas.drawFastVLine(glassRight - 8, glassTop + 22, 230, rgb(20, 70, 111));
    canvas.fillEllipse(centerX, floorY + 14, 146, 12, rgb(10, 49, 81));
    for (const float pegX : pegPositions) {
        canvas.fillEllipse(project({pegX, 0, 0}).x, floorY + 4, 15, 5, brass);
    }
    for (const float x : nozzlePositions) {
        const auto nozzle = project({x, 0, 0});
        canvas.fillEllipse(nozzle.x, nozzle.y, 11, 5, faded);
        canvas.fillEllipse(nozzle.x, nozzle.y - 1, 7, 3, ink);
    }
}

void drawJet(lgfx::LGFX_Sprite& canvas, float jet, float seconds)
{
    if (jet < 0.8f) {
        return;
    }
    const float strength = btMin(1.0f, jet / jetPeak);
    for (const float nozzle : nozzlePositions) {
        for (int i = 0; i < 9; ++i) {
            const float phase = seconds * 1.6f + i * 0.2237f + (nozzle + 1.0f) * 0.1f;
            const float height = (phase - static_cast<int>(phase)) * (2.0f + 5.5f * strength);
            const float spread = btSin(phase * 18.0f) * (0.12f + height * 0.055f);
            const auto p = project({nozzle + spread, height, spread});
            canvas.drawCircle(p.x, p.y, 1 + (i % 3), rgb(64, 157 + static_cast<int>(strength * 58), 164));
        }
    }
}

bool pumpPressed(const TankSnapshot& frame)
{
    return !frame.won && frame.jet > jetPeak * 0.60f;
}

void drawControls(lgfx::LGFX_Sprite& canvas, const TankSnapshot& frame)
{
    constexpr int pumpY = 401;
    const bool pressed = pumpPressed(frame);
    canvas.fillRect(122, 373, 248, 60, bezel);
    canvas.fillRoundRect(centerX - 54, pumpY - 22, 108, 47, 22, rgb(128, 78, 38));
    canvas.fillRoundRect(centerX - 50, pumpY - (pressed ? 15 : 21), 100, 39, 19, rgb(243, 147, 67));
    canvas.drawFastHLine(centerX - 28, pumpY - (pressed ? 9 : 15), 56, rgb(255, 198, 123));

    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ink);
    canvas.drawString(frame.won ? "Replay" : "Pump", centerX, pumpY + (pressed ? 4 : -2));
    const char score[]{static_cast<char>('0' + frame.caught), '/', static_cast<char>('0' + ringCount), 0};
    canvas.drawString(score, 335, pumpY);
}

void drawPeg(lgfx::LGFX_Sprite& canvas, int x)
{
    canvas.fillRoundRect(x - pegWidth / 2, pegTop - 2, pegWidth, floorY - pegTop + 6,
                         pegWidth / 2, brass);
    canvas.drawFastVLine(x - 2, pegTop + 3, floorY - pegTop - 2, light);
}

void drawTank(lgfx::LGFX_Sprite& canvas, const TankSnapshot& frame, float seconds)
{
    drawTankBackground(canvas);
    drawJet(canvas, frame.jet, seconds);

    static const auto rim = [] {
        std::array<btVector3, drawSegments> points;
        for (int i = 0; i < drawSegments; ++i) {
            const auto angle = SIMD_2_PI * i / drawSegments;
            points[i] = {rimRadius * btCos(angle), 0, rimRadius * btSin(angle)};
        }
        return points;
    }();
    // A plane can cut the convex rim at two points. Split those segments so
    // the pieces on opposite sides of the peg can be drawn in separate layers.
    static std::array<Stroke, ringCount * (drawSegments + 2)> strokes;
    std::size_t index = 0;
    for (std::size_t i = 0; i < frame.rings.size(); ++i) {
        const auto& pose = frame.rings[i];
        auto previous = pose * rim.back();
        const auto append = [&](const btVector3& a, const btVector3& b) {
            strokes[index++] = {a, b, depth((a + b) / 2), ringColors[i], 5};
        };
        for (const auto& local : rim) {
            const auto current = pose * local;
            if ((previous.z() < 0 && current.z() > 0) || (previous.z() > 0 && current.z() < 0)) {
                const auto crossing = previous.lerp(current, previous.z() / (previous.z() - current.z()));
                append(previous, crossing);
                append(crossing, current);
            } else {
                append(previous, current);
            }
            previous = current;
        }
    }
    const auto end = strokes.begin() + index;
    std::sort(strokes.begin(), end, [](const Stroke& a, const Stroke& b) {
        return a.depth < b.depth;
    });
    for (auto stroke = strokes.begin(); stroke != end; ++stroke) {
        if (stroke->from.z() + stroke->to.z() < 0) {
            drawStroke(canvas, *stroke);
        }
    }
    for (const float pegX : pegPositions) {
        drawPeg(canvas, project({pegX, 0, 0}).x);
    }
    for (auto stroke = strokes.begin(); stroke != end; ++stroke) {
        if (stroke->from.z() + stroke->to.z() >= 0) {
            drawStroke(canvas, *stroke);
        }
    }
}

struct Bounds {
    int left = screenSize, top = screenSize, right = 0, bottom = 0;

    void include(int x0, int y0, int x1, int y1)
    {
        left = std::min(left, x0);
        top = std::min(top, y0);
        right = std::max(right, x1);
        bottom = std::max(bottom, y1);
    }

    void include(const TankSnapshot& frame)
    {
        for (const auto& ring : frame.rings) {
            const auto p = project(ring.getOrigin());
            include(p.x - 34, p.y - 28, p.x + 35, p.y + 29);
        }
        if (frame.jet >= 0.8f) {
            for (const float nozzle : nozzlePositions) {
                const int x = project({nozzle, 0, 0}).x;
                include(x - 31, 100, x + 31, 344);
            }
        }
    }

    void clip(lgfx::LGFXBase& target) const
    {
        target.setClipRect(left, top, right - left, bottom - top);
    }

    void flush(lgfx::LGFX_Device& display, lgfx::LGFX_Sprite& canvas) const
    {
        clip(display);
        canvas.pushSprite(0, 0);
        display.clearClipRect();
    }
};

}

std::int64_t presentTank(lgfx::LGFX_Device& display, lgfx::LGFX_Sprite& canvas,
                         const TankSnapshot& frame, const TankSnapshot* previous, float seconds)
{
    const auto start = esp_timer_get_time();
    if (!previous) {
        drawHousing(canvas);
        drawTank(canvas, frame, seconds);
        drawControls(canvas, frame);
        const auto drawing = esp_timer_get_time() - start;
        canvas.pushSprite(0, 0);
        return drawing;
    }

    Bounds playfield;
    playfield.include(*previous);
    playfield.include(frame);
    for (const float pegX : pegPositions) {
        const int x = project({pegX, 0, 0}).x;
        const Bounds peg{x - pegWidth / 2, pegTop - 2, x + pegWidth / 2, floorY + 4};
        if (playfield.left < peg.right && playfield.right > peg.left &&
            playfield.top < peg.bottom && playfield.bottom > peg.top) {
            playfield.include(peg.left, peg.top, peg.right, peg.bottom);
        }
    }
    playfield.left = firstPanelColumn(std::max(playfield.left, glassLeft));
    playfield.right = afterLastPanelColumn(std::min(playfield.right, glassRight));
    playfield.top = std::max(playfield.top, glassTop);
    playfield.bottom = std::min(playfield.bottom, glassBottom);
    playfield.clip(canvas);
    drawTank(canvas, frame, seconds);
    canvas.clearClipRect();
    constexpr Bounds controls{122, 373, 370, 433};
    const bool controlsChanged = previous->caught != frame.caught || previous->won != frame.won ||
                                 pumpPressed(*previous) != pumpPressed(frame);
    if (controlsChanged) {
        drawControls(canvas, frame);
    }
    const auto drawing = esp_timer_get_time() - start;
    playfield.flush(display, canvas);
    if (controlsChanged) {
        controls.flush(display, canvas);
    }
    return drawing;
}

}
