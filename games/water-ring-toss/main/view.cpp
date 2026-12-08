#include "view.h"

#include <algorithm>
#include <array>

#include "esp_timer.h"
#include "panel_window.h"
#include "pump_controls.h"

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

struct Firework {
    ScreenPoint center;
    float delay;
    std::uint16_t color;
};

constexpr std::array<Firework, 3> fireworks{{
    {{150, 154}, 0.0f, ringColors[1]},
    {{316, 154}, 0.23f, ringColors[4]},
    {{centerX, 124}, 0.49f, ringColors[2]},
}};
constexpr float burstDuration = 1.10f;
constexpr int sparkReach = 66;
constexpr int sparkFall = 24;

bool fireworksVisible(float seconds)
{
    return seconds >= 0 && seconds < fireworks.back().delay + burstDuration;
}

void drawFireworks(lgfx::LGFX_Sprite& canvas, float seconds)
{
    if (!fireworksVisible(seconds)) {
        return;
    }
    constexpr int sparkCount = 16;
    static const auto directions = [] {
        std::array<std::array<float, 2>, sparkCount> rays;
        for (int i = 0; i < sparkCount; ++i) {
            const float angle = SIMD_2_PI * i / sparkCount;
            rays[i] = {btCos(angle), btSin(angle)};
        }
        return rays;
    }();
    for (const auto& burst : fireworks) {
        const float progress = (seconds - burst.delay) / burstDuration;
        if (progress < 0 || progress >= 1) {
            continue;
        }
        const float brightness = 1.0f - 0.82f * progress;
        const auto color = rgb(static_cast<int>(((burst.color >> 11) & 31) * 8 * brightness),
                               static_cast<int>(((burst.color >> 5) & 63) * 4 * brightness),
                               static_cast<int>((burst.color & 31) * 8 * brightness));
        const float spread = sparkReach * progress * (2.0f - progress);
        const int y = burst.center.y + static_cast<int>(sparkFall * progress * progress);
        for (int i = 0; i < sparkCount; ++i) {
            const auto [dx, dy] = directions[i];
            const float reach = spread * (i % 2 == 0 ? 1.0f : 0.72f);
            const float tail = std::max(0.0f, reach - 10.0f * (1.0f - progress));
            const int tipX = burst.center.x + static_cast<int>(dx * reach);
            const int tipY = y + static_cast<int>(dy * reach);
            canvas.drawLine(burst.center.x + static_cast<int>(dx * tail), y + static_cast<int>(dy * tail),
                            tipX, tipY, color);
            canvas.fillCircle(tipX, tipY, progress < 0.5f ? 2 : 1, color);
        }
    }
}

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
        const auto nozzle = project({x, nozzleHeight, 0});
        const int lip = nozzle.x + (x < 0 ? 4 : -4);
        canvas.fillEllipse(lip, nozzle.y, 10, 5, faded);
        canvas.fillEllipse(lip, nozzle.y, 6, 3, ink);
    }
}

void drawJet(lgfx::LGFX_Sprite& canvas, const TankSnapshot& frame, float seconds)
{
    for (std::size_t side = 0; side < frame.jets.size(); ++side) {
        if (frame.jets[side] < 0.8f) {
            continue;
        }
        const float strength = btMin(1.0f, frame.jets[side] / jetPeak);
        for (int i = 0; i < 9; ++i) {
            const float phase = seconds * 1.6f + i * 0.2237f + side * 0.1f;
            const float height = nozzleHeight + (phase - static_cast<int>(phase)) * (2.0f + 5.5f * strength);
            const float spread = btSin(phase * 18.0f) * (0.12f + height * 0.055f);
            const auto p = project({jetAxis(side, height) + spread, height, spread});
            canvas.drawCircle(p.x, p.y, 1 + (i % 3), rgb(64, 157 + static_cast<int>(strength * 58), 164));
        }
    }
}

bool pumpPressed(const TankSnapshot& frame, std::size_t side)
{
    return !frame.won && frame.jets[side] > jetPeak * 0.60f;
}

void drawControls(lgfx::LGFX_Sprite& canvas, const TankSnapshot& frame)
{
    canvas.fillRect(94, 373, 278, 60, bezel);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ink);
    for (std::size_t side = 0; side < pumpCenters.size(); ++side) {
        const int x = pumpCenters[side];
        const bool pressed = pumpPressed(frame, side);
        canvas.fillRoundRect(x - pumpHalfWidth, pumpTop, 2 * pumpHalfWidth, pumpBottom - pumpTop,
                             22, rgb(128, 78, 38));
        canvas.fillRoundRect(x - pumpHalfWidth + 4, pumpCenterY - (pressed ? 15 : 21),
                             2 * pumpHalfWidth - 8, 39, 19, rgb(243, 147, 67));
        canvas.drawFastHLine(x - 28, pumpCenterY - (pressed ? 9 : 15), 56, rgb(255, 198, 123));
        canvas.drawString(frame.won ? "Replay" : (side == 0 ? "Left" : "Right"),
                          x, pumpCenterY + (pressed ? 4 : -2));
    }
    const char score[]{static_cast<char>('0' + frame.caught), '/', static_cast<char>('0' + ringCount), 0};
    canvas.drawString(score, centerX, pumpCenterY);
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
    drawJet(canvas, frame, seconds);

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
        for (std::size_t side = 0; side < frame.jets.size(); ++side) {
            if (frame.jets[side] >= 0.8f) {
                const int x = project({nozzlePositions[side], 0, 0}).x;
                const int peg = project({pegPositions[side], 0, 0}).x;
                include(std::min(x, peg) - 25, 90, std::max(x, peg) + 26, 344);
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
                         const TankSnapshot& frame, const TankSnapshot* previous, float seconds,
                         float celebrationSeconds, float previousCelebrationSeconds)
{
    const auto start = esp_timer_get_time();
    if (!previous) {
        drawHousing(canvas);
        drawTank(canvas, frame, seconds);
        drawFireworks(canvas, celebrationSeconds);
        drawControls(canvas, frame);
        const auto drawing = esp_timer_get_time() - start;
        canvas.pushSprite(0, 0);
        return drawing;
    }

    Bounds playfield;
    playfield.include(*previous);
    playfield.include(frame);
    // Include the previous sparks so they are erased on expiry or replay.
    if (fireworksVisible(celebrationSeconds) || fireworksVisible(previousCelebrationSeconds)) {
        constexpr int margin = sparkReach + 3;
        for (const auto& burst : fireworks) {
            playfield.include(burst.center.x - margin, burst.center.y - margin,
                              burst.center.x + margin, burst.center.y + margin + sparkFall);
        }
    }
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
    drawFireworks(canvas, celebrationSeconds);
    canvas.clearClipRect();
    constexpr Bounds controls{94, 373, 372, 433};
    const bool controlsChanged = previous->caught != frame.caught || previous->won != frame.won ||
                                 pumpPressed(*previous, 0) != pumpPressed(frame, 0) ||
                                 pumpPressed(*previous, 1) != pumpPressed(frame, 1);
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
