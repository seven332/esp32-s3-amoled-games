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
constexpr auto border = rgb(55, 141, 147);
constexpr auto ink = rgb(7, 36, 52);
constexpr auto light = rgb(223, 251, 241);
constexpr auto faded = rgb(119, 188, 183);
constexpr auto brass = rgb(244, 193, 126);
constexpr int drawSegments = 24;
constexpr int pegSegments = 24;

struct ScreenPoint {
    int x;
    int y;
};

ScreenPoint project(const btVector3& point)
{
    return {233 + static_cast<int>(point.x() * 36), 360 + static_cast<int>(point.z() * 8 - point.y() * 34)};
}

float depth(const btVector3& point)
{
    return point.z() + point.y() * (8.0f / 34);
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

void drawBackground(lgfx::LGFX_Sprite& canvas)
{
    canvas.fillScreen(ink);
    for (int row = 0; row < 32; ++row) {
        canvas.fillRect(73, 61 + row * 10, 320, 10, rgb(15 - row / 3, 93 - row, 111 - row));
    }
    for (int i = 0; i < 4; ++i) {
        canvas.drawFastHLine(74, 117 + 59 * i, 318, rgb(26, 96, 108));
    }
    canvas.drawRoundRect(72, 60, 322, 323, 14, border);
    canvas.drawFastHLine(90, 72, 286, rgb(74, 155, 153));
    canvas.fillEllipse(233, 365, 134, 12, rgb(12, 54, 68));

    const auto nozzle = project({nozzleX, 0, 0});
    canvas.fillEllipse(nozzle.x, nozzle.y, 14, 6, faded);
    canvas.fillEllipse(nozzle.x, nozzle.y - 1, 9, 4, ink);
}

void drawJet(lgfx::LGFX_Sprite& canvas, float jet, float seconds)
{
    if (jet < 0.8f) {
        return;
    }
    const float strength = btMin(1.0f, jet / jetPeak);
    for (int i = 0; i < 17; ++i) {
        const float phase = seconds * 1.6f + i * 0.2237f;
        const float height = (phase - static_cast<int>(phase)) * (2.0f + 5.5f * strength);
        const float spread = btSin(phase * 18.0f) * (0.12f + height * 0.055f);
        const auto p = project({jetAxis(height) + spread, height, spread});
        canvas.drawCircle(p.x, p.y, 1 + (i % 3), rgb(64, 157 + static_cast<int>(strength * 58), 164));
    }
}

void drawCaption(lgfx::LGFX_Sprite& canvas, int caught, bool won)
{
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(light);
    canvas.drawString("Water Rings", 233, 38);

    for (int i = 0; i < ringCount; ++i) {
        const int x = 163 + i * 28;
        canvas.drawCircle(x, 399, 6, faded);
        if (i < caught) {
            canvas.fillCircle(x, 399, 4, light);
        }
    }
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(faded);
    canvas.drawString(won ? "All rings on. Tap to replay" : "Tap to pump", 233, 425);
}

void drawTank(lgfx::LGFX_Sprite& canvas, const TankSnapshot& frame, float seconds)
{
    drawBackground(canvas);
    drawJet(canvas, frame.jet, seconds);

    static const auto rim = [] {
        std::array<btVector3, drawSegments> points;
        for (int i = 0; i < drawSegments; ++i) {
            const auto angle = SIMD_2_PI * i / drawSegments;
            points[i] = {rimRadius * btCos(angle), 0, rimRadius * btSin(angle)};
        }
        return points;
    }();
    // Sorting short strokes lets each ring pass visibly around the peg.
    static std::array<Stroke, ringCount * drawSegments + pegSegments> strokes;
    std::size_t index = 0;
    for (std::size_t i = 0; i < frame.rings.size(); ++i) {
        const auto& pose = frame.rings[i];
        auto previous = pose * rim.back();
        for (const auto& local : rim) {
            const auto current = pose * local;
            strokes[index++] = {previous, current, depth((previous + current) / 2), ringColors[i], 5};
            previous = current;
        }
    }
    for (int i = 0; i < pegSegments; ++i) {
        const btVector3 a(0, pegTip * i / pegSegments, 0);
        const btVector3 b(0, pegTip * (i + 1) / pegSegments, 0);
        strokes[index++] = {a, b, depth((a + b) / 2), brass, 6};
    }
    std::sort(strokes.begin(), strokes.end(), [](const Stroke& a, const Stroke& b) {
        return a.depth < b.depth;
    });
    for (const auto& stroke : strokes) {
        drawStroke(canvas, stroke);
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
            include(p.x - 43, p.y - 43, p.x + 44, p.y + 44);
        }
        if (frame.jet >= 0.8f) {
            include(116, 95, 310, 371);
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
        drawTank(canvas, frame, seconds);
        drawCaption(canvas, frame.caught, frame.won);
        const auto drawing = esp_timer_get_time() - start;
        canvas.pushSprite(0, 0);
        return drawing;
    }

    Bounds playfield;
    playfield.include(*previous);
    playfield.include(frame);
    playfield.left = firstPanelColumn(playfield.left);
    playfield.right = afterLastPanelColumn(playfield.right);
    playfield.top = std::max(playfield.top, 53);
    playfield.bottom = std::min(playfield.bottom, 392);
    playfield.clip(canvas);
    drawTank(canvas, frame, seconds);
    canvas.clearClipRect();
    constexpr Bounds caption{132, 392, 334, 437};
    const bool captionChanged = previous->caught != frame.caught || previous->won != frame.won;
    if (captionChanged) {
        caption.clip(canvas);
        canvas.fillScreen(ink);
        drawCaption(canvas, frame.caught, frame.won);
        canvas.clearClipRect();
    }
    const auto drawing = esp_timer_get_time() - start;
    playfield.flush(display, canvas);
    if (captionChanged) {
        caption.flush(display, canvas);
    }
    return drawing;
}

}
