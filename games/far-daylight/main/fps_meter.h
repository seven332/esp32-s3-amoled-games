#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace far_daylight {

class FpsMeter {
public:
    static constexpr std::int64_t defaultWindowUs = 500000;
    static constexpr unsigned maxTenths = 9999;

    explicit constexpr FpsMeter(std::int64_t windowUs = defaultWindowUs)
        : windowUs_(windowUs > 0 ? windowUs : defaultWindowUs) {}

    bool recordFrame(std::int64_t nowUs)
    {
        if (!anchored_) {
            windowStartUs_ = nowUs;
            frames_ = 0;
            anchored_ = true;
            return false;
        }
        if (nowUs < windowStartUs_) {
            windowStartUs_ = nowUs;
            frames_ = 0;
            return false;
        }
        ++frames_;
        const std::uint64_t elapsedUs =
            static_cast<std::uint64_t>(nowUs) - static_cast<std::uint64_t>(windowStartUs_);
        if (elapsedUs < static_cast<std::uint64_t>(windowUs_)) return false;

        const std::uint64_t scaled = static_cast<std::uint64_t>(frames_) * 10000000ULL;
        const std::uint64_t rounded = (scaled + elapsedUs / 2ULL) / elapsedUs;
        const unsigned nextTenths = rounded > maxTenths
            ? maxTenths
            : static_cast<unsigned>(rounded);

        windowStartUs_ = nowUs;
        frames_ = 0;

        if (hasSample_ && nextTenths == tenths_) return false;
        tenths_ = nextTenths;
        hasSample_ = true;
        return true;
    }

    bool hasSample() const { return hasSample_; }
    unsigned tenths() const { return tenths_; }

    int format(char* out, std::size_t size) const
    {
        return std::snprintf(out, size, "%u.%u FPS", tenths_ / 10U, tenths_ % 10U);
    }

private:
    std::int64_t windowUs_;
    std::int64_t windowStartUs_ = 0;
    std::uint32_t frames_ = 0;
    unsigned tenths_ = 0;
    bool anchored_ = false;
    bool hasSample_ = false;
};

} // namespace far_daylight
