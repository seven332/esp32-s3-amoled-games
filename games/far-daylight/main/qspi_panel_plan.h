#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace far_daylight::runtime::qspi {

// Keep every DMA transaction strictly within the 32 KiB ESP32-S3 SPI DMA descriptor budget.
inline constexpr std::size_t maxSingleTransferBytes = 32768u;
// Match ESP32-S3 64-byte cache/DMA alignment so spi_master never allocates temporary TX buffers.
inline constexpr std::size_t dmaAlignmentBytes = 64u;
// Preserve headroom for display/touch task stacks, SPI DMA descriptors, and EspHub OTA Wi-Fi/TLS.
inline constexpr std::size_t minInternalReserveBytes = 28672u;
// Candidate strip heights (rows) for a 384-wide viewport: 24 / 15 / 12 / 6 KiB per bounce slot.
inline constexpr std::array<int, 4> candidateTierRows{32, 20, 16, 8};

struct BounceTier {
    int rows = 0;
    std::size_t bytes = 0;

    constexpr bool valid() const { return rows > 0 && bytes > 0; }
};

struct BounceTierList {
    std::array<BounceTier, candidateTierRows.size()> items{};
    std::size_t count = 0;

    constexpr bool empty() const { return count == 0; }
};

// Collect qualifying internal-DMA ping-pong bounce-buffer tiers in descending size order.
// Callers walk the list so heap fragmentation on a larger tier steps down cleanly instead of
// falling straight back to synchronous polling.
inline BounceTierList collectBounceTiers(int viewportWidth, int viewportHeight,
                                         std::size_t freeDmaInternal, std::size_t largestFreeDmaBlock,
                                         std::size_t reserveBytes = minInternalReserveBytes,
                                         std::size_t minRequiredRowBytes = 0u)
{
    BounceTierList out{};
    if (viewportWidth <= 0 || viewportHeight <= 0 || (viewportWidth & 1) != 0) {
        return out;
    }
    const auto widthU = static_cast<std::size_t>(viewportWidth);
    if (widthU > std::numeric_limits<std::size_t>::max() / sizeof(std::uint16_t)) {
        return out;
    }
    const std::size_t rowBytes = widthU * sizeof(std::uint16_t);
    if (rowBytes == 0u || rowBytes > maxSingleTransferBytes) {
        return out;
    }

    int lastRows = 0;
    for (int candidate : candidateTierRows) {
        const int rows = std::min(candidate, viewportHeight);
        if (rows <= 0 || rows == lastRows) {
            continue;
        }
        if (static_cast<std::size_t>(rows) > maxSingleTransferBytes / rowBytes) {
            continue;
        }
        const std::size_t bytes = static_cast<std::size_t>(rows) * rowBytes;
        if (bytes < minRequiredRowBytes || (bytes & 3u) != 0u || bytes > maxSingleTransferBytes) {
            continue;
        }
        if (largestFreeDmaBlock < bytes) {
            continue;
        }
        const std::size_t pairBytes = bytes * 2u;
        if (reserveBytes > std::numeric_limits<std::size_t>::max() - pairBytes) {
            continue;
        }
        if (freeDmaInternal < pairBytes + reserveBytes) {
            continue;
        }
        out.items[out.count++] = BounceTier{rows, bytes};
        lastRows = rows;
    }
    return out;
}

// CO5300 1-bit SPI command framing matching Panel_AMOLED::setWindow() and start_qspi().
struct WindowCommands {
    std::array<std::uint8_t, 8> caset{};
    std::array<std::uint8_t, 8> raset{};
    static constexpr std::array<std::uint8_t, 4> ramwr{0x32u, 0x00u, 0x2Cu, 0x00u};
};

// Build CO5300 CASET (0x2A) and RASET (0x2B) command packets for an even-aligned rectangle.
inline bool buildWindowCommands(int x, int y, int width, int height, int offsetX, int offsetY,
                                WindowCommands& out)
{
    if (x < 0 || y < 0 || width <= 0 || height <= 0 || offsetX < 0 || offsetY < 0) {
        return false;
    }
    const std::int64_t xs = static_cast<std::int64_t>(x) + static_cast<std::int64_t>(offsetX);
    const std::int64_t xe = xs + static_cast<std::int64_t>(width) - 1;
    const std::int64_t ys = static_cast<std::int64_t>(y) + static_cast<std::int64_t>(offsetY);
    const std::int64_t ye = ys + static_cast<std::int64_t>(height) - 1;
    // CO5300 requires column start and width to be divisible by 2.
    if ((xs & 1) != 0 || (width & 1) != 0) {
        return false;
    }
    if (xs < 0 || xe > 0xFFFF || ys < 0 || ye > 0xFFFF) {
        return false;
    }
    out.caset = {
        0x02u,
        0x00u,
        0x2Au,
        0x00u,
        static_cast<std::uint8_t>((xs >> 8) & 0xFF),
        static_cast<std::uint8_t>(xs & 0xFF),
        static_cast<std::uint8_t>((xe >> 8) & 0xFF),
        static_cast<std::uint8_t>(xe & 0xFF),
    };
    out.raset = {
        0x02u,
        0x00u,
        0x2Bu,
        0x00u,
        static_cast<std::uint8_t>((ys >> 8) & 0xFF),
        static_cast<std::uint8_t>(ys & 0xFF),
        static_cast<std::uint8_t>((ye >> 8) & 0xFF),
        static_cast<std::uint8_t>(ye & 0xFF),
    };
    return true;
}

struct Strip {
    int rowStart = 0;
    int rowCount = 0;
    std::size_t byteOffset = 0;
    std::size_t byteLength = 0;
    int slot = 0;
};

// Partition a contiguous RGB565 rectangle into <= bounceBytes strips alternating ping-pong slots.
class StripPlanner {
public:
    StripPlanner(int width, int height, std::size_t bounceBytes)
    {
        if (width <= 0 || height <= 0 || (width & 1) != 0) {
            return;
        }
        const auto widthU = static_cast<std::size_t>(width);
        if (widthU > std::numeric_limits<std::size_t>::max() / sizeof(std::uint16_t)) {
            return;
        }
        const std::size_t rowBytes = widthU * sizeof(std::uint16_t);
        const std::size_t cappedBounce = std::min(bounceBytes, maxSingleTransferBytes);
        if (rowBytes == 0u || cappedBounce < rowBytes) {
            return;
        }
        const std::size_t maxRows = cappedBounce / rowBytes;
        const int rowsPerStrip = static_cast<int>(std::min<std::size_t>(static_cast<std::size_t>(height), maxRows));
        if (rowsPerStrip <= 0) {
            return;
        }
        height_ = height;
        rowBytes_ = rowBytes;
        rowsPerStrip_ = rowsPerStrip;
        stripCount_ = 1 + (height - 1) / rowsPerStrip;
    }

    bool valid() const { return stripCount_ > 0; }
    int stripCount() const { return stripCount_; }
    int rowsPerStrip() const { return rowsPerStrip_; }
    std::size_t totalBytes() const { return static_cast<std::size_t>(height_) * rowBytes_; }

    Strip strip(int index) const
    {
        if (!valid() || index < 0 || index >= stripCount_) {
            return {};
        }
        const int rowStart = index * rowsPerStrip_;
        const int rowCount = std::min(rowsPerStrip_, height_ - rowStart);
        const std::size_t byteOffset = static_cast<std::size_t>(rowStart) * rowBytes_;
        const std::size_t byteLength = static_cast<std::size_t>(rowCount) * rowBytes_;
        return Strip{rowStart, rowCount, byteOffset, byteLength, index & 1};
    }

private:
    int height_ = 0;
    std::size_t rowBytes_ = 0;
    int rowsPerStrip_ = 0;
    int stripCount_ = 0;
};

} // namespace far_daylight::runtime::qspi
