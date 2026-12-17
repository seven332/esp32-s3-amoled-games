#pragma once

#include "board.h"
#include "driver/spi_master.h"
#include "parallel_executor.h"
#include "runtime_stats.h"
#include "touch_drag.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <atomic>
#include <cstdint>

namespace far_daylight::runtime {

struct HudLines {
    char top[40]{};
    char bottom[92]{};
};

struct DisplayConfig {
    int left = 0;
    int top = 0;
    int viewportWidth = 0;
    int viewportHeight = 0;
    int hudY = 0;
    int hudHeight = 34;
    int fpsLeft = 0;
    int fpsTop = 0;
    int fpsWidth = 98;
    int fpsHeight = 18;
    std::int64_t hudBottomIntervalUs = defaultHudBottomIntervalUs;
    std::uint32_t clockHz = 40000000;
    std::uint32_t taskStackBytes = 4096;
    UBaseType_t taskPriority = 3;
    BaseType_t taskCore = 0;
};

// Layer 1 ESP32-S3 display presenter: owns CO5300 panel, double PSRAM framebuffers, and HUD/FPS sprites.
class DisplayPresenter {
public:
    DisplayPresenter() = default;
    DisplayPresenter(const DisplayPresenter&) = delete;
    DisplayPresenter& operator=(const DisplayPresenter&) = delete;

    bool start(const DisplayConfig& config);
    std::uint16_t* acquireFrame(std::uint32_t* outWaitUs = nullptr);
    void submitFrame(std::uint16_t* pixels, const HudLines& hud);
    PresentStats takePresentStats();
    TaskHandle_t taskHandle() const { return task_; }

private:
    struct Frame {
        std::uint16_t* pixels = nullptr;
        HudLines hud{};
    };

    static void taskEntry(void* opaque);
    bool configurePresentBackend();
    void releaseAsyncSpi();
    bool presentRectAsync(int x, int y, int width, int height, const std::uint16_t* pixels);

    DisplayConfig config_{};
    lgfx::Bus_SPI bus_{};
    lgfx::Panel_CO5300 panel_{};
    lgfx::LGFX_Device display_{};
    spi_host_device_t spiHost_ = SPI2_HOST;
    spi_device_handle_t spiDev_ = nullptr;
    gpio_num_t csPin_ = GPIO_NUM_NC;
    int panelOffsetX_ = 0;
    int panelOffsetY_ = 0;
    std::uint8_t* bounce_[2]{};
    std::size_t bounceBytes_ = 0;
    int bounceRows_ = 0;
    bool spiBusOwned_ = false;
    bool asyncSpi_ = false;
    QueueHandle_t available_ = nullptr;
    QueueHandle_t ready_ = nullptr;
    TaskHandle_t task_ = nullptr;
    portMUX_TYPE statsMux_{};
    PresentStats stats_{};
};

// Layer 1 dual-core work-stealing scheduler pinned to Core 0 below display and touch tasks.
class DualCoreScheduler {
public:
    static constexpr std::int64_t idleYieldIntervalUs = 500000;
    static constexpr std::uint32_t stackBytes = 6144;
    static constexpr UBaseType_t taskPriority = 1;
    static constexpr BaseType_t taskCore = 0;

    DualCoreScheduler() = default;
    DualCoreScheduler(const DualCoreScheduler&) = delete;
    DualCoreScheduler& operator=(const DualCoreScheduler&) = delete;

    bool start();
    scene::ParallelExecutor executor();
    TaskHandle_t taskHandle() const { return task_; }

private:
    static void run(void* ctx, int count, scene::ParallelExecutor::TaskFn fn, void* job);
    static void entry(void* opaque);

    TaskHandle_t task_ = nullptr;
    SemaphoreHandle_t done_ = nullptr;
    std::atomic<int> next_{0};
    int count_ = 0;
    scene::ParallelExecutor::TaskFn fn_ = nullptr;
    void* job_ = nullptr;
};

// Layer 1 game-agnostic CST9217 touch polling service maintaining gesture origin at 12 ms (~83 Hz) cadence.
class TouchService {
public:
    static constexpr std::uint32_t stackBytes = 3072;
    static constexpr UBaseType_t taskPriority = 5;
    static constexpr BaseType_t taskCore = 0;
    static constexpr std::uint32_t pollPeriodMs = 12;

    TouchService() = default;
    TouchService(const TouchService&) = delete;
    TouchService& operator=(const TouchService&) = delete;

    bool start(int viewLeft, int viewTop, int viewRight, int viewBottom);
    bool peek(TouchDragSample& out) const;
    TaskHandle_t taskHandle() const { return task_; }

private:
    static void taskEntry(void* opaque);

    i2c_master_dev_handle_t bus_ = nullptr;
    QueueHandle_t samples_ = nullptr;
    TaskHandle_t task_ = nullptr;
    int viewLeft_ = 0;
    int viewTop_ = 0;
    int viewRight_ = 0;
    int viewBottom_ = 0;
};

MemorySnapshot sampleMemorySnapshot(TaskHandle_t mainTask, TaskHandle_t renderTask,
                                    TaskHandle_t displayTask, TaskHandle_t touchTask);

void yieldCoreIfDue(std::int64_t& lastYieldUs, std::int64_t intervalUs = 500000);

} // namespace far_daylight::runtime
