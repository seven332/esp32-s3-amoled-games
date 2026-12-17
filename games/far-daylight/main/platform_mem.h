#pragma once

#include <cstddef>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_heap_caps.h"
#define FAR_DAYLIGHT_IRAM IRAM_ATTR
#define FAR_DAYLIGHT_DRAM DRAM_ATTR
#else
#include <cstdlib>
#define FAR_DAYLIGHT_IRAM
#define FAR_DAYLIGHT_DRAM
#endif

namespace far_daylight::scene {

inline void* allocInternal(std::size_t bytes)
{
#ifdef ESP_PLATFORM
    return heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#else
    return std::malloc(bytes);
#endif
}

inline void* allocPsram(std::size_t bytes)
{
#ifdef ESP_PLATFORM
    void* ptr = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!ptr) ptr = heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
    return ptr;
#else
    return std::malloc(bytes);
#endif
}

inline void* allocPsramStrict(std::size_t bytes)
{
#ifdef ESP_PLATFORM
    return heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return std::malloc(bytes);
#endif
}

inline void freeBuffer(void* ptr)
{
    if (!ptr) return;
#ifdef ESP_PLATFORM
    heap_caps_free(ptr);
#else
    std::free(ptr);
#endif
}

} // namespace far_daylight::scene
