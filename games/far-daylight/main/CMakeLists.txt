option(FAR_DAYLIGHT_BENCHMARK "Build autonomous benchmark firmware instead of interactive gameplay" OFF)

set(FAR_DAYLIGHT_SRCS
    app.cpp
    hud.cpp
    runtime.cpp
    sector.cpp
    survey.cpp
    universe_save.cpp
    terrain.cpp
    view.cpp
    terrain_view.cpp
    space_view.cpp
    space_bake.cpp
    space_ring.cpp
    space_bodies.cpp
    space_comet.cpp
    space_belt.cpp
    community_view.cpp
)
if(FAR_DAYLIGHT_BENCHMARK)
    list(APPEND FAR_DAYLIGHT_SRCS benchmark_suite.cpp)
endif()

idf_component_register(SRCS ${FAR_DAYLIGHT_SRCS}
    PRIV_REQUIRES waveshare-amoled esp_driver_spi esp_timer nvs_flash)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-math-errno -fno-trapping-math)
if(FAR_DAYLIGHT_BENCHMARK)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FAR_DAYLIGHT_BENCHMARK=1)
endif()
