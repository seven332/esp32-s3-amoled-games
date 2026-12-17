idf_component_register(SRCS app.cpp hud.cpp runtime.cpp sector.cpp survey.cpp universe_save.cpp terrain.cpp view.cpp terrain_view.cpp space_view.cpp space_bake.cpp space_ring.cpp space_bodies.cpp community_view.cpp
    PRIV_REQUIRES waveshare-amoled esp_driver_spi esp_timer nvs_flash)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-math-errno -fno-trapping-math)
