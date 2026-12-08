idf_component_register(SRCS app.cpp game.cpp
    PRIV_REQUIRES waveshare-amoled esp_timer)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
