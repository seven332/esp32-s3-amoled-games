idf_component_register(SRCS app.cpp survey.cpp view.cpp
    PRIV_REQUIRES waveshare-amoled esp_timer nvs_flash)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
