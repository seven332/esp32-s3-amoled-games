idf_component_register(SRCS app.cpp
    PRIV_REQUIRES Jet waveshare-amoled esp_timer esp_system heap)
target_include_directories(${COMPONENT_LIB} SYSTEM PRIVATE
    "${matter_examples_SOURCE_DIR}/esp32-matter/main"
    "${matter_examples_SOURCE_DIR}/components/esp32_jet"
    "${JET_CONFIG_INCLUDE_DIR}")
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-math-errno)
idf_component_get_property(jet_lib Jet COMPONENT_LIB)
target_compile_options(${jet_lib} PRIVATE -fno-math-errno)
