idf_component_register(SRCS app.cpp controls.cpp
    PRIV_REQUIRES waveshare-amoled esp_timer esp_rom joltwallet__littlefs
    LDFRAGMENTS doom_memory.lf)
include(../engine.cmake)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_link_libraries(${COMPONENT_LIB} PRIVATE doom_engine)
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=M_SetConfigDir" "-Wl,--wrap=P_PlayerThink" "-Wl,--wrap=D_DoAdvanceDemo")

if(DOOM_ASSET_DIR)
    littlefs_create_partition_image(data "${DOOM_ASSET_DIR}" FLASH_IN_PROJECT)
endif()
