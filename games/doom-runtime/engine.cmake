include(FetchContent)

FetchContent_Declare(doomgeneric
    URL https://codeload.github.com/ozkl/doomgeneric/tar.gz/e257a09527062bfb986b6e5e0780839b6cbd5b71
    URL_HASH SHA256=26f8f60daa6c6e4d3c01e5eac9fb700d592dede803d13ac848154ff356b2a2e7
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(doomgeneric)

# The upstream desktop Makefile's engine sources, with our seekable WAD reader.
set(engine_sources
    dummy am_map doomdef doomstat dstrings d_event d_items d_iwad d_loop d_main
    d_mode d_net f_finale f_wipe g_game hu_lib hu_stuff info i_cdmus i_endoom
    i_joystick i_scale i_sound i_system i_timer memio m_argv m_bbox m_cheat
    m_config m_controls m_fixed m_menu m_misc m_random p_ceilng p_doors p_enemy
    p_floor p_inter p_lights p_map p_maputl p_mobj p_plats p_pspr p_saveg p_setup
    p_sight p_spec p_switch p_telept p_tick p_user r_bsp r_data r_draw r_main
    r_plane r_segs r_sky r_things sha1 sounds statdump st_lib st_stuff s_sound
    tables v_video wi_stuff w_checksum w_file w_main w_wad z_zone i_input i_video
    doomgeneric)
list(TRANSFORM engine_sources PREPEND "${doomgeneric_SOURCE_DIR}/doomgeneric/")
list(TRANSFORM engine_sources APPEND ".c")
add_library(doom_engine STATIC ${engine_sources}
    "${CMAKE_CURRENT_LIST_DIR}/main/aim_assist.c"
    "${CMAKE_CURRENT_LIST_DIR}/main/attract_demos.c"
    "${CMAKE_CURRENT_LIST_DIR}/main/wad_store.c")
target_include_directories(doom_engine SYSTEM PUBLIC "${doomgeneric_SOURCE_DIR}/doomgeneric")
target_include_directories(doom_engine PUBLIC "${CMAKE_CURRENT_LIST_DIR}/main")
target_compile_definitions(doom_engine PUBLIC DOOMGENERIC_RESX=320 DOOMGENERIC_RESY=200)
target_compile_definitions(doom_engine PRIVATE NORMALUNIX LINUX _DEFAULT_SOURCE)
target_compile_options(doom_engine PRIVATE -O2 -fwrapv -fno-strict-aliasing)
if(ESP_PLATFORM)
    # Some upstream menu callbacks overwrite their unused selection argument.
    set_source_files_properties("${doomgeneric_SOURCE_DIR}/doomgeneric/m_menu.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-error=unused-but-set-parameter")
    # Level and intermission names are eight-character lump names.
    set_source_files_properties(
        "${doomgeneric_SOURCE_DIR}/doomgeneric/p_setup.c"
        "${doomgeneric_SOURCE_DIR}/doomgeneric/wi_stuff.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-error=format-truncation")
    # The sorter replaces its local sentinel links before returning.
    set_source_files_properties("${doomgeneric_SOURCE_DIR}/doomgeneric/r_things.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-error=dangling-pointer")
    set_source_files_properties(
        "${doomgeneric_SOURCE_DIR}/doomgeneric/statdump.c"
        "${doomgeneric_SOURCE_DIR}/doomgeneric/i_input.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-error=unused-const-variable")
    # The legacy framebuffer logs assume uint32_t is int on their host.
    set_source_files_properties("${doomgeneric_SOURCE_DIR}/doomgeneric/i_video.c"
        PROPERTIES COMPILE_OPTIONS "-Wno-error=unused-const-variable;-Wno-error=format")
    target_link_libraries(doom_engine PRIVATE idf::esp_rom idf::esp_hw_support)
    if(DOOM_DEMO_WAD)
        configure_file("${DOOM_DEMO_WAD}" "${CMAKE_CURRENT_BINARY_DIR}/attract.wad" COPYONLY)
        target_add_binary_data(doom_engine "${CMAKE_CURRENT_BINARY_DIR}/attract.wad" BINARY)
        target_compile_definitions(doom_engine PRIVATE DOOM_EMBED_DEMOS)
    endif()
else()
    find_package(ZLIB REQUIRED)
    target_link_libraries(doom_engine PUBLIC ZLIB::ZLIB m)
    target_link_options(doom_engine INTERFACE "-Wl,--wrap=P_PlayerThink" "-Wl,--wrap=D_DoAdvanceDemo")
endif()
