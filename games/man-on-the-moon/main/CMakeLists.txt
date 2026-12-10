idf_component_register(SRCS app.cpp scene.cpp
    PRIV_REQUIRES waveshare-amoled esp_timer esp_system heap)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)

idf_build_get_property(python PYTHON)
set(source_maps "${homevox_SOURCE_DIR}/firmware/main/assets")
set(prepare "${CMAKE_CURRENT_LIST_DIR}/../prepare_textures.py")
set(map_dir "${CMAKE_CURRENT_BINARY_DIR}/maps")
set(maps earth_day.jpg earth_night.jpg moon.jpg mars.jpg jupiter.jpg)
list(TRANSFORM maps PREPEND "${map_dir}/")
add_custom_command(OUTPUT ${maps}
    COMMAND "${python}" "${prepare}" "${source_maps}" "${map_dir}"
    DEPENDS "${prepare}" "${CMAKE_CURRENT_LIST_DIR}/../requirements-assets.txt"
        "${source_maps}/earth/aarde_dag.jpg"
        "${source_maps}/earth/aarde_nacht.jpg"
        "${source_maps}/moon/maan.jpg"
        "${source_maps}/planets/mars.jpg"
        "${source_maps}/planets/jupiter.jpg"
    VERBATIM)
foreach(map IN LISTS maps)
    target_add_binary_data(${COMPONENT_LIB} "${map}" BINARY)
endforeach()
