cmake_minimum_required(VERSION 3.22)
include(upstream.cmake)
set(JET_CONFIG_INCLUDE_DIR "${matter_examples_SOURCE_DIR}/esp32-matter/main/firmware")
set(EXTRA_COMPONENT_DIRS
    "${matter_jet_SOURCE_DIR}"
    "${CMAKE_CURRENT_LIST_DIR}/../../components/waveshare-amoled")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(matter)
