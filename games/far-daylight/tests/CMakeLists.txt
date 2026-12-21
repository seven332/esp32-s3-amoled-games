cmake_minimum_required(VERSION 3.22)
project(far-daylight-host LANGUAGES CXX)
enable_testing()
find_package(Threads REQUIRED)

add_library(far-daylight-core STATIC
    ../main/benchmark_suite.cpp
    ../main/hud.cpp
    ../main/sector.cpp
    ../main/survey.cpp
    ../main/universe_save.cpp
    ../main/terrain.cpp
    ../main/view.cpp
    ../main/terrain_view.cpp
    ../main/space_view.cpp
    ../main/space_bake.cpp
    ../main/space_ring.cpp
    ../main/space_bodies.cpp
    ../main/space_comet.cpp
    ../main/space_belt.cpp
    ../main/community_view.cpp)
target_include_directories(far-daylight-core PUBLIC ../main ../../../components/waveshare-amoled)
target_compile_features(far-daylight-core PUBLIC cxx_std_17)
target_compile_options(far-daylight-core PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(far-daylight-core PUBLIC Threads::Threads)

add_executable(survey-test survey_test.cpp)
target_compile_features(survey-test PRIVATE cxx_std_17)
target_compile_options(survey-test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(survey-test PRIVATE far-daylight-core)
add_test(NAME survey-loop COMMAND survey-test)

add_executable(far-daylight-bench-capture bench_capture.cpp)
target_compile_features(far-daylight-bench-capture PRIVATE cxx_std_17)
target_compile_options(far-daylight-bench-capture PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(far-daylight-bench-capture PRIVATE far-daylight-core)

add_executable(layer2-isolation-test layer2_test.cpp)
target_include_directories(layer2-isolation-test PRIVATE ../main ../../../components/waveshare-amoled)
target_compile_features(layer2-isolation-test PRIVATE cxx_std_17)
target_compile_options(layer2-isolation-test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(layer2-isolation-test PRIVATE Threads::Threads)
add_test(NAME layer2-isolation COMMAND layer2-isolation-test)
