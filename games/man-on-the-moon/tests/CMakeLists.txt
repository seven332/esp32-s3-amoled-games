cmake_minimum_required(VERSION 3.22)
project(man-on-the-moon-tests LANGUAGES CXX)

add_executable(scene-test scene_test.cpp ../main/scene.cpp)
target_include_directories(scene-test PRIVATE ../main)
target_compile_features(scene-test PRIVATE cxx_std_17)
target_compile_options(scene-test PRIVATE -Wall -Wextra -Werror -UNDEBUG)

enable_testing()
add_test(NAME man-on-the-moon-scene COMMAND scene-test)
