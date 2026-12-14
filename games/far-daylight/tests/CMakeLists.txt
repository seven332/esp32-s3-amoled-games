cmake_minimum_required(VERSION 3.22)
project(far-daylight-host LANGUAGES CXX)
enable_testing()
add_executable(survey-test survey_test.cpp ../main/survey.cpp ../main/terrain.cpp
    ../main/view.cpp ../main/terrain_view.cpp ../main/space_view.cpp ../main/community_view.cpp)
target_include_directories(survey-test PRIVATE ../main ../../../components/waveshare-amoled)
target_compile_features(survey-test PRIVATE cxx_std_17)
target_compile_options(survey-test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME survey-loop COMMAND survey-test)
