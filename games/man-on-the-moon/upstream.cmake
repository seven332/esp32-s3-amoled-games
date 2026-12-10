include(FetchContent)

FetchContent_Declare(homevox
    URL https://codeload.github.com/HomeVox/man-on-the-moon/tar.gz/f91f62aa343823501bd9c557b6713635a82a321e
    URL_HASH SHA256=dc7b126fa2108eb0cea125412eb12c6b61d0b941ff48057b448966f9d01ba1ae
    DOWNLOAD_EXTRACT_TIMESTAMP FALSE
    SOURCE_SUBDIR unused)
FetchContent_MakeAvailable(homevox)

file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/licenses")
configure_file("${CMAKE_CURRENT_LIST_DIR}/LICENSE.homevox"
    "${CMAKE_BINARY_DIR}/licenses/homevox.txt" COPYONLY)
configure_file("${homevox_SOURCE_DIR}/firmware/LICENSE"
    "${CMAKE_BINARY_DIR}/licenses/m5stack.txt" COPYONLY)
