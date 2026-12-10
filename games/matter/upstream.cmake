include(FetchContent)

# Keep Jet in sync with the examples repository's gitlink at the pinned revision.
FetchContent_Declare(matter_examples
    URL https://codeload.github.com/CubeCoders/JetExamples/tar.gz/d132ff6998a2c109b93d09d46aa5ecbbce42585c
    URL_HASH SHA256=994b675ce547327c82bafdef6a88ab0834761a230dd1fa0b768b67165d76273d
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR unused)
FetchContent_Declare(matter_jet
    URL https://codeload.github.com/CubeCoders/Jet/tar.gz/601143f95a1dfaa2ef9f5e700b462538e9aa7dcb
    URL_HASH SHA256=8115e1b4737a26d36b45287523808243e7f0a7708937473da8ceb0726a16a4dd
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_DIR "${CMAKE_BINARY_DIR}/_deps/Jet"
    SOURCE_SUBDIR unused)
FetchContent_MakeAvailable(matter_examples matter_jet)

file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/licenses")
configure_file("${matter_examples_SOURCE_DIR}/LICENSE"
    "${CMAKE_BINARY_DIR}/licenses/jet-examples.txt" COPYONLY)
configure_file("${matter_jet_SOURCE_DIR}/LICENSE"
    "${CMAKE_BINARY_DIR}/licenses/jet.txt" COPYONLY)
