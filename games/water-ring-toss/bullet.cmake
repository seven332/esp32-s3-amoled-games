include(FetchContent)

# Bullet 3.25. Use only the three single-precision CPU libraries.
FetchContent_Declare(bullet
    URL https://codeload.github.com/bulletphysics/bullet3/tar.gz/2c204c49e56ed15ec5fcfa71d199ab6d6570b3f5
    URL_HASH SHA256=f7c486f10b9f645d0577249d02855e076e8368babaa3d31ced6095e7162baee9
    # Populate the sources without building Bullet's top-level targets.
    SOURCE_SUBDIR water-ring-unused
)
FetchContent_MakeAvailable(bullet)
set(BULLET_PHYSICS_SOURCE_DIR "${bullet_SOURCE_DIR}")
set(BULLET_VERSION 3.25)
set(BUILD_SHARED_LIBS OFF)
set(INSTALL_LIBS OFF)
foreach(lib LinearMath BulletCollision BulletDynamics)
    add_subdirectory("${bullet_SOURCE_DIR}/src/${lib}" "${bullet_BINARY_DIR}/${lib}")
    target_compile_options(${lib} PRIVATE -O2 -ffunction-sections -fdata-sections)
    if(ESP_PLATFORM)
        # GCC 14 diagnoses old Bullet code in unused subsystems.
        target_compile_options(${lib} PRIVATE -Wno-error=maybe-uninitialized -Wno-error=uninitialized -Wno-error=reorder)
    endif()
endforeach()
target_include_directories(BulletDynamics SYSTEM INTERFACE "${bullet_SOURCE_DIR}/src")
