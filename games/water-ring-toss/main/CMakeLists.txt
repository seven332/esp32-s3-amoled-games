idf_component_register(SRCS app.cpp tank.cpp view.cpp
    PRIV_REQUIRES waveshare-amoled esp_timer)

include(../bullet.cmake)
target_link_libraries(${COMPONENT_LIB} PRIVATE BulletDynamics BulletCollision LinearMath)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
