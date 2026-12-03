# haganav_core: pure game logic. No raylib here, so tests run without a window.
add_library(haganav_core STATIC
    core/camera_rig.cpp
    core/fixed_timestep.cpp
    core/headless.cpp
    core/options.cpp
    core/physics_world.cpp
    core/world.cpp
)
target_include_directories(haganav_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(haganav_core PUBLIC box2d)
haganav_set_warnings(haganav_core)

# haganav: the game. The raylib layer stays thin.
if(HAGANAV_BUILD_GAME)
    add_executable(haganav
        main.cpp
        game/window_app.cpp
    )
    target_link_libraries(haganav PRIVATE haganav_core raylib)
    haganav_set_warnings(haganav)
endif()
