# haganav_core: pure game logic. No raylib here, so tests run without a window.
add_library(haganav_core STATIC
    core/camera_rig.cpp
    core/fixed_timestep.cpp
    core/headless.cpp
    core/map/city_mesh.cpp
    core/map/city_map.cpp
    core/map/triangulate.cpp
    core/options.cpp
    core/physics_world.cpp
    core/world.cpp
)
target_include_directories(haganav_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(haganav_core PUBLIC box2d)
# PRIVATE: only city_map.cpp uses the JSON library. Users of haganav_core never see it.
target_link_libraries(haganav_core PRIVATE nlohmann_json::nlohmann_json)
haganav_set_warnings(haganav_core)

# haganav: the game. The raylib layer stays thin.
if(HAGANAV_BUILD_GAME)
    add_executable(haganav
        main.cpp
        game/city_renderer.cpp
        game/window_app.cpp
    )
    target_link_libraries(haganav PRIVATE haganav_core raylib)
    # Where to find data/rosh-haayin.json when no --map is given.
    target_compile_definitions(haganav PRIVATE HAGANAV_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
    haganav_set_warnings(haganav)
endif()
