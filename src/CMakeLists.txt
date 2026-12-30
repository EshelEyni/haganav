# haganav_core: pure game logic. No raylib here, so tests run without a window.
add_library(haganav_core STATIC
    core/art/box_mesh.cpp
    core/art/canopy_textures.cpp
    core/art/car_mesh.cpp
    core/art/image.cpp
    core/art/patch_mesh.cpp
    core/art/person_mesh.cpp
    core/art/phone_mesh.cpp
    core/art/pickup_mesh.cpp
    core/art/shot_mesh.cpp
    core/art/surface_textures.cpp
    core/camera_rig.cpp
    core/car_figures.cpp
    core/car.cpp
    core/cars.cpp
    core/collision_map.cpp
    core/color_grade.cpp
    core/combat/armor.cpp
    core/combat/cash.cpp
    core/combat/cash_spot.cpp
    core/combat/clinic.cpp
    core/combat/fallen.cpp
    core/combat/health.cpp
    core/combat/weapon.cpp
    core/combat/weapon_spots.cpp
    core/drawn_height.cpp
    core/fixed_timestep.cpp
    core/frame_stats.cpp
    core/headless.cpp
    core/input.cpp
    core/hud/clinic_notice.cpp
    core/hud/minimap.cpp
    core/hud/status_panel.cpp
    core/hud/title_lines.cpp
    core/map/building_shape.cpp
    core/map/city_mesh.cpp
    core/map/city_map.cpp
    core/map/city_props.cpp
    core/map/parked_cars.cpp
    core/map/plants.cpp
    core/map/prop_geometry.cpp
    core/map/rooftop_props.cpp
    core/map/stop_word.cpp
    core/map/street_details.cpp
    core/map/street_index.cpp
    core/map/street_labels.cpp
    core/map/sun_shadow.cpp
    core/map/triangulate.cpp
    core/map/wall_colors.cpp
    core/map/walls_and_lamps.cpp
    core/options.cpp
    core/people/car_awareness.cpp
    core/people/pedestrian_figures.cpp
    core/people/pedestrians_in_view.cpp
    core/people/pedestrians.cpp
    core/people/walk_network.cpp
    core/people/walker.cpp
    core/physics_world.cpp
    core/file_io.cpp
    core/player.cpp
    core/player_figure.cpp
    core/police/around_cars.cpp
    core/police/chase_driver.cpp
    core/police/chase_way.cpp
    core/police/crime.cpp
    core/police/officer.cpp
    core/police/officers.cpp
    core/police/police_cars.cpp
    core/police/sight.cpp
    core/police/street_net.cpp
    core/police/trail.cpp
    core/police/wanted.cpp
    core/seek_route.cpp
    core/spawn.cpp
    core/spawn_ring.cpp
    core/text/bidi.cpp
    core/text/label_font.cpp
    core/traffic/agent.cpp
    core/traffic/detour.cpp
    core/traffic/driver.cpp
    core/traffic/gap.cpp
    core/traffic/junctions.cpp
    core/traffic/lanes.cpp
    core/traffic/path.cpp
    core/traffic/road_cover.cpp
    core/traffic/routes.cpp
    core/traffic/traffic.cpp
    core/walk_cycle.cpp
    core/warmup.cpp
    core/world.cpp
    core/world_combat.cpp
    core/world_police.cpp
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
        game/grade_pass.cpp
        game/hud.cpp
        game/shadow_mask.cpp
        game/street_names.cpp
        game/triangle_drawing.cpp
        game/window_app.cpp
    )
    target_link_libraries(haganav PRIVATE haganav_core raylib)
    # Where to find data/rosh-haayin.json when no --map is given.
    # Where to find data/ and assets/ when the game runs from another folder.
    # The u8 prefix makes each path a UTF-8 (char8_t) string. On Windows,
    # std::filesystem::path reads a plain char string in the system code
    # page instead, which garbles a folder name such as C:/Users/<Hebrew name>.
    target_compile_definitions(haganav PRIVATE
        HAGANAV_DATA_DIR=u8"${PROJECT_SOURCE_DIR}/data"
        HAGANAV_ASSETS_DIR=u8"${PROJECT_SOURCE_DIR}/assets")
    haganav_set_warnings(haganav)
endif()
