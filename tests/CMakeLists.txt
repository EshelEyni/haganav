add_executable(haganav_tests
    test_main.cpp
    test_art_image.cpp
    test_bidi.cpp
    test_building_shape.cpp
    test_camera_rig.cpp
    test_canopy_textures.cpp
    test_car.cpp
    test_car_awareness.cpp
    test_car_figures.cpp
    test_car_mesh.cpp
    test_car_wall_hits.cpp
    test_cars.cpp
    test_cash.cpp
    test_city_map.cpp
    test_city_mesh.cpp
    test_city_props.cpp
    test_collision_map.cpp
    test_color_grade.cpp
    test_drawn_height.cpp
    test_file_io.cpp
    test_fixed_timestep.cpp
    test_frame_stats.cpp
    test_headless.cpp
    test_health.cpp
    test_input.cpp
    test_label_font.cpp
    test_lanes.cpp
    test_minimap.cpp
    test_options.cpp
    test_parked_cars.cpp
    test_pedestrian_figures.cpp
    test_pedestrians.cpp
    test_pedestrians_in_view.cpp
    test_person_mesh.cpp
    test_physics_world.cpp
    test_plants.cpp
    test_player.cpp
    test_player_figure.cpp
    test_road_cover.cpp
    test_rooftop_props.cpp
    test_seek_route.cpp
    test_spawn.cpp
    test_spawn_ring.cpp
    test_stop_word.cpp
    test_street_details.cpp
    test_street_index.cpp
    test_street_labels.cpp
    test_sun_shadow.cpp
    test_surface_textures.cpp
    test_title_lines.cpp
    test_traffic.cpp
    test_traffic_agent.cpp
    test_traffic_bridges.cpp
    test_traffic_detour.cpp
    test_traffic_driver.cpp
    test_traffic_gap.cpp
    test_traffic_junctions.cpp
    test_traffic_path.cpp
    test_traffic_routes.cpp
    test_triangulate.cpp
    test_walk_cycle.cpp
    test_walk_network.cpp
    test_walker.cpp
    test_walls_and_lamps.cpp
    test_weapon.cpp
    test_world.cpp
    test_world_combat.cpp
)
target_link_libraries(haganav_tests PRIVATE haganav_core doctest::doctest)
haganav_set_warnings(haganav_tests)

add_test(NAME haganav_tests COMMAND haganav_tests)

# Tests read sample files (such as data/sample_map.json) from this folder.
# u8: a UTF-8 path, so a folder with non-ASCII letters works (see src/CMakeLists.txt).
target_compile_definitions(haganav_tests PRIVATE
    HAGANAV_TEST_DATA_DIR=u8"${CMAKE_CURRENT_SOURCE_DIR}/data")

# The city's headless script, run twice through the game program. Both runs
# must end the same. The asan preset builds no game, so it has no such test.
# It is labeled "slow": a debug build takes about 15 s to load the city twice.
# The debug test preset skips it. CI's release preset runs it (about 1 s).
# Run it in debug with: ctest --test-dir build/debug -L slow
if(TARGET haganav)
    add_test(NAME headless_city_determinism
        COMMAND "${CMAKE_COMMAND}"
            "-DHAGANAV_EXE=$<TARGET_FILE:haganav>"
            "-DHAGANAV_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/headless_determinism.cmake")
    set_tests_properties(headless_city_determinism PROPERTIES LABELS slow)
endif()
