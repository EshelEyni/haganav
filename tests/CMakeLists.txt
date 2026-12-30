add_executable(haganav_tests
    test_main.cpp
    test_armor.cpp
    test_around_cars.cpp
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
    test_cash_spot.cpp
    test_chase_driver.cpp
    test_chase_way.cpp
    test_city_map.cpp
    test_city_mesh.cpp
    test_city_props.cpp
    test_clinic.cpp
    test_clinic_notice.cpp
    test_collision_map.cpp
    test_color_grade.cpp
    test_crime.cpp
    test_drawn_height.cpp
    test_fallen.cpp
    test_file_io.cpp
    test_fixed_timestep.cpp
    test_frame_stats.cpp
    test_headless.cpp
    test_health.cpp
    test_input.cpp
    test_label_font.cpp
    test_lanes.cpp
    test_minimap.cpp
    test_officer.cpp
    test_officers.cpp
    test_options.cpp
    test_parked_cars.cpp
    test_patch_mesh.cpp
    test_pedestrian_figures.cpp
    test_pedestrians.cpp
    test_pedestrians_in_view.cpp
    test_person_mesh.cpp
    test_phone_mesh.cpp
    test_physics_world.cpp
    test_pickup_mesh.cpp
    test_plants.cpp
    test_player.cpp
    test_player_figure.cpp
    test_player_health.cpp
    test_police_cars.cpp
    test_road_cover.cpp
    test_rooftop_props.cpp
    test_seek_route.cpp
    test_shot_mesh.cpp
    test_sight.cpp
    test_spawn.cpp
    test_spawn_ring.cpp
    test_status_panel.cpp
    test_stop_word.cpp
    test_street_details.cpp
    test_street_index.cpp
    test_street_labels.cpp
    test_street_net.cpp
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
    test_traffic_police.cpp
    test_traffic_routes.cpp
    test_trail.cpp
    test_triangulate.cpp
    test_walk_cycle.cpp
    test_walk_network.cpp
    test_walker.cpp
    test_wall_colors.cpp
    test_walls_and_lamps.cpp
    test_wanted.cpp
    test_warmup.cpp
    test_weapon.cpp
    test_weapon_spots.cpp
    test_world.cpp
    test_world_combat.cpp
    test_world_law.cpp
    test_world_police.cpp
)
target_link_libraries(haganav_tests PRIVATE haganav_core doctest::doctest)
haganav_set_warnings(haganav_tests)

# CTest runs the test cases of each test file in a process of its own. So
# "ctest --parallel 4" can run four files at once. The asan job in CI needs
# that: there, all the tests in one process take up to 19 minutes (#367).
#
# Three files are too slow to be one process. Their test cases are split into
# parts. Each number below is the first test case of a part, counted from 1 in
# the order of the file. A skipped test case does not count. A part ends where
# the next one starts, and the last part has no end. So a new test case always
# lands in some part, and no number has to change. If one part gets much slower
# than the others, move the numbers.
set(parts_of_test_traffic 1 10 16 21 29 37 42 45)
set(parts_of_test_traffic_junctions 1 48 54 61 63)
set(parts_of_test_pedestrians 1 10)

get_target_property(test_files haganav_tests SOURCES)
list(REMOVE_ITEM test_files test_main.cpp) # it holds main(), and no test case
foreach(file IN LISTS test_files)
    cmake_path(GET file STEM name)
    # The filter is a pattern: it matches the end of the file's full path.
    # --duration prints the time of each test case. CTest keeps the output in
    # Testing/Temporary/LastTest.log, and CI lists the slowest ones from there.
    set(run_file haganav_tests "--source-file=*${file}" --duration=true)
    if(NOT DEFINED parts_of_${name})
        add_test(NAME ${name} COMMAND ${run_file})
        continue()
    endif()

    set(part 0)
    set(starts ${parts_of_${name}})
    while(starts)
        list(POP_FRONT starts first)
        math(EXPR part "${part} + 1")
        set(range "--first=${first}")
        if(starts)
            list(GET starts 0 next)
            if(NOT next GREATER first)
                message(FATAL_ERROR "parts_of_${name}: ${next} comes after ${first}")
            endif()
            math(EXPR last "${next} - 1")
            list(APPEND range "--last=${last}")
        endif()
        add_test(NAME ${name}.part${part} COMMAND ${run_file} ${range})
        # A higher cost starts earlier. A slow part that starts last would
        # keep the other processor cores waiting at the end.
        set_tests_properties(${name}.part${part} PROPERTIES COST 1)
    endwhile()
    if(NOT parts_of_${name} MATCHES "^1(;|$)")
        message(FATAL_ERROR "parts_of_${name} must start with 1")
    endif()
endforeach()

# A pattern that matches no test case would pass without running anything. So
# this test counts: all files together must hold every test case.
add_test(NAME every_test_case_has_a_ctest_entry
    COMMAND "${CMAKE_COMMAND}"
        "-DHAGANAV_TESTS_EXE=$<TARGET_FILE:haganav_tests>"
        "-DTEST_FILES=${test_files}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/count_test_cases.cmake")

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

    # --wanted N must reach the world. The test scene needs no map file, so this
    # is fast in debug too.
    add_test(NAME wanted_option_starts_a_search
        COMMAND haganav --headless --test-scene --frames 600 --wanted 3)
    set_tests_properties(wanted_option_starts_a_search PROPERTIES
        PASS_REGULAR_EXPRESSION "\"ok\":true.*\"peak_wanted_level\":3,")

    # The weapon spots of the real city (#346). The test case reads the big map
    # file, so it is skipped in a normal run, and it is slow in debug too.
    # A filter that matches nothing would pass, so the output must show that
    # one test case ran and passed.
    add_test(NAME weapon_spots_in_the_city
        COMMAND haganav_tests --no-skip "--test-case=weapon spots of the whole city")
    set_tests_properties(weapon_spots_in_the_city PROPERTIES
        LABELS slow
        PASS_REGULAR_EXPRESSION "test cases: +1 \\| +1 passed \\| +0 failed")

    # The clinics of the real city (#349), in the same way.
    add_test(NAME clinics_in_the_city
        COMMAND haganav_tests --no-skip "--test-case=clinics of the whole city")
    set_tests_properties(clinics_in_the_city PROPERTIES
        LABELS slow
        PASS_REGULAR_EXPRESSION "test cases: +1 \\| +1 passed \\| +0 failed")

    # The police station of the real city (#402), in the same way.
    add_test(NAME station_in_the_city
        COMMAND haganav_tests --no-skip "--test-case=the police station of the whole city")
    set_tests_properties(station_in_the_city PROPERTIES
        LABELS slow
        PASS_REGULAR_EXPRESSION "test cases: +1 \\| +1 passed \\| +0 failed")
endif()
