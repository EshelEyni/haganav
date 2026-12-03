add_executable(haganav_tests
    test_main.cpp
    test_camera_rig.cpp
    test_fixed_timestep.cpp
    test_headless.cpp
    test_options.cpp
    test_physics_world.cpp
    test_world.cpp
)
target_link_libraries(haganav_tests PRIVATE haganav_core doctest::doctest)
haganav_set_warnings(haganav_tests)

add_test(NAME haganav_tests COMMAND haganav_tests)
