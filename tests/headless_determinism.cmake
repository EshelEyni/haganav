# Runs the city's headless script twice through the real game program, and
# checks that both runs end in the same state. The simulation must be
# deterministic. The summary line prints positions to 3 decimals, so this
# test compares them to the millimeter.
#
# CTest runs this file as a script (cmake -P). tests/CMakeLists.txt passes:
#   HAGANAV_EXE        the game program
#   HAGANAV_SOURCE_DIR the repo folder, which holds data/rosh-haayin.json

foreach(run IN ITEMS 1 2)
    # The map path is relative to the repo folder. Then the program only
    # gets plain ASCII arguments, even if the repo folder has other letters.
    execute_process(
        COMMAND "${HAGANAV_EXE}" --headless --frames 3600 --map data/rosh-haayin.json
        WORKING_DIRECTORY "${HAGANAV_SOURCE_DIR}"
        OUTPUT_VARIABLE output
        ERROR_VARIABLE errors
        RESULT_VARIABLE code)
    if(NOT code EQUAL 0)
        message(FATAL_ERROR "headless run ${run} failed with exit code ${code}:\n${output}${errors}")
    endif()
    # The summary line holds the final player position, the camera, the wall
    # contact count, the drive count, the shots and the kills. 3600 frames
    # hold one full script cycle, so the run steals a car, drives it and
    # fires the gun. Equal lines mean equal
    # end states.
    string(REGEX MATCH "HEADLESS_RESULT [^\n]*" result "${output}")
    if(result STREQUAL "")
        message(FATAL_ERROR "headless run ${run} printed no HEADLESS_RESULT line:\n${output}")
    endif()
    set(result_${run} "${result}")
endforeach()

if(NOT result_1 STREQUAL result_2)
    message(FATAL_ERROR "two headless runs of the same city ended differently:\n"
                        "${result_1}\n${result_2}")
endif()
message(STATUS "both runs ended the same: ${result_1}")
