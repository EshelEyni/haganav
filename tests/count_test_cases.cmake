# Checks that CTest loses no test case. tests/CMakeLists.txt starts the test
# program once per test file, with a filter. The filters must pick at least one
# test case per file, and all of them together must pick every test case.
#
# CTest runs this file as a script (cmake -P). tests/CMakeLists.txt passes:
#   HAGANAV_TESTS_EXE  the test program
#   TEST_FILES         the test files, as a list

# Puts the number of test cases that the given filters pick into ${result}.
function(count_test_cases result)
    execute_process(
        COMMAND "${HAGANAV_TESTS_EXE}" --count --no-colors ${ARGN}
        OUTPUT_VARIABLE output
        ERROR_VARIABLE errors
        RESULT_VARIABLE code)
    if(NOT code EQUAL 0 OR NOT output MATCHES "current filters: ([0-9]+)")
        message(FATAL_ERROR "cannot count the test cases (exit code ${code}):\n${output}${errors}")
    endif()
    set(${result} ${CMAKE_MATCH_1} PARENT_SCOPE)
endfunction()

set(sum 0)
foreach(file IN LISTS TEST_FILES)
    count_test_cases(count "--source-file=*${file}")
    if(count EQUAL 0)
        message(FATAL_ERROR "the filter for ${file} picks no test case")
    endif()
    math(EXPR sum "${sum} + ${count}")
endforeach()

count_test_cases(all)
if(NOT sum EQUAL all)
    message(FATAL_ERROR "the program has ${all} test cases, but the filters pick ${sum}")
endif()
message(STATUS "all ${all} test cases have a ctest entry")
