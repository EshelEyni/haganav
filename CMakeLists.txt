cmake_minimum_required(VERSION 3.25)

project(haganav
    VERSION 0.1.0
    DESCRIPTION "Haganav - an original top-down open-city game"
    LANGUAGES C CXX)

option(HAGANAV_BUILD_GAME "Build the game executable (needs raylib)" ON)
option(HAGANAV_BUILD_TESTS "Build the unit tests" ON)
option(HAGANAV_ASAN "Build with AddressSanitizer (MSVC /fsanitize=address)" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Put haganav.exe and haganav_tests.exe at the top of the build folder.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

if(HAGANAV_ASAN)
    if(NOT MSVC)
        message(FATAL_ERROR "HAGANAV_ASAN is only set up for MSVC")
    endif()
    # ASan must be on for every target, including third-party code, so the
    # standard library container annotations match across all object files.
    add_compile_options(/fsanitize=address /Zi)
    add_link_options(/INCREMENTAL:NO /DEBUG)
    # /RTC (runtime checks) cannot be combined with ASan.
    string(REGEX REPLACE "/RTC[1csu]+" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
    string(REGEX REPLACE "/RTC[1csu]+" "" CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG}")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Warnings)
include(Dependencies)

add_subdirectory(src)

if(HAGANAV_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
