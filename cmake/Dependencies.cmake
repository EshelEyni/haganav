# Third-party libraries, fetched at configure time and pinned to release tags.
# To upgrade one, change its GIT_TAG, rebuild, and run all tests.
include(FetchContent)

# SYSTEM marks the include folders as system headers, so their warnings
# never break our /WX build.

# --- Box2D v3: 2D physics (C library) ---
set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v3.2.0
    GIT_SHALLOW TRUE
    SYSTEM)
FetchContent_MakeAvailable(box2d)

# --- raylib: window, input, 3D drawing (only needed by the game) ---
if(HAGANAV_BUILD_GAME)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
    set(CUSTOMIZE_BUILD OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG 6.2
        GIT_SHALLOW TRUE
        SYSTEM)
    FetchContent_MakeAvailable(raylib)
endif()

# --- doctest: unit tests ---
if(HAGANAV_BUILD_TESTS)
    set(DOCTEST_NO_INSTALL ON CACHE BOOL "" FORCE)
    FetchContent_Declare(doctest
        GIT_REPOSITORY https://github.com/doctest/doctest.git
        GIT_TAG v2.5.3
        GIT_SHALLOW TRUE
        SYSTEM)
    FetchContent_MakeAvailable(doctest)
endif()

# --- nlohmann/json: JSON parser for map files (header-only) ---
# We use the release tarball (small) instead of the full git repo (large).
# URL_HASH makes sure the download is exactly the file we expect.
set(JSON_BuildTests OFF CACHE INTERNAL "")
set(JSON_Install OFF CACHE INTERNAL "")
FetchContent_Declare(json
    URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
    URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
    SYSTEM)
FetchContent_MakeAvailable(json)
