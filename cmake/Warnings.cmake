# Strict warnings for our own targets only. Third-party code keeps its own flags.
function(haganav_set_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE
            /W4            # high warning level
            /WX            # warnings are errors
            /permissive-   # strict standard conformance
            /utf-8         # source and execution charset are UTF-8 (Hebrew text later)
            /external:W0   # no warnings from SYSTEM (third-party) headers
        )
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
endfunction()
