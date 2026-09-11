cmake_minimum_required(VERSION 3.22)

# ---------------------------------------------------------------------------
# libcanard - DroneCAN protocol stack (https://github.com/dronecan/libcanard)
# Added as a Git submodule. Upstream CMakeLists.txt is test oriented (it sets
# global -Werror/-pedantic flags and pulls googletest), so the library target is
# declared here from the three sources instead of using add_subdirectory().
# ---------------------------------------------------------------------------
set(LIBCANARD_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libcanard)

if(NOT EXISTS ${LIBCANARD_DIR}/canard.c)
    message(FATAL_ERROR
        "libcanard submodule is missing. Run:\n"
        "  git submodule update --init Thirdparty/libcanard")
endif()

add_library(canard STATIC ${LIBCANARD_DIR}/canard.c)

target_include_directories(canard SYSTEM PUBLIC ${LIBCANARD_DIR})

# Options must match between the library and all users of canard.h (ABI relevant).
target_compile_definitions(canard PUBLIC
    CANARD_ENABLE_CANFD=0
    CANARD_ENABLE_DEADLINE=0
    CANARD_MULTI_IFACE=0
)
