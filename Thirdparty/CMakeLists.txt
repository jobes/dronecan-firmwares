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

# Options must match between the library and all users of canard.h (ABI relevant):
# canard, the generated DSDL code and every application translation unit must see
# identical values. PUBLIC keeps them in sync automatically.
#   CANARD_ENABLE_CANFD=1    -> 64 byte frames, single-frame payloads up to 63 B
#   CANARD_ENABLE_DEADLINE=1 -> canardCleanupStaleTransfers() also drops expired
#                               TX queue items, so a bus without an ACKer cannot
#                               stall the TX queue forever
#   CANARD_ENABLE_TAO_OPTION follows CANFD (1) -> generated *_encode/_decode take
#                               an extra `bool tao` argument
target_compile_definitions(canard PUBLIC
    CANARD_ENABLE_CANFD=1
    CANARD_ENABLE_DEADLINE=1
    CANARD_ENABLE_TAO_OPTION=1
    CANARD_MULTI_IFACE=0
)

# ---------------------------------------------------------------------------
# dronecan_msgs - generated (dronecan_dsdlc) DroneCAN serialization code.
# The generator output is committed so a normal build needs no Python. Use the
# opt-in `dronecan_regen` target after editing cmake/dronecan_messages.cmake.
# ---------------------------------------------------------------------------
include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/dronecan_messages.cmake)

set(DRONECAN_MSGS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dronecan_msgs)

if(NOT EXISTS ${DRONECAN_MSGS_DIR}/include/dronecan_msgs.h)
    message(FATAL_ERROR
        "Generated DroneCAN messages are missing from ${DRONECAN_MSGS_DIR}.\n"
        "Run: git submodule update --init Thirdparty/DSDL Thirdparty/dronecan_dsdlc\n"
        "then: cmake --build --preset Debug --target dronecan_regen")
endif()

file(GLOB DRONECAN_MSGS_SOURCES CONFIGURE_DEPENDS ${DRONECAN_MSGS_DIR}/src/*.c)

add_library(dronecan_msgs STATIC ${DRONECAN_MSGS_SOURCES})
target_include_directories(dronecan_msgs PUBLIC ${DRONECAN_MSGS_DIR}/include)
target_link_libraries(dronecan_msgs PUBLIC canard)

set(DRONECAN_DSDL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/DSDL/uavcan)
set(DRONECAN_DSDLC_PY ${CMAKE_CURRENT_SOURCE_DIR}/dronecan_dsdlc/dronecan_dsdlc.py)

if(EXISTS ${DRONECAN_DSDLC_PY} AND EXISTS ${DRONECAN_DSDL_DIR})
    find_program(DRONECAN_PYTHON3 python3)
    if(DRONECAN_PYTHON3)
        set(_regen_cmd ${DRONECAN_PYTHON3} ${DRONECAN_DSDLC_PY} -O ${DRONECAN_MSGS_DIR})
        foreach(_msg IN LISTS DRONECAN_MESSAGES)
            list(APPEND _regen_cmd --build ${_msg})
        endforeach()

        add_custom_target(dronecan_regen
            COMMAND ${CMAKE_COMMAND} -E remove_directory ${DRONECAN_MSGS_DIR}
            COMMAND ${_regen_cmd} ${DRONECAN_DSDL_DIR}
            COMMENT "Regenerating DroneCAN messages into ${DRONECAN_MSGS_DIR}"
            USES_TERMINAL
            VERBATIM)
    else()
        message(STATUS "python3 not found - target 'dronecan_regen' is unavailable")
    endif()
else()
    message(STATUS "Thirdparty/DSDL or Thirdparty/dronecan_dsdlc missing - "
                   "target 'dronecan_regen' is unavailable")
endif()
