# The two dependency targets every DroneCAN firmware must provide: `canard` and
# `dronecan_msgs`. Defined once here because the libcanard options are ABI relevant - canard,
# the generated messages and every application translation unit must agree on them.
#
# Inputs, set before including this file:
#   DRONECAN_LIBCANARD_DIR  checkout with canard.c / canard.h
#   DRONECAN_MSGS_DIR       checkout with include/ and src/ of the generated messages

if(NOT EXISTS ${DRONECAN_LIBCANARD_DIR}/canard.c)
    message(FATAL_ERROR "DRONECAN_LIBCANARD_DIR (${DRONECAN_LIBCANARD_DIR}) has no canard.c")
endif()
if(NOT EXISTS ${DRONECAN_MSGS_DIR}/include/dronecan_msgs.h)
    message(FATAL_ERROR "DRONECAN_MSGS_DIR (${DRONECAN_MSGS_DIR}) has no include/dronecan_msgs.h")
endif()

# Upstream libcanard's CMakeLists is test oriented (global -Werror/-pedantic, googletest via
# FetchContent), so the target is declared here from the sources instead.
add_library(canard STATIC ${DRONECAN_LIBCANARD_DIR}/canard.c)
target_include_directories(canard SYSTEM PUBLIC ${DRONECAN_LIBCANARD_DIR})

# CAN FD is a firmware capability, not a stack constant: a classic only controller (e.g. the
# ESP32 TWAI peripheral) needs the whole build at OFF. Keeping it ON lets a firmware boot
# classic (DRONECAN_CANFD_DEFAULT 0) and switch to FD at runtime, see dronecan_set_canfd().
# PUBLIC keeps every user in sync.
#   CANARD_ENABLE_CANFD      -> 64 byte frames, single-frame payloads up to 63 B
#   CANARD_ENABLE_DEADLINE=1 -> canardCleanupStaleTransfers() also drops expired TX items,
#                               so a bus without an ACKer cannot stall the TX queue forever
#   CANARD_ENABLE_TAO_OPTION follows CANFD -> *_encode/_decode take an extra `bool tao`
option(DRONECAN_CANFD "Controller supports CAN FD frames" ON)

target_compile_definitions(canard PUBLIC
    CANARD_ENABLE_CANFD=$<BOOL:${DRONECAN_CANFD}>
    CANARD_ENABLE_DEADLINE=1
    CANARD_ENABLE_TAO_OPTION=$<BOOL:${DRONECAN_CANFD}>
    CANARD_MULTI_IFACE=0
)

file(GLOB DRONECAN_MSGS_SOURCES CONFIGURE_DEPENDS ${DRONECAN_MSGS_DIR}/src/*.c)
add_library(dronecan_msgs STATIC ${DRONECAN_MSGS_SOURCES})
target_include_directories(dronecan_msgs PUBLIC ${DRONECAN_MSGS_DIR}/include)
target_link_libraries(dronecan_msgs PUBLIC canard)

# Messages the core implements itself (dronecan.c, dronecan_handlers.c,
# src/msgs/msg_*.c). A firmware whitelist has to generate them too, so start from this list
# instead of enumerating them again:
#   set(DRONECAN_MESSAGES ${DRONECAN_CORE_MESSAGES} <firmware messages>)
set(DRONECAN_CORE_MESSAGES
    uavcan.protocol.NodeStatus
    uavcan.protocol.GetNodeInfo
    uavcan.protocol.RestartNode
    uavcan.protocol.GetTransportStats
    uavcan.protocol.dynamic_node_id.Allocation
    uavcan.protocol.param.GetSet
    uavcan.protocol.param.ExecuteOpcode
    uavcan.protocol.file.BeginFirmwareUpdate
    uavcan.protocol.file.Read
)
