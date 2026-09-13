cmake_minimum_required(VERSION 3.22)

# Shared third party dependencies: libcanard, the generated DroneCAN messages and the DSDL
# generator checkouts. Set up once for all firmwares. The generated output covers the UNION of
# what every firmware uses, which costs no flash for the unused ones: dronecan_msgs is a
# static library with one object file per message, so only the referenced ones get linked in.

set(DRONECAN_LIBCANARD_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libcanard)
set(DRONECAN_MSGS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dronecan_msgs)
include(${DRONECAN_COMPONENT_DIR}/cmake/dronecan_deps.cmake)

# Message whitelist (union, see the file) and the opt-in dronecan_regen target.
set(DRONECAN_DSDL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/DSDL/uavcan)
set(DRONECAN_DSDLC_PY ${CMAKE_CURRENT_SOURCE_DIR}/dronecan_dsdlc/dronecan_dsdlc.py)
include(${CMAKE_CURRENT_SOURCE_DIR}/dronecan_messages.cmake)
include(${DRONECAN_COMPONENT_DIR}/cmake/dronecan_regen.cmake)
