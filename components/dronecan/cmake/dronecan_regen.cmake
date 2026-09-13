# Opt-in DSDL generation. A firmware sets its whitelist and paths, then includes this file:
#   DRONECAN_MESSAGES   whitelist of DSDL names (set() before including this file)
#   DRONECAN_DSDL_DIR   checkout of the DSDL tree (the directory holding uavcan/)
#   DRONECAN_DSDLC_PY   path to dronecan_dsdlc.py
#   DRONECAN_MSGS_DIR   output directory, removed and rewritten on every run
#
# The generated output is committed, so a normal build needs no Python. Regenerating needs a
# python3 with `empy` and `dronecan`; override the interpreter with -DDRONECAN_PYTHON3=.

if(NOT DEFINED DRONECAN_PYTHON3)
    find_program(DRONECAN_PYTHON3 python3)
endif()

if(DRONECAN_PYTHON3 AND EXISTS ${DRONECAN_DSDLC_PY} AND EXISTS ${DRONECAN_DSDL_DIR})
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
    message(STATUS "dronecan_regen unavailable: needs python3, ${DRONECAN_DSDLC_PY} and "
                   "${DRONECAN_DSDL_DIR}")
endif()
