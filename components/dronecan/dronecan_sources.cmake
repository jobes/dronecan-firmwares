# Core sources, kept free of HAL includes so the host tests can build them too.
# Requires DRONECAN_DIR to point at this component before including.
set(DRONECAN_CORE_SOURCES
    ${DRONECAN_DIR}/src/dronecan.c
    ${DRONECAN_DIR}/src/dronecan_handlers.c
    ${DRONECAN_DIR}/src/dronecan_fw_info.c
    ${DRONECAN_DIR}/src/dronecan_crc64.c
    ${DRONECAN_DIR}/src/dronecan_params.c
    ${DRONECAN_DIR}/src/dronecan_param_store.c
    ${DRONECAN_DIR}/src/msgs/msg_node_status.c
    ${DRONECAN_DIR}/src/msgs/msg_get_node_info.c
    ${DRONECAN_DIR}/src/msgs/msg_restart_node.c
    ${DRONECAN_DIR}/src/msgs/msg_get_transport_stats.c
    ${DRONECAN_DIR}/src/msgs/msg_param_getset.c
    ${DRONECAN_DIR}/src/msgs/msg_param_execute_opcode.c
    ${DRONECAN_DIR}/src/msgs/msg_dynamic_node_id_allocation.c
)
