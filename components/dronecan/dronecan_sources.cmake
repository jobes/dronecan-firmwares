# Core sources, kept free of HAL includes so the host tests can build them too.
# Requires DRONECAN_DIR to point at this component before including.
set(DRONECAN_CORE_SOURCES
    ${DRONECAN_DIR}/src/dronecan.c
    ${DRONECAN_DIR}/src/dronecan_handlers.c
    ${DRONECAN_DIR}/src/dronecan_fw_info.c
    ${DRONECAN_DIR}/src/dronecan_crc64.c
    ${DRONECAN_DIR}/src/dronecan_params.c
    ${DRONECAN_DIR}/src/dronecan_can_params.c
    ${DRONECAN_DIR}/src/dronecan_can_bitrate.c
    ${DRONECAN_DIR}/src/dronecan_param_store.c
    ${DRONECAN_DIR}/src/dronecan_ota.c
    ${DRONECAN_DIR}/src/dronecan_ota_record.c
    ${DRONECAN_DIR}/src/msgs/msg_node_status.c
    ${DRONECAN_DIR}/src/msgs/msg_get_node_info.c
    ${DRONECAN_DIR}/src/msgs/msg_restart_node.c
    ${DRONECAN_DIR}/src/msgs/msg_get_transport_stats.c
    ${DRONECAN_DIR}/src/msgs/msg_param_getset.c
    ${DRONECAN_DIR}/src/msgs/msg_param_execute_opcode.c
    ${DRONECAN_DIR}/src/msgs/msg_file_begin_firmware_update.c
    ${DRONECAN_DIR}/src/msgs/msg_file_read.c
    ${DRONECAN_DIR}/src/msgs/msg_dynamic_node_id_allocation.c
)

# boot/dronecan_ota_boot.c is deliberately not in this list. Only a bootloader compiles it, and
# its contract needs the state page and both banks of the flash map, which a board without a
# mirrored layout does not define. A platform adds it to its own bootloader target
# (firmware/dronecan_stm32_boot does).
