#include "msgs/msg_node_status.h"

#include "dronecan.h"

static struct uavcan_protocol_NodeStatus s_status = {
    .uptime_sec = 0U,
    .health = DRONECAN_HEALTH_OK,
    .mode = DRONECAN_MODE_OPERATIONAL,
    .sub_mode = 0U,
    .vendor_specific_status_code = 0U,
};

static uint8_t s_transfer_id;
static uint8_t s_buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];

void dronecan_node_status_publish(void)
{
    s_status.uptime_sec = (uint32_t) (dronecan_micros() / 1000000ULL);

    const uint32_t len = uavcan_protocol_NodeStatus_encode(
        &s_status, s_buffer DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled()));

    (void) dronecan_broadcast(UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, UAVCAN_PROTOCOL_NODESTATUS_ID,
                              CANARD_TRANSFER_PRIORITY_LOW, &s_transfer_id, s_buffer, (uint16_t) len);
}

void dronecan_node_status_get(struct uavcan_protocol_NodeStatus *out)
{
    if (out != NULL)
    {
        *out = s_status;
    }
}

void dronecan_node_status_set_health(uint8_t health)
{
    s_status.health = health;
}

void dronecan_node_status_set_mode(uint8_t mode)
{
    s_status.mode = mode;
}

void dronecan_node_status_set_sub_mode(uint8_t sub_mode)
{
    s_status.sub_mode = sub_mode;
}

void dronecan_node_status_set_vendor_status_code(uint16_t code)
{
    s_status.vendor_specific_status_code = code;
}
