#include "msgs/msg_get_transport_stats.h"

#include <string.h>

#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.GetTransportStats_res.h>

#include "dronecan.h"

static struct uavcan_protocol_GetTransportStatsResponse s_response;
static uint8_t s_buffer[UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_MAX_SIZE];

void dronecan_get_transport_stats_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    DroneCanStats stats;
    dronecan_get_stats(&stats);

    memset(&s_response, 0, sizeof(s_response));
    s_response.transfers_tx = stats.transfers_tx;
    s_response.transfers_rx = stats.transfers_rx;
    s_response.transfer_errors =
        stats.tx_error + stats.rx_overflow + stats.rx_lost + stats.bus_off_count;

    s_response.can_iface_stats.len = 1U;
    s_response.can_iface_stats.data[0].frames_tx = stats.frames_tx;
    s_response.can_iface_stats.data[0].frames_rx = stats.frames_rx;
    s_response.can_iface_stats.data[0].errors = stats.tx_error + stats.rx_overflow + stats.rx_lost;

    const uint32_t len = uavcan_protocol_GetTransportStatsResponse_encode(
        &s_response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    (void)dronecan_respond(transfer, UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_ID, s_buffer, (uint16_t)len);
}
