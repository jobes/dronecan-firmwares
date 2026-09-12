#include "msgs/msg_restart_node.h"

#include <string.h>

#include <uavcan.protocol.RestartNode_req.h>
#include <uavcan.protocol.RestartNode_res.h>

#include "dronecan.h"

static uint8_t s_buffer[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];

void dronecan_restart_node_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void) ins;

    struct uavcan_protocol_RestartNodeRequest request;
    memset(&request, 0, sizeof(request));
    if (uavcan_protocol_RestartNodeRequest_decode(transfer, &request))
    {
        return;
    }

    struct uavcan_protocol_RestartNodeResponse response;
    memset(&response, 0, sizeof(response));
    response.ok = (request.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);

    const uint32_t len = uavcan_protocol_RestartNodeResponse_encode(
        &response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    /* The response is queued first, the reset happens later from dronecan_spin_once(). */
    (void) dronecan_respond(transfer, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_SIGNATURE,
                            UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID, s_buffer, (uint16_t) len);

    if (response.ok)
    {
        dronecan_request_restart();
    }
}
