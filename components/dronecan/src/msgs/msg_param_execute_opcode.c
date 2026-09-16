#include "msgs/msg_param_execute_opcode.h"

#include <string.h>

#include <uavcan.protocol.param.ExecuteOpcode_req.h>
#include <uavcan.protocol.param.ExecuteOpcode_res.h>

#include "dronecan.h"
#include "dronecan_params.h"

static uint8_t s_buffer[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];

void dronecan_param_execute_opcode_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    struct uavcan_protocol_param_ExecuteOpcodeRequest request;
    memset(&request, 0, sizeof(request));
    if (uavcan_protocol_param_ExecuteOpcodeRequest_decode(transfer, &request))
    {
        return;
    }

    struct uavcan_protocol_param_ExecuteOpcodeResponse response;
    memset(&response, 0, sizeof(response));

    /* The opcode decides, and argument is documented as reserved for opcodes that are not
     * defined yet, so a non zero value is ignored instead of failing the request. A response
     * never carries one: the DSDL wants zero, and no error code exists to put there. */
    if (request.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE)
    {
        response.ok = dronecan_params_save();
    }
    else if (request.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE)
    {
        response.ok = dronecan_params_erase();
    }

    const uint32_t len = uavcan_protocol_param_ExecuteOpcodeResponse_encode(
        &response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    (void)dronecan_respond(transfer, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID, s_buffer,
                           (uint16_t)len);
}
