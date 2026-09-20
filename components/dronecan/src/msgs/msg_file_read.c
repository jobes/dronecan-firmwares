#include "msgs/msg_file_read.h"

#include <string.h>

#include <uavcan.protocol.file.Read_req.h>
#include <uavcan.protocol.file.Read_res.h>

#include "dronecan.h"

/* One request at a time (the OTA session asks for the next chunk only after the previous one
 * arrived), so one buffer is enough. */
static uint8_t s_buffer[UAVCAN_PROTOCOL_FILE_READ_REQUEST_MAX_SIZE];

int16_t dronecan_file_read_request(uint8_t node_id, uint32_t offset, const uint8_t *path,
                                   uint16_t path_len, uint8_t *inout_transfer_id)
{
    struct uavcan_protocol_file_ReadRequest request;
    memset(&request, 0, sizeof(request));
    request.offset = offset;

    if (path_len > (uint16_t)sizeof(request.path.path.data))
    {
        path_len = (uint16_t)sizeof(request.path.path.data);
    }
    request.path.path.len = (uint8_t)path_len;
    memcpy(request.path.path.data, path, path_len);

    /* A request we originate follows the format of the bus, like a broadcast does: the tail
     * array optimization belongs to classic transfers. */
    const uint32_t len =
        uavcan_protocol_file_ReadRequest_encode(&request, s_buffer
                                                              DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled()));

    return dronecan_request(node_id, UAVCAN_PROTOCOL_FILE_READ_REQUEST_SIGNATURE,
                            UAVCAN_PROTOCOL_FILE_READ_REQUEST_ID, CANARD_TRANSFER_PRIORITY_LOW,
                            inout_transfer_id, s_buffer, (uint16_t)len);
}

bool dronecan_file_read_response_decode(CanardRxTransfer *transfer,
                                        struct uavcan_protocol_file_ReadResponse *out)
{
    memset(out, 0, sizeof(*out));
    return !uavcan_protocol_file_ReadResponse_decode(transfer, out);
}
