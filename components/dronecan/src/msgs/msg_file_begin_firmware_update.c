#include "msgs/msg_file_begin_firmware_update.h"

#include <string.h>

#include <uavcan.protocol.file.BeginFirmwareUpdate_req.h>
#include <uavcan.protocol.file.BeginFirmwareUpdate_res.h>

#include "dronecan.h"
#include "dronecan_ota.h"

static uint8_t s_buffer[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];

static void respond(CanardRxTransfer *transfer, uint8_t error, const char *message)
{
    struct uavcan_protocol_file_BeginFirmwareUpdateResponse response;
    memset(&response, 0, sizeof(response));
    response.error = error;

    if (message != NULL)
    {
        uint16_t len = (uint16_t)strlen(message);
        if (len > (uint16_t)sizeof(response.optional_error_message.data))
        {
            len = (uint16_t)sizeof(response.optional_error_message.data);
        }
        response.optional_error_message.len = (uint8_t)len;
        memcpy(response.optional_error_message.data, message, len);
    }

    const uint32_t len = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(
        &response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    (void)dronecan_respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID, s_buffer,
                           (uint16_t)len);
}

void dronecan_file_begin_firmware_update_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    struct uavcan_protocol_file_BeginFirmwareUpdateRequest request;
    memset(&request, 0, sizeof(request));
    if (uavcan_protocol_file_BeginFirmwareUpdateRequest_decode(transfer, &request))
    {
        /* Malformed request: there is no answer for a transfer that could not be decoded. */
        return;
    }

    /* Zero means "the caller", the DSDL's way of letting a client without an address ask. A
     * server has to read the file from the requester, so an anonymous requester cannot be
     * served at all. */
    const uint8_t source =
        (request.source_node_id != 0U) ? request.source_node_id : transfer->source_node_id;
    const uint16_t path_len = request.image_file_remote_path.path.len;

    if (dronecan_ota_in_progress() || dronecan_restart_pending())
    {
        respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS,
                "an update is already in progress");
        return;
    }
    if (source == 0U)
    {
        respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                "anonymous requester cannot serve the image");
        return;
    }
    if ((path_len == 0U) || (path_len > DRONECAN_OTA_PATH_MAX))
    {
        respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                "no image file path");
        return;
    }
    if (!dronecan_ota_begin())
    {
        respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                "no update target");
        return;
    }

    /* The answer leaves first: the download starts only once the server knows the update was
     * accepted, which is also what the DSDL asks for. */
    respond(transfer, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK, NULL);
    dronecan_ota_start(source, request.image_file_remote_path.path.data, path_len);
}
