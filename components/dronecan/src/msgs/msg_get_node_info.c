#include "msgs/msg_get_node_info.h"

#include <string.h>

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetNodeInfo_res.h>

#include "dronecan.h"
#include "msgs/msg_node_status.h"

static struct uavcan_protocol_GetNodeInfoResponse s_response;

/* Both are large ("certificate_of_authenticity" alone is 255 B) and the stack is tight. */
static uint8_t s_buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];

void dronecan_get_node_info_on_request(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    memset(&s_response, 0, sizeof(s_response));

    dronecan_node_status_get(&s_response.status);

    s_response.software_version.major = DRONECAN_SW_VERSION_MAJOR;
    s_response.software_version.minor = DRONECAN_SW_VERSION_MINOR;
    s_response.software_version.optional_field_flags =
        UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT;
    s_response.software_version.vcs_commit = dronecan_fw_info_vcs_commit();

    if (dronecan_fw_info_has_image_crc())
    {
        s_response.software_version.optional_field_flags |=
            UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC;
        s_response.software_version.image_crc = dronecan_fw_info_image_crc();
    }

    s_response.hardware_version.major = DRONECAN_HW_VERSION_MAJOR;
    s_response.hardware_version.minor = DRONECAN_HW_VERSION_MINOR;
    dronecan_fw_info_unique_id(s_response.hardware_version.unique_id);

    const char *name = dronecan_fw_info_name();
    size_t name_len = strlen(name);
    if (name_len > sizeof(s_response.name.data))
    {
        name_len = sizeof(s_response.name.data);
    }
    memcpy(s_response.name.data, name, name_len);
    s_response.name.len = (uint8_t)name_len;

    const uint32_t len = uavcan_protocol_GetNodeInfoResponse_encode(
        &s_response, s_buffer DRONECAN_ENCODE_TAO(transfer->tao));

    (void)dronecan_respond(transfer, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE,
                           UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID, s_buffer, (uint16_t)len);
}
