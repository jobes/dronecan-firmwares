#include <string.h>

#include "dronecan.h"

static uint8_t s_unique_id[16];
static bool s_unique_id_ready;

static uint64_t s_image_crc;
static bool s_image_crc_set;

void dronecan_fw_info_unique_id(uint8_t out[16])
{
    if (!s_unique_id_ready)
    {
        s_unique_id_ready = true;
        memset(s_unique_id, 0, sizeof(s_unique_id));

        const DroneCanPort *port = dronecan_port();
        if (port != NULL && port->get_unique_id != NULL)
        {
            port->get_unique_id(s_unique_id);
        }
    }
    memcpy(out, s_unique_id, sizeof(s_unique_id));
}

const char *dronecan_fw_info_name(void)
{
    return DRONECAN_NODE_NAME;
}

uint32_t dronecan_fw_info_vcs_commit(void)
{
#ifdef DRONECAN_VCS_COMMIT
    return DRONECAN_VCS_COMMIT;
#else
    return 0U;
#endif
}

void dronecan_fw_info_set_image_crc(uint64_t crc)
{
    s_image_crc = crc;
    s_image_crc_set = true;
}

uint64_t dronecan_fw_info_image_crc(void)
{
    return s_image_crc;
}

bool dronecan_fw_info_has_image_crc(void)
{
    return s_image_crc_set;
}
