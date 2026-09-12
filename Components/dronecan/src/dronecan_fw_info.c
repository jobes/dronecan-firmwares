#include <string.h>

#include "dronecan.h"

static uint8_t s_unique_id[16];
static bool s_unique_id_ready;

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
