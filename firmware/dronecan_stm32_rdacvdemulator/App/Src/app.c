#include "app.h"

#include "app_params.h"
#include "dronecan.h"
#include "dronecan_board.h"
#include "msgs/msg_node_status.h"

void app_init_early(void)
{
    dronecan_watchdog_start(&DRONECAN_BOARD_PORT, DRONECAN_WATCHDOG_TIMEOUT_MS);
}

void app_init(void)
{
    dronecan_fw_info_set_image_crc(DRONECAN_BOARD_IMAGE_CRC());

    app_params_install();
#if DRONECAN_OTA
    /* Before dronecan_init(): the target is read once, for the probation of the running image,
     * and it is what a download writes into. */
    dronecan_ota_attach_target(&DRONECAN_BOARD_OTA_TARGET);
#endif
    dronecan_init(&DRONECAN_BOARD_PORT);
    app_params_load();

    /* The node boots in INITIALIZATION and only the application may advertise OPERATIONAL.
     * A failed port init leaves health at CRITICAL, so the node must stay in INITIALIZATION. */
    struct uavcan_protocol_NodeStatus status;
    dronecan_node_status_get(&status);
    if (status.health == DRONECAN_HEALTH_OK)
    {
        dronecan_node_status_set_mode(DRONECAN_MODE_OPERATIONAL);
    }
}

void app_spin(void)
{
    dronecan_spin_once();
}
