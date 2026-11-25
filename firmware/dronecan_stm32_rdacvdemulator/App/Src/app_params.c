#include "app_params.h"

#include "dronecan_config.h"

#if DRONECAN_PARAMS
#include "dronecan_board.h"
#include "dronecan_can_bitrate.h"
#include "dronecan_can_params.h"
#include "dronecan_params.h"

void app_params_install(void)
{
    dronecan_param_store_attach(&DRONECAN_BOARD_PARAM_MEDIUM);
    dronecan_params_set_store(&dronecan_param_store);
    /* No application parameters yet; enumerate only the shared CAN parameters. */
    dronecan_params_install(NULL, 0U);
    dronecan_can_params_install();
    dronecan_can_bitrate_install();
}

void app_params_load(void)
{
    (void)dronecan_params_load();
}
#else
void app_params_install(void)
{
}

void app_params_load(void)
{
}
#endif
