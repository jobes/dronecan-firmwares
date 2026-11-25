#pragma once

/* Install the shared CAN parameters and their flash store before dronecan_init(),
 * then restore them after the transport has been initialized. */
void app_params_install(void);
void app_params_load(void);
