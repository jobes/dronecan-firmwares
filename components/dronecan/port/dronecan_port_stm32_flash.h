#pragma once

#include "dronecan_param_store.h"

/* The medium of the reserved params area (board/stm32g0b1/board/dronecan_flash_layout.h, 16 KB in
 * bank): HAL flash for erase and program, a memory read for load, and the watchdog widened
 * around the blocking part. The ring over it is the core's, see dronecan_param_store.h.
 *
 * Register it before dronecan_init() and restore after:
 *   dronecan_param_store_attach(&dronecan_param_medium_stm32_flash);
 *   dronecan_params_set_store(&dronecan_param_store);
 *   dronecan_init(&port);
 *   dronecan_params_load();
 *
 * A flash operation blocks the main loop for tens of milliseconds, which is why the medium
 * widens the watchdog (dronecan_iwdg_stm32.h) - it has to be running, i.e. the firmware has to
 * have armed it in app_init_early(). */
extern const DroneCanParamMedium dronecan_param_medium_stm32_flash;
