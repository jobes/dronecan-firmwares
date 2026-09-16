#pragma once

/* The only thing the host entry point knows about this firmware. Platform bring-up and
 * the main loop stay in main.c, everything else lives behind these three calls, so the
 * same application can be hosted by another platform. */

/* Runs before SystemClock_Config(): the watchdog counts the LSI, so it survives a dead
 * HSE/PLL and a failed clock init becomes a reset loop instead of a dead node. */
void app_init_early(void);

/* Runs after the MX_*_Init() calls. */
void app_init(void);

/* One main loop pass. */
void app_spin(void);

/* Sensor data rate. app_init() registers the publisher with it and it is also the default of
 * the publish_period_ms parameter, so both start out agreeing. */
#define APP_STATIC_PRESSURE_PERIOD_US 50000U
