#pragma once

#include <stdint.h>

/* Re-arms the already running IWDG with another period, for a blocking operation that cannot
 * kick it: the flash store widens the budget around a page erase and narrows it back after.
 * The watchdog must have been started first (dronecan_watchdog_start()), a mismatch between the
 * requested and the armed timing is reported as health CRITICAL like in port_init(). */
void dronecan_iwdg_rearm_ms(uint32_t timeout_ms);
