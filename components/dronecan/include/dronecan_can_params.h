#pragma once

#include "dronecan_config.h"

/* The CAN transport parameters, shared by every firmware so a new one gets them without
 * copying a table:
 *
 *   canfd          bool, default DRONECAN_CANFD_DEFAULT
 *   canfd_bitrate  int, Mbit/s, default 0, range 0..5, the CAN FD data phase bit rate;
 *                  0 runs the data phase at the arbitration rate (no bit rate switching)
 *
 * The firmware installs its own table first (dronecan_params_install()) and appends this one.
 * Both writes take effect on the next transfer, no re-init, and a rate the controller's clock
 * cannot generate is refused: the answered value is then the rate in force. install() puts the
 * values back to their defaults, so it is called once, before dronecan_init(), which is what
 * applies the data phase bit rate to the port. A build with DRONECAN_PARAMS=0 has no service to
 * answer for them and compiles this out. */
void dronecan_can_params_install(void);
