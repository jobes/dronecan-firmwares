#pragma once

/* Per firmware DroneCAN configuration, injected into the shared component as
 * DRONECAN_CONFIG_HEADER. dronecan-node/include/dronecan_config.h lists every overridable
 * value with its default; only what differs belongs here. */

#ifndef DRONECAN_NODE_ID
#define DRONECAN_NODE_ID 42
#endif

#ifndef DRONECAN_NODE_NAME
#define DRONECAN_NODE_NAME "com.example.dronecan_ias"
#endif

/* Transmits CAN FD by default: needs an FD capable transceiver and an FD only bus, a
 * classic only listener would flag our FD frames as errors. Build with
 * -DDRONECAN_CANFD=OFF plus -DDRONECAN_CANFD_DEFAULT=0 for a classic variant. */
#ifndef DRONECAN_CANFD_DEFAULT
#define DRONECAN_CANFD_DEFAULT 1
#endif
