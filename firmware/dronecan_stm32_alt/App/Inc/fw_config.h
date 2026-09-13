#pragma once

/* Per firmware DroneCAN configuration, injected into the shared component as
 * DRONECAN_CONFIG_HEADER. dronecan-node/include/dronecan_config.h lists every overridable
 * value with its default; only what differs belongs here. */

#ifndef DRONECAN_NODE_ID
#define DRONECAN_NODE_ID 43
#endif

#ifndef DRONECAN_NODE_NAME
#define DRONECAN_NODE_NAME "com.example.dronecan_alt"
#endif

/* Second variant of the same board: classic CAN, no CAN FD on this bus. */
#ifndef DRONECAN_CANFD_DEFAULT
#define DRONECAN_CANFD_DEFAULT 0
#endif
