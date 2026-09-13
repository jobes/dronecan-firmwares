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

/* Boots on classic CAN: the bus is classic until something asks otherwise. The FD
 * capability stays compiled in (CANARD_ENABLE_CANFD=1, the build default), so
 * dronecan_set_canfd(true) switches the next transfer to FD frames - a per frame flag,
 * no re-init. Building with -DDRONECAN_CANFD=OFF removes the switch for good. */
#ifndef DRONECAN_CANFD_DEFAULT
#define DRONECAN_CANFD_DEFAULT 0
#endif
