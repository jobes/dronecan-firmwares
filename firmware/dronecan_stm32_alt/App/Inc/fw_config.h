#pragma once

/* Per firmware DroneCAN configuration, injected into the shared component as
 * DRONECAN_CONFIG_HEADER. dronecan-node/include/dronecan_config.h lists every overridable
 * value with its default; only what differs belongs here. */

/* 0 = unset: the node starts anonymous, asks the DNA allocator for an ID and transmits
 * nothing before it gets one. */
#ifndef DRONECAN_NODE_ID
#define DRONECAN_NODE_ID 0
#endif

#ifndef DRONECAN_NODE_NAME
#define DRONECAN_NODE_NAME "com.inskycore.dronecan_node.static_air_pressure_sensor"
#endif

/* Spelled out despite matching the shared defaults: each firmware bumps its own. */
#ifndef DRONECAN_SW_VERSION_MAJOR
#define DRONECAN_SW_VERSION_MAJOR 0
#endif

#ifndef DRONECAN_SW_VERSION_MINOR
#define DRONECAN_SW_VERSION_MINOR 1
#endif

#ifndef DRONECAN_HW_VERSION_MAJOR
#define DRONECAN_HW_VERSION_MAJOR 0
#endif

#ifndef DRONECAN_HW_VERSION_MINOR
#define DRONECAN_HW_VERSION_MINOR 1
#endif

#ifndef DRONECAN_CANFD_DEFAULT
#define DRONECAN_CANFD_DEFAULT 0
#endif
