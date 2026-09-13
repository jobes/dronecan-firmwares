#pragma once

#include <stdint.h>

#include <canard.h>
#include <uavcan.protocol.NodeStatus.h>

/* NodeStatus.health (uavcan.protocol.NodeStatus, uint2): severity of a fault. All 4 values
 * are defined, so the field is saturated: WARNING means degraded but still operating,
 * CRITICAL means the node is not usable any more and needs intervention. */
#define DRONECAN_HEALTH_OK 0       /* Functioning properly. */
#define DRONECAN_HEALTH_WARNING 1  /* A critical parameter is out of range, or a minor failure. */
#define DRONECAN_HEALTH_ERROR 2    /* Major failure. */
#define DRONECAN_HEALTH_CRITICAL 3 /* Fatal malfunction. */

/* NodeStatus.mode (uint3): current lifecycle state. Values 4..6 are reserved. OFFLINE is
 * announced before a shutdown so peers need not wait OFFLINE_TIMEOUT_MS (3 s) to see it. */
#define DRONECAN_MODE_OPERATIONAL 0     /* Normal operating mode. */
#define DRONECAN_MODE_INITIALIZATION 1  /* Entered immediately after startup, until ready. */
#define DRONECAN_MODE_MAINTENANCE 2     /* Calibration, bootloader running, etc. */
#define DRONECAN_MODE_SOFTWARE_UPDATE 3 /* New firmware is being loaded. */
#define DRONECAN_MODE_OFFLINE 7         /* The node is about to shut down, not available. */

/* Runs from the periodic scheduler, DRONECAN_STATUS_PERIOD_US. */
void dronecan_node_status_publish(void);

void dronecan_node_status_get(struct uavcan_protocol_NodeStatus *out);
void dronecan_node_status_set_health(uint8_t health);
void dronecan_node_status_set_mode(uint8_t mode);
void dronecan_node_status_set_vendor_status_code(uint16_t code);
