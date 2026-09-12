#pragma once

#include <stdint.h>

#include <canard.h>
#include <uavcan.protocol.NodeStatus.h>

#define DRONECAN_HEALTH_OK 0
#define DRONECAN_HEALTH_WARNING 1
#define DRONECAN_HEALTH_ERROR 2
#define DRONECAN_HEALTH_CRITICAL 3

#define DRONECAN_MODE_OPERATIONAL 0
#define DRONECAN_MODE_INITIALIZATION 1
#define DRONECAN_MODE_MAINTENANCE 2
#define DRONECAN_MODE_SOFTWARE_UPDATE 3
#define DRONECAN_MODE_OFFLINE 7

/* Runs from the periodic scheduler, DRONECAN_STATUS_PERIOD_US. */
void dronecan_node_status_publish(void);

void dronecan_node_status_get(struct uavcan_protocol_NodeStatus *out);
void dronecan_node_status_set_health(uint8_t health);
void dronecan_node_status_set_mode(uint8_t mode);
void dronecan_node_status_set_sub_mode(uint8_t sub_mode);
void dronecan_node_status_set_vendor_status_code(uint16_t code);
