#pragma once

#include "dronecan_port.h"

/* Required: hfdcan1 must be initialized (MX_FDCAN1_Init) before dronecan_init(). */
extern const DroneCanPort dronecan_port_stm32_fdcan;
