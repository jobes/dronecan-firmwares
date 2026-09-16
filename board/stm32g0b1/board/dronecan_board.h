#pragma once

/* What the DroneCAN node of this board is made of: the CAN port (FDCAN1) and the medium the
 * parameters are kept in (the reserved flash area, dronecan_flash_layout.h).
 *
 * The application includes this header by that name and names only the two macros below, so
 * nothing under a firmware's App directory knows the MCU and the same App sources build on
 * another board. This header and the board's CMakeLists are the only places that name it. */
#include "dronecan_param_store.h"
#include "dronecan_port.h"
#include "dronecan_port_stm32_fdcan.h"
#include "dronecan_port_stm32_flash.h"

/* To dronecan_init() and dronecan_watchdog_start(). */
#define DRONECAN_BOARD_PORT dronecan_port_stm32_fdcan

/* To dronecan_param_store_attach(). */
#define DRONECAN_BOARD_PARAM_MEDIUM dronecan_param_medium_stm32_flash
