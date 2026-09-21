#pragma once

#include "dronecan_i2c.h"

/* I2C1 of this board (Core/Src/i2c.c, brought up by MX_I2C1_Init) as a DroneCanI2c, for
 * DRONECAN_BOARD_I2C. One transfer is given DRONECAN_I2C_STM32_TIMEOUT_MS. */
extern const DroneCanI2c dronecan_i2c_stm32;
