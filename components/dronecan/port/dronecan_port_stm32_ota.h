#pragma once

#include "dronecan_ota.h"

/* Firmware update storage of this board: the app region of the other bank plus the state page of
 * the board's flash map (board/stm32g0b1/board/dronecan_flash_layout.h), for
 * dronecan_ota_attach_target(). */
extern const DroneCanOtaTarget dronecan_ota_target_stm32_flash;
