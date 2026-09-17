#pragma once

/* What the DroneCAN node of this board is made of: the CAN port (FDCAN1) and the medium the
 * parameters are kept in (the reserved flash area, dronecan_flash_layout.h).
 *
 * The application includes this header by that name and names only the macros below, so
 * nothing under a firmware's App directory knows the MCU and the same App sources build on
 * another board. This header and the board's CMakeLists are the only places that name it. */
#include "dronecan_crc64.h"
#include "dronecan_param_store.h"
#include "dronecan_port.h"
#include "dronecan_port_stm32_fdcan.h"
#include "dronecan_port_stm32_flash.h"

/* To dronecan_init() and dronecan_watchdog_start(). */
#define DRONECAN_BOARD_PORT dronecan_port_stm32_fdcan

/* To dronecan_param_store_attach(). */
#define DRONECAN_BOARD_PARAM_MEDIUM dronecan_param_medium_stm32_flash

/* To dronecan_fw_info_set_image_crc(): CRC-64-WE over the image in flash, from the linker
 * script's boundaries (STM32G0B1xx_FLASH.ld). ~10 ms for a 45 KB image. */
extern const uint8_t _image_start[];
extern const uint8_t _image_end[];
#define DRONECAN_BOARD_IMAGE_CRC() dronecan_crc64_we(_image_start, (size_t)(_image_end - _image_start))
