#pragma once

/* What the DroneCAN node of this board is made of: the CAN port (FDCAN1), the I2C bus a sensor
 * hangs on (I2C1), the medium the parameters are kept in and the flash an update is downloaded
 * into (the reserved areas of dronecan_flash_layout.h).
 *
 * The application includes this header by that name and names only the macros below, so
 * nothing under a firmware's App directory knows the MCU and the same App sources build on
 * another board. This header and the board's CMakeLists are the only places that name it. */
#include "dronecan_crc64.h"
#include "dronecan_flash_layout.h"
#include "dronecan_ota.h"
#include "dronecan_param_store.h"
#include "dronecan_port.h"
#include "dronecan_port_stm32_fdcan.h"
#include "dronecan_port_stm32_flash.h"
#include "dronecan_port_stm32_i2c.h"
#include "dronecan_port_stm32_ota.h"

/* To dronecan_init() and dronecan_watchdog_start(). */
#define DRONECAN_BOARD_PORT dronecan_port_stm32_fdcan

/* To a sensor driver in the application: the board's I2C1 (PB6/PB7, brought up by
 * MX_I2C1_Init()). */
#define DRONECAN_BOARD_I2C dronecan_i2c_stm32

/* To dronecan_param_store_attach(). */
#define DRONECAN_BOARD_PARAM_MEDIUM dronecan_param_medium_stm32_flash

/* To dronecan_ota_attach_target(): the staging region the download lands in, the state page and
 * the backup region the bootloader works with. */
#define DRONECAN_BOARD_OTA_TARGET dronecan_ota_target_stm32_flash

/* The image this firmware runs from, from the linker script's boundaries
 * (STM32G0B1xx_FLASH.ld). _image_end is the end of the last section the linker loads into FLASH,
 * so the extent is exactly what `objcopy -O binary` writes: the CRC-64-WE of the image reported
 * to the bus (~10 ms for a 45 KB image), and the number of bytes the bootloader keeps in the
 * backup region when an update is about to replace this image. */
extern const uint8_t _image_start[];
extern const uint8_t _image_end[];
#define DRONECAN_BOARD_IMAGE_CRC() \
    dronecan_crc64_we(_image_start, (size_t)(_image_end - _image_start))
#define DRONECAN_BOARD_IMAGE_SIZE() ((uint32_t)(_image_end - _image_start))

/* The vector table offset the board build passes to system_stm32g0xx.c has to be where the app
 * region starts, otherwise the application would answer its interrupts from the bootloader's
 * table. */
_Static_assert((DRONECAN_OTA_APP_BASE - DRONECAN_FLASH_BASE) == 0x4000UL,
               "VECT_TAB_OFFSET in board/stm32g0b1/CMakeLists.txt must match the app region");
