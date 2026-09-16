#pragma once

#include <stdint.h>

/* A/B OTA flash map for STM32G0B1CC: 256 KB, 128 pages x 2 KB, dual bank (2 x 128 KB).
 *
 * Dual bank mode (FLASH_OPTR_DUAL_BANK) is required: the running slot erases and programs
 * the bank it does not execute from, so a slot must never cross 0x08020000.
 *
 * Params are a single area outside both slots, so a firmware update never touches them.
 * They live in bank 1: writing them is read-while-write clean while slot A (bank 0) runs and
 * stalls the CPU (~50-70 ms) while slot B runs. Config writes are rare, so that is accepted.
 *
 * bank 0 = 0x08000000 .. 0x0801FFFF, bank 1 = 0x08020000 .. 0x0803FFFF.
 *
 * The whole 256 KB is assigned, there is no unassigned flash left:
 *
 *   0x08000000  boot      16 KB    pages 0..7      bootloader (fixed address)
 *   0x08004000  slot A   112 KB    pages 8..63     image slot in bank 0
 *   0x08020000  slot B   112 KB    pages 64..119   image slot in bank 1
 *   0x0803C000  config    16 KB    pages 120..127  parameters, one shared copy
 *
 * The firmware image must not be linked over the config area: the board linker script
 * (board/stm32g0b1/STM32G0B1xx_FLASH.ld) gives the image 240 KB for that reason.
 *
 * Each slot starts at a bank base and never crosses one, so the running slot can always
 * program the other bank. Slots are equal, so an image that fits A fits B.
 *
 * Config is 8 pages used as a ring of one record per page (dronecan_param_store.h): a save
 * erases the page the next sequence number maps to and programs there, so the record in force
 * survives the erase of its successor. Each save costs one page erase, and the eight pages
 * share the wear a single page would take alone.
 */

#define DRONECAN_FLASH_BASE 0x08000000UL
#define DRONECAN_FLASH_SIZE (256UL * 1024UL)
#define DRONECAN_FLASH_PAGE (2UL * 1024UL)
#define DRONECAN_FLASH_BANK_SIZE (DRONECAN_FLASH_SIZE / 2UL)
#define DRONECAN_FLASH_PAGE_COUNT (DRONECAN_FLASH_SIZE / DRONECAN_FLASH_PAGE)

/* Flash is programmed in 64 bit double words, so no page sized RAM buffer is needed. */
#define DRONECAN_FLASH_PROGRAM_UNIT 8UL

#define DRONECAN_OTA_BOOT_SIZE (16UL * 1024UL)
#define DRONECAN_OTA_SLOT_SIZE (112UL * 1024UL)
#define DRONECAN_OTA_PARAMS_SIZE (16UL * 1024UL)

#define DRONECAN_OTA_BOOT_BASE (DRONECAN_FLASH_BASE)
#define DRONECAN_OTA_SLOT_A_BASE (DRONECAN_FLASH_BASE + DRONECAN_OTA_BOOT_SIZE)
#define DRONECAN_OTA_SLOT_B_BASE (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE)

/* bank: 0 = slot A, 1 = slot B */
#define DRONECAN_OTA_SLOT_BASE(bank) \
    (((bank) == 0U) ? DRONECAN_OTA_SLOT_A_BASE : DRONECAN_OTA_SLOT_B_BASE)

/* Highest address an image (header included) may use in the given slot. */
#define DRONECAN_OTA_SLOT_LIMIT(bank) (DRONECAN_OTA_SLOT_BASE(bank) + DRONECAN_OTA_SLOT_SIZE)

/* Single copy, read and written by every firmware version and by the bootloader. Last pages
 * of bank 1, so it is the tail of the contiguously assigned flash. */
#define DRONECAN_OTA_PARAMS_BASE \
    (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE - DRONECAN_OTA_PARAMS_SIZE)

_Static_assert((DRONECAN_OTA_BOOT_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "boot size must be page aligned");
_Static_assert((DRONECAN_OTA_SLOT_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "slot size must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "params size must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_SIZE >= (8UL * 1024UL)) &&
                   (DRONECAN_OTA_PARAMS_SIZE <= (16UL * 1024UL)),
               "params area must hold several records");
_Static_assert(DRONECAN_OTA_SLOT_A_BASE >= (DRONECAN_FLASH_BASE + DRONECAN_OTA_BOOT_SIZE),
               "slot A must not overlap the bootloader");
_Static_assert(DRONECAN_OTA_SLOT_LIMIT(0) <= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE),
               "slot A must stay inside bank 0");
_Static_assert(DRONECAN_OTA_SLOT_LIMIT(1) <= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE),
               "slot B must stay inside bank 1");
_Static_assert(DRONECAN_OTA_PARAMS_BASE >= DRONECAN_OTA_SLOT_LIMIT(1),
               "params must not overlap slot B");
_Static_assert((DRONECAN_OTA_PARAMS_BASE % DRONECAN_FLASH_PAGE) == 0UL,
               "params base must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE) <=
                   (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE),
               "params must stay inside flash");
_Static_assert(DRONECAN_OTA_PARAMS_BASE >= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE),
               "params must live in bank 1");

/* No unassigned flash: boot | slot A | slot B | params are contiguous and cover everything. */
_Static_assert(DRONECAN_OTA_SLOT_A_BASE == (DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_SIZE),
               "slot A must start right after the bootloader");
_Static_assert(DRONECAN_OTA_SLOT_LIMIT(0) == DRONECAN_OTA_SLOT_B_BASE,
               "slot B must start right after slot A");
_Static_assert(DRONECAN_OTA_SLOT_LIMIT(1) == DRONECAN_OTA_PARAMS_BASE,
               "params must start right after slot B");
_Static_assert((DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE) ==
                   (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE),
               "params must end at the end of flash");
