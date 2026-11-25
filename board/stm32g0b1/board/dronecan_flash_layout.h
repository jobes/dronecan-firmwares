#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Flash map for STM32G0B1CC (256 KB) and STM32G0B1CE (512 KB), 2 KB pages.
 * DRONECAN_STM32_FLASH_KB selects the device; the default preserves the CC layout.
 * The addresses below illustrate the 256 KB device; CE has 256 KB per bank,
 * a 224 KB app region, config at 0x0803C000 and the other bank at 0x08040000.
 *
 * The board's map: the firmware passes this file to the component as
 * DRONECAN_FLASH_LAYOUT_HEADER, so the parameters, the download and the bootloader all agree on
 * where things are. Another board ships its own file and its own banks or partitions.
 *
 * Both banks carry the same map, DRONECAN_OTA_BANK_OFFSET apart, so either one can be the running
 * one:
 *
 *   0x08000000  boot code  14 KB   pages 0..6      bootloader, at the reset vector
 *   0x08003800  ota state   2 KB   page 7          what the bootloader installed, and what it
 *                                                  has to do on the next boot
 *   0x08004000  app        96 KB   pages 8..55     the image is linked here and executes here
 *   0x0801C000  config     16 KB   pages 56..63    parameters, ring of one record per page
 *
 * The image is linked at the app region, not at the flash base: the bootloader sits at the reset
 * vector and starts it (the application moves SCB->VTOR to its own base). An update downloads
 * into the app region of the *other* bank while the running image keeps working; the bootloader
 * then flips the hardware bank swap (FLASH_OPTR, nSWAP_BANK), which puts that bank at
 * 0x08000000 and makes it what the reset vector runs. One build, no image is ever copied, and a
 * rollback is the same flip back to the bank the previous image still sits in.
 *
 * A flip moves the whole bank, so the bootloader and the parameters of the second bank have to
 * match the running ones: the install copies both across before it flips, which is also what
 * makes the bank an update lands in bootable on its own (boot/dronecan_ota_boot.c).
 *
 * Addresses below the bank offset always mean "the bank I am running in". The erase of the flash
 * is tied to the physical bank instead, and the option byte exchanges which half of the address
 * space that is - hence the two helpers at the end of this file.
 *
 * Config is 8 pages used as a ring of one record per page (dronecan_param_store.h): a save
 * erases the page the next sequence number maps to and programs there, so the record in force
 * survives the erase of its successor. It sits in the bank the image runs from, so a save stalls
 * the CPU (~25 ms per page, 8 pages for an ERASE) - which the store's watchdog widening covers.
 */

#define DRONECAN_FLASH_BASE 0x08000000UL
#ifndef DRONECAN_STM32_FLASH_KB
#define DRONECAN_STM32_FLASH_KB 256
#endif
#if (DRONECAN_STM32_FLASH_KB != 256) && (DRONECAN_STM32_FLASH_KB != 512)
#error "STM32G0B1 OTA supports only 256 KB and 512 KB dual-bank devices"
#endif
#define DRONECAN_FLASH_SIZE (DRONECAN_STM32_FLASH_KB * 1024UL)
#define DRONECAN_FLASH_PAGE (2UL * 1024UL)
#define DRONECAN_FLASH_BANK_SIZE (DRONECAN_FLASH_SIZE / 2UL)
#define DRONECAN_FLASH_PAGE_COUNT (DRONECAN_FLASH_SIZE / DRONECAN_FLASH_PAGE)

/* Flash is programmed in 64 bit double words, so no page sized RAM buffer is needed. */
#define DRONECAN_FLASH_PROGRAM_UNIT 8UL

#define DRONECAN_OTA_BOOT_CODE_SIZE (14UL * 1024UL)
/* The state page is the last page of the boot region: it survives the erase of the image region
 * next to it, and the bootloader never erases the code it runs from. */
#define DRONECAN_OTA_STATE_SIZE (2UL * 1024UL)
#define DRONECAN_OTA_BOOT_SIZE (DRONECAN_OTA_BOOT_CODE_SIZE + DRONECAN_OTA_STATE_SIZE)
#define DRONECAN_OTA_PARAMS_SIZE (16UL * 1024UL)

/* What one bank leaves for the image: the banks carry the same map, so the image runs whichever
 * one it was installed into, and the maximum is what the app region holds. */
#define DRONECAN_OTA_IMAGE_MAX \
    (DRONECAN_FLASH_BANK_SIZE - DRONECAN_OTA_BOOT_SIZE - DRONECAN_OTA_PARAMS_SIZE)

#define DRONECAN_OTA_BANK_OFFSET DRONECAN_FLASH_BANK_SIZE

#define DRONECAN_OTA_BOOT_BASE (DRONECAN_FLASH_BASE)
#define DRONECAN_OTA_STATE_BASE (DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_CODE_SIZE)
#define DRONECAN_OTA_APP_BASE (DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BOOT_SIZE)
#define DRONECAN_OTA_PARAMS_BASE (DRONECAN_OTA_APP_BASE + DRONECAN_OTA_IMAGE_MAX)

/* The same places in the other bank: what a download writes, what an install copies across, and
 * what a rollback goes back to. */
#define DRONECAN_OTA_OTHER_BOOT_BASE (DRONECAN_OTA_BOOT_BASE + DRONECAN_OTA_BANK_OFFSET)
#define DRONECAN_OTA_OTHER_STATE_BASE (DRONECAN_OTA_STATE_BASE + DRONECAN_OTA_BANK_OFFSET)
#define DRONECAN_OTA_OTHER_APP_BASE (DRONECAN_OTA_APP_BASE + DRONECAN_OTA_BANK_OFFSET)
#define DRONECAN_OTA_OTHER_PARAMS_BASE (DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_BANK_OFFSET)

/* One image per app region, and its size is what the layout fixes. */
#define DRONECAN_OTA_APP_SIZE DRONECAN_OTA_IMAGE_MAX

/* Bank arithmetic without the HAL, so a host test can check it. An erase takes the physical bank
 * (FLASH_BANK_1/2), and nSWAP_BANK exchanges which half of the address space that is: bank 2 is
 * the upper half until the swap and the lower one after it. */
static inline uint32_t dronecan_flash_page_number(uint32_t address)
{
    const uint32_t bank_base = (address >= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE))
                                   ? (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE)
                                   : DRONECAN_FLASH_BASE;
    return (address - bank_base) / DRONECAN_FLASH_PAGE;
}

static inline uint32_t dronecan_flash_physical_bank(uint32_t address, bool bank_swap)
{
    const bool upper_half = address >= (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE);
    return (upper_half != bank_swap) ? 2U : 1U;
}

_Static_assert((DRONECAN_OTA_BOOT_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "boot size must be page aligned");
_Static_assert((DRONECAN_OTA_BOOT_CODE_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "boot code size must be page aligned");
_Static_assert(DRONECAN_OTA_STATE_SIZE == DRONECAN_FLASH_PAGE,
               "the update state is exactly one page");
_Static_assert((DRONECAN_OTA_IMAGE_MAX % DRONECAN_FLASH_PAGE) == 0UL,
               "the image region size must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_SIZE % DRONECAN_FLASH_PAGE) == 0UL,
               "params size must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_SIZE >= (8UL * 1024UL)) &&
                   (DRONECAN_OTA_PARAMS_SIZE <= (16UL * 1024UL)),
               "params area must hold several records");

/* Every region starts on a page: an erase is always a whole, single page. */
_Static_assert((DRONECAN_OTA_STATE_BASE % DRONECAN_FLASH_PAGE) == 0UL,
               "the update state page must be page aligned");
_Static_assert((DRONECAN_OTA_APP_BASE % DRONECAN_FLASH_PAGE) == 0UL,
               "the app region must be page aligned");
_Static_assert((DRONECAN_OTA_PARAMS_BASE % DRONECAN_FLASH_PAGE) == 0UL,
               "the params area must be page aligned");
_Static_assert((DRONECAN_OTA_BOOT_BASE % DRONECAN_FLASH_PAGE) == 0UL,
               "the boot region must be page aligned");

/* One bank: boot | app | config, contiguous and covering the bank exactly. No region crosses a
 * bank boundary, because an erase is one bank operation, never two. */
_Static_assert(DRONECAN_OTA_STATE_BASE + DRONECAN_OTA_STATE_SIZE == DRONECAN_OTA_APP_BASE,
               "the app region must start right after the boot region");
_Static_assert(DRONECAN_OTA_PARAMS_BASE == (DRONECAN_OTA_APP_BASE + DRONECAN_OTA_IMAGE_MAX),
               "params must start right after the app region");
_Static_assert((DRONECAN_OTA_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE) ==
                   (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE),
               "boot, app and config must cover one bank");

/* The image maximum is what is left after boot and config, and an install copies the boot region
 * and the config over, so both sizes are part of the update format. */
_Static_assert(DRONECAN_OTA_BOOT_SIZE == (16UL * 1024UL),
               "an install copies the whole boot region, code and state page");
_Static_assert(DRONECAN_OTA_IMAGE_MAX >= (56UL * 1024UL),
               "the image maximum has to leave room on top of today's image");

/* The second bank mirrors the first, so one flip moves the whole map at once. */
_Static_assert(DRONECAN_OTA_OTHER_BOOT_BASE == (DRONECAN_FLASH_BASE + DRONECAN_FLASH_BANK_SIZE),
               "the other bank is the upper half of the flash");
_Static_assert((DRONECAN_OTA_OTHER_PARAMS_BASE + DRONECAN_OTA_PARAMS_SIZE) ==
                   (DRONECAN_FLASH_BASE + DRONECAN_FLASH_SIZE),
               "the other bank must end at the end of the flash");
