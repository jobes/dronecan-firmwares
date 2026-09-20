#pragma once

#include "dronecan_ota_record.h"

/* The state page, the boot region, the parameters and the two banks: what a bootloader reads,
 * copies and flips. A board without a bootloader of its own never includes this file - the
 * platform that does supply it has to define all of it. */
#if !defined(DRONECAN_OTA_STATE_BASE) || !defined(DRONECAN_OTA_STATE_SIZE) ||             \
    !defined(DRONECAN_OTA_OTHER_STATE_BASE) || !defined(DRONECAN_OTA_OTHER_APP_BASE) ||   \
    !defined(DRONECAN_OTA_OTHER_BOOT_BASE) || !defined(DRONECAN_OTA_OTHER_PARAMS_BASE) || \
    !defined(DRONECAN_OTA_APP_BASE) || !defined(DRONECAN_OTA_BOOT_BASE) ||                \
    !defined(DRONECAN_OTA_BOOT_SIZE) || !defined(DRONECAN_OTA_PARAMS_BASE) ||             \
    !defined(DRONECAN_OTA_PARAMS_SIZE)
#error "a bootloader needs the state page, the boot region, the parameters and both banks"
#endif

/* What the bootloader does before it starts the application. The decision itself is pure flash
 * work, so it lives in this pair (this header and the .c next to it) instead of in a bootloader's
 * main: the host tests drive it over an in-memory flash and pin every step, including the power
 * loss in the middle of an install. */

typedef struct
{
    /* The record of the bank the flash base maps to, which is the one that counts. */
    bool (*read)(DroneCanOtaRecord *out);
    /* Programs that record; erases the state page first. */
    bool (*write)(const DroneCanOtaRecord *record);
    /* Erases that state page. */
    bool (*clear)(void);
    /* The same two for the other bank, which is what a flip moves to the flash base. */
    bool (*write_other)(const DroneCanOtaRecord *record);
    bool (*clear_other)(void);
    /* Copies length bytes from source to destination, erasing the destination pages first. Used
     * for the boot region and the parameters, which have to match in both banks before one of
     * them is flipped in. */
    bool (*copy)(uint32_t destination, uint32_t source, uint32_t length);
    /* True when the bank holds a startable image and its CRC-64-WE matches the record. */
    bool (*image_ok)(uint32_t base, uint32_t length, uint64_t crc64);
    /* True when the other bank is the one at the flash base. */
    bool (*swap_enabled)(void);
    /* Sets the swap bit and lets the option bytes reload, which resets the chip: on success this
     * does not return. */
    bool (*swap_set)(bool enable);
} DroneCanOtaBootOps;

/* Brings the flash into the state the application expects and returns, after which the caller
 * jumps into the app region:
 *   - an INSTALL record is checked, the other bank is made bootable and the swap flips to it,
 *   - an unconfirmed image spends one of its boots, and the swap flips back when they are gone,
 *   - a revert request flips back at once,
 *   - with no record nothing happens at all.
 * Safe after any power loss: every step is repeatable from the record, and the flip comes last,
 * once the bank it lands in is complete. */
void dronecan_ota_boot_apply(const DroneCanOtaBootOps *ops);
