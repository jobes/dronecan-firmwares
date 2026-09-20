#include "dronecan_port_stm32_ota.h"

#include <string.h>

#include "dronecan_config.h"
#include "dronecan_crc64.h"
#include "dronecan_flash_stm32.h"
#include "dronecan_iwdg_stm32.h"
#include "dronecan_ota_record.h"
#include "stm32g0xx_hal.h"

/* The protocol side of an update (the state machine, the file.Read client, the confirm deadline)
 * is the core's, see dronecan_ota.c. This file is only the flash half: the app region of the
 * other bank is programmed as the image arrives, and the state page of this bank carries the
 * record that tells the bootloader what to do on the next boot (dronecan_ota_boot.c).
 *
 * The record is also read back here: whether this image was flipped in and whether it is still
 * on probation are flash questions, and so are the two answers that change it. */

/* A page erase blocks the main loop in HAL_FLASHEx_Erase() (~25 ms), which cannot kick the
 * watchdog, so every operation widens it the way the parameter medium does. One operation is
 * one page at most, so the 4 s window is the medium's, not the download's. */
#define DRONECAN_OTA_FLASH_WATCHDOG_TIMEOUT_MS 4000U

static const uint8_t *state_page(void)
{
    return (const uint8_t *)DRONECAN_OTA_STATE_BASE;
}

static bool read_record(DroneCanOtaRecord *out)
{
    return dronecan_ota_record_parse(state_page(), out);
}

static bool write_record(const DroneCanOtaRecord *record)
{
    uint8_t bytes[DRONECAN_OTA_RECORD_SIZE];
    dronecan_ota_record_build(bytes, record);

    dronecan_iwdg_rearm_ms(DRONECAN_OTA_FLASH_WATCHDOG_TIMEOUT_MS);
    bool ok = HAL_FLASH_Unlock() == HAL_OK;
    if (ok)
    {
        ok = dronecan_flash_erase_page(DRONECAN_OTA_STATE_BASE);
    }
    if (ok)
    {
        ok = dronecan_flash_program(DRONECAN_OTA_STATE_BASE, bytes, sizeof(bytes));
    }

    (void)HAL_FLASH_Lock();
    dronecan_iwdg_rearm_ms(DRONECAN_WATCHDOG_TIMEOUT_MS);
    return ok;
}

/* Nothing to prepare: the other bank is erased page by page as the image arrives, so a download
 * that never completes costs only the pages it already wrote, and the running image is never
 * touched. */
static bool target_begin(void)
{
    return true;
}

static bool target_write(uint32_t offset, const uint8_t *data, uint32_t length)
{
    if ((offset + length) > DRONECAN_OTA_IMAGE_MAX)
    {
        return false;
    }

    const uint32_t address = DRONECAN_OTA_OTHER_APP_BASE + offset;

    dronecan_iwdg_rearm_ms(DRONECAN_OTA_FLASH_WATCHDOG_TIMEOUT_MS);
    bool ok = HAL_FLASH_Unlock() == HAL_OK;

    /* The core writes the stream in order, so a chunk that starts at a page boundary is the
     * first one of that page and the erase belongs in front of it. A chunk that starts in the
     * middle of the page only ever follows one that was written before it. */
    if (ok && ((offset % DRONECAN_FLASH_PAGE) == 0U))
    {
        ok = dronecan_flash_erase_page(address);
    }
    if (ok)
    {
        ok = dronecan_flash_program(address, data, length);
    }

    (void)HAL_FLASH_Lock();
    dronecan_iwdg_rearm_ms(DRONECAN_WATCHDOG_TIMEOUT_MS);
    return ok;
}

/* The image is complete: hand it to the bootloader. Nothing here changes the running image - the
 * record is a request, and the flip that installs it is the bootloader's on the next boot. The
 * CRC is computed over what the download actually wrote, so the bootloader checks the flash and
 * not the bus. */
static bool target_commit(uint32_t image_len)
{
    if ((image_len == 0U) || (image_len > DRONECAN_OTA_IMAGE_MAX))
    {
        return false;
    }

    DroneCanOtaRecord record;
    memset(&record, 0, sizeof(record));
    record.state = DRONECAN_OTA_STATE_INSTALL;
    record.image_len = image_len;
    record.crc64 = dronecan_crc64_we((const uint8_t *)DRONECAN_OTA_OTHER_APP_BASE, image_len);
    return write_record(&record);
}

/* An update that failed leaves the other bank half written, which is harmless: without a record
 * in the state page the bootloader never flips over to it. */
static void target_discard(void)
{
}

static bool target_unconfirmed(void)
{
    DroneCanOtaRecord record;
    return read_record(&record) && (record.state == DRONECAN_OTA_STATE_UNCONFIRMED);
}

/* Clears the record: the image is kept and the bank it replaced may be written over by the next
 * download. Only an unconfirmed record is ours to clear - an install one belongs to an update
 * that is waiting to be flipped in, and erasing it would cancel that update. */
static bool target_confirm(void)
{
    DroneCanOtaRecord record;
    if (!read_record(&record) || (record.state != DRONECAN_OTA_STATE_UNCONFIRMED))
    {
        return false;
    }

    dronecan_iwdg_rearm_ms(DRONECAN_OTA_FLASH_WATCHDOG_TIMEOUT_MS);
    bool ok = HAL_FLASH_Unlock() == HAL_OK;
    if (ok)
    {
        ok = dronecan_flash_erase_page(DRONECAN_OTA_STATE_BASE);
    }
    (void)HAL_FLASH_Lock();
    dronecan_iwdg_rearm_ms(DRONECAN_WATCHDOG_TIMEOUT_MS);
    return ok;
}

/* Turns the probation into a revert request, which the bootloader obeys on the next boot.
 * False when the record is not ours any more, i.e. when an update replaced it: then this image
 * is not on probation and keeps running. */
static bool target_undo(void)
{
    DroneCanOtaRecord record;
    if (!read_record(&record) || (record.state != DRONECAN_OTA_STATE_UNCONFIRMED))
    {
        return false;
    }

    record.state = DRONECAN_OTA_STATE_REVERT;
    return write_record(&record);
}

const DroneCanOtaTarget dronecan_ota_target_stm32_flash = {
    .begin = target_begin,
    .write = target_write,
    .commit = target_commit,
    .discard = target_discard,
    .unconfirmed = target_unconfirmed,
    .confirm = target_confirm,
    .undo = target_undo,
};
