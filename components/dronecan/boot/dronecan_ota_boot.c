#include "dronecan_ota_boot.h"

/* The record of the bank at the flash base is the only one that counts, so every path that ends
 * in a flip prepares the bank it flips to first:
 *
 *   INSTALL     -- check the other bank, copy boot region and parameters over, hand it the
 *                  UNCONFIRMED record                                        --> flip
 *   UNCONFIRMED -- spend one boot, or at zero: clear the other bank's record  --> flip back
 *   REVERT      -- the same flip back, without spending a boot
 *
 * The record stays INSTALL until the own page is cleared, so a boot that dies half way through
 * the preparation repeats the whole step; and the flip comes last, so a power loss around it
 * either leaves this bank running or lands in the other one, whose own record was written before
 * the flip. The source of every copy is the bank that is running, never the one being written. */
void dronecan_ota_boot_apply(const DroneCanOtaBootOps *ops)
{
    DroneCanOtaRecord record;

    if (!ops->read(&record))
    {
        /* A normal boot: no update in progress, the app region holds the image to run. */
        return;
    }

    if (record.state == DRONECAN_OTA_STATE_INSTALL)
    {
        /* Nothing irreversible happens to a download that does not hold up. */
        if (!ops->image_ok(DRONECAN_OTA_OTHER_APP_BASE, record.image_len, record.crc64))
        {
            (void)ops->clear();
            return;
        }

        /* The bank that is flipped in has to be able to boot and to find the parameters. */
        if (!ops->copy(DRONECAN_OTA_OTHER_BOOT_BASE, DRONECAN_OTA_BOOT_BASE,
                       DRONECAN_OTA_BOOT_SIZE) ||
            !ops->copy(DRONECAN_OTA_OTHER_PARAMS_BASE, DRONECAN_OTA_PARAMS_BASE,
                       DRONECAN_OTA_PARAMS_SIZE))
        {
            return;
        }

        DroneCanOtaRecord next;
        next.state = DRONECAN_OTA_STATE_UNCONFIRMED;
        next.image_len = record.image_len;
        next.attempts = DRONECAN_OTA_BOOT_ATTEMPTS;
        next.crc64 = record.crc64;
        if (!ops->write_other(&next))
        {
            return;
        }

        (void)ops->clear();
        (void)ops->swap_set(!ops->swap_enabled());
        return;
    }

    if (record.state == DRONECAN_OTA_STATE_UNCONFIRMED)
    {
        if (record.attempts > 0U)
        {
            record.attempts--;
            (void)ops->write(&record);
            return;
        }
    }
    else if (record.state != DRONECAN_OTA_STATE_REVERT)
    {
        return;
    }

    /* Back to the image that ran before: no record there, so it is trusted again. */
    (void)ops->clear_other();
    (void)ops->clear();
    (void)ops->swap_set(!ops->swap_enabled());
}
