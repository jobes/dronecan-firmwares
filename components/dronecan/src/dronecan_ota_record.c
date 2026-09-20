#include "dronecan_ota_record.h"

/* The record is byte oriented on purpose: the bootloader and every firmware version have to
 * agree on it without depending on a struct layout or on the compiler's alignment rules. */

static uint32_t read_word(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) | ((uint32_t)bytes[2] << 16U) |
           ((uint32_t)bytes[3] << 24U);
}

static void write_word(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8U);
    bytes[2] = (uint8_t)(value >> 16U);
    bytes[3] = (uint8_t)(value >> 24U);
}

void dronecan_ota_record_build(uint8_t *out, const DroneCanOtaRecord *record)
{
    write_word(&out[0], DRONECAN_OTA_RECORD_MAGIC);
    write_word(&out[4], DRONECAN_OTA_RECORD_VERSION);
    write_word(&out[8], record->state);
    write_word(&out[12], record->image_len);
    write_word(&out[16], record->attempts);
    write_word(&out[20], (uint32_t)record->crc64);
    write_word(&out[24], (uint32_t)(record->crc64 >> 32U));
}

static bool length_fits(uint32_t length)
{
    return (length > 0U) && (length <= DRONECAN_OTA_IMAGE_MAX);
}

bool dronecan_ota_record_parse(const uint8_t *page, DroneCanOtaRecord *out)
{
    if ((read_word(&page[0]) != DRONECAN_OTA_RECORD_MAGIC) ||
        (read_word(&page[4]) != DRONECAN_OTA_RECORD_VERSION))
    {
        return false;
    }

    out->state = read_word(&page[8]);
    out->image_len = read_word(&page[12]);
    out->attempts = read_word(&page[16]);
    out->crc64 = (uint64_t)read_word(&page[20]) | ((uint64_t)read_word(&page[24]) << 32U);

    switch (out->state)
    {
    case DRONECAN_OTA_STATE_INSTALL:
        return length_fits(out->image_len);
    case DRONECAN_OTA_STATE_UNCONFIRMED:
        return length_fits(out->image_len) && (out->attempts <= DRONECAN_OTA_BOOT_ATTEMPTS);
    case DRONECAN_OTA_STATE_REVERT:
        return true;
    default:
        return false;
    }
}
