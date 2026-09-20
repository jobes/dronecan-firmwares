#pragma once

#include <stdbool.h>
#include <stdint.h>

/* The flash side of a firmware update: the record an image and a bootloader exchange, and the
 * image length it carries. dronecan_ota.h is the protocol side (the download), dronecan_ota_boot.h
 * the bootloader's decisions; this header is the format they share, free of canard and of any HAL
 * so a bootloader can include exactly this. The layout comes from the board, the file the build
 * points DRONECAN_FLASH_LAYOUT_HEADER at. */
#if !defined(DRONECAN_FLASH_LAYOUT_HEADER)
#error "point DRONECAN_FLASH_LAYOUT_HEADER at the board's flash layout header"
#endif
#include DRONECAN_FLASH_LAYOUT_HEADER

/* Only the image size it validates is needed here; the addresses a bootloader erases and flips
 * are checked in dronecan_ota_boot.h, which is the file that uses them. */
#if !defined(DRONECAN_OTA_IMAGE_MAX)
#error "the flash layout must define DRONECAN_OTA_IMAGE_MAX"
#endif

/* What the record asks for:
 *   INSTALL     the application downloaded an image into the other bank: the bootloader has to
 *               check it, make that bank bootable and flip the swap over to it
 *   UNCONFIRMED the image was flipped in and may still be rolled back; it is kept once the
 *               application confirms itself, and the bootloader flips back when it does not
 *   REVERT      the running image asked for the rollback itself (confirm deadline), so the
 *               bootloader flips back without spending another boot
 * The record that counts is the one in the bank the flash base maps to: the application writes
 * its own, the bootloader writes the one of the bank it is about to flip to. */
#define DRONECAN_OTA_STATE_INSTALL 1U
#define DRONECAN_OTA_STATE_UNCONFIRMED 2U
#define DRONECAN_OTA_STATE_REVERT 3U

/* Boots an unconfirmed image gets before it is rolled back. One is the boot the install itself
 * leads to, so the image is replaced after this many starts without a confirmation. */
#ifndef DRONECAN_OTA_BOOT_ATTEMPTS
#define DRONECAN_OTA_BOOT_ATTEMPTS 3U
#endif

/* The record in the state page, little endian byte by byte, 28 bytes: magic, format version and
 * the three fields below. An erased page reads 0xFF and fails the magic check, so "no record"
 * and "damaged record" are the same, harmless answer - the bootloader boots the image it has. */
#define DRONECAN_OTA_RECORD_MAGIC 0x41544F44UL /* "DOTA" in flash order */
#define DRONECAN_OTA_RECORD_VERSION 2UL
#define DRONECAN_OTA_RECORD_SIZE 28U

typedef struct
{
    uint32_t state;
    /* Bytes of the image in the other bank: what an install validates and what it flips to. */
    uint32_t image_len;
    /* Boots left before a rollback, UNCONFIRMED only. 0 means "flip back now". */
    uint32_t attempts;
    /* CRC-64-WE of that image (dronecan_crc64.h), so a bad download is caught before the flip
     * that makes it the running image. */
    uint64_t crc64;
} DroneCanOtaRecord;

/* Serializes the record into out, DRONECAN_OTA_RECORD_SIZE bytes. */
void dronecan_ota_record_build(uint8_t *out, const DroneCanOtaRecord *record);

/* False when the page holds no usable record: no magic, another version, an unknown state or a
 * length that does not fit the region it describes. The caller then boots what it has. */
bool dronecan_ota_record_parse(const uint8_t *page, DroneCanOtaRecord *out);
