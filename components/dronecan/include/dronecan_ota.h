#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>

/* Firmware update over DroneCAN. The node serves uavcan.protocol.file.BeginFirmwareUpdate and
 * then acts as the client of uavcan.protocol.file.Read: it pulls the image from the node that
 * asked for the update (the DroneCAN GUI tool) in 256 byte chunks and writes them into the app
 * region of the other bank. When the whole file has arrived the node records the update and
 * restarts; the bootloader checks it and flips the bank swap over to it (dronecan_ota_boot.c).
 *
 * The download runs in the application, so the bootloader needs no DroneCAN stack at all. The
 * price is the usual one of an application side update: a node whose application does not run
 * cannot be updated over the bus.
 *
 * A freshly installed image is not trusted: it has to prove that it can use the bus
 * (dronecan_ota_confirm()) before it is kept. One that never does is rolled back - the swap
 * flips back to the bank the image it replaced still sits in, untouched. */

/* The flash format, the two banks and the target interface below are shared with the
 * bootloader; everything else here is the application side of the download. */
#include "dronecan_ota_record.h"

/* The flash half, one implementation per platform (port/dronecan_port_<platform>_ota.c). The
 * calls arrive in this order, and begin() has to be cheap: the answer to the update request is
 * queued right after it, so the flash work belongs into write() and commit(). */
typedef struct
{
    /* Called once, before the request is answered. False refuses the update. It must not erase
     * anything: an update that never completes has to leave the running image untouched. */
    bool (*begin)(void);
    /* One received chunk, in ascending order, either at a page boundary or right after the
     * previous chunk. False aborts the update. */
    bool (*write)(uint32_t offset, const uint8_t *data, uint32_t length);
    /* The whole image arrived: record it, so the bootloader installs it on the next boot.
     * image_len is what arrived; the target adds the CRC the bootloader is going to check. */
    bool (*commit)(uint32_t image_len);
    /* The update failed. Never called after a successful commit(). */
    void (*discard)(void);
    /* True when the image in the app region is the one the bootloader installed and may still
     * be rolled back. Read once, from dronecan_init(). */
    bool (*unconfirmed)(void);
    /* The image proved that it can use the bus: drop the rollback information. False when there
     * is nothing to confirm, which includes a download that has not been installed yet. */
    bool (*confirm)(void);
    /* This image did not prove itself: ask for a rollback on the next boot. False when there is
     * nothing to undo. */
    bool (*undo)(void);
} DroneCanOtaTarget;

/* Call it before dronecan_init(); NULL clears the target and makes the node answer every
 * update request with an error. */
void dronecan_ota_attach_target(const DroneCanOtaTarget *target);

/* Reads whether the bootloader installed this image and it is still unconfirmed, and starts the
 * deadline that decides how long it may take to prove itself. Called from dronecan_init(). */
void dronecan_ota_init(void);

/* True from the accepted request until the download ends, successfully or not. */
bool dronecan_ota_in_progress(void);

/* Checks the target and lets it prepare a session. False is answered with ERROR_UNKNOWN. */
bool dronecan_ota_begin(void);

/* Keeps the path and asks the server for the first chunk. Call it after the response with
 * ERROR_OK has been queued, the way the DSDL wants it ("the initiator will get a response
 * immediately, before the update process actually begins"). */
void dronecan_ota_start(uint8_t source_node_id, const uint8_t *path, uint16_t path_len);

/* This image proved that it can use the bus. Called by the core when the allocator hands the
 * node its ID and when a NodeStatus of another node arrives; a no-op unless the bootloader
 * installed this image and it has not been confirmed yet. */
void dronecan_ota_confirm(void);

/* uavcan.protocol.file.BeginFirmwareUpdate request, the service handler of the core. */
void dronecan_file_begin_firmware_update_on_request(CanardInstance *ins, CanardRxTransfer *transfer);

/* uavcan.protocol.file.Read response, the answer to the outstanding chunk request. */
void dronecan_file_read_on_response(CanardInstance *ins, CanardRxTransfer *transfer);

/* Runs the chunk retry timer and the confirm deadline; called from dronecan_spin_once(). */
void dronecan_ota_spin(void);
