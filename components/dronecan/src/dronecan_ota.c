#include "dronecan_ota.h"

#include <string.h>

#include "dronecan.h"
#include "msgs/msg_file_read.h"
#include "msgs/msg_node_status.h"

/* One session at a time, driven by the core's spin: a request for the next chunk goes out as
 * soon as the previous chunk arrived, or again when the answer did not come within the timeout.
 * A repeated request is harmless: the answer to the earlier one carries the earlier transfer id
 * and libcanard drops it before it reaches us, so a chunk is never written twice.
 *
 * The second half of the file is the probation an installed image runs under: it has to prove
 * that it can use the bus before the image it replaced may be dropped, see dronecan_ota_confirm()
 * and the confirm deadline in dronecan_ota_spin(). */

static const DroneCanOtaTarget *s_target;

static bool s_active;
static bool s_waiting; /* a request is out, the timer below applies */
static uint8_t s_client_node_id;
static uint8_t s_path[DRONECAN_OTA_PATH_MAX];
static uint16_t s_path_len;
static uint32_t s_offset;
static uint8_t s_transfer_id;
static uint32_t s_attempts;
static uint64_t s_deadline_us;

/* Probation of the running image. Only set when the bootloader installed it, so a firmware
 * flashed over the debugger and one that already confirmed pay nothing for this. */
static bool s_unconfirmed;
static uint64_t s_confirm_deadline_us;

/* The decoder copies out of the transfer, which is gone afterwards, so the response lives here
 * (260 B: the error plus a 256 byte chunk). */
static struct uavcan_protocol_file_ReadResponse s_response;

void dronecan_ota_attach_target(const DroneCanOtaTarget *target)
{
    s_target = target;
}

void dronecan_ota_init(void)
{
    /* A fresh init starts without a session, whatever the previous one left behind. */
    s_active = false;
    s_waiting = false;
    s_attempts = 0U;
    s_offset = 0U;
    s_client_node_id = CANARD_BROADCAST_NODE_ID;

    s_unconfirmed =
        (s_target != NULL) && (s_target->unconfirmed != NULL) && s_target->unconfirmed();
    s_confirm_deadline_us = dronecan_micros() + DRONECAN_OTA_CONFIRM_TIMEOUT_US;
}

bool dronecan_ota_in_progress(void)
{
    return s_active;
}

static void session_clear(void)
{
    s_active = false;
    s_waiting = false;
    s_attempts = 0U;
    (void)dronecan_client_clear_response(s_client_node_id, UAVCAN_PROTOCOL_FILE_READ_RESPONSE_ID);
}

/* Ends a session that did not commit anything: the download is abandoned, the node goes
 * back to its normal mode and the server learns about the failure by not being asked again. */
static void session_fail(void)
{
    if ((s_target != NULL) && (s_target->discard != NULL))
    {
        s_target->discard();
    }
    session_clear();
    dronecan_node_status_set_mode(DRONECAN_MODE_OPERATIONAL);
}

static bool request_chunk(void)
{
    /* The transfer id the request is about to carry: libcanard increments the counter behind
     * inout_transfer_id, so the answer echoes the value read here. Armed before the request
     * leaves, so an answer that arrives on the next spin pass is accepted. */
    if (!dronecan_client_expect_response(s_client_node_id, UAVCAN_PROTOCOL_FILE_READ_RESPONSE_ID,
                                         UAVCAN_PROTOCOL_FILE_READ_RESPONSE_SIGNATURE,
                                         s_transfer_id, dronecan_file_read_on_response))
    {
        return false;
    }
    if (dronecan_file_read_request(s_client_node_id, s_offset, s_path, s_path_len,
                                   &s_transfer_id) < 0)
    {
        return false;
    }

    s_attempts++;
    s_waiting = true;
    s_deadline_us = dronecan_micros() + DRONECAN_OTA_REQUEST_TIMEOUT_US;
    return true;
}

bool dronecan_ota_begin(void)
{
    if ((s_target == NULL) || (s_target->begin == NULL))
    {
        return false;
    }
    return s_target->begin();
}

void dronecan_ota_start(uint8_t source_node_id, const uint8_t *path, uint16_t path_len)
{
    memcpy(s_path, path, path_len);
    s_path_len = path_len;
    s_client_node_id = source_node_id;
    s_offset = 0U;
    s_attempts = 0U;
    s_transfer_id = 0U;
    s_waiting = false;
    s_active = true;

    /* While the image is loading the node is not operational any more (the DSDL asks for
     * MODE_SOFTWARE_UPDATE), and it keeps publishing that on NodeStatus until the reset. */
    dronecan_node_status_set_mode(DRONECAN_MODE_SOFTWARE_UPDATE);

    if (!request_chunk())
    {
        session_fail();
    }
}

/* The whole file arrived: record it and reset. The mode stays SOFTWARE_UPDATE until the reset,
 * so the server does not see the node claim to be operational again. */
static void session_finish(void)
{
    const uint32_t image_len = s_offset;

    session_clear();

    if ((s_target->commit == NULL) || !s_target->commit(image_len))
    {
        session_fail();
        return;
    }
    dronecan_request_restart();
}

void dronecan_ota_confirm(void)
{
    if (!s_unconfirmed)
    {
        return;
    }
    /* The image is kept from here on, whatever happens to it later. */
    s_unconfirmed = false;
    if (s_target->confirm != NULL)
    {
        (void)s_target->confirm();
    }
}

void dronecan_file_read_on_response(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;

    if (!s_active)
    {
        return;
    }
    /* An answer ends the request it answers, so the budget in dronecan_ota_spin() counts the
     * requests of the outstanding one: without this reset, a download dies on the first slow
     * answer that follows DRONECAN_OTA_REQUEST_ATTEMPTS chunks. */
    s_attempts = 0U;
    s_waiting = false;

    if (!dronecan_file_read_response_decode(transfer, &s_response))
    {
        session_fail();
        return;
    }
    if (s_response.error.value != UAVCAN_PROTOCOL_FILE_ERROR_OK)
    {
        session_fail();
        return;
    }

    const uint16_t len = s_response.data.len;
    /* Less than a full chunk is the end of the file, an empty one included: the DSDL's two
     * outcomes of a successful read. */
    if (len == 0U)
    {
        session_finish();
        return;
    }
    if (!s_target->write(s_offset, s_response.data.data, len))
    {
        session_fail();
        return;
    }

    s_offset += len;
    if (len < (uint16_t)sizeof(s_response.data.data))
    {
        session_finish();
        return;
    }
    if (!request_chunk())
    {
        session_fail();
    }
}

void dronecan_ota_spin(void)
{
    if (s_unconfirmed)
    {
        /* Not while a download runs: a node that answered an update request has already shown
         * that it hears the bus, and the download ends with a restart of its own. */
        if (!s_active && (dronecan_micros() >= s_confirm_deadline_us))
        {
            s_unconfirmed = false;
            /* A false here means the record is not an unconfirmed one any more (a download
             * replaced it, for instance): then this image is not on probation and keeps
             * running. */
            if ((s_target->undo != NULL) && s_target->undo())
            {
                dronecan_request_restart();
            }
        }
    }

    if (!s_active || !s_waiting)
    {
        return;
    }
    /* The transfer deadline is 1 s and the request timeout is no shorter, so a request that is
     * still in the TX queue is never retried behind itself. */
    if (dronecan_micros() < s_deadline_us)
    {
        return;
    }
    if (s_attempts >= DRONECAN_OTA_REQUEST_ATTEMPTS)
    {
        session_fail();
        return;
    }
    if (!request_chunk())
    {
        session_fail();
    }
}
