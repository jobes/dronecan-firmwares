#include "unity.h"

#include <string.h>

#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.file.BeginFirmwareUpdate_req.h>
#include <uavcan.protocol.file.BeginFirmwareUpdate_res.h>
#include <uavcan.protocol.file.Read_req.h>
#include <uavcan.protocol.file.Read_res.h>

#include "dronecan.h"
#include "dronecan_crc64.h"
#include "dronecan_ota.h"
#include "fake_port.h"
#include "msgs/msg_node_status.h"

#define PEER_NODE_ID 120

/* What the fake application reports about itself, and what the fake file server serves. */
#define APP_IMAGE_LEN 4096U
#define FW_IMAGE_LEN 1000U
#define PATH_NAME "ias.bin"

/* Wire vectors produced by the reference implementation, dronecan 1.0.27:
 *   dronecan.load_dsdl('DSDL/uavcan'); dronecan.uavcan.protocol.file.Read.Request(offset=0,
 *   path=dronecan.uavcan.protocol.file.Path(path='ias.bin'))
 *   bytes from the bit string of _pack()
 * The python packer applies the tail array optimization, so the vectors are the classic
 * (tao = true) form. Comparing bytes both ways is what keeps the generated codec honest about
 * the 40 bit offset and about the path that has no length byte in front of it. */

/* k_ref_read_req_0: 12 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_req_0[12] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x69,
                                             0x61, 0x73, 0x2E, 0x62, 0x69, 0x6E};

/* k_ref_read_req_256: 12 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_req_256[12] = {0x00, 0x01, 0x00, 0x00, 0x00, 0x69,
                                               0x61, 0x73, 0x2E, 0x62, 0x69, 0x6E};

/* k_ref_read_req_long_path: 28 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_req_long_path[28] = {
    0x00, 0x00, 0x01, 0x00, 0x00, 0x64, 0x72, 0x6F, 0x6E, 0x65, 0x63, 0x61, 0x6E, 0x5F,
    0x73, 0x74, 0x6D, 0x33, 0x32, 0x5F, 0x62, 0x6F, 0x6F, 0x74, 0x2E, 0x62, 0x69, 0x6E};

/* k_ref_read_res_three: 5 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_res_three[5] = {0x00, 0x00, 0xAA, 0xBB, 0xCC};

/* k_ref_read_res_not_found: 2 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_res_not_found[2] = {0x02, 0x00};

/* k_ref_read_res_empty_eof: 2 B, dronecan 1.0.27 */
static const uint8_t k_ref_read_res_empty_eof[2] = {0x00, 0x00};

/* k_ref_begin_req: 8 B, dronecan 1.0.27 */
static const uint8_t k_ref_begin_req[8] = {0x78, 0x69, 0x61, 0x73, 0x2E, 0x62, 0x69, 0x6E};

/* k_ref_begin_res_ok: 1 B, dronecan 1.0.27 */
static const uint8_t k_ref_begin_res_ok[1] = {0x00};

/* k_ref_begin_res_in_progress: 33 B, dronecan 1.0.27 */
static const uint8_t k_ref_begin_res_in_progress[33] = {
    0x02, 0x61, 0x6E, 0x20, 0x75, 0x70, 0x64, 0x61, 0x74, 0x65, 0x20, 0x69, 0x73, 0x20, 0x61, 0x6C,
    0x72, 0x65, 0x61, 0x64, 0x79, 0x20, 0x69, 0x6E, 0x20, 0x70, 0x72, 0x6F, 0x67, 0x72, 0x65, 0x73,
    0x73};

/* --------------------------------------------------------------------------------------------- */
/* The target under test: an in-memory other bank and the record the bootloader would read. */

static uint8_t s_staging[DRONECAN_OTA_IMAGE_MAX];
static uint32_t s_written;
static DroneCanOtaRecord s_record;
static bool s_record_present;

static uint32_t s_begin_calls;
static uint32_t s_commit_calls;
static uint32_t s_discard_calls;
static uint32_t s_confirm_calls;
static uint32_t s_undo_calls;
static bool s_begin_ok;
static bool s_write_ok;
static bool s_commit_ok;

static bool target_begin(void)
{
    s_begin_calls++;
    return s_begin_ok;
}

static bool target_write(uint32_t offset, const uint8_t *data, uint32_t length)
{
    if (!s_write_ok || (offset != s_written) || ((offset + length) > sizeof(s_staging)))
    {
        return false;
    }
    memcpy(&s_staging[offset], data, length);
    s_written += length;
    return true;
}

static bool target_commit(uint32_t image_len)
{
    s_commit_calls++;
    if (!s_commit_ok || (image_len == 0U))
    {
        return false;
    }

    memset(&s_record, 0, sizeof(s_record));
    s_record.state = DRONECAN_OTA_STATE_INSTALL;
    s_record.image_len = image_len;
    s_record.crc64 = dronecan_crc64_we(s_staging, image_len);
    s_record_present = true;
    return true;
}

static void target_discard(void)
{
    s_discard_calls++;
}

static bool target_unconfirmed(void)
{
    return s_record_present && (s_record.state == DRONECAN_OTA_STATE_UNCONFIRMED);
}

static bool target_confirm(void)
{
    s_confirm_calls++;
    if (!target_unconfirmed())
    {
        return false;
    }
    s_record_present = false;
    return true;
}

static bool target_undo(void)
{
    s_undo_calls++;
    if (!target_unconfirmed())
    {
        return false;
    }
    s_record.state = DRONECAN_OTA_STATE_REVERT;
    return true;
}

static const DroneCanOtaTarget s_target = {
    .begin = target_begin,
    .write = target_write,
    .commit = target_commit,
    .discard = target_discard,
    .unconfirmed = target_unconfirmed,
    .confirm = target_confirm,
    .undo = target_undo,
};

/* --------------------------------------------------------------------------------------------- */
/* The peer: the DroneCAN GUI tool's file server, plus the response side of BeginFirmwareUpdate. */

static CanardInstance s_peer;
/* A 256 byte chunk is a 38 frame transfer, so the file server needs a pool that can queue it. */
static uint8_t s_peer_pool[16384];

static uint8_t s_image[FW_IMAGE_LEN + 64U];
static uint32_t s_image_len;
static uint16_t s_read_requests;
static uint32_t s_last_offset;
static char s_last_path[64];
static uint16_t s_last_path_len;
static bool s_answer_requests;
static bool s_answer_not_found;

static bool s_got_begin_response;
static struct uavcan_protocol_file_BeginFirmwareUpdateResponse s_begin_response;

static bool peer_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                        CanardTransferType transfer_type, uint8_t source_node_id)
{
    (void)ins;
    (void)source_node_id;

    if ((transfer_type == CanardTransferTypeRequest) &&
        (data_type_id == UAVCAN_PROTOCOL_FILE_READ_REQUEST_ID))
    {
        *out_signature = UAVCAN_PROTOCOL_FILE_READ_REQUEST_SIGNATURE;
        return true;
    }
    if ((transfer_type == CanardTransferTypeResponse) &&
        (data_type_id == UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID))
    {
        *out_signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_SIGNATURE;
        return true;
    }
    return false;
}

/* The file server of the reference tool: answer with up to 256 bytes from the requested offset.
 * A request past the end of the file answers with an empty array, which is the DSDL's way of
 * saying "end of file". */
static void peer_send_read_response(CanardRxTransfer *request)
{
    static uint8_t payload[UAVCAN_PROTOCOL_FILE_READ_RESPONSE_MAX_SIZE];
    struct uavcan_protocol_file_ReadResponse response;
    memset(&response, 0, sizeof(response));

    if (s_last_offset < s_image_len)
    {
        uint32_t remaining = s_image_len - s_last_offset;
        if (remaining > 256U)
        {
            remaining = 256U;
        }
        response.data.len = (uint16_t)remaining;
        memcpy(response.data.data, &s_image[s_last_offset], remaining);
    }

    const uint32_t len =
        uavcan_protocol_file_ReadResponse_encode(&response, payload, request->tao);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeResponse;
    transfer.data_type_signature = UAVCAN_PROTOCOL_FILE_READ_RESPONSE_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_FILE_READ_RESPONSE_ID;
    transfer.inout_transfer_id = &request->transfer_id;
    transfer.priority = request->priority;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
#if CANARD_ENABLE_CANFD
    transfer.canfd = request->canfd;
#endif
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = request->tao;
#endif

    (void)canardRequestOrRespondObj(&s_peer, request->source_node_id, &transfer);
}

/* A file the server cannot read: the session has to end without a record. */
static void peer_send_read_not_found(CanardRxTransfer *request)
{
    static uint8_t payload[UAVCAN_PROTOCOL_FILE_READ_RESPONSE_MAX_SIZE];
    struct uavcan_protocol_file_ReadResponse response;
    memset(&response, 0, sizeof(response));
    response.error.value = UAVCAN_PROTOCOL_FILE_ERROR_NOT_FOUND;

    const uint32_t len =
        uavcan_protocol_file_ReadResponse_encode(&response, payload, request->tao);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeResponse;
    transfer.data_type_signature = UAVCAN_PROTOCOL_FILE_READ_RESPONSE_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_FILE_READ_RESPONSE_ID;
    transfer.inout_transfer_id = &request->transfer_id;
    transfer.priority = request->priority;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
#if CANARD_ENABLE_CANFD
    transfer.canfd = request->canfd;
#endif
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = request->tao;
#endif

    (void)canardRequestOrRespondObj(&s_peer, request->source_node_id, &transfer);
}

static void peer_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    if (transfer->data_type_id == UAVCAN_PROTOCOL_FILE_READ_REQUEST_ID)
    {
        struct uavcan_protocol_file_ReadRequest request;
        memset(&request, 0, sizeof(request));
        const bool broken = uavcan_protocol_file_ReadRequest_decode(transfer, &request);

        s_read_requests++;
        if (!broken)
        {
            s_last_offset = (uint32_t)request.offset;
            s_last_path_len = request.path.path.len;
            if (s_last_path_len > ((uint16_t)sizeof(s_last_path) - 1U))
            {
                s_last_path_len = (uint16_t)sizeof(s_last_path) - 1U;
            }
            memcpy(s_last_path, request.path.path.data, s_last_path_len);
            s_last_path[s_last_path_len] = '\0';
        }

        /* Release before answering: the response is queued in the same memory pool. */
        canardReleaseRxTransferPayload(ins, transfer);

        if (s_answer_not_found && !broken)
        {
            peer_send_read_not_found(transfer);
        }
        else if (s_answer_requests && !broken)
        {
            peer_send_read_response(transfer);
        }
        return;
    }

    if (transfer->data_type_id == UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID)
    {
        memset(&s_begin_response, 0, sizeof(s_begin_response));
        s_got_begin_response =
            !uavcan_protocol_file_BeginFirmwareUpdateResponse_decode(transfer, &s_begin_response);
    }

    canardReleaseRxTransferPayload(ins, transfer);
}

/* Frames on their way from the peer to the node. A chunk response does not fit the node's RX
 * ring at once, and on a real bus it would not have to: the frames arrive one by one while the
 * main loop drains the ring in bursts. Handing them over in bursts of the same size is what
 * keeps the test honest about that. */
static CanardCANFrame s_pending[64];
static uint16_t s_pending_count;
static uint16_t s_pending_head;

static void peer_collect(void)
{
    const CanardCANFrame *frame;
    while (((frame = canardPeekTxQueue(&s_peer)) != NULL) && (s_pending_count < 64U))
    {
        s_pending[s_pending_count] = *frame;
        s_pending_count++;
        canardPopTxQueue(&s_peer);
    }
}

static void peer_flush_to_node(void)
{
    peer_collect();

    uint16_t burst = 16U;
    while ((s_pending_head < s_pending_count) && (burst > 0U))
    {
        CanardCANFrame copy = s_pending[s_pending_head];
        s_pending_head++;
        burst--;
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(&copy));
    }
    if (s_pending_head == s_pending_count)
    {
        s_pending_head = 0U;
        s_pending_count = 0U;
    }
}

static void peer_send_begin_update(uint8_t source_node_id, const char *path)
{
    static uint8_t tid;
    static uint8_t payload[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE];

    struct uavcan_protocol_file_BeginFirmwareUpdateRequest request;
    memset(&request, 0, sizeof(request));
    request.source_node_id = source_node_id;
    request.image_file_remote_path.path.len = (uint8_t)strlen(path);
    memcpy(request.image_file_remote_path.path.data, path, strlen(path));

    const uint32_t len = uavcan_protocol_file_BeginFirmwareUpdateRequest_encode(
        &request, payload DRONECAN_ENCODE_TAO(true));

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeRequest;
    transfer.data_type_signature = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = true;
#endif

    (void)canardRequestOrRespondObj(&s_peer, DRONECAN_NODE_ID, &transfer);
}

static void peer_send_heartbeat(void)
{
    static uint8_t tid;
    static uint8_t payload[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];

    struct uavcan_protocol_NodeStatus status;
    memset(&status, 0, sizeof(status));

    const uint32_t len = uavcan_protocol_NodeStatus_encode(&status, payload, true);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOW;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = true;
#endif

    (void)canardBroadcastObj(&s_peer, &transfer);
}

static void peer_init(void)
{
    memset(&s_peer, 0, sizeof(s_peer));
    memset(s_peer_pool, 0, sizeof(s_peer_pool));
    memset(&s_begin_response, 0, sizeof(s_begin_response));
    s_got_begin_response = false;
    s_read_requests = 0;
    s_last_offset = 0U;
    s_last_path_len = 0U;
    memset(s_last_path, 0, sizeof(s_last_path));
    s_answer_requests = true;
    s_answer_not_found = false;
    s_pending_count = 0U;
    s_pending_head = 0U;
    memset(s_pending, 0, sizeof(s_pending));

    canardInit(&s_peer, s_peer_pool, sizeof(s_peer_pool), peer_reception, peer_accept, NULL);
    canardSetLocalNodeID(&s_peer, PEER_NODE_ID);
}

/* The main loop: the node spins, its frames reach the peer, the peer's answers reach the node. */
static void pump(uint32_t rounds)
{
    for (uint32_t i = 0; i < rounds; i++)
    {
        dronecan_spin_once();
        fake_port_drain_to(&s_peer);
        peer_flush_to_node();
    }
}

static void reset_target(void)
{
    memset(s_staging, 0, sizeof(s_staging));
    s_written = 0U;
    s_begin_calls = 0U;
    s_commit_calls = 0U;
    s_discard_calls = 0U;
    s_confirm_calls = 0U;
    s_undo_calls = 0U;
    s_begin_ok = true;
    s_write_ok = true;
    s_commit_ok = true;
}

/* Boots the node with the record the caller set up, so a test can start it on probation. */
static void boot_node_with_record(const DroneCanOtaTarget *target, uint32_t image_len)
{
    /* The running image size is the board's business now, not the target's. */
    (void)image_len;

    fake_port_reset();
    reset_target();
    peer_init();

    dronecan_ota_attach_target(target);
    dronecan_init(&fake_port);
    dronecan_node_status_set_mode(DRONECAN_MODE_OPERATIONAL);

    dronecan_spin_once();
    fake_port_bus_clear();
}

static void boot_node(const DroneCanOtaTarget *target, uint32_t image_len)
{
    memset(&s_record, 0, sizeof(s_record));
    s_record_present = false;
    boot_node_with_record(target, image_len);
}

static uint8_t node_mode(void)
{
    struct uavcan_protocol_NodeStatus status;
    dronecan_node_status_get(&status);
    return status.mode;
}

static void fill_image(uint32_t length)
{
    s_image_len = length;
    for (uint32_t i = 0U; i < length; i++)
    {
        s_image[i] = (uint8_t)(i * 7U + 1U);
    }
}

/* Runs an update from the request to the end of the download. */
static void run_update(const char *path, uint32_t rounds)
{
    peer_send_begin_update(0U, path);
    peer_flush_to_node();
    pump(rounds);
}

/* --------------------------------------------------------------------------------------------- */

static void test_wire_vectors_match_the_reference(void)
{
    uint8_t payload[UAVCAN_PROTOCOL_FILE_READ_RESPONSE_MAX_SIZE];
    uint32_t len;

    struct uavcan_protocol_file_ReadRequest request;
    memset(&request, 0, sizeof(request));
    request.offset = 0U;
    request.path.path.len = (uint8_t)strlen(PATH_NAME);
    memcpy(request.path.path.data, PATH_NAME, request.path.path.len);
    len = uavcan_protocol_file_ReadRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_req_0), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_req_0, payload, len);

    request.offset = 256U;
    len = uavcan_protocol_file_ReadRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_req_256), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_req_256, payload, len);

    memset(&request, 0, sizeof(request));
    request.offset = 65536U;
    request.path.path.len = (uint8_t)strlen("dronecan_stm32_boot.bin");
    memcpy(request.path.path.data, "dronecan_stm32_boot.bin", request.path.path.len);
    len = uavcan_protocol_file_ReadRequest_encode(&request, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_req_long_path), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_req_long_path, payload, len);

    struct uavcan_protocol_file_ReadResponse response;
    memset(&response, 0, sizeof(response));
    response.data.len = 3U;
    response.data.data[0] = 0xAAU;
    response.data.data[1] = 0xBBU;
    response.data.data[2] = 0xCCU;
    len = uavcan_protocol_file_ReadResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_res_three), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_res_three, payload, len);

    memset(&response, 0, sizeof(response));
    response.error.value = UAVCAN_PROTOCOL_FILE_ERROR_NOT_FOUND;
    len = uavcan_protocol_file_ReadResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_res_not_found), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_res_not_found, payload, len);

    memset(&response, 0, sizeof(response));
    len = uavcan_protocol_file_ReadResponse_encode(&response, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_read_res_empty_eof), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_res_empty_eof, payload, len);

    struct uavcan_protocol_file_BeginFirmwareUpdateRequest begin;
    memset(&begin, 0, sizeof(begin));
    begin.source_node_id = PEER_NODE_ID;
    begin.image_file_remote_path.path.len = (uint8_t)strlen(PATH_NAME);
    memcpy(begin.image_file_remote_path.path.data, PATH_NAME, begin.image_file_remote_path.path.len);
    len = uavcan_protocol_file_BeginFirmwareUpdateRequest_encode(&begin, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_begin_req), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_begin_req, payload, len);

    struct uavcan_protocol_file_BeginFirmwareUpdateResponse begin_res;
    memset(&begin_res, 0, sizeof(begin_res));
    len = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(&begin_res, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_begin_res_ok), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_begin_res_ok, payload, len);

    memset(&begin_res, 0, sizeof(begin_res));
    begin_res.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS;
    const char *message = "an update is already in progress";
    begin_res.optional_error_message.len = (uint8_t)strlen(message);
    memcpy(begin_res.optional_error_message.data, message, strlen(message));
    len = uavcan_protocol_file_BeginFirmwareUpdateResponse_encode(&begin_res, payload, true);
    TEST_ASSERT_EQUAL_UINT32(sizeof(k_ref_begin_res_in_progress), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_begin_res_in_progress, payload, len);
}

static void test_update_is_downloaded_and_committed(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    peer_send_begin_update(0U, PATH_NAME);
    peer_flush_to_node();

    /* One spin sends both: the answer to the request, then the first read. The answer is one
     * frame (a payload of one byte) and the read request spans two. libcanard puts a transfer
     * CRC in the first two bytes of every multi frame transfer, so the request's payload starts
     * at data[2] of its first frame. */
    dronecan_spin_once();
    FakeBus *bus = fake_port_bus();
    TEST_ASSERT_EQUAL_UINT16(3U, bus->count);
    TEST_ASSERT_EQUAL_UINT8(2U, bus->frames[0].data_len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_begin_res_ok, bus->frames[0].data,
                                  sizeof(k_ref_begin_res_ok));
    /* The first frame of the request carries the CRC and the first five payload bytes, the
     * second the remaining seven plus the tail byte. */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(k_ref_read_req_0, &bus->frames[1].data[2], 5U);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&k_ref_read_req_0[5], bus->frames[2].data, 7U);

    fake_port_drain_to(&s_peer);
    peer_flush_to_node();
    pump(40U);

    TEST_ASSERT_TRUE(s_got_begin_response);
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK,
                            s_begin_response.error);
    TEST_ASSERT_EQUAL_STRING(PATH_NAME, s_last_path);
    TEST_ASSERT_EQUAL_UINT32(768U, s_last_offset);

    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
    TEST_ASSERT_EQUAL_UINT32(1U, s_commit_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_discard_calls);
    TEST_ASSERT_TRUE(s_record_present);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_STATE_INSTALL, s_record.state);
    TEST_ASSERT_EQUAL_UINT32(FW_IMAGE_LEN, s_record.image_len);
    TEST_ASSERT_EQUAL_UINT64(dronecan_crc64_we(s_staging, FW_IMAGE_LEN), s_record.crc64);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_image, s_staging, FW_IMAGE_LEN);

    /* 1000 bytes: three full chunks and a short one, i.e. four requests. */
    TEST_ASSERT_EQUAL_UINT16(4U, s_read_requests);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_MODE_SOFTWARE_UPDATE, node_mode());

    /* The response was queued before the reset, and the reset happens on the delay. */
    pump(20U);
    fake_port_advance(DRONECAN_RESTART_DELAY_US + 1U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, fake_reset_count);
}

static void test_a_full_chunk_at_the_end_of_the_file_needs_one_more_request(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(512U);

    run_update(PATH_NAME, 40U);

    /* Two full chunks, then the empty answer that ends the file. */
    TEST_ASSERT_EQUAL_UINT16(3U, s_read_requests);
    TEST_ASSERT_EQUAL_UINT32(512U, s_record.image_len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_image, s_staging, 512U);
}

static void test_a_file_error_aborts_the_update(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    peer_send_begin_update(0U, PATH_NAME);
    peer_flush_to_node();
    pump(1U);

    /* The file server refuses the path: the session ends without a record and the node is
     * operational again, so nothing of the update survives. */
    s_answer_not_found = true;
    pump(20U);

    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
    TEST_ASSERT_EQUAL_UINT32(0U, s_commit_calls);
    TEST_ASSERT_EQUAL_UINT32(1U, s_discard_calls);
    TEST_ASSERT_FALSE(s_record_present);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_MODE_OPERATIONAL, node_mode());
}

static void test_a_write_failure_aborts_the_update(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    s_write_ok = false;
    run_update(PATH_NAME, 40U);

    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
    TEST_ASSERT_EQUAL_UINT32(0U, s_commit_calls);
    TEST_ASSERT_EQUAL_UINT32(1U, s_discard_calls);
}

static void test_a_missing_answer_is_retried_and_then_aborted(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    s_answer_requests = false;
    run_update(PATH_NAME, 4U);

    /* One request, then one per timeout until the attempt budget is spent. */
    TEST_ASSERT_EQUAL_UINT16(1U, s_read_requests);

    for (uint32_t attempt = 0U; attempt < (DRONECAN_OTA_REQUEST_ATTEMPTS - 1U); attempt++)
    {
        fake_port_advance(DRONECAN_OTA_REQUEST_TIMEOUT_US + 1U);
        pump(2U);
    }
    TEST_ASSERT_EQUAL_UINT16(DRONECAN_OTA_REQUEST_ATTEMPTS, s_read_requests);
    TEST_ASSERT_TRUE(dronecan_ota_in_progress());

    /* One more timeout with nothing left to try. */
    fake_port_advance(DRONECAN_OTA_REQUEST_TIMEOUT_US + 1U);
    pump(2U);
    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
    TEST_ASSERT_EQUAL_UINT32(1U, s_discard_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_commit_calls);
}

static void test_a_second_request_is_refused_while_an_update_runs(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    s_answer_requests = false;
    run_update(PATH_NAME, 2U);
    TEST_ASSERT_TRUE(dronecan_ota_in_progress());

    s_got_begin_response = false;
    peer_send_begin_update(0U, PATH_NAME);
    peer_flush_to_node();
    pump(2U);

    TEST_ASSERT_TRUE(s_got_begin_response);
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS,
                            s_begin_response.error);
    TEST_ASSERT_TRUE(dronecan_ota_in_progress());
}

static void test_the_file_is_requested_from_the_node_named_in_the_request(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    /* The request names a node that is not the one that sent it: the file has to be asked for
     * there, so this peer never sees a read request and the session stays open. */
    peer_send_begin_update((uint8_t)(PEER_NODE_ID + 1U), PATH_NAME);
    peer_flush_to_node();
    pump(20U);

    TEST_ASSERT_EQUAL_UINT16(0U, s_read_requests);
    TEST_ASSERT_EQUAL_UINT32(0U, s_commit_calls);
    TEST_ASSERT_TRUE(dronecan_ota_in_progress());
}

static void test_an_empty_path_is_refused(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);

    run_update("", 4U);

    TEST_ASSERT_TRUE(s_got_begin_response);
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                            s_begin_response.error);
    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
    TEST_ASSERT_EQUAL_UINT16(0U, s_read_requests);
}

static void test_without_a_target_the_request_is_refused(void)
{
    boot_node(NULL, 0U);

    run_update(PATH_NAME, 4U);

    TEST_ASSERT_TRUE(s_got_begin_response);
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                            s_begin_response.error);
    TEST_ASSERT_EQUAL_UINT16(0U, s_read_requests);
}

static void test_a_target_that_refuses_the_session_is_answered_with_an_error(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    s_begin_ok = false;

    run_update(PATH_NAME, 4U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_begin_calls);
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_UNKNOWN,
                            s_begin_response.error);
    TEST_ASSERT_FALSE(dronecan_ota_in_progress());
}

static void test_a_commit_failure_ends_the_session_without_a_restart(void)
{
    boot_node(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);
    s_commit_ok = false;

    run_update(PATH_NAME, 40U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_commit_calls);
    TEST_ASSERT_EQUAL_UINT32(1U, s_discard_calls);
    TEST_ASSERT_FALSE(s_record_present);
    pump(20U);
    fake_port_advance(DRONECAN_RESTART_DELAY_US + 1U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);
}

/* --------------------------------------------------------------------------------------------- */
/* The probation of an image the bootloader installed. */

static void mark_unconfirmed(void)
{
    memset(&s_record, 0, sizeof(s_record));
    s_record.state = DRONECAN_OTA_STATE_UNCONFIRMED;
    s_record.image_len = FW_IMAGE_LEN;
    s_record.attempts = DRONECAN_OTA_BOOT_ATTEMPTS;
    s_record_present = true;
}

static void test_a_peer_heartbeat_confirms_an_installed_image(void)
{
    mark_unconfirmed();
    boot_node_with_record(&s_target, APP_IMAGE_LEN);
    TEST_ASSERT_TRUE(target_unconfirmed());

    peer_send_heartbeat();
    peer_flush_to_node();
    dronecan_spin_once();

    TEST_ASSERT_EQUAL_UINT32(1U, s_confirm_calls);
    TEST_ASSERT_FALSE(s_record_present);
}

static void test_the_heartbeat_confirms_only_once(void)
{
    mark_unconfirmed();
    boot_node_with_record(&s_target, APP_IMAGE_LEN);

    /* The record is erased once, not on every heartbeat. */
    for (uint32_t i = 0U; i < 3U; i++)
    {
        peer_send_heartbeat();
        peer_flush_to_node();
        pump(1U);
    }

    TEST_ASSERT_EQUAL_UINT32(1U, s_confirm_calls);
    TEST_ASSERT_FALSE(s_record_present);
}

static void test_an_unconfirmed_image_rolls_back_after_the_deadline(void)
{
    mark_unconfirmed();
    boot_node_with_record(&s_target, APP_IMAGE_LEN);

    /* Before the deadline nothing happens. */
    fake_port_advance(DRONECAN_OTA_CONFIRM_TIMEOUT_US - 1000U);
    pump(2U);
    TEST_ASSERT_EQUAL_UINT32(0U, s_undo_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);

    fake_port_advance(2000U);
    pump(2U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_undo_calls);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_OTA_STATE_REVERT, s_record.state);

    fake_port_advance(DRONECAN_RESTART_DELAY_US + 1U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, fake_reset_count);
}

static void test_a_confirmed_image_never_rolls_back(void)
{
    /* No record: the image was flashed over the debugger, or it already confirmed itself. */
    boot_node(&s_target, APP_IMAGE_LEN);

    fake_port_advance(DRONECAN_OTA_CONFIRM_TIMEOUT_US + 1000U);
    pump(4U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_undo_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);
}

static void test_a_download_suspends_the_rollback_deadline(void)
{
    mark_unconfirmed();
    boot_node_with_record(&s_target, APP_IMAGE_LEN);
    fill_image(FW_IMAGE_LEN);

    /* A node that answers an update request is talking to the bus, so it is not rolled back
     * while the download it accepted is running. */
    s_answer_requests = false;
    run_update(PATH_NAME, 4U);
    TEST_ASSERT_TRUE(dronecan_ota_in_progress());

    fake_port_advance(DRONECAN_OTA_CONFIRM_TIMEOUT_US + 1000U);
    pump(2U);
    TEST_ASSERT_EQUAL_UINT32(0U, s_undo_calls);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_wire_vectors_match_the_reference);
    RUN_TEST(test_update_is_downloaded_and_committed);
    RUN_TEST(test_a_full_chunk_at_the_end_of_the_file_needs_one_more_request);
    RUN_TEST(test_a_file_error_aborts_the_update);
    RUN_TEST(test_a_write_failure_aborts_the_update);
    RUN_TEST(test_a_missing_answer_is_retried_and_then_aborted);
    RUN_TEST(test_a_second_request_is_refused_while_an_update_runs);
    RUN_TEST(test_the_file_is_requested_from_the_node_named_in_the_request);
    RUN_TEST(test_an_empty_path_is_refused);
    RUN_TEST(test_without_a_target_the_request_is_refused);
    RUN_TEST(test_a_target_that_refuses_the_session_is_answered_with_an_error);
    RUN_TEST(test_a_commit_failure_ends_the_session_without_a_restart);
    RUN_TEST(test_a_peer_heartbeat_confirms_an_installed_image);
    RUN_TEST(test_the_heartbeat_confirms_only_once);
    RUN_TEST(test_an_unconfirmed_image_rolls_back_after_the_deadline);
    RUN_TEST(test_a_confirmed_image_never_rolls_back);
    RUN_TEST(test_a_download_suspends_the_rollback_deadline);
    return UNITY_END();
}
