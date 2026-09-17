#include "unity.h"

#include <string.h>

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetNodeInfo_res.h>
#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.GetTransportStats_res.h>
#include <uavcan.protocol.RestartNode_req.h>
#include <uavcan.protocol.RestartNode_res.h>

#include "dronecan.h"
#include "dronecan_crc64.h"
#include "dronecan_unique_id.h"
#include "fake_port.h"

#define PEER_NODE_ID 120

static CanardInstance s_peer;
static uint8_t s_peer_pool[4096];

static bool s_got_node_info;
static bool s_got_stats;
static bool s_got_restart;
static struct uavcan_protocol_GetNodeInfoResponse s_node_info;
static struct uavcan_protocol_GetTransportStatsResponse s_stats;
static struct uavcan_protocol_RestartNodeResponse s_restart;
static bool s_first_frame_canfd;

static bool peer_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                        CanardTransferType transfer_type, uint8_t source_node_id)
{
    (void)ins;
    (void)source_node_id;

    if (transfer_type != CanardTransferTypeResponse)
    {
        return false;
    }

    switch (data_type_id)
    {
    case UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID:
        *out_signature = UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE;
        return true;
    case UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_ID:
        *out_signature = UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_SIGNATURE;
        return true;
    case UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID:
        *out_signature = UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_SIGNATURE;
        return true;
    default:
        return false;
    }
}

static void peer_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    switch (transfer->data_type_id)
    {
    case UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID:
        s_got_node_info = !uavcan_protocol_GetNodeInfoResponse_decode(transfer, &s_node_info);
        break;
    case UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_ID:
        s_got_stats = !uavcan_protocol_GetTransportStatsResponse_decode(transfer, &s_stats);
        break;
    case UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID:
        s_got_restart = !uavcan_protocol_RestartNodeResponse_decode(transfer, &s_restart);
        break;
    default:
        break;
    }
    canardReleaseRxTransferPayload(ins, transfer);
}

static void peer_init(void)
{
    memset(&s_peer, 0, sizeof(s_peer));
    memset(s_peer_pool, 0, sizeof(s_peer_pool));
    memset(&s_node_info, 0, sizeof(s_node_info));
    memset(&s_stats, 0, sizeof(s_stats));
    memset(&s_restart, 0, sizeof(s_restart));
    s_got_node_info = false;
    s_got_stats = false;
    s_got_restart = false;

    canardInit(&s_peer, s_peer_pool, sizeof(s_peer_pool), peer_reception, peer_accept, NULL);
    canardSetLocalNodeID(&s_peer, PEER_NODE_ID);
}

typedef void (*FrameMutator)(CanardCANFrame *frame);

/* Builds a request on the peer, lets the caller mutate every frame before it reaches
 * our node, and pushes the result into the node's RX ring. */
static void peer_send_request_mutated(uint64_t signature, uint16_t data_type_id,
                                      const void *payload, uint16_t payload_len, bool canfd,
                                      FrameMutator mutate)
{
    static uint8_t tid;

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeRequest;
    transfer.data_type_signature = signature;
    transfer.data_type_id = data_type_id;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
    transfer.payload = (const uint8_t *)payload;
    transfer.payload_len = payload_len;
    transfer.canfd = canfd;
    transfer.tao = !canfd;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    (void)canardRequestOrRespondObj(&s_peer, DRONECAN_NODE_ID, &transfer);

    /* Put the request frames on the bus and into our node in one go. */
    const CanardCANFrame *frame;
    while ((frame = canardPeekTxQueue(&s_peer)) != NULL)
    {
        CanardCANFrame copy = *frame;
        if (mutate != NULL)
        {
            mutate(&copy);
        }
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(&copy));
        canardPopTxQueue(&s_peer);
    }
}

static void peer_send_request(uint64_t signature, uint16_t data_type_id, const void *payload,
                              uint16_t payload_len, bool canfd)
{
    peer_send_request_mutated(signature, data_type_id, payload, payload_len, canfd, NULL);
}

/* A service request of a data type this node does not serve: ordinary bus traffic. */
static void retarget_to_unhandled_data_type(CanardCANFrame *frame)
{
    frame->id = (frame->id & ~0x00FF0000U) | (0x55U << 16U);
}

/* Turns a valid single frame transfer into a continuation frame by clearing the start of
 * transfer bit of the tail byte. */
static void clear_start_of_transfer(CanardCANFrame *frame)
{
    frame->data[frame->data_len - 1U] &= (uint8_t)~0x80U;
}

static uint16_t s_frames_sent;

/* The TX path is burst limited on purpose, so pump a few rounds like the main loop does. */
static void pump_to_peer(uint32_t rounds)
{
    s_frames_sent = 0;
    for (uint32_t i = 0; i < rounds; i++)
    {
        dronecan_spin_once();

        FakeBus *bus = fake_port_bus();
        if ((bus->count > 0U) && (s_frames_sent == 0U))
        {
            s_first_frame_canfd = bus->frames[0].canfd;
        }
        s_frames_sent = (uint16_t)(s_frames_sent + bus->count);
        fake_port_drain_to(&s_peer);
    }
}

/* Boots our node, drops the initial heartbeat, sends GetNodeInfo over the given
 * transport and returns the number of response frames. */
static uint16_t run_get_node_info(bool canfd)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    dronecan_set_canfd(canfd);
    peer_init();

    dronecan_spin_once();
    fake_port_bus_clear();

    peer_send_request(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, NULL, 0U, canfd);
    pump_to_peer(8U);
    return s_frames_sent;
}

static void test_get_node_info_classic(void)
{
    const uint16_t frames = run_get_node_info(false);

    TEST_ASSERT_TRUE(s_got_node_info);
    TEST_ASSERT_FALSE(s_first_frame_canfd);
    TEST_ASSERT_TRUE(frames > 1U);

    TEST_ASSERT_EQUAL_UINT8(DRONECAN_SW_VERSION_MAJOR, s_node_info.software_version.major);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_SW_VERSION_MINOR, s_node_info.software_version.minor);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_HW_VERSION_MAJOR, s_node_info.hardware_version.major);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_HW_VERSION_MINOR, s_node_info.hardware_version.minor);
    TEST_ASSERT_EQUAL_UINT8(0xA0U, s_node_info.hardware_version.unique_id[0]);
    TEST_ASSERT_EQUAL_UINT8(0xAFU, s_node_info.hardware_version.unique_id[15]);

    const size_t name_len = strlen(DRONECAN_NODE_NAME);
    TEST_ASSERT_EQUAL_UINT8(name_len, s_node_info.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(DRONECAN_NODE_NAME, s_node_info.name.data, name_len);

    /* Exactly the flags that are justified: the commit is always there, the image CRC only
     * once the platform provided one. */
    const uint8_t expected_flags = UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
                                   (dronecan_fw_info_has_image_crc()
                                        ? UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC
                                        : 0U);
    TEST_ASSERT_EQUAL_UINT8(expected_flags, s_node_info.software_version.optional_field_flags);
}

static void test_get_node_info_reports_the_image_crc(void)
{
    const uint64_t crc = 0x0123456789ABCDEFULL;
    dronecan_fw_info_set_image_crc(crc);
    TEST_ASSERT_TRUE(dronecan_fw_info_has_image_crc());

    const uint16_t frames = run_get_node_info(false);
    TEST_ASSERT_TRUE(s_got_node_info);
    TEST_ASSERT_TRUE(frames > 1U);

    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
                                UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC,
                            s_node_info.software_version.optional_field_flags);
    TEST_ASSERT_EQUAL_UINT64(crc, s_node_info.software_version.image_crc);
    TEST_ASSERT_EQUAL_UINT32(dronecan_fw_info_vcs_commit(), s_node_info.software_version.vcs_commit);
}

/* CRC-64-WE, the hash the DSDL recommends for image_crc. The reference values come from
 * dronecan.dsdl.signature (the DSDL signature hash function). */
static void test_crc64_we_vectors(void)
{
    TEST_ASSERT_EQUAL_UINT64(0x0000000000000000ULL, dronecan_crc64_we("", 0U));
    TEST_ASSERT_EQUAL_UINT64(0x62EC59E3F1A4F00AULL, dronecan_crc64_we("123456789", 9U));
    TEST_ASSERT_EQUAL_UINT64(0x9F47997DA3098D77ULL, dronecan_crc64_we("DroneCAN", 8U));

    const uint8_t binary[] = {0x00U, 0x01U, 0x02U, 0x03U};
    TEST_ASSERT_EQUAL_UINT64(0x2AFCB8E6627F6EDCULL, dronecan_crc64_we(binary, sizeof(binary)));
}

/* A port with 96 bits of factory entropy completes the 128 bit field with this helper instead
 * of leaving zeros behind: the allocator and a GCS key a device on every byte of it (all
 * zeros is the DSDL's "undefined"). */
static void unique_id_prefix(uint8_t *out, uint8_t seed)
{
    memset(out, 0, 16U);
    for (uint8_t i = 0U; i < 12U; i++)
    {
        out[i] = (uint8_t)(seed + i);
    }
}

static void test_unique_id_complete_fills_a_short_id(void)
{
    uint8_t id[16];
    unique_id_prefix(id, 0x10U);

    dronecan_unique_id_complete(id, 12U);

    for (uint8_t i = 0U; i < 12U; i++)
    {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0x10U + i), id[i]);
    }
    TEST_ASSERT_TRUE((uint8_t)(id[12] | id[13] | id[14] | id[15]) != 0U);
}

static void test_unique_id_complete_is_deterministic_and_follows_the_prefix(void)
{
    uint8_t first[16];
    uint8_t again[16];
    uint8_t other[16];

    unique_id_prefix(first, 0x10U);
    unique_id_prefix(again, 0x10U);
    unique_id_prefix(other, 0x20U);

    dronecan_unique_id_complete(first, 12U);
    dronecan_unique_id_complete(again, 12U);
    dronecan_unique_id_complete(other, 12U);

    TEST_ASSERT_EQUAL_HEX8_ARRAY(first, again, 16U);
    TEST_ASSERT_TRUE(memcmp(&first[12], &other[12], 4U) != 0);
}

/* A tail that is not a whole 32 bit word, and the two lengths that mean "do nothing". */
static void test_unique_id_complete_handles_the_edges(void)
{
    uint8_t odd[16];
    memset(odd, 0, 16U);
    for (uint8_t i = 0U; i < 13U; i++)
    {
        odd[i] = (uint8_t)(0x30U + i);
    }

    dronecan_unique_id_complete(odd, 13U);
    TEST_ASSERT_TRUE((uint8_t)(odd[13] | odd[14] | odd[15]) != 0U);

    uint8_t full[16];
    for (uint8_t i = 0U; i < 16U; i++)
    {
        full[i] = (uint8_t)(0xA0U + i);
    }
    dronecan_unique_id_complete(full, 16U);
    dronecan_unique_id_complete(full, 0U);
    dronecan_unique_id_complete(full, 200U);
    for (uint8_t i = 0U; i < 16U; i++)
    {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0xA0U + i), full[i]);
    }

    uint8_t empty[16];
    memset(empty, 0, 16U);
    dronecan_unique_id_complete(empty, 0U);
    for (uint8_t i = 0U; i < 16U; i++)
    {
        TEST_ASSERT_EQUAL_HEX8(0U, empty[i]);
    }
}

static void test_get_node_info_canfd_uses_fewer_frames(void)
{
    const uint16_t classic_frames = run_get_node_info(false);
    TEST_ASSERT_TRUE(s_got_node_info);

    const uint16_t fd_frames = run_get_node_info(true);
    TEST_ASSERT_TRUE(s_got_node_info);
    TEST_ASSERT_TRUE(s_first_frame_canfd);
    TEST_ASSERT_TRUE(fd_frames < classic_frames);
}

/* Even with the runtime CAN FD switch on, a classic request must be answered with a
 * classic frame and classic TAO encoding. */
static void test_classic_request_answered_with_classic_response(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    dronecan_set_canfd(true);
    peer_init();

    dronecan_spin_once();
    fake_port_bus_clear();

    peer_send_request(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, NULL, 0U, false);
    pump_to_peer(8U);

    TEST_ASSERT_TRUE(s_got_node_info);
    TEST_ASSERT_FALSE(s_first_frame_canfd);

    const size_t name_len = strlen(DRONECAN_NODE_NAME);
    TEST_ASSERT_EQUAL_UINT8(name_len, s_node_info.name.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(DRONECAN_NODE_NAME, s_node_info.name.data, name_len);
}

static void test_get_transport_stats(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    peer_send_request(UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID, NULL, 0U, false);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_stats);
    TEST_ASSERT_EQUAL_UINT8(1U, s_stats.can_iface_stats.len);
    TEST_ASSERT_TRUE(s_stats.can_iface_stats.data[0].frames_tx > 0U);
    TEST_ASSERT_TRUE(s_stats.transfers_rx > 0U);
}

/* Reads GetTransportStats back from the node and stores the decoded response. */
static void read_transport_stats(void)
{
    s_got_stats = false;
    peer_send_request(UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID, NULL, 0U, false);
    pump_to_peer(4U);
    TEST_ASSERT_TRUE(s_got_stats);
}

/* The standard splits the two error fields: can_iface_stats[].errors is the CAN layer
 * (per interface), transfer_errors is the UAVCAN transport layer. Mixing them - the node
 * used to count everything into transfer_errors - hides which layer is actually broken. */
static void test_get_transport_stats_separates_can_and_transport_errors(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    read_transport_stats();
    const uint64_t iface_errors = s_stats.can_iface_stats.data[0].errors;
    const uint64_t transfer_errors = s_stats.transfer_errors;

    dronecan_report_rx_lost();
    dronecan_report_rx_lost();
    dronecan_report_bus_off();
    dronecan_report_error_warning();
    dronecan_report_error_passive();

    read_transport_stats();

    /* All five are CAN layer errors of the single interface... */
    TEST_ASSERT_EQUAL_UINT64(iface_errors + 5U, s_stats.can_iface_stats.data[0].errors);
    /* ...and none of them is a UAVCAN transport layer error. */
    TEST_ASSERT_EQUAL_UINT64(transfer_errors, s_stats.transfer_errors);
}

/* Ordinary bus traffic is not an error, but a broken transfer is. */
static void test_get_transport_stats_counts_transport_errors(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    read_transport_stats();
    const uint64_t baseline = s_stats.transfer_errors;

    DroneCanStats probe;
    dronecan_get_stats(&probe);
    const uint64_t frames_rx_before = probe.frames_rx;

    /* A data type the node does not serve: libcanard answers CANARD_ERROR_RX_NOT_WANTED,
     * which the standard does not define as a transport error. */
    peer_send_request_mutated(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                              UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, NULL, 0U, false,
                              retarget_to_unhandled_data_type);
    dronecan_spin_once();
    /* It is still a received CAN frame, it just is not an error. */
    dronecan_get_stats(&probe);
    TEST_ASSERT_EQUAL_UINT64(frames_rx_before + 1U, probe.frames_rx);
    TEST_ASSERT_EQUAL_UINT32(0U, probe.transport_errors);

    read_transport_stats();
    TEST_ASSERT_EQUAL_UINT64(baseline, s_stats.transfer_errors);

    /* A continuation frame of a transfer whose start was missed: a real transport error. */
    peer_send_request_mutated(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                              UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, NULL, 0U, false,
                              clear_start_of_transfer);
    dronecan_spin_once();
    dronecan_get_stats(&probe);
    TEST_ASSERT_EQUAL_UINT32(1U, probe.transport_errors);

    read_transport_stats();
    TEST_ASSERT_EQUAL_UINT64(baseline + 1U, s_stats.transfer_errors);
}

/* Frames the controller is merely holding are not errors; frames it gave up on are. */
static void test_get_transport_stats_counts_dropped_frames(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    read_transport_stats();
    const uint64_t iface_errors = s_stats.can_iface_stats.data[0].errors;
    const uint64_t transfer_errors = s_stats.transfer_errors;

    /* The bus stops acknowledging, so the heartbeats pile up in the controller. */
    fake_port_stall_completions(true);
    for (uint32_t i = 0U; i < 2U; i++)
    {
        fake_port_advance(DRONECAN_STATUS_PERIOD_US);
        dronecan_spin_once();
    }

    DroneCanStats probe;
    dronecan_get_stats(&probe);
    TEST_ASSERT_EQUAL_UINT32(2U, probe.tx_pending);
    TEST_ASSERT_EQUAL_UINT64(2U, probe.frames_tx_queued - probe.frames_tx);

    /* Waiting for the bus is not an error, so the CAN layer count does not move. */
    read_transport_stats();
    TEST_ASSERT_EQUAL_UINT64(iface_errors, s_stats.can_iface_stats.data[0].errors);
    TEST_ASSERT_EQUAL_UINT64(transfer_errors, s_stats.transfer_errors);

    /* Whatever the controller holds, once given up on it becomes a CAN layer error. One
     * pass has to go by first: the held count is sampled per main loop pass. */
    DroneCanStats held_snapshot;
    dronecan_get_stats(&held_snapshot);
    const uint32_t held = held_snapshot.tx_pending;
    TEST_ASSERT_TRUE(held >= 2U); /* at least the two heartbeats */

    fake_port_drop_pending();
    dronecan_spin_once();
    read_transport_stats();
    TEST_ASSERT_EQUAL_UINT64(iface_errors + held, s_stats.can_iface_stats.data[0].errors);
    TEST_ASSERT_EQUAL_UINT64(transfer_errors, s_stats.transfer_errors);
}

static void send_restart_request(uint64_t magic_number)
{
    uint8_t payload[UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE];
    struct uavcan_protocol_RestartNodeRequest request;
    memset(&request, 0, sizeof(request));
    request.magic_number = magic_number;

    const uint32_t len = uavcan_protocol_RestartNodeRequest_encode(&request, payload, true);
    peer_send_request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID, payload, (uint16_t)len, false);
}

static void test_restart_node(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    fake_port_bus_clear();

    send_restart_request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_restart);
    TEST_ASSERT_TRUE(s_restart.ok);
    TEST_ASSERT_TRUE(dronecan_restart_pending());
    /* Deferred: the response must go out first. */
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);

    fake_port_advance(DRONECAN_RESTART_DELAY_US + 1000U);
    dronecan_spin_once();

    TEST_ASSERT_EQUAL_UINT32(1U, fake_reset_count);
    TEST_ASSERT_FALSE(dronecan_restart_pending());
}

static void test_restart_node_rejects_bad_magic(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    send_restart_request(0U);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_restart);
    TEST_ASSERT_FALSE(s_restart.ok);
    TEST_ASSERT_FALSE(dronecan_restart_pending());

    fake_port_advance(DRONECAN_RESTART_DELAY_US * 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_get_node_info_classic);
    RUN_TEST(test_get_node_info_reports_the_image_crc);
    RUN_TEST(test_crc64_we_vectors);
    RUN_TEST(test_unique_id_complete_fills_a_short_id);
    RUN_TEST(test_unique_id_complete_is_deterministic_and_follows_the_prefix);
    RUN_TEST(test_unique_id_complete_handles_the_edges);
    RUN_TEST(test_get_node_info_canfd_uses_fewer_frames);
    RUN_TEST(test_classic_request_answered_with_classic_response);
    RUN_TEST(test_get_transport_stats);
    RUN_TEST(test_get_transport_stats_separates_can_and_transport_errors);
    RUN_TEST(test_get_transport_stats_counts_transport_errors);
    RUN_TEST(test_get_transport_stats_counts_dropped_frames);
    RUN_TEST(test_restart_node);
    RUN_TEST(test_restart_node_rejects_bad_magic);
    return UNITY_END();
}
