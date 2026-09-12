#include "unity.h"

#include <string.h>

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetNodeInfo_res.h>
#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.GetTransportStats_res.h>
#include <uavcan.protocol.RestartNode_req.h>
#include <uavcan.protocol.RestartNode_res.h>

#include "dronecan.h"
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

static void peer_send_request(uint64_t signature, uint16_t data_type_id, const void *payload,
                              uint16_t payload_len, bool canfd)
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
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(frame));
        canardPopTxQueue(&s_peer);
    }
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

    const uint8_t expected_flags = UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT;
    TEST_ASSERT_EQUAL_UINT8(expected_flags,
                            (uint8_t)(s_node_info.software_version.optional_field_flags & expected_flags));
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

/* Frames the CAN controller had to drop must show up in both error counters. */
static void test_get_transport_stats_counts_frames_lost_by_controller(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();

    dronecan_spin_once();
    peer_send_request(UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID, NULL, 0U, false);
    pump_to_peer(4U);

    TEST_ASSERT_TRUE(s_got_stats);
    const uint64_t iface_errors = s_stats.can_iface_stats.data[0].errors;
    const uint64_t transfer_errors = s_stats.transfer_errors;

    dronecan_report_rx_lost();
    dronecan_report_rx_lost();
    dronecan_report_bus_off();

    peer_send_request(UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID, NULL, 0U, false);
    pump_to_peer(4U);

    TEST_ASSERT_EQUAL_UINT64(iface_errors + 2U, s_stats.can_iface_stats.data[0].errors);
    TEST_ASSERT_EQUAL_UINT64(transfer_errors + 3U, s_stats.transfer_errors);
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
    RUN_TEST(test_get_node_info_canfd_uses_fewer_frames);
    RUN_TEST(test_classic_request_answered_with_classic_response);
    RUN_TEST(test_get_transport_stats);
    RUN_TEST(test_get_transport_stats_counts_frames_lost_by_controller);
    RUN_TEST(test_restart_node);
    RUN_TEST(test_restart_node_rejects_bad_magic);
    return UNITY_END();
}
