#include "unity.h"

#include <string.h>

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetNodeInfo_res.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode_req.h>

#include "dronecan.h"
#include "fake_port.h"

/* This target is built with -DDRONECAN_NODE_ID=0, i.e. the node starts anonymous, the way a
 * node that waits for the DNA server's allocation does. */

#define ALLOCATED_NODE_ID 42
#define PEER_NODE_ID 120

static CanardInstance s_peer;
static uint8_t s_peer_pool[4096];

static bool s_got_node_info;
static struct uavcan_protocol_GetNodeInfoResponse s_node_info;

static bool peer_accept(const CanardInstance *ins, uint64_t *out_signature, uint16_t data_type_id,
                        CanardTransferType transfer_type, uint8_t source_node_id)
{
    (void)ins;
    (void)source_node_id;
    (void)out_signature;

    if ((transfer_type == CanardTransferTypeResponse) &&
        (data_type_id == UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID))
    {
        *out_signature = UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE;
        return true;
    }
    return false;
}

static void peer_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
    s_got_node_info = !uavcan_protocol_GetNodeInfoResponse_decode(transfer, &s_node_info);
    canardReleaseRxTransferPayload(ins, transfer);
}

static void peer_init(void)
{
    memset(&s_peer, 0, sizeof(s_peer));
    memset(s_peer_pool, 0, sizeof(s_peer_pool));
    memset(&s_node_info, 0, sizeof(s_node_info));
    s_got_node_info = false;

    canardInit(&s_peer, s_peer_pool, sizeof(s_peer_pool), peer_reception, peer_accept, NULL);
    canardSetLocalNodeID(&s_peer, PEER_NODE_ID);
}

/* Queues a classic request on the peer and pushes the frames straight into our node's RX
 * ring, as if they arrived over the bus. */
static void peer_send_request(uint64_t signature, uint16_t data_type_id, const void *payload,
                              uint16_t payload_len, uint8_t destination_node_id)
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
    transfer.canfd = false;
    transfer.tao = true;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    (void)canardRequestOrRespondObj(&s_peer, destination_node_id, &transfer);

    const CanardCANFrame *frame;
    while ((frame = canardPeekTxQueue(&s_peer)) != NULL)
    {
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(frame));
        canardPopTxQueue(&s_peer);
    }
}

static void peer_send_get_node_info(uint8_t destination_node_id)
{
    peer_send_request(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, NULL, 0U, destination_node_id);
}

static void peer_send_restart_node(uint8_t destination_node_id)
{
    uint8_t payload[UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE];
    struct uavcan_protocol_RestartNodeRequest request;
    memset(&request, 0, sizeof(request));
    request.magic_number = UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER;
    const uint32_t len = uavcan_protocol_RestartNodeRequest_encode(&request, payload, true);

    peer_send_request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE,
                      UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID, payload, (uint16_t)len,
                      destination_node_id);
}

static uint16_t s_frames_sent;

/* The TX path is burst limited on purpose, so pump a few rounds like the main loop does. */
static void pump(uint32_t rounds)
{
    s_frames_sent = 0;

    for (uint32_t i = 0; i < rounds; i++)
    {
        dronecan_spin_once();
        s_frames_sent = (uint16_t)(s_frames_sent + fake_port_bus()->count);
        fake_port_drain_to(&s_peer);
    }
}

static void boot(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    peer_init();
}

static void test_starts_anonymous_and_silent(void)
{
    boot();

    TEST_ASSERT_FALSE(dronecan_node_id_is_set());
    TEST_ASSERT_EQUAL_UINT8(0U, canardGetLocalNodeID(dronecan_instance()));

    /* Several periods without a node ID: no heartbeat, nothing else. */
    for (uint32_t i = 0; i < 3U; i++)
    {
        dronecan_spin_once();
        fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    }

    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT64(0U, stats.transfers_tx);
    TEST_ASSERT_EQUAL_UINT64(0U, stats.frames_tx);
}

static void test_anonymous_node_dispatches_nothing(void)
{
    boot();
    dronecan_spin_once();

    /* Addressed to a node ID we do not have, so this is not our traffic. */
    peer_send_get_node_info(ALLOCATED_NODE_ID);
    pump(8U);

    TEST_ASSERT_EQUAL_UINT16(0U, s_frames_sent);
    TEST_ASSERT_FALSE(s_got_node_info);

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    /* The frames did arrive and were refused, not silently lost. */
    TEST_ASSERT_TRUE(stats.frames_rx > 0U);
    TEST_ASSERT_EQUAL_UINT64(0U, stats.transfers_rx);
    /* A refusal is not an error. */
    TEST_ASSERT_EQUAL_UINT32(0U, stats.transport_errors);
}

static void test_anonymous_node_refuses_address_zero(void)
{
    boot();
    dronecan_spin_once();

    /* Node ID 0 is the anonymous address, so libcanard's address filter cannot reject a
     * request addressed to it. Without the dispatch gate the handler would run, and this
     * RestartNode would reset the node. */
    peer_send_restart_node(0U);

    for (uint32_t i = 0; i < 8U; i++)
    {
        dronecan_spin_once();
        s_frames_sent = (uint16_t)(s_frames_sent + fake_port_bus()->count);
        fake_port_drain_to(&s_peer);
        fake_port_advance(DRONECAN_RESTART_DELAY_US + 1000U);
    }

    TEST_ASSERT_EQUAL_UINT16(0U, s_frames_sent);
    TEST_ASSERT_FALSE(dronecan_restart_pending());
    TEST_ASSERT_EQUAL_UINT32(0U, fake_reset_count);
}

static void test_broadcast_refused_while_anonymous(void)
{
    boot();

    uint8_t tid = 0;
    uint8_t payload[7] = {0};

    /* A real message: libcanard refuses this one on its own, although with
     * INVALID_ARGUMENT, because the anonymous data type id range is 2 bits. */
    TEST_ASSERT_EQUAL_INT16(-CANARD_ERROR_NODE_ID_NOT_SET,
                            dronecan_broadcast(UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
                                               UAVCAN_PROTOCOL_NODESTATUS_ID,
                                               CANARD_TRANSFER_PRIORITY_LOW, &tid, payload,
                                               (uint16_t)sizeof(payload)));

    /* Data type id and payload size libcanard would send as an anonymous transfer. Node ID 0
     * is reserved for allocator traffic, so this must not reach the bus either. */
    TEST_ASSERT_EQUAL_INT16(-CANARD_ERROR_NODE_ID_NOT_SET,
                            dronecan_broadcast(UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE, 1U,
                                               CANARD_TRANSFER_PRIORITY_LOW, &tid, payload,
                                               (uint16_t)sizeof(payload)));

    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);
}

static void test_set_node_id_validation(void)
{
    boot();

    TEST_ASSERT_FALSE(dronecan_set_node_id(0U));
    TEST_ASSERT_FALSE(dronecan_set_node_id(128U));
    TEST_ASSERT_FALSE(dronecan_node_id_is_set());
    TEST_ASSERT_EQUAL_UINT8(0U, canardGetLocalNodeID(dronecan_instance()));

    TEST_ASSERT_TRUE(dronecan_set_node_id(ALLOCATED_NODE_ID));
    TEST_ASSERT_TRUE(dronecan_node_id_is_set());
    TEST_ASSERT_EQUAL_UINT8(ALLOCATED_NODE_ID, canardGetLocalNodeID(dronecan_instance()));

    /* libcanard assigns the local node ID exactly once. */
    TEST_ASSERT_FALSE(dronecan_set_node_id((uint8_t)(ALLOCATED_NODE_ID + 1U)));
    TEST_ASSERT_EQUAL_UINT8(ALLOCATED_NODE_ID, canardGetLocalNodeID(dronecan_instance()));
}

static void test_heartbeat_starts_after_allocation(void)
{
    boot();

    dronecan_spin_once();
    fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    TEST_ASSERT_TRUE(dronecan_set_node_id(ALLOCATED_NODE_ID));

    /* The allocation itself publishes, no waiting for the next period. */
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(1U, fake_port_bus()->count);

    const uint32_t expected_id = ((uint32_t)CANARD_TRANSFER_PRIORITY_LOW << 24U) |
                                 ((uint32_t)UAVCAN_PROTOCOL_NODESTATUS_ID << 8U) |
                                 (uint32_t)ALLOCATED_NODE_ID;
    TEST_ASSERT_EQUAL_HEX32(expected_id,
                            fake_port_bus()->frames[0].id & CANARD_CAN_EXT_ID_MASK);

    /* From there the regular 1 s cadence. */
    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(1U, fake_port_bus()->count);

    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(2U, fake_port_bus()->count);
}

static void test_request_answered_after_allocation(void)
{
    boot();

    peer_send_get_node_info(ALLOCATED_NODE_ID);
    pump(8U);
    TEST_ASSERT_FALSE(s_got_node_info);
    TEST_ASSERT_EQUAL_UINT16(0U, s_frames_sent);

    /* The same request once the node owns the address. */
    TEST_ASSERT_TRUE(dronecan_set_node_id(ALLOCATED_NODE_ID));
    peer_send_get_node_info(ALLOCATED_NODE_ID);
    pump(8U);

    TEST_ASSERT_TRUE(s_got_node_info);
    TEST_ASSERT_TRUE(s_frames_sent > 1U);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_starts_anonymous_and_silent);
    RUN_TEST(test_anonymous_node_dispatches_nothing);
    RUN_TEST(test_anonymous_node_refuses_address_zero);
    RUN_TEST(test_broadcast_refused_while_anonymous);
    RUN_TEST(test_set_node_id_validation);
    RUN_TEST(test_heartbeat_starts_after_allocation);
    RUN_TEST(test_request_answered_after_allocation);
    return UNITY_END();
}
