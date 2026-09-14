#include "unity.h"

#include <string.h>

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetNodeInfo_res.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode_req.h>
#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#include "dronecan.h"
#include "fake_port.h"

/* This target is built with -DDRONECAN_NODE_ID=0, i.e. the node starts anonymous, the way a
 * node that waits for the DNA server's allocation does. */

#define ALLOCATED_NODE_ID 42
#define PEER_NODE_ID 120

static CanardInstance s_peer;
static uint8_t s_peer_pool[4096];

/* A second node that has no address either, i.e. the other allocatee on the bus. */
static CanardInstance s_allocatee;
static uint8_t s_allocatee_pool[512];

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

/* Moves whatever the given instance queued into our node's RX ring, as if it arrived over
 * the bus. */
static void flush_to_node(CanardInstance *ins)
{
    const CanardCANFrame *frame;
    while ((frame = canardPeekTxQueue(ins)) != NULL)
    {
        TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(frame));
        canardPopTxQueue(ins);
    }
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

    flush_to_node(&s_peer);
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

/* A broadcast, i.e. something only a subscribed node receives. */
static void peer_send_node_status(void)
{
    static uint8_t tid;
    uint8_t payload[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE] = {0};

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOW;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)sizeof(payload);
    transfer.tao = true;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    TEST_ASSERT_TRUE(canardBroadcastObj(&s_peer, &transfer) > 0);
    flush_to_node(&s_peer);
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

    memset(&s_allocatee, 0, sizeof(s_allocatee));
    memset(s_allocatee_pool, 0, sizeof(s_allocatee_pool));
    canardInit(&s_allocatee, s_allocatee_pool, sizeof(s_allocatee_pool), peer_reception, NULL,
               NULL);
}

/* An addressless node may transmit allocator requests and nothing else. */
static void assert_only_allocation_requests(void)
{
    const FakeBus *bus = fake_port_bus();
    for (uint16_t i = 0; i < bus->count; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(CANARD_BROADCAST_NODE_ID, (uint8_t)(bus->frames[i].id & 0x7FU));
        TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                                (uint8_t)((bus->frames[i].id >> 8U) & 0x3U));
    }
}

static void test_starts_anonymous_and_silent(void)
{
    boot();

    TEST_ASSERT_FALSE(dronecan_node_id_is_set());
    TEST_ASSERT_EQUAL_UINT8(0U, canardGetLocalNodeID(dronecan_instance()));

    /* Nothing at all before the first request period elapses. */
    dronecan_spin_once();
    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    /* Several periods without a node ID: only the allocator requests leave the node. */
    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    for (uint32_t i = 0; i < 3U; i++)
    {
        dronecan_spin_once();
        fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    }

    const FakeBus *bus = fake_port_bus();
    TEST_ASSERT_TRUE(bus->count > 0U);
    assert_only_allocation_requests();

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    /* One transfer per request, no heartbeat and nothing else. */
    TEST_ASSERT_EQUAL_UINT64((uint64_t)bus->count, stats.transfers_tx);
    TEST_ASSERT_EQUAL_UINT64((uint64_t)bus->count, stats.frames_tx);
}

static void test_anonymous_node_dispatches_nothing(void)
{
    boot();
    dronecan_spin_once();

    /* Addressed to a node ID we do not have, so this is not our traffic. */
    peer_send_get_node_info(ALLOCATED_NODE_ID);
    pump(8U);

    /* Nor is a broadcast: the allocator's answer is the only one an addressless node
     * accepts. */
    peer_send_node_status();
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
    assert_only_allocation_requests();

    fake_port_bus_clear();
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

/* ---- DNA allocatee (uavcan.protocol.dynamic_node_id.Allocation) ---- */

#define UNIQUE_ID_LEN 16U
#define REQUEST_PERIOD_MIN_US \
    (UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS * 1000ULL)
#define REQUEST_PERIOD_MAX_US \
    (UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS * 1000ULL)
#define FOLLOWUP_DELAY_MAX_US \
    (UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS * 1000ULL)

/* What the fake port reports as the hardware unique id. */
static uint8_t uid_byte(uint8_t index)
{
    return (uint8_t)(0xA0U + index);
}

/* The only frame on the bus is our Allocation request for the given stage. */
static void assert_allocation_request(uint8_t offset)
{
    const FakeBus *bus = fake_port_bus();
    TEST_ASSERT_EQUAL_UINT16(1U, bus->count);

    const CanardCANFrame *frame = &bus->frames[0];

    /* Anonymous: no source node id, Allocation data type id, LOW priority. */
    TEST_ASSERT_EQUAL_UINT8(CANARD_BROADCAST_NODE_ID, (uint8_t)(frame->id & 0x7FU));
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                            (uint8_t)((frame->id >> 8U) & 0x3U));
    TEST_ASSERT_EQUAL_UINT8(CANARD_TRANSFER_PRIORITY_LOW, (uint8_t)((frame->id >> 24U) & 0x1FU));

    const uint8_t available = (uint8_t)(UNIQUE_ID_LEN - offset);
    const uint8_t len =
        (available > UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST)
            ? (uint8_t)
                  UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST
            : available;

    /* Tail array form: node id and the stage flag in the first byte, then the unique id
     * chunk and no array length byte, because the request is a classic anonymous frame. */
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(len + 2U), frame->data_len);
    TEST_ASSERT_EQUAL_UINT8(offset == 0U ? 1U : 0U, frame->data[0]);
    for (uint8_t i = 0; i < len; i++)
    {
        TEST_ASSERT_EQUAL_HEX8(uid_byte((uint8_t)(offset + i)), frame->data[1U + i]);
    }
    /* Single frame: start and end of transfer in the trailing byte. */
    TEST_ASSERT_EQUAL_HEX8(0xC0U, (uint8_t)(frame->data[len + 1U] & 0xC0U));
}

/* Nothing on the bus is ours as an allocatee, i.e. no request went out. */
static void assert_no_allocation_request(void)
{
    const FakeBus *bus = fake_port_bus();
    for (uint16_t i = 0; i < bus->count; i++)
    {
        TEST_ASSERT_TRUE((bus->frames[i].id & 0x7FU) != (uint32_t)CANARD_BROADCAST_NODE_ID);
    }
}

/* The allocator's answer: a broadcast from an addressed node carrying the prefix of a unique
 * id it has accepted. */
static void allocator_answer_for(uint8_t node_id, uint8_t uid_len, uint8_t uid_first)
{
    static uint8_t tid;
    struct uavcan_protocol_dynamic_node_id_Allocation msg;
    uint8_t payload[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];

    memset(&msg, 0, sizeof(msg));
    msg.node_id = node_id;
    msg.unique_id.len = uid_len;
    for (uint8_t i = 0; i < uid_len; i++)
    {
        msg.unique_id.data[i] = (uint8_t)(uid_first + i);
    }
    const uint32_t len = uavcan_protocol_dynamic_node_id_Allocation_encode(&msg, payload, true);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOW;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
    transfer.tao = true;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    TEST_ASSERT_TRUE(canardBroadcastObj(&s_peer, &transfer) > 0);
    flush_to_node(&s_peer);
}

/* An answer about our own unique id. */
static void allocator_answer(uint8_t node_id, uint8_t uid_len)
{
    allocator_answer_for(node_id, uid_len, 0xA0U);
}

/* Another allocatee asking: an anonymous Allocation request, like the one we send. */
static void other_allocatee_request(void)
{
    static uint8_t tid;
    struct uavcan_protocol_dynamic_node_id_Allocation msg;
    uint8_t payload[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];

    memset(&msg, 0, sizeof(msg));
    msg.node_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ANY_NODE_ID;
    msg.first_part_of_unique_id = true;
    msg.unique_id.len = 6U;
    memset(msg.unique_id.data, 0x11, msg.unique_id.len);
    const uint32_t len = uavcan_protocol_dynamic_node_id_Allocation_encode(&msg, payload, true);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeBroadcast;
    transfer.data_type_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
    transfer.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_LOW;
    transfer.payload = payload;
    transfer.payload_len = (uint16_t)len;
    transfer.tao = true;
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;

    TEST_ASSERT_TRUE(canardBroadcastObj(&s_allocatee, &transfer) > 0);
    flush_to_node(&s_allocatee);
}

/* The first request of a test, i.e. the one every DNA test starts from. */
static void first_request(void)
{
    fake_port_advance(REQUEST_PERIOD_MAX_US + 1000U);
    dronecan_spin_once();
    assert_allocation_request(0U);
    fake_port_bus_clear();
}

static void test_dna_requests_id_after_request_period(void)
{
    boot();

    /* Rule A: the request period has to elapse, and it cannot be shorter than its minimum. */
    dronecan_spin_once();
    fake_port_advance(REQUEST_PERIOD_MIN_US - 1000U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance((REQUEST_PERIOD_MAX_US - REQUEST_PERIOD_MIN_US) + 1000U);
    dronecan_spin_once();

    assert_allocation_request(0U);
    TEST_ASSERT_FALSE(dronecan_node_id_is_set());

    /* Unanswered, it repeats in the next period. */
    fake_port_bus_clear();
    fake_port_advance(REQUEST_PERIOD_MAX_US + 1000U);
    dronecan_spin_once();
    assert_allocation_request(0U);
}

static void test_dna_allocates_in_three_stages(void)
{
    boot();
    first_request();

    /* Rule D: a confirmed prefix is followed up after the follow up delay, not the request
     * period. */
    allocator_answer(ALLOCATED_NODE_ID, 6U);
    dronecan_spin_once();
    fake_port_advance(FOLLOWUP_DELAY_MAX_US);
    dronecan_spin_once();
    assert_allocation_request(6U);
    TEST_ASSERT_FALSE(dronecan_node_id_is_set());
    fake_port_bus_clear();

    allocator_answer(ALLOCATED_NODE_ID, 12U);
    dronecan_spin_once();
    fake_port_advance(FOLLOWUP_DELAY_MAX_US);
    dronecan_spin_once();
    assert_allocation_request(12U);
    fake_port_bus_clear();

    /* Rule E: the whole unique id, so the allocation is complete. */
    allocator_answer(ALLOCATED_NODE_ID, UNIQUE_ID_LEN);
    dronecan_spin_once();

    TEST_ASSERT_TRUE(dronecan_node_id_is_set());
    TEST_ASSERT_EQUAL_UINT8(ALLOCATED_NODE_ID, canardGetLocalNodeID(dronecan_instance()));

    /* The heartbeat of the freshly addressed node leaves without waiting for a period. */
    TEST_ASSERT_EQUAL_UINT16(1U, fake_port_bus()->count);
    TEST_ASSERT_EQUAL_HEX32(((uint32_t)CANARD_TRANSFER_PRIORITY_LOW << 24U) |
                                ((uint32_t)UAVCAN_PROTOCOL_NODESTATUS_ID << 8U) |
                                (uint32_t)ALLOCATED_NODE_ID,
                            fake_port_bus()->frames[0].id & CANARD_CAN_EXT_ID_MASK);

    /* Rule E ends the subscription: later Allocation traffic no longer asks for anything. */
    fake_port_bus_clear();
    allocator_answer(ALLOCATED_NODE_ID, UNIQUE_ID_LEN);
    fake_port_advance(3U * REQUEST_PERIOD_MAX_US);
    dronecan_spin_once();
    assert_no_allocation_request();
}

static void test_dna_ignores_another_unique_id(void)
{
    boot();
    first_request();

    /* An answer about somebody else's unique id drops the stage and restarts the period. */
    allocator_answer_for(ALLOCATED_NODE_ID, 6U, 0x50U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance(REQUEST_PERIOD_MIN_US - 1000U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance((REQUEST_PERIOD_MAX_US - REQUEST_PERIOD_MIN_US) + 1000U);
    dronecan_spin_once();

    /* Back to a first stage request. */
    assert_allocation_request(0U);
    TEST_ASSERT_FALSE(dronecan_node_id_is_set());
}

static void test_dna_restarts_on_other_allocatee(void)
{
    boot();
    first_request();

    /* Rule C: another allocatee's request restarts our timer. */
    other_allocatee_request();
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance(REQUEST_PERIOD_MIN_US - 1000U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance((REQUEST_PERIOD_MAX_US - REQUEST_PERIOD_MIN_US) + 1000U);
    dronecan_spin_once();
    assert_allocation_request(0U);
}

static void test_dna_keeps_the_minimum_request_period(void)
{
    boot();
    first_request();

    fake_port_advance(REQUEST_PERIOD_MIN_US - 1000U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);

    fake_port_advance((REQUEST_PERIOD_MAX_US - REQUEST_PERIOD_MIN_US) + 1000U);
    dronecan_spin_once();
    assert_allocation_request(0U);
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
    RUN_TEST(test_dna_requests_id_after_request_period);
    RUN_TEST(test_dna_allocates_in_three_stages);
    RUN_TEST(test_dna_ignores_another_unique_id);
    RUN_TEST(test_dna_restarts_on_other_allocatee);
    RUN_TEST(test_dna_keeps_the_minimum_request_period);
    return UNITY_END();
}
