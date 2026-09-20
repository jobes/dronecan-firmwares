/* The client request slots of the transport (dronecan_client_expect_response()): a request is
 * matched by its data type id and the node it was sent to, the answer only counts when its
 * transfer id is the request's, an answer ends the expectation, and the table holds
 * DRONECAN_MAX_CLIENT_REQUESTS of them.
 *
 * The answers are built by a second libcanard instance, the way a peer sends them, and handed to
 * the node through its RX ring - the real path, no shortcut into the matcher. */
#include "unity.h"

#include <string.h>

#include "dronecan.h"
#include "dronecan_config.h"
#include "fake_port.h"

/* Stands in for any service: the slots do not decode the payload, they match the envelope. A
 * service data type id is 8 bits (the frame carries the destination node id and the
 * request/response flag next to it), unlike a message id. */
#define TEST_TYPE_ID 200U
#define TEST_SIGNATURE 0x0123456789ABCDEFULL

#define SERVER_A 10U
#define SERVER_OTHER (SERVER_A + DRONECAN_MAX_CLIENT_REQUESTS)

static const uint8_t s_answer[2] = {0xAAU, 0xBBU};

static uint8_t s_peer_pool[1024];
static CanardInstance s_peer;
static uint8_t s_node_id;

static uint32_t s_calls;
static uint8_t s_last_source;
static uint8_t s_last_transfer_id;
static uint8_t s_last_len;
static uint8_t s_last_payload[4];

static void on_answer(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;
    s_calls++;
    s_last_source = transfer->source_node_id;
    s_last_transfer_id = transfer->transfer_id;
    s_last_len = (uint8_t)transfer->payload_len;
    const uint16_t copy = (transfer->payload_len < sizeof(s_last_payload))
                              ? (uint16_t)transfer->payload_len
                              : (uint16_t)sizeof(s_last_payload);
    memcpy(s_last_payload, transfer->payload_head, copy);
}

static void setup(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);

    /* An addressless node refuses every response, so the test needs one. A build with a fixed
     * DRONECAN_NODE_ID already has it from dronecan_init() and this is skipped. */
    if (!dronecan_node_id_is_set())
    {
        TEST_ASSERT_TRUE(dronecan_set_node_id(42U));
    }
    s_node_id = canardGetLocalNodeID(dronecan_instance());

    memset(s_peer_pool, 0, sizeof(s_peer_pool));
    canardInit(&s_peer, s_peer_pool, sizeof(s_peer_pool), NULL, NULL, NULL);
    canardSetLocalNodeID(&s_peer, SERVER_A);

    s_calls = 0U;
    s_last_source = 0U;
    s_last_transfer_id = 0U;
    s_last_len = 0U;
    memset(s_last_payload, 0, sizeof(s_last_payload));
}

/* One answer from that server, carrying that transfer id, delivered like a frame on the bus. */
static void send_answer(uint8_t source_node_id, uint8_t transfer_id)
{
    uint8_t tid = transfer_id;

    /* libcanard only accepts a node id once, and the source of a frame is the sending instance's
     * own id, so the peer has to forget the previous one. */
    canardForgetLocalNodeID(&s_peer);
    canardSetLocalNodeID(&s_peer, source_node_id);

    CanardTxTransfer transfer;
    canardInitTxTransfer(&transfer);
    transfer.transfer_type = CanardTransferTypeResponse;
    transfer.data_type_signature = TEST_SIGNATURE;
    transfer.data_type_id = TEST_TYPE_ID;
    transfer.inout_transfer_id = &tid;
    transfer.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
    transfer.payload = s_answer;
    transfer.payload_len = sizeof(s_answer);
#if CANARD_ENABLE_DEADLINE
    transfer.deadline_usec = fake_port_time_us() + 1000000ULL;
#endif
#if CANARD_ENABLE_TAO_OPTION
    transfer.tao = true;
#endif

    TEST_ASSERT_GREATER_THAN(0, canardRequestOrRespondObj(&s_peer, s_node_id, &transfer));

    const CanardCANFrame *queued = canardPeekTxQueue(&s_peer);
    TEST_ASSERT_NOT_NULL(queued);
    CanardCANFrame frame = *queued;
    canardPopTxQueue(&s_peer);

    TEST_ASSERT_TRUE(dronecan_rx_push_from_isr(&frame));
    dronecan_spin_once();
}

static void test_an_answer_is_dispatched_and_ends_the_expectation(void)
{
    setup();

    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 5U, on_answer));
    send_answer(SERVER_A, 5U);

    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
    TEST_ASSERT_EQUAL_UINT8(SERVER_A, s_last_source);
    TEST_ASSERT_EQUAL_UINT8(5U, s_last_transfer_id);
    TEST_ASSERT_EQUAL_UINT8(2U, s_last_len);
    TEST_ASSERT_EQUAL_UINT8(s_answer[0], s_last_payload[0]);
    TEST_ASSERT_EQUAL_UINT8(s_answer[1], s_last_payload[1]);

    /* The expectation is spent: the same answer again reaches nobody. */
    send_answer(SERVER_A, 5U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
}

static void test_a_late_answer_is_dropped_and_the_request_survives(void)
{
    setup();

    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 5U, on_answer));

    /* The answer to a previous attempt of the same request: same node, same type, other id. */
    send_answer(SERVER_A, 6U);
    TEST_ASSERT_EQUAL_UINT32(0U, s_calls);

    /* The request's own answer is still expected. */
    send_answer(SERVER_A, 5U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
}

static void test_an_answer_from_another_node_is_not_accepted(void)
{
    setup();

    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 5U, on_answer));
    send_answer(SERVER_OTHER, 5U);

    TEST_ASSERT_EQUAL_UINT32(0U, s_calls);
}

static void test_the_table_fills_up_and_a_retry_updates_its_slot(void)
{
    setup();

    for (uint8_t i = 0U; i < DRONECAN_MAX_CLIENT_REQUESTS; i++)
    {
        TEST_ASSERT_TRUE(dronecan_client_expect_response((uint8_t)(SERVER_A + i), TEST_TYPE_ID,
                                                         TEST_SIGNATURE, (uint8_t)(1U + i),
                                                         on_answer));
    }
    /* One more than there are slots. */
    TEST_ASSERT_FALSE(dronecan_client_expect_response(
        (uint8_t)(SERVER_A + DRONECAN_MAX_CLIENT_REQUESTS), TEST_TYPE_ID, TEST_SIGNATURE, 1U,
        on_answer));

    /* A retry of an outstanding request is the same pair: it updates that slot, which is why it
     * still fits and why the answer now has to carry the new transfer id. */
    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 30U, on_answer));
    send_answer(SERVER_A, 1U);
    TEST_ASSERT_EQUAL_UINT32(0U, s_calls);
    send_answer(SERVER_A, 30U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
}

/* The wire carries 5 bits of transfer id, so the slot has to compare what the frame can hold: a
 * counter wider than that would otherwise never match, and the download would stall for good
 * once it got there. */
static void test_a_wide_transfer_id_counter_still_matches(void)
{
    setup();

    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 33U, on_answer));
    send_answer(SERVER_A, 1U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
    TEST_ASSERT_EQUAL_UINT8(1U, s_last_transfer_id);
}

static void test_clear_frees_the_slot(void)
{
    setup();

    TEST_ASSERT_TRUE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 1U, on_answer));
    TEST_ASSERT_FALSE(dronecan_client_clear_response(SERVER_OTHER, TEST_TYPE_ID));
    TEST_ASSERT_TRUE(dronecan_client_clear_response(SERVER_A, TEST_TYPE_ID));

    /* Nothing expects it any more, and the slot can be used again. */
    send_answer(SERVER_A, 1U);
    TEST_ASSERT_EQUAL_UINT32(0U, s_calls);

    TEST_ASSERT_TRUE(dronecan_client_expect_response(SERVER_OTHER, TEST_TYPE_ID, TEST_SIGNATURE,
                                                     2U, on_answer));
    send_answer(SERVER_OTHER, 2U);
    TEST_ASSERT_EQUAL_UINT32(1U, s_calls);
    TEST_ASSERT_EQUAL_UINT8(SERVER_OTHER, s_last_source);
}

static void test_invalid_requests_are_refused(void)
{
    setup();

    /* Node 0 is the allocator's, and a request is only ever sent to a real node. */
    TEST_ASSERT_FALSE(
        dronecan_client_expect_response(0U, TEST_TYPE_ID, TEST_SIGNATURE, 1U, on_answer));
    TEST_ASSERT_FALSE(dronecan_client_expect_response((uint8_t)(CANARD_MAX_NODE_ID + 1U),
                                                      TEST_TYPE_ID, TEST_SIGNATURE, 1U, on_answer));
    TEST_ASSERT_FALSE(
        dronecan_client_expect_response(SERVER_A, TEST_TYPE_ID, TEST_SIGNATURE, 1U, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_an_answer_is_dispatched_and_ends_the_expectation);
    RUN_TEST(test_a_late_answer_is_dropped_and_the_request_survives);
    RUN_TEST(test_an_answer_from_another_node_is_not_accepted);
    RUN_TEST(test_the_table_fills_up_and_a_retry_updates_its_slot);
    RUN_TEST(test_a_wide_transfer_id_counter_still_matches);
    RUN_TEST(test_clear_frees_the_slot);
    RUN_TEST(test_invalid_requests_are_refused);
    return UNITY_END();
}
