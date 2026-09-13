#include "unity.h"

#include <string.h>

#include <uavcan.protocol.NodeStatus.h>

#include "dronecan.h"
#include "fake_port.h"
#include "msgs/msg_node_status.h"

static void setup(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
}

static void test_heartbeat_id_and_cadence(void)
{
    setup();

    /* First spin publishes immediately. */
    dronecan_spin_once();
    FakeBus *bus = fake_port_bus();
    TEST_ASSERT_EQUAL_UINT16(1U, bus->count);

    const CanardCANFrame *first = &bus->frames[0];
    const uint32_t expected_id = ((uint32_t)CANARD_TRANSFER_PRIORITY_LOW << 24U) |
                                 ((uint32_t)UAVCAN_PROTOCOL_NODESTATUS_ID << 8U) |
                                 (uint32_t)DRONECAN_NODE_ID;
    TEST_ASSERT_EQUAL_HEX32(expected_id, first->id & CANARD_CAN_EXT_ID_MASK);
    TEST_ASSERT_TRUE((first->id & CANARD_CAN_FRAME_EFF) != 0U);
    TEST_ASSERT_FALSE(first->canfd);
    /* payload + tail byte (start/end of transfer bits + transfer id) */
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE + 1U, first->data_len);
    TEST_ASSERT_EQUAL_HEX8(0xC0U, (uint8_t)(first->data[first->data_len - 1U] & 0xE0U));

    const uint8_t first_tid = (uint8_t)(first->data[first->data_len - 1U] & 0x1FU);

    /* Half a period later: nothing new. */
    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(1U, bus->count);

    /* Full period: second heartbeat, transfer id incremented. */
    fake_port_advance(DRONECAN_STATUS_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(2U, bus->count);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)((first_tid + 1U) & 0x1FU),
                            (uint8_t)(bus->frames[1].data[bus->frames[1].data_len - 1U] & 0x1FU));

    /* uptime_sec is the first payload field, 1 s after the first heartbeat. */
    TEST_ASSERT_EQUAL_UINT8(1U, bus->frames[1].data[0]);
}

static void test_stats_counters(void)
{
    setup();
    dronecan_spin_once();

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT64(1U, stats.transfers_tx);
    TEST_ASSERT_EQUAL_UINT64(1U, stats.frames_tx);
    TEST_ASSERT_EQUAL_UINT32(0U, stats.rx_overflow);
}

static void test_rx_ring_overflow_is_counted(void)
{
    setup();

    CanardCANFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = CANARD_CAN_FRAME_EFF | 0x100U;
    frame.data_len = 2U;
    frame.data[1] = 0xC0U;

    uint32_t accepted = 0U;
    /* The ring keeps RING_FRAMES-1 entries. */
    for (uint32_t i = 0; i < DRONECAN_RX_RING_FRAMES + 4U; i++)
    {
        if (dronecan_rx_push_from_isr(&frame))
        {
            accepted++;
        }
    }

    TEST_ASSERT_EQUAL_UINT32(DRONECAN_RX_RING_FRAMES - 1U, accepted);

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT32(5U, stats.rx_overflow);
}

static void test_stalled_bus_keeps_queue_bounded(void)
{
    setup();
    fake_port_force_tx(DRONECAN_TX_BUSY);

    for (uint32_t i = 0; i < 10U; i++)
    {
        fake_port_advance(DRONECAN_STATUS_PERIOD_US);
        dronecan_spin_once();
    }

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_TRUE(stats.tx_busy > 0U);
    TEST_ASSERT_EQUAL_UINT64(10U, stats.transfers_tx);
    TEST_ASSERT_EQUAL_UINT64(0U, stats.frames_tx);
    /* A transfer the stalled bus cannot carry is aborted at the deadline. */
    TEST_ASSERT_TRUE(stats.tx_aborted > 0U);

    /* CANARD_ENABLE_DEADLINE + canardCleanupStaleTransfers() keep this bounded. */
    const CanardPoolAllocatorStatistics pool = dronecan_get_pool_stats();
    TEST_ASSERT_TRUE_MESSAGE(pool.current_usage_blocks <= 3U, "tx queue grew without bound");
    TEST_ASSERT_TRUE_MESSAGE(pool.peak_usage_blocks <= 4U, "tx queue peak too high");
}

static void test_tx_error_is_counted(void)
{
    setup();
    fake_port_force_tx(DRONECAN_TX_ERROR);

    dronecan_spin_once();

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT32(1U, stats.tx_error);
    TEST_ASSERT_EQUAL_UINT64(0U, stats.frames_tx);
    TEST_ASSERT_EQUAL_UINT16(0U, fake_port_bus()->count);
}

/* The standard counts frames that reached the bus, not frames the controller accepted. */
static void test_frames_tx_counts_transmitted_not_accepted(void)
{
    setup();

    DroneCanStats stats;
    dronecan_spin_once();
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT64(1U, stats.frames_tx);

    /* Nothing on the bus acknowledges anything from now on. */
    fake_port_stall_completions(true);
    fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    dronecan_spin_once();

    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT16(2U, fake_port_bus()->count); /* the port took it */
    TEST_ASSERT_EQUAL_UINT64(1U, stats.frames_tx);        /* the bus never did */
}

/* A port that owns no queue counts an accepted frame as transmitted. */
static void test_frames_tx_falls_back_without_completion_hook(void)
{
    fake_port_reset();
    dronecan_init(&fake_port_without_tx_status);

    dronecan_spin_once();

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    TEST_ASSERT_EQUAL_UINT64(1U, stats.frames_tx);
}

static void test_canfd_switch_takes_effect_without_reinit(void)
{
    setup();

    /* Default is classic CAN 2.0B. */
    TEST_ASSERT_FALSE(dronecan_canfd_enabled());
    dronecan_spin_once();
    TEST_ASSERT_FALSE(fake_port_bus()->frames[0].canfd);

    /* Switch on: the next heartbeat leaves as an FD format frame. */
    dronecan_set_canfd(true);
    TEST_ASSERT_TRUE(dronecan_canfd_enabled());
    fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    dronecan_spin_once();
    TEST_ASSERT_TRUE(fake_port_bus()->frames[1].canfd);
    /* Small payloads stay one frame, they are not padded to 64 bytes. */
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE + 1U,
                            fake_port_bus()->frames[1].data_len);

    /* Switch back on the fly. */
    dronecan_set_canfd(false);
    fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    dronecan_spin_once();
    TEST_ASSERT_FALSE(fake_port_bus()->frames[2].canfd);

    /* The switch is runtime state only: a re-init goes back to DRONECAN_CANFD_DEFAULT. */
    dronecan_set_canfd(true);
    TEST_ASSERT_TRUE(dronecan_canfd_enabled());
    dronecan_init(&fake_port);
    TEST_ASSERT_FALSE(dronecan_canfd_enabled());
}

/* The port reports an init failure through health and vendor_specific_status_code, so
 * those must really reach the bus. Decoded with the generated decoder on purpose: the
 * DSDL bit packing is not something a test should re-implement by hand. */
static void test_node_status_field_layout(void)
{
    setup();

    dronecan_node_status_set_health(DRONECAN_HEALTH_CRITICAL);
    dronecan_node_status_set_mode(DRONECAN_MODE_MAINTENANCE);
    dronecan_node_status_set_vendor_status_code(1234U);
    dronecan_spin_once();

    const CanardCANFrame *frame = &fake_port_bus()->frames[0];
    TEST_ASSERT_EQUAL_UINT8(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE + 1U, frame->data_len);

    CanardRxTransfer transfer;
    memset(&transfer, 0, sizeof(transfer));
    transfer.payload_head = frame->data;
    transfer.payload_len = UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE;
    transfer.tao = true;

    struct uavcan_protocol_NodeStatus parsed;
    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_FALSE(uavcan_protocol_NodeStatus_decode(&transfer, &parsed));

    TEST_ASSERT_EQUAL_UINT32(0U, parsed.uptime_sec);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_HEALTH_CRITICAL, parsed.health);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_MODE_MAINTENANCE, parsed.mode);
    TEST_ASSERT_EQUAL_UINT16(1234U, parsed.vendor_specific_status_code);
}

/* The stack boots in INITIALIZATION and only the application switches the node to
 * OPERATIONAL. Must run before every test that calls a status setter: the status block is
 * static and dronecan_init() does not reset it. */
static void test_default_mode_is_initialization(void)
{
    setup();

    struct uavcan_protocol_NodeStatus status;
    memset(&status, 0, sizeof(status));
    dronecan_node_status_get(&status);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_MODE_INITIALIZATION, status.mode);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_HEALTH_OK, status.health);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_heartbeat_id_and_cadence);
    RUN_TEST(test_default_mode_is_initialization);
    RUN_TEST(test_node_status_field_layout);
    RUN_TEST(test_canfd_switch_takes_effect_without_reinit);
    RUN_TEST(test_stats_counters);
    RUN_TEST(test_rx_ring_overflow_is_counted);
    RUN_TEST(test_stalled_bus_keeps_queue_bounded);
    RUN_TEST(test_tx_error_is_counted);
    RUN_TEST(test_frames_tx_counts_transmitted_not_accepted);
    RUN_TEST(test_frames_tx_falls_back_without_completion_hook);
    return UNITY_END();
}
