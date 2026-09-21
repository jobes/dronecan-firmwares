#include "unity.h"

#include "dronecan.h"
#include "dronecan_can_bitrate.h"
#include "dronecan_params.h"
#include "fake_port.h"

/* The arbitration bit rate the node finds for itself, over the fake controller. What proves a
 * rate is what the transport counts: a frame that arrived, or one of ours that was acknowledged
 * (the fake only acknowledges at the rate of its bus). The cores of these tests are therefore the
 * two counters, the port calls the sweep makes, and the one write to the store. */

#define PARAM_NAME "can_arbitration_bitrate_kbps"
#define PARAM_NAME_LEN 28U

/* A store that behaves like the flash one (the idiom of test_params.c). */
static uint8_t s_blob[DRONECAN_PARAM_BLOB_MAX];
static uint16_t s_blob_len;
static uint32_t s_store_saves;

static bool store_save(void)
{
    s_store_saves++;
    s_blob_len = dronecan_params_serialize(s_blob, (uint16_t)sizeof(s_blob));
    return s_blob_len != 0U;
}

static bool store_load(void)
{
    return (s_blob_len != 0U) && dronecan_params_deserialize(s_blob, s_blob_len);
}

static bool store_erase(void)
{
    s_blob_len = 0U;
    return true;
}

static const DroneCanParamStore s_store = {
    .save = store_save,
    .erase = store_erase,
    .load = store_load,
};

static const DroneCanParamDescriptor *bitrate_param(void)
{
    const DroneCanParamDescriptor *param = dronecan_param_by_name(PARAM_NAME, PARAM_NAME_LEN);
    TEST_ASSERT_NOT_NULL(param);
    return param;
}

static int32_t reported_kbps(void)
{
    return *(int32_t *)bitrate_param()->value;
}

/* A boot, the way a firmware does it: the module's table is the only one, so its parameter is
 * index 0. s_blob_before_boot is what an earlier boot left in the store. */
static void boot(const DroneCanPort *port)
{
    fake_port_reset();
    dronecan_params_set_store(&s_store);
    dronecan_params_install(NULL, 0U);
    dronecan_can_bitrate_install();
    dronecan_init(port);
    (void)dronecan_params_load();
}

static void forget_store(void)
{
    s_blob_len = 0U;
    s_store_saves = 0U;
}

/* Runs the core for that long in 1 ms steps, which is well inside the sample interval of the
 * detector, so a lock is noticed and a window ends where the test expects it. */
static void run_us(uint64_t total_us)
{
    for (uint64_t done = 0U; done < total_us; done += 1000U)
    {
        fake_port_advance(1000U);
        dronecan_spin_once();
    }
}

/* A bus that answers at 1 Mbit/s, which is the rate the node boots with when the store is empty. */
static void test_the_rate_the_node_boots_with_is_programmed_first(void)
{
    forget_store();
    boot(&fake_port);

    TEST_ASSERT_EQUAL_UINT32(0U, fake_bitrate_calls);

    run_us(1000U);
    TEST_ASSERT_EQUAL_UINT32(1U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(1000000U, fake_bitrate_bps);
    TEST_ASSERT_EQUAL_INT32(1000, reported_kbps());
}

/* The first boot on a bus that runs at 500 kbit/s: the 1 Mbit/s the node starts with gets no
 * answer, and the rate that does answer is remembered. */
static void test_a_bus_at_another_rate_is_found_and_remembered(void)
{
    forget_store();
    boot(&fake_port);
    fake_port_set_bus_bitrate(500000U);

    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US + DRONECAN_CAN_BITRATE_ATTEMPT_US);
    TEST_ASSERT_EQUAL_UINT32(2U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(500000U, fake_bitrate_bps);

    /* The write waits for the allocation the rate proved, and here one never comes. */
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);
    run_us(DRONECAN_CAN_BITRATE_SAVE_DELAY_US);
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());

    /* And the rate is locked: no further attempt, however long the node runs. */
    const uint32_t calls = fake_bitrate_calls;
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 3U);
    TEST_ASSERT_EQUAL_UINT32(calls, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(500000U, fake_bitrate_bps);
}

/* The second boot: the value comes back from the store, is tried first, and needs no write. */
static void test_the_stored_rate_is_tried_first_and_not_written_again(void)
{
    forget_store();
    boot(&fake_port);
    fake_port_set_bus_bitrate(500000U);
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 2U + DRONECAN_CAN_BITRATE_SAVE_DELAY_US);
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);

    /* Same store content, a fresh boot. */
    s_store_saves = 0U;
    boot(&fake_port);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());

    fake_port_set_bus_bitrate(500000U);
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 3U);
    TEST_ASSERT_EQUAL_UINT32(1U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);
}

/* Nobody talks and nobody acknowledges: the sweep keeps walking the candidates and the
 * parameter reports the rate it is trying, never a "not known" placeholder. */
static void test_a_silent_bus_keeps_the_sweep_going(void)
{
    forget_store();
    boot(&fake_port);
    /* Nothing on the wire acknowledges anything, which is what a lone node sees. */
    fake_port_stall_completions(true);

    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US + 2000U);
    TEST_ASSERT_EQUAL_UINT32(2U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(500000U, fake_bitrate_bps);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());

    /* The rest of the candidates, then the first one again. */
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 4U + 20000U);
    TEST_ASSERT_EQUAL_UINT32(6U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);
}

/* A frame from another node at the rate in force is proof enough, a node id is not needed. */
static void test_a_received_frame_locks_the_rate(void)
{
    const uint8_t payload[8] = {1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    forget_store();
    boot(&fake_port);

    run_us(1000U);
    fake_port_inject_rx(0x18D01900U, payload, sizeof(payload));
    run_us(DRONECAN_CAN_BITRATE_SAMPLE_US * 2U);

    TEST_ASSERT_EQUAL_UINT32(1U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(1000000U, fake_bitrate_bps);

    /* Locked: the sweep does not continue, and the rate the node booted with is not written. */
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 3U);
    TEST_ASSERT_EQUAL_UINT32(1U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);
}

/* A rate the controller's clock cannot generate is skipped instead of ending the sweep. */
static void test_a_refused_rate_is_skipped(void)
{
    forget_store();
    boot(&fake_port);
    fake_bitrate_max = 500000U;
    fake_port_set_bus_bitrate(500000U);

    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US + 2000U);
    TEST_ASSERT_EQUAL_UINT32(2U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(500000U, fake_bitrate_bps);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());
}

/* Nothing to hunt with: the rate the controller was initialized with is the answer, and no
 * attempt is made at all. */
static void test_a_port_that_cannot_program_a_rate_is_left_alone(void)
{
    forget_store();
    boot(&fake_port_without_bitrate);

    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 3U);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_bitrate_calls);
    TEST_ASSERT_EQUAL_INT32(DRONECAN_CAN_BITRATE_DEFAULT_KBPS, reported_kbps());
    TEST_ASSERT_EQUAL_UINT32(0U, s_store_saves);
}

/* The allocation completing is the strongest proof there is - the allocator only heard the
 * requests that were timed for its bus - and it can arrive between two samples. */
static void test_a_node_id_locks_the_rate_and_is_remembered(void)
{
    forget_store();
    boot(&fake_port);
    /* Nothing is acknowledged, so only the address can prove anything here. */
    fake_port_stall_completions(true);

    /* The rate the sweep is asked to start with is not the one the node will end up on. */
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US + 2000U);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());

    TEST_ASSERT_TRUE(dronecan_set_node_id(42U));
    run_us(2000U);

    const uint32_t calls = fake_bitrate_calls;
    TEST_ASSERT_EQUAL_UINT32(1U, s_store_saves);
    run_us(DRONECAN_CAN_BITRATE_ATTEMPT_US * 3U);
    TEST_ASSERT_EQUAL_UINT32(calls, fake_bitrate_calls);

    /* The next boot starts from what was written. */
    boot(&fake_port);
    TEST_ASSERT_EQUAL_INT32(500, reported_kbps());
}

/* The value belongs to the bus: a client can read it, and a write is refused. */
static void test_the_parameter_is_read_only(void)
{
    forget_store();
    boot(&fake_port);

    const DroneCanParamDescriptor *param = bitrate_param();
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_INT, param->type);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_FLAG_READ_ONLY | DRONECAN_PARAM_FLAG_HAS_DEFAULT,
                            param->flags);
    TEST_ASSERT_EQUAL_INT32(DRONECAN_CAN_BITRATE_DEFAULT_KBPS, param->default_value.integer);

    TEST_ASSERT_FALSE(dronecan_param_set_int(param, 250));
    TEST_ASSERT_EQUAL_INT32(DRONECAN_CAN_BITRATE_DEFAULT_KBPS, reported_kbps());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_rate_the_node_boots_with_is_programmed_first);
    RUN_TEST(test_a_bus_at_another_rate_is_found_and_remembered);
    RUN_TEST(test_the_stored_rate_is_tried_first_and_not_written_again);
    RUN_TEST(test_a_silent_bus_keeps_the_sweep_going);
    RUN_TEST(test_a_received_frame_locks_the_rate);
    RUN_TEST(test_a_refused_rate_is_skipped);
    RUN_TEST(test_a_node_id_locks_the_rate_and_is_remembered);
    RUN_TEST(test_a_port_that_cannot_program_a_rate_is_left_alone);
    RUN_TEST(test_the_parameter_is_read_only);
    return UNITY_END();
}
