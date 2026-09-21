#include "unity.h"

#include "dronecan.h"
#include "dronecan_can_params.h"
#include "dronecan_params.h"
#include "fake_port.h"

/* The shared CAN transport parameters, installed on top of a firmware table the way a firmware
 * does it. No transport is needed: every write goes through the same setters the GetSet service
 * calls, and what a refused write leaves in force is the value the service then answers. */

#define CANFD_NAME "canfd_enabled"
#define CANFD_NAME_LEN 13U
#define CANFD_BITRATE_NAME "canfd_data_bitrate_mbps"
#define CANFD_BITRATE_NAME_LEN 23U

static int32_t s_own;

static const DroneCanParamDescriptor s_own_params[] = {
    {
        .name = "own",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.integer = 7},
        .value = &s_own,
    },
};

static void boot(const DroneCanPort *port)
{
    fake_port_reset();
    s_own = 7;
    dronecan_params_install(s_own_params, 1U);
    dronecan_can_params_install();
    dronecan_init(port);
}

static const DroneCanParamDescriptor *canfd_param(void)
{
    const DroneCanParamDescriptor *param = dronecan_param_by_name(CANFD_NAME, CANFD_NAME_LEN);
    TEST_ASSERT_NOT_NULL(param);
    return param;
}

static const DroneCanParamDescriptor *bitrate_param(void)
{
    const DroneCanParamDescriptor *param =
        dronecan_param_by_name(CANFD_BITRATE_NAME, CANFD_BITRATE_NAME_LEN);
    TEST_ASSERT_NOT_NULL(param);
    return param;
}

static void test_shared_table_is_appended_after_the_firmware_table(void)
{
    boot(&fake_port);

    /* The firmware's own table keeps index 0; the shared one follows. */
    TEST_ASSERT_EQUAL_PTR(&s_own, dronecan_param_by_index(0U)->value);
    TEST_ASSERT_EQUAL_PTR(canfd_param(), dronecan_param_by_index(1U));
    TEST_ASSERT_EQUAL_PTR(bitrate_param(), dronecan_param_by_index(2U));
    TEST_ASSERT_NULL(dronecan_param_by_index(3U));
}

static void test_defaults_and_bounds_are_the_transport_ones(void)
{
    boot(&fake_port);

    const DroneCanParamDescriptor *canfd = canfd_param();
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_BOOL, canfd->type);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_FLAG_HAS_DEFAULT, canfd->flags);
    TEST_ASSERT_FALSE(canfd->default_value.boolean);

    const DroneCanParamDescriptor *bitrate = bitrate_param();
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_INT, bitrate->type);
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                                DRONECAN_PARAM_FLAG_HAS_MAX,
                            bitrate->flags);
    TEST_ASSERT_EQUAL_INT32(0, bitrate->default_value.integer);
    TEST_ASSERT_EQUAL_INT32(0, bitrate->min_value.integer);
    TEST_ASSERT_EQUAL_INT32(5, bitrate->max_value.integer);
    /* Mbit/s, so the default is the arbitration rate and 5 is the fastest FD data phase. */
    TEST_ASSERT_EQUAL_INT32(0, *(int32_t *)bitrate->value);
}

static void test_init_applies_the_configured_data_rate(void)
{
    boot(&fake_port);

    TEST_ASSERT_EQUAL_UINT32(1U, fake_data_bitrate_calls);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_CANFD_DATA_BITRATE_DEFAULT, fake_data_bitrate_bps);
    TEST_ASSERT_EQUAL_UINT32(DRONECAN_CANFD_DATA_BITRATE_DEFAULT, dronecan_canfd_data_bitrate());
}

static void test_canfd_write_switches_the_transport(void)
{
    boot(&fake_port);

    TEST_ASSERT_TRUE(dronecan_param_set_bool(canfd_param(), true));
    TEST_ASSERT_TRUE(dronecan_canfd_enabled());
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(1U, fake_port_bus()->count);
    TEST_ASSERT_TRUE(fake_port_bus()->frames[0].canfd);

    TEST_ASSERT_TRUE(dronecan_param_set_bool(canfd_param(), false));
    TEST_ASSERT_FALSE(dronecan_canfd_enabled());
    fake_port_advance(DRONECAN_STATUS_PERIOD_US);
    dronecan_spin_once();
    TEST_ASSERT_FALSE(fake_port_bus()->frames[1].canfd);
}

static void test_bitrate_write_reaches_the_port(void)
{
    boot(&fake_port);

    TEST_ASSERT_TRUE(dronecan_param_set_int(bitrate_param(), 2));

    /* The parameter is Mbit/s, the transport and the port are bit/s. */
    TEST_ASSERT_EQUAL_UINT32(2000000U, dronecan_canfd_data_bitrate());
    TEST_ASSERT_EQUAL_UINT32(2000000U, fake_data_bitrate_bps);
    TEST_ASSERT_EQUAL_INT32(2, *(int32_t *)bitrate_param()->value);
}

static void test_refused_bitrate_answers_the_value_in_force(void)
{
    boot(&fake_port);
    /* A controller that cannot go past 4 Mbit/s, e.g. one whose clock cannot divide 5. */
    fake_data_bitrate_max = 4000000U;

    TEST_ASSERT_TRUE(dronecan_param_set_int(bitrate_param(), 4));
    TEST_ASSERT_TRUE(dronecan_param_set_int(bitrate_param(), 5));

    /* The set took the value, the callback refused it, and the parameter reads the rate that is
     * really in force: a GetSet response is built from this after the write. */
    TEST_ASSERT_EQUAL_INT32(4, *(int32_t *)bitrate_param()->value);
    TEST_ASSERT_EQUAL_UINT32(4000000U, dronecan_canfd_data_bitrate());
    TEST_ASSERT_EQUAL_UINT32(4000000U, fake_data_bitrate_bps);
}

static void test_out_of_range_is_refused(void)
{
    boot(&fake_port);

    const uint32_t calls = fake_data_bitrate_calls;
    TEST_ASSERT_FALSE(dronecan_param_set_int(bitrate_param(), 6));
    TEST_ASSERT_FALSE(dronecan_param_set_int(bitrate_param(), -1));
    TEST_ASSERT_EQUAL_INT32(0, *(int32_t *)bitrate_param()->value);
    /* Refused before the callback, so the port was never asked. */
    TEST_ASSERT_EQUAL_UINT32(calls, fake_data_bitrate_calls);
}

static void test_port_without_the_hook_refuses_every_rate(void)
{
    boot(&fake_port_without_data_bitrate);

    /* The service takes the write, the transport refuses it, and the value in force stays where
     * it was: that is what the GetSet answer carries, not the value that was asked for. */
    (void)dronecan_param_set_int(bitrate_param(), 2);
    TEST_ASSERT_EQUAL_INT32(0, *(int32_t *)bitrate_param()->value);
    TEST_ASSERT_EQUAL_UINT32(0U, dronecan_canfd_data_bitrate());
}

static void test_reset_defaults_puts_the_transport_back(void)
{
    boot(&fake_port);

    TEST_ASSERT_TRUE(dronecan_param_set_bool(canfd_param(), true));
    TEST_ASSERT_TRUE(dronecan_param_set_int(bitrate_param(), 2));

    dronecan_params_reset_defaults();

    TEST_ASSERT_FALSE(dronecan_canfd_enabled());
    TEST_ASSERT_EQUAL_UINT32(0U, dronecan_canfd_data_bitrate());
    TEST_ASSERT_EQUAL_UINT32(0U, fake_data_bitrate_bps);
    TEST_ASSERT_EQUAL_INT32(7, s_own);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_shared_table_is_appended_after_the_firmware_table);
    RUN_TEST(test_defaults_and_bounds_are_the_transport_ones);
    RUN_TEST(test_init_applies_the_configured_data_rate);
    RUN_TEST(test_canfd_write_switches_the_transport);
    RUN_TEST(test_bitrate_write_reaches_the_port);
    RUN_TEST(test_refused_bitrate_answers_the_value_in_force);
    RUN_TEST(test_out_of_range_is_refused);
    RUN_TEST(test_port_without_the_hook_refuses_every_rate);
    RUN_TEST(test_reset_defaults_puts_the_transport_back);
    return UNITY_END();
}
