#include "unity.h"

#include "dronecan_fdcan_timing.h"

/* The FDCAN of this board runs on PLLQ = 40 MHz (see SystemClock_Config()), which is what makes
 * 5 Mbit/s possible; 64 MHz (PCLK1, what the board used before) cannot. */
#define BOARD_FDCAN_CLOCK_HZ 40000000U
#define PCLK1_FDCAN_CLOCK_HZ 64000000U

static uint32_t rate_of(const DroneCanFdcanDataTiming *timing, uint32_t clock_hz)
{
    return clock_hz / ((uint32_t)timing->dbrp * (1U + timing->dtseg1 + timing->dtseg2));
}

static uint32_t sample_point_permille(const DroneCanFdcanDataTiming *timing)
{
    const uint32_t quanta = 1U + timing->dtseg1 + timing->dtseg2;
    return (1000U * (1U + timing->dtseg1)) / quanta;
}

/* Every accepted rate has to be exact (a data phase the peers were configured for, not a rounded
 * one), every field has to stay inside its register, and the sample point has to stay in the
 * 70..80 % window FD transceivers are built for. */
static void assert_timing(uint32_t clock_hz, uint32_t bitrate_bps)
{
    DroneCanFdcanDataTiming timing;

    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(clock_hz, bitrate_bps, &timing));
    TEST_ASSERT_EQUAL_UINT32(bitrate_bps, rate_of(&timing, clock_hz));

    TEST_ASSERT_TRUE(timing.dbrp >= 1U);
    TEST_ASSERT_TRUE(timing.dbrp <= DRONECAN_FDCAN_DBRP_MAX);
    TEST_ASSERT_TRUE(timing.dtseg1 >= 1U);
    TEST_ASSERT_TRUE(timing.dtseg1 <= DRONECAN_FDCAN_DTSEG1_MAX);
    TEST_ASSERT_TRUE(timing.dtseg2 >= 1U);
    TEST_ASSERT_TRUE(timing.dtseg2 <= DRONECAN_FDCAN_DTSEG2_MAX);
    TEST_ASSERT_TRUE(timing.dsjw >= 1U);
    TEST_ASSERT_TRUE(timing.dsjw <= timing.dtseg2);
    TEST_ASSERT_TRUE(timing.tdco <= 127U);

    TEST_ASSERT_TRUE(sample_point_permille(&timing) >= 700U);
    TEST_ASSERT_TRUE(sample_point_permille(&timing) <= 800U);
}

static void test_board_clock_reaches_every_parameter_rate(void)
{
    /* The whole 0..5 range of the canfd_bitrate parameter, plus 8 Mbit/s. */
    assert_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U);
    assert_timing(BOARD_FDCAN_CLOCK_HZ, 2000000U);
    assert_timing(BOARD_FDCAN_CLOCK_HZ, 4000000U);
    assert_timing(BOARD_FDCAN_CLOCK_HZ, 5000000U);
    assert_timing(BOARD_FDCAN_CLOCK_HZ, 8000000U);
}

static void test_64_mhz_clock_cannot_reach_5_mbit(void)
{
    /* 64 / 5 = 12.8 quanta per bit: the closest the clock can get is 4.92 or 5.33 Mbit/s, and
     * both are outside what a CAN node tolerates, so the rate has to be refused. */
    DroneCanFdcanDataTiming timing;

    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(PCLK1_FDCAN_CLOCK_HZ, 5000000U, &timing));
    assert_timing(PCLK1_FDCAN_CLOCK_HZ, 1000000U);
    assert_timing(PCLK1_FDCAN_CLOCK_HZ, 2000000U);
    assert_timing(PCLK1_FDCAN_CLOCK_HZ, 4000000U);
}

static void test_the_most_quanta_per_bit_win(void)
{
    DroneCanFdcanDataTiming timing;

    /* 40 MHz gives 40 quanta for 1 Mbit/s at prescaler 1, the finest resolution the registers
     * allow (49 quanta is the field limit), so no other prescaler can be picked. */
    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U, &timing));
    TEST_ASSERT_EQUAL_UINT8(1U, timing.dbrp);
    TEST_ASSERT_EQUAL_UINT8(29U, timing.dtseg1);
    TEST_ASSERT_EQUAL_UINT8(10U, timing.dtseg2);

    /* 2 Mbit/s: 20 quanta. */
    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 2000000U, &timing));
    TEST_ASSERT_EQUAL_UINT8(1U, timing.dbrp);
    TEST_ASSERT_EQUAL_UINT8(14U, timing.dtseg1);
    TEST_ASSERT_EQUAL_UINT8(5U, timing.dtseg2);

    /* 5 Mbit/s: the 8 quanta of a 25 ns quantum clock. */
    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 5000000U, &timing));
    TEST_ASSERT_EQUAL_UINT8(1U, timing.dbrp);
    TEST_ASSERT_EQUAL_UINT8(5U, timing.dtseg1);
    TEST_ASSERT_EQUAL_UINT8(2U, timing.dtseg2);
}

static void test_slow_rates_use_the_prescaler_and_no_tdc(void)
{
    DroneCanFdcanDataTiming timing;

    /* 0.5 Mbit/s would need 80 quanta at prescaler 1, more than the 49 the two segments hold,
     * so the prescaler steps up. */
    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 500000U, &timing));
    TEST_ASSERT_EQUAL_UINT8(2U, timing.dbrp);
    /* The transmitter delay measurement needs the data prescaler at 1. */
    TEST_ASSERT_EQUAL_UINT8(0U, timing.tdco);

    TEST_ASSERT_TRUE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 5000000U, &timing));
    TEST_ASSERT_EQUAL_UINT8(DRONECAN_FDCAN_TDCO_QUANTA, timing.tdco);
}

static void test_unreachable_and_invalid_inputs_are_refused(void)
{
    DroneCanFdcanDataTiming timing;

    /* Nothing to program. */
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 0U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(0U, 1000000U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U, NULL));

    /* 3 Mbit/s is 13.33 quanta at 40 MHz, 40 Mbit/s is one quantum: neither exists. */
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 3000000U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(BOARD_FDCAN_CLOCK_HZ, 40000000U, &timing));

    /* A clock slower than the rate itself. */
    TEST_ASSERT_FALSE(dronecan_fdcan_data_timing(1000000U, 5000000U, &timing));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_board_clock_reaches_every_parameter_rate);
    RUN_TEST(test_64_mhz_clock_cannot_reach_5_mbit);
    RUN_TEST(test_the_most_quanta_per_bit_win);
    RUN_TEST(test_slow_rates_use_the_prescaler_and_no_tdc);
    RUN_TEST(test_unreachable_and_invalid_inputs_are_refused);
    return UNITY_END();
}
