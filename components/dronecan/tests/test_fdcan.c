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
    /* The whole 0..5 range of the canfd_data_bitrate_mbps parameter, plus 8 Mbit/s. */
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

/* ------------------------------------------------------- arbitration phase timing */

static uint32_t nominal_rate_of(const DroneCanFdcanNominalTiming *timing, uint32_t clock_hz)
{
    return clock_hz / ((uint32_t)timing->nbrp * (1U + timing->ntseg1 + timing->ntseg2));
}

static uint32_t nominal_sample_point_permille(const DroneCanFdcanNominalTiming *timing)
{
    const uint32_t quanta = 1U + timing->ntseg1 + timing->ntseg2;
    return (1000U * (1U + timing->ntseg1)) / quanta;
}

/* Classic CAN samples at 87.5 % of the bit, which is what every node on the bus is built for:
 * a timing computed for another point would only be "close" to the rate, not the same one. */
static void assert_nominal_timing(uint32_t clock_hz, uint32_t bitrate_bps)
{
    DroneCanFdcanNominalTiming timing;

    TEST_ASSERT_TRUE(dronecan_fdcan_nominal_timing(clock_hz, bitrate_bps, &timing));
    TEST_ASSERT_EQUAL_UINT32(bitrate_bps, nominal_rate_of(&timing, clock_hz));

    TEST_ASSERT_TRUE(timing.nbrp >= 1U);
    TEST_ASSERT_TRUE(timing.nbrp <= DRONECAN_FDCAN_NBRP_MAX);
    TEST_ASSERT_TRUE(timing.ntseg1 >= 1U);
    TEST_ASSERT_TRUE(timing.ntseg1 <= DRONECAN_FDCAN_NTSEG1_MAX);
    TEST_ASSERT_TRUE(timing.ntseg2 >= 1U);
    TEST_ASSERT_TRUE(timing.ntseg2 <= DRONECAN_FDCAN_NTSEG2_MAX);
    TEST_ASSERT_TRUE(timing.nsjw >= 1U);
    TEST_ASSERT_TRUE(timing.nsjw <= timing.ntseg2);

    /* The rounding to a whole quantum is what the window below tolerates. */
    TEST_ASSERT_TRUE(nominal_sample_point_permille(&timing) >= 850U);
    TEST_ASSERT_TRUE(nominal_sample_point_permille(&timing) <= 890U);
}

static void test_the_board_clock_reaches_the_swept_rates(void)
{
    /* What dronecan_can_bitrate.h sweeps, plus 800 kbit/s, which the same clock divides too. */
    assert_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U);
    assert_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 800000U);
    assert_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 500000U);
    assert_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 250000U);
    assert_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 125000U);
}

static void test_the_standard_rate_is_the_value_the_board_boots_with(void)
{
    DroneCanFdcanNominalTiming timing;

    /* 40 MHz / 1 Mbit/s = 40 quanta at prescaler 1, 5 of them in phase segment 2: exactly the
     * NBTP the FDCAN init of this board programmes, so finding the rate the node is already on
     * writes the same register value back. */
    TEST_ASSERT_TRUE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U, &timing));
    TEST_ASSERT_EQUAL_UINT16(1U, timing.nbrp);
    TEST_ASSERT_EQUAL_UINT16(34U, timing.ntseg1);
    TEST_ASSERT_EQUAL_UINT16(5U, timing.ntseg2);
    TEST_ASSERT_EQUAL_UINT16(2U, timing.nsjw);

    /* The slower rates step the prescaler up rather than pushing phase segment 2 past the 12.5 %
     * of the bit it takes: 40 MHz / 125 kbit/s is 320 quanta, more than the 256 of NTSEG1. */
    TEST_ASSERT_TRUE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 125000U, &timing));
    TEST_ASSERT_EQUAL_UINT16(2U, timing.nbrp);
    TEST_ASSERT_EQUAL_UINT16(139U, timing.ntseg1);
    TEST_ASSERT_EQUAL_UINT16(20U, timing.ntseg2);
}

static void test_a_rate_the_clock_cannot_divide_is_refused(void)
{
    DroneCanFdcanNominalTiming timing;

    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 0U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(0U, 1000000U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 1000000U, NULL));

    /* 333, 600 and 750 kbit/s do not divide 40 MHz at any prescaler. */
    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 333333U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 600000U, &timing));
    TEST_ASSERT_FALSE(dronecan_fdcan_nominal_timing(BOARD_FDCAN_CLOCK_HZ, 750000U, &timing));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_board_clock_reaches_every_parameter_rate);
    RUN_TEST(test_64_mhz_clock_cannot_reach_5_mbit);
    RUN_TEST(test_the_most_quanta_per_bit_win);
    RUN_TEST(test_slow_rates_use_the_prescaler_and_no_tdc);
    RUN_TEST(test_unreachable_and_invalid_inputs_are_refused);
    RUN_TEST(test_the_board_clock_reaches_the_swept_rates);
    RUN_TEST(test_the_standard_rate_is_the_value_the_board_boots_with);
    RUN_TEST(test_a_rate_the_clock_cannot_divide_is_refused);
    return UNITY_END();
}
