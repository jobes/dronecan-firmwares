#include "unity.h"

#include "dronecan.h"
#include "dronecan_iwdg.h"
#include "fake_port.h"

/* One LSI tick lasts (4 << prescaler) / 32000 s = (4 << prescaler) * 125 / 4 us. */
static uint32_t tick_us(uint8_t prescaler)
{
    return ((uint32_t)(4U << prescaler) * 125U) / 4U;
}

static uint32_t period_us(const DroneCanIwdgTiming *timing)
{
    return ((uint32_t)timing->reload + 1U) * tick_us(timing->prescaler);
}

static uint32_t period_us_of(uint32_t timeout_ms)
{
    const DroneCanIwdgTiming timing = dronecan_iwdg_timing(timeout_ms);
    return period_us(&timing);
}

/* Rounding must never leave the period short of the request (an early reset would cut
 * transfers short), and never waste a whole extra tick either. */
static void assert_covers(uint32_t timeout_ms)
{
    const DroneCanIwdgTiming timing = dronecan_iwdg_timing(timeout_ms);
    const uint32_t requested_us = timeout_ms * 1000U;
    const uint32_t actual_us = period_us(&timing);

    TEST_ASSERT_TRUE(timing.prescaler <= 6U);
    TEST_ASSERT_TRUE(timing.reload <= DRONECAN_IWDG_MAX_RELOAD);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(requested_us, actual_us);
    TEST_ASSERT_LESS_THAN_UINT32(requested_us + tick_us(timing.prescaler), actual_us);
}

static void test_firmware_timeout_is_exact(void)
{
    const DroneCanIwdgTiming timing = dronecan_iwdg_timing(DRONECAN_WATCHDOG_TIMEOUT_MS);

    TEST_ASSERT_EQUAL_UINT8(0U, timing.prescaler); /* divider 4, the shortest step */
    TEST_ASSERT_EQUAL_UINT16(3999U, timing.reload);
    TEST_ASSERT_EQUAL_UINT32(500000U, period_us(&timing));
}

static void test_divider_steps(void)
{
    /* Exact period of every divider step, and the first request that needs the next one. */
    static const uint32_t max_ms[7] = {512U, 1024U, 2048U, 4096U, 8192U, 16384U, 32768U};

    for (uint8_t i = 0U; i < 7U; i++)
    {
        const DroneCanIwdgTiming exact = dronecan_iwdg_timing(max_ms[i]);

        TEST_ASSERT_EQUAL_UINT8(i, exact.prescaler);
        TEST_ASSERT_EQUAL_UINT16(DRONECAN_IWDG_MAX_RELOAD, exact.reload);
        TEST_ASSERT_EQUAL_UINT32(max_ms[i] * 1000U, period_us(&exact));

        if (i < 6U)
        {
            TEST_ASSERT_EQUAL_UINT8(i + 1U, dronecan_iwdg_timing(max_ms[i] + 1U).prescaler);
        }
    }
}

static void test_short_timeouts_are_exact(void)
{
    const DroneCanIwdgTiming one_ms = dronecan_iwdg_timing(1U);

    TEST_ASSERT_EQUAL_UINT8(0U, one_ms.prescaler);
    TEST_ASSERT_EQUAL_UINT16(7U, one_ms.reload);
    TEST_ASSERT_EQUAL_UINT32(1000U, period_us(&one_ms));

    TEST_ASSERT_EQUAL_UINT32(1000000U, period_us_of(1000U));
    TEST_ASSERT_EQUAL_UINT32(513000U, period_us_of(513U));
    /* Not a divider boundary: the counter rounds the remainder up, not down. */
    TEST_ASSERT_EQUAL_UINT32(8196000U, period_us_of(8193U));
}

static void test_clamp_and_zero(void)
{
    /* 0 behaves as 1 ms instead of arming an already expired watchdog. */
    TEST_ASSERT_EQUAL_UINT32(1000U, period_us_of(0U));

    /* Anything past 32.768 s is clamped to the 12 bit limit, never wrapped. */
    const DroneCanIwdgTiming huge = dronecan_iwdg_timing(100000U);

    TEST_ASSERT_EQUAL_UINT8(6U, huge.prescaler);
    TEST_ASSERT_EQUAL_UINT16(DRONECAN_IWDG_MAX_RELOAD, huge.reload);
    TEST_ASSERT_EQUAL_UINT32(32768000U, period_us(&huge));
}

static void test_period_never_undershoots(void)
{
    for (uint32_t ms = 1U; ms <= 2100U; ms++)
    {
        assert_covers(ms);
    }
    for (uint32_t ms = 16383U; ms <= 16386U; ms++)
    {
        assert_covers(ms);
    }
    assert_covers(32768U);
}

static void test_period_is_monotonic(void)
{
    uint32_t previous_us = 0U;

    for (uint32_t ms = 1U; ms <= 4096U; ms++)
    {
        const uint32_t actual_us = period_us_of(ms);

        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(previous_us, actual_us);
        previous_us = actual_us;
    }
}

/* The watchdog is armed before dronecan_init() in main(), so arming must not depend on
 * the port registered with the core. */
static void test_watchdog_hooks_are_forwarded(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);

    dronecan_watchdog_start(&fake_port, 1234U);
    TEST_ASSERT_EQUAL_UINT32(1U, fake_watchdog_start_count);
    TEST_ASSERT_EQUAL_UINT32(1234U, fake_watchdog_timeout_ms);

    dronecan_watchdog_kick();
    dronecan_watchdog_kick();
    TEST_ASSERT_EQUAL_UINT32(2U, fake_watchdog_kick_count);
}

static void test_missing_watchdog_hooks_are_noop(void)
{
    fake_port_reset();

    dronecan_watchdog_start(NULL, 1000U);
    dronecan_watchdog_start(&fake_port_without_watchdog, 1000U);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_watchdog_start_count);

    /* A port without the optional hooks still runs the node. */
    dronecan_init(&fake_port_without_watchdog);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT16(1U, fake_port_bus()->count);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_firmware_timeout_is_exact);
    RUN_TEST(test_divider_steps);
    RUN_TEST(test_short_timeouts_are_exact);
    RUN_TEST(test_clamp_and_zero);
    RUN_TEST(test_period_never_undershoots);
    RUN_TEST(test_period_is_monotonic);
    RUN_TEST(test_watchdog_hooks_are_forwarded);
    RUN_TEST(test_missing_watchdog_hooks_are_noop);
    return UNITY_END();
}
