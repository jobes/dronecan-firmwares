#pragma once

#include <stdint.h>

/* Timing math of the STM32 independent watchdog. No HAL, no register access, so the host
 * tests can pin it: a reload that does not fit in the 12 bit RLR wraps silently into a
 * much shorter period, i.e. a reset loop instead of a protection.
 *
 * The IWDG counts the LSI (nominally 32 kHz) through a power of two divider and a 12 bit
 * counter, so the reachable periods are not continuous: the divider has to be able to
 * cover the request and the counter is then rounded up, never down. The LSI is
 * independent of the HSE/PLL, which is why the watchdog can start before the clock
 * configuration. */

#define DRONECAN_IWDG_LSI_HZ 32000U
#define DRONECAN_IWDG_MAX_RELOAD 0x0FFFU
#define DRONECAN_IWDG_MAX_TIMEOUT_MS 32768U /* 4096 ticks x 256 divider at 32 kHz */

typedef struct
{
    uint8_t prescaler; /* IWDG_PR value, divider = 4 << prescaler */
    uint16_t reload;   /* IWDG_RLR value, period = (reload + 1) ticks */
} DroneCanIwdgTiming;

/* The clamp, the last divider step and the RLR limit have to agree, otherwise the reload
 * computed below can leave the 12 bit field. */
_Static_assert(DRONECAN_IWDG_MAX_TIMEOUT_MS == (512U << 6U),
               "max timeout must be the last divider step, see dronecan_iwdg_timing()");
_Static_assert(((DRONECAN_IWDG_MAX_TIMEOUT_MS << 3U) >> 6U) == (DRONECAN_IWDG_MAX_RELOAD + 1U),
               "the clamped timeout must land exactly on the RLR limit");
_Static_assert(((DRONECAN_IWDG_LSI_HZ * DRONECAN_IWDG_MAX_TIMEOUT_MS) / 1000U) == (4096U * 256U),
               "max timeout must be 4096 ticks at the 256 divider");

/* Smallest divider that can cover timeout_ms, with the counter rounded up to a whole
 * tick. 0 is treated as 1 ms, anything past 32768 ms is clamped. */
static inline DroneCanIwdgTiming dronecan_iwdg_timing(uint32_t timeout_ms)
{
    /* period of divider step i is 4096 * (4 << i) / 32000 s = 512 << i ms */
    static const uint16_t max_ms[7] = {512U, 1024U, 2048U, 4096U, 8192U, 16384U, 32768U};

    DroneCanIwdgTiming timing;
    timing.prescaler = 0U;
    timing.reload = 0U;

    if (timeout_ms == 0U)
    {
        timeout_ms = 1U;
    }
    if (timeout_ms > DRONECAN_IWDG_MAX_TIMEOUT_MS)
    {
        timeout_ms = DRONECAN_IWDG_MAX_TIMEOUT_MS;
    }

    while ((timing.prescaler < 6U) && (max_ms[timing.prescaler] < timeout_ms))
    {
        timing.prescaler++;
    }

    /* ticks = timeout_ms * 32 / (4 << prescaler) = (timeout_ms << 3) >> prescaler,
     * rounded up by adding the divisor's low bits. The divider is a power of two, so this
     * stays shifts only, and prescaler <= 6 keeps the shifted value inside 32 bits. */
    const uint32_t ticks =
        ((timeout_ms << 3U) + (1U << timing.prescaler) - 1U) >> timing.prescaler;
    const uint32_t reload = (ticks > 0U) ? (ticks - 1U) : 0U;

    /* In range by construction above: the divider covers the timeout, so ticks <= 4096.
     * The clamp only makes the 12 bit write safe if the table is ever touched. */
    timing.reload = (uint16_t)((reload > DRONECAN_IWDG_MAX_RELOAD) ? DRONECAN_IWDG_MAX_RELOAD : reload);
    return timing;
}
