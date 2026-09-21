#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Data phase bit timing of an M_CAN / FDCAN, no HAL and no register access, so the host tests
 * can pin it:
 *
 *   bit rate     = clock / (dbrp * (1 + dtseg1 + dtseg2))
 *   sample point = (1 + dtseg1) / (1 + dtseg1 + dtseg2)
 *
 * A clock that cannot divide the requested rate exactly has to refuse it instead of rounding:
 * the data phase runs at the rate every node on the bus was configured for. 5 Mbit/s from a
 * 64 MHz clock would be 12.8 quanta per bit, i.e. 4.92 or 5.33 Mbit/s, which no peer tolerates.
 *
 * Register values are 1 based, i.e. the caller writes (value - 1). */

#define DRONECAN_FDCAN_DBRP_MAX 32U   /* DBTP.DBRP */
#define DRONECAN_FDCAN_DTSEG1_MAX 32U /* DBTP.DTSEG1 */
#define DRONECAN_FDCAN_DTSEG2_MAX 16U /* DBTP.DTSEG2 */
#define DRONECAN_FDCAN_QUANTA_MIN 3U  /* 1 + dtseg1 + dtseg2 */
#define DRONECAN_FDCAN_QUANTA_MAX 49U

/* The data phase samples closer to the middle of the bit than the 87.5 % classic CAN uses: FD
 * transceivers are built for 70..80 %, and the phase buffer that is left is what the sample
 * point has to be pulled back by at high rates. */
#define DRONECAN_FDCAN_SAMPLE_POINT_PERCENT 75U
/* Re-synchronization, in quanta, and never more than the phase segment. */
#define DRONECAN_FDCAN_DSJW_QUANTA 4U
/* TDCR.TDCO, in data bit quanta, added to the transmitter delay the controller measures itself.
 * The measurement is what covers a transceiver's loop delay; this is only the margin that keeps
 * the secondary sample point clear of the edge, so it must stay far below one bit time (a fixed
 * 120 ns offset on top of a measured delay leaves the data bit at 5 Mbit/s). */
#define DRONECAN_FDCAN_TDCO_QUANTA 1U

typedef struct
{
    uint8_t dbrp;   /* 1..32 */
    uint8_t dtseg1; /* 1..32 */
    uint8_t dtseg2; /* 1..16 */
    uint8_t dsjw;   /* 1..16 */
    uint8_t tdco;   /* TDCR.TDCO, 0 when the rate needs no (or cannot use) TDC */
} DroneCanFdcanDataTiming;

/* Timing for bitrate_bps on a controller clocked at clock_hz, or false when that clock cannot
 * produce the rate. The smallest prescaler that fits wins, i.e. the most quanta per bit and
 * therefore the sample point closest to DRONECAN_FDCAN_SAMPLE_POINT_PERCENT. */
static inline bool dronecan_fdcan_data_timing(uint32_t clock_hz, uint32_t bitrate_bps,
                                              DroneCanFdcanDataTiming *out)
{
    if ((out == NULL) || (clock_hz == 0U) || (bitrate_bps == 0U))
    {
        return false;
    }

    for (uint32_t dbrp = 1U; dbrp <= DRONECAN_FDCAN_DBRP_MAX; dbrp++)
    {
        const uint32_t divisor = dbrp * bitrate_bps;
        if ((clock_hz % divisor) != 0U)
        {
            continue;
        }

        const uint32_t quanta = clock_hz / divisor;
        if ((quanta < DRONECAN_FDCAN_QUANTA_MIN) || (quanta > DRONECAN_FDCAN_QUANTA_MAX))
        {
            continue;
        }

        /* A segment that does not fit its field moves the sample point, never the bit rate. */
        uint32_t dtseg2 = (quanta + 2U) / 4U;
        if (dtseg2 > DRONECAN_FDCAN_DTSEG2_MAX)
        {
            dtseg2 = DRONECAN_FDCAN_DTSEG2_MAX;
        }
        if ((quanta - 1U - dtseg2) > DRONECAN_FDCAN_DTSEG1_MAX)
        {
            dtseg2 = quanta - 1U - DRONECAN_FDCAN_DTSEG1_MAX;
        }
        if ((dtseg2 < 1U) || ((quanta - 1U - dtseg2) < 1U))
        {
            continue;
        }

        out->dbrp = (uint8_t)dbrp;
        out->dtseg1 = (uint8_t)(quanta - 1U - dtseg2);
        out->dtseg2 = (uint8_t)dtseg2;
        out->dsjw = (uint8_t)((dtseg2 < DRONECAN_FDCAN_DSJW_QUANTA) ? dtseg2
                                                                    : DRONECAN_FDCAN_DSJW_QUANTA);
        /* The transmitter delay measurement needs the data prescaler at 1 (or the offset is
         * meaningless), so only the first pass of the loop above is worth enabling it for. */
        out->tdco = (dbrp == 1U) ? DRONECAN_FDCAN_TDCO_QUANTA : 0U;
        return true;
    }

    return false;
}
