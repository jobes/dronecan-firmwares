#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Bit timing of an M_CAN / FDCAN, no HAL and no register access, so the host tests can pin it.
 * Two of them: the arbitration phase every node on the bus has to agree on (a classic CAN
 * timing), and the CAN FD data phase, which is this node's own business.
 *
 *   bit rate     = clock / (prescaler * (1 + tseg1 + tseg2))
 *   sample point = (1 + tseg1) / (1 + tseg1 + tseg2)
 *
 * A clock that cannot divide the requested rate exactly has to refuse it instead of rounding:
 * a bus runs at the rate every node on it was configured for. 5 Mbit/s from a 64 MHz clock
 * would be 12.8 quanta per bit, i.e. 4.92 or 5.33 Mbit/s, which no peer tolerates.
 *
 * Register values are 1 based, i.e. the caller writes (value - 1). */

#define DRONECAN_FDCAN_DBRP_MAX 32U       /* DBTP.DBRP */
#define DRONECAN_FDCAN_DTSEG1_MAX 32U     /* DBTP.DTSEG1 */
#define DRONECAN_FDCAN_DTSEG2_MAX 16U     /* DBTP.DTSEG2 */
#define DRONECAN_FDCAN_DATA_QUANTA_MIN 3U /* 1 + dtseg1 + dtseg2 */
#define DRONECAN_FDCAN_DATA_QUANTA_MAX 49U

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
        if ((quanta < DRONECAN_FDCAN_DATA_QUANTA_MIN) || (quanta > DRONECAN_FDCAN_DATA_QUANTA_MAX))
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

/* ------------------------------------------------------------------ arbitration phase ------ */

/* The arbitration phase is classic CAN, so the sample point is the 87.5 % every node on such a
 * bus is built for (the CAN FD data phase samples at 75 %, see above). The register fields are
 * much wider than the data phase's, which is what lets one clock divide the whole set 125 kbit/s
 * to 1 Mbit/s exactly instead of stepping the prescaler into a rounding error. */

#define DRONECAN_FDCAN_NBRP_MAX 512U   /* NBTP.NBRP */
#define DRONECAN_FDCAN_NTSEG1_MAX 256U /* NBTP.NTSEG1 */
#define DRONECAN_FDCAN_NTSEG2_MAX 128U /* NBTP.NTSEG2 */
/* A bit of 3 quanta is legal in the register and unusable on a bus: the oscillator tolerance
 * and the re-synchronization have nothing to work with. The whole point of the wide fields
 * above is that a real clock never has to go there. */
#define DRONECAN_FDCAN_NOMINAL_QUANTA_MIN 8U
#define DRONECAN_FDCAN_NOMINAL_QUANTA_MAX \
    (1U + DRONECAN_FDCAN_NTSEG1_MAX + DRONECAN_FDCAN_NTSEG2_MAX)
/* Re-synchronization, in quanta, never more than the phase segment. Two quanta is the classic
 * CAN value at the rates this is used for, and it is what the FDCAN init of this board asks for:
 * the standard 1 Mbit/s therefore comes out as the very same NBTP the board boots with. */
#define DRONECAN_FDCAN_NSJW_QUANTA 2U

/* The 12.5 % of the bit that phase segment 2 takes at the classic sample point. */
#define DRONECAN_FDCAN_NTSEG2_SHARE 8U

typedef struct
{
    uint16_t nbrp;   /* 1..512 */
    uint16_t ntseg1; /* 1..256 */
    uint16_t ntseg2; /* 1..128 */
    uint16_t nsjw;   /* 1..128 */
} DroneCanFdcanNominalTiming;

/* Timing for bitrate_bps on a controller clocked at clock_hz, or false when that clock cannot
 * produce the rate. The smallest prescaler whose two segments still fit wins, i.e. the timing
 * closest to the register limits and therefore the sample point closest to 87.5 %: a low rate
 * has more quanta per bit than phase segment 2 can hold, and the prescaler steps up until it
 * fits. A rate the clock cannot divide exactly falls through the loop and is refused. */
static inline bool dronecan_fdcan_nominal_timing(uint32_t clock_hz, uint32_t bitrate_bps,
                                                 DroneCanFdcanNominalTiming *out)
{
    if ((out == NULL) || (clock_hz == 0U) || (bitrate_bps == 0U))
    {
        return false;
    }

    for (uint32_t nbrp = 1U; nbrp <= DRONECAN_FDCAN_NBRP_MAX; nbrp++)
    {
        const uint32_t divisor = nbrp * bitrate_bps;
        if ((clock_hz % divisor) != 0U)
        {
            continue;
        }

        const uint32_t quanta = clock_hz / divisor;
        if ((quanta < DRONECAN_FDCAN_NOMINAL_QUANTA_MIN) ||
            (quanta > DRONECAN_FDCAN_NOMINAL_QUANTA_MAX))
        {
            continue;
        }

        /* Rounded to the closest whole quantum; quanta is at least 8 here, so this is never 0. */
        uint32_t ntseg2 = (quanta + (DRONECAN_FDCAN_NTSEG2_SHARE / 2U)) / DRONECAN_FDCAN_NTSEG2_SHARE;
        if (ntseg2 > DRONECAN_FDCAN_NTSEG2_MAX)
        {
            continue;
        }

        const uint32_t ntseg1 = quanta - 1U - ntseg2;
        if ((ntseg1 < 1U) || (ntseg1 > DRONECAN_FDCAN_NTSEG1_MAX))
        {
            continue;
        }

        out->nbrp = (uint16_t)nbrp;
        out->ntseg1 = (uint16_t)ntseg1;
        out->ntseg2 = (uint16_t)ntseg2;
        out->nsjw = (uint16_t)((ntseg2 < DRONECAN_FDCAN_NSJW_QUANTA) ? ntseg2
                                                                     : DRONECAN_FDCAN_NSJW_QUANTA);
        return true;
    }

    return false;
}
