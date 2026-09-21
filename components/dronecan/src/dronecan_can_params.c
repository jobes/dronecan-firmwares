#include "dronecan_can_params.h"

#if DRONECAN_PARAMS

#include "dronecan.h"
#include "dronecan_params.h"

/* Mbit/s, the unit a CAN FD data phase is quoted in: 0/1/2/4/5. The range is the whole set a
 * transceiver can be wired for; whether the controller's clock can generate one is the port's
 * answer, not a range. */
#define CANFD_DATA_BITRATE_MIN_MBPS 0
#define CANFD_DATA_BITRATE_MAX_MBPS 5

static bool s_canfd = (DRONECAN_CANFD_DEFAULT != 0);
static int32_t s_canfd_bitrate_mbps = (int32_t)(DRONECAN_CANFD_DATA_BITRATE_DEFAULT / 1000000U);

static void on_canfd_change(void)
{
    dronecan_set_canfd(s_canfd);
    /* A build without FD capability keeps the switch where it was, so the answered value is
     * the one on the bus. */
    s_canfd = dronecan_canfd_enabled();
}

static void on_canfd_bitrate_change(void)
{
    if (!dronecan_set_canfd_data_bitrate((uint32_t)s_canfd_bitrate_mbps * 1000000U))
    {
        /* Refused: a rate this controller cannot generate, or no FD at all. The answer has to
         * carry the rate in force, never the one that was asked for. */
        s_canfd_bitrate_mbps = (int32_t)(dronecan_canfd_data_bitrate() / 1000000U);
    }
}

static const DroneCanParamDescriptor s_can_params[] = {
    {
        .name = "canfd_enabled",
        .type = DRONECAN_PARAM_BOOL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.boolean = (DRONECAN_CANFD_DEFAULT != 0)},
        .value = &s_canfd,
        .on_change = on_canfd_change,
    },
    {
        /* The data phase of CAN FD, not the rate of the bus: the arbitration phase rate is the
         * one the node detects itself (dronecan_can_bitrate.h). */
        .name = "canfd_data_bitrate_mbps",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.integer = (int32_t)(DRONECAN_CANFD_DATA_BITRATE_DEFAULT / 1000000U)},
        .min_value = {.integer = CANFD_DATA_BITRATE_MIN_MBPS},
        .max_value = {.integer = CANFD_DATA_BITRATE_MAX_MBPS},
        .value = &s_canfd_bitrate_mbps,
        .on_change = on_canfd_bitrate_change,
    },
};

void dronecan_can_params_install(void)
{
    /* Install puts the values back to their defaults, so a second install (a test, or a firmware
     * that re-inits) does not carry the previous state. dronecan_init() then applies them. */
    s_canfd = (DRONECAN_CANFD_DEFAULT != 0);
    s_canfd_bitrate_mbps = (int32_t)(DRONECAN_CANFD_DATA_BITRATE_DEFAULT / 1000000U);

    dronecan_params_add(s_can_params,
                        (uint16_t)(sizeof(s_can_params) / sizeof(s_can_params[0])));
}

#endif
