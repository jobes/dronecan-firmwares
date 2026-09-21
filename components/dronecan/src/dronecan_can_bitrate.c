#include "dronecan_can_bitrate.h"

#include "dronecan.h"

#if DRONECAN_DNA && DRONECAN_CAN_BITRATE_AUTO

#if DRONECAN_PARAMS
#include "dronecan_params.h"
#endif

/* The rate in force, i.e. what the port was programmed with last: the parameter answers it and
 * the next boot starts from it. Initialized for a build that never calls install(). */
static int32_t s_kbps = DRONECAN_CAN_BITRATE_DEFAULT_KBPS;

/* What the parameter held when the sweep started (the value the store restored, or the default):
 * the rate this boot starts with, and the one that does not have to be written down again. */
static int32_t s_boot_kbps;

static const uint16_t s_candidates_kbps[] = DRONECAN_CAN_BITRATE_CANDIDATES_KBPS;
#define CANDIDATE_COUNT ((uint8_t)(sizeof(s_candidates_kbps) / sizeof(s_candidates_kbps[0])))
_Static_assert(CANDIDATE_COUNT > 0U, "a sweep needs at least one candidate");

/* Attempt 0 is the rate this boot started with, 1.. are the candidates above. */
#define ATTEMPT_COUNT ((uint8_t)(CANDIDATE_COUNT + 1U))

static uint8_t s_index;
static uint64_t s_deadline_us;
static uint64_t s_next_sample_us;
static uint64_t s_locked_us;
static uint32_t s_seen_rx;
static uint32_t s_seen_tx;
static bool s_started;
static bool s_locked;
static bool s_saved;

#if DRONECAN_PARAMS
static const DroneCanParamDescriptor s_params[] = {
    {
        /* The rate of the arbitration phase, i.e. what the controller's NBTP register holds
         * (dronecan_fdcan_nominal_timing()). Read only: the value belongs to the bus, not to a
         * client. A write is refused and the answer carries the rate in force, and the response
         * repeats that value as the default, the minimum and the maximum, so a client sees at a
         * glance that there is nothing to choose (see DRONECAN_PARAM_FLAG_READ_ONLY). */
        .name = "can_arbitration_bitrate_kbps",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_READ_ONLY | DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.integer = DRONECAN_CAN_BITRATE_DEFAULT_KBPS},
        .value = &s_kbps,
    },
};
#endif

/* The rate an attempt index stands for. False when there is nothing to try: the table repeats the
 * rate of this boot, and programming the same rate again would only restart its window. */
static bool candidate_rate(uint8_t index, int32_t *out_kbps)
{
    if (index == 0U)
    {
        *out_kbps = s_boot_kbps;
        return true;
    }

    const int32_t kbps = (int32_t)s_candidates_kbps[index - 1U];
    if (kbps == s_boot_kbps)
    {
        return false;
    }

    *out_kbps = kbps;
    return true;
}

/* Opens the window of that rate and takes the counters as its baseline. */
static void open_attempt(uint64_t now, int32_t kbps)
{
    DroneCanStats stats;

    s_kbps = kbps;
    s_deadline_us = now + DRONECAN_CAN_BITRATE_ATTEMPT_US;
    s_next_sample_us = now;

    dronecan_get_stats(&stats);
    s_seen_rx = (uint32_t)stats.frames_rx;
    s_seen_tx = (uint32_t)stats.frames_tx;
}

/* Programs the next candidate that the port accepts. A rate the controller's clock cannot
 * generate is skipped by the port, and after the last candidate the sweep starts over: a node
 * that hears nothing anywhere keeps looking, which is what makes it find a bus that only comes
 * alive later. */
static void next_attempt(const DroneCanPort *port, uint64_t now)
{
    for (uint8_t tries = 0U; tries < ATTEMPT_COUNT; tries++)
    {
        s_index = (uint8_t)((s_index + 1U) % ATTEMPT_COUNT);

        int32_t kbps;
        if (!candidate_rate(s_index, &kbps))
        {
            continue;
        }
        if (port->set_bitrate((uint32_t)kbps * 1000U))
        {
            open_attempt(now, kbps);
            return;
        }
    }

    /* Nothing to sweep with: the port refuses every candidate. What its init programmed stays. */
    s_locked = true;
    s_saved = true;
}

/* The rate in force is the bus: a frame arrived, or one of ours was acknowledged. The counters
 * only grow, so sampling them every DRONECAN_CAN_BITRATE_SAMPLE_US is enough and keeps the check
 * out of the per pass path. */
static bool proven(uint64_t now)
{
    if (now < s_next_sample_us)
    {
        return false;
    }
    s_next_sample_us = now + DRONECAN_CAN_BITRATE_SAMPLE_US;

    DroneCanStats stats;
    dronecan_get_stats(&stats);
    return ((uint32_t)stats.frames_rx != s_seen_rx) || ((uint32_t)stats.frames_tx != s_seen_tx);
}

void dronecan_can_bitrate_install(void)
{
    s_kbps = DRONECAN_CAN_BITRATE_DEFAULT_KBPS;
    s_boot_kbps = s_kbps;
    s_index = 0U;
    s_deadline_us = 0U;
    s_next_sample_us = 0U;
    s_locked_us = 0U;
    s_seen_rx = 0U;
    s_seen_tx = 0U;
    s_started = false;
    s_locked = false;
    s_saved = false;

#if DRONECAN_PARAMS
    dronecan_params_add(s_params, (uint16_t)(sizeof(s_params) / sizeof(s_params[0])));
#endif
}

void dronecan_can_bitrate_spin(void)
{
    const DroneCanPort *const port = dronecan_port();

    /* Without the hook there is nothing to programme a rate with, so the rate the port's init
     * left in force is the answer. */
    if ((port == NULL) || (port->set_bitrate == NULL))
    {
        s_locked = true;
        s_saved = true;
        return;
    }

    const uint64_t now = dronecan_micros();

    if (!s_started)
    {
        s_started = true;
        /* Whatever the parameter holds now is the rate of this boot: the value the store
         * restored, or the default. */
        s_boot_kbps = s_kbps;
        s_index = 0U;

        if (dronecan_node_id_is_set())
        {
            /* An address without an allocation to prove a rate with: leave the rate the port was
             * initialized with alone, a running transport does not want it changed. */
            s_locked = true;
            s_saved = true;
            return;
        }

        int32_t kbps;
        if (candidate_rate(0U, &kbps) && port->set_bitrate((uint32_t)kbps * 1000U))
        {
            open_attempt(now, kbps);
        }
        else
        {
            next_attempt(port, now);
        }
        return;
    }

    if (!s_locked)
    {
        /* An address is the bus answering as well - the allocation only completes at the rate the
         * bus runs at - and it can arrive between two samples, so it is checked on every pass. */
        if (dronecan_node_id_is_set() || proven(now))
        {
            s_locked = true;
            s_locked_us = now;
            /* A rate the node booted with is already in the store, if it is in one at all. */
            s_saved = (s_kbps == s_boot_kbps);
            return;
        }

        if (now >= s_deadline_us)
        {
            next_attempt(port, now);
        }
        return;
    }

    /* Write the rate down once, and not while the allocation that proved it is still running: a
     * flash write blocks the main loop, and a node that only heard other nodes has nothing in
     * flight and does not have to wait for the deadline either. */
    if (s_locked && !s_saved &&
        (dronecan_node_id_is_set() || (now >= (s_locked_us + DRONECAN_CAN_BITRATE_SAVE_DELAY_US))))
    {
        s_saved = true;
#if DRONECAN_PARAMS
        (void)dronecan_params_save();
#endif
    }
}

#else

/* A fixed node id is a manual node with a manual rate, and without the module there is neither a
 * sweep nor a parameter to hold its result. The symbols stay so the core and the firmware can
 * call them unconditionally. */
void dronecan_can_bitrate_install(void)
{
}

void dronecan_can_bitrate_spin(void)
{
}

#endif
