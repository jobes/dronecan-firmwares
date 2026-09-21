#include "fake_port.h"

#include <string.h>

#include "dronecan.h"

static FakeBus s_bus;
static uint64_t s_time_us;
static bool s_force_tx;
static DroneCanTxResult s_forced_result;
static uint32_t s_completed;
static uint32_t s_pending;
static bool s_stall_completions;
static uint32_t s_bus_bitrate;

uint32_t fake_reset_count;
uint32_t fake_watchdog_start_count;
uint32_t fake_watchdog_timeout_ms;
uint32_t fake_watchdog_kick_count;
/* Data bit rate: the fake controller accepts anything up to this (0 = everything) and keeps the
 * accepted rate, the way a real clock answers for the rates it can generate. */
uint32_t fake_data_bitrate_max;
uint32_t fake_data_bitrate_calls;
uint32_t fake_data_bitrate_bps;
/* Arbitration bit rate, same contract. */
uint32_t fake_bitrate_max;
uint32_t fake_bitrate_calls;
uint32_t fake_bitrate_bps;

static DroneCanTxResult fake_tx(const CanardCANFrame *frame)
{
    if (s_force_tx)
    {
        return s_forced_result;
    }
    if (s_bus.count >= FAKE_BUS_CAPACITY)
    {
        return DRONECAN_TX_ERROR;
    }

    /* Nobody on a bus with a rate of its own hears a frame timed for another one, so nothing
     * acknowledges it and the controller holds on to it instead of completing it. */
    if ((s_bus_bitrate != 0U) && (fake_bitrate_bps != s_bus_bitrate))
    {
        s_pending++;
        return DRONECAN_TX_OK;
    }

    s_bus.frames[s_bus.count] = *frame;
    s_bus.count++;

    /* A stalled bus accepts the frame and never gets it onto the wire. */
    if (s_stall_completions)
    {
        s_pending++;
    }
    else
    {
        s_completed++;
    }
    return DRONECAN_TX_OK;
}

static uint32_t fake_tx_status(uint32_t *out_pending)
{
    const uint32_t completed = s_completed;
    s_completed = 0U;
    *out_pending = s_pending;
    return completed;
}

static uint64_t fake_micros(void)
{
    return s_time_us;
}

static void fake_reset(void)
{
    fake_reset_count++;
}

static void fake_get_unique_id(uint8_t out[16])
{
    for (uint8_t i = 0; i < 16U; i++)
    {
        out[i] = (uint8_t)(0xA0U + i);
    }
}

static void fake_watchdog_init(uint32_t timeout_ms)
{
    fake_watchdog_start_count++;
    fake_watchdog_timeout_ms = timeout_ms;
}

static void fake_watchdog_kick(void)
{
    fake_watchdog_kick_count++;
}

static bool fake_set_data_bitrate(uint32_t bitrate_bps)
{
    fake_data_bitrate_calls++;
    if ((fake_data_bitrate_max != 0U) && (bitrate_bps > fake_data_bitrate_max))
    {
        return false;
    }
    fake_data_bitrate_bps = bitrate_bps;
    return true;
}

static bool fake_set_bitrate(uint32_t bitrate_bps)
{
    fake_bitrate_calls++;
    if ((fake_bitrate_max != 0U) && (bitrate_bps > fake_bitrate_max))
    {
        return false;
    }
    fake_bitrate_bps = bitrate_bps;
    return true;
}

const DroneCanPort fake_port = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
    .watchdog_init = fake_watchdog_init,
    .watchdog_kick = fake_watchdog_kick,
    .tx_status = fake_tx_status,
    .set_data_bitrate = fake_set_data_bitrate,
    .set_bitrate = fake_set_bitrate,
};

/* A controller that cannot tell what it transmitted. */
const DroneCanPort fake_port_without_tx_status = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
    .watchdog_init = fake_watchdog_init,
    .watchdog_kick = fake_watchdog_kick,
    .set_data_bitrate = fake_set_data_bitrate,
};

/* A controller whose data phase bit rate cannot be changed at all (classic only builds). */
const DroneCanPort fake_port_without_data_bitrate = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
    .watchdog_init = fake_watchdog_init,
    .watchdog_kick = fake_watchdog_kick,
    .tx_status = fake_tx_status,
};

/* A controller whose arbitration bit rate cannot be changed: nothing to hunt the bus with. */
const DroneCanPort fake_port_without_bitrate = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
    .watchdog_init = fake_watchdog_init,
    .watchdog_kick = fake_watchdog_kick,
    .tx_status = fake_tx_status,
    .set_data_bitrate = fake_set_data_bitrate,
};

const DroneCanPort fake_port_without_watchdog = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
};

/* Unity requires these. */
void setUp(void)
{
}

void tearDown(void)
{
}

void fake_port_reset(void)
{
    memset(&s_bus, 0, sizeof(s_bus));
    /* Deliberately not zero: libcanard reads a zero timestamp as "this receive state was
     * never used", so it tears a multi frame transfer down again when its first frame is
     * handled at exactly micros() == 0. */
    s_time_us = 1000U;
    s_force_tx = false;
    s_forced_result = DRONECAN_TX_OK;
    s_completed = 0U;
    s_pending = 0U;
    s_stall_completions = false;
    fake_reset_count = 0;
    fake_watchdog_start_count = 0;
    fake_watchdog_timeout_ms = 0;
    fake_watchdog_kick_count = 0;
    fake_data_bitrate_max = 0;
    fake_data_bitrate_calls = 0;
    fake_data_bitrate_bps = 0;
    fake_bitrate_max = 0;
    fake_bitrate_calls = 0;
    fake_bitrate_bps = 0;
    s_bus_bitrate = 0U;
}

void fake_port_set_bus_bitrate(uint32_t bitrate_bps)
{
    s_bus_bitrate = bitrate_bps;
}

void fake_port_inject_rx(uint32_t id, const uint8_t *data, uint8_t len)
{
    CanardCANFrame frame;

    memset(&frame, 0, sizeof(frame));
    frame.id = (id & CANARD_CAN_EXT_ID_MASK) | CANARD_CAN_FRAME_EFF;
    frame.data_len = len;
    if (len > 0U)
    {
        memcpy(frame.data, data, len);
    }
    (void)dronecan_rx_push_from_isr(&frame);
}

FakeBus *fake_port_bus(void)
{
    return &s_bus;
}

void fake_port_bus_clear(void)
{
    s_bus.count = 0;
}

void fake_port_advance(uint64_t us)
{
    s_time_us += us;
}

uint64_t fake_port_time_us(void)
{
    return s_time_us;
}

void fake_port_force_tx(DroneCanTxResult result)
{
    s_force_tx = true;
    s_forced_result = result;
}

void fake_port_force_tx_off(void)
{
    s_force_tx = false;
}

void fake_port_stall_completions(bool stall)
{
    s_stall_completions = stall;
}

/* The controller gives up on the frames it is holding (e.g. they are cancelled). */
void fake_port_drop_pending(void)
{
    s_pending = 0U;
}

void fake_port_drain_to(CanardInstance *peer)
{
    for (uint16_t i = 0; i < s_bus.count; i++)
    {
        /* Real frames are never delivered with identical, in particular never with
         * timestamp 0 (libcanard uses 0 as "rx state not initialized"). */
        s_time_us += 100U;
        (void)canardHandleRxFrame(peer, &s_bus.frames[i], s_time_us);
    }
    s_bus.count = 0;
}
