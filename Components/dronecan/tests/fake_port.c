#include "fake_port.h"

#include <string.h>

static FakeBus s_bus;
static uint64_t s_time_us;
static bool s_force_tx;
static DroneCanTxResult s_forced_result;

uint32_t fake_reset_count;
uint32_t fake_watchdog_start_count;
uint32_t fake_watchdog_timeout_ms;
uint32_t fake_watchdog_kick_count;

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

    s_bus.frames[s_bus.count] = *frame;
    s_bus.count++;
    return DRONECAN_TX_OK;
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

const DroneCanPort fake_port = {
    .init = NULL,
    .tx = fake_tx,
    .micros = fake_micros,
    .reset = fake_reset,
    .get_unique_id = fake_get_unique_id,
    .watchdog_init = fake_watchdog_init,
    .watchdog_kick = fake_watchdog_kick,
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
    s_time_us = 0;
    s_force_tx = false;
    s_forced_result = DRONECAN_TX_OK;
    fake_reset_count = 0;
    fake_watchdog_start_count = 0;
    fake_watchdog_timeout_ms = 0;
    fake_watchdog_kick_count = 0;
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
