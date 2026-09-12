#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>

#include "dronecan_port.h"

#define FAKE_BUS_CAPACITY 512

typedef struct
{
    CanardCANFrame frames[FAKE_BUS_CAPACITY];
    uint16_t count;
} FakeBus;

extern const DroneCanPort fake_port;
/* The same fake without the optional watchdog hooks, i.e. a port that cannot be armed. */
extern const DroneCanPort fake_port_without_watchdog;
extern uint32_t fake_reset_count;
extern uint32_t fake_watchdog_start_count;
extern uint32_t fake_watchdog_timeout_ms;
extern uint32_t fake_watchdog_kick_count;

void fake_port_reset(void);

/* Frames our node transmitted. */
FakeBus *fake_port_bus(void);
void fake_port_bus_clear(void);

void fake_port_advance(uint64_t us);
uint64_t fake_port_time_us(void);

/* Simulate a bus where nothing is acknowledged. */
void fake_port_force_tx(DroneCanTxResult result);
void fake_port_force_tx_off(void);

/* Push everything our node transmitted into another canard instance. */
void fake_port_drain_to(CanardInstance *peer);
