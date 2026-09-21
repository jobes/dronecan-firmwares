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
/* The same fake without the optional tx completion hook. */
extern const DroneCanPort fake_port_without_tx_status;
/* The same fake without the optional data bit rate hook: the data phase cannot be changed. */
extern const DroneCanPort fake_port_without_data_bitrate;
extern uint32_t fake_reset_count;
extern uint32_t fake_watchdog_start_count;
extern uint32_t fake_watchdog_timeout_ms;
extern uint32_t fake_watchdog_kick_count;
/* Highest data bit rate the fake controller accepts; 0 accepts every rate. */
extern uint32_t fake_data_bitrate_max;
extern uint32_t fake_data_bitrate_calls;
extern uint32_t fake_data_bitrate_bps;

void fake_port_reset(void);

/* Frames our node transmitted. */
FakeBus *fake_port_bus(void);
void fake_port_bus_clear(void);

void fake_port_advance(uint64_t us);
uint64_t fake_port_time_us(void);

/* Simulate a bus where nothing is acknowledged. */
void fake_port_force_tx(DroneCanTxResult result);
void fake_port_force_tx_off(void);

/* A bus that accepts frames but never completes them (no ACK). */
void fake_port_stall_completions(bool stall);
/* The controller gives up on the frames it is holding. */
void fake_port_drop_pending(void);

/* Push everything our node transmitted into another canard instance. */
void fake_port_drain_to(CanardInstance *peer);
