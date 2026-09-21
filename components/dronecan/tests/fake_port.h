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
/* The same fake without the optional arbitration bit rate hook: the bit rate detection has no
 * way to programme a rate and leaves the one the controller was initialized with alone. */
extern const DroneCanPort fake_port_without_bitrate;
extern uint32_t fake_reset_count;
extern uint32_t fake_watchdog_start_count;
extern uint32_t fake_watchdog_timeout_ms;
extern uint32_t fake_watchdog_kick_count;
/* Highest data bit rate the fake controller accepts; 0 accepts every rate. */
extern uint32_t fake_data_bitrate_max;
extern uint32_t fake_data_bitrate_calls;
extern uint32_t fake_data_bitrate_bps;

/* Arbitration bit rate: the fake controller accepts anything up to this (0 = everything) and
 * keeps the rate it accepted, the way a real clock answers for the rates it can generate. */
extern uint32_t fake_bitrate_max;
extern uint32_t fake_bitrate_calls;
extern uint32_t fake_bitrate_bps;

/* A bus with a rate of its own: a frame is then only acknowledged while the controller is
 * programmed with that rate, and one that is not acknowledged never completes - exactly what a
 * controller at the wrong rate runs into. 0 (the default) is the old fake, i.e. a bus that
 * completes everything the controller accepts. */
void fake_port_set_bus_bitrate(uint32_t bitrate_bps);

/* One frame the node receives, the way its controller would hand it over: the caller decides
 * when the bus carries one, and at what rate it was programmed at that moment. */
void fake_port_inject_rx(uint32_t id, const uint8_t *data, uint8_t len);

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
