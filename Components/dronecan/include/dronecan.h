#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>

#include "dronecan_config.h"
#include "dronecan_port.h"

typedef struct
{
    uint32_t transfers_tx;
    uint32_t transfers_rx;
    uint32_t frames_tx;
    uint32_t frames_rx;
    uint32_t rx_overflow; /* software RX ring full */
    uint32_t rx_lost;     /* dropped by the CAN controller, RX FIFO full */
    uint32_t tx_busy;
    uint32_t tx_error;
    uint32_t bus_off_count;
} DroneCanStats;

/* The generated *_encode() takes the TAO flag only when TAO support is compiled in.
 * TAO must match the transport the transfer travels on:
 *   broadcast -> DRONECAN_ENCODE_TAO(!dronecan_canfd_enabled())
 *   response  -> DRONECAN_ENCODE_TAO(transfer->tao)
 * A mismatch corrupts every message whose last field is a dynamic array (String). */
#if CANARD_ENABLE_TAO_OPTION
#define DRONECAN_ENCODE_TAO(tao) , (tao)
#else
#define DRONECAN_ENCODE_TAO(tao)
#endif

void dronecan_init(const DroneCanPort *port);
void dronecan_spin_once(void);

/* ISR safe. Returns false if the frame was dropped (ring buffer full). */
bool dronecan_rx_push_from_isr(const CanardCANFrame *frame);

uint64_t dronecan_micros(void);
CanardInstance *dronecan_instance(void);

/* Hardware watchdog. Takes the port explicitly because it has to run before
 * dronecan_init(): the clock and peripheral init can fail into an infinite loop, which
 * only a running watchdog escapes. No-ops when the port is NULL or has no hook. */
void dronecan_watchdog_start(const DroneCanPort *port, uint32_t timeout_ms);

/* Reloads the watchdog of the port passed to dronecan_init(). Never call it from an
 * interrupt: a stalled main loop must not stay alive. */
void dronecan_watchdog_kick(void);
const DroneCanPort *dronecan_port(void);

/* Runtime CAN FD switch. Takes effect on the next transfer, no re-init needed. */
void dronecan_set_canfd(bool enabled);
bool dronecan_canfd_enabled(void);

int16_t dronecan_broadcast(uint64_t signature, uint16_t data_type_id, uint8_t priority,
                           uint8_t *inout_transfer_id, const void *payload, uint16_t payload_len);

/* Mirrors the incoming request's transport; encode the payload with transfer->tao. */
int16_t dronecan_respond(CanardRxTransfer *request, uint64_t signature, uint16_t data_type_id,
                         const void *payload, uint16_t payload_len);

void dronecan_request_restart(void);
bool dronecan_restart_pending(void);

/* ISR safe. Counts one bus off event. */
void dronecan_report_bus_off(void);

/* ISR safe. Counts a frame the CAN controller had to drop because its RX FIFO was full. */
void dronecan_report_rx_lost(void);

void dronecan_get_stats(DroneCanStats *out);
CanardPoolAllocatorStatistics dronecan_get_pool_stats(void);

void dronecan_fw_info_unique_id(uint8_t out[16]);
const char *dronecan_fw_info_name(void);
uint32_t dronecan_fw_info_vcs_commit(void);
