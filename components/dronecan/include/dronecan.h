#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>

#include "dronecan_config.h"
#include "dronecan_port.h"

/* Raw counters, mapped to uavcan.protocol.GetTransportStats in
 * src/msgs/msg_get_transport_stats.c. The two error fields of the standard belong to
 * different layers there: transfer_errors is the UAVCAN transport, the per interface
 * errors are the CAN layer. Counters written from an interrupt stay 32 bit (a 64 bit
 * increment is not atomic on cortex-m0plus), main loop counters are 64 bit because the
 * standard fields are uint48. */
typedef struct
{
    /* UAVCAN transport layer. */
    uint64_t transfers_tx;     /* transfers accepted by libcanard for transmission */
    uint64_t transfers_rx;     /* transfers completely received and dispatched */
    uint32_t transport_errors; /* transfers libcanard refused to build or decode */
    uint32_t tx_aborted;       /* frames aborted at the 1 s deadline */

    /* CAN layer, single interface. */
    uint64_t frames_rx;           /* frames taken out of the RX ring */
    uint64_t frames_tx;           /* frames the controller finished transmitting */
    uint64_t frames_tx_queued;    /* frames the controller accepted */
    uint32_t tx_pending;          /* frames the controller still holds */
    uint32_t tx_error;            /* controller refused the frame (not a full FIFO) */
    uint32_t rx_overflow;         /* software RX ring full, ISR */
    uint32_t rx_lost;             /* dropped by the controller, RX FIFO0 full, ISR */
    uint32_t bus_off_count;       /* bus off transitions, ISR */
    uint32_t error_warning_count; /* error warning state entered, ISR */
    uint32_t error_passive_count; /* error passive state entered, ISR */

    /* Diagnostics, not reported in GetTransportStats. */
    uint32_t tx_busy; /* controller TX FIFO full, the burst was stopped */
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

/* Registers a periodic task, run from dronecan_spin_once(). Returns false when the table is
 * full (DRONECAN_MAX_APP_TASKS). Call it after dronecan_init(), which resets the table. */
bool dronecan_add_task(uint32_t period_us, void (*run)(void));

/* Changes the period of a task registered with dronecan_add_task(). Returns false when no
 * task runs that function. The next run is one new period away. */
bool dronecan_set_task_period(void (*run)(void), uint32_t period_us);

/* ISR safe. Returns false if the frame was dropped (ring buffer full). */
bool dronecan_rx_push_from_isr(const CanardCANFrame *frame);

uint64_t dronecan_micros(void);
CanardInstance *dronecan_instance(void);

/* Node identity. An unset (anonymous) node has no address: it transmits nothing and no
 * received transfer is dispatched to a handler, so it stays invisible and silent until
 * the DNA server allocates an ID. */
bool dronecan_node_id_is_set(void);

/* Installs the ID handed out by the allocator. Returns false when node_id is out of range
 * or an ID is already in force (libcanard assigns the local node ID exactly once). */
bool dronecan_set_node_id(uint8_t node_id);

/* Hardware watchdog. Takes the port explicitly because it has to run before
 * dronecan_init(): the clock and peripheral init can fail into an infinite loop, which
 * only a running watchdog escapes. No-ops when the port is NULL or has no hook. */
void dronecan_watchdog_start(const DroneCanPort *port, uint32_t timeout_ms);

/* Reloads the watchdog of the port passed to dronecan_init(). Never call it from an
 * interrupt: a stalled main loop must not stay alive. */
void dronecan_watchdog_kick(void);
const DroneCanPort *dronecan_port(void);

/* Runtime CAN FD switch: a per frame flag, so it takes effect on the next transfer with no
 * re-init. Starts at DRONECAN_CANFD_DEFAULT and dronecan_init() restores that value.
 * No-op when the build has CANARD_ENABLE_CANFD=0, where the node is classic only. */
void dronecan_set_canfd(bool enabled);
bool dronecan_canfd_enabled(void);

/* Bit rate of the CAN FD data phase, in bit/s: what every frame the port sends with bit rate
 * switching enabled runs at. 0 (the default) puts the data phase back to the arbitration rate.
 * False when the controller cannot generate that rate (its clock decides, see the port), and
 * then the rate in force is unchanged. dronecan_init() restores
 * DRONECAN_CANFD_DATA_BITRATE_DEFAULT. */
bool dronecan_set_canfd_data_bitrate(uint32_t bitrate_bps);
uint32_t dronecan_canfd_data_bitrate(void);

int16_t dronecan_broadcast(uint64_t signature, uint16_t data_type_id, uint8_t priority,
                           uint8_t *inout_transfer_id, const void *payload, uint16_t payload_len);

/* Broadcast without an address, the allocator's request channel: the one transfer that may
 * leave a node before dronecan_set_node_id(). Classic single frame, payload at most 7 bytes. */
int16_t dronecan_broadcast_anonymous(uint64_t signature, uint16_t data_type_id, uint8_t priority,
                                     uint8_t *inout_transfer_id, const void *payload,
                                     uint16_t payload_len);

/* Mirrors the incoming request's transport; encode the payload with transfer->tao. */
int16_t dronecan_respond(CanardRxTransfer *request, uint64_t signature, uint16_t data_type_id,
                         const void *payload, uint16_t payload_len);

/* Client side of a service: sends a request to another node. The answer is a separate transfer,
 * so the caller expects it (dronecan_client_expect_response()) before the request leaves.
 * inout_transfer_id points to a persistent variable, see canardRequestOrRespondObj(). */
int16_t dronecan_request(uint8_t destination_node_id, uint64_t signature, uint16_t data_type_id,
                         uint8_t priority, uint8_t *inout_transfer_id, const void *payload,
                         uint16_t payload_len);

/* Arms one of DRONECAN_MAX_CLIENT_REQUESTS slots for the answer to a request about to be sent:
 * the answer is accepted when its data type id and its source node match a slot, and it reaches
 * handler only when its transfer id is the one the request carried (transfer_id is the value the
 * request's inout_transfer_id holds before it leaves, which libcanard then increments; it is the
 * 5 bits the wire carries, 0 to 31, and a wider value is masked). An answer, or
 * dronecan_client_clear_response(), ends the expectation. Arming the same (node_id,
 * data_type_id) again updates that slot in place, which is what a retry does, and a full table
 * is a false. The signature is what should_accept() has to report, so it comes from the caller
 * and not from the table. */
bool dronecan_client_expect_response(uint8_t node_id, uint16_t data_type_id, uint64_t signature,
                                     uint8_t transfer_id,
                                     void (*handler)(CanardInstance *, CanardRxTransfer *));

/* Drops the expectation of that request. False when nothing was outstanding for the pair. */
bool dronecan_client_clear_response(uint8_t node_id, uint16_t data_type_id);

void dronecan_request_restart(void);
bool dronecan_restart_pending(void);

/* ISR safe. Counts one bus off event. */
void dronecan_report_bus_off(void);

/* ISR safe. Counts a frame the CAN controller had to drop because its RX FIFO was full. */
void dronecan_report_rx_lost(void);

/* ISR safe. Counts entering the CAN error warning / error passive state. Both are CAN
 * layer errors, so both feed can_iface_stats[].errors of GetTransportStats. */
void dronecan_report_error_warning(void);
void dronecan_report_error_passive(void);

void dronecan_get_stats(DroneCanStats *out);
CanardPoolAllocatorStatistics dronecan_get_pool_stats(void);

void dronecan_fw_info_unique_id(uint8_t out[16]);
const char *dronecan_fw_info_name(void);
uint32_t dronecan_fw_info_vcs_commit(void);

/* The image the node runs, for GetNodeInfo's SoftwareVersion.image_crc. Without a value the
 * OPTIONAL_FIELD_FLAG_IMAGE_CRC flag stays clear, so a node that cannot hash its own image
 * does not claim a CRC of zero. */
void dronecan_fw_info_set_image_crc(uint64_t crc);
uint64_t dronecan_fw_info_image_crc(void);
bool dronecan_fw_info_has_image_crc(void);
