#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <canard.h>

typedef enum
{
    DRONECAN_TX_ERROR = -1,
    DRONECAN_TX_BUSY = 0,
    DRONECAN_TX_OK = 1,
} DroneCanTxResult;

/* Everything the core needs from the hardware. The core never touches a HAL. */
typedef struct
{
    /* Optional (NULL allowed). Called once from dronecan_init(): filters, IRQ, start. */
    void (*init)(void);
    /* Required. Queue one frame. BUSY means "retry later", the frame is kept. */
    DroneCanTxResult (*tx)(const CanardCANFrame *frame);
    /* Required. Free running microsecond counter. */
    uint64_t (*micros)(void);
    /* Optional (NULL allowed). Restarts the MCU. */
    void (*reset)(void);
    /* Optional (NULL allowed). 16 byte hardware unique id. A hardware with fewer bytes
     * completes the rest itself (port/dronecan_unique_id.h), so the field is never left
     * partly zero. */
    void (*get_unique_id)(uint8_t out[16]);
    /* Optional (NULL allowed). Starts the hardware watchdog. Called once, BEFORE init()
     * and before the main loop, so a failed clock or peripheral init becomes a reset
     * instead of a dead node. Reset cause reporting lives in init(), not here. */
    void (*watchdog_init)(uint32_t timeout_ms);
    /* Optional (NULL allowed). Reloads the watchdog. Called once per main loop pass,
     * never from an interrupt, so a stalled main loop is not kept alive. */
    void (*watchdog_kick)(void);

    /* Optional (NULL allowed). Returns the frames the controller finished transmitting
     * since the previous call and stores the frames it still holds. The gap between handed
     * over, transmitted and held is what the controller gave up on. Without this hook a
     * frame counts as transmitted as soon as tx() accepted it. */
    uint32_t (*tx_status)(uint32_t *out_pending);

    /* Optional (NULL allowed). Programs the CAN FD data phase bit rate, in bit/s; 0 puts it
     * back to the arbitration rate (no bit rate switching). Called from dronecan_init() with
     * DRONECAN_CANFD_DATA_BITRATE_DEFAULT and for every dronecan_set_canfd_data_bitrate(), so
     * it must work on a started controller. False when the port cannot generate the rate, and
     * then it has to have left the previous one in force. Without this hook a node cannot
     * change its data phase bit rate: dronecan_set_canfd_data_bitrate() always fails. */
    bool (*set_data_bitrate)(uint32_t bitrate_bps);

    /* Optional (NULL allowed). Programs the arbitration phase bit rate, in bit/s, on a started
     * controller, and has to leave it able to transmit at the new rate: the bit rate detection
     * (dronecan_can_bitrate.h) switches it while frames of the previous attempt are still
     * pending, and an attempt that cannot transmit proves nothing. False when the clock cannot
     * generate the rate, and then the previous one has to be left in force. Without this hook
     * the node runs at the rate its init() programmed. */
    bool (*set_bitrate)(uint32_t bitrate_bps);
} DroneCanPort;
