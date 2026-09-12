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
    /* Optional (NULL allowed). 16 byte hardware unique id. */
    void (*get_unique_id)(uint8_t out[16]);
} DroneCanPort;
