#pragma once

#include <stdint.h>

#include <canard.h>

typedef void (*DroneCanMessageHandler)(CanardInstance *ins, CanardRxTransfer *transfer);

/* What a supported message maps to: the DSDL signature (used to accept a transfer)
 * and the module that handles it. Which message it belongs to is the key of the
 * lookup case that returns it, so it is not repeated here. */
typedef struct
{
    uint64_t signature;
    DroneCanMessageHandler handler;
} DroneCanHandlerEntry;

/* transfer_type is CanardTransferType (Response=0, Request=1, Broadcast=2) and
 * data_type_id is the message/service id (8 bit for services, 16 bit for messages).
 * The lookup is a switch on the two fields folded into one key, so an unhandled
 * message costs a few compares against immediates and no table access. */
const DroneCanHandlerEntry *dronecan_handler_lookup(CanardTransferType transfer_type,
                                                    uint16_t data_type_id);

/* Optional per firmware messages. Install a lookup before dronecan_init(); the core calls it
 * only for transfers its own table does not handle, so a firmware adds messages without
 * touching this component. The returned entries must be static, they escape to the caller. */
void dronecan_set_app_handler_lookup(const DroneCanHandlerEntry *(*lookup)(CanardTransferType,
                                                                           uint16_t data_type_id));
