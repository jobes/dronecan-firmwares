#include "dronecan_handlers.h"

/* First: the firmware's DRONECAN_CONFIG_HEADER decides what the #if below see. */
#include "dronecan_config.h"

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.RestartNode_req.h>
#if DRONECAN_OTA
#include <uavcan.protocol.file.BeginFirmwareUpdate_req.h>
#endif
#if DRONECAN_PARAMS
#include <uavcan.protocol.param.ExecuteOpcode_req.h>
#include <uavcan.protocol.param.GetSet_req.h>
#endif

#include "msgs/msg_get_node_info.h"
#include "msgs/msg_get_transport_stats.h"
#include "msgs/msg_restart_node.h"
#if DRONECAN_OTA
#include "msgs/msg_file_begin_firmware_update.h"
#endif
#if DRONECAN_PARAMS
#include "msgs/msg_param_execute_opcode.h"
#include "msgs/msg_param_getset.h"
#endif
#if DRONECAN_DNA
#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#include "msgs/msg_dynamic_node_id_allocation.h"
#endif

/* Single comparison key: transfer type above, data type id below. Both fields are
 * needed because a broadcast and a request may share a data type id, and folding
 * them into one integer lets a probe cost one compare instead of two. */
#define DRONECAN_KEY(transfer_type, data_type_id) \
    ((((uint32_t)(transfer_type)) << 16) | (uint32_t)(data_type_id))

/* Installed by the firmware, NULL when it has no messages of its own. */
static const DroneCanHandlerEntry *(*s_app_lookup)(CanardTransferType transfer_type,
                                                   uint16_t data_type_id);

void dronecan_set_app_handler_lookup(const DroneCanHandlerEntry *(*lookup)(CanardTransferType,
                                                                           uint16_t))
{
    s_app_lookup = lookup;
}

/* The support matrix is the switch below: one case per supported message, holding
 * the entry it dispatches to. Adding a message = one case here plus a module in
 * src/msgs. */
const DroneCanHandlerEntry *dronecan_handler_lookup(CanardTransferType transfer_type,
                                                    uint16_t data_type_id)
{
    /* The key is matched against constant labels, so a message the node does not
     * handle (the bulk of the bus traffic) costs a few compares and no table access.
     * A duplicated key is a compile error. The entries are static because their
     * address escapes to the caller. */
    switch (DRONECAN_KEY(transfer_type, data_type_id))
    {
    case DRONECAN_KEY(CanardTransferTypeRequest, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE, dronecan_get_node_info_on_request};
        return &s_entry;
    }
    case DRONECAN_KEY(CanardTransferTypeRequest, UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE,
            dronecan_get_transport_stats_on_request};
        return &s_entry;
    }
    case DRONECAN_KEY(CanardTransferTypeRequest, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE, dronecan_restart_node_on_request};
        return &s_entry;
    }
#if DRONECAN_OTA
    /* The update request of a GCS. The answer to the file.Read requests that follow is not
     * table driven: it is matched against the outstanding client request in dronecan.c. */
    case DRONECAN_KEY(CanardTransferTypeRequest,
                      UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_SIGNATURE,
            dronecan_file_begin_firmware_update_on_request};
        return &s_entry;
    }
#endif
#if DRONECAN_PARAMS
    case DRONECAN_KEY(CanardTransferTypeRequest, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_SIGNATURE,
                                                     dronecan_param_getset_on_request};
        return &s_entry;
    }
    case DRONECAN_KEY(CanardTransferTypeRequest, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_SIGNATURE,
            dronecan_param_execute_opcode_on_request};
        return &s_entry;
    }
#endif
#if DRONECAN_DNA
    /* The allocator's answer, the only broadcast an anonymous node takes. */
    case DRONECAN_KEY(CanardTransferTypeBroadcast, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID):
    {
        static const DroneCanHandlerEntry s_entry = {
            UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE, dronecan_dna_on_allocation};
        return &s_entry;
    }
#endif
    default:
        /* Per firmware messages. Only reached on a core miss, so the standard path keeps its
         * jump table and an unhandled message costs one extra compare. */
        return (s_app_lookup != NULL) ? s_app_lookup(transfer_type, data_type_id) : NULL;
    }
}
