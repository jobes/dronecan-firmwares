#include "dronecan_handlers.h"

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.RestartNode_req.h>

#include "msgs/msg_get_node_info.h"
#include "msgs/msg_get_transport_stats.h"
#include "msgs/msg_restart_node.h"

/* Single comparison key: transfer type above, data type id below. Both fields are
 * needed because a broadcast and a request may share a data type id, and folding
 * them into one integer lets a probe cost one compare instead of two. */
#define DRONECAN_KEY(transfer_type, data_type_id) \
    ((((uint32_t)(transfer_type)) << 16) | (uint32_t)(data_type_id))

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
    default:
        return NULL;
    }
}
