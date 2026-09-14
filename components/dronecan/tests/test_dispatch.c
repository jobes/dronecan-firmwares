#include "unity.h"

#include <uavcan.protocol.GetNodeInfo_req.h>
#include <uavcan.protocol.GetTransportStats_req.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode_req.h>
#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#include "dronecan_config.h"
#include "dronecan_handlers.h"
#include "msgs/msg_dynamic_node_id_allocation.h"
#include "msgs/msg_get_node_info.h"
#include "msgs/msg_get_transport_stats.h"
#include "msgs/msg_restart_node.h"

static void test_lookup_known_requests(void)
{
    const DroneCanHandlerEntry *entry =
        dronecan_handler_lookup(CanardTransferTypeRequest, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE, entry->signature);
    TEST_ASSERT_EQUAL_PTR(dronecan_get_node_info_on_request, entry->handler);

    entry = dronecan_handler_lookup(CanardTransferTypeRequest,
                                    UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(UAVCAN_PROTOCOL_GETTRANSPORTSTATS_REQUEST_SIGNATURE, entry->signature);
    TEST_ASSERT_EQUAL_PTR(dronecan_get_transport_stats_on_request, entry->handler);

    entry = dronecan_handler_lookup(CanardTransferTypeRequest,
                                    UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_SIGNATURE, entry->signature);
    TEST_ASSERT_EQUAL_PTR(dronecan_restart_node_on_request, entry->handler);
}

static void test_lookup_unknown(void)
{
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeRequest, 999U));
    /* We do not subscribe to NodeStatus, not even our own. */
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeBroadcast,
                                             UAVCAN_PROTOCOL_NODESTATUS_ID));
    /* Same data type id but wrong transfer type must not match. */
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeResponse,
                                             UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID));

#if DRONECAN_DNA
    const DroneCanHandlerEntry *entry =
        dronecan_handler_lookup(CanardTransferTypeBroadcast,
                                UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
                             entry->signature);
    TEST_ASSERT_EQUAL_PTR(dronecan_dna_on_allocation, entry->handler);
#else
    /* This build has a fixed node ID, so the allocatee is not compiled in and the allocator's
     * broadcast is not subscribed to. */
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeBroadcast,
                                             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID));
#endif
}

static void test_lookup_unknown_transfer_type(void)
{
    /* Keys that are not in the table fall through the switch to NULL. */
    TEST_ASSERT_NULL(
        dronecan_handler_lookup((CanardTransferType)(CanardTransferTypeBroadcast + 1), 1U));
    TEST_ASSERT_NULL(dronecan_handler_lookup((CanardTransferType)255, 1U));
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeResponse, 1U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lookup_known_requests);
    RUN_TEST(test_lookup_unknown);
    RUN_TEST(test_lookup_unknown_transfer_type);
    return UNITY_END();
}
