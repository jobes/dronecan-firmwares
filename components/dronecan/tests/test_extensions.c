#include "unity.h"

#include <uavcan.protocol.GetNodeInfo_req.h>

#include "dronecan.h"
#include "dronecan_handlers.h"
#include "fake_port.h"
#include "msgs/msg_node_status.h"

/* The two per firmware extension points: a message table of its own and periodic tasks.
 * A firmware uses them to add e.g. an air data message without touching the component. */

#define APP_MSG_ID 20000U
#define APP_MSG_SIGNATURE 0x5A5A1234ABCD0001ULL
#define APP_TASK_PERIOD_US 100000U

static uint32_t s_app_handled;
static uint32_t s_app_task_runs;

static void app_handler(CanardInstance *ins, CanardRxTransfer *transfer)
{
    (void)ins;
    (void)transfer;
    s_app_handled++;
}

static const DroneCanHandlerEntry *app_lookup(CanardTransferType transfer_type,
                                              uint16_t data_type_id)
{
    static const DroneCanHandlerEntry entry = {APP_MSG_SIGNATURE, app_handler};
    if ((transfer_type == CanardTransferTypeBroadcast) && (data_type_id == APP_MSG_ID))
    {
        return &entry;
    }
    return NULL;
}

static void app_task(void)
{
    s_app_task_runs++;
}

static void setup(void)
{
    fake_port_reset();
    s_app_handled = 0;
    s_app_task_runs = 0;
    dronecan_set_app_handler_lookup(NULL);
    dronecan_init(&fake_port);
}

static void test_app_lookup_is_used_for_its_own_message(void)
{
    setup();
    dronecan_set_app_handler_lookup(app_lookup);

    const DroneCanHandlerEntry *entry =
        dronecan_handler_lookup(CanardTransferTypeBroadcast, APP_MSG_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(APP_MSG_SIGNATURE, entry->signature);
    TEST_ASSERT_EQUAL_PTR(app_handler, entry->handler);

    /* Still nothing for a message neither the core nor the firmware handles. */
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeBroadcast, APP_MSG_ID + 1U));
}

/* The hook is a fallback, it must not shadow a message the core owns. */
static void test_core_entry_wins_over_app_lookup(void)
{
    setup();
    dronecan_set_app_handler_lookup(app_lookup);

    const DroneCanHandlerEntry *entry =
        dronecan_handler_lookup(CanardTransferTypeRequest, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID);
    TEST_ASSERT_NOT_NULL(entry);
    TEST_ASSERT_EQUAL_UINT64(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE, entry->signature);
}

static void test_app_lookup_can_be_removed(void)
{
    setup();
    dronecan_set_app_handler_lookup(app_lookup);
    TEST_ASSERT_NOT_NULL(dronecan_handler_lookup(CanardTransferTypeBroadcast, APP_MSG_ID));

    dronecan_set_app_handler_lookup(NULL);
    TEST_ASSERT_NULL(dronecan_handler_lookup(CanardTransferTypeBroadcast, APP_MSG_ID));
}

static void test_app_task_runs_at_its_period(void)
{
    setup();
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));

    /* A fresh task has no schedule yet, so it runs on the next pass. */
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, s_app_task_runs);

    fake_port_advance(APP_TASK_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, s_app_task_runs);

    fake_port_advance(APP_TASK_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(2U, s_app_task_runs);
}

static void test_task_registration_is_validated(void)
{
    setup();
    TEST_ASSERT_FALSE(dronecan_add_task(0U, app_task));
    TEST_ASSERT_FALSE(dronecan_add_task(APP_TASK_PERIOD_US, NULL));

    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    /* DRONECAN_MAX_APP_TASKS slots, the fifth extra task has nowhere to go. */
    TEST_ASSERT_FALSE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
}

static void test_init_drops_previous_app_tasks(void)
{
    setup();
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, s_app_task_runs);

    dronecan_init(&fake_port);
    s_app_task_runs = 0;
    fake_port_advance(10U * APP_TASK_PERIOD_US);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(0U, s_app_task_runs);
}

static void test_task_period_can_be_changed(void)
{
    setup();
    TEST_ASSERT_TRUE(dronecan_add_task(APP_TASK_PERIOD_US, app_task));
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(1U, s_app_task_runs);

    /* An unregistered function has no period to change. */
    TEST_ASSERT_FALSE(dronecan_set_task_period(app_task, 0U));
    TEST_ASSERT_TRUE(dronecan_set_task_period(app_task, APP_TASK_PERIOD_US / 2U));

    /* The new period starts now, so a shortened interval cannot fire late. */
    fake_port_advance(APP_TASK_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(2U, s_app_task_runs);

    fake_port_advance(APP_TASK_PERIOD_US / 2U);
    dronecan_spin_once();
    TEST_ASSERT_EQUAL_UINT32(3U, s_app_task_runs);

    /* The built in NodeStatus task is addressable too. */
    TEST_ASSERT_TRUE(
        dronecan_set_task_period(dronecan_node_status_publish, APP_TASK_PERIOD_US * 4U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_app_lookup_is_used_for_its_own_message);
    RUN_TEST(test_core_entry_wins_over_app_lookup);
    RUN_TEST(test_app_lookup_can_be_removed);
    RUN_TEST(test_app_task_runs_at_its_period);
    RUN_TEST(test_task_registration_is_validated);
    RUN_TEST(test_init_drops_previous_app_tasks);
    RUN_TEST(test_task_period_can_be_changed);
    return UNITY_END();
}
