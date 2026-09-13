#include "app.h"

#include "dronecan.h"
#include "dronecan_port_stm32_fdcan.h"
#include "msg_static_pressure.h"
#include "msgs/msg_node_status.h"

/* Second firmware on the same board: same shared component, own identity, own message. This
 * one is the static pressure (altitude) half of the air data pair. */

/* Sensor data rate. The watchdog timeout covers the worst case stall, not this period. */
#define APP_STATIC_PRESSURE_PERIOD_US 50000U

void app_init_early(void)
{
    dronecan_watchdog_start(&dronecan_port_stm32_fdcan, DRONECAN_WATCHDOG_TIMEOUT_MS);
}

void app_init(void)
{
    dronecan_init(&dronecan_port_stm32_fdcan);

    if (!dronecan_add_task(APP_STATIC_PRESSURE_PERIOD_US, msg_static_pressure_publish))
    {
        /* No slot left, the node would silently stop publishing pressure. */
        dronecan_node_status_set_health(DRONECAN_HEALTH_CRITICAL);
    }

    /* The node boots in INITIALIZATION and only the application may advertise OPERATIONAL. */
    struct uavcan_protocol_NodeStatus status;
    dronecan_node_status_get(&status);
    if (status.health == DRONECAN_HEALTH_OK)
    {
        dronecan_node_status_set_mode(DRONECAN_MODE_OPERATIONAL);
    }
}

void app_spin(void)
{
    dronecan_spin_once();
}
