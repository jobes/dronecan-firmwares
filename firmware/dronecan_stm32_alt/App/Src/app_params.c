#include "app_params.h"

#include "app.h"
#include "dronecan_config.h"

#if DRONECAN_PARAMS

#include "dronecan.h"
#include "dronecan_params.h"
#include "dronecan_port_stm32_flash.h"
#include "msg_static_pressure.h"

/* Both parameters take effect at once: canfd switches the transfer format of everything the
 * node sends, publish_period_ms reschedules the pressure publisher. */

#define PUBLISH_PERIOD_MIN_MS 10
#define PUBLISH_PERIOD_MAX_MS 1000
#define PUBLISH_PERIOD_DEFAULT_MS ((int32_t)(APP_STATIC_PRESSURE_PERIOD_US / 1000U))

static bool s_canfd = (DRONECAN_CANFD_DEFAULT != 0);
static int32_t s_publish_period_ms = PUBLISH_PERIOD_DEFAULT_MS;

static void on_canfd_change(void)
{
    dronecan_set_canfd(s_canfd);
}

static void on_publish_period_change(void)
{
    (void)dronecan_set_task_period(msg_static_pressure_publish,
                                   (uint32_t)s_publish_period_ms * 1000U);
}

static const DroneCanParamDescriptor s_params[] = {
    {
        .name = "canfd",
        .type = DRONECAN_PARAM_BOOL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT,
        .default_value = {.boolean = (DRONECAN_CANFD_DEFAULT != 0)},
        .value = &s_canfd,
        .on_change = on_canfd_change,
    },
    {
        .name = "publish_period_ms",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.integer = PUBLISH_PERIOD_DEFAULT_MS},
        .min_value = {.integer = PUBLISH_PERIOD_MIN_MS},
        .max_value = {.integer = PUBLISH_PERIOD_MAX_MS},
        .value = &s_publish_period_ms,
        .on_change = on_publish_period_change,
    },
};

void app_params_install(void)
{
    /* SAVE/ERASE go through the core's store over the reserved flash area; the ring, the
     * sequence and the CRC live in dronecan_param_store.h, the flash itself in the port. */
    dronecan_param_store_attach(&dronecan_param_medium_stm32_flash);
    dronecan_params_set_store(&dronecan_param_store);
    dronecan_params_install(s_params, (uint16_t)(sizeof(s_params) / sizeof(s_params[0])));
}

void app_params_load(void)
{
    /* No store content yet, or a damaged blob: the initialized values already are the
     * defaults, so a false here needs no handling. */
    (void)dronecan_params_load();
}

uint32_t app_params_publish_period_us(void)
{
    return (uint32_t)s_publish_period_ms * 1000U;
}

#else

/* Nothing to install and nothing to link: the table, the registry and the flash store stay out
 * of a build without the parameter service. */
void app_params_install(void)
{
}

void app_params_load(void)
{
}

uint32_t app_params_publish_period_us(void)
{
    return APP_STATIC_PRESSURE_PERIOD_US;
}

#endif
