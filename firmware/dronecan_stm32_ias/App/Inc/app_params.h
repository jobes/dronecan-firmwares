#pragma once

#include <stdint.h>

/* The parameters this node answers uavcan.protocol.param.GetSet for, and where they are kept.
 * install() before dronecan_init() (it registers the store and this board's medium), load()
 * after it: a restored value runs its on_change, and those need the transport and the task
 * table to exist. */
void app_params_install(void);
void app_params_load(void);

/* The publish period in force, the restored one once load() ran. Register the task with it so
 * the parameter and the schedule agree from the first period on. */
uint32_t app_params_publish_period_us(void);
