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

/* Pressure in Pa subtracted from what the sensor measures, i.e. the sensor's own zero error at
 * zero airspeed (see airspeed.c). 0.0 without the parameter service. */
float app_params_airspeed_offset_pa(void);

/* Airspeed multiplier for the installation error of the pitot tube (position error), 0.0 or more.
 * 1.0 without the parameter service. */
float app_params_airspeed_scale(void);

/* Threshold only affects reported speed, never raw calibration samples. */
int32_t app_params_airspeed_threshold_pa(void);

/* Nonblocking three-second calibration. A sensor failure cancels and keeps the old offset. */
void app_params_calibration_sample(uint64_t now, float raw_pressure_pa);
void app_params_calibration_spin(uint64_t now);
void app_params_calibration_cancel(void);
