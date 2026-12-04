#include "app_params.h"

#include "app.h"
#include "dronecan_config.h"

/* Signed zero-pressure bias, calibrated from raw samples with equal pressure at both ports. */
#define AIRSPEED_OFFSET_DEFAULT_PA 0.0f
#define AIRSPEED_OFFSET_MIN_PA (-4096.0f)
#define AIRSPEED_OFFSET_MAX_PA 4096.0f

/* Installation error of the pitot tube (position error): the reported airspeed is multiplied by
 * it, 1.0 = trust the sensor. A pitot and a static port that are plumbed the wrong way round need
 * no correction here - the driver reports the magnitude of the differential pressure, so such a
 * pair reads the airspeed that belongs to it - and the parameter stays a pure multiplier. */
#define AIRSPEED_SCALE_DEFAULT 1.0f
#define AIRSPEED_SCALE_MIN 0.0f
#define AIRSPEED_SCALE_MAX 2.0f

#if DRONECAN_PARAMS

#include "dronecan.h"
#include "dronecan_board.h"
#include "dronecan_can_bitrate.h"
#include "dronecan_can_params.h"
#include "dronecan_params.h"
#include "msg_indicated_airspeed.h"

#define AIRSPEED_CALIBRATION_US 3000000ULL
#define AIRSPEED_CALIBRATION_MIN_SPAN_US 2000000ULL

/* The airspeed publisher's period. The CAN transport parameters (canfd_enabled,
 * canfd_data_bitrate_mbps) and the arbitration bit rate the node found
 * (can_arbitration_bitrate_kbps) are the shared ones, see dronecan_can_params.h and
 * dronecan_can_bitrate.h. */

#define PUBLISH_PERIOD_MIN_MS 10
#define PUBLISH_PERIOD_MAX_MS 1000
#define PUBLISH_PERIOD_DEFAULT_MS ((int32_t)(APP_AIRSPEED_PERIOD_US / 1000U))

static int32_t s_publish_period_ms = PUBLISH_PERIOD_DEFAULT_MS;
static float s_airspeed_offset_pa = AIRSPEED_OFFSET_DEFAULT_PA;
static float s_airspeed_scale = AIRSPEED_SCALE_DEFAULT;
static int32_t s_airspeed_threshold_pa;
static bool s_airspeed_calibrate;
static bool s_calibration_active;
static uint64_t s_calibration_start_us;
static uint64_t s_calibration_first_us;
static uint64_t s_calibration_last_us;
static uint32_t s_calibration_count;
static float s_calibration_sum_pa;

static void on_calibrate_change(void)
{
    if (s_airspeed_calibrate && !s_calibration_active)
    {
        s_calibration_start_us = dronecan_micros();
        s_calibration_count = 0U;
        s_calibration_sum_pa = 0.0f;
        s_calibration_active = true;
    }
    else if (!s_airspeed_calibrate)
    {
        s_calibration_active = false;
    }
}

static void on_publish_period_change(void)
{
    (void)dronecan_set_task_period(msg_indicated_airspeed_publish,
                                   (uint32_t)s_publish_period_ms * 1000U);
}

static const DroneCanParamDescriptor s_params[] = {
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
    {
        .name = "airspeed_offset_pa",
        .type = DRONECAN_PARAM_REAL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.real = AIRSPEED_OFFSET_DEFAULT_PA},
        .min_value = {.real = AIRSPEED_OFFSET_MIN_PA},
        .max_value = {.real = AIRSPEED_OFFSET_MAX_PA},
        .value = &s_airspeed_offset_pa,
    },
    {
        .name = "airspeed_scale",
        .type = DRONECAN_PARAM_REAL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.real = AIRSPEED_SCALE_DEFAULT},
        .min_value = {.real = AIRSPEED_SCALE_MIN},
        .max_value = {.real = AIRSPEED_SCALE_MAX},
        .value = &s_airspeed_scale,
    },
    {
        .name = "airspeed_calibrate",
        .type = DRONECAN_PARAM_BOOL,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_VOLATILE,
        .default_value = {.boolean = false},
        .value = &s_airspeed_calibrate,
        .on_change = on_calibrate_change,
    },
    {
        .name = "airspeed_threshold_pa",
        .type = DRONECAN_PARAM_INT,
        .flags = DRONECAN_PARAM_FLAG_HAS_DEFAULT | DRONECAN_PARAM_FLAG_HAS_MIN |
                 DRONECAN_PARAM_FLAG_HAS_MAX,
        .default_value = {.integer = 0},
        .min_value = {.integer = 0},
        .max_value = {.integer = 255},
        .value = &s_airspeed_threshold_pa,
    },
};

void app_params_install(void)
{
    app_params_calibration_cancel();
    /* SAVE/ERASE go through the core's store; the ring, the sequence and the CRC live in
     * dronecan_param_store.h, the medium of this board in dronecan_board.h. */
    dronecan_param_store_attach(&DRONECAN_BOARD_PARAM_MEDIUM);
    dronecan_params_set_store(&dronecan_param_store);
    dronecan_params_install(s_params, (uint16_t)(sizeof(s_params) / sizeof(s_params[0])));
    /* Appended, not merged: the firmware's own table stays index 0. */
    dronecan_can_params_install();
    dronecan_can_bitrate_install();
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

float app_params_airspeed_offset_pa(void)
{
    return s_airspeed_offset_pa;
}

float app_params_airspeed_scale(void)
{
    return s_airspeed_scale;
}

int32_t app_params_airspeed_threshold_pa(void)
{
    return s_airspeed_threshold_pa;
}

void app_params_calibration_sample(uint64_t now, float raw_pressure_pa)
{
    if (!s_calibration_active || (now - s_calibration_start_us >= AIRSPEED_CALIBRATION_US))
    {
        return;
    }
    if (s_calibration_count == 0U)
    {
        s_calibration_first_us = now;
    }
    s_calibration_last_us = now;
    s_calibration_sum_pa += raw_pressure_pa;
    s_calibration_count++;
}

void app_params_calibration_spin(uint64_t now)
{
    if (!s_calibration_active || (now - s_calibration_start_us < AIRSPEED_CALIBRATION_US))
    {
        return;
    }
    /* Require samples spanning the window, not a short burst followed by silence. */
    if ((s_calibration_count >= 3U) &&
        (s_calibration_last_us - s_calibration_first_us >= AIRSPEED_CALIBRATION_MIN_SPAN_US) &&
        (now - s_calibration_last_us <= app_params_publish_period_us() + 200000ULL))
    {
        const float offset = s_calibration_sum_pa / (float)s_calibration_count;
        if ((offset >= AIRSPEED_OFFSET_MIN_PA) && (offset <= AIRSPEED_OFFSET_MAX_PA))
        {
            s_airspeed_offset_pa = offset;
        }
    }
    app_params_calibration_cancel();
}

void app_params_calibration_cancel(void)
{
    s_airspeed_calibrate = false;
    s_calibration_active = false;
}

#else

/* Nothing to install and nothing to link: the table, the registry and the parameter store stay
 * out of a build without the parameter service. */
void app_params_install(void)
{
}

void app_params_load(void)
{
}

uint32_t app_params_publish_period_us(void)
{
    return APP_AIRSPEED_PERIOD_US;
}

float app_params_airspeed_offset_pa(void)
{
    return AIRSPEED_OFFSET_DEFAULT_PA;
}

float app_params_airspeed_scale(void)
{
    return AIRSPEED_SCALE_DEFAULT;
}

int32_t app_params_airspeed_threshold_pa(void)
{
    return 0;
}

void app_params_calibration_sample(uint64_t now, float raw_pressure_pa)
{
    (void)now;
    (void)raw_pressure_pa;
}
void app_params_calibration_spin(uint64_t now)
{
    (void)now;
}

void app_params_calibration_cancel(void)
{
}

#endif
