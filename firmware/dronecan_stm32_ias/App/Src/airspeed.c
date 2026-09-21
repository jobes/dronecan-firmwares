#include "airspeed.h"

#include <math.h>

#include "app_params.h"
#include "dronecan.h"
#include "dronecan_board.h"
#include "msgs/msg_node_status.h"

/* XGZP6897D of the non-C series, i.e. the one at address 0x6D with these registers ("XGZP6897DC"
 * is a different device at 0x58). */
#define AIRSPEED_I2C_ADDRESS 0x6DU
#define AIRSPEED_REG_COMMAND 0x30U  /* write 0x0A here: convert pressure and temperature */
#define AIRSPEED_REG_PRESSURE 0x06U /* 24 bit signed pressure, then 16 bit temperature */
#define AIRSPEED_REG_CONFIG 0xA6U   /* bits 2..0: pressure oversampling */
#define AIRSPEED_COMMAND_CONVERT 0x0AU
#define AIRSPEED_OVERSAMPLING_4096X 0x02U

/* The datasheet's K factor follows the sensor's positive range: 2048 is the 2.5 kPa one of this
 * node, and pressure in Pa is raw / K. Another range needs another K here. */
#define AIRSPEED_RAW_PER_PA 2048.0f

/* Indicated airspeed from the differential pressure, v = sqrt(2 q / rho0), rho0 = 1.225 kg/m3
 * (ISA sea level). */
#define AIRSPEED_MPS_PER_SQRT_PA 1.2777531f

/* What the differential pressure of this sensor is worth as a measurement, for the variance the
 * node publishes. Two parts, added up in quadrature:
 *
 * - the accuracy of the datasheet, a relative one: 2.5 % of the pressure that is being read. On
 *   its own it would make the node equally (in)accurate at every airspeed, which is not how the
 *   sensor behaves.
 * - the floor of the sensor, the pressure it cannot resolve at all (noise and whatever the
 *   calibration of airspeed_offset_pa leaves behind). It is a constant, and it is what dominates
 *   at low airspeed, where the relative part is a small fraction of a small pressure.
 *
 * With both, the accuracy of the reading improves with airspeed and settles at the 2.5 % (halved
 * to 1.25 % of the airspeed by v = k*sqrt(q)) that is left at the top of the range. The datasheet
 * gives no floor, so it is the one number here to measure on the bench: watch how much a covered
 * pitot jitters in Pa. Setting it to 0 gives the pure relative model, setting it to the accuracy
 * at full scale (62.5 Pa for this 2.5 kPa part) gives the conservative one. What the installation
 * of the tube does to the accuracy is not part of this model: that is airspeed_scale, which is
 * not a property of the sensor and multiplies both the value and this spread. */
#define AIRSPEED_ACCURACY_PERCENT 2.5f
#define AIRSPEED_PRESSURE_FLOOR_PA 5.0f

/* Conversion time of the oversampling the driver programs, plus margin. */
#define AIRSPEED_CONVERSION_US 25000U
/* Cadence a failed transfer is retried at, so a missing sensor does not busy the loop. */
#define AIRSPEED_RETRY_US 100000U
/* A sample older than this is not reported any more. */
#define AIRSPEED_STALE_US 200000U
/* Consecutive failed reads before NodeStatus says WARNING, and before it says ERROR. */
#define AIRSPEED_WARNING_AFTER 4U
#define AIRSPEED_ERROR_AFTER 40U

static const DroneCanI2c *const s_bus = &DRONECAN_BOARD_I2C;

static uint64_t s_at_us;     /* when the state machine may move on */
static uint64_t s_sample_us; /* when the newest sample was taken */
static float s_airspeed_mps;
static float s_pressure_pa;
static uint8_t s_failures;
static uint8_t s_health; /* what this driver last reported */
static bool s_configured;
static bool s_converting;

/* Reports the severity of the sensor to NodeStatus, but only changes a health this driver owns:
 * a failed port init - or anything else - may have set a higher one in the meantime, and a
 * sensor that comes back must not clear it. */
static void airspeed_report_health(uint8_t health)
{
    const uint8_t reported = s_health;
    struct uavcan_protocol_NodeStatus status;

    if (reported == health)
    {
        return;
    }
    s_health = health;

    dronecan_node_status_get(&status);
    if (status.health == reported)
    {
        dronecan_node_status_set_health(health);
    }
}

static void airspeed_failed(uint64_t now)
{
    if (s_failures < 0xFFU)
    {
        s_failures++;
    }
    if (s_failures >= AIRSPEED_ERROR_AFTER)
    {
        airspeed_report_health(DRONECAN_HEALTH_ERROR);
    }
    else if (s_failures >= AIRSPEED_WARNING_AFTER)
    {
        airspeed_report_health(DRONECAN_HEALTH_WARNING);
    }
    s_at_us = now + AIRSPEED_RETRY_US;
}

static bool airspeed_configure(void)
{
    uint8_t config;

    if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, &config, 1U))
    {
        return false;
    }
    /* Only the oversampling field is this driver's business, the bits above it are kept. */
    config = (uint8_t)((config & 0xF8U) | AIRSPEED_OVERSAMPLING_4096X);
    return s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, config);
}

static bool airspeed_start(uint64_t now)
{
    if (!s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND, AIRSPEED_COMMAND_CONVERT))
    {
        return false;
    }
    s_at_us = now + AIRSPEED_CONVERSION_US;
    s_converting = true;
    return true;
}

/* 1 sigma of an indicated airspeed, squared: what the message carries.
 *
 * sigma_pa is the error of one sample in Pa, the two parts above added in quadrature. Indicated
 * airspeed is v = k*sqrt(q), so what that error covers is the airspeed between the reading and
 * the reading plus the error, k*(sqrt(q + sigma_pa) - sqrt(q)). For the small errors of a normal
 * flight that is the slope k/(2*sqrt(q)) times sigma_pa; near zero pressure, where the slope
 * alone would run away, it is the honest statement instead: every airspeed up to k*sqrt(sigma_pa)
 * hides under a pressure below the floor. The reading may be negative, which changes nothing: the
 * distance from zero is the magnitude, and the scale multiplies the spread the way it multiplies
 * the value. */
static float airspeed_variance(float pressure_pa, float scale)
{
    const float pressure = fabsf(pressure_pa);
    const float relative = (AIRSPEED_ACCURACY_PERCENT / 100.0f) * pressure;
    const float sigma_pa =
        sqrtf((AIRSPEED_PRESSURE_FLOOR_PA * AIRSPEED_PRESSURE_FLOOR_PA) + (relative * relative));
    const float sigma_v =
        AIRSPEED_MPS_PER_SQRT_PA * (sqrtf(pressure + sigma_pa) - sqrtf(pressure));
    const float sigma = fabsf(scale) * sigma_v;

    return sigma * sigma;
}

/* v = k*sqrt(q) with the sign kept, so a pressure on the wrong side of the reading is a negative
 * airspeed. Clamping that to 0 m/s hides a swapped pitot and static pair, or a sensor below its
 * zero, until the aircraft is fast enough for the error to show in the value. */
static float airspeed_from_pressure(float pressure_pa)
{
    if (pressure_pa > 0.0f)
    {
        return AIRSPEED_MPS_PER_SQRT_PA * sqrtf(pressure_pa);
    }
    if (pressure_pa < 0.0f)
    {
        return -AIRSPEED_MPS_PER_SQRT_PA * sqrtf(-pressure_pa);
    }
    return 0.0f;
}

static bool airspeed_read(uint64_t now)
{
    uint8_t data[5];
    int32_t raw;

    if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_PRESSURE, data, sizeof(data)))
    {
        return false;
    }

    /* The burst ends with the sensor's temperature, which nothing here uses. */
    raw = ((int32_t)(int8_t)data[0] << 16) | ((int32_t)data[1] << 8) | (int32_t)data[2];
    s_pressure_pa = ((float)raw / AIRSPEED_RAW_PER_PA) - app_params_airspeed_offset_pa();

    /* The scale is never negative (its range enforces that) and the magnitude keeps the sign of the
     * airspeed a property of the pressure: a swapped port pair stays visible as a negative value. */
    s_airspeed_mps = app_params_airspeed_scale() * airspeed_from_pressure(s_pressure_pa);
    s_sample_us = now;
    return true;
}

void airspeed_init(void)
{
    s_configured = airspeed_configure();
}

void airspeed_spin(void)
{
    const uint64_t now = dronecan_micros();

    if (now < s_at_us)
    {
        return;
    }

    if (s_converting)
    {
        s_converting = false;
        s_at_us = now;
        if (airspeed_read(now))
        {
            s_failures = 0;
            airspeed_report_health(DRONECAN_HEALTH_OK);
            return;
        }
        airspeed_failed(now);
        return;
    }

    if (!s_configured && !(s_configured = airspeed_configure()))
    {
        airspeed_failed(now);
        return;
    }
    if (!airspeed_start(now))
    {
        airspeed_failed(now);
    }
}

bool airspeed_sample(AirspeedSample *out)
{
    if ((dronecan_micros() - s_sample_us) > AIRSPEED_STALE_US)
    {
        return false;
    }

    out->airspeed_mps = s_airspeed_mps;
    out->variance_m2s2 = airspeed_variance(s_pressure_pa, app_params_airspeed_scale());
    return true;
}
