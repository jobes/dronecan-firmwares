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

/* The oversampling the sensor offers in PCONFIG bits 2..0, with the conversion time each one takes
 * on this board: measured on the bench, 8 averages per step, from the command to the result
 * landing. The two lowest steps sit on the sensor's ~2.9 ms floor and the rest grows by about a
 * microsecond per averaged sample, so the 20 ms the datasheet quotes for 4096x is a good 3x more
 * than this part needs. The encoding is not monotonic. */
static const struct
{
    uint8_t code;
    uint32_t conversion_us;
} s_oversampling[] = {
    {0x04U, 3157U},  /* 256 x */
    {0x05U, 3156U},  /* 512 x */
    {0x00U, 3929U},  /* 1024 x */
    {0x01U, 4702U},  /* 2048 x */
    {0x02U, 7078U},  /* 4096 x */
    {0x03U, 11023U}, /* 8192 x */
    {0x06U, 19633U}, /* 16384 x */
    {0x07U, 36737U}, /* 32768 x */
};

#define AIRSPEED_STEP_COUNT ((uint8_t)(sizeof(s_oversampling) / sizeof(s_oversampling[0])))

/* reg 0x30, bit 3: set while the sensor converts, cleared when the result is ready. Verified on the
 * bench, where polling it did not disturb the conversion. The table only says when to start
 * looking - this bit decides when the result may be read. */
#define AIRSPEED_STATUS_SCO 0x08U
#define AIRSPEED_POLL_US 300U
#define AIRSPEED_POLL_LIMIT 20U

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
static uint8_t s_polls;      /* status polls of the conversion in flight */
static uint32_t s_period_us; /* the publish period the oversampling was chosen for */
static uint32_t s_conversion_us;

#if AIRSPEED_SCAN

/* Temporary bench tool, only in a build with -DAIRSPEED_SCAN=1 (never in a released image): for
 * every oversampling step it measures how long the sensor needs to produce a new result - the
 * output registers only change when a conversion lands, so no timing table is needed - and how
 * much the pressure jitters with both ports at the same pressure. The results are read out over
 * SWD and the normal driver takes over when the scan is done. It runs from airspeed_spin() in
 * bounded slices, because the watchdog is only kicked in the main loop. */
#define AIRSPEED_SCAN_STEPS 8U
#define AIRSPEED_SCAN_ROUNDS 8U
#define AIRSPEED_SCAN_SETTLE_US 50000U
#define AIRSPEED_SCAN_TIMEOUT_US 600000U
#define AIRSPEED_SCAN_SLICE_US 5000U
#define AIRSPEED_SCAN_TRACE_SAMPLES 64U
#define AIRSPEED_SCAN_TRACE_INTERVAL_US 500U

#define AIRSPEED_SCAN_TRACE 1U
#define AIRSPEED_SCAN_SETTLE 2U
#define AIRSPEED_SCAN_ARM 3U
#define AIRSPEED_SCAN_WAIT 4U

typedef struct
{
    uint32_t code;    /* what the step programmed into PCONFIG */
    uint32_t rounds;  /* conversions that produced a new result */
    uint32_t missing; /* conversions that did not, within the timeout */
    uint32_t mean_us;
    uint32_t min_us;
    uint32_t max_us;
    float mean_pa;
    float sigma_pa;
} AirspeedScanStep;

AirspeedScanStep airspeed_scan_results[AIRSPEED_SCAN_STEPS];
uint32_t airspeed_scan_trace[AIRSPEED_SCAN_TRACE_SAMPLES]; /* (us after the command << 8) | reg 0x30 */

static const uint8_t s_scan_codes[AIRSPEED_SCAN_STEPS] = {0x04U, 0x05U, 0x00U, 0x01U,
                                                          0x02U, 0x03U, 0x06U, 0x07U};

static bool s_scan_active;
static uint8_t s_scan_state;
static uint8_t s_scan_step;
static uint8_t s_scan_round;   /* rounds attempted, the only counter that must always advance */
static uint8_t s_scan_samples; /* rounds that produced a usable reading */
static uint8_t s_scan_missing;
static uint8_t s_scan_trace_phase;
static uint8_t s_scan_trace_slot;
static uint64_t s_scan_at_us;
static uint64_t s_scan_command_us;
static uint32_t s_scan_sum_us;
static uint32_t s_scan_min_us;
static uint32_t s_scan_max_us;
static int32_t s_scan_baseline;
static int32_t s_scan_raw[AIRSPEED_SCAN_ROUNDS];

static bool airspeed_scan_read_raw(int32_t *out)
{
    uint8_t data[5];

    if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_PRESSURE, data, sizeof(data)))
    {
        return false;
    }
    *out = ((int32_t)(int8_t)data[0] << 16) | ((int32_t)data[1] << 8) | (int32_t)data[2];
    return true;
}

static void airspeed_scan_step_done(void)
{
    AirspeedScanStep *result = &airspeed_scan_results[s_scan_step];
    float mean = 0.0f;
    float spread = 0.0f;

    for (uint8_t i = 0U; i < s_scan_samples; i++)
    {
        mean += (float)s_scan_raw[i] / AIRSPEED_RAW_PER_PA;
    }
    if (s_scan_samples > 0U)
    {
        mean /= (float)s_scan_samples;
        for (uint8_t i = 0U; i < s_scan_samples; i++)
        {
            const float delta = ((float)s_scan_raw[i] / AIRSPEED_RAW_PER_PA) - mean;
            spread += delta * delta;
        }
        if (s_scan_samples > 1U)
        {
            spread /= (float)(s_scan_samples - 1U);
        }
    }

    result->code = s_scan_codes[s_scan_step];
    result->rounds = s_scan_samples;
    result->missing = s_scan_missing;
    result->mean_us = (s_scan_samples > 0U) ? (s_scan_sum_us / s_scan_samples) : 0U;
    result->min_us = (s_scan_min_us == 0xFFFFFFFFU) ? 0U : s_scan_min_us;
    result->max_us = s_scan_max_us;
    result->mean_pa = mean;
    result->sigma_pa = sqrtf(spread);
}

static void airspeed_scan_begin_step(void)
{
    uint8_t config = 0U;

    if (s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, &config, 1U))
    {
        (void)s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG,
                                    (uint8_t)((config & 0xF8U) | s_scan_codes[s_scan_step]));
    }
    s_scan_round = 0U;
    s_scan_samples = 0U;
    s_scan_missing = 0U;
    s_scan_sum_us = 0U;
    s_scan_min_us = 0xFFFFFFFFU;
    s_scan_max_us = 0U;
    s_scan_state = AIRSPEED_SCAN_SETTLE;
    s_scan_at_us = dronecan_micros() + AIRSPEED_SCAN_SETTLE_US;
}

static void airspeed_scan_round_done(void)
{
    s_scan_round++;
    if (s_scan_round >= AIRSPEED_SCAN_ROUNDS)
    {
        airspeed_scan_step_done();
        s_scan_step++;
        if (s_scan_step >= AIRSPEED_SCAN_STEPS)
        {
            s_scan_active = false;
            s_configured = false; /* the normal path configures the sensor again */
            return;
        }
        airspeed_scan_begin_step();
        return;
    }
    s_scan_state = AIRSPEED_SCAN_ARM;
}

/* One trace of reg 0x30 around a command, at 4096x: it is the status register the Arduino driver
 * polls for the end of a conversion, and this is where its behaviour is verified. */
static void airspeed_scan_spin_trace(void)
{
    uint8_t status = 0U;

    if (s_scan_trace_phase == 0U)
    {
        uint8_t config = 0U;

        if (s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, &config, 1U))
        {
            (void)s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG,
                                        (uint8_t)((config & 0xF8U) | AIRSPEED_OVERSAMPLING_4096X));
        }
        s_scan_trace_phase = 1U;
        s_scan_at_us = dronecan_micros() + AIRSPEED_SCAN_SETTLE_US;
        return;
    }
    if (s_scan_trace_phase == 1U)
    {
        if (dronecan_micros() < s_scan_at_us)
        {
            return;
        }
        (void)s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND, &status, 1U);
        airspeed_scan_trace[0] = status;
        (void)s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND,
                                    AIRSPEED_COMMAND_CONVERT);
        s_scan_command_us = dronecan_micros();
        s_scan_trace_slot = 1U;
        s_scan_trace_phase = 2U;
        s_scan_at_us = s_scan_command_us + AIRSPEED_SCAN_TRACE_INTERVAL_US;
        return;
    }
    if (dronecan_micros() < s_scan_at_us)
    {
        return;
    }
    s_scan_at_us += AIRSPEED_SCAN_TRACE_INTERVAL_US;
    if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND, &status, 1U))
    {
        status = 0xFFU; /* a read that failed is a data point too */
    }
    airspeed_scan_trace[s_scan_trace_slot] =
        (uint32_t)((dronecan_micros() - s_scan_command_us) << 8) | status;
    s_scan_trace_slot++;
    if (s_scan_trace_slot >= AIRSPEED_SCAN_TRACE_SAMPLES)
    {
        s_scan_step = 0U;
        airspeed_scan_begin_step();
    }
}

static void airspeed_scan_spin(void)
{
    const uint64_t slice_end = dronecan_micros() + AIRSPEED_SCAN_SLICE_US;

    switch (s_scan_state)
    {
    case AIRSPEED_SCAN_TRACE:
        airspeed_scan_spin_trace();
        return;

    case AIRSPEED_SCAN_SETTLE:
        if (dronecan_micros() >= s_scan_at_us)
        {
            s_scan_state = AIRSPEED_SCAN_ARM;
        }
        return;

    case AIRSPEED_SCAN_ARM:
    {
        int32_t raw = 0;

        /* A read or a command that failed only costs this round: the step has to move on. */
        if (!airspeed_scan_read_raw(&raw))
        {
            s_scan_missing++;
            airspeed_scan_round_done();
            return;
        }
        s_scan_baseline = raw;
        if (!s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND,
                                   AIRSPEED_COMMAND_CONVERT))
        {
            s_scan_missing++;
            airspeed_scan_round_done();
            return;
        }
        s_scan_command_us = dronecan_micros();
        s_scan_state = AIRSPEED_SCAN_WAIT;
        return;
    }

    default: /* AIRSPEED_SCAN_WAIT */
        while (dronecan_micros() < slice_end)
        {
            int32_t raw = 0;
            const uint32_t elapsed = (uint32_t)(dronecan_micros() - s_scan_command_us);

            if (!airspeed_scan_read_raw(&raw))
            {
                s_scan_missing++;
                airspeed_scan_round_done();
                return;
            }
            if (raw != s_scan_baseline)
            {
                s_scan_raw[s_scan_samples] = raw;
                s_scan_samples++;
                s_scan_sum_us += elapsed;
                if (elapsed < s_scan_min_us)
                {
                    s_scan_min_us = elapsed;
                }
                if (elapsed > s_scan_max_us)
                {
                    s_scan_max_us = elapsed;
                }
                airspeed_scan_round_done();
                return;
            }
            if (elapsed > AIRSPEED_SCAN_TIMEOUT_US)
            {
                /* No new result at all: count the round, keep no sample for it, and move on. */
                s_scan_missing++;
                airspeed_scan_round_done();
                return;
            }
        }
        return;
    }
}

#endif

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
    app_params_calibration_cancel();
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
    uint8_t config = 0U;
    const uint32_t period_us = app_params_publish_period_us();
    uint8_t step = 0U;

    /* The step that fits the period: half of it has to hold one conversion, so a slow publisher
     * gets a quieter sensor and a fast one still gets a fresh sample. */
    for (uint8_t i = 1U; i < AIRSPEED_STEP_COUNT; i++)
    {
        if ((2U * s_oversampling[i].conversion_us) <= period_us)
        {
            step = i;
        }
    }

    if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, &config, 1U))
    {
        return false;
    }
    /* Only the oversampling field is this driver's business, the bits above it are kept. */
    config = (uint8_t)((config & 0xF8U) | s_oversampling[step].code);
    if (!s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_CONFIG, config))
    {
        return false;
    }
    s_conversion_us = s_oversampling[step].conversion_us;
    s_period_us = period_us;
    return true;
}

static bool airspeed_start(uint64_t now)
{
    if (!s_bus->write_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND, AIRSPEED_COMMAND_CONVERT))
    {
        return false;
    }
    /* The first look at the status bit lands just before the table says the result is due. */
    s_at_us = now + ((s_conversion_us > AIRSPEED_POLL_US) ? (s_conversion_us - AIRSPEED_POLL_US)
                                                          : 0U);
    s_polls = 0U;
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
 * hides under a pressure below the floor. The value is a magnitude, so the error covers the
 * distance from it either way, and the scale multiplies the spread the way it multiplies the
 * value. */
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

/* v = k*sqrt(q) of the magnitude: a pitot and a static port that are plumbed the other way round
 * measure the same differential pressure with the opposite sign, so its magnitude is the airspeed
 * that belongs to it. Nothing here is clamped and nothing is negative. */
static float airspeed_from_pressure(float pressure_pa)
{
    return AIRSPEED_MPS_PER_SQRT_PA * sqrtf(fabsf(pressure_pa));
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
    const float raw_pressure_pa = (float)raw / AIRSPEED_RAW_PER_PA;
    app_params_calibration_sample(now, raw_pressure_pa);
    s_pressure_pa = raw_pressure_pa - app_params_airspeed_offset_pa();

    /* The scale is never negative (its range enforces that) and it multiplies the magnitude, so a
     * swapped pitot and static pair still reads the airspeed that belongs to it. */
    s_airspeed_mps = (fabsf(s_pressure_pa) < (float)app_params_airspeed_threshold_pa())
        ? 0.0f
        : app_params_airspeed_scale() * airspeed_from_pressure(s_pressure_pa);
    s_sample_us = now;
    return true;
}

void airspeed_init(void)
{
#if AIRSPEED_SCAN
    /* The scan programs the sensor itself, the normal path configures it again when it is done. */
    s_scan_active = true;
    s_scan_state = AIRSPEED_SCAN_TRACE;
#else
    s_configured = airspeed_configure();
#endif
}

void airspeed_spin(void)
{
    const uint64_t now = dronecan_micros();
    app_params_calibration_spin(now);

#if AIRSPEED_SCAN
    if (s_scan_active)
    {
        airspeed_scan_spin();
        return;
    }
#endif

    if (now < s_at_us)
    {
        return;
    }

    if (s_converting)
    {
        uint8_t status = 0U;

        if (!s_bus->read_register(AIRSPEED_I2C_ADDRESS, AIRSPEED_REG_COMMAND, &status, 1U))
        {
            s_converting = false;
            airspeed_failed(now);
            return;
        }
        if ((status & AIRSPEED_STATUS_SCO) != 0U)
        {
            /* Still converting, so this part is slower than the table: look again shortly, but not
             * forever - a status bit that never clears is a failure like any other. */
            s_polls++;
            if (s_polls > AIRSPEED_POLL_LIMIT)
            {
                s_converting = false;
                airspeed_failed(now);
                return;
            }
            s_at_us = now + AIRSPEED_POLL_US;
            return;
        }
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

    /* The publish period is a parameter, so the oversampling that fits it has to follow it. */
    if (s_period_us != app_params_publish_period_us())
    {
        s_configured = false;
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
