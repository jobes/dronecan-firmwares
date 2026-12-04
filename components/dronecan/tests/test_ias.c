#include "unity.h"
#include "airspeed.h"
#include "app_params.h"
#include "dronecan.h"
#include "dronecan_board.h"
#include "dronecan_params.h"
#include "fake_port.h"
#include <math.h>
#include <string.h>

const DroneCanParamMedium DRONECAN_BOARD_PARAM_MEDIUM = {0};
static float s_raw_pa;
static bool s_sensor_ok;

void msg_indicated_airspeed_publish(void) {}

static bool sensor_write(uint8_t address, uint8_t reg, uint8_t value)
{
    (void)address; (void)reg; (void)value;
    return s_sensor_ok;
}
static bool sensor_read(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)address;
    if (!s_sensor_ok) { return false; }
    memset(data, 0, length);
    if (reg == 0x06U)
    {
        uint32_t raw = (uint32_t)(int32_t)(s_raw_pa * 2048.0f);
        data[0] = (uint8_t)(raw >> 16);
        data[1] = (uint8_t)(raw >> 8);
        data[2] = (uint8_t)raw;
    }
    return true;
}
const DroneCanI2c DRONECAN_BOARD_I2C = {sensor_write, sensor_read};

static const DroneCanParamDescriptor *param(const char *name)
{
    return dronecan_param_by_name(name, (uint8_t)strlen(name));
}
static void calibrate(bool value)
{
    TEST_ASSERT_TRUE(dronecan_param_set_bool(param("airspeed_calibrate"), value));
}
static bool calibrating(void)
{
    return *(bool *)param("airspeed_calibrate")->value;
}
static void reset_ias(void)
{
    fake_port_reset();
    dronecan_init(&fake_port);
    app_params_install();
    dronecan_params_reset_defaults();
    s_sensor_ok = true;
    s_raw_pa = 0.0f;
}


static void feed_calibration(float pressure)
{
    for (unsigned i = 0; i < 60U; i++)
    {
        app_params_calibration_sample(dronecan_micros(), pressure + ((i & 1U) ? 1.0f : -1.0f));
        fake_port_advance(50000U);
    }
    app_params_calibration_spin(dronecan_micros());
}
static void test_signed_calibration_ignores_offset_threshold_and_scale(void)
{
    reset_ias();
    for (int threshold = 0; threshold <= 255; threshold += 255)
    {
        TEST_ASSERT_TRUE(dronecan_param_set_int(param("airspeed_threshold_pa"), threshold));
        TEST_ASSERT_TRUE(dronecan_param_set_real(param("airspeed_offset_pa"), 100.0f));
        TEST_ASSERT_TRUE(dronecan_param_set_real(param("airspeed_scale"), 0.0f));
        calibrate(true);
        feed_calibration(-23.0f);
        TEST_ASSERT_FALSE(calibrating());
        TEST_ASSERT_FLOAT_WITHIN(0.001f, -23.0f, app_params_airspeed_offset_pa());
        calibrate(true);
        feed_calibration(17.0f);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 17.0f, app_params_airspeed_offset_pa());
    }
}
static void test_cancel_repeat_and_missing_samples(void)
{
    reset_ias();
    TEST_ASSERT_TRUE(dronecan_param_set_real(param("airspeed_offset_pa"), 42.0f));
    calibrate(true);
    app_params_calibration_sample(0U, -20.0f);
    calibrate(false);
    fake_port_advance(3000000U);
    app_params_calibration_spin(dronecan_micros());
    TEST_ASSERT_EQUAL_FLOAT(42.0f, app_params_airspeed_offset_pa());
    calibrate(true);
    for (unsigned i = 0; i < 60; i++)
    {
        calibrate(true); /* Writes are callbacks even when the value did not change. */
        app_params_calibration_sample(dronecan_micros(), -10.0f);
        fake_port_advance(50000U);
    }
    app_params_calibration_spin(dronecan_micros());
    TEST_ASSERT_FALSE(calibrating());
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, app_params_airspeed_offset_pa());
    calibrate(true);
    app_params_calibration_sample(dronecan_micros(), 200.0f);
    fake_port_advance(3000000U);
    app_params_calibration_spin(dronecan_micros());
    TEST_ASSERT_FALSE(calibrating());
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, app_params_airspeed_offset_pa());
}
static void test_threshold_bounds_and_storage(void)
{
    reset_ias();
    TEST_ASSERT_EQUAL_INT32(0, app_params_airspeed_threshold_pa());
    TEST_ASSERT_FALSE(dronecan_param_set_int(param("airspeed_threshold_pa"), -1));
    TEST_ASSERT_FALSE(dronecan_param_set_int(param("airspeed_threshold_pa"), 256));
    TEST_ASSERT_TRUE(dronecan_param_set_int(param("airspeed_threshold_pa"), 255));
    TEST_ASSERT_TRUE(dronecan_param_set_real(param("airspeed_offset_pa"), -12.0f));
    calibrate(true);
    uint8_t blob[DRONECAN_PARAM_BLOB_MAX];
    uint16_t length = dronecan_params_serialize(blob, sizeof(blob));
    TEST_ASSERT_GREATER_THAN_UINT16(0, length);
    uint16_t count = 0;
    while (dronecan_param_by_index(count) != NULL) { count++; }
    TEST_ASSERT_EQUAL_UINT8(count - 1U, blob[1]);
    dronecan_params_reset_defaults();
    TEST_ASSERT_TRUE(dronecan_params_deserialize(blob, length));
    TEST_ASSERT_FALSE(calibrating());
    TEST_ASSERT_EQUAL_INT32(255, app_params_airspeed_threshold_pa());
    TEST_ASSERT_EQUAL_FLOAT(-12.0f, app_params_airspeed_offset_pa());
    /* Even a blob from another version must never restore a transient true. */
    const char *name = "airspeed_calibrate";
    uint8_t old_blob[64] = {DRONECAN_PARAM_BLOB_FORMAT, 1};
    old_blob[2] = (uint8_t)strlen(name);
    memcpy(&old_blob[3], name, strlen(name));
    old_blob[3 + strlen(name)] = DRONECAN_PARAM_BOOL;
    old_blob[4 + strlen(name)] = 1;
    TEST_ASSERT_TRUE(dronecan_params_deserialize(old_blob, (uint16_t)(5 + strlen(name))));
    TEST_ASSERT_FALSE(calibrating());
}
static void run_sensor(uint64_t duration)
{
    for (uint64_t i = 0; i < duration; i += 1000U)
    {
        fake_port_advance(1000U);
        airspeed_spin();
    }
}
static void test_real_driver_threshold_calibration_and_failure(void)
{
    reset_ias();
    airspeed_init();
    TEST_ASSERT_TRUE(dronecan_param_set_int(param("airspeed_threshold_pa"), 5));
    TEST_ASSERT_TRUE(dronecan_param_set_real(param("airspeed_offset_pa"), 20.0f));
    const float pressures[] = {16.0f, 24.0f, 15.0f, 25.0f};
    for (unsigned i = 0; i < 4; i++)
    {
        s_raw_pa = pressures[i];
        run_sensor(100000U);
        AirspeedSample sample;
        TEST_ASSERT_TRUE(airspeed_sample(&sample));
        if (i < 2) { TEST_ASSERT_EQUAL_FLOAT(0.0f, sample.airspeed_mps); }
        else { TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.2777531f * sqrtf(5.0f), sample.airspeed_mps); }
        TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, sample.variance_m2s2);
    }
    TEST_ASSERT_TRUE(dronecan_param_set_int(param("airspeed_threshold_pa"), 255));
    s_raw_pa = -23.0f;
    calibrate(true);
    run_sensor(3100000U);
    TEST_ASSERT_FALSE(calibrating());
    TEST_ASSERT_EQUAL_FLOAT(-23.0f, app_params_airspeed_offset_pa());
    calibrate(true);
    run_sensor(100000U);
    s_sensor_ok = false;
    run_sensor(100000U);
    TEST_ASSERT_FALSE(calibrating());
    TEST_ASSERT_EQUAL_FLOAT(-23.0f, app_params_airspeed_offset_pa());
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_signed_calibration_ignores_offset_threshold_and_scale);
    RUN_TEST(test_cancel_repeat_and_missing_samples);
    RUN_TEST(test_threshold_bounds_and_storage);
    RUN_TEST(test_real_driver_threshold_calibration_and_failure);
    return UNITY_END();
}
