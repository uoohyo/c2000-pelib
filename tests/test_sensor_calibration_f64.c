/*!
 * @file test_sensor_calibration_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify offset estimation, count lifecycle and explicit measurement updates.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_sensor.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64SensorOffsetConfig stConfig = {10.0, 3, 0.25, 1.0};
    f64SensorOffsetState  stState;
    memset(&stState, 0xA5, sizeof(stState));
    TEST_CHECK(initSensorOffsetF64(&stState, &stConfig) == CONTROL_OK);
    f64SensorOffsetOutput stOutput = {99.0, 99, 99};
    TEST_CHECK(stepSensorOffsetF64(&stState, 20.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64InputOffset, 15.0, 1e-13, 0.0));
    TEST_CHECK(stOutput.u32Remaining == 2 && stOutput.u16Complete == 0);
    f64SensorOffsetState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f64SensorOffsetOutput stOutputBefore;
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepSensorOffsetF64(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(stepSensorOffsetF64(&stState, 20.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64InputOffset, 20.0, 1e-13, 0.0));
    TEST_CHECK(stOutput.u32Remaining == 1 && stOutput.u16Complete == 0);
    TEST_CHECK(stepSensorOffsetF64(&stState, 30.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64InputOffset, 25.0, 1e-13, 0.0));
    TEST_CHECK(stOutput.u32Remaining == 0 && stOutput.u16Complete == 1);
    double f64Held = stOutput.f64InputOffset;
    TEST_CHECK(stepSensorOffsetF64(&stState, DBL_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64InputOffset == f64Held && stOutput.u16Complete == 1);
    TEST_CHECK(resetSensorOffsetF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepSensorOffsetF64(&stState, 10.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64InputOffset, 10.0, 1e-13, 0.0));
    TEST_CHECK(stOutput.u32Remaining == 2);

    stConfig.u32SampleCount = 0;
    TEST_CHECK(initSensorOffsetF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorOffsetF64(&stState, -DBL_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64InputOffset == 10.0 && stOutput.u16Complete == 1);
    memcpy(&stBefore, &stState, sizeof(stState));
    stConfig.f64InitialOffset = NAN;
    TEST_CHECK(initSensorOffsetF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f64SensorOffsetConfig){DBL_MAX, 1, 0.4, 1.0};
    TEST_CHECK(initSensorOffsetF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepSensorOffsetF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(initSensorOffsetF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSensorOffsetF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorOffsetF64(NULL, 1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorOffsetF64(&stState, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSensorOffsetF64(NULL) == CONTROL_INVALID_ARGUMENT);

    f64SensorConfig stSensorConfig = {0.0, 1.0, 1, 0.1, 1.0, 0.0};
    f64SensorState  stSensor;
    f64SensorOutput stMeasurement;
    TEST_CHECK(initSensorF64(&stSensor, &stSensorConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stSensor, 10.0, &stMeasurement) == CONTROL_OK);
    double f64Previous = stMeasurement.f64FilteredValue;
    TEST_CHECK(setSensorOffsetF64(&stSensor, 25.0) == CONTROL_OK);
    TEST_CHECK(setSensorOffsetF64(&stSensor, 25.0) == CONTROL_OK);
    TEST_CHECK(stSensor.stFilter.f64Output == f64Previous);
    TEST_CHECK(stepSensorF64(&stSensor, 25.0, &stMeasurement) == CONTROL_OK);
    TEST_CHECK(stMeasurement.f64Value == 0.0);
    TEST_CHECK(checkNearF64(stMeasurement.f64FilteredValue,
                            f64Previous * exp(-6.283185307179586 * 0.1), 1e-13, 0.0));
    f64SensorState stSensorBefore;
    memcpy(&stSensorBefore, &stSensor, sizeof(stSensor));
    TEST_CHECK(setSensorOffsetF64(&stSensor, INFINITY) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(setSensorOffsetF64(NULL, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSensorBefore, &stSensor, sizeof(stSensor)) == 0);
    return EXIT_SUCCESS;
}
