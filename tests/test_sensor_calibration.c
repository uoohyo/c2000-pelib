/*!
 * @file test_sensor_calibration.c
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
    f32SensorOffsetConfig stConfig = {10.0F, 3, 0.25F, 1.0F};
    f32SensorOffsetState  stState;
    memset(&stState, 0xA5, sizeof(stState));
    TEST_CHECK(initSensorOffsetF32(&stState, &stConfig) == CONTROL_OK);
    f32SensorOffsetOutput stOutput = {99.0F, 99, 99};
    TEST_CHECK(stepSensorOffsetF32(&stState, 20.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32InputOffset, 15.0F, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.u32Remaining == 2 && stOutput.u16Complete == 0);
    f32SensorOffsetState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f32SensorOffsetOutput stOutputBefore;
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepSensorOffsetF32(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(stepSensorOffsetF32(&stState, 20.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32InputOffset, 20.0F, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.u32Remaining == 1 && stOutput.u16Complete == 0);
    TEST_CHECK(stepSensorOffsetF32(&stState, 30.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32InputOffset, 25.0F, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.u32Remaining == 0 && stOutput.u16Complete == 1);
    float f32Held = stOutput.f32InputOffset;
    TEST_CHECK(stepSensorOffsetF32(&stState, FLT_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32InputOffset == f32Held && stOutput.u16Complete == 1);
    TEST_CHECK(resetSensorOffsetF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepSensorOffsetF32(&stState, 10.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32InputOffset, 10.0F, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.u32Remaining == 2);

    stConfig.u32SampleCount = 0;
    TEST_CHECK(initSensorOffsetF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorOffsetF32(&stState, -FLT_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32InputOffset == 10.0F && stOutput.u16Complete == 1);
    memcpy(&stBefore, &stState, sizeof(stState));
    stConfig.f32InitialOffset = NAN;
    TEST_CHECK(initSensorOffsetF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f32SensorOffsetConfig){FLT_MAX, 1, 0.4F, 1.0F};
    TEST_CHECK(initSensorOffsetF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepSensorOffsetF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(initSensorOffsetF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSensorOffsetF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorOffsetF32(NULL, 1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorOffsetF32(&stState, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSensorOffsetF32(NULL) == CONTROL_INVALID_ARGUMENT);

    f32SensorConfig stSensorConfig = {0.0F, 1.0F, 1, 0.1F, 1.0F, 0.0F};
    f32SensorState  stSensor;
    f32SensorOutput stMeasurement;
    TEST_CHECK(initSensorF32(&stSensor, &stSensorConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stSensor, 10.0F, &stMeasurement) == CONTROL_OK);
    float f32Previous = stMeasurement.f32FilteredValue;
    TEST_CHECK(setSensorOffsetF32(&stSensor, 25.0F) == CONTROL_OK);
    TEST_CHECK(setSensorOffsetF32(&stSensor, 25.0F) == CONTROL_OK);
    TEST_CHECK(stSensor.stFilter.f32Output == f32Previous);
    TEST_CHECK(stepSensorF32(&stSensor, 25.0F, &stMeasurement) == CONTROL_OK);
    TEST_CHECK(stMeasurement.f32Value == 0.0F);
    TEST_CHECK(checkNearF32(stMeasurement.f32FilteredValue,
                            f32Previous * expf(-6.283185307179586F * 0.1F), 1e-6F, 0.0F));
    f32SensorState stSensorBefore;
    memcpy(&stSensorBefore, &stSensor, sizeof(stSensor));
    TEST_CHECK(setSensorOffsetF32(&stSensor, INFINITY) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(setSensorOffsetF32(NULL, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSensorBefore, &stSensor, sizeof(stSensor)) == 0);
    return EXIT_SUCCESS;
}
