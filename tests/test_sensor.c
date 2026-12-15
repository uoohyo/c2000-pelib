/*!
 * @file test_sensor.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify sensor units, filtering, independent channels, and atomic errors.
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
    f32SensorConfig stConfig = {2048.0F, 0.01F, 0, NAN, NAN, 0.0F};
    f32SensorState  stState;
    f32SensorOutput stOutput = {99.0F, 98.0F};
    memset(&stState, 0xA5, sizeof(stState));
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    stConfig.f32Scale = 100.0F;
    const float f32Input[] = {2048.0F, 2148.0F, 1948.0F, 2048.5F};
    const float f32Expected[] = {0.0F, 1.0F, -1.0F, 0.005F};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        TEST_CHECK(stepSensorF32(&stState, f32Input[iIndex], &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stOutput.f32Value, f32Expected[iIndex], 1e-6F, 1e-5F));
        TEST_CHECK(stOutput.f32Value == stOutput.f32FilteredValue);
    }
    stConfig = (f32SensorConfig){2048.0F, -0.01F, 0, 0.0F, 0.0F, 0.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, 2148.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Value == -1.0F);

    stConfig = (f32SensorConfig){2048.0F, 0.01F, 1, 100.0F, 0.0001F, 0.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    f32SensorState  stOther;
    f32SensorState  stReference;
    f32SensorOutput stOtherOutput;
    f32SensorOutput stReferenceOutput;
    f32SensorConfig stOtherConfig = {0.0F, 1.0F, 1, 20.0F, 0.0001F, 0.0F};
    TEST_CHECK(initSensorF32(&stOther, &stOtherConfig) == CONTROL_OK);
    TEST_CHECK(initSensorF32(&stReference, &stOtherConfig) == CONTROL_OK);
    for (int iIndex = 1; iIndex <= 300; ++iIndex)
    {
        TEST_CHECK(stepSensorF32(&stState, 2148.0F, &stOutput) == CONTROL_OK);
        double f64Expected = 1.0 - exp(-2.0 * 3.141592653589793 * 100.0 * (double)0.0001F * iIndex);
        TEST_CHECK(stOutput.f32Value == 1.0F);
        TEST_CHECK(checkNearF32(stOutput.f32FilteredValue, (float)f64Expected, 1e-6F, 1e-5F));
        TEST_CHECK(stepSensorF32(&stOther, (float)iIndex, &stOtherOutput) == CONTROL_OK);
    }
    for (int iIndex = 1; iIndex <= 300; ++iIndex)
    {
        TEST_CHECK(stepSensorF32(&stReference, (float)iIndex, &stReferenceOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOtherOutput.f32FilteredValue == stReferenceOutput.f32FilteredValue);
    TEST_CHECK(resetSensorF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetSensorF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, 2148.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32FilteredValue, -expm1f(-6.283185307F * 100.0F * 0.0001F),
                            1e-6F, 1e-5F));

    f32SensorState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f32SensorOutput stOutputBefore = stOutput;
    const float     f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepSensorF32(&stState, f32Invalid[iIndex], &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(initSensorF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSensorF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorF32(NULL, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSensorF32(NULL) == CONTROL_INVALID_ARGUMENT);
    const f32SensorConfig stInvalid[] = {
        {0.0F, 1.0F, 0, 0.0F, 0.0F, NAN},      {NAN, 1.0F, 0, 0.0F, 0.0F, 0.0F},
        {0.0F, INFINITY, 0, 0.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 2, 0.0F, 0.0F, 0.0F},
        {0.0F, 1.0F, 1, 0.0F, 0.001F, 0.0F},   {0.0F, 1.0F, 1, 1.0F, 0.0F, 0.0F},
        {0.0F, 1.0F, 1, 500.0F, 0.001F, 0.0F}};
    for (int iIndex = 0; iIndex < 7; ++iIndex)
    {
        TEST_CHECK(initSensorF32(&stState, &stInvalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    stConfig = (f32SensorConfig){0.0F, 2.0F, 0, 0.0F, 0.0F, 0.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    TEST_CHECK(stepSensorF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);

    stConfig = (f32SensorConfig){0.0F, 1.0F, 1, 400.0F, 0.001F, 0.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, -FLT_MAX, &stOutput) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stReference, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSensorF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(stepSensorF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stReference, 0.0F, &stReferenceOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32FilteredValue == stReferenceOutput.f32FilteredValue);
    stConfig = (f32SensorConfig){2048.0F, -0.5F, 0, NAN, NAN, 3.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, 2052.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Value == 1.0F && stOutput.f32FilteredValue == 1.0F);
    stConfig.f32InputOffset = -FLT_MAX;
    stConfig.f32Scale = 0.0F;
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, FLT_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Value == 3.0F);
    stConfig = (f32SensorConfig){0.0F, 1.0F, 0, NAN, NAN, FLT_MAX};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSensorF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    stConfig = (f32SensorConfig){0.0F, 1.0F, 1, 100.0F, 0.001F, 2.0F};
    TEST_CHECK(initSensorF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF32(&stState, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Value == 3.0F);
    TEST_CHECK(checkNearF32(stOutput.f32FilteredValue,
                            -3.0F * expm1f(-6.283185307179586F * 100.0F * 0.001F), 1e-6F, 1e-6F));
    return EXIT_SUCCESS;
}
