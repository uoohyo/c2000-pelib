/*!
 * @file test_sensor_f64.c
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
    f64SensorConfig stConfig = {2048.0, 0.01, 0, NAN, NAN, 0.0};
    f64SensorState  stState;
    f64SensorOutput stOutput = {99.0, 98.0};
    memset(&stState, 0xA5, sizeof(stState));
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    stConfig.f64Scale = 100.0;
    const double f64Input[] = {2048.0, 2148.0, 1948.0, 2048.5};
    const double f64Expected[] = {0.0, 1.0, -1.0, 0.005};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        TEST_CHECK(stepSensorF64(&stState, f64Input[iIndex], &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stOutput.f64Value, f64Expected[iIndex], 2e-15, 2e-15));
        TEST_CHECK(stOutput.f64Value == stOutput.f64FilteredValue);
    }
    stConfig = (f64SensorConfig){2048.0, -0.01, 0, 0.0, 0.0, 0.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, 2148.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Value == -1.0);

    stConfig = (f64SensorConfig){2048.0, 0.01, 1, 100.0, 0.0001, 0.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    f64SensorState  stOther;
    f64SensorState  stReference;
    f64SensorOutput stOtherOutput;
    f64SensorOutput stReferenceOutput;
    f64SensorConfig stOtherConfig = {0.0, 1.0, 1, 20.0, 0.0001, 0.0};
    TEST_CHECK(initSensorF64(&stOther, &stOtherConfig) == CONTROL_OK);
    TEST_CHECK(initSensorF64(&stReference, &stOtherConfig) == CONTROL_OK);
    for (int iIndex = 1; iIndex <= 300; ++iIndex)
    {
        TEST_CHECK(stepSensorF64(&stState, 2148.0, &stOutput) == CONTROL_OK);
        double f64Expected = 1.0 - exp(-2.0 * 3.141592653589793 * 100.0 * (double)0.0001 * iIndex);
        TEST_CHECK(stOutput.f64Value == 1.0);
        TEST_CHECK(checkNearF64(stOutput.f64FilteredValue, (double)f64Expected, 2e-15, 2e-15));
        TEST_CHECK(stepSensorF64(&stOther, (double)iIndex, &stOtherOutput) == CONTROL_OK);
    }
    for (int iIndex = 1; iIndex <= 300; ++iIndex)
    {
        TEST_CHECK(stepSensorF64(&stReference, (double)iIndex, &stReferenceOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOtherOutput.f64FilteredValue == stReferenceOutput.f64FilteredValue);
    TEST_CHECK(resetSensorF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetSensorF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, 2148.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64FilteredValue, -expm1(-6.283185307179586 * 100.0 * 0.0001),
                            2e-15, 2e-15));

    f64SensorState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f64SensorOutput stOutputBefore = stOutput;
    const double    f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepSensorF64(&stState, f64Invalid[iIndex], &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(initSensorF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSensorF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorF64(NULL, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSensorF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSensorF64(NULL) == CONTROL_INVALID_ARGUMENT);
    const f64SensorConfig stInvalid[] = {
        {0.0, 1.0, 0, 0.0, 0.0, NAN},      {NAN, 1.0, 0, 0.0, 0.0, 0.0},
        {0.0, INFINITY, 0, 0.0, 0.0, 0.0}, {0.0, 1.0, 2, 0.0, 0.0, 0.0},
        {0.0, 1.0, 1, 0.0, 0.001, 0.0},    {0.0, 1.0, 1, 1.0, 0.0, 0.0},
        {0.0, 1.0, 1, 500.0, 0.001, 0.0}};
    for (int iIndex = 0; iIndex < 7; ++iIndex)
    {
        TEST_CHECK(initSensorF64(&stState, &stInvalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    stConfig = (f64SensorConfig){0.0, 2.0, 0, 0.0, 0.0, 0.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    TEST_CHECK(stepSensorF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);

    stConfig = (f64SensorConfig){0.0, 1.0, 1, 400.0, 0.001, 0.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, -DBL_MAX, &stOutput) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stReference, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSensorF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(stepSensorF64(&stState, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stReference, 0.0, &stReferenceOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64FilteredValue == stReferenceOutput.f64FilteredValue);
    stConfig = (f64SensorConfig){2048.0, -0.5, 0, NAN, NAN, 3.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, 2052.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Value == 1.0 && stOutput.f64FilteredValue == 1.0);
    stConfig.f64InputOffset = -DBL_MAX;
    stConfig.f64Scale = 0.0;
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, DBL_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Value == 3.0);
    stConfig = (f64SensorConfig){0.0, 1.0, 0, NAN, NAN, DBL_MAX};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSensorF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    stConfig = (f64SensorConfig){4294967294.0, 1.0, 0, NAN, NAN, 0.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, 4294967295.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Value == 1.0);
    stConfig = (f64SensorConfig){0.0, 1.0, 1, 100.0, 0.001, 2.0};
    TEST_CHECK(initSensorF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepSensorF64(&stState, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Value == 3.0);
    TEST_CHECK(checkNearF64(stOutput.f64FilteredValue,
                            -3.0 * expm1(-6.283185307179586 * 100.0 * 0.001), 2e-15, 2e-15));
    return EXIT_SUCCESS;
}
