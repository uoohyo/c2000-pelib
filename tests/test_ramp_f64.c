/*!
 * @file test_ramp_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify ramp rate limits, lifecycle, and failure atomicity.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_ramp.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64RampConfig stConfig = {2.0, 1.0, 0.1};
    f64RampState  stState;
    f64RampState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initRampF64(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f64RiseRatePerSec = 100.0;
    double f64Output = 99.0;
    double f64Other = 0.0;
    for (int iIndex = 1; iIndex <= 6; ++iIndex)
    {
        TEST_CHECK(stepRampF64(&stState, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(stepRampF64(&stOther, 1.0, &f64Other) == CONTROL_OK);
        TEST_CHECK(f64Output == f64Other);
        TEST_CHECK(checkNearF64(f64Output, iIndex < 5 ? 0.2 * (double)iIndex : 1.0, 1e-13, 1e-13));
    }
    TEST_CHECK(stepRampF64(&stState, -1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, 0.9, 1e-13, 1e-13));
    for (int iIndex = 0; iIndex < 25; ++iIndex)
    {
        TEST_CHECK(stepRampF64(&stState, -1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output >= -1.0);
    }
    TEST_CHECK(f64Output == -1.0);

    f64RampState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepRampF64(&stState, f64Invalid[iIndex], &f64Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == -1.0);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(stepRampF64(NULL, 0.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepRampF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initRampF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initRampF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetRampF64(NULL) == CONTROL_INVALID_ARGUMENT);
    stConfig.f64SampleTimeSec = 0.0;
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f64RampConfig){-1.0, 1.0, 0.1};
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f64RampConfig){1.0, NAN, 0.1};
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f64RampConfig){0.0, 0.0, 0.1};
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepRampF64(&stState, 1.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    TEST_CHECK(stepRampF64(&stState, -1.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    TEST_CHECK(resetRampF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetRampF64(&stState) == CONTROL_OK);
    TEST_CHECK(stState.f64Output == 0.0 && stState.stConfig.f64SampleTimeSec == 0.1);

    stConfig = (f64RampConfig){DBL_MAX, 1.0, 2.0};
    TEST_CHECK(initRampF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f64Output = 99.0;
    TEST_CHECK(stepRampF64(&stState, 1.0, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 99.0 && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepRampF64(&stState, -1.0, &f64Output) == CONTROL_OK && f64Output == -1.0);
    return EXIT_SUCCESS;
}
