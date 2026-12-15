/*!
 * @file test_fll_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate standalone detector integration, sign, hold, bounds, and atomic failures.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64FllConfig stConfig = {50.0, 40.0, 70.0, 100.0, 0.01, 0.5};
    f64FllState  stState;
    f64FllState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initFllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f64SampleTimeSec = 0.001;
    TEST_CHECK(initFllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initFllF64(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f64Gamma = 200.0;
    f64FllOutput stOutput;
    f64FllOutput stOtherOutput;
    TEST_CHECK(stepFllF64(&stState, 10.0, 0.25, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 1);
    TEST_CHECK(checkNearF64(stOutput.f64EstimatedFrequencyHz, 49.8408450569, 1e-10, 0.0));
    TEST_CHECK(stepFllF64(&stOther, -10.0, 1.0, &stOtherOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOtherOutput.f64EstimatedFrequencyHz, 50.1591549431, 1e-10, 0.0));
    double f64Held = stOutput.f64EstimatedFrequencyHz;
    TEST_CHECK(stepFllF64(&stState, DBL_MAX, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0 && stOutput.f64EstimatedFrequencyHz == f64Held);
    for (int iIndex = 0; iIndex < 100; ++iIndex)
    {
        TEST_CHECK(stepFllF64(&stState, 100.0, 1.0, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepFllF64(&stOther, -100.0, 1.0, &stOtherOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.f64EstimatedFrequencyHz == 40.0);
    TEST_CHECK(stOtherOutput.f64EstimatedFrequencyHz == 70.0);
    TEST_CHECK(stepFllF64(&stState, -10.0, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64EstimatedFrequencyHz > 40.15);
    TEST_CHECK(stepFllF64(&stOther, 10.0, 1.0, &stOtherOutput) == CONTROL_OK);
    TEST_CHECK(stOtherOutput.f64EstimatedFrequencyHz < 69.85);
    f64FllState  stBefore;
    f64FllOutput stOutputBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepFllF64(&stState, f64Invalid[iIndex], 1.0, &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFllF64(&stState, 0.0, f64Invalid[iIndex], &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutput, &stOutputBefore, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(stepFllF64(&stState, 0.0, -1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepFllF64(&stState, DBL_MAX, 1.0, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stOutputBefore, sizeof(stOutput)) == 0);
    TEST_CHECK(stepFllF64(NULL, 0.0, 1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepFllF64(&stState, 0.0, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initFllF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initFllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetFllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    for (int iField = 0; iField < 6; ++iField)
    {
        f64FllConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f64InitialFrequencyHz = NAN;
            break;
        case 1:
            stInvalid.f64MinFrequencyHz = 51.0;
            break;
        case 2:
            stInvalid.f64MaxFrequencyHz = 500.0;
            break;
        case 3:
            stInvalid.f64Gamma = 0.0;
            break;
        case 4:
            stInvalid.f64SampleTimeSec = -1.0;
            break;
        case 5:
            stInvalid.f64MinAmplitudePu = INFINITY;
            break;
        }
        TEST_CHECK(initFllF64(&stState, &stInvalid) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    }
    f64FllConfig stOverflow = {DBL_MAX, 1.0, DBL_MAX, 1.0, DBL_MIN, 1.0};
    stOverflow.f64SampleTimeSec = DBL_MIN / 16.0;
    TEST_CHECK(initFllF64(&stState, &stOverflow) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    TEST_CHECK(resetFllF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetFllF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepFllF64(&stState, 0.0, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64EstimatedFrequencyHz == 50.0);
    TEST_CHECK(initFllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepFllF64(&stState, 10.0, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64EstimatedFrequencyHz, 49.6816901138, 1e-10, 0.0));
    stConfig.f64MinAmplitudePu = DBL_MIN;
    TEST_CHECK(initFllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepFllF64(&stState, DBL_MAX, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0);
    TEST_CHECK(stepFllF64(&stState, 0.0, DBL_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 1);
    stConfig.f64MinAmplitudePu = DBL_MAX;
    TEST_CHECK(initFllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepFllF64(&stState, DBL_MAX, DBL_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0);
    return EXIT_SUCCESS;
}
