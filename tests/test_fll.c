/*!
 * @file test_fll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate standalone detector integration, sign, hold, bounds, and atomic failures.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "control/control_filter.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32FllConfig stConfig = {50.0F, 40.0F, 70.0F, 100.0F, 0.01F, 0.5F};
    f32FllState  stState;
    f32FllState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initFllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f32SampleTimeSec = 0.001F;
    TEST_CHECK(initFllF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initFllF32(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f32Gamma = 200.0F;
    f32FllOutput stOutput;
    f32FllOutput stOtherOutput;
    TEST_CHECK(stepFllF32(&stState, 10.0F, 0.25F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 1);
    TEST_CHECK(checkNearF32(stOutput.f32EstimatedFrequencyHz, 49.8408450569F, 1e-5F, 0.0F));
    TEST_CHECK(stepFllF32(&stOther, -10.0F, 1.0F, &stOtherOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOtherOutput.f32EstimatedFrequencyHz, 50.1591549431F, 1e-5F, 0.0F));
    float f32Held = stOutput.f32EstimatedFrequencyHz;
    TEST_CHECK(stepFllF32(&stState, FLT_MAX, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0 && stOutput.f32EstimatedFrequencyHz == f32Held);
    for (int iIndex = 0; iIndex < 100; ++iIndex)
    {
        TEST_CHECK(stepFllF32(&stState, 100.0F, 1.0F, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepFllF32(&stOther, -100.0F, 1.0F, &stOtherOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.f32EstimatedFrequencyHz == 40.0F);
    TEST_CHECK(stOtherOutput.f32EstimatedFrequencyHz == 70.0F);
    TEST_CHECK(stepFllF32(&stState, -10.0F, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32EstimatedFrequencyHz > 40.15F);
    TEST_CHECK(stepFllF32(&stOther, 10.0F, 1.0F, &stOtherOutput) == CONTROL_OK);
    TEST_CHECK(stOtherOutput.f32EstimatedFrequencyHz < 69.85F);
    f32FllState  stBefore;
    f32FllOutput stOutputBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepFllF32(&stState, f32Invalid[iIndex], 1.0F, &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFllF32(&stState, 0.0F, f32Invalid[iIndex], &stOutput) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutput, &stOutputBefore, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(stepFllF32(&stState, 0.0F, -1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepFllF32(&stState, FLT_MAX, 1.0F, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stOutputBefore, sizeof(stOutput)) == 0);
    TEST_CHECK(stepFllF32(NULL, 0.0F, 1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepFllF32(&stState, 0.0F, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initFllF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initFllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetFllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    for (int iField = 0; iField < 6; ++iField)
    {
        f32FllConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f32InitialFrequencyHz = NAN;
            break;
        case 1:
            stInvalid.f32MinFrequencyHz = 51.0F;
            break;
        case 2:
            stInvalid.f32MaxFrequencyHz = 500.0F;
            break;
        case 3:
            stInvalid.f32Gamma = 0.0F;
            break;
        case 4:
            stInvalid.f32SampleTimeSec = -1.0F;
            break;
        case 5:
            stInvalid.f32MinAmplitudePu = INFINITY;
            break;
        }
        TEST_CHECK(initFllF32(&stState, &stInvalid) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    }
    f32FllConfig stOverflow = {FLT_MAX, 1.0F, FLT_MAX, 1.0F, FLT_MIN, 1.0F};
    stOverflow.f32SampleTimeSec = FLT_MIN / 16.0F;
    TEST_CHECK(initFllF32(&stState, &stOverflow) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stBefore, sizeof(stState)) == 0);
    TEST_CHECK(resetFllF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetFllF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepFllF32(&stState, 0.0F, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32EstimatedFrequencyHz == 50.0F);
    TEST_CHECK(initFllF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepFllF32(&stState, 10.0F, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32EstimatedFrequencyHz, 49.6816901138F, 1e-5F, 0.0F));
    return EXIT_SUCCESS;
}
