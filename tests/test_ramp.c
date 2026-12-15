/*!
 * @file test_ramp.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify ramp rate limits, lifecycle, and failure atomicity.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "control/control_ramp.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32RampConfig stConfig = {2.0F, 1.0F, 0.1F};
    f32RampState  stState;
    f32RampState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initRampF32(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f32RiseRatePerSec = 100.0F;
    float f32Output = 99.0F;
    float f32Other = 0.0F;
    for (int iIndex = 1; iIndex <= 6; ++iIndex)
    {
        TEST_CHECK(stepRampF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(stepRampF32(&stOther, 1.0F, &f32Other) == CONTROL_OK);
        TEST_CHECK(f32Output == f32Other);
        TEST_CHECK(checkNearF32(f32Output, iIndex < 5 ? 0.2F * (float)iIndex : 1.0F, 1e-6F, 1e-5F));
    }
    TEST_CHECK(stepRampF32(&stState, -1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, 0.9F, 1e-6F, 1e-5F));
    for (int iIndex = 0; iIndex < 25; ++iIndex)
    {
        TEST_CHECK(stepRampF32(&stState, -1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output >= -1.0F);
    }
    TEST_CHECK(f32Output == -1.0F);

    f32RampState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepRampF32(&stState, f32Invalid[iIndex], &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == -1.0F);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(stepRampF32(NULL, 0.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepRampF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initRampF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initRampF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetRampF32(NULL) == CONTROL_INVALID_ARGUMENT);
    stConfig.f32SampleTimeSec = 0.0F;
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f32RampConfig){-1.0F, 1.0F, 0.1F};
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f32RampConfig){1.0F, NAN, 0.1F};
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f32RampConfig){0.0F, 0.0F, 0.1F};
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepRampF32(&stState, 1.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(stepRampF32(&stState, -1.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(resetRampF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetRampF32(&stState) == CONTROL_OK);
    TEST_CHECK(stState.f32Output == 0.0F && stState.stConfig.f32SampleTimeSec == 0.1F);

    stConfig = (f32RampConfig){FLT_MAX, 1.0F, 2.0F};
    TEST_CHECK(initRampF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f32Output = 99.0F;
    TEST_CHECK(stepRampF32(&stState, 1.0F, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 99.0F && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepRampF32(&stState, -1.0F, &f32Output) == CONTROL_OK && f32Output == -1.0F);
    return EXIT_SUCCESS;
}
