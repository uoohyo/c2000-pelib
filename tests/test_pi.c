/*!
 * @file test_pi.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify PI integration, conditional anti-windup, and state ownership.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "control/control_pi.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32PiConfig stConfig = {2.0F, 3.0F, 0.1F, -10.0F, 10.0F};
    f32PiState  stState;
    f32PiState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initPiF32(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f32Ki = 99.0F;
    float f32Output = 99.0F;
    float f32Other = 0.0F;
    TEST_CHECK(stepPiF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, 2.3F, 1e-6F, 1e-5F));
    TEST_CHECK(stepPiF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, 2.6F, 1e-6F, 1e-5F));
    TEST_CHECK(resetPiF32(&stState) == CONTROL_OK);
    for (int iIndex = 0; iIndex < 1000; ++iIndex)
    {
        TEST_CHECK(stepPiF32(&stState, 100.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output == 10.0F && stState.f32Integral == 0.0F);
        TEST_CHECK(stepPiF32(&stOther, -100.0F, &f32Other) == CONTROL_OK);
        TEST_CHECK(f32Other == -10.0F && stOther.f32Integral == 0.0F);
    }
    TEST_CHECK(stepPiF32(&stState, -1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, -2.3F, 1e-6F, 1e-5F));
    f32PiState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepPiF32(&stState, f32Invalid[iIndex], &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(checkNearF32(f32Output, -2.3F, 1e-6F, 1e-5F));
    }
    TEST_CHECK(stepPiF32(NULL, 0.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPiF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPiF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPiF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPiF32(NULL) == CONTROL_INVALID_ARGUMENT);
    stConfig.f32OutputMin = 1.0F;
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f32PiConfig){-1.0F, 1.0F, 0.1F, -1.0F, 1.0F};
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f32PiConfig){1.0F, NAN, 0.1F, -1.0F, 1.0F};
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f32PiConfig){2.0F, 0.0F, 0.1F, -10.0F, 10.0F};
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepPiF32(&stState, 1.0F, &f32Output) == CONTROL_OK && f32Output == 2.0F);
    TEST_CHECK(resetPiF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetPiF32(&stState) == CONTROL_OK && stState.f32Integral == 0.0F);
    TEST_CHECK(stState.stConfig.f32Kp == 2.0F);

    stConfig = (f32PiConfig){FLT_MAX, 1.0F, 0.1F, -10.0F, 10.0F};
    TEST_CHECK(initPiF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f32Output = 99.0F;
    TEST_CHECK(stepPiF32(&stState, 2.0F, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 99.0F && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepPiF32(&stState, 0.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    return EXIT_SUCCESS;
}
