/*!
 * @file test_lpf1.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate LPF response against an analytic step and failure preservation.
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
    f32Lpf1State stState;
    f32Lpf1State stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initLpf1F32(&stState, 100.25F, 0.0001F) == CONTROL_OK);
    TEST_CHECK(initLpf1F32(&stOther, 100.25F, 0.001F) == CONTROL_OK);
    TEST_CHECK(stOther.f32Alpha > stState.f32Alpha);
    float f32Output = 99.0F;
    float f32Other = 0.0F;
    for (int iIndex = 1; iIndex <= 500; ++iIndex)
    {
        TEST_CHECK(stepLpf1F32(&stState, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(stepLpf1F32(&stOther, 1.0F, &f32Other) == CONTROL_OK);
        double f64Expected =
            1.0 - exp(-2.0 * 3.141592653589793 * 100.25 * (double)0.0001F * iIndex);
        TEST_CHECK(checkNearF32(f32Output, (float)f64Expected, 1e-6F, 1e-5F));
        TEST_CHECK(f32Other >= f32Output);
    }
    f32Lpf1State stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepLpf1F32(&stState, f32Invalid[iIndex], &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(initLpf1F32(&stState, f32Invalid[iIndex], 0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(initLpf1F32(&stState, 10.0F, f32Invalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(initLpf1F32(&stState, 0.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F32(&stState, -1.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F32(&stState, 1.0F, 0.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F32(&stState, 1.0F, -0.1F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F32(&stState, 500.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F32(&stState, FLT_MIN, FLT_MIN) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(initLpf1F32(NULL, 1.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepLpf1F32(NULL, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepLpf1F32(&stState, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetLpf1F32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetLpf1F32(&stState) == CONTROL_OK);
    TEST_CHECK(resetLpf1F32(&stState) == CONTROL_OK);
    TEST_CHECK(stState.f32Output == 0.0F && stState.f32Alpha == stBefore.f32Alpha);
    TEST_CHECK(stepLpf1F32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, stState.f32Alpha, 0.0F, 0.0F));

    TEST_CHECK(initLpf1F32(&stState, 400.0F, 0.001F) == CONTROL_OK);
    TEST_CHECK(stepLpf1F32(&stState, -FLT_MAX, &f32Output) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f32Output = 99.0F;
    TEST_CHECK(stepLpf1F32(&stState, FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 99.0F && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepLpf1F32(&stState, 0.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(isfinite(f32Output));
    return EXIT_SUCCESS;
}
