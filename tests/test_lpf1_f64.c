/*!
 * @file test_lpf1_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate LPF response against an analytic step and failure preservation.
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
    f64Lpf1State stState;
    f64Lpf1State stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initLpf1F64(&stState, 100.25, 0.0001) == CONTROL_OK);
    TEST_CHECK(initLpf1F64(&stOther, 100.25, 0.001) == CONTROL_OK);
    TEST_CHECK(stOther.f64Alpha > stState.f64Alpha);
    double f64Output = 99.0;
    double f64Other = 0.0;
    for (int iIndex = 1; iIndex <= 500; ++iIndex)
    {
        TEST_CHECK(stepLpf1F64(&stState, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(stepLpf1F64(&stOther, 1.0, &f64Other) == CONTROL_OK);
        double f64Expected = 1.0 - exp(-2.0 * 3.141592653589793 * 100.25 * (double)0.0001 * iIndex);
        TEST_CHECK(checkNearF64(f64Output, (double)f64Expected, 2e-15, 2e-15));
        TEST_CHECK(f64Other >= f64Output);
    }
    f64Lpf1State stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepLpf1F64(&stState, f64Invalid[iIndex], &f64Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(initLpf1F64(&stState, f64Invalid[iIndex], 0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(initLpf1F64(&stState, 10.0, f64Invalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(initLpf1F64(&stState, 0.0, 0.001) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F64(&stState, -1.0, 0.001) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F64(&stState, 1.0, 0.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F64(&stState, 1.0, -0.1) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F64(&stState, 500.0, 0.001) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initLpf1F64(&stState, DBL_MIN, DBL_MIN) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(initLpf1F64(NULL, 1.0, 0.001) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepLpf1F64(NULL, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepLpf1F64(&stState, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetLpf1F64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetLpf1F64(&stState) == CONTROL_OK);
    TEST_CHECK(resetLpf1F64(&stState) == CONTROL_OK);
    TEST_CHECK(stState.f64Output == 0.0 && stState.f64Alpha == stBefore.f64Alpha);
    TEST_CHECK(stepLpf1F64(&stState, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, stState.f64Alpha, 0.0, 0.0));

    TEST_CHECK(initLpf1F64(&stState, 400.0, 0.001) == CONTROL_OK);
    TEST_CHECK(stepLpf1F64(&stState, -DBL_MAX, &f64Output) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f64Output = 99.0;
    TEST_CHECK(stepLpf1F64(&stState, DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 99.0 && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepLpf1F64(&stState, 0.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(isfinite(f64Output));
    return EXIT_SUCCESS;
}
