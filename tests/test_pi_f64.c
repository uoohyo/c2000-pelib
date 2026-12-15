/*!
 * @file test_pi_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify PI integration, conditional anti-windup, and state ownership.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_pid.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64PiConfig stConfig = {2.0, 3.0, 0.1, -10.0, 10.0};
    f64PiState  stState;
    f64PiState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initPiF64(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f64Ki = 99.0;
    double f64Output = 99.0;
    double f64Other = 0.0;
    TEST_CHECK(stepPiF64(&stState, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, 2.3, 1e-13, 1e-13));
    TEST_CHECK(stepPiF64(&stState, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, 2.6, 1e-13, 1e-13));
    TEST_CHECK(resetPiF64(&stState) == CONTROL_OK);
    for (int iIndex = 0; iIndex < 1000; ++iIndex)
    {
        TEST_CHECK(stepPiF64(&stState, 100.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output == 10.0 && stState.f64Integral == 0.0);
        TEST_CHECK(stepPiF64(&stOther, -100.0, &f64Other) == CONTROL_OK);
        TEST_CHECK(f64Other == -10.0 && stOther.f64Integral == 0.0);
    }
    TEST_CHECK(stepPiF64(&stState, -1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, -2.3, 1e-13, 1e-13));
    f64PiState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(stepPiF64(&stState, f64Invalid[iIndex], &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(checkNearF64(f64Output, -2.3, 1e-13, 1e-13));
    }
    TEST_CHECK(stepPiF64(NULL, 0.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPiF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPiF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPiF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPiF64(NULL) == CONTROL_INVALID_ARGUMENT);
    stConfig.f64OutputMin = 1.0;
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    stConfig = (f64PiConfig){-1.0, 1.0, 0.1, -1.0, 1.0};
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f64PiConfig){1.0, NAN, 0.1, -1.0, 1.0};
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig = (f64PiConfig){2.0, 0.0, 0.1, -10.0, 10.0};
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(stepPiF64(&stState, 1.0, &f64Output) == CONTROL_OK && f64Output == 2.0);
    TEST_CHECK(resetPiF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetPiF64(&stState) == CONTROL_OK && stState.f64Integral == 0.0);
    TEST_CHECK(stState.stConfig.f64Kp == 2.0);

    stConfig = (f64PiConfig){DBL_MAX, 1.0, 0.1, -10.0, 10.0};
    TEST_CHECK(initPiF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    f64Output = 99.0;
    TEST_CHECK(stepPiF64(&stState, 2.0, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 99.0 && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(stepPiF64(&stState, 0.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    return EXIT_SUCCESS;
}
