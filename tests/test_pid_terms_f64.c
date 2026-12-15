/*!
 * @file test_pid_terms_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify independent controller terms, physical derivative gain and state rollback.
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
    f64PTermConfig stP = {-2.0};
    double         f64Output = 99.0;
    TEST_CHECK(computePTermF64(&stP, 3.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == -6.0);
    stP.f64Kp = 0.0;
    TEST_CHECK(computePTermF64(&stP, DBL_MAX, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 0.0);
    stP.f64Kp = 2.0;
    TEST_CHECK(computePTermF64(&stP, DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 0.0);
    TEST_CHECK(computePTermF64(NULL, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computePTermF64(&stP, NAN, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computePTermF64(&stP, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);

    f64ITermConfig stIConfig = {-2.0, 0.25, -1.0, 2.0};
    f64ITermState  stI;
    memset(&stI, 0xA5, sizeof(stI));
    TEST_CHECK(initITermF64(&stI, &stIConfig) == CONTROL_OK);
    TEST_CHECK(stepITermF64(&stI, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == -0.5);
    TEST_CHECK(stepITermF64(&stI, 20.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == -1.0);
    TEST_CHECK(stepITermF64(&stI, -2.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 0.0);
    stIConfig = (f64ITermConfig){1.0, 0.5, 2.0, 5.0};
    TEST_CHECK(initITermF64(&stI, &stIConfig) == CONTROL_OK);
    TEST_CHECK(stI.f64Integral == 2.0);
    TEST_CHECK(seedITermF64(&stI, 3.0) == CONTROL_OK);
    TEST_CHECK(stepITermF64(&stI, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 3.5);
    f64ITermState stIBefore;
    memcpy(&stIBefore, &stI, sizeof(stI));
    TEST_CHECK(seedITermF64(&stI, 6.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedITermF64(&stI, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF64(&stI, INFINITY, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0 && f64Output == 3.5);
    TEST_CHECK(resetITermF64(&stI) == CONTROL_OK && stI.f64Integral == 2.0);
    stIConfig = (f64ITermConfig){2.0, 1.0, -DBL_MAX, DBL_MAX};
    TEST_CHECK(initITermF64(&stI, &stIConfig) == CONTROL_OK);
    memcpy(&stIBefore, &stI, sizeof(stI));
    TEST_CHECK(stepITermF64(&stI, DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0 && f64Output == 3.5);
    stIConfig.f64IntegralMin = 1.0;
    stIConfig.f64IntegralMax = -1.0;
    TEST_CHECK(initITermF64(&stI, &stIConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0);
    TEST_CHECK(initITermF64(NULL, &stIConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initITermF64(&stI, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetITermF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedITermF64(NULL, 0.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF64(NULL, 0.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF64(&stI, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);

    f64DTermConfig stDConfig = {2.0, 0.5, 0, NAN};
    f64DTermState  stD;
    memset(&stD, 0xA5, sizeof(stD));
    TEST_CHECK(initDTermF64(&stD, &stDConfig) == CONTROL_OK);
    TEST_CHECK(stepDTermF64(&stD, 1.0, &f64Output) == CONTROL_OK && f64Output == 4.0);
    TEST_CHECK(stepDTermF64(&stD, 3.0, &f64Output) == CONTROL_OK && f64Output == 8.0);
    TEST_CHECK(stepDTermF64(&stD, 3.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    TEST_CHECK(seedDTermF64(&stD, 100.0) == CONTROL_OK);
    TEST_CHECK(stepDTermF64(&stD, 100.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    TEST_CHECK(resetDTermF64(&stD) == CONTROL_OK);
    TEST_CHECK(stepDTermF64(&stD, 1.0, &f64Output) == CONTROL_OK && f64Output == 4.0);
    TEST_CHECK(seedDTermF64(&stD, DBL_MAX) == CONTROL_OK);
    f64DTermState stDBefore;
    memcpy(&stDBefore, &stD, sizeof(stD));
    TEST_CHECK(stepDTermF64(&stD, -DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0 && f64Output == 4.0);
    TEST_CHECK(seedDTermF64(&stD, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0);
    stDConfig = (f64DTermConfig){-1.0, 1.0, 1, 0.1};
    TEST_CHECK(initDTermF64(&stD, &stDConfig) == CONTROL_OK);
    double f64Alpha = -expm1(-6.283185307179586 * 0.1);
    TEST_CHECK(stepDTermF64(&stD, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, -f64Alpha, 1e-13, 0.0));
    TEST_CHECK(stepDTermF64(&stD, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, -f64Alpha * (1.0 - f64Alpha), 1e-13, 0.0));
    TEST_CHECK(seedDTermF64(&stD, 1.0) == CONTROL_OK);
    TEST_CHECK(stepDTermF64(&stD, 1.0, &f64Output) == CONTROL_OK && f64Output == 0.0);
    TEST_CHECK(initDTermF64(&stD, &stDConfig) == CONTROL_OK);
    for (int iIndex = 0; iIndex < 200; ++iIndex)
    {
        TEST_CHECK(stepDTermF64(&stD, iIndex % 2 == 0 ? 1.0 : -1.0, &f64Output) == CONTROL_OK);
        if (iIndex >= 100)
        {
            TEST_CHECK(
                checkNearF64(fabs(f64Output), 2.0 * f64Alpha / (2.0 - f64Alpha), 1e-13, 0.0));
        }
    }
    stDConfig = (f64DTermConfig){0.0, 1.0, 0, NAN};
    TEST_CHECK(initDTermF64(&stD, &stDConfig) == CONTROL_OK);
    TEST_CHECK(seedDTermF64(&stD, DBL_MAX) == CONTROL_OK);
    TEST_CHECK(stepDTermF64(&stD, -DBL_MAX, &f64Output) == CONTROL_OK && f64Output == 0.0);
    memcpy(&stDBefore, &stD, sizeof(stD));
    stDConfig.f64SampleTimeSec = 0.0;
    TEST_CHECK(initDTermF64(&stD, &stDConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0);
    TEST_CHECK(initDTermF64(NULL, &stDConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDTermF64(&stD, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDTermF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedDTermF64(NULL, 0.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDTermF64(NULL, 0.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDTermF64(&stD, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
