/*!
 * @file test_pid_terms.c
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
    f32PTermConfig stP = {-2.0F};
    float          f32Output = 99.0F;
    TEST_CHECK(computePTermF32(&stP, 3.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == -6.0F);
    stP.f32Kp = 0.0F;
    TEST_CHECK(computePTermF32(&stP, FLT_MAX, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 0.0F);
    stP.f32Kp = 2.0F;
    TEST_CHECK(computePTermF32(&stP, FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 0.0F);
    TEST_CHECK(computePTermF32(NULL, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computePTermF32(&stP, NAN, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computePTermF32(&stP, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);

    f32ITermConfig stIConfig = {-2.0F, 0.25F, -1.0F, 2.0F};
    f32ITermState  stI;
    memset(&stI, 0xA5, sizeof(stI));
    TEST_CHECK(initITermF32(&stI, &stIConfig) == CONTROL_OK);
    TEST_CHECK(stepITermF32(&stI, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == -0.5F);
    TEST_CHECK(stepITermF32(&stI, 20.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == -1.0F);
    TEST_CHECK(stepITermF32(&stI, -2.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 0.0F);
    stIConfig = (f32ITermConfig){1.0F, 0.5F, 2.0F, 5.0F};
    TEST_CHECK(initITermF32(&stI, &stIConfig) == CONTROL_OK);
    TEST_CHECK(stI.f32Integral == 2.0F);
    TEST_CHECK(seedITermF32(&stI, 3.0F) == CONTROL_OK);
    TEST_CHECK(stepITermF32(&stI, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 3.5F);
    f32ITermState stIBefore;
    memcpy(&stIBefore, &stI, sizeof(stI));
    TEST_CHECK(seedITermF32(&stI, 6.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedITermF32(&stI, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF32(&stI, INFINITY, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0 && f32Output == 3.5F);
    TEST_CHECK(resetITermF32(&stI) == CONTROL_OK && stI.f32Integral == 2.0F);
    stIConfig = (f32ITermConfig){2.0F, 1.0F, -FLT_MAX, FLT_MAX};
    TEST_CHECK(initITermF32(&stI, &stIConfig) == CONTROL_OK);
    memcpy(&stIBefore, &stI, sizeof(stI));
    TEST_CHECK(stepITermF32(&stI, FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0 && f32Output == 3.5F);
    stIConfig.f32IntegralMin = 1.0F;
    stIConfig.f32IntegralMax = -1.0F;
    TEST_CHECK(initITermF32(&stI, &stIConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stI, &stIBefore, sizeof(stI)) == 0);
    TEST_CHECK(initITermF32(NULL, &stIConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initITermF32(&stI, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetITermF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedITermF32(NULL, 0.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF32(NULL, 0.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepITermF32(&stI, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);

    f32DTermConfig stDConfig = {2.0F, 0.5F, 0, NAN};
    f32DTermState  stD;
    memset(&stD, 0xA5, sizeof(stD));
    TEST_CHECK(initDTermF32(&stD, &stDConfig) == CONTROL_OK);
    TEST_CHECK(stepDTermF32(&stD, 1.0F, &f32Output) == CONTROL_OK && f32Output == 4.0F);
    TEST_CHECK(stepDTermF32(&stD, 3.0F, &f32Output) == CONTROL_OK && f32Output == 8.0F);
    TEST_CHECK(stepDTermF32(&stD, 3.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(seedDTermF32(&stD, 100.0F) == CONTROL_OK);
    TEST_CHECK(stepDTermF32(&stD, 100.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(resetDTermF32(&stD) == CONTROL_OK);
    TEST_CHECK(stepDTermF32(&stD, 1.0F, &f32Output) == CONTROL_OK && f32Output == 4.0F);
    TEST_CHECK(seedDTermF32(&stD, FLT_MAX) == CONTROL_OK);
    f32DTermState stDBefore;
    memcpy(&stDBefore, &stD, sizeof(stD));
    TEST_CHECK(stepDTermF32(&stD, -FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0 && f32Output == 4.0F);
    TEST_CHECK(seedDTermF32(&stD, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0);
    stDConfig = (f32DTermConfig){-1.0F, 1.0F, 1, 0.1F};
    TEST_CHECK(initDTermF32(&stD, &stDConfig) == CONTROL_OK);
    float f32Alpha = -expm1f(-6.283185307179586F * 0.1F);
    TEST_CHECK(stepDTermF32(&stD, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, -f32Alpha, 1e-6F, 0.0F));
    TEST_CHECK(stepDTermF32(&stD, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, -f32Alpha * (1.0F - f32Alpha), 1e-6F, 0.0F));
    TEST_CHECK(seedDTermF32(&stD, 1.0F) == CONTROL_OK);
    TEST_CHECK(stepDTermF32(&stD, 1.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(initDTermF32(&stD, &stDConfig) == CONTROL_OK);
    for (int iIndex = 0; iIndex < 200; ++iIndex)
    {
        TEST_CHECK(stepDTermF32(&stD, iIndex % 2 == 0 ? 1.0F : -1.0F, &f32Output) == CONTROL_OK);
        if (iIndex >= 100)
        {
            TEST_CHECK(
                checkNearF32(fabsf(f32Output), 2.0F * f32Alpha / (2.0F - f32Alpha), 1e-6F, 0.0F));
        }
    }
    stDConfig = (f32DTermConfig){0.0F, 1.0F, 0, NAN};
    TEST_CHECK(initDTermF32(&stD, &stDConfig) == CONTROL_OK);
    TEST_CHECK(seedDTermF32(&stD, FLT_MAX) == CONTROL_OK);
    TEST_CHECK(stepDTermF32(&stD, -FLT_MAX, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    memcpy(&stDBefore, &stD, sizeof(stD));
    stDConfig.f32SampleTimeSec = 0.0F;
    TEST_CHECK(initDTermF32(&stD, &stDConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stD, &stDBefore, sizeof(stD)) == 0);
    TEST_CHECK(initDTermF32(NULL, &stDConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDTermF32(&stD, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDTermF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedDTermF32(NULL, 0.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDTermF32(NULL, 0.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDTermF32(&stD, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
