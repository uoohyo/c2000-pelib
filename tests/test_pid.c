/*!
 * @file test_pid.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify full controller composition, saturation policies and transactional state.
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
    f32CtrlOutputConfig stBounds = {0, NAN, NAN};
    f32PTermConfig      stP = {2.0F};
    f32ITermConfig      stI = {1.0F, 0.5F, -10.0F, 10.0F};
    f32DTermConfig      stD = {0.25F, 0.5F, 0, NAN};
    f32PCtrlConfig      stPConfig = {stP, stBounds};
    f32PiCtrlConfig     stPiConfig = {stP, stI, stBounds, CONTROL_INTEGRAL_CLAMP};
    f32PdCtrlConfig     stPdConfig = {stP, stD, stBounds};
    f32PidCtrlConfig    stPidConfig = {stP, stI, stD, stBounds, CONTROL_INTEGRAL_CLAMP};
    f32PCtrlState       stPCtrl;
    f32PiCtrlState      stPiCtrl;
    f32PdCtrlState      stPdCtrl;
    f32PidCtrlState     stPidCtrl;
    memset(&stPidCtrl, 0xA5, sizeof(stPidCtrl));
    TEST_CHECK(initPCtrlF32(&stPCtrl, &stPConfig) == CONTROL_OK);
    TEST_CHECK(initPiCtrlF32(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(initPdCtrlF32(&stPdCtrl, &stPdConfig) == CONTROL_OK);
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    float f32Output;
    TEST_CHECK(stepPCtrlF32(&stPCtrl, 3.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 13.0F);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, 3.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 16.0F);
    TEST_CHECK(stepPdCtrlF32(&stPdCtrl, 3.0F, 4.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 17.0F);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 3.0F, 4.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 20.0F);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 2.0F, 3.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 13.0F);
    TEST_CHECK(resetPCtrlF32(&stPCtrl) == CONTROL_OK);
    TEST_CHECK(resetPiCtrlF32(&stPiCtrl) == CONTROL_OK);
    TEST_CHECK(resetPdCtrlF32(&stPdCtrl) == CONTROL_OK);
    TEST_CHECK(resetPidCtrlF32(&stPidCtrl) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 3.0F, 4.0F, 2.0F, 1.0F, &f32Output) == CONTROL_OK &&
               f32Output == 20.0F);
    TEST_CHECK(seedPiCtrlF32(&stPiCtrl, 2.0F) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, 0.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 2.0F);
    TEST_CHECK(seedPdCtrlF32(&stPdCtrl, 4.0F) == CONTROL_OK);
    TEST_CHECK(stepPdCtrlF32(&stPdCtrl, 0.0F, 4.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 0.0F);
    TEST_CHECK(seedPidCtrlF32(&stPidCtrl, 2.0F, 4.0F) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 0.0F, 4.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 2.0F);
    f32PidCtrlState stBefore;
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    TEST_CHECK(seedPidCtrlF32(&stPidCtrl, 3.0F, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedPidCtrlF32(&stPidCtrl, 11.0F, 4.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 1.0F, 1.0F, NAN, 0.0F, &f32Output) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 1.0F, 1.0F, 1.0F, INFINITY, &f32Output) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f32Output == 2.0F);

    stPiConfig.stP.f32Kp = 0.0F;
    stPiConfig.stI.f32SampleTimeSec = 1.0F;
    stPiConfig.stOutput = (f32CtrlOutputConfig){1, -1.0F, 1.0F};
    for (int iPolicy = 0; iPolicy < 2; ++iPolicy)
    {
        for (int iSign = 0; iSign < 2; ++iSign)
        {
            stPiConfig.eIntegralPolicy =
                iPolicy == 0 ? CONTROL_INTEGRAL_CLAMP : CONTROL_INTEGRAL_CONDITIONAL;
            stPiConfig.stI.f32Ki = iSign == 0 ? 1.0F : -1.0F;
            TEST_CHECK(initPiCtrlF32(&stPiCtrl, &stPiConfig) == CONTROL_OK);
            TEST_CHECK(stepPiCtrlF32(&stPiCtrl, 2.0F, -1.0F, 0.0F, &f32Output) == CONTROL_OK);
            TEST_CHECK(f32Output == (iPolicy == 0 ? (iSign == 0 ? -1.0F : 1.0F) : 0.0F));
            TEST_CHECK(stPiCtrl.stI.f32Integral ==
                       (iPolicy == 0 ? 2.0F * stPiConfig.stI.f32Ki : 0.0F));
        }
    }
    stPiConfig.stI.f32Ki = 1.0F;
    TEST_CHECK(initPiCtrlF32(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(seedPiCtrlF32(&stPiCtrl, 2.0F) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, -0.5F, -1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == -1.0F);
    TEST_CHECK(stPiCtrl.stI.f32Integral == 1.5F);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, -0.75F, -1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == -0.75F);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, 1.0F, 0.0F, 0.25F, &f32Output) == CONTROL_OK &&
               f32Output == 0.25F);
    TEST_CHECK(stPiCtrl.stI.f32Integral == 1.75F);
    stPiConfig.stI.f32IntegralMin = 2.0F;
    stPiConfig.stI.f32IntegralMax = 5.0F;
    stPiConfig.stOutput = (f32CtrlOutputConfig){1, 2.0F, 5.0F};
    TEST_CHECK(initPiCtrlF32(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF32(&stPiCtrl, -2.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 2.0F);

    stPidConfig.stD.f32Kd = FLT_MAX;
    stPidConfig.stD.f32SampleTimeSec = 1.0F;
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    f32Output = 99.0F;
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 1.0F, 2.0F, 1.0F, 0.0F, &f32Output) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f32Output == 99.0F);
    stPidConfig.stD.f32Kd = 0.0F;
    stPidConfig.stP.f32Kp = FLT_MAX;
    stPidConfig.stI.f32Ki = 0.0F;
    stPidConfig.stI.f32IntegralMax = FLT_MAX;
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    TEST_CHECK(seedPidCtrlF32(&stPidCtrl, FLT_MAX, 0.0F) == CONTROL_OK);
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 1.0F, 0.0F, 1.0F, 0.0F, &f32Output) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f32Output == 99.0F);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 1.0F, 0.0F, 0.0F, 0.25F, &f32Output) == CONTROL_OK &&
               f32Output == 0.25F);
    stPidConfig.eIntegralPolicy = (CONTROL_INTEGRAL_POLICY)99;
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, &stPidConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPidCtrlF32(NULL, &stPidConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF32(NULL, 0.0F, 0.0F, 1.0F, 0.0F, &f32Output) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 0.0F, 0.0F, 1.0F, 0.0F, NULL) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPidCtrlF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedPidCtrlF32(NULL, 0.0F, 0.0F) == CONTROL_INVALID_ARGUMENT);
    stPConfig.stOutput = (f32CtrlOutputConfig){1, 2.0F, 5.0F};
    TEST_CHECK(initPCtrlF32(&stPCtrl, &stPConfig) == CONTROL_OK);
    TEST_CHECK(stepPCtrlF32(&stPCtrl, -1.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 2.0F);
    TEST_CHECK(stepPCtrlF32(&stPCtrl, 10.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 5.0F);
    stPdConfig.stOutput = (f32CtrlOutputConfig){1, -1.0F, 1.0F};
    TEST_CHECK(initPdCtrlF32(&stPdCtrl, &stPdConfig) == CONTROL_OK);
    TEST_CHECK(stepPdCtrlF32(&stPdCtrl, 0.0F, 10.0F, -1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == -1.0F);
    stPidConfig = (f32PidCtrlConfig){{0.0F},
                                     {1.0F, 1.0F, -10.0F, 10.0F},
                                     {0.0F, 1.0F, 0, NAN},
                                     {1, -1.0F, 1.0F},
                                     CONTROL_INTEGRAL_CONDITIONAL};
    TEST_CHECK(initPidCtrlF32(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF32(&stPidCtrl, 2.0F, 0.0F, -1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 0.0F);
    TEST_CHECK(stPidCtrl.stI.f32Integral == 0.0F);
    stPConfig.stOutput.u16LimitEnabled = 2;
    TEST_CHECK(initPCtrlF32(&stPCtrl, &stPConfig) == CONTROL_INVALID_ARGUMENT);
    stPdConfig.stOutput.f32OutputMin = 2.0F;
    TEST_CHECK(initPdCtrlF32(&stPdCtrl, &stPdConfig) == CONTROL_INVALID_ARGUMENT);
    f32PiCtrlConfig stLimitsConfig = {
        {2.0F}, {1.0F, 0.001F, -10.0F, 10.0F}, {0, NAN, NAN}, CONTROL_INTEGRAL_CONDITIONAL};
    f32PiCtrlState stLimits;
    TEST_CHECK(initPiCtrlF32(&stLimits, &stLimitsConfig) == CONTROL_OK);
    TEST_CHECK(seedPiCtrlF32(&stLimits, 5.0F) == CONTROL_OK);
    f32CtrlOutputConfig stNewOutput = {1, -1.0F, 1.0F};
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, -2.0F, 2.0F, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f32Integral == 2.0F);
    TEST_CHECK(stepPiCtrlF32(&stLimits, 0.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 1.0F);
    stNewOutput = (f32CtrlOutputConfig){0, NAN, NAN};
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, -20.0F, 20.0F, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF32(&stLimits, 0.0F, 1.0F, 0.0F, &f32Output) == CONTROL_OK &&
               f32Output == 2.0F);
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, 3.0F, 4.0F, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f32Integral == 3.0F);
    TEST_CHECK(resetPiCtrlF32(&stLimits) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f32Integral == 3.0F);
    f32PiCtrlState stLimitsSaved;
    memcpy(&stLimitsSaved, &stLimits, sizeof(stLimits));
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, 4.0F, 3.0F, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, NAN, 3.0F, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    stNewOutput = (f32CtrlOutputConfig){1, -1.0F, NAN};
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, -2.0F, 2.0F, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stLimitsSaved, &stLimits, sizeof(stLimits)) == 0);
    TEST_CHECK(updatePiCtrlLimitsF32(NULL, -2.0F, 2.0F, &stNewOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updatePiCtrlLimitsF32(&stLimits, -2.0F, 2.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
