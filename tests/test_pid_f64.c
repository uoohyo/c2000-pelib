/*!
 * @file test_pid_f64.c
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
    f64CtrlOutputConfig stBounds = {0, NAN, NAN};
    f64PTermConfig      stP = {2.0};
    f64ITermConfig      stI = {1.0, 0.5, -10.0, 10.0};
    f64DTermConfig      stD = {0.25, 0.5, 0, NAN};
    f64PCtrlConfig      stPConfig = {stP, stBounds};
    f64PiCtrlConfig     stPiConfig = {stP, stI, stBounds, CONTROL_INTEGRAL_CLAMP};
    f64PdCtrlConfig     stPdConfig = {stP, stD, stBounds};
    f64PidCtrlConfig    stPidConfig = {stP, stI, stD, stBounds, CONTROL_INTEGRAL_CLAMP};
    f64PCtrlState       stPCtrl;
    f64PiCtrlState      stPiCtrl;
    f64PdCtrlState      stPdCtrl;
    f64PidCtrlState     stPidCtrl;
    memset(&stPidCtrl, 0xA5, sizeof(stPidCtrl));
    TEST_CHECK(initPCtrlF64(&stPCtrl, &stPConfig) == CONTROL_OK);
    TEST_CHECK(initPiCtrlF64(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(initPdCtrlF64(&stPdCtrl, &stPdConfig) == CONTROL_OK);
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    double f64Output;
    TEST_CHECK(stepPCtrlF64(&stPCtrl, 3.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 13.0);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, 3.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 16.0);
    TEST_CHECK(stepPdCtrlF64(&stPdCtrl, 3.0, 4.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 17.0);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 3.0, 4.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 20.0);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 2.0, 3.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 13.0);
    TEST_CHECK(resetPCtrlF64(&stPCtrl) == CONTROL_OK);
    TEST_CHECK(resetPiCtrlF64(&stPiCtrl) == CONTROL_OK);
    TEST_CHECK(resetPdCtrlF64(&stPdCtrl) == CONTROL_OK);
    TEST_CHECK(resetPidCtrlF64(&stPidCtrl) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 3.0, 4.0, 2.0, 1.0, &f64Output) == CONTROL_OK &&
               f64Output == 20.0);
    TEST_CHECK(seedPiCtrlF64(&stPiCtrl, 2.0) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, 0.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 2.0);
    TEST_CHECK(seedPdCtrlF64(&stPdCtrl, 4.0) == CONTROL_OK);
    TEST_CHECK(stepPdCtrlF64(&stPdCtrl, 0.0, 4.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 0.0);
    TEST_CHECK(seedPidCtrlF64(&stPidCtrl, 2.0, 4.0) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 0.0, 4.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 2.0);
    f64PidCtrlState stBefore;
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    TEST_CHECK(seedPidCtrlF64(&stPidCtrl, 3.0, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedPidCtrlF64(&stPidCtrl, 11.0, 4.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 1.0, 1.0, NAN, 0.0, &f64Output) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 1.0, 1.0, 1.0, INFINITY, &f64Output) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f64Output == 2.0);

    stPiConfig.stP.f64Kp = 0.0;
    stPiConfig.stI.f64SampleTimeSec = 1.0;
    stPiConfig.stOutput = (f64CtrlOutputConfig){1, -1.0, 1.0};
    for (int iPolicy = 0; iPolicy < 2; ++iPolicy)
    {
        for (int iSign = 0; iSign < 2; ++iSign)
        {
            stPiConfig.eIntegralPolicy =
                iPolicy == 0 ? CONTROL_INTEGRAL_CLAMP : CONTROL_INTEGRAL_CONDITIONAL;
            stPiConfig.stI.f64Ki = iSign == 0 ? 1.0 : -1.0;
            TEST_CHECK(initPiCtrlF64(&stPiCtrl, &stPiConfig) == CONTROL_OK);
            TEST_CHECK(stepPiCtrlF64(&stPiCtrl, 2.0, -1.0, 0.0, &f64Output) == CONTROL_OK);
            TEST_CHECK(f64Output == (iPolicy == 0 ? (iSign == 0 ? -1.0 : 1.0) : 0.0));
            TEST_CHECK(stPiCtrl.stI.f64Integral ==
                       (iPolicy == 0 ? 2.0 * stPiConfig.stI.f64Ki : 0.0));
        }
    }
    stPiConfig.stI.f64Ki = 1.0;
    TEST_CHECK(initPiCtrlF64(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(seedPiCtrlF64(&stPiCtrl, 2.0) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, -0.5, -1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == -1.0);
    TEST_CHECK(stPiCtrl.stI.f64Integral == 1.5);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, -0.75, -1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == -0.75);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, 1.0, 0.0, 0.25, &f64Output) == CONTROL_OK &&
               f64Output == 0.25);
    TEST_CHECK(stPiCtrl.stI.f64Integral == 1.75);
    stPiConfig.stI.f64IntegralMin = 2.0;
    stPiConfig.stI.f64IntegralMax = 5.0;
    stPiConfig.stOutput = (f64CtrlOutputConfig){1, 2.0, 5.0};
    TEST_CHECK(initPiCtrlF64(&stPiCtrl, &stPiConfig) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF64(&stPiCtrl, -2.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 2.0);

    stPidConfig.stD.f64Kd = DBL_MAX;
    stPidConfig.stD.f64SampleTimeSec = 1.0;
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    f64Output = 99.0;
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 1.0, 2.0, 1.0, 0.0, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f64Output == 99.0);
    stPidConfig.stD.f64Kd = 0.0;
    stPidConfig.stP.f64Kp = DBL_MAX;
    stPidConfig.stI.f64Ki = 0.0;
    stPidConfig.stI.f64IntegralMax = DBL_MAX;
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    TEST_CHECK(seedPidCtrlF64(&stPidCtrl, DBL_MAX, 0.0) == CONTROL_OK);
    memcpy(&stBefore, &stPidCtrl, sizeof(stPidCtrl));
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 1.0, 0.0, 1.0, 0.0, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stPidCtrl, &stBefore, sizeof(stPidCtrl)) == 0 && f64Output == 99.0);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 1.0, 0.0, 0.0, 0.25, &f64Output) == CONTROL_OK &&
               f64Output == 0.25);
    stPidConfig.eIntegralPolicy = (CONTROL_INTEGRAL_POLICY)99;
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, &stPidConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPidCtrlF64(NULL, &stPidConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF64(NULL, 0.0, 0.0, 1.0, 0.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 0.0, 0.0, 1.0, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPidCtrlF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedPidCtrlF64(NULL, 0.0, 0.0) == CONTROL_INVALID_ARGUMENT);
    stPConfig.stOutput = (f64CtrlOutputConfig){1, 2.0, 5.0};
    TEST_CHECK(initPCtrlF64(&stPCtrl, &stPConfig) == CONTROL_OK);
    TEST_CHECK(stepPCtrlF64(&stPCtrl, -1.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 2.0);
    TEST_CHECK(stepPCtrlF64(&stPCtrl, 10.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 5.0);
    stPdConfig.stOutput = (f64CtrlOutputConfig){1, -1.0, 1.0};
    TEST_CHECK(initPdCtrlF64(&stPdCtrl, &stPdConfig) == CONTROL_OK);
    TEST_CHECK(stepPdCtrlF64(&stPdCtrl, 0.0, 10.0, -1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == -1.0);
    stPidConfig = (f64PidCtrlConfig){{0.0},
                                     {1.0, 1.0, -10.0, 10.0},
                                     {0.0, 1.0, 0, NAN},
                                     {1, -1.0, 1.0},
                                     CONTROL_INTEGRAL_CONDITIONAL};
    TEST_CHECK(initPidCtrlF64(&stPidCtrl, &stPidConfig) == CONTROL_OK);
    TEST_CHECK(stepPidCtrlF64(&stPidCtrl, 2.0, 0.0, -1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 0.0);
    TEST_CHECK(stPidCtrl.stI.f64Integral == 0.0);
    stPConfig.stOutput.u16LimitEnabled = 2;
    TEST_CHECK(initPCtrlF64(&stPCtrl, &stPConfig) == CONTROL_INVALID_ARGUMENT);
    stPdConfig.stOutput.f64OutputMin = 2.0;
    TEST_CHECK(initPdCtrlF64(&stPdCtrl, &stPdConfig) == CONTROL_INVALID_ARGUMENT);
    f64PiCtrlConfig stLimitsConfig = {
        {2.0}, {1.0, 0.001, -10.0, 10.0}, {0, NAN, NAN}, CONTROL_INTEGRAL_CONDITIONAL};
    f64PiCtrlState stLimits;
    TEST_CHECK(initPiCtrlF64(&stLimits, &stLimitsConfig) == CONTROL_OK);
    TEST_CHECK(seedPiCtrlF64(&stLimits, 5.0) == CONTROL_OK);
    f64CtrlOutputConfig stNewOutput = {1, -1.0, 1.0};
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, -2.0, 2.0, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f64Integral == 2.0);
    TEST_CHECK(stepPiCtrlF64(&stLimits, 0.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 1.0);
    stNewOutput = (f64CtrlOutputConfig){0, NAN, NAN};
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, -20.0, 20.0, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stepPiCtrlF64(&stLimits, 0.0, 1.0, 0.0, &f64Output) == CONTROL_OK &&
               f64Output == 2.0);
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, 3.0, 4.0, &stNewOutput) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f64Integral == 3.0);
    TEST_CHECK(resetPiCtrlF64(&stLimits) == CONTROL_OK);
    TEST_CHECK(stLimits.stI.f64Integral == 3.0);
    f64PiCtrlState stLimitsSaved;
    memcpy(&stLimitsSaved, &stLimits, sizeof(stLimits));
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, 4.0, 3.0, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, NAN, 3.0, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    stNewOutput = (f64CtrlOutputConfig){1, -1.0, NAN};
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, -2.0, 2.0, &stNewOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stLimitsSaved, &stLimits, sizeof(stLimits)) == 0);
    TEST_CHECK(updatePiCtrlLimitsF64(NULL, -2.0, 2.0, &stNewOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updatePiCtrlLimitsF64(&stLimits, -2.0, 2.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
