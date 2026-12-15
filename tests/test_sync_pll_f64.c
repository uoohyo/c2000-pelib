/*!
 * @file test_sync_pll_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify SRF/SOGI phase tracking with independently integrated input phase.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_pll.h"
#include "pelib/pelib_util.h"

// Test support
#include "test_support.h"

static int checkTracking(double f64Nominal)
{
    f64SrfPllConfig  stConfig = {{f64Nominal, 40.0, 70.0, 0.0001, 80.0, 1600.0, 100.0, 0.2}, 0.05};
    f64SogiPllConfig stSogiConfig = {stConfig, 1.41421356237};
    f64SrfPllState   stSrf;
    f64SogiPllState  stSogi;
    f64SrfPllOutput  stSrfOutput;
    f64SogiPllOutput stSogiOutput;
    TEST_CHECK(initSrfPllF64(&stSrf, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiPllF64(&stSogi, &stSogiConfig) == CONTROL_OK);
    double f64Phase = 0.4;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        double f64Target = f64Nominal + (iSegment == 1 ? 5.0 : 0.0);
        double f64Amplitude = iSegment == 1 ? 0.2 : 1.0;
        if (iSegment == 1)
        {
            f64Phase += 0.4;
        }
        for (int iSample = 0; iSample < 20000; ++iSample)
        {
            f64Stationary stInput = {f64Amplitude * (double)cos(f64Phase),
                                     f64Amplitude * (double)sin(f64Phase), 0.0};
            TEST_CHECK(stepSrfPllF64(&stSrf, &stInput, &stSrfOutput) == CONTROL_OK);
            TEST_CHECK(stepSogiPllF64(&stSogi, stInput.f64Alpha, &stSogiOutput) == CONTROL_OK);
            f64Phase =
                fmod(f64Phase + 6.283185307179586 * f64Target * stConfig.stLoop.f64SampleTimeSec,
                     6.283185307179586);
            if (iSample >= 15000)
            {
                TEST_CHECK(fabs(stSrfOutput.stLoop.f64FrequencyHz - f64Target) <= 0.1);
                TEST_CHECK(fabs(stSogiOutput.stTracking.stLoop.f64FrequencyHz - f64Target) <= 0.1);
                TEST_CHECK(fabs(remainder(stSrfOutput.stLoop.f64AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
                TEST_CHECK(fabs(remainder(stSogiOutput.stTracking.stLoop.f64AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
            }
        }
    }
    f64Stationary stZero = {0};
    double        f64Held = stSrfOutput.stLoop.f64FrequencyHz;
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepSrfPllF64(&stSrf, &stZero, &stSrfOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiPllF64(&stSogi, 0.0, &stSogiOutput) == CONTROL_OK);
        TEST_CHECK(stSrfOutput.u16TrackingEnabled == 0);
        TEST_CHECK(stSrfOutput.stLoop.f64FrequencyHz == f64Held);
    }
    TEST_CHECK(stSogiOutput.stTracking.u16TrackingEnabled == 0);
    f64PiCtrlState stSavedPi = stSogi.stSrf.stLoop.stController;
    f64Lpf1State   stSavedFilter = stSogi.stSrf.stLoop.stFrequencyFilter;
    TEST_CHECK(stepSogiPllF64(&stSogi, 0.0, &stSogiOutput) == CONTROL_OK);
    TEST_CHECK(memcmp(&stSavedPi, &stSogi.stSrf.stLoop.stController, sizeof(stSavedPi)) == 0);
    TEST_CHECK(
        memcmp(&stSavedFilter, &stSogi.stSrf.stLoop.stFrequencyFilter, sizeof(stSavedFilter)) == 0);
    for (int iSample = 0; iSample < 20000; ++iSample)
    {
        f64Stationary stInput = {(double)cos(f64Phase), (double)sin(f64Phase), 0.0};
        TEST_CHECK(stepSrfPllF64(&stSrf, &stInput, &stSrfOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiPllF64(&stSogi, stInput.f64Alpha, &stSogiOutput) == CONTROL_OK);
        f64Phase =
            fmod(f64Phase + 6.283185307179586 * f64Nominal * stConfig.stLoop.f64SampleTimeSec,
                 6.283185307179586);
    }
    TEST_CHECK(stSrfOutput.u16TrackingEnabled == 1 &&
               stSogiOutput.stTracking.u16TrackingEnabled == 1);
    TEST_CHECK(fabs(stSrfOutput.stLoop.f64FrequencyHz - f64Nominal) < 0.1);
    TEST_CHECK(fabs(stSogiOutput.stTracking.stLoop.f64FrequencyHz - f64Nominal) < 0.1);
    TEST_CHECK(resetSrfPllF64(&stSrf) == CONTROL_OK);
    TEST_CHECK(resetSogiPllF64(&stSogi) == CONTROL_OK);
    TEST_CHECK(stSrf.stLoop.stAngle.f64Rad == 0.2);
    TEST_CHECK(stSogi.stSrf.stLoop.stAngle.f64Rad == 0.2);
    TEST_CHECK(stSogi.stSogi.stConfig.f64FrequencyHz == f64Nominal);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0) == EXIT_SUCCESS);
    f64SrfPllConfig stConfig = {{50.0, 40.0, 70.0, 0.0001, 80.0, 1600.0, 100.0, 0.0}, 0.05};
    f64SrfPllState  stState;
    f64SrfPllOutput stOutput;
    TEST_CHECK(initSrfPllF64(&stState, &stConfig) == CONTROL_OK);
    f64Stationary stInput = {0.05, 0.0, 0.0};
    TEST_CHECK(stepSrfPllF64(&stState, &stInput, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16TrackingEnabled == 1);
    stInput.f64Alpha = 0.049;
    f64PiCtrlState stSavedPi = stState.stLoop.stController;
    TEST_CHECK(stepSrfPllF64(&stState, &stInput, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16TrackingEnabled == 0);
    TEST_CHECK(memcmp(&stSavedPi, &stState.stLoop.stController, sizeof(stSavedPi)) == 0);
    f64SrfPllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    f64SrfPllOutput stSavedOutput = stOutput;
    stInput.f64Beta = NAN;
    TEST_CHECK(stepSrfPllF64(&stState, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput = (f64Stationary){DBL_MAX, DBL_MAX, 0.0};
    TEST_CHECK(stepSrfPllF64(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f64MinAmplitude = 0.0;
    TEST_CHECK(initSrfPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(stepSrfPllF64(&stState, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSrfPllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiPllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    f64SogiPllConfig stSogiConfig = {
        {{50.0, 1e-14, 70.0, 0.0001, 1e6, 0.0, 1000.0, CONTROL_HALF_PI_F64}, 1e-6}, 1.41421356237};
    f64SogiPllState  stSogi;
    f64SogiPllOutput stSogiOutput = {0};
    TEST_CHECK(initSogiPllF64(&stSogi, &stSogiConfig) == CONTROL_OK);
    int iRetuneFailure = 0;
    for (int iSample = 0; iSample < 200; ++iSample)
    {
        f64SogiPllState  stBefore;
        f64SogiPllOutput stBeforeOutput;
        memcpy(&stBefore, &stSogi, sizeof(stSogi));
        memcpy(&stBeforeOutput, &stSogiOutput, sizeof(stSogiOutput));
        CONTROL_STATUS eStatus = stepSogiPllF64(&stSogi, 1.0, &stSogiOutput);
        if (eStatus != CONTROL_OK)
        {
            TEST_CHECK(eStatus == CONTROL_NUMERIC_ERROR);
            TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
            TEST_CHECK(memcmp(&stSogiOutput, &stBeforeOutput, sizeof(stSogiOutput)) == 0);
            f64SogiOutput   stSignal;
            f64SrfPllOutput stLoopOutput;
            TEST_CHECK(stepSogiF64(&stBefore.stSogi, 1.0, &stSignal) == CONTROL_OK);
            f64Stationary stStationary = {stSignal.f64InPhase, stSignal.f64Quadrature, 0.0};
            TEST_CHECK(stepSrfPllF64(&stBefore.stSrf, &stStationary, &stLoopOutput) == CONTROL_OK);
            TEST_CHECK(
                updateSogiFrequencyF64(&stBefore.stSogi, stLoopOutput.stLoop.f64FrequencyHz) ==
                CONTROL_NUMERIC_ERROR);
            iRetuneFailure = 1;
            break;
        }
    }
    TEST_CHECK(iRetuneFailure == 1);
    f64SogiPllState  stBefore;
    f64SogiPllOutput stBeforeOutput;
    memcpy(&stBefore, &stSogi, sizeof(stSogi));
    memcpy(&stBeforeOutput, &stSogiOutput, sizeof(stSogiOutput));
    TEST_CHECK(stepSogiPllF64(&stSogi, NAN, &stSogiOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
    TEST_CHECK(memcmp(&stSogiOutput, &stBeforeOutput, sizeof(stSogiOutput)) == 0);
    stSogiConfig.f64GainK = 0.0;
    TEST_CHECK(initSogiPllF64(&stSogi, &stSogiConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
    TEST_CHECK(initSogiPllF64(NULL, &stSogiConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiPllF64(&stSogi, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiPllF64(NULL, 0.0, &stSogiOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiPllF64(&stSogi, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
