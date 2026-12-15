/*!
 * @file test_sync_pll.c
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

static int checkTracking(float f32Nominal)
{
    f32SrfPllConfig  stConfig = {{f32Nominal, 40.0F, 70.0F, 0.0001F, 80.0F, 1600.0F, 100.0F, 0.2F},
                                 0.05F};
    f32SogiPllConfig stSogiConfig = {stConfig, 1.41421356237F};
    f32SrfPllState   stSrf;
    f32SogiPllState  stSogi;
    f32SrfPllOutput  stSrfOutput;
    f32SogiPllOutput stSogiOutput;
    TEST_CHECK(initSrfPllF32(&stSrf, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiPllF32(&stSogi, &stSogiConfig) == CONTROL_OK);
    double f64Phase = 0.4;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Target = f32Nominal + (iSegment == 1 ? 5.0F : 0.0F);
        float f32Amplitude = iSegment == 1 ? 0.2F : 1.0F;
        if (iSegment == 1)
        {
            f64Phase += 0.4;
        }
        for (int iSample = 0; iSample < 20000; ++iSample)
        {
            f32Stationary stInput = {f32Amplitude * (float)cos(f64Phase),
                                     f32Amplitude * (float)sin(f64Phase), 0.0F};
            TEST_CHECK(stepSrfPllF32(&stSrf, &stInput, &stSrfOutput) == CONTROL_OK);
            TEST_CHECK(stepSogiPllF32(&stSogi, stInput.f32Alpha, &stSogiOutput) == CONTROL_OK);
            f64Phase =
                fmod(f64Phase + 6.283185307179586 * f32Target * stConfig.stLoop.f32SampleTimeSec,
                     6.283185307179586);
            if (iSample >= 15000)
            {
                TEST_CHECK(fabsf(stSrfOutput.stLoop.f32FrequencyHz - f32Target) <= 0.1F);
                TEST_CHECK(fabsf(stSogiOutput.stTracking.stLoop.f32FrequencyHz - f32Target) <=
                           0.1F);
                TEST_CHECK(fabs(remainder(stSrfOutput.stLoop.f32AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
                TEST_CHECK(fabs(remainder(stSogiOutput.stTracking.stLoop.f32AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
            }
        }
    }
    f32Stationary stZero = {0};
    float         f32Held = stSrfOutput.stLoop.f32FrequencyHz;
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepSrfPllF32(&stSrf, &stZero, &stSrfOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiPllF32(&stSogi, 0.0F, &stSogiOutput) == CONTROL_OK);
        TEST_CHECK(stSrfOutput.u16TrackingEnabled == 0);
        TEST_CHECK(stSrfOutput.stLoop.f32FrequencyHz == f32Held);
    }
    TEST_CHECK(stSogiOutput.stTracking.u16TrackingEnabled == 0);
    f32PiCtrlState stSavedPi = stSogi.stSrf.stLoop.stController;
    f32Lpf1State   stSavedFilter = stSogi.stSrf.stLoop.stFrequencyFilter;
    TEST_CHECK(stepSogiPllF32(&stSogi, 0.0F, &stSogiOutput) == CONTROL_OK);
    TEST_CHECK(memcmp(&stSavedPi, &stSogi.stSrf.stLoop.stController, sizeof(stSavedPi)) == 0);
    TEST_CHECK(
        memcmp(&stSavedFilter, &stSogi.stSrf.stLoop.stFrequencyFilter, sizeof(stSavedFilter)) == 0);
    for (int iSample = 0; iSample < 20000; ++iSample)
    {
        f32Stationary stInput = {(float)cos(f64Phase), (float)sin(f64Phase), 0.0F};
        TEST_CHECK(stepSrfPllF32(&stSrf, &stInput, &stSrfOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiPllF32(&stSogi, stInput.f32Alpha, &stSogiOutput) == CONTROL_OK);
        f64Phase =
            fmod(f64Phase + 6.283185307179586 * f32Nominal * stConfig.stLoop.f32SampleTimeSec,
                 6.283185307179586);
    }
    TEST_CHECK(stSrfOutput.u16TrackingEnabled == 1 &&
               stSogiOutput.stTracking.u16TrackingEnabled == 1);
    TEST_CHECK(fabsf(stSrfOutput.stLoop.f32FrequencyHz - f32Nominal) < 0.1F);
    TEST_CHECK(fabsf(stSogiOutput.stTracking.stLoop.f32FrequencyHz - f32Nominal) < 0.1F);
    TEST_CHECK(resetSrfPllF32(&stSrf) == CONTROL_OK);
    TEST_CHECK(resetSogiPllF32(&stSogi) == CONTROL_OK);
    TEST_CHECK(stSrf.stLoop.stAngle.f32Rad == 0.2F);
    TEST_CHECK(stSogi.stSrf.stLoop.stAngle.f32Rad == 0.2F);
    TEST_CHECK(stSogi.stSogi.stConfig.f32FrequencyHz == f32Nominal);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F) == EXIT_SUCCESS);
    f32SrfPllConfig stConfig = {{50.0F, 40.0F, 70.0F, 0.0001F, 80.0F, 1600.0F, 100.0F, 0.0F},
                                0.05F};
    f32SrfPllState  stState;
    f32SrfPllOutput stOutput;
    TEST_CHECK(initSrfPllF32(&stState, &stConfig) == CONTROL_OK);
    f32Stationary stInput = {0.05F, 0.0F, 0.0F};
    TEST_CHECK(stepSrfPllF32(&stState, &stInput, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16TrackingEnabled == 1);
    stInput.f32Alpha = 0.049F;
    f32PiCtrlState stSavedPi = stState.stLoop.stController;
    TEST_CHECK(stepSrfPllF32(&stState, &stInput, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16TrackingEnabled == 0);
    TEST_CHECK(memcmp(&stSavedPi, &stState.stLoop.stController, sizeof(stSavedPi)) == 0);
    f32SrfPllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    f32SrfPllOutput stSavedOutput = stOutput;
    stInput.f32Beta = NAN;
    TEST_CHECK(stepSrfPllF32(&stState, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput = (f32Stationary){FLT_MAX, FLT_MAX, 0.0F};
    TEST_CHECK(stepSrfPllF32(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f32MinAmplitude = 0.0F;
    TEST_CHECK(initSrfPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(stepSrfPllF32(&stState, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSrfPllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiPllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    f32SogiPllConfig stSogiConfig = {
        {{50.0F, 0.01F, 70.0F, 0.0001F, 1e6F, 0.0F, 1000.0F, CONTROL_HALF_PI_F32}, 1e-6F},
        1.41421356237F};
    f32SogiPllState  stSogi;
    f32SogiPllOutput stSogiOutput = {0};
    TEST_CHECK(initSogiPllF32(&stSogi, &stSogiConfig) == CONTROL_OK);
    int iRetuneFailure = 0;
    for (int iSample = 0; iSample < 200; ++iSample)
    {
        f32SogiPllState  stBefore;
        f32SogiPllOutput stBeforeOutput;
        memcpy(&stBefore, &stSogi, sizeof(stSogi));
        memcpy(&stBeforeOutput, &stSogiOutput, sizeof(stSogiOutput));
        CONTROL_STATUS eStatus = stepSogiPllF32(&stSogi, 1.0F, &stSogiOutput);
        if (eStatus != CONTROL_OK)
        {
            TEST_CHECK(eStatus == CONTROL_NUMERIC_ERROR);
            TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
            TEST_CHECK(memcmp(&stSogiOutput, &stBeforeOutput, sizeof(stSogiOutput)) == 0);
            f32SogiOutput   stSignal;
            f32SrfPllOutput stLoopOutput;
            TEST_CHECK(stepSogiF32(&stBefore.stSogi, 1.0F, &stSignal) == CONTROL_OK);
            f32Stationary stStationary = {stSignal.f32InPhase, stSignal.f32Quadrature, 0.0F};
            TEST_CHECK(stepSrfPllF32(&stBefore.stSrf, &stStationary, &stLoopOutput) == CONTROL_OK);
            TEST_CHECK(
                updateSogiFrequencyF32(&stBefore.stSogi, stLoopOutput.stLoop.f32FrequencyHz) ==
                CONTROL_NUMERIC_ERROR);
            iRetuneFailure = 1;
            break;
        }
    }
    TEST_CHECK(iRetuneFailure == 1);
    f32SogiPllState  stBefore;
    f32SogiPllOutput stBeforeOutput;
    memcpy(&stBefore, &stSogi, sizeof(stSogi));
    memcpy(&stBeforeOutput, &stSogiOutput, sizeof(stSogiOutput));
    TEST_CHECK(stepSogiPllF32(&stSogi, NAN, &stSogiOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
    TEST_CHECK(memcmp(&stSogiOutput, &stBeforeOutput, sizeof(stSogiOutput)) == 0);
    stSogiConfig.f32GainK = 0.0F;
    TEST_CHECK(initSogiPllF32(&stSogi, &stSogiConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSogi, &stBefore, sizeof(stSogi)) == 0);
    TEST_CHECK(initSogiPllF32(NULL, &stSogiConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiPllF32(&stSogi, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiPllF32(NULL, 0.0F, &stSogiOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiPllF32(&stSogi, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
