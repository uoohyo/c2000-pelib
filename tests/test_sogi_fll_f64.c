/*!
 * @file test_sogi_fll_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate frequency tracking, low-amplitude hold, bounds, and atomic errors.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static int checkTracking(double f64InitialHz, double f64Amplitude)
{
    f64SogiFllConfig stConfig = {f64InitialHz, 40.0, 70.0, 1.41421356237, 10000.0, 0.0001, 0.05};
    f64SogiFllState  stState;
    TEST_CHECK(initSogiFllF64(&stState, &stConfig) == CONTROL_OK);
    double           f64Phase = 0.0;
    f64SogiFllOutput stOutput;
    int              iDuration = (int)ceil(30000.0 / (f64Amplitude * f64Amplitude));
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        double f64Target = f64InitialHz + (iSegment == 1 ? 5.0 : 0.0);
        double f64Minimum = DBL_MAX;
        double f64Maximum = -DBL_MAX;
        int    iLastOutside = -1;
        for (int iSample = 0; iSample < iDuration; ++iSample)
        {
            f64Phase = fmod(f64Phase + 6.283185307179586 * f64Target * stConfig.f64SampleTimeSec,
                            6.283185307179586);
            TEST_CHECK(stepSogiFllF64(&stState, f64Amplitude * (double)sin(f64Phase), &stOutput) ==
                       CONTROL_OK);
            TEST_CHECK(stOutput.f64EstimatedFrequencyHz >= 40.0 &&
                       stOutput.f64EstimatedFrequencyHz <= 70.0);
            if (fabs(stOutput.f64EstimatedFrequencyHz - f64Target) > 0.1)
            {
                iLastOutside = iSample;
            }
            if (iSample >= iDuration - 1000)
            {
                f64Minimum = fmin(f64Minimum, stOutput.f64EstimatedFrequencyHz);
                f64Maximum = fmax(f64Maximum, stOutput.f64EstimatedFrequencyHz);
            }
        }
        printf("FLL initial=%g amplitude=%g target=%g settle_s=%g ripple_hz=%g final_hz=%g\n",
               (double)f64InitialHz, (double)f64Amplitude, (double)f64Target,
               (double)(iLastOutside + 1) * stConfig.f64SampleTimeSec,
               (double)(f64Maximum - f64Minimum), (double)stOutput.f64EstimatedFrequencyHz);
        TEST_CHECK(fabs(stOutput.f64EstimatedFrequencyHz - f64Target) < 0.1);
        TEST_CHECK(f64Maximum - f64Minimum < 0.02);
        if (f64Amplitude == 1.0)
        {
            TEST_CHECK(iLastOutside < 10000);
        }
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepSogiFllF64(&stState, 0.0, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0);
    double f64Held = stOutput.f64EstimatedFrequencyHz;
    for (int iSample = 0; iSample < 100; ++iSample)
    {
        TEST_CHECK(stepSogiFllF64(&stState, 0.0, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.u16AdaptationEnabled == 0 &&
                   stOutput.f64EstimatedFrequencyHz == f64Held);
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        f64Phase += 6.283185307179586 * f64InitialHz * stConfig.f64SampleTimeSec;
        TEST_CHECK(stepSogiFllF64(&stState, (double)sin(f64Phase), &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.u16AdaptationEnabled == 1);
    TEST_CHECK(fabs(stOutput.f64EstimatedFrequencyHz - f64InitialHz) <= 0.1);
    return EXIT_SUCCESS;
}

int main(void)
{
    const double f64Amplitudes[] = {0.1, 0.5, 1.0};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(checkTracking(50.0, f64Amplitudes[iIndex]) == EXIT_SUCCESS);
        TEST_CHECK(checkTracking(60.0, f64Amplitudes[iIndex]) == EXIT_SUCCESS);
    }
    f64SogiFllConfig stConfig = {50.0, 40.0, 70.0, 1.41421356237, 10000.0, 0.0001, 0.05};
    f64SogiFllState  stState;
    f64SogiFllState  stOther;
    f64SogiFllState  stBefore;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initSogiFllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiFllF64(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f64Gamma = 1.0;
    f64SogiFllOutput stOutput = {0};
    f64SogiFllOutput stOtherOutput;
    for (int iIndex = 0; iIndex < 500; ++iIndex)
    {
        double f64Input = sin(0.037 * iIndex);
        TEST_CHECK(stepSogiFllF64(&stState, f64Input, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiFllF64(&stOther, f64Input, &stOtherOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f64EstimatedFrequencyHz == stOtherOutput.f64EstimatedFrequencyHz);
        TEST_CHECK(stOutput.stSignal.f64InPhase == stOtherOutput.stSignal.f64InPhase);
        TEST_CHECK(stOutput.stSignal.f64Quadrature == stOtherOutput.stSignal.f64Quadrature);
    }
    memcpy(&stBefore, &stState, sizeof(stState));
    f64SogiFllOutput stOutputBefore;
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY, DBL_MAX};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        TEST_CHECK(stepSogiFllF64(&stState, f64Invalid[iIndex], &stOutput) ==
                   (iIndex == 3 ? CONTROL_NUMERIC_ERROR : CONTROL_INVALID_ARGUMENT));
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(initSogiFllF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiFllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiFllF64(NULL, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiFllF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiFllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    for (int iField = 0; iField < 7; ++iField)
    {
        f64SogiFllConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f64InitialFrequencyHz = NAN;
            break;
        case 1:
            stInvalid.f64MinFrequencyHz = 51.0;
            break;
        case 2:
            stInvalid.f64MaxFrequencyHz = 6000.0;
            break;
        case 3:
            stInvalid.f64GainK = 0.0;
            break;
        case 4:
            stInvalid.f64Gamma = INFINITY;
            break;
        case 5:
            stInvalid.f64SampleTimeSec = -1.0;
            break;
        case 6:
            stInvalid.f64MinAmplitudePu = 0.0;
            break;
        }
        TEST_CHECK(initSogiFllF64(&stState, &stInvalid) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    f64SogiFllConfig stTiny = {DBL_MIN, DBL_MIN, 70.0, 1.0, 10000.0, 0.0001, 0.05};
    TEST_CHECK(initSogiFllF64(&stState, &stTiny) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    f64SogiFllConfig stUnrepresentable = {50.0, DBL_MIN, 70.0, 1.41421356237, 1e12, 0.0001, 0.001};
    TEST_CHECK(initSogiFllF64(&stOther, &stUnrepresentable) == CONTROL_OK);
    f64SogiFllState stOtherBefore;
    memcpy(&stOtherBefore, &stOther, sizeof(stOther));
    TEST_CHECK(stepSogiFllF64(&stOther, 1.0, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stOtherBefore, &stOther, sizeof(stOther)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(resetSogiFllF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetSogiFllF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepSogiFllF64(&stState, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stSignal.f64InPhase == 0.0 && stOutput.stSignal.f64Quadrature == 0.0);
    TEST_CHECK(stOutput.f64EstimatedFrequencyHz == 50.0 && stOutput.u16AdaptationEnabled == 0);
    for (int iMode = 0; iMode < 4; ++iMode)
    {
        TEST_CHECK(resetSogiFllF64(&stState) == CONTROL_OK);
        double f64Minimum = DBL_MAX;
        double f64Maximum = -DBL_MAX;
        for (int iIndex = 0; iIndex < 30000; ++iIndex)
        {
            double f64Phase = 6.283185307179586 * (iMode < 2 ? (iMode == 0 ? 30.0 : 80.0) : 50.0) *
                              iIndex * 0.0001;
            double f64Input = (double)sin(f64Phase + (iIndex >= 10000 ? 1.0 : 0.0));
            if (iMode == 2)
            {
                f64Input += (double)(0.1 * sin(3 * f64Phase) + 0.05 * sin(5 * f64Phase));
            }
            if (iMode == 3)
            {
                f64Input += 0.1;
            }
            TEST_CHECK(stepSogiFllF64(&stState, f64Input, &stOutput) == CONTROL_OK);
            TEST_CHECK(isfinite(stOutput.stSignal.f64InPhase) &&
                       isfinite(stOutput.stSignal.f64Quadrature));
            TEST_CHECK(stOutput.f64EstimatedFrequencyHz >= 40.0 &&
                       stOutput.f64EstimatedFrequencyHz <= 70.0);
            TEST_CHECK(stState.stFll.f64OmegaRadSec >= 6.283185307179586 * 40.0 &&
                       stState.stFll.f64OmegaRadSec <= 6.283185307179586 * 70.0);
            if (iIndex >= 29000)
            {
                f64Minimum = fmin(f64Minimum, stOutput.f64EstimatedFrequencyHz);
                f64Maximum = fmax(f64Maximum, stOutput.f64EstimatedFrequencyHz);
            }
        }
        printf("FLL stress=%d final_hz=%g ripple_hz=%g\n", iMode,
               (double)stOutput.f64EstimatedFrequencyHz, (double)(f64Maximum - f64Minimum));
        if (iMode < 2)
        {
            TEST_CHECK(fabs(stOutput.f64EstimatedFrequencyHz - (iMode == 0 ? 40.0 : 70.0)) < 0.2);
        }
    }
    return EXIT_SUCCESS;
}
