/*!
 * @file test_sogi_fll.c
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
#include "control/control_sogi_fll.h"

// Test support
#include "test_support.h"

static int checkTracking(float f32InitialHz, float f32Amplitude, FILE* pstReference)
{
    f32SogiFllConfig stConfig = {f32InitialHz, 40.0F,   70.0F, 1.41421356237F,
                                 10000.0F,     0.0001F, 0.05F};
    f32SogiFllState  stState;
    TEST_CHECK(initSogiFllF32(&stState, &stConfig) == CONTROL_OK);
    double           f64Phase = 0.0;
    f32SogiFllOutput stOutput;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Target = f32InitialHz + (iSegment == 1 ? 5.0F : 0.0F);
        float f32Minimum = FLT_MAX;
        float f32Maximum = -FLT_MAX;
        int   iLastOutside = -1;
        for (int iSample = 0; iSample < 30000; ++iSample)
        {
            f64Phase += 6.283185307179586 * f32Target * stConfig.f32SampleTimeSec;
            TEST_CHECK(stepSogiFllF32(&stState, f32Amplitude * (float)sin(f64Phase), &stOutput) ==
                       CONTROL_OK);
            TEST_CHECK(stOutput.f32EstimatedFrequencyHz >= 40.0F &&
                       stOutput.f32EstimatedFrequencyHz <= 70.0F);
            if (fabsf(stOutput.f32EstimatedFrequencyHz - f32Target) > 0.1F)
            {
                iLastOutside = iSample;
            }
            if (iSample >= 29000)
            {
                f32Minimum = fminf(f32Minimum, stOutput.f32EstimatedFrequencyHz);
                f32Maximum = fmaxf(f32Maximum, stOutput.f32EstimatedFrequencyHz);
            }
        }
        printf("FLL initial=%g amplitude=%g target=%g settle_s=%g ripple_hz=%g final_hz=%g\n",
               (double)f32InitialHz, (double)f32Amplitude, (double)f32Target,
               (double)(iLastOutside + 1) * stConfig.f32SampleTimeSec,
               (double)(f32Maximum - f32Minimum), (double)stOutput.f32EstimatedFrequencyHz);
        double f64Initial;
        double f64Amplitude;
        double f64Target;
        double f64Final;
        double f64Ripple;
        double f64Settle;
        TEST_CHECK(fscanf(pstReference, "%lf,%lf,%lf,%lf,%lf,%lf", &f64Initial, &f64Amplitude,
                          &f64Target, &f64Final, &f64Ripple, &f64Settle) == 6);
        TEST_CHECK((float)f64Initial == f32InitialHz && (float)f64Amplitude == f32Amplitude &&
                   (float)f64Target == f32Target);
        TEST_CHECK(checkNearF32(stOutput.f32EstimatedFrequencyHz, (float)f64Final, 0.05F, 0.0F));
        TEST_CHECK(fabs((double)(f32Maximum - f32Minimum) - f64Ripple) < 0.02);
        if (f32Amplitude == 1.0F)
        {
            TEST_CHECK(iLastOutside < 10000);
            TEST_CHECK(fabs((iLastOutside + 1) * (double)stConfig.f32SampleTimeSec - f64Settle) <
                       0.01);
        }
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepSogiFllF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.u16AdaptationEnabled == 0);
    float f32Held = stOutput.f32EstimatedFrequencyHz;
    for (int iSample = 0; iSample < 100; ++iSample)
    {
        TEST_CHECK(stepSogiFllF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.u16AdaptationEnabled == 0 &&
                   stOutput.f32EstimatedFrequencyHz == f32Held);
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        f64Phase += 6.283185307179586 * f32InitialHz * stConfig.f32SampleTimeSec;
        TEST_CHECK(stepSogiFllF32(&stState, (float)sin(f64Phase), &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.u16AdaptationEnabled == 1);
    TEST_CHECK(fabsf(stOutput.f32EstimatedFrequencyHz - f32InitialHz) <= 0.1F);
    return EXIT_SUCCESS;
}

static int checkReference(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/sogi_fll_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char pcHeader[128];
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstFile) != NULL);
    f32SogiFllConfig stConfig = {50.0F, 40.0F, 70.0F, 1.41421356237F, 10000.0F, 0.0001F, 0.05F};
    f32SogiFllState  stState;
    TEST_CHECK(initSogiFllF32(&stState, &stConfig) == CONTROL_OK);
    int    iRows = 0;
    int    iEnabled;
    float  f32Input;
    double f64D;
    double f64Q;
    double f64Frequency;
    while (fscanf(pstFile, "%f,%lf,%lf,%lf,%d", &f32Input, &f64D, &f64Q, &f64Frequency,
                  &iEnabled) == 5)
    {
        f32SogiFllOutput stOutput;
        TEST_CHECK(stepSogiFllF32(&stState, f32Input, &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stOutput.stSignal.f32InPhase, (float)f64D, 0.001F, 0.001F));
        TEST_CHECK(checkNearF32(stOutput.stSignal.f32Quadrature, (float)f64Q, 0.001F, 0.001F));
        TEST_CHECK(
            checkNearF32(stOutput.f32EstimatedFrequencyHz, (float)f64Frequency, 0.02F, 0.0F));
        TEST_CHECK(stOutput.u16AdaptationEnabled == iEnabled);
        ++iRows;
    }
    TEST_CHECK(feof(pstFile) && iRows == 12000);
    TEST_CHECK(fclose(pstFile) == 0);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkReference() == EXIT_SUCCESS);
    FILE* pstTracking = fopen(CONTROL_REFERENCE_DIR "/sogi_fll_tracking.csv", "r");
    TEST_CHECK(pstTracking != NULL);
    char pcHeader[128];
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstTracking) != NULL);
    const float f32Amplitudes[] = {0.1F, 0.5F, 1.0F};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(checkTracking(50.0F, f32Amplitudes[iIndex], pstTracking) == EXIT_SUCCESS);
        TEST_CHECK(checkTracking(60.0F, f32Amplitudes[iIndex], pstTracking) == EXIT_SUCCESS);
    }
    TEST_CHECK(fclose(pstTracking) == 0);
    f32SogiFllConfig stConfig = {50.0F, 40.0F, 70.0F, 1.41421356237F, 10000.0F, 0.0001F, 0.05F};
    f32SogiFllState  stState;
    f32SogiFllState  stOther;
    f32SogiFllState  stBefore;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initSogiFllF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiFllF32(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f32Gamma = 1.0F;
    f32SogiFllOutput stOutput = {0};
    f32SogiFllOutput stOtherOutput;
    for (int iIndex = 0; iIndex < 500; ++iIndex)
    {
        float f32Input = sinf(0.037F * iIndex);
        TEST_CHECK(stepSogiFllF32(&stState, f32Input, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiFllF32(&stOther, f32Input, &stOtherOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f32EstimatedFrequencyHz == stOtherOutput.f32EstimatedFrequencyHz);
        TEST_CHECK(stOutput.stSignal.f32InPhase == stOtherOutput.stSignal.f32InPhase);
        TEST_CHECK(stOutput.stSignal.f32Quadrature == stOtherOutput.stSignal.f32Quadrature);
    }
    memcpy(&stBefore, &stState, sizeof(stState));
    f32SogiFllOutput stOutputBefore;
    memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY, FLT_MAX};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        TEST_CHECK(stepSogiFllF32(&stState, f32Invalid[iIndex], &stOutput) ==
                   (iIndex == 3 ? CONTROL_NUMERIC_ERROR : CONTROL_INVALID_ARGUMENT));
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(initSogiFllF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiFllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiFllF32(NULL, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiFllF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiFllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    for (int iField = 0; iField < 7; ++iField)
    {
        f32SogiFllConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f32InitialFrequencyHz = NAN;
            break;
        case 1:
            stInvalid.f32MinFrequencyHz = 51.0F;
            break;
        case 2:
            stInvalid.f32MaxFrequencyHz = 6000.0F;
            break;
        case 3:
            stInvalid.f32GainK = 0.0F;
            break;
        case 4:
            stInvalid.f32Gamma = INFINITY;
            break;
        case 5:
            stInvalid.f32SampleTimeSec = -1.0F;
            break;
        case 6:
            stInvalid.f32MinAmplitudePu = 0.0F;
            break;
        }
        TEST_CHECK(initSogiFllF32(&stState, &stInvalid) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    f32SogiFllConfig stTiny = {FLT_MIN, FLT_MIN, 70.0F, 1.0F, 10000.0F, 0.0001F, 0.05F};
    TEST_CHECK(initSogiFllF32(&stState, &stTiny) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    f32SogiFllConfig stUnrepresentable = {50.0F, FLT_MIN, 70.0F, 1.41421356237F,
                                          1e12F, 0.0001F, 0.001F};
    TEST_CHECK(initSogiFllF32(&stOther, &stUnrepresentable) == CONTROL_OK);
    f32SogiFllState stOtherBefore;
    memcpy(&stOtherBefore, &stOther, sizeof(stOther));
    TEST_CHECK(stepSogiFllF32(&stOther, 1.0F, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stOtherBefore, &stOther, sizeof(stOther)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(resetSogiFllF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetSogiFllF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepSogiFllF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stSignal.f32InPhase == 0.0F && stOutput.stSignal.f32Quadrature == 0.0F);
    TEST_CHECK(stOutput.f32EstimatedFrequencyHz == 50.0F && stOutput.u16AdaptationEnabled == 0);
    for (int iMode = 0; iMode < 4; ++iMode)
    {
        TEST_CHECK(resetSogiFllF32(&stState) == CONTROL_OK);
        float f32Minimum = FLT_MAX;
        float f32Maximum = -FLT_MAX;
        for (int iIndex = 0; iIndex < 30000; ++iIndex)
        {
            double f64Phase = 6.283185307179586 * (iMode < 2 ? (iMode == 0 ? 30.0 : 80.0) : 50.0) *
                              iIndex * 0.0001;
            float f32Input = (float)sin(f64Phase + (iIndex >= 10000 ? 1.0 : 0.0));
            if (iMode == 2)
            {
                f32Input += (float)(0.1 * sin(3 * f64Phase) + 0.05 * sin(5 * f64Phase));
            }
            if (iMode == 3)
            {
                f32Input += 0.1F;
            }
            TEST_CHECK(stepSogiFllF32(&stState, f32Input, &stOutput) == CONTROL_OK);
            TEST_CHECK(isfinite(stOutput.stSignal.f32InPhase) &&
                       isfinite(stOutput.stSignal.f32Quadrature));
            TEST_CHECK(stOutput.f32EstimatedFrequencyHz >= 40.0F &&
                       stOutput.f32EstimatedFrequencyHz <= 70.0F);
            TEST_CHECK(stState.stFll.f32OmegaRadSec >= 6.283185307179586F * 40.0F &&
                       stState.stFll.f32OmegaRadSec <= 6.283185307179586F * 70.0F);
            if (iIndex >= 29000)
            {
                f32Minimum = fminf(f32Minimum, stOutput.f32EstimatedFrequencyHz);
                f32Maximum = fmaxf(f32Maximum, stOutput.f32EstimatedFrequencyHz);
            }
        }
        printf("FLL stress=%d final_hz=%g ripple_hz=%g\n", iMode,
               (double)stOutput.f32EstimatedFrequencyHz, (double)(f32Maximum - f32Minimum));
        if (iMode < 2)
        {
            TEST_CHECK(fabsf(stOutput.f32EstimatedFrequencyHz - (iMode == 0 ? 40.0F : 70.0F)) <
                       0.2F);
        }
    }
    return EXIT_SUCCESS;
}
