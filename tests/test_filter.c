/*!
 * @file test_filter.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Check biquad references, transfer gains, stability, and transactional failures.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Library
#include "control/control_filter.h"

// Test support
#include "test_support.h"

static CONTROL_STATUS (*const pfInit[])(f32BiquadState*, float, float, float) = {
    initLowpassBiquadF32, initHighpassBiquadF32, initBandpassBiquadF32, initNotchBiquadF32};

static int checkReference(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/filter_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char pcHeader[128];
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstFile) != NULL);
    f32BiquadState stFilters[4];
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        TEST_CHECK(pfInit[iKind](&stFilters[iKind], 100.25F, 0.707F, 0.0001F) == CONTROL_OK);
    }
    int    iKind;
    int    iRows = 0;
    float  f32Input;
    double f64Reference;
    while (fscanf(pstFile, "%d,%f,%lf", &iKind, &f32Input, &f64Reference) == 3)
    {
        TEST_CHECK(iKind >= 0 && iKind < 4);
        float f32Output;
        TEST_CHECK(stepBiquadF32(&stFilters[iKind], f32Input, &f32Output) == CONTROL_OK);
        TEST_CHECK(checkNearF32(f32Output, (float)f64Reference, 6e-5F, 1e-4F));
        ++iRows;
    }
    TEST_CHECK(feof(pstFile) && iRows == 2048);
    TEST_CHECK(fclose(pstFile) == 0);
    return EXIT_SUCCESS;
}

static int checkGain(int iKind, float f32CenterHz, float f32Q, float f32InputHz, double f64Expected,
                     double f64Tolerance)
{
    f32BiquadState stState;
    TEST_CHECK(pfInit[iKind](&stState, f32CenterHz, f32Q, 0.0001F) == CONTROL_OK);
    double f64OutputEnergy = 0.0;
    double f64InputEnergy = 0.0;
    for (int iIndex = 0; iIndex < 20000; ++iIndex)
    {
        float f32Input =
            f32InputHz == 0.0F
                ? 1.0F
                : (float)sin(6.283185307179586 * f32InputHz * iIndex * (double)0.0001F);
        float f32Output;
        TEST_CHECK(stepBiquadF32(&stState, f32Input, &f32Output) == CONTROL_OK);
        if (iIndex >= 10000)
        {
            f64OutputEnergy += (double)f32Output * f32Output;
            f64InputEnergy += (double)f32Input * f32Input;
        }
    }
    double f64Gain = sqrt(f64OutputEnergy / f64InputEnergy);
    TEST_CHECK(fabs(f64Gain - f64Expected) <= f64Tolerance);
    if (iKind == 3)
    {
        printf("notch center=%g Hz Q=%g input=%g Hz gain=%.9g attenuation=%.3f dB\n",
               (double)f32CenterHz, (double)f32Q, (double)f32InputHz, f64Gain,
               20.0 * log10(f64Gain));
    }
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkReference() == EXIT_SUCCESS);
    TEST_CHECK(checkGain(0, 100.0F, 0.70710678F, 100.0F, sqrt(0.5), 0.001) == EXIT_SUCCESS);
    TEST_CHECK(checkGain(1, 100.0F, 0.70710678F, 0.0F, 0.0, 1e-4) == EXIT_SUCCESS);
    TEST_CHECK(checkGain(2, 100.0F, 2.0F, 100.0F, 1.0, 0.001) == EXIT_SUCCESS);
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        for (int iQuality = 0; iQuality < 2; ++iQuality)
        {
            float f32Q = iQuality == 0 ? 2.0F : 10.0F;
            for (int iFrequency = 0; iFrequency < 3; ++iFrequency)
            {
                float  f32Frequency = iFrequency == 0 ? 50.0F : (iFrequency == 1 ? 100.0F : 200.0F);
                double f64Ratio = tan(3.141592653589793 * f32Frequency * (double)0.0001F) /
                                  tan(3.141592653589793 * 100.0 * (double)0.0001F);
                double f64Real = 1.0 - f64Ratio * f64Ratio;
                double f64Numerator =
                    iKind == 0 ? 1.0
                               : (iKind == 1 ? f64Ratio * f64Ratio
                                             : (iKind == 2 ? f64Ratio / f32Q : fabs(f64Real)));
                double f64Expected = f64Numerator / hypot(f64Real, f64Ratio / f32Q);
                TEST_CHECK(checkGain(iKind, 100.0F, f32Q, f32Frequency, f64Expected, 0.002) ==
                           EXIT_SUCCESS);
            }
        }
    }
    for (int iCenter = 0; iCenter < 2; ++iCenter)
    {
        float f32Center = iCenter == 0 ? 100.0F : 120.0F;
        for (int iQuality = 0; iQuality < 2; ++iQuality)
        {
            float f32Q = iQuality == 0 ? 2.0F : 10.0F;
            TEST_CHECK(checkGain(3, f32Center, f32Q, 0.0F, 1.0, 0.001) == EXIT_SUCCESS);
            TEST_CHECK(checkGain(3, f32Center, f32Q, f32Center, 0.0, 0.001) == EXIT_SUCCESS);
            double f64Ratio = tan(3.141592653589793 * (2.0 * f32Center) * (double)0.0001F) /
                              tan(3.141592653589793 * f32Center * (double)0.0001F);
            double f64Real = 1.0 - f64Ratio * f64Ratio;
            double f64Expected = fabs(f64Real) / hypot(f64Real, f64Ratio / f32Q);
            TEST_CHECK(checkGain(3, f32Center, f32Q, 2.0F * f32Center, f64Expected, 0.001) ==
                       EXIT_SUCCESS);
        }
    }
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        f32BiquadState stState;
        f32BiquadState stOther;
        memset(&stState, 0xA5, sizeof(stState));
        TEST_CHECK(pfInit[iKind](&stState, 100.25F, 0.707F, 0.0001F) == CONTROL_OK);
        TEST_CHECK(pfInit[iKind](&stOther, 100.25F, 0.707F, 0.001F) == CONTROL_OK);
        TEST_CHECK(stState.f32A1 != stOther.f32A1);
        TEST_CHECK(fabsf(stState.f32A2) < 1.0F);
        TEST_CHECK(1.0 + stState.f32A1 + stState.f32A2 > 0.0);
        TEST_CHECK(1.0 - stState.f32A1 + stState.f32A2 > 0.0);
        float f32Output = 99.0F;
        TEST_CHECK(stepBiquadF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output == stState.f32B0);
        f32BiquadState stBefore;
        memcpy(&stBefore, &stState, sizeof(stState));
        TEST_CHECK(stepBiquadF32(&stState, NAN, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == stState.f32B0);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(pfInit[iKind](&stState, 500.0F, 1.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 1.0F, 0.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 1.0F, 1.0F, -0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, INFINITY, 1.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, FLT_MIN, 1.0F, 0.001F) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(pfInit[iKind](&stState, 100.0F, FLT_MAX, 0.001F) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(pfInit[iKind](NULL, 100.0F, 1.0F, 0.001F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepBiquadF32(&stState, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepBiquadF32(NULL, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(resetBiquadF32(NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(resetBiquadF32(&stState) == CONTROL_OK);
        TEST_CHECK(resetBiquadF32(&stState) == CONTROL_OK);
        TEST_CHECK(stState.f32Input1 == 0.0F && stState.f32Input2 == 0.0F &&
                   stState.f32Output1 == 0.0F && stState.f32Output2 == 0.0F);
        TEST_CHECK(stState.f32A1 == stBefore.f32A1);
        TEST_CHECK(stepBiquadF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output == stState.f32B0);
    }
    f32BiquadState stState;
    TEST_CHECK(initHighpassBiquadF32(&stState, 100.0F, 1.0F, 0.001F) == CONTROL_OK);
    float f32Output;
    TEST_CHECK(stepBiquadF32(&stState, FLT_MAX, &f32Output) == CONTROL_OK);
    f32BiquadState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f32Output = 99.0F;
    TEST_CHECK(stepBiquadF32(&stState, -FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 99.0F && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    return EXIT_SUCCESS;
}
