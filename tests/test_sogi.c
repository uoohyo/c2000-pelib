/*!
 * @file test_sogi.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate SOGI amplitude, phase, DC, reference model, and history preservation.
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

static int checkTone(float f32Frequency, float f32SampleRate, float f32Gain)
{
    f32SogiConfig stConfig = {f32Frequency, f32Gain, 1.0F / f32SampleRate};
    f32SogiState  stState;
    TEST_CHECK(initSogiF32(&stState, &stConfig) == CONTROL_OK);
    int           iSamples = (int)lround(20.0 / ((double)f32Frequency * stConfig.f32SampleTimeSec));
    int           iStart = (int)lround(15.0 / ((double)f32Frequency * stConfig.f32SampleTimeSec));
    double        f64SinSin = 0.0;
    double        f64CosCos = 0.0;
    double        f64SinCos = 0.0;
    double        f64DSin = 0.0;
    double        f64DCos = 0.0;
    double        f64QSin = 0.0;
    double        f64QCos = 0.0;
    f32SogiOutput stOutput;
    for (int iIndex = 0; iIndex < iSamples; ++iIndex)
    {
        double f64Angle = 6.283185307179586 * f32Frequency * iIndex * stConfig.f32SampleTimeSec;
        double f64Sin = sin(f64Angle);
        double f64Cos = cos(f64Angle);
        TEST_CHECK(stepSogiF32(&stState, (float)f64Sin, &stOutput) == CONTROL_OK);
        if (iIndex >= iStart)
        {
            f64SinSin += f64Sin * f64Sin;
            f64CosCos += f64Cos * f64Cos;
            f64SinCos += f64Sin * f64Cos;
            f64DSin += stOutput.f32InPhase * f64Sin;
            f64DCos += stOutput.f32InPhase * f64Cos;
            f64QSin += stOutput.f32Quadrature * f64Sin;
            f64QCos += stOutput.f32Quadrature * f64Cos;
        }
    }
    double f64Determinant = f64SinSin * f64CosCos - f64SinCos * f64SinCos;
    double f64DSine = (f64DSin * f64CosCos - f64DCos * f64SinCos) / f64Determinant;
    double f64DCosine = (f64DCos * f64SinSin - f64DSin * f64SinCos) / f64Determinant;
    double f64QSine = (f64QSin * f64CosCos - f64QCos * f64SinCos) / f64Determinant;
    double f64QCosine = (f64QCos * f64SinSin - f64QSin * f64SinCos) / f64Determinant;
    double f64Phase = atan2(f64QCosine, f64QSine) - atan2(f64DCosine, f64DSine);
    TEST_CHECK(fabs(hypot(f64DSine, f64DCosine) - 1.0) <= 0.001);
    TEST_CHECK(fabs(hypot(f64QSine, f64QCosine) - 1.0) <= 0.001);
    TEST_CHECK(fabs(f64Phase + 1.5707963267948966) <= 0.001745329252);
    TEST_CHECK(resetSogiF32(&stState) == CONTROL_OK);
    for (int iIndex = 0; iIndex < iSamples; ++iIndex)
    {
        TEST_CHECK(stepSogiF32(&stState, 1.0F, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(fabsf(stOutput.f32InPhase) < 0.001F);
    TEST_CHECK(checkNearF32(stOutput.f32Quadrature, f32Gain, 0.001F, 0.001F));
    return EXIT_SUCCESS;
}

static int checkReference(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/sogi_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char pcHeader[128];
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstFile) != NULL);
    f32SogiConfig stConfig = {50.0F, 1.41421356237F, 0.0001F};
    f32SogiState  stState;
    TEST_CHECK(initSogiF32(&stState, &stConfig) == CONTROL_OK);
    int    iRows = 0;
    float  f32Input;
    double f64D;
    double f64Q;
    while (fscanf(pstFile, "%f,%lf,%lf", &f32Input, &f64D, &f64Q) == 3)
    {
        f32SogiOutput stOutput;
        TEST_CHECK(stepSogiF32(&stState, f32Input, &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stOutput.f32InPhase, (float)f64D, 2e-4F, 2e-4F));
        TEST_CHECK(checkNearF32(stOutput.f32Quadrature, (float)f64Q, 2e-4F, 2e-4F));
        ++iRows;
    }
    TEST_CHECK(feof(pstFile) && iRows == 2048);
    TEST_CHECK(fclose(pstFile) == 0);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkReference() == EXIT_SUCCESS);
    const float f32Rates[] = {5000.0F, 10000.0F, 20000.0F};
    const float f32Gains[] = {0.5F, 1.41421356237F, 2.0F};
    for (int iFrequency = 0; iFrequency < 2; ++iFrequency)
    {
        for (int iRate = 0; iRate < 3; ++iRate)
        {
            for (int iGain = 0; iGain < 3; ++iGain)
            {
                TEST_CHECK(checkTone(iFrequency == 0 ? 50.0F : 60.0F, f32Rates[iRate],
                                     f32Gains[iGain]) == EXIT_SUCCESS);
            }
        }
    }
    f32SogiConfig stConfig = {50.0F, 1.41421356237F, 0.0001F};
    f32SogiState  stState;
    f32SogiState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initSogiF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiF32(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f32GainK = 0.5F;
    f32SogiOutput stOutput;
    f32SogiOutput stOtherOutput;
    for (int iIndex = 0; iIndex < 50; ++iIndex)
    {
        TEST_CHECK(stepSogiF32(&stState, 1.0F, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiF32(&stOther, 1.0F, &stOtherOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f32InPhase == stOtherOutput.f32InPhase);
        TEST_CHECK(stOutput.f32Quadrature == stOtherOutput.f32Quadrature);
    }
    f32SogiState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f32SogiOutput stOutputBefore = stOutput;
    TEST_CHECK(stepSogiF32(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF32(&stState, INFINITY, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF32(&stState, -INFINITY, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(updateSogiFrequencyF32(NULL, 55.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF32(&stState, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF32(&stState, 0.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF32(&stState, 6000.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(updateSogiFrequencyF32(&stState, 55.0F) == CONTROL_OK);
    TEST_CHECK(stState.f32Input1 == stBefore.f32Input1 && stState.f32Input2 == stBefore.f32Input2);
    TEST_CHECK(stState.f32InPhase1 == stBefore.f32InPhase1 &&
               stState.f32InPhase2 == stBefore.f32InPhase2);
    TEST_CHECK(stState.f32Quadrature1 == stBefore.f32Quadrature1 &&
               stState.f32Quadrature2 == stBefore.f32Quadrature2);
    memcpy(&stBefore, &stState, sizeof(stState));
    TEST_CHECK(updateSogiFrequencyF32(&stState, FLT_MIN) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    const f32SogiConfig stInvalid[] = {{0.0F, 1.0F, 0.001F},
                                       {500.0F, 1.0F, 0.001F},
                                       {50.0F, 0.0F, 0.001F},
                                       {50.0F, 1.0F, -1.0F},
                                       {NAN, 1.0F, 0.001F}};
    for (int iIndex = 0; iIndex < 5; ++iIndex)
    {
        TEST_CHECK(initSogiF32(&stState, &stInvalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(initSogiF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF32(NULL, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiF32(&stState) == CONTROL_OK);
    TEST_CHECK(resetSogiF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepSogiF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32InPhase == 0.0F && stOutput.f32Quadrature == 0.0F);
    TEST_CHECK(stepSogiF32(&stState, FLT_MAX, &stOutput) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSogiF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    return EXIT_SUCCESS;
}
