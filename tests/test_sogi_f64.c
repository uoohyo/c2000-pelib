/*!
 * @file test_sogi_f64.c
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
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static int checkTone(double f64Frequency, double f64SampleRate, double f64Gain)
{
    f64SogiConfig stConfig = {f64Frequency, f64Gain, 1.0 / f64SampleRate};
    f64SogiState  stState;
    TEST_CHECK(initSogiF64(&stState, &stConfig) == CONTROL_OK);
    int           iSamples = (int)lround(20.0 / ((double)f64Frequency * stConfig.f64SampleTimeSec));
    int           iStart = (int)lround(15.0 / ((double)f64Frequency * stConfig.f64SampleTimeSec));
    double        f64SinSin = 0.0;
    double        f64CosCos = 0.0;
    double        f64SinCos = 0.0;
    double        f64DSin = 0.0;
    double        f64DCos = 0.0;
    double        f64QSin = 0.0;
    double        f64QCos = 0.0;
    f64SogiOutput stOutput;
    for (int iIndex = 0; iIndex < iSamples; ++iIndex)
    {
        double f64Angle = 6.283185307179586 * f64Frequency * iIndex * stConfig.f64SampleTimeSec;
        double f64Sin = sin(f64Angle);
        double f64Cos = cos(f64Angle);
        TEST_CHECK(stepSogiF64(&stState, (double)f64Sin, &stOutput) == CONTROL_OK);
        if (iIndex >= iStart)
        {
            f64SinSin += f64Sin * f64Sin;
            f64CosCos += f64Cos * f64Cos;
            f64SinCos += f64Sin * f64Cos;
            f64DSin += stOutput.f64InPhase * f64Sin;
            f64DCos += stOutput.f64InPhase * f64Cos;
            f64QSin += stOutput.f64Quadrature * f64Sin;
            f64QCos += stOutput.f64Quadrature * f64Cos;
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
    TEST_CHECK(resetSogiF64(&stState) == CONTROL_OK);
    for (int iIndex = 0; iIndex < iSamples; ++iIndex)
    {
        TEST_CHECK(stepSogiF64(&stState, 1.0, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(fabs(stOutput.f64InPhase) < 0.001);
    TEST_CHECK(checkNearF64(stOutput.f64Quadrature, f64Gain, 0.001, 0.001));
    return EXIT_SUCCESS;
}

int main(void)
{
    const f64SogiConfig stImpulseConfig = {0.25, 1.0, 1.0};
    f64SogiState        stImpulse;
    const double        af64D[] = {1.0 / 3.0, 0.0, -4.0 / 9.0, 0.0, 4.0 / 27.0};
    const double        af64Q[] = {1.0 / 3.0, 2.0 / 3.0, 2.0 / 9.0, -2.0 / 9.0, -2.0 / 27.0};
    TEST_CHECK(initSogiF64(&stImpulse, &stImpulseConfig) == CONTROL_OK);
    for (int iSample = 0; iSample < 5; ++iSample)
    {
        f64SogiOutput stResponse;
        TEST_CHECK(stepSogiF64(&stImpulse, iSample == 0 ? 1.0 : 0.0, &stResponse) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stResponse.f64InPhase, af64D[iSample], 2e-15, 0.0));
        TEST_CHECK(checkNearF64(stResponse.f64Quadrature, af64Q[iSample], 2e-15, 0.0));
    }
    const double f64Rates[] = {5000.0, 10000.0, 20000.0};
    const double f64Gains[] = {0.5, 1.41421356237, 2.0};
    for (int iFrequency = 0; iFrequency < 2; ++iFrequency)
    {
        for (int iRate = 0; iRate < 3; ++iRate)
        {
            for (int iGain = 0; iGain < 3; ++iGain)
            {
                TEST_CHECK(checkTone(iFrequency == 0 ? 50.0 : 60.0, f64Rates[iRate],
                                     f64Gains[iGain]) == EXIT_SUCCESS);
            }
        }
    }
    f64SogiConfig stConfig = {50.0, 1.41421356237, 0.0001};
    f64SogiState  stState;
    f64SogiState  stOther;
    memset(&stState, 0xA5, sizeof(stState));
    memset(&stOther, 0x5A, sizeof(stOther));
    TEST_CHECK(initSogiF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(initSogiF64(&stOther, &stConfig) == CONTROL_OK);
    stConfig.f64GainK = 0.5;
    f64SogiOutput stOutput;
    f64SogiOutput stOtherOutput;
    for (int iIndex = 0; iIndex < 50; ++iIndex)
    {
        TEST_CHECK(stepSogiF64(&stState, 1.0, &stOutput) == CONTROL_OK);
        TEST_CHECK(stepSogiF64(&stOther, 1.0, &stOtherOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f64InPhase == stOtherOutput.f64InPhase);
        TEST_CHECK(stOutput.f64Quadrature == stOtherOutput.f64Quadrature);
    }
    f64SogiState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f64SogiOutput stOutputBefore = stOutput;
    TEST_CHECK(stepSogiF64(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF64(&stState, INFINITY, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF64(&stState, -INFINITY, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    TEST_CHECK(updateSogiFrequencyF64(NULL, 55.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF64(&stState, NAN) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF64(&stState, 0.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateSogiFrequencyF64(&stState, 6000.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(updateSogiFrequencyF64(&stState, 55.0) == CONTROL_OK);
    TEST_CHECK(stState.f64Input1 == stBefore.f64Input1 && stState.f64Input2 == stBefore.f64Input2);
    TEST_CHECK(stState.f64InPhase1 == stBefore.f64InPhase1 &&
               stState.f64InPhase2 == stBefore.f64InPhase2);
    TEST_CHECK(stState.f64Quadrature1 == stBefore.f64Quadrature1 &&
               stState.f64Quadrature2 == stBefore.f64Quadrature2);
    memcpy(&stBefore, &stState, sizeof(stState));
    TEST_CHECK(updateSogiFrequencyF64(&stState, DBL_MIN) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    const f64SogiConfig stInvalid[] = {{0.0, 1.0, 0.001},
                                       {500.0, 1.0, 0.001},
                                       {50.0, 0.0, 0.001},
                                       {50.0, 1.0, -1.0},
                                       {NAN, 1.0, 0.001}};
    for (int iIndex = 0; iIndex < 5; ++iIndex)
    {
        TEST_CHECK(initSogiF64(&stState, &stInvalid[iIndex]) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    }
    TEST_CHECK(initSogiF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initSogiF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF64(NULL, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepSogiF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetSogiF64(&stState) == CONTROL_OK);
    TEST_CHECK(resetSogiF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepSogiF64(&stState, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64InPhase == 0.0 && stOutput.f64Quadrature == 0.0);
    TEST_CHECK(stepSogiF64(&stState, DBL_MAX, &stOutput) == CONTROL_OK);
    memcpy(&stBefore, &stState, sizeof(stState));
    stOutputBefore = stOutput;
    TEST_CHECK(stepSogiF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    return EXIT_SUCCESS;
}
