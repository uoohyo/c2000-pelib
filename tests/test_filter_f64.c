/*!
 * @file test_filter_f64.c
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
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static CONTROL_STATUS (*const pfInit[])(f64BiquadState*, double, double, double) = {
    initLowpassBiquadF64, initHighpassBiquadF64, initBandpassBiquadF64, initNotchBiquadF64};

static int checkGain(int iKind, double f64CenterHz, double f64Q, double f64InputHz,
                     double f64Expected, double f64Tolerance)
{
    f64BiquadState stState;
    TEST_CHECK(pfInit[iKind](&stState, f64CenterHz, f64Q, 0.0001) == CONTROL_OK);
    double f64OutputEnergy = 0.0;
    double f64InputEnergy = 0.0;
    for (int iIndex = 0; iIndex < 20000; ++iIndex)
    {
        double f64Input =
            f64InputHz == 0.0
                ? 1.0
                : (double)sin(6.283185307179586 * f64InputHz * iIndex * (double)0.0001);
        double f64Output;
        TEST_CHECK(stepBiquadF64(&stState, f64Input, &f64Output) == CONTROL_OK);
        if (iIndex >= 10000)
        {
            f64OutputEnergy += (double)f64Output * f64Output;
            f64InputEnergy += (double)f64Input * f64Input;
        }
    }
    double f64Gain = sqrt(f64OutputEnergy / f64InputEnergy);
    TEST_CHECK(fabs(f64Gain - f64Expected) <= f64Tolerance);
    if (iKind == 3)
    {
        printf("notch center=%g Hz Q=%g input=%g Hz gain=%.9g attenuation=%.3f dB\n",
               (double)f64CenterHz, (double)f64Q, (double)f64InputHz, f64Gain,
               20.0 * log10(f64Gain));
    }
    return EXIT_SUCCESS;
}

static int checkImpulse(void)
{
    const double af64Expected[4][6] = {
        {1.0 / 3.0, 2.0 / 3.0, 2.0 / 9.0, -2.0 / 9.0, -2.0 / 27.0, 2.0 / 27.0},
        {1.0 / 3.0, -2.0 / 3.0, 2.0 / 9.0, 2.0 / 9.0, -2.0 / 27.0, -2.0 / 27.0},
        {1.0 / 3.0, 0.0, -4.0 / 9.0, 0.0, 4.0 / 27.0, 0.0},
        {2.0 / 3.0, 0.0, 4.0 / 9.0, 0.0, -4.0 / 27.0, 0.0}};
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        f64BiquadState stState;
        TEST_CHECK(pfInit[iKind](&stState, 0.25, 1.0, 1.0) == CONTROL_OK);
        for (int iSample = 0; iSample < 6; ++iSample)
        {
            double f64Output;
            TEST_CHECK(stepBiquadF64(&stState, iSample == 0 ? 1.0 : 0.0, &f64Output) == CONTROL_OK);
            TEST_CHECK(checkNearF64(f64Output, af64Expected[iKind][iSample], 2e-15, 0.0));
        }
    }
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkImpulse() == EXIT_SUCCESS);
    TEST_CHECK(checkGain(0, 100.0, 0.70710678, 100.0, sqrt(0.5), 0.001) == EXIT_SUCCESS);
    TEST_CHECK(checkGain(1, 100.0, 0.70710678, 0.0, 0.0, 1e-4) == EXIT_SUCCESS);
    TEST_CHECK(checkGain(2, 100.0, 2.0, 100.0, 1.0, 0.001) == EXIT_SUCCESS);
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        for (int iQuality = 0; iQuality < 2; ++iQuality)
        {
            double f64Q = iQuality == 0 ? 2.0 : 10.0;
            for (int iFrequency = 0; iFrequency < 3; ++iFrequency)
            {
                double f64Frequency = iFrequency == 0 ? 50.0 : (iFrequency == 1 ? 100.0 : 200.0);
                double f64Ratio = tan(3.141592653589793 * f64Frequency * (double)0.0001) /
                                  tan(3.141592653589793 * 100.0 * (double)0.0001);
                double f64Real = 1.0 - f64Ratio * f64Ratio;
                double f64Numerator =
                    iKind == 0 ? 1.0
                               : (iKind == 1 ? f64Ratio * f64Ratio
                                             : (iKind == 2 ? f64Ratio / f64Q : fabs(f64Real)));
                double f64Expected = f64Numerator / hypot(f64Real, f64Ratio / f64Q);
                TEST_CHECK(checkGain(iKind, 100.0, f64Q, f64Frequency, f64Expected, 0.002) ==
                           EXIT_SUCCESS);
            }
        }
    }
    for (int iCenter = 0; iCenter < 2; ++iCenter)
    {
        double f64Center = iCenter == 0 ? 100.0 : 120.0;
        for (int iQuality = 0; iQuality < 2; ++iQuality)
        {
            double f64Q = iQuality == 0 ? 2.0 : 10.0;
            TEST_CHECK(checkGain(3, f64Center, f64Q, 0.0, 1.0, 0.001) == EXIT_SUCCESS);
            TEST_CHECK(checkGain(3, f64Center, f64Q, f64Center, 0.0, 0.001) == EXIT_SUCCESS);
            double f64Ratio = tan(3.141592653589793 * (2.0 * f64Center) * (double)0.0001) /
                              tan(3.141592653589793 * f64Center * (double)0.0001);
            double f64Real = 1.0 - f64Ratio * f64Ratio;
            double f64Expected = fabs(f64Real) / hypot(f64Real, f64Ratio / f64Q);
            TEST_CHECK(checkGain(3, f64Center, f64Q, 2.0 * f64Center, f64Expected, 0.001) ==
                       EXIT_SUCCESS);
        }
    }
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        f64BiquadState stState;
        f64BiquadState stOther;
        memset(&stState, 0xA5, sizeof(stState));
        TEST_CHECK(pfInit[iKind](&stState, 100.25, 0.707, 0.0001) == CONTROL_OK);
        TEST_CHECK(pfInit[iKind](&stOther, 100.25, 0.707, 0.001) == CONTROL_OK);
        TEST_CHECK(stState.f64A1 != stOther.f64A1);
        TEST_CHECK(fabs(stState.f64A2) < 1.0);
        TEST_CHECK(1.0 + stState.f64A1 + stState.f64A2 > 0.0);
        TEST_CHECK(1.0 - stState.f64A1 + stState.f64A2 > 0.0);
        double f64Output = 99.0;
        TEST_CHECK(stepBiquadF64(&stState, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output == stState.f64B0);
        f64BiquadState stBefore;
        memcpy(&stBefore, &stState, sizeof(stState));
        TEST_CHECK(stepBiquadF64(&stState, NAN, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == stState.f64B0);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(pfInit[iKind](&stState, 500.0, 1.0, 0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 1.0, 0.0, 0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 1.0, 1.0, -0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, INFINITY, 1.0, 0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, DBL_MIN, 1.0, 0.001) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(pfInit[iKind](&stState, 100.0, DBL_MAX, 0.001) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(memcmp(&stBefore, &stState, sizeof(stState)) == 0);
        TEST_CHECK(pfInit[iKind](NULL, 100.0, 1.0, 0.001) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepBiquadF64(&stState, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepBiquadF64(NULL, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(resetBiquadF64(NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(resetBiquadF64(&stState) == CONTROL_OK);
        TEST_CHECK(resetBiquadF64(&stState) == CONTROL_OK);
        TEST_CHECK(stState.f64Input1 == 0.0 && stState.f64Input2 == 0.0 &&
                   stState.f64Output1 == 0.0 && stState.f64Output2 == 0.0);
        TEST_CHECK(stState.f64A1 == stBefore.f64A1);
        TEST_CHECK(stepBiquadF64(&stState, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output == stState.f64B0);
    }
    f64BiquadState stState;
    TEST_CHECK(initHighpassBiquadF64(&stState, 100.0, 1.0, 0.001) == CONTROL_OK);
    double f64Output;
    TEST_CHECK(stepBiquadF64(&stState, DBL_MAX, &f64Output) == CONTROL_OK);
    f64BiquadState stBefore;
    memcpy(&stBefore, &stState, sizeof(stState));
    f64Output = 99.0;
    TEST_CHECK(stepBiquadF64(&stState, -DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 99.0 && memcmp(&stBefore, &stState, sizeof(stState)) == 0);
    return EXIT_SUCCESS;
}
