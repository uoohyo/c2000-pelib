/*!
 * @file test_first_order_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Check bilinear filters against exact delays and independent analog responses.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static CONTROL_STATUS (*const pfInit[])(f64FirstOrderState*, double, double) = {
    initLowpassFirstOrderF64, initHighpassFirstOrderF64, initAllpassFirstOrderF64};

static int checkImpulseAndLifecycle(void)
{
    const double af64Expected[3][4] = {
        {0.5, 0.5, 0.0, 0.0}, {0.5, -0.5, 0.0, 0.0}, {0.0, 1.0, 0.0, 0.0}};
    for (int iKind = 0; iKind < 3; ++iKind)
    {
        f64FirstOrderState stState;
        memset(&stState, 0xA5, sizeof(stState));
        TEST_CHECK(pfInit[iKind](&stState, 0.25, 1.0) == CONTROL_OK);
        f64FirstOrderState stOther = stState;
        for (int iSample = 0; iSample < 4; ++iSample)
        {
            double f64Output = 9.0;
            TEST_CHECK(stepFirstOrderF64(&stState, iSample == 0 ? 1.0 : 0.0, &f64Output) ==
                       CONTROL_OK);
            TEST_CHECK(checkNearF64(f64Output, af64Expected[iKind][iSample], 1e-13, 0.0));
        }
        double f64Output;
        TEST_CHECK(stepFirstOrderF64(&stOther, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(checkNearF64(f64Output, af64Expected[iKind][0], 1e-13, 0.0));
        TEST_CHECK(resetFirstOrderF64(&stState) == CONTROL_OK);
        TEST_CHECK(stepFirstOrderF64(&stState, 1.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(checkNearF64(f64Output, af64Expected[iKind][0], 1e-13, 0.0));
    }
    f64FirstOrderState stState;
    TEST_CHECK(initLowpassFirstOrderF64(&stState, 0.25, 1.0) == CONTROL_OK);
    TEST_CHECK(seedFirstOrderF64(&stState, 2.0, 2.0) == CONTROL_OK);
    double f64Output;
    TEST_CHECK(stepFirstOrderF64(&stState, 2.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Output, 2.0, 1e-13, 0.0));
    TEST_CHECK(resetFirstOrderF64(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}

static int checkResponses(void)
{
    const int aiFrequency[] = {0, 10, 70, 125, 200, 400, 500};
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        for (int iFrequency = 0; iFrequency < 7; ++iFrequency)
        {
            f64FirstOrderState stFirst;
            f64BiquadState     stSecond;
            const double       f64Q = 0.70710678;
            if (iKind < 3)
            {
                TEST_CHECK(pfInit[iKind](&stFirst, 0.125, 1.0) == CONTROL_OK);
            }
            else
            {
                TEST_CHECK(initAllpassBiquadF64(&stSecond, 0.125, f64Q, 1.0) == CONTROL_OK);
            }
            double f64Ratio = tan(3.141592653589793 * (aiFrequency[iFrequency] / 1000.0)) /
                              tan(3.141592653589793 * 0.125);
            double f64Real = 1.0 / (1.0 + f64Ratio * f64Ratio);
            double f64Imaginary = -f64Ratio * f64Real;
            if (iKind == 1)
            {
                f64Real = 1.0 - f64Real;
                f64Imaginary = -f64Imaginary;
            }
            else if (iKind == 2)
            {
                f64Real = 2.0 * f64Real - 1.0;
                f64Imaginary *= 2.0;
            }
            else if (iKind == 3)
            {
                double f64A = 1.0 - f64Ratio * f64Ratio;
                double f64B = f64Ratio / f64Q;
                double f64Denominator = f64A * f64A + f64B * f64B;
                f64Real = (f64A * f64A - f64B * f64B) / f64Denominator;
                f64Imaginary = -2.0 * f64A * f64B / f64Denominator;
            }
            for (int iSample = 0; iSample < 4096; ++iSample)
            {
                double f64Angle =
                    6.283185307179586 * ((aiFrequency[iFrequency] * iSample) % 1000) / 1000.0;
                double         f64Output;
                CONTROL_STATUS eStatus =
                    iKind < 3 ? stepFirstOrderF64(&stFirst, (double)cos(f64Angle), &f64Output)
                              : stepBiquadF64(&stSecond, (double)cos(f64Angle), &f64Output);
                TEST_CHECK(eStatus == CONTROL_OK);
                if (iSample >= 1024)
                {
                    double f64Expected = f64Real * cos(f64Angle) - f64Imaginary * sin(f64Angle);
                    TEST_CHECK(checkNearF64(f64Output, f64Expected, 1e-12, 0.0));
                }
            }
        }
    }
    f64BiquadState stDelay;
    TEST_CHECK(initAllpassBiquadF64(&stDelay, 0.25, 0.5, 1.0) == CONTROL_OK);
    for (int iSample = 0; iSample < 5; ++iSample)
    {
        double f64Output;
        TEST_CHECK(stepBiquadF64(&stDelay, iSample == 0 ? 1.0 : 0.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(checkNearF64(f64Output, iSample == 2 ? 1.0 : 0.0, 1e-13, 0.0));
    }
    return EXIT_SUCCESS;
}

static int checkFailures(void)
{
    const double af64Invalid[] = {0.0, -1.0, 0.5, INFINITY, NAN};
    for (int iKind = 0; iKind < 3; ++iKind)
    {
        f64FirstOrderState stState;
        TEST_CHECK(pfInit[iKind](&stState, 0.125, 1.0) == CONTROL_OK);
        f64FirstOrderState stSaved = stState;
        for (int iIndex = 0; iIndex < 5; ++iIndex)
        {
            TEST_CHECK(pfInit[iKind](&stState, af64Invalid[iIndex], 1.0) ==
                       CONTROL_INVALID_ARGUMENT);
            TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
        }
        TEST_CHECK(pfInit[iKind](NULL, 0.125, 1.0) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 0.125, 0.0) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, DBL_MIN, 1.0) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
        double f64Output = 17.0;
        TEST_CHECK(stepFirstOrderF64(&stState, NAN, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFirstOrderF64(NULL, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFirstOrderF64(&stState, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF64(&stState, INFINITY, 0.0) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF64(&stState, 0.0, NAN) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF64(NULL, 0.0, 0.0) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0 && f64Output == 17.0);
    }
    f64FirstOrderState stOverflow;
    TEST_CHECK(initAllpassFirstOrderF64(&stOverflow, 0.01, 1.0) == CONTROL_OK);
    TEST_CHECK(seedFirstOrderF64(&stOverflow, DBL_MAX, DBL_MAX) == CONTROL_OK);
    f64FirstOrderState stSaved = stOverflow;
    double             f64Output = 17.0;
    TEST_CHECK(stepFirstOrderF64(&stOverflow, -DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stOverflow, &stSaved, sizeof(stOverflow)) == 0 && f64Output == 17.0);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkImpulseAndLifecycle() == EXIT_SUCCESS);
    TEST_CHECK(checkResponses() == EXIT_SUCCESS);
    TEST_CHECK(checkFailures() == EXIT_SUCCESS);
    return EXIT_SUCCESS;
}
