/*!
 * @file test_first_order.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Check bilinear filters against exact delays and independent analog responses.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "control/control_filter.h"

// Test support
#include "test_support.h"

static CONTROL_STATUS (*const pfInit[])(f32FirstOrderState*, float, float) = {
    initLowpassFirstOrderF32, initHighpassFirstOrderF32, initAllpassFirstOrderF32};

static int checkImpulseAndLifecycle(void)
{
    const float af32Expected[3][4] = {
        {0.5F, 0.5F, 0.0F, 0.0F}, {0.5F, -0.5F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F, 0.0F}};
    for (int iKind = 0; iKind < 3; ++iKind)
    {
        f32FirstOrderState stState;
        memset(&stState, 0xA5, sizeof(stState));
        TEST_CHECK(pfInit[iKind](&stState, 0.25F, 1.0F) == CONTROL_OK);
        f32FirstOrderState stOther = stState;
        for (int iSample = 0; iSample < 4; ++iSample)
        {
            float f32Output = 9.0F;
            TEST_CHECK(stepFirstOrderF32(&stState, iSample == 0 ? 1.0F : 0.0F, &f32Output) ==
                       CONTROL_OK);
            TEST_CHECK(checkNearF32(f32Output, af32Expected[iKind][iSample], 1e-6F, 0.0F));
        }
        float f32Output;
        TEST_CHECK(stepFirstOrderF32(&stOther, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(checkNearF32(f32Output, af32Expected[iKind][0], 1e-6F, 0.0F));
        TEST_CHECK(resetFirstOrderF32(&stState) == CONTROL_OK);
        TEST_CHECK(stepFirstOrderF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(checkNearF32(f32Output, af32Expected[iKind][0], 1e-6F, 0.0F));
    }
    f32FirstOrderState stState;
    TEST_CHECK(initLowpassFirstOrderF32(&stState, 0.25F, 1.0F) == CONTROL_OK);
    TEST_CHECK(seedFirstOrderF32(&stState, 2.0F, 2.0F) == CONTROL_OK);
    float f32Output;
    TEST_CHECK(stepFirstOrderF32(&stState, 2.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Output, 2.0F, 1e-6F, 0.0F));
    TEST_CHECK(resetFirstOrderF32(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}

static int checkResponses(void)
{
    const double af64Frequency[] = {0.0, 0.01, 0.07, 0.125, 0.2, 0.4, 0.5};
    for (int iKind = 0; iKind < 4; ++iKind)
    {
        for (int iFrequency = 0; iFrequency < 7; ++iFrequency)
        {
            f32FirstOrderState stFirst;
            f32BiquadState     stSecond;
            const float        f32Q = 0.70710678F;
            if (iKind < 3)
            {
                TEST_CHECK(pfInit[iKind](&stFirst, 0.125F, 1.0F) == CONTROL_OK);
            }
            else
            {
                TEST_CHECK(initAllpassBiquadF32(&stSecond, 0.125F, f32Q, 1.0F) == CONTROL_OK);
            }
            double f64Ratio =
                tan(3.141592653589793 * af64Frequency[iFrequency]) / tan(3.141592653589793 * 0.125);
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
                double f64B = f64Ratio / f32Q;
                double f64Denominator = f64A * f64A + f64B * f64B;
                f64Real = (f64A * f64A - f64B * f64B) / f64Denominator;
                f64Imaginary = -2.0 * f64A * f64B / f64Denominator;
            }
            for (int iSample = 0; iSample < 4096; ++iSample)
            {
                double         f64Angle = 6.283185307179586 * af64Frequency[iFrequency] * iSample;
                float          f32Output;
                CONTROL_STATUS eStatus =
                    iKind < 3 ? stepFirstOrderF32(&stFirst, (float)cos(f64Angle), &f32Output)
                              : stepBiquadF32(&stSecond, (float)cos(f64Angle), &f32Output);
                TEST_CHECK(eStatus == CONTROL_OK);
                if (iSample >= 1024)
                {
                    double f64Expected = f64Real * cos(f64Angle) - f64Imaginary * sin(f64Angle);
                    TEST_CHECK(checkNearF64(f32Output, f64Expected, 5e-6, 0.0));
                }
            }
        }
    }
    f32BiquadState stDelay;
    TEST_CHECK(initAllpassBiquadF32(&stDelay, 0.25F, 0.5F, 1.0F) == CONTROL_OK);
    for (int iSample = 0; iSample < 5; ++iSample)
    {
        float f32Output;
        TEST_CHECK(stepBiquadF32(&stDelay, iSample == 0 ? 1.0F : 0.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(checkNearF32(f32Output, iSample == 2 ? 1.0F : 0.0F, 1e-6F, 0.0F));
    }
    return EXIT_SUCCESS;
}

static int checkFailures(void)
{
    const float af32Invalid[] = {0.0F, -1.0F, 0.5F, INFINITY, NAN};
    for (int iKind = 0; iKind < 3; ++iKind)
    {
        f32FirstOrderState stState;
        TEST_CHECK(pfInit[iKind](&stState, 0.125F, 1.0F) == CONTROL_OK);
        f32FirstOrderState stSaved = stState;
        for (int iIndex = 0; iIndex < 5; ++iIndex)
        {
            TEST_CHECK(pfInit[iKind](&stState, af32Invalid[iIndex], 1.0F) ==
                       CONTROL_INVALID_ARGUMENT);
            TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
        }
        TEST_CHECK(pfInit[iKind](NULL, 0.125F, 1.0F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, 0.125F, 0.0F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(pfInit[iKind](&stState, FLT_MIN, 1.0F) == CONTROL_NUMERIC_ERROR);
        TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
        float f32Output = 17.0F;
        TEST_CHECK(stepFirstOrderF32(&stState, NAN, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFirstOrderF32(NULL, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(stepFirstOrderF32(&stState, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF32(&stState, INFINITY, 0.0F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF32(&stState, 0.0F, NAN) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(seedFirstOrderF32(NULL, 0.0F, 0.0F) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0 && f32Output == 17.0F);
    }
    f32FirstOrderState stOverflow;
    TEST_CHECK(initAllpassFirstOrderF32(&stOverflow, 0.01F, 1.0F) == CONTROL_OK);
    TEST_CHECK(seedFirstOrderF32(&stOverflow, FLT_MAX, FLT_MAX) == CONTROL_OK);
    f32FirstOrderState stSaved = stOverflow;
    float              f32Output = 17.0F;
    TEST_CHECK(stepFirstOrderF32(&stOverflow, -FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stOverflow, &stSaved, sizeof(stOverflow)) == 0 && f32Output == 17.0F);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkImpulseAndLifecycle() == EXIT_SUCCESS);
    TEST_CHECK(checkResponses() == EXIT_SUCCESS);
    TEST_CHECK(checkFailures() == EXIT_SUCCESS);
    return EXIT_SUCCESS;
}
