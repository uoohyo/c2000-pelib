/*!
 * @file test_biquad_design_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify band-edge response, custom coefficients, retuning, and warm starts.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static int checkCustomSection(void)
{
    const f64BiquadCoefficients stCoefficients = {2.0, 0.0, 0.0, -0.5, 0.0};
    const double                af64Impulse[] = {2.0, 1.0, 0.5, 0.25};
    f64BiquadState              stState;
    TEST_CHECK(initBiquadCoefficientsF64(&stState, &stCoefficients) == CONTROL_OK);
    for (int iSample = 0; iSample < 4; ++iSample)
    {
        double f64Output;
        TEST_CHECK(stepBiquadF64(&stState, iSample == 0 ? 1.0 : 0.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output == af64Impulse[iSample]);
    }
    const f64BiquadHistory stHistory = {0.0, 0.0, 0.25, 0.5};
    f64BiquadState         stResumed;
    TEST_CHECK(initBiquadCoefficientsF64(&stResumed, &stCoefficients) == CONTROL_OK);
    TEST_CHECK(seedBiquadF64(&stResumed, &stHistory) == CONTROL_OK);
    double f64Output;
    TEST_CHECK(stepBiquadF64(&stResumed, 0.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 0.125);
    const f64BiquadCoefficients stRetuned = {3.0, 0.0, 0.0, -0.25, 0.0};
    TEST_CHECK(updateBiquadCoefficientsF64(&stState, &stRetuned) == CONTROL_OK);
    TEST_CHECK(stepBiquadF64(&stState, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 3.0625);
    TEST_CHECK(initBiquadCoefficientsF64(&stState, &stRetuned) == CONTROL_OK);
    TEST_CHECK(stepBiquadF64(&stState, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 3.0);
    return EXIT_SUCCESS;
}

static int checkEdges(void)
{
    const double af64Edges[][2] = {{0.05, 0.2}, {0.1, 0.11}, {0.01, 0.4}};
    for (int iBand = 0; iBand < 3; ++iBand)
    {
        double       f64Lower = tan(3.141592653589793 * af64Edges[iBand][0]);
        double       f64Upper = tan(3.141592653589793 * af64Edges[iBand][1]);
        double       f64Center = atan(sqrt(f64Lower * f64Upper)) / 3.141592653589793;
        const double af64Frequency[] = {0.0, af64Edges[iBand][0], f64Center, af64Edges[iBand][1],
                                        0.5};
        for (int iKind = 0; iKind < 2; ++iKind)
        {
            for (int iFrequency = 0; iFrequency < 5; ++iFrequency)
            {
                f64BiquadState stState;
                CONTROL_STATUS eStatus = iKind == 0
                                             ? initBandpassEdgesF64(&stState, af64Edges[iBand][0],
                                                                    af64Edges[iBand][1], 1.0)
                                             : initBandstopEdgesF64(&stState, af64Edges[iBand][0],
                                                                    af64Edges[iBand][1], 1.0);
                TEST_CHECK(eStatus == CONTROL_OK);
                double f64InputEnergy = 0.0;
                double f64OutputEnergy = 0.0;
                for (int iSample = 0; iSample < 16000; ++iSample)
                {
                    double f64Input =
                        (double)cos(6.283185307179586 * af64Frequency[iFrequency] * iSample);
                    double f64Output;
                    TEST_CHECK(stepBiquadF64(&stState, f64Input, &f64Output) == CONTROL_OK);
                    if (iSample >= 8000)
                    {
                        f64InputEnergy += (double)f64Input * f64Input;
                        f64OutputEnergy += (double)f64Output * f64Output;
                    }
                }
                double f64Expected = (iFrequency == 1 || iFrequency == 3)
                                         ? sqrt(0.5)
                                         : ((iFrequency == 2) == (iKind == 0) ? 1.0 : 0.0);
                TEST_CHECK(
                    checkNearF64(sqrt(f64OutputEnergy / f64InputEnergy), f64Expected, 0.001, 0.0));
            }
        }
    }
    return EXIT_SUCCESS;
}

static int checkFailures(void)
{
    f64BiquadState stState;
    TEST_CHECK(initLowpassBiquadF64(&stState, 0.1, 1.0, 1.0) == CONTROL_OK);
    double f64Output;
    TEST_CHECK(stepBiquadF64(&stState, 1.0, &f64Output) == CONTROL_OK);
    const f64BiquadState  stSaved = stState;
    f64BiquadCoefficients stBad = {1.0, 0.0, 0.0, -2.0, 1.0};
    TEST_CHECK(initBiquadCoefficientsF64(&stState, &stBad) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(updateBiquadCoefficientsF64(&stState, &stBad) == CONTROL_NUMERIC_ERROR);
    stBad.f64B0 = NAN;
    TEST_CHECK(initBiquadCoefficientsF64(&stState, &stBad) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateBiquadCoefficientsF64(NULL, &stBad) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBiquadCoefficientsF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    const f64BiquadHistory stBadHistory = {0.0, INFINITY, 0.0, 0.0};
    TEST_CHECK(seedBiquadF64(&stState, &stBadHistory) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedBiquadF64(NULL, &stBadHistory) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedBiquadF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF64(&stState, 0.2, 0.1, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF64(&stState, 0.1, 0.1, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF64(&stState, 0.0, 0.1, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF64(&stState, 0.1, 0.5, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF64(NULL, 0.1, 0.2, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF64(&stState, NAN, 0.2, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF64(&stState, 0.1, INFINITY, 1.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF64(&stState, 0.1, 0.2, 0.0) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF64(&stState, DBL_MIN, DBL_MIN * 2.0, 1.0) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkCustomSection() == EXIT_SUCCESS);
    TEST_CHECK(checkEdges() == EXIT_SUCCESS);
    TEST_CHECK(checkFailures() == EXIT_SUCCESS);
    return EXIT_SUCCESS;
}
