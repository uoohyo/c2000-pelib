/*!
 * @file test_biquad_design.c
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
    const f32BiquadCoefficients stCoefficients = {2.0F, 0.0F, 0.0F, -0.5F, 0.0F};
    const float                 af32Impulse[] = {2.0F, 1.0F, 0.5F, 0.25F};
    f32BiquadState              stState;
    TEST_CHECK(initBiquadCoefficientsF32(&stState, &stCoefficients) == CONTROL_OK);
    for (int iSample = 0; iSample < 4; ++iSample)
    {
        float f32Output;
        TEST_CHECK(stepBiquadF32(&stState, iSample == 0 ? 1.0F : 0.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output == af32Impulse[iSample]);
    }
    const f32BiquadHistory stHistory = {0.0F, 0.0F, 0.25F, 0.5F};
    f32BiquadState         stResumed;
    TEST_CHECK(initBiquadCoefficientsF32(&stResumed, &stCoefficients) == CONTROL_OK);
    TEST_CHECK(seedBiquadF32(&stResumed, &stHistory) == CONTROL_OK);
    float f32Output;
    TEST_CHECK(stepBiquadF32(&stResumed, 0.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 0.125F);
    const f32BiquadCoefficients stRetuned = {3.0F, 0.0F, 0.0F, -0.25F, 0.0F};
    TEST_CHECK(updateBiquadCoefficientsF32(&stState, &stRetuned) == CONTROL_OK);
    TEST_CHECK(stepBiquadF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 3.0625F);
    TEST_CHECK(initBiquadCoefficientsF32(&stState, &stRetuned) == CONTROL_OK);
    TEST_CHECK(stepBiquadF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 3.0F);
    return EXIT_SUCCESS;
}

static int checkEdges(void)
{
    const float af32Edges[][2] = {{0.05F, 0.2F}, {0.1F, 0.11F}, {0.01F, 0.4F}};
    for (int iBand = 0; iBand < 3; ++iBand)
    {
        double       f64Lower = tan(3.141592653589793 * af32Edges[iBand][0]);
        double       f64Upper = tan(3.141592653589793 * af32Edges[iBand][1]);
        double       f64Center = atan(sqrt(f64Lower * f64Upper)) / 3.141592653589793;
        const double af64Frequency[] = {0.0, af32Edges[iBand][0], f64Center, af32Edges[iBand][1],
                                        0.5};
        for (int iKind = 0; iKind < 2; ++iKind)
        {
            for (int iFrequency = 0; iFrequency < 5; ++iFrequency)
            {
                f32BiquadState stState;
                CONTROL_STATUS eStatus = iKind == 0
                                             ? initBandpassEdgesF32(&stState, af32Edges[iBand][0],
                                                                    af32Edges[iBand][1], 1.0F)
                                             : initBandstopEdgesF32(&stState, af32Edges[iBand][0],
                                                                    af32Edges[iBand][1], 1.0F);
                TEST_CHECK(eStatus == CONTROL_OK);
                double f64InputEnergy = 0.0;
                double f64OutputEnergy = 0.0;
                for (int iSample = 0; iSample < 16000; ++iSample)
                {
                    float f32Input =
                        (float)cos(6.283185307179586 * af64Frequency[iFrequency] * iSample);
                    float f32Output;
                    TEST_CHECK(stepBiquadF32(&stState, f32Input, &f32Output) == CONTROL_OK);
                    if (iSample >= 8000)
                    {
                        f64InputEnergy += (double)f32Input * f32Input;
                        f64OutputEnergy += (double)f32Output * f32Output;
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
    f32BiquadState stState;
    TEST_CHECK(initLowpassBiquadF32(&stState, 0.1F, 1.0F, 1.0F) == CONTROL_OK);
    float f32Output;
    TEST_CHECK(stepBiquadF32(&stState, 1.0F, &f32Output) == CONTROL_OK);
    const f32BiquadState  stSaved = stState;
    f32BiquadCoefficients stBad = {1.0F, 0.0F, 0.0F, -2.0F, 1.0F};
    TEST_CHECK(initBiquadCoefficientsF32(&stState, &stBad) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(updateBiquadCoefficientsF32(&stState, &stBad) == CONTROL_NUMERIC_ERROR);
    stBad.f32B0 = NAN;
    TEST_CHECK(initBiquadCoefficientsF32(&stState, &stBad) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(updateBiquadCoefficientsF32(NULL, &stBad) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBiquadCoefficientsF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    const f32BiquadHistory stBadHistory = {0.0F, INFINITY, 0.0F, 0.0F};
    TEST_CHECK(seedBiquadF32(&stState, &stBadHistory) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedBiquadF32(NULL, &stBadHistory) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(seedBiquadF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF32(&stState, 0.2F, 0.1F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF32(&stState, 0.1F, 0.1F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF32(&stState, 0.0F, 0.1F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF32(&stState, 0.1F, 0.5F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF32(NULL, 0.1F, 0.2F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF32(&stState, NAN, 0.2F, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandstopEdgesF32(&stState, 0.1F, INFINITY, 1.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF32(&stState, 0.1F, 0.2F, 0.0F) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initBandpassEdgesF32(&stState, FLT_MIN, FLT_MIN * 2.0F, 1.0F) ==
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
