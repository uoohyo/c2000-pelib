/*!
 * @file test_dsrf_pll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify dual-frame sequence decoupling, phase tracking and complete rollback.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_pll.h"

// Test support
#include "test_support.h"

static int checkTracking(float f32Nominal, float f32Negative)
{
    f32DsrfPllConfig stConfig = {
        {{f32Nominal, 40.0F, 70.0F, 0.0001F, 80.0F, 1600.0F, 100.0F, 0.2F}, 0.05F}, 16.0F};
    f32DsrfPllState  stState;
    f32DsrfPllOutput stOutput;
    TEST_CHECK(initDsrfPllF32(&stState, &stConfig) == CONTROL_OK);
    double f64Phase = 0.4;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Target = f32Nominal + (iSegment == 1 ? 5.0F : 0.0F);
        float f32Amplitude = iSegment == 1 ? 0.2F : 1.0F;
        if (iSegment == 1)
        {
            f64Phase += 0.4;
        }
        for (int iSample = 0; iSample < 20000; ++iSample)
        {
            f32Stationary stInput = {f32Amplitude * (1.0F + f32Negative) * (float)cos(f64Phase),
                                     f32Amplitude * (1.0F - f32Negative) * (float)sin(f64Phase),
                                     0.1F};
            TEST_CHECK(stepDsrfPllF32(&stState, &stInput, &stOutput) == CONTROL_OK);
            f64Phase = fmod(f64Phase + 6.283185307179586 * f32Target *
                                           stConfig.stSrf.stLoop.f32SampleTimeSec,
                            6.283185307179586);
            if (iSample >= 15000)
            {
                TEST_CHECK(stOutput.u16TrackingEnabled == 1);
                TEST_CHECK(fabsf(stOutput.stLoop.f32FrequencyHz - f32Target) <= 0.1F);
                TEST_CHECK(fabs(remainder(stOutput.stLoop.f32AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
                TEST_CHECK(
                    checkNearF32(stOutput.stPositiveFiltered.f32D, f32Amplitude, 0.01F, 0.0F));
                TEST_CHECK(checkNearF32(stOutput.stNegativeFiltered.f32D,
                                        f32Amplitude * f32Negative, 0.01F, 0.0F));
                TEST_CHECK(fabsf(stOutput.stPositiveFiltered.f32Q) <= 0.01F);
                TEST_CHECK(fabsf(stOutput.stNegativeFiltered.f32Q) <= 0.01F);
                TEST_CHECK(stOutput.stPositiveRaw.f32Zero == 0.1F);
            }
        }
    }
    float         f32Held = stOutput.stLoop.f32FrequencyHz;
    f32Stationary stZero = {0};
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsrfPllF32(&stState, &stZero, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.u16TrackingEnabled == 0);
        TEST_CHECK(stOutput.stLoop.f32FrequencyHz == f32Held);
    }
    for (int iSample = 0; iSample < 20000; ++iSample)
    {
        f32Stationary stInput = {(float)cos(f64Phase), (float)sin(f64Phase), 0.0F};
        TEST_CHECK(stepDsrfPllF32(&stState, &stInput, &stOutput) == CONTROL_OK);
        f64Phase =
            fmod(f64Phase + 6.283185307179586 * f32Nominal * stConfig.stSrf.stLoop.f32SampleTimeSec,
                 6.283185307179586);
    }
    TEST_CHECK(stOutput.u16TrackingEnabled == 1);
    TEST_CHECK(fabsf(stOutput.stLoop.f32FrequencyHz - f32Nominal) < 0.1F);
    TEST_CHECK(resetDsrfPllF32(&stState) == CONTROL_OK);
    TEST_CHECK(stState.stLoop.stAngle.f32Rad == 0.2F);
    TEST_CHECK(stState.stPositiveD.f32Output == 0.0F && stState.stNegativeD.f32Output == 0.0F);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0F, 0.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0F, 0.3F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.3F) == EXIT_SUCCESS);
    f32DsrfPllConfig stConfig = {
        {{50.0F, 40.0F, 70.0F, 0.0001F, FLT_MAX, 0.0F, 100.0F, 0.0F}, 1e-6F}, 16.0F};
    f32DsrfPllState stState;
    TEST_CHECK(initDsrfPllF32(&stState, &stConfig) == CONTROL_OK);
    f32DsrfPllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    f32DsrfPllOutput stOutput = {0};
    f32DsrfPllOutput stSavedOutput;
    memcpy(&stSavedOutput, &stOutput, sizeof(stOutput));
    f32Stationary stInput = {0.0F, 1.0F, 0.0F};
    TEST_CHECK(stepDsrfPllF32(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stInput.f32Alpha = NAN;
    TEST_CHECK(stepDsrfPllF32(&stState, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput = (f32Stationary){FLT_MAX, FLT_MAX, 0.0F};
    TEST_CHECK(stepDsrfPllF32(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f32SequenceCutoffHz = 0.0F;
    TEST_CHECK(initDsrfPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(initDsrfPllF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDsrfPllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF32(NULL, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF32(&stState, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF32(&stState, &stInput, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDsrfPllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
