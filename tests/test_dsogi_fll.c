/*!
 * @file test_dsogi_fll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify composed sequence tracking, DC behavior, coordinated reset and atomic failures.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

static int checkTracking(float f32Initial, float f32Negative, float f32Amplitude)
{
    f32SogiFllConfig stConfig = {f32Initial, 40.0F,   70.0F, 1.41421356237F,
                                 10000.0F,   0.0001F, 0.05F};
    f32DsogiFllState stState;
    TEST_CHECK(initDsogiFllF32(&stState, &stConfig) == CONTROL_OK);
    f32DsogiFllOutput stOutput;
    double            f64Phase = 0.0;
    int               iDuration = (int)(30000.0F / (f32Amplitude * f32Amplitude));
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Target = f32Initial + (iSegment == 1 ? 5.0F : 0.0F);
        for (int iSample = 0; iSample < iDuration; ++iSample)
        {
            f64Phase = fmod(f64Phase + 6.283185307179586 * f32Target * stConfig.f32SampleTimeSec,
                            6.283185307179586);
            float f32Cos = (float)cos(f64Phase);
            float f32Sin = (float)sin(f64Phase);
            float f32Alpha = f32Amplitude * (1.0F + f32Negative) * f32Cos;
            float f32Beta = f32Amplitude * (1.0F - f32Negative) * f32Sin;
            TEST_CHECK(stepDsogiFllF32(&stState, f32Alpha, f32Beta, &stOutput) == CONTROL_OK);
            if (iSample >= iDuration - 1000 || (f32Amplitude == 1.0F && iSample >= 10000))
            {
                TEST_CHECK(fabsf(stOutput.stFrequency.f32EstimatedFrequencyHz - f32Target) < 0.1F);
                TEST_CHECK(checkNearF32(stOutput.stSequence.stPositive.f32Alpha,
                                        f32Amplitude * f32Cos, 0.01F, 0.0F));
                TEST_CHECK(checkNearF32(stOutput.stSequence.stPositive.f32Beta,
                                        f32Amplitude * f32Sin, 0.01F, 0.0F));
                TEST_CHECK(checkNearF32(stOutput.stSequence.stNegative.f32Alpha,
                                        f32Amplitude * f32Negative * f32Cos, 0.01F, 0.0F));
                TEST_CHECK(checkNearF32(stOutput.stSequence.stNegative.f32Beta,
                                        -f32Amplitude * f32Negative * f32Sin, 0.01F, 0.0F));
            }
        }
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsogiFllF32(&stState, 0.0F, 0.0F, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 0);
    float f32Held = stOutput.stFrequency.f32EstimatedFrequencyHz;
    TEST_CHECK(stepDsogiFllF32(&stState, 0.0F, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stFrequency.f32EstimatedFrequencyHz == f32Held);
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Level = iSegment == 1 ? 0.3F : 1.0F;
        for (int iSample = 0; iSample < 15000; ++iSample)
        {
            f64Phase = fmod(f64Phase + 6.283185307179586 * f32Initial * stConfig.f32SampleTimeSec,
                            6.283185307179586);
            TEST_CHECK(stepDsogiFllF32(&stState, f32Level * (float)cos(f64Phase),
                                       f32Level * (float)sin(f64Phase), &stOutput) == CONTROL_OK);
        }
        TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 1);
        TEST_CHECK(fabsf(stOutput.stFrequency.f32EstimatedFrequencyHz - f32Initial) < 0.1F);
        TEST_CHECK(checkNearF32(stOutput.stSequence.stPositive.f32Alpha,
                                f32Level * (float)cos(f64Phase), 0.01F, 0.0F));
    }
    TEST_CHECK(resetDsogiFllF32(&stState) == CONTROL_OK);
    TEST_CHECK(stepDsogiFllF32(&stState, 0.0F, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stFrequency.f32EstimatedFrequencyHz == f32Initial);
    TEST_CHECK(stOutput.stSequence.stPositive.f32Alpha == 0.0F);
    TEST_CHECK(stState.stAlpha.stConfig.f32FrequencyHz == f32Initial);
    TEST_CHECK(stState.stBeta.stConfig.f32FrequencyHz == f32Initial);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0F, 0.0F, 1.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.0F, 1.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0F, 0.3F, 1.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.3F, 1.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0F, 0.3F, 0.5F) == EXIT_SUCCESS);
    f32SogiFllConfig  stConfig = {50.0F, 50.0F, 50.0F, 1.41421356237F, 10000.0F, 0.0001F, 0.05F};
    f32DsogiFllState  stState;
    f32DsogiFllOutput stOutput;
    TEST_CHECK(initDsogiFllF32(&stState, &stConfig) == CONTROL_OK);
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsogiFllF32(&stState, 0.1F, 0.0F, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(checkNearF32(stOutput.stSequence.stPositive.f32Beta, 0.05F * stConfig.f32GainK,
                            1e-4F, 0.0F));
    TEST_CHECK(checkNearF32(stOutput.stSequence.stNegative.f32Beta, -0.05F * stConfig.f32GainK,
                            1e-4F, 0.0F));
    f32DsogiFllState  stSaved;
    f32DsogiFllOutput stSavedOutput;
    memcpy(&stSaved, &stState, sizeof(stState));
    memcpy(&stSavedOutput, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepDsogiFllF32(&stState, 1.0F, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF32(&stState, 1.0F, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f32MinFrequencyHz = FLT_MIN;
    stConfig.f32MaxFrequencyHz = 70.0F;
    stConfig.f32Gamma = 1e12F;
    stConfig.f32MinAmplitudePu = 0.001F;
    TEST_CHECK(initDsogiFllF32(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stSaved, &stState, sizeof(stState));
    TEST_CHECK(stepDsogiFllF32(&stState, 1.0F, 1.0F, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f32GainK = 0.0F;
    TEST_CHECK(initDsogiFllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(initDsogiFllF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDsogiFllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDsogiFllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF32(NULL, 0.0F, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF32(&stState, 0.0F, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
