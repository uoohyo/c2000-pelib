/*!
 * @file test_dsogi_fll_f64.c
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

static int checkTracking(double f64Initial, double f64Negative, double f64Amplitude)
{
    f64SogiFllConfig stConfig = {f64Initial, 40.0, 70.0, 1.41421356237, 10000.0, 0.0001, 0.05};
    f64DsogiFllState stState;
    TEST_CHECK(initDsogiFllF64(&stState, &stConfig) == CONTROL_OK);
    f64DsogiFllOutput stOutput;
    double            f64Phase = 0.0;
    int               iDuration = (int)(30000.0 / (f64Amplitude * f64Amplitude));
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        double f64Target = f64Initial + (iSegment == 1 ? 5.0 : 0.0);
        for (int iSample = 0; iSample < iDuration; ++iSample)
        {
            f64Phase = fmod(f64Phase + 6.283185307179586 * f64Target * stConfig.f64SampleTimeSec,
                            6.283185307179586);
            double f64Cos = (double)cos(f64Phase);
            double f64Sin = (double)sin(f64Phase);
            double f64Alpha = f64Amplitude * (1.0 + f64Negative) * f64Cos;
            double f64Beta = f64Amplitude * (1.0 - f64Negative) * f64Sin;
            TEST_CHECK(stepDsogiFllF64(&stState, f64Alpha, f64Beta, &stOutput) == CONTROL_OK);
            if (iSample >= iDuration - 1000 || (f64Amplitude == 1.0 && iSample >= 10000))
            {
                TEST_CHECK(fabs(stOutput.stFrequency.f64EstimatedFrequencyHz - f64Target) < 0.1);
                TEST_CHECK(checkNearF64(stOutput.stSequence.stPositive.f64Alpha,
                                        f64Amplitude * f64Cos, 0.01, 0.0));
                TEST_CHECK(checkNearF64(stOutput.stSequence.stPositive.f64Beta,
                                        f64Amplitude * f64Sin, 0.01, 0.0));
                TEST_CHECK(checkNearF64(stOutput.stSequence.stNegative.f64Alpha,
                                        f64Amplitude * f64Negative * f64Cos, 0.01, 0.0));
                TEST_CHECK(checkNearF64(stOutput.stSequence.stNegative.f64Beta,
                                        -f64Amplitude * f64Negative * f64Sin, 0.01, 0.0));
            }
        }
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsogiFllF64(&stState, 0.0, 0.0, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 0);
    double f64Held = stOutput.stFrequency.f64EstimatedFrequencyHz;
    TEST_CHECK(stepDsogiFllF64(&stState, 0.0, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stFrequency.f64EstimatedFrequencyHz == f64Held);
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        double f64Level = iSegment == 1 ? 0.3 : 1.0;
        for (int iSample = 0; iSample < 15000; ++iSample)
        {
            f64Phase = fmod(f64Phase + 6.283185307179586 * f64Initial * stConfig.f64SampleTimeSec,
                            6.283185307179586);
            TEST_CHECK(stepDsogiFllF64(&stState, f64Level * (double)cos(f64Phase),
                                       f64Level * (double)sin(f64Phase), &stOutput) == CONTROL_OK);
        }
        TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 1);
        TEST_CHECK(fabs(stOutput.stFrequency.f64EstimatedFrequencyHz - f64Initial) < 0.1);
        TEST_CHECK(checkNearF64(stOutput.stSequence.stPositive.f64Alpha,
                                f64Level * (double)cos(f64Phase), 0.01, 0.0));
    }
    TEST_CHECK(resetDsogiFllF64(&stState) == CONTROL_OK);
    TEST_CHECK(stepDsogiFllF64(&stState, 0.0, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stFrequency.f64EstimatedFrequencyHz == f64Initial);
    TEST_CHECK(stOutput.stSequence.stPositive.f64Alpha == 0.0);
    TEST_CHECK(stState.stAlpha.stConfig.f64FrequencyHz == f64Initial);
    TEST_CHECK(stState.stBeta.stConfig.f64FrequencyHz == f64Initial);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0, 0.0, 1.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0, 0.0, 1.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0, 0.3, 1.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0, 0.3, 1.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0, 0.3, 0.5) == EXIT_SUCCESS);
    f64SogiFllConfig  stConfig = {50.0, 50.0, 50.0, 1.41421356237, 10000.0, 0.0001, 0.05};
    f64DsogiFllState  stState;
    f64DsogiFllOutput stOutput;
    TEST_CHECK(initDsogiFllF64(&stState, &stConfig) == CONTROL_OK);
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsogiFllF64(&stState, 0.1, 0.0, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(
        checkNearF64(stOutput.stSequence.stPositive.f64Beta, 0.05 * stConfig.f64GainK, 1e-4, 0.0));
    TEST_CHECK(
        checkNearF64(stOutput.stSequence.stNegative.f64Beta, -0.05 * stConfig.f64GainK, 1e-4, 0.0));
    f64DsogiFllState  stSaved;
    f64DsogiFllOutput stSavedOutput;
    memcpy(&stSaved, &stState, sizeof(stState));
    memcpy(&stSavedOutput, &stOutput, sizeof(stOutput));
    TEST_CHECK(stepDsogiFllF64(&stState, 1.0, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF64(&stState, 1.0, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f64MinFrequencyHz = DBL_MIN;
    stConfig.f64MaxFrequencyHz = 70.0;
    stConfig.f64Gamma = 1e12;
    stConfig.f64MinAmplitudePu = 0.001;
    TEST_CHECK(initDsogiFllF64(&stState, &stConfig) == CONTROL_OK);
    memcpy(&stSaved, &stState, sizeof(stState));
    TEST_CHECK(stepDsogiFllF64(&stState, 1.0, 1.0, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f64GainK = 0.0;
    TEST_CHECK(initDsogiFllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(initDsogiFllF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDsogiFllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDsogiFllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF64(NULL, 0.0, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsogiFllF64(&stState, 0.0, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
