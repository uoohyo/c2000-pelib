/*!
 * @file test_dsrf_pll_f64.c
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

static int checkTracking(double f64Nominal, double f64Negative)
{
    f64DsrfPllConfig stConfig = {{{f64Nominal, 40.0, 70.0, 0.0001, 80.0, 1600.0, 100.0, 0.2}, 0.05},
                                 16.0};
    f64DsrfPllState  stState;
    f64DsrfPllOutput stOutput;
    TEST_CHECK(initDsrfPllF64(&stState, &stConfig) == CONTROL_OK);
    double f64Phase = 0.4;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        double f64Target = f64Nominal + (iSegment == 1 ? 5.0 : 0.0);
        double f64Amplitude = iSegment == 1 ? 0.2 : 1.0;
        if (iSegment == 1)
        {
            f64Phase += 0.4;
        }
        for (int iSample = 0; iSample < 20000; ++iSample)
        {
            f64Stationary stInput = {f64Amplitude * (1.0 + f64Negative) * (double)cos(f64Phase),
                                     f64Amplitude * (1.0 - f64Negative) * (double)sin(f64Phase),
                                     0.1};
            TEST_CHECK(stepDsrfPllF64(&stState, &stInput, &stOutput) == CONTROL_OK);
            f64Phase = fmod(f64Phase + 6.283185307179586 * f64Target *
                                           stConfig.stSrf.stLoop.f64SampleTimeSec,
                            6.283185307179586);
            if (iSample >= 15000)
            {
                TEST_CHECK(stOutput.u16TrackingEnabled == 1);
                TEST_CHECK(fabs(stOutput.stLoop.f64FrequencyHz - f64Target) <= 0.1);
                TEST_CHECK(fabs(remainder(stOutput.stLoop.f64AngleRad - f64Phase,
                                          6.283185307179586)) <= 0.01745329252);
                TEST_CHECK(checkNearF64(stOutput.stPositiveFiltered.f64D, f64Amplitude, 0.01, 0.0));
                TEST_CHECK(checkNearF64(stOutput.stNegativeFiltered.f64D,
                                        f64Amplitude * f64Negative, 0.01, 0.0));
                TEST_CHECK(fabs(stOutput.stPositiveFiltered.f64Q) <= 0.01);
                TEST_CHECK(fabs(stOutput.stNegativeFiltered.f64Q) <= 0.01);
                TEST_CHECK(stOutput.stPositiveRaw.f64Zero == 0.1);
            }
        }
    }
    double        f64Held = stOutput.stLoop.f64FrequencyHz;
    f64Stationary stZero = {0};
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDsrfPllF64(&stState, &stZero, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.u16TrackingEnabled == 0);
        TEST_CHECK(stOutput.stLoop.f64FrequencyHz == f64Held);
    }
    for (int iSample = 0; iSample < 20000; ++iSample)
    {
        f64Stationary stInput = {(double)cos(f64Phase), (double)sin(f64Phase), 0.0};
        TEST_CHECK(stepDsrfPllF64(&stState, &stInput, &stOutput) == CONTROL_OK);
        f64Phase =
            fmod(f64Phase + 6.283185307179586 * f64Nominal * stConfig.stSrf.stLoop.f64SampleTimeSec,
                 6.283185307179586);
    }
    TEST_CHECK(stOutput.u16TrackingEnabled == 1);
    TEST_CHECK(fabs(stOutput.stLoop.f64FrequencyHz - f64Nominal) < 0.1);
    TEST_CHECK(resetDsrfPllF64(&stState) == CONTROL_OK);
    TEST_CHECK(stState.stLoop.stAngle.f64Rad == 0.2);
    TEST_CHECK(stState.stPositiveD.f64Output == 0.0 && stState.stNegativeD.f64Output == 0.0);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0, 0.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0, 0.0) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0, 0.3) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0, 0.3) == EXIT_SUCCESS);
    f64DsrfPllConfig stConfig = {{{50.0, 40.0, 70.0, 0.0001, DBL_MAX, 0.0, 100.0, 0.0}, 1e-6},
                                 16.0};
    f64DsrfPllState  stState;
    TEST_CHECK(initDsrfPllF64(&stState, &stConfig) == CONTROL_OK);
    f64DsrfPllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    f64DsrfPllOutput stOutput = {0};
    f64DsrfPllOutput stSavedOutput;
    memcpy(&stSavedOutput, &stOutput, sizeof(stOutput));
    f64Stationary stInput = {0.0, 1.0, 0.0};
    TEST_CHECK(stepDsrfPllF64(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stInput.f64Alpha = NAN;
    TEST_CHECK(stepDsrfPllF64(&stState, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput = (f64Stationary){DBL_MAX, DBL_MAX, 0.0};
    TEST_CHECK(stepDsrfPllF64(&stState, &stInput, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f64SequenceCutoffHz = 0.0;
    TEST_CHECK(initDsrfPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(initDsrfPllF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initDsrfPllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF64(NULL, &stInput, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF64(&stState, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDsrfPllF64(&stState, &stInput, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetDsrfPllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
