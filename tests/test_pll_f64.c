/*!
 * @file test_pll_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify detector-independent frequency correction, phase timing and hold transactions.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Library
#include "pelib/pelib_pll.h"
#include "pelib/pelib_util.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64PllConfig stConfig = {50.0, 40.0, 70.0, 0.001, 10.0, 20.0, 20.0, 0.3};
    f64PllState  stState;
    f64PllOutput stOutput;
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_OK);
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/pll_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char acHeader[100];
    TEST_CHECK(fgets(acHeader, sizeof(acHeader), pstFile) != NULL);
    double       f64Error;
    double       f64Angle;
    double       f64Frequency;
    unsigned int uCount = 0;
    while (fscanf(pstFile, "%lf,%lf,%lf", &f64Error, &f64Angle, &f64Frequency) == 3)
    {
        TEST_CHECK(stepPllF64(&stState, (double)f64Error, &stOutput) == CONTROL_OK);
        TEST_CHECK(fabs(remainder((double)stOutput.f64AngleRad - f64Angle, 6.283185307179586)) <
                   1e-11);
        TEST_CHECK(checkNearF64(stOutput.f64FrequencyHz, (double)f64Frequency, 1e-11, 0.0));
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 2048);
    f64PllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    TEST_CHECK(holdPllF64(&stState, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64FrequencyHz == stSaved.f64FrequencyHz);
    TEST_CHECK(memcmp(&stState.stController, &stSaved.stController, sizeof(stState.stController)) ==
               0);
    TEST_CHECK(memcmp(&stState.stFrequencyFilter, &stSaved.stFrequencyFilter,
                      sizeof(stState.stFrequencyFilter)) == 0);
    TEST_CHECK(checkNearF64(
        stOutput.f64AngleRad,
        (double)fmod(stSaved.stAngle.f64Rad +
                         6.283185307179586 * stSaved.f64FrequencyHz * stConfig.f64SampleTimeSec,
                     6.283185307179586),
        1e-13, 0.0));
    TEST_CHECK(resetPllF64(&stState) == CONTROL_OK);
    TEST_CHECK(stState.stAngle.f64Rad == stConfig.f64InitialAngleRad);
    TEST_CHECK(stepPllF64(&stState, 0.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64FrequencyHz == 50.0);
    TEST_CHECK(checkNearF64(stOutput.f64AngleRad, 0.3 + CONTROL_TWO_PI_F64 * 0.05, 1e-13, 0.0));
    for (int iSample = 0; iSample < 1000; ++iSample)
    {
        TEST_CHECK(stepPllF64(&stState, 100.0, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f64FrequencyHz >= 40.0 && stOutput.f64FrequencyHz <= 70.0);
    }
    TEST_CHECK(checkNearF64(stOutput.f64FrequencyHz, 70.0, 1e-11, 0.0));
    for (int iSample = 0; iSample < 1000; ++iSample)
    {
        TEST_CHECK(stepPllF64(&stState, -100.0, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(checkNearF64(stOutput.f64FrequencyHz, 40.0, 1e-11, 0.0));
    memcpy(&stSaved, &stState, sizeof(stState));
    f64PllOutput stSavedOutput = stOutput;
    TEST_CHECK(stepPllF64(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF64(&stState, DBL_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f64NominalFrequencyHz = 80.0;
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    stConfig = (f64PllConfig){50.0, 40.0, 70.0, 0.001, 10.0, 20.0, 500.0, 0.0};
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f64FrequencyCutoffHz = 20.0;
    stConfig.f64Ki = NAN;
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f64Ki = 20.0;
    stConfig.f64SampleTimeSec = 0.0;
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    stConfig.f64SampleTimeSec = 0.001;
    stConfig.f64NominalFrequencyHz = 60.0;
    stConfig.f64InitialAngleRad = -CONTROL_HALF_PI_F64;
    stConfig.f64Kp = -10.0;
    stConfig.f64Ki = -20.0;
    TEST_CHECK(initPllF64(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stState.stAngle.f64Rad, 3.0 * CONTROL_HALF_PI_F64, 1e-13, 0.0));
    TEST_CHECK(stepPllF64(&stState, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64FrequencyHz < 60.0);
    TEST_CHECK(initPllF64(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF64(NULL, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF64(&stState, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(holdPllF64(NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(holdPllF64(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPllF64(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
