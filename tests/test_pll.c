/*!
 * @file test_pll.c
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
    f32PllConfig stConfig = {50.0F, 40.0F, 70.0F, 0.001F, 10.0F, 20.0F, 20.0F, 0.3F};
    f32PllState  stState;
    f32PllOutput stOutput;
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_OK);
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
        TEST_CHECK(stepPllF32(&stState, (float)f64Error, &stOutput) == CONTROL_OK);
        TEST_CHECK(fabs(remainder((double)stOutput.f32AngleRad - f64Angle, 6.283185307179586)) <
                   0.001);
        TEST_CHECK(checkNearF32(stOutput.f32FrequencyHz, (float)f64Frequency, 1e-4F, 0.0F));
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 2048);
    f32PllState stSaved;
    memcpy(&stSaved, &stState, sizeof(stState));
    TEST_CHECK(holdPllF32(&stState, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32FrequencyHz == stSaved.f32FrequencyHz);
    TEST_CHECK(memcmp(&stState.stController, &stSaved.stController, sizeof(stState.stController)) ==
               0);
    TEST_CHECK(memcmp(&stState.stFrequencyFilter, &stSaved.stFrequencyFilter,
                      sizeof(stState.stFrequencyFilter)) == 0);
    TEST_CHECK(checkNearF32(
        stOutput.f32AngleRad,
        (float)fmod(stSaved.stAngle.f32Rad +
                        6.283185307179586 * stSaved.f32FrequencyHz * stConfig.f32SampleTimeSec,
                    6.283185307179586),
        1e-6F, 0.0F));
    TEST_CHECK(resetPllF32(&stState) == CONTROL_OK);
    TEST_CHECK(stState.stAngle.f32Rad == stConfig.f32InitialAngleRad);
    TEST_CHECK(stepPllF32(&stState, 0.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32FrequencyHz == 50.0F);
    TEST_CHECK(checkNearF32(stOutput.f32AngleRad, 0.3F + CONTROL_TWO_PI_F32 * 0.05F, 1e-6F, 0.0F));
    for (int iSample = 0; iSample < 1000; ++iSample)
    {
        TEST_CHECK(stepPllF32(&stState, 100.0F, &stOutput) == CONTROL_OK);
        TEST_CHECK(stOutput.f32FrequencyHz >= 40.0F && stOutput.f32FrequencyHz <= 70.0F);
    }
    TEST_CHECK(checkNearF32(stOutput.f32FrequencyHz, 70.0F, 1e-4F, 0.0F));
    for (int iSample = 0; iSample < 1000; ++iSample)
    {
        TEST_CHECK(stepPllF32(&stState, -100.0F, &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(checkNearF32(stOutput.f32FrequencyHz, 40.0F, 1e-4F, 0.0F));
    memcpy(&stSaved, &stState, sizeof(stState));
    f32PllOutput stSavedOutput = stOutput;
    TEST_CHECK(stepPllF32(&stState, NAN, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF32(&stState, FLT_MAX, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    TEST_CHECK(memcmp(&stOutput, &stSavedOutput, sizeof(stOutput)) == 0);
    stConfig.f32NominalFrequencyHz = 80.0F;
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    stConfig = (f32PllConfig){50.0F, 40.0F, 70.0F, 0.001F, 10.0F, 20.0F, 500.0F, 0.0F};
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f32FrequencyCutoffHz = 20.0F;
    stConfig.f32Ki = NAN;
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    stConfig.f32Ki = 20.0F;
    stConfig.f32SampleTimeSec = 0.0F;
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stState, &stSaved, sizeof(stState)) == 0);
    stConfig.f32SampleTimeSec = 0.001F;
    stConfig.f32NominalFrequencyHz = 60.0F;
    stConfig.f32InitialAngleRad = -CONTROL_HALF_PI_F32;
    stConfig.f32Kp = -10.0F;
    stConfig.f32Ki = -20.0F;
    TEST_CHECK(initPllF32(&stState, &stConfig) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stState.stAngle.f32Rad, 3.0F * CONTROL_HALF_PI_F32, 1e-6F, 0.0F));
    TEST_CHECK(stepPllF32(&stState, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32FrequencyHz < 60.0F);
    TEST_CHECK(initPllF32(NULL, &stConfig) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(initPllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF32(NULL, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepPllF32(&stState, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(holdPllF32(NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(holdPllF32(&stState, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(resetPllF32(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
