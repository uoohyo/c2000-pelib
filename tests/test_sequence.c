/*!
 * @file test_sequence.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify independent positive/negative sequence extraction and lagging quadrature signs.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Library
#include "pelib/pelib_filter.h"

// Test support
#include "test_support.h"

int main(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/sequence_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char acHeader[256];
    TEST_CHECK(fgets(acHeader, sizeof(acHeader), pstFile) != NULL);
    double       af64Values[8];
    unsigned int uCount = 0;
    while (fscanf(pstFile, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &af64Values[0], &af64Values[1],
                  &af64Values[2], &af64Values[3], &af64Values[4], &af64Values[5], &af64Values[6],
                  &af64Values[7]) == 8)
    {
        f32SogiOutput     stAlpha = {(float)af64Values[0], (float)af64Values[1]};
        f32SogiOutput     stBeta = {(float)af64Values[2], (float)af64Values[3]};
        f32SequenceOutput stOutput;
        TEST_CHECK(extractSequenceF32(&stAlpha, &stBeta, &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stOutput.stPositive.f32Alpha, (float)af64Values[4], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.stPositive.f32Beta, (float)af64Values[5], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.stNegative.f32Alpha, (float)af64Values[6], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.stNegative.f32Beta, (float)af64Values[7], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.stPositive.f32Alpha + stOutput.stNegative.f32Alpha,
                                stAlpha.f32InPhase, 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.stPositive.f32Beta + stOutput.stNegative.f32Beta,
                                stBeta.f32InPhase, 1e-6F, 0.0F));
        TEST_CHECK(stOutput.stPositive.f32Zero == 0.0F && stOutput.stNegative.f32Zero == 0.0F);
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 640);
    f32SogiOutput     stAlpha = {FLT_MAX, FLT_MAX};
    f32SogiOutput     stBeta = {FLT_MAX, -FLT_MAX};
    f32SequenceOutput stOutput;
    TEST_CHECK(extractSequenceF32(&stAlpha, &stBeta, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stPositive.f32Alpha == FLT_MAX && stOutput.stPositive.f32Beta == FLT_MAX);
    TEST_CHECK(stOutput.stNegative.f32Alpha == 0.0F && stOutput.stNegative.f32Beta == 0.0F);
    f32SequenceOutput stSaved = stOutput;
    stBeta.f32Quadrature = NAN;
    TEST_CHECK(extractSequenceF32(&stAlpha, &stBeta, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(extractSequenceF32(NULL, &stBeta, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(extractSequenceF32(&stAlpha, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(extractSequenceF32(&stAlpha, &stBeta, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
