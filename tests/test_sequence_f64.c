/*!
 * @file test_sequence_f64.c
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
        f64SogiOutput     stAlpha = {(double)af64Values[0], (double)af64Values[1]};
        f64SogiOutput     stBeta = {(double)af64Values[2], (double)af64Values[3]};
        f64SequenceOutput stOutput;
        TEST_CHECK(extractSequenceF64(&stAlpha, &stBeta, &stOutput) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stOutput.stPositive.f64Alpha, (double)af64Values[4], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.stPositive.f64Beta, (double)af64Values[5], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.stNegative.f64Alpha, (double)af64Values[6], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.stNegative.f64Beta, (double)af64Values[7], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.stPositive.f64Alpha + stOutput.stNegative.f64Alpha,
                                stAlpha.f64InPhase, 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.stPositive.f64Beta + stOutput.stNegative.f64Beta,
                                stBeta.f64InPhase, 1e-13, 0.0));
        TEST_CHECK(stOutput.stPositive.f64Zero == 0.0 && stOutput.stNegative.f64Zero == 0.0);
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 640);
    f64SogiOutput     stAlpha = {DBL_MAX, DBL_MAX};
    f64SogiOutput     stBeta = {DBL_MAX, -DBL_MAX};
    f64SequenceOutput stOutput;
    TEST_CHECK(extractSequenceF64(&stAlpha, &stBeta, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.stPositive.f64Alpha == DBL_MAX && stOutput.stPositive.f64Beta == DBL_MAX);
    TEST_CHECK(stOutput.stNegative.f64Alpha == 0.0 && stOutput.stNegative.f64Beta == 0.0);
    f64SequenceOutput stSaved = stOutput;
    stBeta.f64Quadrature = NAN;
    TEST_CHECK(extractSequenceF64(&stAlpha, &stBeta, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(extractSequenceF64(NULL, &stBeta, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(extractSequenceF64(&stAlpha, NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(extractSequenceF64(&stAlpha, &stBeta, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
