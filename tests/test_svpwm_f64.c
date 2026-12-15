/*!
 * @file test_svpwm_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify sector dwell references, full-vector modulation and line-voltage reconstruction.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Library
#include "pelib/pelib_svpwm.h"

// Test support
#include "test_support.h"

int main(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/svpwm_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char acHeader[128];
    TEST_CHECK(fgets(acHeader, sizeof(acHeader), pstFile) != NULL);
    int          iKind;
    int          iSaturated;
    double       af64Values[6];
    unsigned int uCount = 0;
    while (fscanf(pstFile, "%d,%lf,%lf,%lf,%lf,%lf,%lf,%d", &iKind, &af64Values[0], &af64Values[1],
                  &af64Values[2], &af64Values[3], &af64Values[4], &af64Values[5], &iSaturated) == 8)
    {
        f64Stationary  stInput = {(double)af64Values[0], (double)af64Values[1], 123.0};
        f64Duty3       stOutput;
        CONTROL_STATUS eStatus =
            iKind == 0 ? spaceVectorStationaryF64(&stInput, (double)af64Values[2], &stOutput)
                       : thirdHarmonicInjectionF64(&stInput, (double)af64Values[2], &stOutput);
        TEST_CHECK(eStatus == CONTROL_OK);
        TEST_CHECK(checkNearF64(stOutput.f64A, (double)af64Values[3], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.f64B, (double)af64Values[4], 1e-13, 0.0));
        TEST_CHECK(checkNearF64(stOutput.f64C, (double)af64Values[5], 1e-13, 0.0));
        TEST_CHECK(stOutput.u16Saturated == iSaturated);
        TEST_CHECK(stOutput.f64A >= 0.0 && stOutput.f64A <= 1.0);
        TEST_CHECK(stOutput.f64B >= 0.0 && stOutput.f64B <= 1.0);
        TEST_CHECK(stOutput.f64C >= 0.0 && stOutput.f64C <= 1.0);
        if (!iSaturated)
        {
            double f64LineAb = 1.5 * stInput.f64Alpha - 0.866025403784 * stInput.f64Beta;
            double f64LineBc = 1.732050807569 * stInput.f64Beta;
            TEST_CHECK(checkNearF64((stOutput.f64A - stOutput.f64B) * 400.0, f64LineAb, 1e-9, 0.0));
            TEST_CHECK(checkNearF64((stOutput.f64B - stOutput.f64C) * 400.0, f64LineBc, 1e-9, 0.0));
        }
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 720);
    f64Rotating stRotating = {170.0, -80.0, 20.0};
    for (int iAngle = -360; iAngle <= 360; iAngle += 5)
    {
        double        f64Angle = (double)iAngle * 0.017453292519943;
        f64Stationary stStationary;
        f64Duty3      stFirst;
        f64Duty3      stSecond;
        TEST_CHECK(inverseParkF64(&stRotating, f64Angle, &stStationary) == CONTROL_OK);
        TEST_CHECK(spaceVectorStationaryF64(&stStationary, 400.0, &stFirst) == CONTROL_OK);
        TEST_CHECK(spaceVectorRotatingF64(&stRotating, f64Angle, 400.0, &stSecond) == CONTROL_OK);
        TEST_CHECK(stFirst.f64A == stSecond.f64A && stFirst.f64B == stSecond.f64B &&
                   stFirst.f64C == stSecond.f64C);
    }
    f64Stationary stInput = {DBL_MAX, -DBL_MAX, 0.0};
    f64Duty3      stOutput;
    TEST_CHECK(spaceVectorStationaryF64(&stInput, DBL_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, DBL_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    stInput = (f64Stationary){DBL_TRUE_MIN, 0.0, 0.0};
    TEST_CHECK(spaceVectorStationaryF64(&stInput, DBL_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, DBL_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(checkNearF64(stOutput.f64B, 0.1, 1e-13, 0.0));
    stInput = (f64Stationary){0.0, 0.0, DBL_MAX};
    TEST_CHECK(spaceVectorStationaryF64(&stInput, 400.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64A == 0.5 && stOutput.f64B == 0.5 && stOutput.f64C == 0.5 &&
               stOutput.u16Saturated == 0);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, 400.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64A == 0.5 && stOutput.f64B == 0.5 && stOutput.f64C == 0.5 &&
               stOutput.u16Saturated == 0);
    f64Duty3 stSaved;
    memcpy(&stSaved, &stOutput, sizeof(stOutput));
    TEST_CHECK(spaceVectorStationaryF64(&stInput, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, -1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput.f64Alpha = NAN;
    TEST_CHECK(spaceVectorStationaryF64(&stInput, 400.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, 400.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(spaceVectorRotatingF64(&stRotating, NAN, 400.0, &stOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(spaceVectorStationaryF64(NULL, 400.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(spaceVectorStationaryF64(&stInput, 400.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF64(NULL, 400.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF64(&stInput, 400.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
