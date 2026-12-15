/*!
 * @file test_svpwm.c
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
        f32Stationary  stInput = {(float)af64Values[0], (float)af64Values[1], 123.0F};
        f32Duty3       stOutput;
        CONTROL_STATUS eStatus =
            iKind == 0 ? spaceVectorStationaryF32(&stInput, (float)af64Values[2], &stOutput)
                       : thirdHarmonicInjectionF32(&stInput, (float)af64Values[2], &stOutput);
        TEST_CHECK(eStatus == CONTROL_OK);
        TEST_CHECK(checkNearF32(stOutput.f32A, (float)af64Values[3], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.f32B, (float)af64Values[4], 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stOutput.f32C, (float)af64Values[5], 1e-6F, 0.0F));
        TEST_CHECK(stOutput.u16Saturated == iSaturated);
        TEST_CHECK(stOutput.f32A >= 0.0F && stOutput.f32A <= 1.0F);
        TEST_CHECK(stOutput.f32B >= 0.0F && stOutput.f32B <= 1.0F);
        TEST_CHECK(stOutput.f32C >= 0.0F && stOutput.f32C <= 1.0F);
        if (!iSaturated)
        {
            float f32LineAb = 1.5F * stInput.f32Alpha - 0.866025403784F * stInput.f32Beta;
            float f32LineBc = 1.732050807569F * stInput.f32Beta;
            TEST_CHECK(
                checkNearF32((stOutput.f32A - stOutput.f32B) * 400.0F, f32LineAb, 1e-4F, 0.0F));
            TEST_CHECK(
                checkNearF32((stOutput.f32B - stOutput.f32C) * 400.0F, f32LineBc, 1e-4F, 0.0F));
        }
        ++uCount;
    }
    TEST_CHECK(fclose(pstFile) == 0 && uCount == 720);
    f32Rotating stRotating = {170.0F, -80.0F, 20.0F};
    for (int iAngle = -360; iAngle <= 360; iAngle += 5)
    {
        float         f32Angle = (float)iAngle * 0.017453292519943F;
        f32Stationary stStationary;
        f32Duty3      stFirst;
        f32Duty3      stSecond;
        TEST_CHECK(inverseParkF32(&stRotating, f32Angle, &stStationary) == CONTROL_OK);
        TEST_CHECK(spaceVectorStationaryF32(&stStationary, 400.0F, &stFirst) == CONTROL_OK);
        TEST_CHECK(spaceVectorRotatingF32(&stRotating, f32Angle, 400.0F, &stSecond) == CONTROL_OK);
        TEST_CHECK(stFirst.f32A == stSecond.f32A && stFirst.f32B == stSecond.f32B &&
                   stFirst.f32C == stSecond.f32C);
    }
    f32Stationary stInput = {FLT_MAX, -FLT_MAX, 0.0F};
    f32Duty3      stOutput;
    TEST_CHECK(spaceVectorStationaryF32(&stInput, FLT_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, FLT_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    stInput = (f32Stationary){FLT_TRUE_MIN, 0.0F, 0.0F};
    TEST_CHECK(spaceVectorStationaryF32(&stInput, FLT_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, FLT_TRUE_MIN, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.u16Saturated == 1);
    TEST_CHECK(checkNearF32(stOutput.f32B, 0.1F, 1e-6F, 0.0F));
    stInput = (f32Stationary){0.0F, 0.0F, FLT_MAX};
    TEST_CHECK(spaceVectorStationaryF32(&stInput, 400.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32A == 0.5F && stOutput.f32B == 0.5F && stOutput.f32C == 0.5F &&
               stOutput.u16Saturated == 0);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, 400.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32A == 0.5F && stOutput.f32B == 0.5F && stOutput.f32C == 0.5F &&
               stOutput.u16Saturated == 0);
    f32Duty3 stSaved;
    memcpy(&stSaved, &stOutput, sizeof(stOutput));
    TEST_CHECK(spaceVectorStationaryF32(&stInput, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, -1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    stInput.f32Alpha = NAN;
    TEST_CHECK(spaceVectorStationaryF32(&stInput, 400.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, 400.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(spaceVectorRotatingF32(&stRotating, NAN, 400.0F, &stOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(spaceVectorStationaryF32(NULL, 400.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(spaceVectorStationaryF32(&stInput, 400.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF32(NULL, 400.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(thirdHarmonicInjectionF32(&stInput, 400.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
