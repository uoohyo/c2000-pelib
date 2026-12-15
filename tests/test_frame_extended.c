/*!
 * @file test_frame_extended.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify line reconstruction, scaled normalization and independent rotation values.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_frame.h"
#include "pelib/pelib_util.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32ThreePhase stPhase = {4.0F, 1.0F, -2.0F};
    f32Line       stLine;
    TEST_CHECK(phaseToLineF32(&stPhase, &stLine) == CONTROL_OK);
    TEST_CHECK(stLine.f32Ab == 3.0F && stLine.f32Bc == 3.0F && stLine.f32Ca == -6.0F);
    f32ThreePhase stRestored;
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 3.0F && stRestored.f32B == 0.0F && stRestored.f32C == -3.0F);
    TEST_CHECK(twoLineToPhaseF32(3.0F, 3.0F, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 3.0F && stRestored.f32B == 0.0F && stRestored.f32C == -3.0F);
    f32Stationary stStationary;
    TEST_CHECK(twoLineToStationaryF32(3.0F, 3.0F, &stStationary) == CONTROL_OK);
    TEST_CHECK(stStationary.f32Alpha == 3.0F && stStationary.f32Zero == 0.0F);
    TEST_CHECK(checkNearF32(stStationary.f32Beta, CONTROL_SQRT_THREE_F32, 1e-6F, 1e-6F));
    f32ThreePhase stSaved = stRestored;
    stLine.f32Ca = -5.0F;
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSaved, &stRestored, sizeof(stSaved)) == 0);
    stLine = (f32Line){FLT_MAX, -FLT_MAX, 0.0F};
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(isfinite(stRestored.f32A) && isfinite(stRestored.f32B) && isfinite(stRestored.f32C));
    stLine = (f32Line){0.0F, 0.0F, 0.0F};
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 0.0F && stRestored.f32B == 0.0F && stRestored.f32C == 0.0F);
    stPhase = (f32ThreePhase){FLT_MAX, -FLT_MAX, 0.0F};
    f32Line stLineSaved = stLine;
    TEST_CHECK(phaseToLineF32(&stPhase, &stLine) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stLine, &stLineSaved, sizeof(stLine)) == 0);

    stStationary = (f32Stationary){3.0F, 4.0F, 2.0F};
    float f32Magnitude;
    TEST_CHECK(magnitudeStationaryF32(&stStationary, &f32Magnitude) == CONTROL_OK &&
               f32Magnitude == 5.0F);
    f32Stationary stUnit;
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stUnit.f32Alpha, 0.6F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stUnit.f32Beta, 0.8F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stUnit.f32Zero, 0.4F, 1e-6F, 0.0F));
    f32Rotating stRotating = {3.0F, 4.0F, 2.0F};
    f32Rotating stUnitRotating;
    TEST_CHECK(magnitudeRotatingF32(&stRotating, &f32Magnitude) == CONTROL_OK &&
               f32Magnitude == 5.0F);
    TEST_CHECK(normalizeRotatingF32(&stRotating, &stUnitRotating) == CONTROL_OK);
    TEST_CHECK(stUnitRotating.f32D == stUnit.f32Alpha && stUnitRotating.f32Q == stUnit.f32Beta &&
               stUnitRotating.f32Zero == stUnit.f32Zero);
    stStationary = (f32Stationary){FLT_MAX, FLT_MAX, FLT_MAX};
    TEST_CHECK(magnitudeStationaryF32(&stStationary, &f32Magnitude) == CONTROL_NUMERIC_ERROR &&
               f32Magnitude == 5.0F);
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stUnit.f32Alpha, CONTROL_INV_SQRT_TWO_F32, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stUnit.f32Beta, CONTROL_INV_SQRT_TWO_F32, 1e-6F, 0.0F));
    for (int iZero = -2; iZero <= 2; ++iZero)
    {
        stStationary = (f32Stationary){FLT_TRUE_MIN, FLT_TRUE_MIN, (float)iZero * FLT_TRUE_MIN};
        TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stUnit.f32Alpha, CONTROL_INV_SQRT_TWO_F32, 1e-6F, 0.0F));
        TEST_CHECK(checkNearF32(stUnit.f32Beta, CONTROL_INV_SQRT_TWO_F32, 1e-6F, 0.0F));
        TEST_CHECK(
            checkNearF32(stUnit.f32Zero, (float)iZero * CONTROL_INV_SQRT_TWO_F32, 1e-6F, 0.0F));
        stRotating =
            (f32Rotating){stStationary.f32Alpha, stStationary.f32Beta, stStationary.f32Zero};
        TEST_CHECK(normalizeRotatingF32(&stRotating, &stUnitRotating) == CONTROL_OK);
        TEST_CHECK(stUnitRotating.f32D == stUnit.f32Alpha &&
                   stUnitRotating.f32Q == stUnit.f32Beta &&
                   stUnitRotating.f32Zero == stUnit.f32Zero);
    }
    stStationary = (f32Stationary){0.75F, 0.75F, FLT_MAX};
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stUnit.f32Zero, (double)FLT_MAX * (4.0 / 3.0 / sqrt(2.0)), 0.0, 1e-6));
    f32Stationary stOverflowSaved = stUnit;
    stStationary = (f32Stationary){0.5F, 0.5F, FLT_MAX};
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stUnit, &stOverflowSaved, sizeof(stUnit)) == 0);
    stStationary = (f32Stationary){FLT_TRUE_MIN, 0.0F, 0.0F};
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_OK &&
               stUnit.f32Alpha == 1.0F);
    f32Stationary stUnitSaved = stUnit;
    stStationary = (f32Stationary){0.0F, 0.0F, 1.0F};
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stUnit, &stUnitSaved, sizeof(stUnit)) == 0);

    stStationary = (f32Stationary){0.0F, 1.0F, 0.25F};
    f32SinCos stSinCos = {1.0F, 0.0F};
    TEST_CHECK(parkSinCosF32(&stStationary, &stSinCos, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f32D == 1.0F && stRotating.f32Q == 0.0F && stRotating.f32Zero == 0.25F);
    f32Stationary stBack;
    TEST_CHECK(inverseParkSinCosF32(&stRotating, &stSinCos, &stBack) == CONTROL_OK);
    TEST_CHECK(stBack.f32Alpha == 0.0F && stBack.f32Beta == 1.0F && stBack.f32Zero == 0.25F);
    TEST_CHECK(parkNegativeF32(&stStationary, CONTROL_HALF_PI_F32, &stRotating) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stRotating.f32D, -1.0F, 1e-6F, 0.0F));
    TEST_CHECK(inverseParkNegativeF32(&stRotating, CONTROL_HALF_PI_F32, &stBack) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stBack.f32Alpha, 0.0F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stBack.f32Beta, 1.0F, 1e-6F, 0.0F));
    f32Rotating stMeasured = {1.1F, -0.2F, 0.3F};
    f32Rotating stOpposite = {0.2F, 0.1F, 0.0F};
    TEST_CHECK(decoupleRotatingF32(&stMeasured, &stOpposite, CONTROL_HALF_PI_F32, &stRotating) ==
               CONTROL_OK);
    TEST_CHECK(checkNearF32(stRotating.f32D, 1.0F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stRotating.f32Q, 0.0F, 1e-6F, 0.0F));
    TEST_CHECK(stRotating.f32Zero == 0.3F);
    TEST_CHECK(decoupleRotatingSinCosF32(&stMeasured, &stOpposite, &stSinCos, &stRotating) ==
               CONTROL_OK);
    TEST_CHECK(checkNearF32(stRotating.f32D, 1.0F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stRotating.f32Q, 0.0F, 1e-6F, 0.0F));
    f32Rotating stRotatingSaved = stRotating;
    stSinCos.f32Cos = NAN;
    TEST_CHECK(decoupleRotatingSinCosF32(&stMeasured, &stOpposite, &stSinCos, &stRotating) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkSinCosF32(&stStationary, &stSinCos, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(decoupleRotatingF32(&stMeasured, &stOpposite, INFINITY, &stRotating) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stRotating, &stRotatingSaved, sizeof(stRotating)) == 0);
    TEST_CHECK(lineToPhaseF32(NULL, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToPhaseF32(NAN, 0.0F, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToStationaryF32(0.0F, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(magnitudeStationaryF32(NULL, &f32Magnitude) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(normalizeRotatingF32(&stRotating, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToPhaseF32(6.0F, -3.0F, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 3.0F && stRestored.f32B == -3.0F && stRestored.f32C == 0.0F);
    stLine = (f32Line){6.0F, -3.0F, -3.0F};
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 3.0F && stRestored.f32B == -3.0F && stRestored.f32C == 0.0F);
    stLine = (f32Line){1.0F, -1.0F, 32.0F * FLT_EPSILON};
    TEST_CHECK(lineToPhaseF32(&stLine, &stRestored) == CONTROL_INVALID_ARGUMENT);
    stStationary = (f32Stationary){FLT_TRUE_MIN, 0.0F, FLT_MAX};
    stUnitSaved = stUnit;
    TEST_CHECK(normalizeStationaryF32(&stStationary, &stUnit) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stUnit, &stUnitSaved, sizeof(stUnit)) == 0);
    return EXIT_SUCCESS;
}
