/*!
 * @file test_frame_extended_f64.c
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
    f64ThreePhase stPhase = {4.0, 1.0, -2.0};
    f64Line       stLine;
    TEST_CHECK(phaseToLineF64(&stPhase, &stLine) == CONTROL_OK);
    TEST_CHECK(stLine.f64Ab == 3.0 && stLine.f64Bc == 3.0 && stLine.f64Ca == -6.0);
    f64ThreePhase stRestored;
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 3.0 && stRestored.f64B == 0.0 && stRestored.f64C == -3.0);
    TEST_CHECK(twoLineToPhaseF64(3.0, 3.0, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 3.0 && stRestored.f64B == 0.0 && stRestored.f64C == -3.0);
    f64Stationary stStationary;
    TEST_CHECK(twoLineToStationaryF64(3.0, 3.0, &stStationary) == CONTROL_OK);
    TEST_CHECK(stStationary.f64Alpha == 3.0 && stStationary.f64Zero == 0.0);
    TEST_CHECK(checkNearF64(stStationary.f64Beta, CONTROL_SQRT_THREE_F64, 1e-13, 1e-13));
    f64ThreePhase stSaved = stRestored;
    stLine.f64Ca = -5.0;
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSaved, &stRestored, sizeof(stSaved)) == 0);
    stLine = (f64Line){DBL_MAX, -DBL_MAX, 0.0};
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(isfinite(stRestored.f64A) && isfinite(stRestored.f64B) && isfinite(stRestored.f64C));
    stLine = (f64Line){0.0, 0.0, 0.0};
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 0.0 && stRestored.f64B == 0.0 && stRestored.f64C == 0.0);
    stPhase = (f64ThreePhase){DBL_MAX, -DBL_MAX, 0.0};
    f64Line stLineSaved = stLine;
    TEST_CHECK(phaseToLineF64(&stPhase, &stLine) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stLine, &stLineSaved, sizeof(stLine)) == 0);

    stStationary = (f64Stationary){3.0, 4.0, 2.0};
    double f64Magnitude;
    TEST_CHECK(magnitudeStationaryF64(&stStationary, &f64Magnitude) == CONTROL_OK &&
               f64Magnitude == 5.0);
    f64Stationary stUnit;
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stUnit.f64Alpha, 0.6, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stUnit.f64Beta, 0.8, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stUnit.f64Zero, 0.4, 1e-13, 0.0));
    f64Rotating stRotating = {3.0, 4.0, 2.0};
    f64Rotating stUnitRotating;
    TEST_CHECK(magnitudeRotatingF64(&stRotating, &f64Magnitude) == CONTROL_OK &&
               f64Magnitude == 5.0);
    TEST_CHECK(normalizeRotatingF64(&stRotating, &stUnitRotating) == CONTROL_OK);
    TEST_CHECK(stUnitRotating.f64D == stUnit.f64Alpha && stUnitRotating.f64Q == stUnit.f64Beta &&
               stUnitRotating.f64Zero == stUnit.f64Zero);
    stStationary = (f64Stationary){DBL_MAX, DBL_MAX, DBL_MAX};
    TEST_CHECK(magnitudeStationaryF64(&stStationary, &f64Magnitude) == CONTROL_NUMERIC_ERROR &&
               f64Magnitude == 5.0);
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stUnit.f64Alpha, CONTROL_INV_SQRT_TWO_F64, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stUnit.f64Beta, CONTROL_INV_SQRT_TWO_F64, 1e-13, 0.0));
    for (int iZero = -2; iZero <= 2; ++iZero)
    {
        stStationary = (f64Stationary){DBL_TRUE_MIN, DBL_TRUE_MIN, (double)iZero * DBL_TRUE_MIN};
        TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stUnit.f64Alpha, CONTROL_INV_SQRT_TWO_F64, 1e-15, 0.0));
        TEST_CHECK(checkNearF64(stUnit.f64Beta, CONTROL_INV_SQRT_TWO_F64, 1e-15, 0.0));
        TEST_CHECK(
            checkNearF64(stUnit.f64Zero, (double)iZero * CONTROL_INV_SQRT_TWO_F64, 1e-15, 0.0));
        stRotating =
            (f64Rotating){stStationary.f64Alpha, stStationary.f64Beta, stStationary.f64Zero};
        TEST_CHECK(normalizeRotatingF64(&stRotating, &stUnitRotating) == CONTROL_OK);
        TEST_CHECK(stUnitRotating.f64D == stUnit.f64Alpha &&
                   stUnitRotating.f64Q == stUnit.f64Beta &&
                   stUnitRotating.f64Zero == stUnit.f64Zero);
    }
    stStationary = (f64Stationary){0.75, 0.75, DBL_MAX};
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stUnit.f64Zero, (double)DBL_MAX * (4.0 / 3.0 / sqrt(2.0)), 0.0, 1e-15));
    f64Stationary stOverflowSaved = stUnit;
    stStationary = (f64Stationary){0.5, 0.5, DBL_MAX};
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stUnit, &stOverflowSaved, sizeof(stUnit)) == 0);
    stStationary = (f64Stationary){DBL_TRUE_MIN, 0.0, 0.0};
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_OK &&
               stUnit.f64Alpha == 1.0);
    f64Stationary stUnitSaved = stUnit;
    stStationary = (f64Stationary){0.0, 0.0, 1.0};
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stUnit, &stUnitSaved, sizeof(stUnit)) == 0);

    stStationary = (f64Stationary){0.0, 1.0, 0.25};
    f64SinCos stSinCos = {1.0, 0.0};
    TEST_CHECK(parkSinCosF64(&stStationary, &stSinCos, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f64D == 1.0 && stRotating.f64Q == 0.0 && stRotating.f64Zero == 0.25);
    f64Stationary stBack;
    TEST_CHECK(inverseParkSinCosF64(&stRotating, &stSinCos, &stBack) == CONTROL_OK);
    TEST_CHECK(stBack.f64Alpha == 0.0 && stBack.f64Beta == 1.0 && stBack.f64Zero == 0.25);
    TEST_CHECK(parkNegativeF64(&stStationary, CONTROL_HALF_PI_F64, &stRotating) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stRotating.f64D, -1.0, 1e-13, 0.0));
    TEST_CHECK(inverseParkNegativeF64(&stRotating, CONTROL_HALF_PI_F64, &stBack) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stBack.f64Alpha, 0.0, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stBack.f64Beta, 1.0, 1e-13, 0.0));
    f64Rotating stMeasured = {1.1, -0.2, 0.3};
    f64Rotating stOpposite = {0.2, 0.1, 0.0};
    TEST_CHECK(decoupleRotatingF64(&stMeasured, &stOpposite, CONTROL_HALF_PI_F64, &stRotating) ==
               CONTROL_OK);
    TEST_CHECK(checkNearF64(stRotating.f64D, 1.0, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stRotating.f64Q, 0.0, 1e-13, 0.0));
    TEST_CHECK(stRotating.f64Zero == 0.3);
    TEST_CHECK(decoupleRotatingSinCosF64(&stMeasured, &stOpposite, &stSinCos, &stRotating) ==
               CONTROL_OK);
    TEST_CHECK(checkNearF64(stRotating.f64D, 1.0, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stRotating.f64Q, 0.0, 1e-13, 0.0));
    f64Rotating stRotatingSaved = stRotating;
    stSinCos.f64Cos = NAN;
    TEST_CHECK(decoupleRotatingSinCosF64(&stMeasured, &stOpposite, &stSinCos, &stRotating) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkSinCosF64(&stStationary, &stSinCos, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(decoupleRotatingF64(&stMeasured, &stOpposite, INFINITY, &stRotating) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stRotating, &stRotatingSaved, sizeof(stRotating)) == 0);
    TEST_CHECK(lineToPhaseF64(NULL, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToPhaseF64(NAN, 0.0, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToStationaryF64(0.0, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(magnitudeStationaryF64(NULL, &f64Magnitude) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(normalizeRotatingF64(&stRotating, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(twoLineToPhaseF64(6.0, -3.0, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 3.0 && stRestored.f64B == -3.0 && stRestored.f64C == 0.0);
    stLine = (f64Line){6.0, -3.0, -3.0};
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 3.0 && stRestored.f64B == -3.0 && stRestored.f64C == 0.0);
    stLine = (f64Line){1.0, -1.0, 32.0 * DBL_EPSILON};
    TEST_CHECK(lineToPhaseF64(&stLine, &stRestored) == CONTROL_INVALID_ARGUMENT);
    stStationary = (f64Stationary){DBL_TRUE_MIN, 0.0, DBL_MAX};
    stUnitSaved = stUnit;
    TEST_CHECK(normalizeStationaryF64(&stStationary, &stUnit) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stUnit, &stUnitSaved, sizeof(stUnit)) == 0);
    return EXIT_SUCCESS;
}
