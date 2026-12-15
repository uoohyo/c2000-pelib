/*!
 * @file test_angle_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify multi-turn angle stepping, speed compensation and reusable trigonometry.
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
    f64Angle stAngle = {CONTROL_HALF_PI_F64, 4.0 * CONTROL_TWO_PI_F64};
    f64Angle stOutput;
    TEST_CHECK(stepAngleF64(&stAngle, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64Rad, CONTROL_HALF_PI_F64, 1e-13, 0.0));
    TEST_CHECK(stOutput.f64RadPerSec == stAngle.f64RadPerSec);
    stAngle.f64RadPerSec = -4.0 * CONTROL_TWO_PI_F64;
    TEST_CHECK(stepAngleF64(&stAngle, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64Rad, CONTROL_HALF_PI_F64, 1e-13, 0.0));
    stAngle = (f64Angle){CONTROL_HALF_PI_F64, 1.0};
    TEST_CHECK(compensateAngleF64(&stAngle, -2.0, -CONTROL_PI_F64, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64Rad, 3.0 * CONTROL_HALF_PI_F64, 1e-13, 0.0));
    TEST_CHECK(stOutput.f64RadPerSec == -1.0);
    stAngle = (f64Angle){7.0 * CONTROL_PI_F64 + CONTROL_PI_F64 / 4.0, 2.0};
    TEST_CHECK(foldAngleHalfRangeF64(&stAngle, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64Rad, CONTROL_PI_F64 / 4.0, 2e-13, 0.0));
    TEST_CHECK(stOutput.f64RadPerSec == 2.0);
    stAngle.f64Rad = -CONTROL_PI_F64 / 4.0;
    TEST_CHECK(foldAngleHalfRangeF64(&stAngle, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stOutput.f64Rad, 3.0 * CONTROL_PI_F64 / 4.0, 1e-13, 0.0));
    stAngle.f64Rad = CONTROL_PI_F64;
    TEST_CHECK(foldAngleHalfRangeF64(&stAngle, &stOutput) == CONTROL_OK && stOutput.f64Rad == 0.0);
    stAngle = (f64Angle){DBL_MAX, DBL_MAX};
    TEST_CHECK(stepAngleF64(&stAngle, 1.0, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Rad >= 0.0 && stOutput.f64Rad < CONTROL_TWO_PI_F64);
    TEST_CHECK(compensateAngleF64(&stAngle, 0.0, DBL_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f64Rad >= 0.0 && stOutput.f64Rad < CONTROL_TWO_PI_F64);
    f64Angle stSaved = stOutput;
    TEST_CHECK(stepAngleF64(&stAngle, 2.0, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(compensateAngleF64(&stAngle, DBL_MAX, 0.0, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(stepAngleF64(&stAngle, 0.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    stAngle.f64Rad = NAN;
    TEST_CHECK(stepAngleF64(&stAngle, 1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(foldAngleHalfRangeF64(&stAngle, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(stepAngleF64(NULL, 1.0, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(compensateAngleF64(&stAngle, 0.0, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(foldAngleHalfRangeF64(NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);

    f64SinCos stSinCos;
    TEST_CHECK(trigonometricF64(0.0, &stSinCos) == CONTROL_OK);
    TEST_CHECK(stSinCos.f64Sin == 0.0 && stSinCos.f64Cos == 1.0);
    TEST_CHECK(trigonometricF64(CONTROL_HALF_PI_F64, &stSinCos) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stSinCos.f64Sin, 1.0, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stSinCos.f64Cos, 0.0, 1e-13, 0.0));
    TEST_CHECK(trigonometricDoubleAngleF64(CONTROL_PI_F64 / 4.0, &stSinCos) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stSinCos.f64Sin, 1.0, 1e-13, 0.0));
    TEST_CHECK(checkNearF64(stSinCos.f64Cos, 0.0, 1e-13, 0.0));
    TEST_CHECK(trigonometricDoubleAngleF64(DBL_MAX, &stSinCos) == CONTROL_OK);
    TEST_CHECK(isfinite(stSinCos.f64Sin) && isfinite(stSinCos.f64Cos));
    TEST_CHECK(checkNearF64(stSinCos.f64Sin * stSinCos.f64Sin + stSinCos.f64Cos * stSinCos.f64Cos,
                            1.0, 1e-13, 0.0));
    f64SinCos stPairSaved = stSinCos;
    TEST_CHECK(trigonometricF64(NAN, &stSinCos) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(trigonometricDoubleAngleF64(INFINITY, &stSinCos) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSinCos, &stPairSaved, sizeof(stSinCos)) == 0);
    TEST_CHECK(trigonometricF64(0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
