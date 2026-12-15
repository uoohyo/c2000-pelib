/*!
 * @file test_angle.c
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
    f32Angle stAngle = {CONTROL_HALF_PI_F32, 4.0F * CONTROL_TWO_PI_F32};
    f32Angle stOutput;
    TEST_CHECK(stepAngleF32(&stAngle, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32Rad, CONTROL_HALF_PI_F32, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.f32RadPerSec == stAngle.f32RadPerSec);
    stAngle.f32RadPerSec = -4.0F * CONTROL_TWO_PI_F32;
    TEST_CHECK(stepAngleF32(&stAngle, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32Rad, CONTROL_HALF_PI_F32, 1e-6F, 0.0F));
    stAngle = (f32Angle){CONTROL_HALF_PI_F32, 1.0F};
    TEST_CHECK(compensateAngleF32(&stAngle, -2.0F, -CONTROL_PI_F32, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32Rad, 3.0F * CONTROL_HALF_PI_F32, 1e-6F, 0.0F));
    TEST_CHECK(stOutput.f32RadPerSec == -1.0F);
    stAngle = (f32Angle){7.0F * CONTROL_PI_F32 + CONTROL_PI_F32 / 4.0F, 2.0F};
    TEST_CHECK(foldAngleHalfRangeF32(&stAngle, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32Rad, CONTROL_PI_F32 / 4.0F, 2e-6F, 0.0F));
    TEST_CHECK(stOutput.f32RadPerSec == 2.0F);
    stAngle.f32Rad = -CONTROL_PI_F32 / 4.0F;
    TEST_CHECK(foldAngleHalfRangeF32(&stAngle, &stOutput) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stOutput.f32Rad, 3.0F * CONTROL_PI_F32 / 4.0F, 1e-6F, 0.0F));
    stAngle.f32Rad = CONTROL_PI_F32;
    TEST_CHECK(foldAngleHalfRangeF32(&stAngle, &stOutput) == CONTROL_OK && stOutput.f32Rad == 0.0F);
    stAngle = (f32Angle){FLT_MAX, FLT_MAX};
    TEST_CHECK(stepAngleF32(&stAngle, 1.0F, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Rad >= 0.0F && stOutput.f32Rad < CONTROL_TWO_PI_F32);
    TEST_CHECK(compensateAngleF32(&stAngle, 0.0F, FLT_MAX, &stOutput) == CONTROL_OK);
    TEST_CHECK(stOutput.f32Rad >= 0.0F && stOutput.f32Rad < CONTROL_TWO_PI_F32);
    f32Angle stSaved = stOutput;
    TEST_CHECK(stepAngleF32(&stAngle, 2.0F, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(compensateAngleF32(&stAngle, FLT_MAX, 0.0F, &stOutput) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(stepAngleF32(&stAngle, 0.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    stAngle.f32Rad = NAN;
    TEST_CHECK(stepAngleF32(&stAngle, 1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(foldAngleHalfRangeF32(&stAngle, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stOutput, &stSaved, sizeof(stOutput)) == 0);
    TEST_CHECK(stepAngleF32(NULL, 1.0F, &stOutput) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(compensateAngleF32(&stAngle, 0.0F, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(foldAngleHalfRangeF32(NULL, &stOutput) == CONTROL_INVALID_ARGUMENT);

    f32SinCos stSinCos;
    TEST_CHECK(trigonometricF32(0.0F, &stSinCos) == CONTROL_OK);
    TEST_CHECK(stSinCos.f32Sin == 0.0F && stSinCos.f32Cos == 1.0F);
    TEST_CHECK(trigonometricF32(CONTROL_HALF_PI_F32, &stSinCos) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stSinCos.f32Sin, 1.0F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stSinCos.f32Cos, 0.0F, 1e-6F, 0.0F));
    TEST_CHECK(trigonometricDoubleAngleF32(CONTROL_PI_F32 / 4.0F, &stSinCos) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stSinCos.f32Sin, 1.0F, 1e-6F, 0.0F));
    TEST_CHECK(checkNearF32(stSinCos.f32Cos, 0.0F, 1e-6F, 0.0F));
    TEST_CHECK(trigonometricDoubleAngleF32(FLT_MAX, &stSinCos) == CONTROL_OK);
    TEST_CHECK(isfinite(stSinCos.f32Sin) && isfinite(stSinCos.f32Cos));
    TEST_CHECK(checkNearF32(stSinCos.f32Sin * stSinCos.f32Sin + stSinCos.f32Cos * stSinCos.f32Cos,
                            1.0F, 1e-6F, 0.0F));
    f32SinCos stPairSaved = stSinCos;
    TEST_CHECK(trigonometricF32(NAN, &stSinCos) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(trigonometricDoubleAngleF32(INFINITY, &stSinCos) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stSinCos, &stPairSaved, sizeof(stSinCos)) == 0);
    TEST_CHECK(trigonometricF32(0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
