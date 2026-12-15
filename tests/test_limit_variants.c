/*!
 * @file test_limit_variants.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify one-sided limits and multi-turn wrapping at finite range extremes.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_limit.h"

// Test support
#include "test_support.h"

int main(void)
{
    float f32Output = 99.0F;
    TEST_CHECK(limitUpperF32(3.0F, 2.0F, &f32Output) == CONTROL_OK && f32Output == 2.0F);
    TEST_CHECK(limitUpperF32(-FLT_MAX, 2.0F, &f32Output) == CONTROL_OK && f32Output == -FLT_MAX);
    TEST_CHECK(limitLowerF32(-3.0F, -2.0F, &f32Output) == CONTROL_OK && f32Output == -2.0F);
    TEST_CHECK(limitLowerF32(FLT_MAX, -2.0F, &f32Output) == CONTROL_OK && f32Output == FLT_MAX);
    for (int iValue = -1080; iValue <= 1080; ++iValue)
    {
        int iExpected = ((iValue + 1260) % 360) - 180;
        TEST_CHECK(wrapF32((float)iValue, -180.0F, 180.0F, &f32Output) == CONTROL_OK);
        TEST_CHECK(f32Output == (float)iExpected);
    }
    TEST_CHECK(wrapF32(FLT_MAX, -180.0F, 180.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(wrapF32(-FLT_MAX, -180.0F, 180.0F, &f32Output) == CONTROL_OK && f32Output == 0.0F);
    TEST_CHECK(wrapF32(FLT_MAX, -FLT_MAX / 2.0F, FLT_MAX / 2.0F, &f32Output) == CONTROL_OK &&
               f32Output == 0.0F);
    TEST_CHECK(wrapF32(-FLT_MAX, -FLT_MAX / 2.0F, FLT_MAX / 2.0F, &f32Output) == CONTROL_OK &&
               f32Output == 0.0F);
    TEST_CHECK(wrapF32(FLT_MAX, -FLT_MAX, 0.0F, &f32Output) == CONTROL_OK && f32Output == -FLT_MAX);
    TEST_CHECK(wrapF32(0.75F, 0.5F, 1.0F, &f32Output) == CONTROL_OK && f32Output == 0.75F);
    TEST_CHECK(wrapF32(1.0F, 0.5F, 1.0F, &f32Output) == CONTROL_OK && f32Output == 0.5F);
    TEST_CHECK(wrapF32(-FLT_TRUE_MIN, 0.0F, 1.0F, &f32Output) == CONTROL_OK && f32Output >= 0.0F &&
               f32Output < 1.0F);
    f32Output = 99.0F;
    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(limitUpperF32(f32Invalid[iIndex], 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(limitLowerF32(1.0F, f32Invalid[iIndex], &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF32(f32Invalid[iIndex], 0.0F, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF32(0.0F, f32Invalid[iIndex], 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF32(0.0F, -1.0F, f32Invalid[iIndex], &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == 99.0F);
    }
    TEST_CHECK(wrapF32(0.0F, 1.0F, 1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(wrapF32(0.0F, 1.0F, -1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(wrapF32(0.0F, -FLT_MAX, FLT_MAX, &f32Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Output == 99.0F);
    TEST_CHECK(wrapF32(0.0F, -1.0F, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(limitUpperF32(0.0F, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(limitLowerF32(0.0F, -1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
