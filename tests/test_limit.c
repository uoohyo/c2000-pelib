/*!
 * @file test_limit.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify scalar limits and error-output preservation.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_limit.h"

// Test support
#include "test_support.h"

int main(void)
{
    float f32Output = 99.0F;
    TEST_CHECK(limitF32(0.5F, -1.0F, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 0.5F);
    TEST_CHECK(limitF32(-2.0F, -1.0F, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == -1.0F);
    TEST_CHECK(limitF32(2.0F, -1.0F, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 1.0F);
    TEST_CHECK(limitF32(7.0F, 3.0F, 3.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 3.0F);
    TEST_CHECK(limitF32(FLT_MAX, -FLT_MAX, FLT_MAX, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == FLT_MAX);
    TEST_CHECK(limitF32(-1.0F, -1.0F, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == -1.0F);
    TEST_CHECK(limitF32(1.0F, -1.0F, 1.0F, &f32Output) == CONTROL_OK);
    TEST_CHECK(f32Output == 1.0F);

    const float f32Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        f32Output = 99.0F;
        TEST_CHECK(limitF32(f32Invalid[iIndex], -1.0F, 1.0F, &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == 99.0F);
        TEST_CHECK(limitF32(0.0F, f32Invalid[iIndex], 1.0F, &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == 99.0F);
        TEST_CHECK(limitF32(0.0F, -1.0F, f32Invalid[iIndex], &f32Output) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Output == 99.0F);
    }
    TEST_CHECK(limitF32(0.0F, 1.0F, -1.0F, &f32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(f32Output == 99.0F);
    TEST_CHECK(limitF32(0.0F, -1.0F, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
