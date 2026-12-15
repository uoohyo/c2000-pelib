/*!
 * @file test_limit_variants_f64.c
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
    double f64Output = 99.0;
    TEST_CHECK(limitUpperF64(3.0, 2.0, &f64Output) == CONTROL_OK && f64Output == 2.0);
    TEST_CHECK(limitUpperF64(-DBL_MAX, 2.0, &f64Output) == CONTROL_OK && f64Output == -DBL_MAX);
    TEST_CHECK(limitLowerF64(-3.0, -2.0, &f64Output) == CONTROL_OK && f64Output == -2.0);
    TEST_CHECK(limitLowerF64(DBL_MAX, -2.0, &f64Output) == CONTROL_OK && f64Output == DBL_MAX);
    for (int iValue = -1080; iValue <= 1080; ++iValue)
    {
        int iExpected = ((iValue + 1260) % 360) - 180;
        TEST_CHECK(wrapF64((double)iValue, -180.0, 180.0, &f64Output) == CONTROL_OK);
        TEST_CHECK(f64Output == (double)iExpected);
    }
    TEST_CHECK(wrapF64(DBL_MAX, -180.0, 180.0, &f64Output) == CONTROL_OK && f64Output == 128.0);
    TEST_CHECK(wrapF64(-DBL_MAX, -180.0, 180.0, &f64Output) == CONTROL_OK && f64Output == -128.0);
    TEST_CHECK(wrapF64(DBL_MAX, -DBL_MAX / 2.0, DBL_MAX / 2.0, &f64Output) == CONTROL_OK &&
               f64Output == 0.0);
    TEST_CHECK(wrapF64(-DBL_MAX, -DBL_MAX / 2.0, DBL_MAX / 2.0, &f64Output) == CONTROL_OK &&
               f64Output == 0.0);
    TEST_CHECK(wrapF64(DBL_MAX, -DBL_MAX, 0.0, &f64Output) == CONTROL_OK && f64Output == -DBL_MAX);
    TEST_CHECK(wrapF64(0.75, 0.5, 1.0, &f64Output) == CONTROL_OK && f64Output == 0.75);
    TEST_CHECK(wrapF64(1.0, 0.5, 1.0, &f64Output) == CONTROL_OK && f64Output == 0.5);
    TEST_CHECK(wrapF64(-DBL_TRUE_MIN, 0.0, 1.0, &f64Output) == CONTROL_OK && f64Output >= 0.0 &&
               f64Output < 1.0);
    f64Output = 99.0;
    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        TEST_CHECK(limitUpperF64(f64Invalid[iIndex], 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(limitLowerF64(1.0, f64Invalid[iIndex], &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF64(f64Invalid[iIndex], 0.0, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF64(0.0, f64Invalid[iIndex], 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(wrapF64(0.0, -1.0, f64Invalid[iIndex], &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == 99.0);
    }
    TEST_CHECK(wrapF64(0.0, 1.0, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(wrapF64(0.0, 1.0, -1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(wrapF64(0.0, -DBL_MAX, DBL_MAX, &f64Output) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Output == 99.0);
    TEST_CHECK(wrapF64(0.0, -1.0, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(limitUpperF64(0.0, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(limitLowerF64(0.0, -1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
