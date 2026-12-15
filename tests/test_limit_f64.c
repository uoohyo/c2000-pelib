/*!
 * @file test_limit_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify scalar limits and error-output preservation.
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
    TEST_CHECK(limitF64(0.5, -1.0, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 0.5);
    TEST_CHECK(limitF64(-2.0, -1.0, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == -1.0);
    TEST_CHECK(limitF64(2.0, -1.0, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 1.0);
    TEST_CHECK(limitF64(7.0, 3.0, 3.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 3.0);
    TEST_CHECK(limitF64(DBL_MAX, -DBL_MAX, DBL_MAX, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == DBL_MAX);
    TEST_CHECK(limitF64(-1.0, -1.0, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == -1.0);
    TEST_CHECK(limitF64(1.0, -1.0, 1.0, &f64Output) == CONTROL_OK);
    TEST_CHECK(f64Output == 1.0);

    const double f64Invalid[] = {NAN, INFINITY, -INFINITY};
    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
        f64Output = 99.0;
        TEST_CHECK(limitF64(f64Invalid[iIndex], -1.0, 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == 99.0);
        TEST_CHECK(limitF64(0.0, f64Invalid[iIndex], 1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == 99.0);
        TEST_CHECK(limitF64(0.0, -1.0, f64Invalid[iIndex], &f64Output) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Output == 99.0);
    }
    TEST_CHECK(limitF64(0.0, 1.0, -1.0, &f64Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(f64Output == 99.0);
    TEST_CHECK(limitF64(0.0, -1.0, 1.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
