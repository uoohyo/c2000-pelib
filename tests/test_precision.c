/*!
 * @file test_precision.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify numeric build settings and overflow-safe comparison budgets.
 */

// Standard library
#include <float.h>
#include <math.h>

// Library
#include "control/control_status.h"

// Test support
#include "test_support.h"

int main(void)
{
    TEST_CHECK(PELIB_ENABLE_F64 == 0 || PELIB_ENABLE_F64 == 1);
    TEST_CHECK(checkNearF64(DBL_MAX, DBL_MAX, 0.0, 0.0));
    TEST_CHECK(!checkNearF64(DBL_MAX, -DBL_MAX, 0.0, 1.0));
    TEST_CHECK(checkNearF64(DBL_MAX, -DBL_MAX, 0.0, 2.0));
    TEST_CHECK(checkNearF64(DBL_MAX, -DBL_MAX, DBL_MAX, 1.0));
    TEST_CHECK(!checkNearF64(DBL_MAX, -DBL_MAX, DBL_MAX / 2.0, 1.0));
    TEST_CHECK(checkNearF64(0.125, 0.0, 0.125, 0.0));
    TEST_CHECK(!checkNearF64(0.25, 0.0, 0.125, 0.0));
    TEST_CHECK(checkNearF64(8.5, 8.0, 0.0, 0.0625));
    TEST_CHECK(!checkNearF64(9.0, 8.0, 0.0, 0.0625));
    TEST_CHECK(!checkNearF64(NAN, 0.0, 1.0, 1.0));
    TEST_CHECK(!checkNearF64(0.0, NAN, 1.0, 1.0));
    TEST_CHECK(!checkNearF64(INFINITY, INFINITY, 1.0, 1.0));
    TEST_CHECK(!checkNearF64(0.0, 0.0, -1.0, 0.0));
    TEST_CHECK(!checkNearF64(0.0, 0.0, 0.0, -1.0));
    TEST_CHECK(!checkNearF64(0.0, 0.0, NAN, 0.0));
    TEST_CHECK(!checkNearF64(0.0, 0.0, 0.0, INFINITY));
    TEST_CHECK(checkNearF64(DBL_MIN, 0.0, DBL_MIN, 0.0));
    TEST_CHECK(!checkNearF64(DBL_MIN, 0.0, DBL_MIN / 2.0, 0.0));
    return EXIT_SUCCESS;
}
