/*!
 * @file test_support.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify test checks and floating-point comparison behavior.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Test support
#include "test_support.h"

int main(int iArgumentCount, char** ppcArguments)
{
    if (iArgumentCount == 2)
    {
        if (strcmp(ppcArguments[1], "condition") == 0)
        {
            TEST_CHECK(false);
        }
        else if (strcmp(ppcArguments[1], "nan") == 0)
        {
            TEST_CHECK(checkNearF32(NAN, 0.0F, 1.0e-6F, 1.0e-5F));
        }
        else if (strcmp(ppcArguments[1], "mismatch") == 0)
        {
            TEST_CHECK(checkNearF32(1.0F, 2.0F, 1.0e-6F, 1.0e-5F));
        }
        else
        {
            return EXIT_FAILURE;
        }

        return EXIT_SUCCESS;
    }

    TEST_CHECK(checkNearF32(1.0F, 1.0F, 0.0F, 0.0F));
    TEST_CHECK(checkNearF32(0.125F, 0.0F, 0.125F, 0.0F));
    TEST_CHECK(!checkNearF32(0.25F, 0.0F, 0.125F, 0.0F));
    TEST_CHECK(checkNearF32(8.5F, 8.0F, 0.0F, 0.0625F));
    TEST_CHECK(!checkNearF32(9.0F, 8.0F, 0.0F, 0.0625F));
    TEST_CHECK(!checkNearF32(NAN, 0.0F, 1.0F, 1.0F));
    TEST_CHECK(!checkNearF32(0.0F, NAN, 1.0F, 1.0F));
    TEST_CHECK(!checkNearF32(INFINITY, INFINITY, 1.0F, 1.0F));
    TEST_CHECK(!checkNearF32(0.0F, 0.0F, -1.0F, 0.0F));
    TEST_CHECK(!checkNearF32(0.0F, 0.0F, 0.0F, -1.0F));
    TEST_CHECK(!checkNearF32(0.0F, 0.0F, NAN, 0.0F));
    TEST_CHECK(!checkNearF32(0.0F, 0.0F, 0.0F, INFINITY));
    TEST_CHECK(!checkNearF32(FLT_MAX, -FLT_MAX, 0.0F, 1.0F));

    return EXIT_SUCCESS;
}
