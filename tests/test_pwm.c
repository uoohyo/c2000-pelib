/*!
 * @file test_pwm.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify duty saturation, nearest-count rounding and full-width timer endpoints.
 */

// Standard library
#include <math.h>
#include <stdint.h>

// Library
#include "pelib/pelib_pwm.h"

// Test support
#include "test_support.h"

int main(void)
{
    uint32_t u32Output = 17;
    TEST_CHECK(dutyToCompareF32(0.5F, UINT32_MAX, &u32Output) == CONTROL_OK);
    TEST_CHECK(u32Output == UINT32_C(2147483648));
    TEST_CHECK(dutyToCompareF32(1.0F, UINT32_MAX, &u32Output) == CONTROL_OK &&
               u32Output == UINT32_MAX);
    TEST_CHECK(dutyToCompareF32(-1.0F, UINT32_MAX, &u32Output) == CONTROL_OK && u32Output == 0);
    TEST_CHECK(dutyToCompareF32(2.0F, UINT32_MAX, &u32Output) == CONTROL_OK &&
               u32Output == UINT32_MAX);
    TEST_CHECK(dutyToCompareF32(0.125F, 4, &u32Output) == CONTROL_OK && u32Output == 1);
    TEST_CHECK(dutyToCompareF32(0.124F, 4, &u32Output) == CONTROL_OK && u32Output == 0);
    for (uint32_t u32Index = 0; u32Index <= 4096; ++u32Index)
    {
        TEST_CHECK(dutyToCompareF32((float)u32Index / 4096.0F, 4096, &u32Output) == CONTROL_OK);
        TEST_CHECK(u32Output == u32Index);
    }
    TEST_CHECK(dutyToCompareF32(NAN, 1000, &u32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(dutyToCompareF32(INFINITY, 1000, &u32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(dutyToCompareF32(0.5F, 0, &u32Output) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(u32Output == 4096);
    TEST_CHECK(dutyToCompareF32(0.5F, 1000, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
