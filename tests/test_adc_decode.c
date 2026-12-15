/*!
 * @file test_adc_decode.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify all signed 18-bit codes and serial word ordering without bit fields.
 */

// Standard library
#include <stddef.h>
#include <stdint.h>

// Library
#include "pelib/pelib_sensor.h"

// Test support
#include "test_support.h"

int main(void)
{
    for (uint32_t u32Code = 0; u32Code < 262144U; ++u32Code)
    {
        int32_t i32Expected = u32Code < 131072U ? (int32_t)u32Code : (int32_t)u32Code - 262144;
        int32_t i32Result;
        TEST_CHECK(decodeAdc18(u32Code, &i32Result) == CONTROL_OK);
        TEST_CHECK(i32Result == i32Expected);
        uint32_t u32Serial = (u32Code << 2) | 3U;
        TEST_CHECK(decodeAdc18Serial((uint16_t)(u32Serial >> 10), (uint16_t)(u32Serial & 1023U),
                                     &i32Result) == CONTROL_OK);
        TEST_CHECK(i32Result == i32Expected);
    }
    int32_t i32Result = 99;
    TEST_CHECK(decodeAdc18(262144U, &i32Result) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(i32Result == 99);
    TEST_CHECK(decodeAdc18(UINT32_MAX, &i32Result) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(i32Result == 99);
    TEST_CHECK(decodeAdc18(0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(decodeAdc18Serial(1024, 0, &i32Result) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(decodeAdc18Serial(0, 1024, &i32Result) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(i32Result == 99);
    TEST_CHECK(decodeAdc18Serial(0, 0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
