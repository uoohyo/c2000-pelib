/*!
 * @file test_ntc.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate divider orientation, beta temperature and transactional domain failures.
 */

// Standard library
#include <float.h>
#include <math.h>

// Library
#include "pelib/pelib_sensor.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32NtcConfig stConfig = {5.0F, 10000.0F, 10000.0F, 25.0F, 3950.0F};
    float        f32Temperature = 99.0F;
    float        f32Resistance = 99.0F;
    TEST_CHECK(computeNtcResistanceF32(5.0F, 10000.0F, 2.5F, &f32Resistance) == CONTROL_OK);
    TEST_CHECK(f32Resistance == 10000.0F);
    TEST_CHECK(convertNtcF32(&stConfig, 2.5F, &f32Temperature) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Temperature, 25.0F, 0.001F, 0.0F));
    const float f32Temperatures[] = {-20.0F, 0.0F, 50.0F, 100.0F};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        double f64Resistance =
            10000.0 * exp(3950.0 * (1.0 / (f32Temperatures[iIndex] + 273.15) - 1.0 / 298.15));
        float f32Voltage = (float)(5.0 * f64Resistance / (10000.0 + f64Resistance));
        TEST_CHECK(convertNtcF32(&stConfig, f32Voltage, &f32Temperature) == CONTROL_OK);
        TEST_CHECK(checkNearF32(f32Temperature, f32Temperatures[iIndex], 0.001F, 0.0F));
    }
    const float f32Invalid[] = {0.0F, -1.0F, 5.0F, 6.0F, NAN, INFINITY};
    for (int iIndex = 0; iIndex < 6; ++iIndex)
    {
        f32Temperature = 99.0F;
        TEST_CHECK(convertNtcF32(&stConfig, f32Invalid[iIndex], &f32Temperature) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Temperature == 99.0F);
    }
    for (int iField = 0; iField < 5; ++iField)
    {
        f32NtcConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f32SupplyVoltage = 0.0F;
            break;
        case 1:
            stInvalid.f32SeriesResistanceOhm = -1.0F;
            break;
        case 2:
            stInvalid.f32NominalResistanceOhm = 0.0F;
            break;
        case 3:
            stInvalid.f32ReferenceTemperatureC = -274.0F;
            break;
        case 4:
            stInvalid.f32BetaKelvin = NAN;
            break;
        }
        TEST_CHECK(convertNtcF32(&stInvalid, 2.5F, &f32Temperature) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f32Temperature == 99.0F);
    }
    stConfig.f32BetaKelvin = 1.0F;
    TEST_CHECK(convertNtcF32(&stConfig, 1.0F, &f32Temperature) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Temperature == 99.0F);
    TEST_CHECK(convertNtcF32(NULL, 2.5F, &f32Temperature) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(convertNtcF32(&stConfig, 2.5F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computeNtcResistanceF32(1.0F, FLT_MAX, 0.5F, &f32Resistance) == CONTROL_OK);
    TEST_CHECK(f32Resistance == FLT_MAX);
    TEST_CHECK(computeNtcResistanceF32(1.0F, FLT_TRUE_MIN, 0.5F, &f32Resistance) == CONTROL_OK);
    TEST_CHECK(f32Resistance == FLT_TRUE_MIN);
    f32Resistance = 99.0F;
    TEST_CHECK(computeNtcResistanceF32(1.0F, FLT_MAX, 0.75F, &f32Resistance) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f32Resistance == 99.0F);
    TEST_CHECK(computeNtcResistanceF32(1.0F, 1.0F, 0.5F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
