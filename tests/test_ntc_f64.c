/*!
 * @file test_ntc_f64.c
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
    f64NtcConfig stConfig = {5.0, 10000.0, 10000.0, 25.0, 3950.0};
    double       f64Temperature = 99.0;
    double       f64Resistance = 99.0;
    TEST_CHECK(computeNtcResistanceF64(5.0, 10000.0, 2.5, &f64Resistance) == CONTROL_OK);
    TEST_CHECK(f64Resistance == 10000.0);
    TEST_CHECK(convertNtcF64(&stConfig, 2.5, &f64Temperature) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Temperature, 25.0, 1e-10, 0.0));
    const double f64Temperatures[] = {-20.0, 0.0, 50.0, 100.0};
    for (int iIndex = 0; iIndex < 4; ++iIndex)
    {
        double f64Resistance =
            10000.0 * exp(3950.0 * (1.0 / (f64Temperatures[iIndex] + 273.15) - 1.0 / 298.15));
        double f64Voltage = (double)(5.0 * f64Resistance / (10000.0 + f64Resistance));
        TEST_CHECK(convertNtcF64(&stConfig, f64Voltage, &f64Temperature) == CONTROL_OK);
        TEST_CHECK(checkNearF64(f64Temperature, f64Temperatures[iIndex], 1e-10, 0.0));
    }
    const double f64Invalid[] = {0.0, -1.0, 5.0, 6.0, NAN, INFINITY};
    for (int iIndex = 0; iIndex < 6; ++iIndex)
    {
        f64Temperature = 99.0;
        TEST_CHECK(convertNtcF64(&stConfig, f64Invalid[iIndex], &f64Temperature) ==
                   CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Temperature == 99.0);
    }
    for (int iField = 0; iField < 5; ++iField)
    {
        f64NtcConfig stInvalid = stConfig;
        switch (iField)
        {
        case 0:
            stInvalid.f64SupplyVoltage = 0.0;
            break;
        case 1:
            stInvalid.f64SeriesResistanceOhm = -1.0;
            break;
        case 2:
            stInvalid.f64NominalResistanceOhm = 0.0;
            break;
        case 3:
            stInvalid.f64ReferenceTemperatureC = -274.0;
            break;
        case 4:
            stInvalid.f64BetaKelvin = NAN;
            break;
        }
        TEST_CHECK(convertNtcF64(&stInvalid, 2.5, &f64Temperature) == CONTROL_INVALID_ARGUMENT);
        TEST_CHECK(f64Temperature == 99.0);
    }
    stConfig.f64BetaKelvin = 1.0;
    TEST_CHECK(convertNtcF64(&stConfig, 1.0, &f64Temperature) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Temperature == 99.0);
    TEST_CHECK(convertNtcF64(NULL, 2.5, &f64Temperature) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(convertNtcF64(&stConfig, 2.5, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(computeNtcResistanceF64(1.0, DBL_MAX, 0.5, &f64Resistance) == CONTROL_OK);
    TEST_CHECK(f64Resistance == DBL_MAX);
    TEST_CHECK(computeNtcResistanceF64(1.0, DBL_TRUE_MIN, 0.5, &f64Resistance) == CONTROL_OK);
    TEST_CHECK(f64Resistance == DBL_TRUE_MIN);
    f64Resistance = 99.0;
    TEST_CHECK(computeNtcResistanceF64(1.0, DBL_MAX, 0.75, &f64Resistance) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(f64Resistance == 99.0);
    TEST_CHECK(computeNtcResistanceF64(1.0, 1.0, 0.5, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
