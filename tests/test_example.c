/*!
 * @file test_example.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Validate the host example against a binary64 signal-chain reference.
 */

// Standard library
#include <math.h>

// Example
#include "control_loop.h"

// Test support
#include "test_support.h"

int main(void)
{
    double f64Alpha = -expm1(-6.283185307179586 * 20.0 * (double)0.001F);
    double f64Filtered = 0.0;
    double f64Integral = 0.0;
    double f64Duty = 0.0;
    for (int iSample = 0; iSample < 500; ++iSample)
    {
        double f64Voltage = (2048 + iSample) * (double)(3.3F / 4095.0F);
        f64Filtered += f64Alpha * (f64Voltage - f64Filtered);
        double f64Error = 2.5 - f64Filtered;
        double f64Increment = (double)0.001F * f64Error;
        double f64Proportional = (double)0.2F * f64Error;
        double f64Candidate = f64Proportional + f64Integral + f64Increment;
        if (!((f64Candidate > (double)0.95F && f64Increment > 0.0) ||
              (f64Candidate < 0.0 && f64Increment < 0.0)))
        {
            f64Integral += f64Increment;
        }
        f64Duty = fmin((double)0.95F, fmax(0.0, f64Proportional + f64Integral));
    }
    float f32Duty = -1.0F;
    float f32Other;
    TEST_CHECK(runControlLoopF32(&f32Duty) == CONTROL_OK);
    TEST_CHECK(checkNearF32(f32Duty, (float)f64Duty, 1e-6F, 1e-5F));
    TEST_CHECK(f32Duty >= 0.0F && f32Duty <= 0.95F);
    TEST_CHECK(runControlLoopF32(&f32Other) == CONTROL_OK && f32Other == f32Duty);
    TEST_CHECK(runControlLoopF32(NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
