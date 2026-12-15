/*!
 * @file pelib_pwm.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Checked conversion from normalized duties to unsigned timer counts.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_pwm.h"

static CONTROL_STATUS dutyToCompare(double f64Duty, uint32_t u32Period, uint32_t* pu32Compare)
{
    if (pu32Compare == NULL || !isfinite(f64Duty) || u32Period == 0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (f64Duty <= 0.0)
    {
        *pu32Compare = 0;
    }
    else if (f64Duty >= 1.0)
    {
        *pu32Compare = u32Period;
    }
    else
    {
        double f64Rounded = floor(f64Duty * (double)u32Period + 0.5);
        *pu32Compare = (uint32_t)f64Rounded;
    }
    return CONTROL_OK;
}

CONTROL_STATUS dutyToCompareF32(float f32Duty, uint32_t u32Period, uint32_t* pu32Compare)
{
    return dutyToCompare((double)f32Duty, u32Period, pu32Compare);
}

#if PELIB_ENABLE_F64

CONTROL_STATUS dutyToCompareF64(double f64Duty, uint32_t u32Period, uint32_t* pu32Compare)
{
    return dutyToCompare(f64Duty, u32Period, pu32Compare);
}

#endif // PELIB_ENABLE_F64
