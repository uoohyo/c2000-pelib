/*!
 * @file pelib_limit.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Clamp finite scalar values without modifying outputs on error.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_limit.h"

CONTROL_STATUS limitF32(float f32Input, float f32Min, float f32Max, float* pf32Output)
{
    if (pf32Output == NULL || !isfinite(f32Input) || !isfinite(f32Min) || !isfinite(f32Max) ||
        f32Min > f32Max)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Result = f32Input;
    if (f32Result < f32Min)
    {
        f32Result = f32Min;
    }
    else if (f32Result > f32Max)
    {
        f32Result = f32Max;
    }

    *pf32Output = f32Result;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS limitF64(double f64Input, double f64Min, double f64Max, double* pf64Output)
{
    if (pf64Output == NULL || !isfinite(f64Input) || !isfinite(f64Min) || !isfinite(f64Max) ||
        f64Min > f64Max)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Result = f64Input;
    if (f64Result < f64Min)
    {
        f64Result = f64Min;
    }
    else if (f64Result > f64Max)
    {
        f64Result = f64Max;
    }

    *pf64Output = f64Result;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
