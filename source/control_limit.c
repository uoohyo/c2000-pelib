/*!
 * @file control_limit.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Clamp finite scalar values without modifying outputs on error.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_limit.h"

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
