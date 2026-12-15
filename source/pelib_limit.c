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

CONTROL_STATUS limitUpperF32(float f32Input, float f32Max, float* pf32Output)
{
    if (pf32Output == NULL || !isfinite(f32Input) || !isfinite(f32Max))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    *pf32Output = f32Input > f32Max ? f32Max : f32Input;
    return CONTROL_OK;
}

CONTROL_STATUS limitLowerF32(float f32Input, float f32Min, float* pf32Output)
{
    if (pf32Output == NULL || !isfinite(f32Input) || !isfinite(f32Min))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    *pf32Output = f32Input < f32Min ? f32Min : f32Input;
    return CONTROL_OK;
}

CONTROL_STATUS wrapF32(float f32Input, float f32Lower, float f32Upper, float* pf32Output)
{
    if (pf32Output == NULL || !isfinite(f32Input) || !isfinite(f32Lower) || !isfinite(f32Upper) ||
        f32Lower >= f32Upper)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Width = f32Upper - f32Lower;
    if (!isfinite(f32Width) || f32Width <= 0.0F)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    if (f32Input >= f32Lower && f32Input < f32Upper)
    {
        *pf32Output = f32Input;
        return CONTROL_OK;
    }
    if (f32Input == f32Upper)
    {
        *pf32Output = f32Lower;
        return CONTROL_OK;
    }
    // Reduce each operand before subtracting so distant finite inputs cannot overflow.
    float f32InputRemainder = fmodf(f32Input, f32Width);
    float f32LowerRemainder = fmodf(f32Lower, f32Width);
    if (f32InputRemainder < 0.0F)
    {
        f32InputRemainder += f32Width;
    }
    if (f32LowerRemainder < 0.0F)
    {
        f32LowerRemainder += f32Width;
    }
    float f32Offset = f32InputRemainder >= f32LowerRemainder
                          ? f32InputRemainder - f32LowerRemainder
                          : f32Width - (f32LowerRemainder - f32InputRemainder);
    float f32Result = f32Lower + f32Offset;
    if (f32Result >= f32Upper)
    {
        f32Result = f32Lower;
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

CONTROL_STATUS limitUpperF64(double f64Input, double f64Max, double* pf64Output)
{
    if (pf64Output == NULL || !isfinite(f64Input) || !isfinite(f64Max))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    *pf64Output = f64Input > f64Max ? f64Max : f64Input;
    return CONTROL_OK;
}

CONTROL_STATUS limitLowerF64(double f64Input, double f64Min, double* pf64Output)
{
    if (pf64Output == NULL || !isfinite(f64Input) || !isfinite(f64Min))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    *pf64Output = f64Input < f64Min ? f64Min : f64Input;
    return CONTROL_OK;
}

CONTROL_STATUS wrapF64(double f64Input, double f64Lower, double f64Upper, double* pf64Output)
{
    if (pf64Output == NULL || !isfinite(f64Input) || !isfinite(f64Lower) || !isfinite(f64Upper) ||
        f64Lower >= f64Upper)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Width = f64Upper - f64Lower;
    if (!isfinite(f64Width) || f64Width <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    if (f64Input >= f64Lower && f64Input < f64Upper)
    {
        *pf64Output = f64Input;
        return CONTROL_OK;
    }
    if (f64Input == f64Upper)
    {
        *pf64Output = f64Lower;
        return CONTROL_OK;
    }
    // Reduce each operand before subtracting so distant finite inputs cannot overflow.
    double f64InputRemainder = fmod(f64Input, f64Width);
    double f64LowerRemainder = fmod(f64Lower, f64Width);
    if (f64InputRemainder < 0.0)
    {
        f64InputRemainder += f64Width;
    }
    if (f64LowerRemainder < 0.0)
    {
        f64LowerRemainder += f64Width;
    }
    double f64Offset = f64InputRemainder >= f64LowerRemainder
                           ? f64InputRemainder - f64LowerRemainder
                           : f64Width - (f64LowerRemainder - f64InputRemainder);
    double f64Result = f64Lower + f64Offset;
    if (f64Result >= f64Upper)
    {
        f64Result = f64Lower;
    }
    *pf64Output = f64Result;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
