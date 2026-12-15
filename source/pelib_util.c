/*!
 * @file pelib_util.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Checked affine mapping, exact code quantization and numerical constants.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_util.h"

static CONTROL_STATUS mapInteger(int64_t i64Input, int64_t i64InputStart, int64_t i64InputEnd,
                                 int64_t i64OutputStart, int64_t i64OutputEnd, int64_t* pi64Output)
{
    if (i64InputStart == i64InputEnd)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    // The public 16/32-bit operands make each magnitude at most UINT32_MAX.
    int64_t  i64Offset = i64Input - i64InputStart;
    int64_t  i64InputSpan = i64InputEnd - i64InputStart;
    int64_t  i64OutputSpan = i64OutputEnd - i64OutputStart;
    uint64_t u64Offset = (uint64_t)(i64Offset < 0 ? -i64Offset : i64Offset);
    uint64_t u64OutputSpan = (uint64_t)(i64OutputSpan < 0 ? -i64OutputSpan : i64OutputSpan);
    uint64_t u64Denominator = (uint64_t)(i64InputSpan < 0 ? -i64InputSpan : i64InputSpan);
    uint64_t u64Product = u64Offset * u64OutputSpan;
    uint64_t u64Quotient = u64Product / u64Denominator;
    uint64_t u64Remainder = u64Product % u64Denominator;
    if (u64Quotient > UINT32_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    int     iNegative = (i64Offset < 0) ^ (i64InputSpan < 0) ^ (i64OutputSpan < 0);
    int64_t i64Result = i64OutputStart + (iNegative ? -(int64_t)u64Quotient : (int64_t)u64Quotient);
    // Round the complete affine result toward zero, including its fractional remainder.
    if (u64Remainder != 0)
    {
        if (iNegative && i64Result > 0)
        {
            --i64Result;
        }
        else if (!iNegative && i64Result < 0)
        {
            ++i64Result;
        }
    }
    *pi64Output = i64Result;
    return CONTROL_OK;
}

static CONTROL_STATUS mapReal(double f64Input, double f64InputStart, double f64InputEnd,
                              double f64OutputStart, double f64OutputEnd, double* pf64Output)
{
    if (!isfinite(f64Input) || !isfinite(f64InputStart) || !isfinite(f64InputEnd) ||
        !isfinite(f64OutputStart) || !isfinite(f64OutputEnd) || f64InputStart == f64InputEnd)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (f64Input == f64InputStart || f64OutputStart == f64OutputEnd)
    {
        *pf64Output = f64OutputStart;
        return CONTROL_OK;
    }
    if (f64Input == f64InputEnd)
    {
        *pf64Output = f64OutputEnd;
        return CONTROL_OK;
    }
    double f64Width = f64InputEnd - f64InputStart;
    double f64Offset = f64Input - f64InputStart;
    if (!isfinite(f64Width) || !isfinite(f64Offset))
    {
        f64Width = 0.5 * f64InputEnd - 0.5 * f64InputStart;
        f64Offset = 0.5 * f64Input - 0.5 * f64InputStart;
    }
    if (f64Width == 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double f64Ratio = f64Offset / f64Width;
    if (!isfinite(f64Ratio))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double f64Span = f64OutputEnd - f64OutputStart;
    double f64Result;
    if (fabs(f64Ratio) < DBL_MIN)
    {
        // Preserve the span product when the intermediate ratio loses subnormal precision.
        int    iOffsetExponent;
        int    iWidthExponent;
        int    iSpanExponent;
        double f64OffsetMantissa = frexp(f64Offset, &iOffsetExponent);
        double f64WidthMantissa = frexp(f64Width, &iWidthExponent);
        double f64SpanMantissa;
        if (isfinite(f64Span))
        {
            f64SpanMantissa = frexp(f64Span, &iSpanExponent);
        }
        else
        {
            f64SpanMantissa = frexp(0.5 * f64OutputEnd - 0.5 * f64OutputStart, &iSpanExponent);
            ++iSpanExponent;
        }
        f64Result = ldexp((f64OffsetMantissa / f64WidthMantissa) * f64SpanMantissa,
                          iOffsetExponent - iWidthExponent + iSpanExponent) +
                    f64OutputStart;
    }
    else if (isfinite(f64Span))
    {
        f64Result = fma(f64Ratio, f64Span, f64OutputStart);
    }
    else
    {
        f64Result =
            2.0 * fma(f64Ratio, 0.5 * f64OutputEnd - 0.5 * f64OutputStart, 0.5 * f64OutputStart);
    }
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64Output = f64Result;
    return CONTROL_OK;
}

static uint32_t scaleFraction(uint64_t u64Numerator, uint64_t u64Denominator, uint32_t u32Scale)
{
    uint64_t u64Quotient = 0;
    uint64_t u64Remainder = 0;
    // Modular additions avoid constructing the potentially 96-bit product.
    for (int iBit = 31; iBit >= 0; --iBit)
    {
        u64Quotient <<= 1;
        if (u64Remainder >= u64Denominator - u64Remainder)
        {
            u64Remainder -= u64Denominator - u64Remainder;
            ++u64Quotient;
        }
        else
        {
            u64Remainder += u64Remainder;
        }
        if (((u32Scale >> iBit) & 1U) != 0)
        {
            if (u64Remainder >= u64Denominator - u64Numerator)
            {
                u64Remainder -= u64Denominator - u64Numerator;
                ++u64Quotient;
            }
            else
            {
                u64Remainder += u64Numerator;
            }
        }
    }
    return (uint32_t)u64Quotient;
}

static CONTROL_STATUS quantizeReal(double f64Input, double f64Min, double f64Max,
                                   uint32_t u32MaxCode, uint32_t* pu32Code)
{
    if (pu32Code == NULL || !isfinite(f64Input) || !isfinite(f64Min) || !isfinite(f64Max) ||
        f64Min >= f64Max)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (f64Input <= f64Min)
    {
        *pu32Code = 0;
        return CONTROL_OK;
    }
    if (f64Input >= f64Max)
    {
        *pu32Code = u32MaxCode;
        return CONTROL_OK;
    }
    double         f64Code;
    CONTROL_STATUS eStatus = mapReal(f64Input, f64Min, f64Max, 0.0, u32MaxCode, &f64Code);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pu32Code = f64Code <= 0.0 ? 0U : (f64Code >= u32MaxCode ? u32MaxCode : (uint32_t)f64Code);
    return CONTROL_OK;
}

CONTROL_STATUS mapI16(int16_t i16Input, int16_t i16InputStart, int16_t i16InputEnd,
                      int16_t i16OutputStart, int16_t i16OutputEnd, int16_t* pi16Output)
{
    if (pi16Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    int64_t        i64Result;
    CONTROL_STATUS eStatus =
        mapInteger(i16Input, i16InputStart, i16InputEnd, i16OutputStart, i16OutputEnd, &i64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (i64Result < INT16_MIN || i64Result > INT16_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pi16Output = (int16_t)i64Result;
    return CONTROL_OK;
}

CONTROL_STATUS mapI32(int32_t i32Input, int32_t i32InputStart, int32_t i32InputEnd,
                      int32_t i32OutputStart, int32_t i32OutputEnd, int32_t* pi32Output)
{
    if (pi32Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    int64_t        i64Result;
    CONTROL_STATUS eStatus =
        mapInteger(i32Input, i32InputStart, i32InputEnd, i32OutputStart, i32OutputEnd, &i64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (i64Result < INT32_MIN || i64Result > INT32_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pi32Output = (int32_t)i64Result;
    return CONTROL_OK;
}

CONTROL_STATUS mapU16(uint16_t u16Input, uint16_t u16InputStart, uint16_t u16InputEnd,
                      uint16_t u16OutputStart, uint16_t u16OutputEnd, uint16_t* pu16Output)
{
    if (pu16Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    int64_t        i64Result;
    CONTROL_STATUS eStatus =
        mapInteger(u16Input, u16InputStart, u16InputEnd, u16OutputStart, u16OutputEnd, &i64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (i64Result < 0 || i64Result > UINT16_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pu16Output = (uint16_t)i64Result;
    return CONTROL_OK;
}

CONTROL_STATUS mapU32(uint32_t u32Input, uint32_t u32InputStart, uint32_t u32InputEnd,
                      uint32_t u32OutputStart, uint32_t u32OutputEnd, uint32_t* pu32Output)
{
    if (pu32Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    int64_t        i64Result;
    CONTROL_STATUS eStatus =
        mapInteger(u32Input, u32InputStart, u32InputEnd, u32OutputStart, u32OutputEnd, &i64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (i64Result < 0 || i64Result > UINT32_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pu32Output = (uint32_t)i64Result;
    return CONTROL_OK;
}

CONTROL_STATUS mapF32(float f32Input, float f32InputStart, float f32InputEnd, float f32OutputStart,
                      float f32OutputEnd, float* pf32Output)
{
    if (pf32Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Result;
    CONTROL_STATUS eStatus =
        mapReal(f32Input, f32InputStart, f32InputEnd, f32OutputStart, f32OutputEnd, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (fabs(f64Result) > FLT_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32Output = (float)f64Result;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS mapF64(double f64Input, double f64InputStart, double f64InputEnd,
                      double f64OutputStart, double f64OutputEnd, double* pf64Output)
{
    if (pf64Output == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Result;
    CONTROL_STATUS eStatus =
        mapReal(f64Input, f64InputStart, f64InputEnd, f64OutputStart, f64OutputEnd, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pf64Output = (double)f64Result;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64

CONTROL_STATUS quantizeU64ToU32(uint64_t u64Input, uint64_t u64Min, uint64_t u64Max,
                                uint32_t u32MaxCode, uint32_t* pu32Code)
{
    if (pu32Code == NULL || u64Min >= u64Max)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (u64Input <= u64Min)
    {
        *pu32Code = 0;
    }
    else if (u64Input >= u64Max)
    {
        *pu32Code = u32MaxCode;
    }
    else
    {
        *pu32Code = scaleFraction(u64Input - u64Min, u64Max - u64Min, u32MaxCode);
    }
    return CONTROL_OK;
}

CONTROL_STATUS quantizeI64ToU32(int64_t i64Input, int64_t i64Min, int64_t i64Max,
                                uint32_t u32MaxCode, uint32_t* pu32Code)
{
    if (pu32Code == NULL || i64Min >= i64Max)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    // Sign-bit bias preserves ordering without a signed full-range subtraction.
    uint64_t u64Bias = UINT64_C(1) << 63;
    return quantizeU64ToU32((uint64_t)i64Input ^ u64Bias, (uint64_t)i64Min ^ u64Bias,
                            (uint64_t)i64Max ^ u64Bias, u32MaxCode, pu32Code);
}

CONTROL_STATUS quantizeF32ToU32(float f32Input, float f32Min, float f32Max, uint32_t u32MaxCode,
                                uint32_t* pu32Code)
{
    return quantizeReal(f32Input, f32Min, f32Max, u32MaxCode, pu32Code);
}

#if PELIB_ENABLE_F64

CONTROL_STATUS quantizeF64ToU32(double f64Input, double f64Min, double f64Max, uint32_t u32MaxCode,
                                uint32_t* pu32Code)
{
    return quantizeReal(f64Input, f64Min, f64Max, u32MaxCode, pu32Code);
}

#endif // PELIB_ENABLE_F64
