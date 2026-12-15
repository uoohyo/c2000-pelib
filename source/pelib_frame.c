/*!
 * @file pelib_frame.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Checked coordinate transforms, magnitudes, normalization and frame decoupling.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_frame.h"
#include "pelib/pelib_limit.h"
#include "pelib/pelib_util.h"

CONTROL_STATUS clarkeF32(const f32ThreePhase* pstInput, f32Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32A) ||
        !isfinite(pstInput->f32B) || !isfinite(pstInput->f32C))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary stResult;
    stResult.f32Alpha =
        (2.0F / 3.0F) * (pstInput->f32A - 0.5F * pstInput->f32B - 0.5F * pstInput->f32C);
    stResult.f32Beta = 0.5773502691896258F * (pstInput->f32B - pstInput->f32C);
    stResult.f32Zero = (pstInput->f32A + pstInput->f32B + pstInput->f32C) / 3.0F;
    if (!isfinite(stResult.f32Alpha) || !isfinite(stResult.f32Beta) || !isfinite(stResult.f32Zero))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseClarkeF32(const f32Stationary* pstInput, f32ThreePhase* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Alpha) ||
        !isfinite(pstInput->f32Beta) || !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32ThreePhase stResult;
    stResult.f32A = pstInput->f32Alpha + pstInput->f32Zero;
    stResult.f32B =
        -0.5F * pstInput->f32Alpha + 0.8660254037844386F * pstInput->f32Beta + pstInput->f32Zero;
    stResult.f32C =
        -0.5F * pstInput->f32Alpha - 0.8660254037844386F * pstInput->f32Beta + pstInput->f32Zero;
    if (!isfinite(stResult.f32A) || !isfinite(stResult.f32B) || !isfinite(stResult.f32C))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkF32(const f32Stationary* pstInput, float f32AngleRad, f32Rotating* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(f32AngleRad) ||
        !isfinite(pstInput->f32Alpha) || !isfinite(pstInput->f32Beta) ||
        !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float       f32Cosine = cosf(f32AngleRad);
    float       f32Sine = sinf(f32AngleRad);
    f32Rotating stResult;
    stResult.f32D = pstInput->f32Alpha * f32Cosine + pstInput->f32Beta * f32Sine;
    stResult.f32Q = -pstInput->f32Alpha * f32Sine + pstInput->f32Beta * f32Cosine;
    stResult.f32Zero = pstInput->f32Zero;
    if (!isfinite(stResult.f32D) || !isfinite(stResult.f32Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseParkF32(const f32Rotating* pstInput, float f32AngleRad,
                              f32Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(f32AngleRad) ||
        !isfinite(pstInput->f32D) || !isfinite(pstInput->f32Q) || !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float         f32Cosine = cosf(f32AngleRad);
    float         f32Sine = sinf(f32AngleRad);
    f32Stationary stResult;
    stResult.f32Alpha = pstInput->f32D * f32Cosine - pstInput->f32Q * f32Sine;
    stResult.f32Beta = pstInput->f32D * f32Sine + pstInput->f32Q * f32Cosine;
    stResult.f32Zero = pstInput->f32Zero;
    if (!isfinite(stResult.f32Alpha) || !isfinite(stResult.f32Beta))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS phaseToLineF32(const f32ThreePhase* pstInput, f32Line* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32A) ||
        !isfinite(pstInput->f32B) || !isfinite(pstInput->f32C))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Line stResult = {pstInput->f32A - pstInput->f32B, pstInput->f32B - pstInput->f32C,
                        pstInput->f32C - pstInput->f32A};
    if (!isfinite(stResult.f32Ab) || !isfinite(stResult.f32Bc) || !isfinite(stResult.f32Ca))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS lineToPhaseF32(const f32Line* pstInput, f32ThreePhase* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Ab) ||
        !isfinite(pstInput->f32Bc) || !isfinite(pstInput->f32Ca))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Scale =
        fmaxf(fabsf(pstInput->f32Ab), fmaxf(fabsf(pstInput->f32Bc), fabsf(pstInput->f32Ca)));
    if (f32Scale > 0.0F && fabsf(pstInput->f32Ab / f32Scale + pstInput->f32Bc / f32Scale +
                                 pstInput->f32Ca / f32Scale) > 8.0F * FLT_EPSILON)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32ThreePhase stResult = {pstInput->f32Ab / 3.0F - pstInput->f32Ca / 3.0F,
                              pstInput->f32Bc / 3.0F - pstInput->f32Ab / 3.0F,
                              pstInput->f32Ca / 3.0F - pstInput->f32Bc / 3.0F};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS twoLineToPhaseF32(float f32Ab, float f32Bc, f32ThreePhase* pstOutput)
{
    if (pstOutput == NULL || !isfinite(f32Ab) || !isfinite(f32Bc))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32ThreePhase stResult = {2.0F * (f32Ab / 3.0F) + f32Bc / 3.0F, f32Bc / 3.0F - f32Ab / 3.0F,
                              -f32Ab / 3.0F - 2.0F * (f32Bc / 3.0F)};
    if (!isfinite(stResult.f32A) || !isfinite(stResult.f32B) || !isfinite(stResult.f32C))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS twoLineToStationaryF32(float f32Ab, float f32Bc, f32Stationary* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32ThreePhase  stPhase;
    CONTROL_STATUS eStatus = twoLineToPhaseF32(f32Ab, f32Bc, &stPhase);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32Stationary stResult = {stPhase.f32A, CONTROL_INV_SQRT_THREE_F32 * f32Bc, 0.0F};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS magnitudeStationaryF32(const f32Stationary* pstInput, float* pf32Output)
{
    if (pstInput == NULL || pf32Output == NULL || !isfinite(pstInput->f32Alpha) ||
        !isfinite(pstInput->f32Beta) || !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Magnitude = hypotf(pstInput->f32Alpha, pstInput->f32Beta);
    if (!isfinite(f32Magnitude))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32Output = f32Magnitude;
    return CONTROL_OK;
}

CONTROL_STATUS normalizeStationaryF32(const f32Stationary* pstInput, f32Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Alpha) ||
        !isfinite(pstInput->f32Beta) || !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Scale = fmaxf(fabsf(pstInput->f32Alpha), fabsf(pstInput->f32Beta));
    if (f32Scale == 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Alpha = pstInput->f32Alpha / f32Scale;
    float f32Beta = pstInput->f32Beta / f32Scale;
    float f32Magnitude = hypotf(f32Alpha, f32Beta);
    float f32Zero = pstInput->f32Zero / f32Scale;
    // Scale first to retain subnormal components; reduce first only if that ratio overflows.
    f32Zero =
        isfinite(f32Zero) ? f32Zero / f32Magnitude : (pstInput->f32Zero / f32Magnitude) / f32Scale;
    f32Stationary stResult = {f32Alpha / f32Magnitude, f32Beta / f32Magnitude, f32Zero};
    if (!isfinite(stResult.f32Zero))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS magnitudeRotatingF32(const f32Rotating* pstInput, float* pf32Output)
{
    if (pstInput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary stPlane = {pstInput->f32D, pstInput->f32Q, pstInput->f32Zero};
    return magnitudeStationaryF32(&stPlane, pf32Output);
}

CONTROL_STATUS normalizeRotatingF32(const f32Rotating* pstInput, f32Rotating* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary  stPlane = {pstInput->f32D, pstInput->f32Q, pstInput->f32Zero};
    f32Stationary  stUnit;
    CONTROL_STATUS eStatus = normalizeStationaryF32(&stPlane, &stUnit);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32Rotating stResult = {stUnit.f32Alpha, stUnit.f32Beta, stUnit.f32Zero};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkSinCosF32(const f32Stationary* pstInput, const f32SinCos* pstSinCos,
                             f32Rotating* pstOutput)
{
    if (pstInput == NULL || pstSinCos == NULL || pstOutput == NULL ||
        !isfinite(pstInput->f32Alpha) || !isfinite(pstInput->f32Beta) ||
        !isfinite(pstInput->f32Zero) || !isfinite(pstSinCos->f32Sin) ||
        !isfinite(pstSinCos->f32Cos))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Rotating stResult = {
        pstInput->f32Alpha * pstSinCos->f32Cos + pstInput->f32Beta * pstSinCos->f32Sin,
        -pstInput->f32Alpha * pstSinCos->f32Sin + pstInput->f32Beta * pstSinCos->f32Cos,
        pstInput->f32Zero};
    if (!isfinite(stResult.f32D) || !isfinite(stResult.f32Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseParkSinCosF32(const f32Rotating* pstInput, const f32SinCos* pstSinCos,
                                    f32Stationary* pstOutput)
{
    if (pstInput == NULL || pstSinCos == NULL || pstOutput == NULL || !isfinite(pstInput->f32D) ||
        !isfinite(pstInput->f32Q) || !isfinite(pstInput->f32Zero) || !isfinite(pstSinCos->f32Sin) ||
        !isfinite(pstSinCos->f32Cos))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary stResult = {
        pstInput->f32D * pstSinCos->f32Cos - pstInput->f32Q * pstSinCos->f32Sin,
        pstInput->f32D * pstSinCos->f32Sin + pstInput->f32Q * pstSinCos->f32Cos, pstInput->f32Zero};
    if (!isfinite(stResult.f32Alpha) || !isfinite(stResult.f32Beta))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkNegativeF32(const f32Stationary* pstInput, float f32AngleRad,
                               f32Rotating* pstOutput)
{
    return parkF32(pstInput, -f32AngleRad, pstOutput);
}

CONTROL_STATUS inverseParkNegativeF32(const f32Rotating* pstInput, float f32AngleRad,
                                      f32Stationary* pstOutput)
{
    return inverseParkF32(pstInput, -f32AngleRad, pstOutput);
}

CONTROL_STATUS decoupleRotatingSinCosF32(const f32Rotating* pstInput,
                                         const f32Rotating* pstOpposite,
                                         const f32SinCos* pstRelative, f32Rotating* pstOutput)
{
    if (pstInput == NULL || pstOpposite == NULL || pstOutput == NULL || !isfinite(pstInput->f32D) ||
        !isfinite(pstInput->f32Q) || !isfinite(pstInput->f32Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary  stOppositePlane = {pstOpposite->f32D, pstOpposite->f32Q, pstOpposite->f32Zero};
    f32Rotating    stLeakage;
    CONTROL_STATUS eStatus = parkSinCosF32(&stOppositePlane, pstRelative, &stLeakage);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32Rotating stResult = {pstInput->f32D - stLeakage.f32D, pstInput->f32Q - stLeakage.f32Q,
                            pstInput->f32Zero};
    if (!isfinite(stResult.f32D) || !isfinite(stResult.f32Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS decoupleRotatingF32(const f32Rotating* pstInput, const f32Rotating* pstOpposite,
                                   float f32RelativeAngleRad, f32Rotating* pstOutput)
{
    f32SinCos      stRelative;
    CONTROL_STATUS eStatus = trigonometricF32(f32RelativeAngleRad, &stRelative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    return decoupleRotatingSinCosF32(pstInput, pstOpposite, &stRelative, pstOutput);
}

CONTROL_STATUS stepAngleF32(const f32Angle* pstInput, float f32SampleTimeSec, f32Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Rad) ||
        !isfinite(pstInput->f32RadPerSec) || !isfinite(f32SampleTimeSec) ||
        f32SampleTimeSec <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Increment = pstInput->f32RadPerSec * f32SampleTimeSec;
    if (!isfinite(f32Increment))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    float f32Sum =
        fmodf(pstInput->f32Rad, CONTROL_TWO_PI_F32) + fmodf(f32Increment, CONTROL_TWO_PI_F32);
    f32Angle       stResult = {0.0F, pstInput->f32RadPerSec};
    CONTROL_STATUS eStatus = wrapF32(f32Sum, 0.0F, CONTROL_TWO_PI_F32, &stResult.f32Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS compensateAngleF32(const f32Angle* pstInput, float f32SpeedCorrectionRadSec,
                                  float f32AngleCorrectionRad, f32Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Rad) ||
        !isfinite(pstInput->f32RadPerSec) || !isfinite(f32SpeedCorrectionRadSec) ||
        !isfinite(f32AngleCorrectionRad))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Angle stResult = {0.0F, pstInput->f32RadPerSec + f32SpeedCorrectionRadSec};
    if (!isfinite(stResult.f32RadPerSec))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    float f32Sum = fmodf(pstInput->f32Rad, CONTROL_TWO_PI_F32) +
                   fmodf(f32AngleCorrectionRad, CONTROL_TWO_PI_F32);
    CONTROL_STATUS eStatus = wrapF32(f32Sum, 0.0F, CONTROL_TWO_PI_F32, &stResult.f32Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS foldAngleHalfRangeF32(const f32Angle* pstInput, f32Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Rad) ||
        !isfinite(pstInput->f32RadPerSec))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Angle       stResult = {0.0F, pstInput->f32RadPerSec};
    CONTROL_STATUS eStatus = wrapF32(pstInput->f32Rad, 0.0F, CONTROL_PI_F32, &stResult.f32Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS trigonometricF32(float f32AngleRad, f32SinCos* pstOutput)
{
    if (pstOutput == NULL || !isfinite(f32AngleRad))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SinCos stResult = {sinf(f32AngleRad), cosf(f32AngleRad)};
    if (!isfinite(stResult.f32Sin) || !isfinite(stResult.f32Cos))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS trigonometricDoubleAngleF32(float f32AngleRad, f32SinCos* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SinCos      stPair;
    CONTROL_STATUS eStatus = trigonometricF32(f32AngleRad, &stPair);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32SinCos stResult = {2.0F * stPair.f32Sin * stPair.f32Cos,
                          stPair.f32Cos * stPair.f32Cos - stPair.f32Sin * stPair.f32Sin};
    *pstOutput = stResult;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS clarkeF64(const f64ThreePhase* pstInput, f64Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64A) ||
        !isfinite(pstInput->f64B) || !isfinite(pstInput->f64C))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary stResult;
    stResult.f64Alpha =
        (2.0 / 3.0) * (pstInput->f64A - 0.5 * pstInput->f64B - 0.5 * pstInput->f64C);
    stResult.f64Beta = 0.5773502691896258 * (pstInput->f64B - pstInput->f64C);
    stResult.f64Zero = (pstInput->f64A + pstInput->f64B + pstInput->f64C) / 3.0;
    if (!isfinite(stResult.f64Alpha) || !isfinite(stResult.f64Beta) || !isfinite(stResult.f64Zero))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseClarkeF64(const f64Stationary* pstInput, f64ThreePhase* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Alpha) ||
        !isfinite(pstInput->f64Beta) || !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64ThreePhase stResult;
    stResult.f64A = pstInput->f64Alpha + pstInput->f64Zero;
    stResult.f64B =
        -0.5 * pstInput->f64Alpha + 0.8660254037844386 * pstInput->f64Beta + pstInput->f64Zero;
    stResult.f64C =
        -0.5 * pstInput->f64Alpha - 0.8660254037844386 * pstInput->f64Beta + pstInput->f64Zero;
    if (!isfinite(stResult.f64A) || !isfinite(stResult.f64B) || !isfinite(stResult.f64C))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkF64(const f64Stationary* pstInput, double f64AngleRad, f64Rotating* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(f64AngleRad) ||
        !isfinite(pstInput->f64Alpha) || !isfinite(pstInput->f64Beta) ||
        !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double      f64Cosine = cos(f64AngleRad);
    double      f64Sine = sin(f64AngleRad);
    f64Rotating stResult;
    stResult.f64D = pstInput->f64Alpha * f64Cosine + pstInput->f64Beta * f64Sine;
    stResult.f64Q = -pstInput->f64Alpha * f64Sine + pstInput->f64Beta * f64Cosine;
    stResult.f64Zero = pstInput->f64Zero;
    if (!isfinite(stResult.f64D) || !isfinite(stResult.f64Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseParkF64(const f64Rotating* pstInput, double f64AngleRad,
                              f64Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(f64AngleRad) ||
        !isfinite(pstInput->f64D) || !isfinite(pstInput->f64Q) || !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double        f64Cosine = cos(f64AngleRad);
    double        f64Sine = sin(f64AngleRad);
    f64Stationary stResult;
    stResult.f64Alpha = pstInput->f64D * f64Cosine - pstInput->f64Q * f64Sine;
    stResult.f64Beta = pstInput->f64D * f64Sine + pstInput->f64Q * f64Cosine;
    stResult.f64Zero = pstInput->f64Zero;
    if (!isfinite(stResult.f64Alpha) || !isfinite(stResult.f64Beta))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS phaseToLineF64(const f64ThreePhase* pstInput, f64Line* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64A) ||
        !isfinite(pstInput->f64B) || !isfinite(pstInput->f64C))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Line stResult = {pstInput->f64A - pstInput->f64B, pstInput->f64B - pstInput->f64C,
                        pstInput->f64C - pstInput->f64A};
    if (!isfinite(stResult.f64Ab) || !isfinite(stResult.f64Bc) || !isfinite(stResult.f64Ca))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS lineToPhaseF64(const f64Line* pstInput, f64ThreePhase* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Ab) ||
        !isfinite(pstInput->f64Bc) || !isfinite(pstInput->f64Ca))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Scale =
        fmax(fabs(pstInput->f64Ab), fmax(fabs(pstInput->f64Bc), fabs(pstInput->f64Ca)));
    if (f64Scale > 0.0 && fabs(pstInput->f64Ab / f64Scale + pstInput->f64Bc / f64Scale +
                               pstInput->f64Ca / f64Scale) > 8.0 * DBL_EPSILON)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64ThreePhase stResult = {pstInput->f64Ab / 3.0 - pstInput->f64Ca / 3.0,
                              pstInput->f64Bc / 3.0 - pstInput->f64Ab / 3.0,
                              pstInput->f64Ca / 3.0 - pstInput->f64Bc / 3.0};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS twoLineToPhaseF64(double f64Ab, double f64Bc, f64ThreePhase* pstOutput)
{
    if (pstOutput == NULL || !isfinite(f64Ab) || !isfinite(f64Bc))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64ThreePhase stResult = {2.0 * (f64Ab / 3.0) + f64Bc / 3.0, f64Bc / 3.0 - f64Ab / 3.0,
                              -f64Ab / 3.0 - 2.0 * (f64Bc / 3.0)};
    if (!isfinite(stResult.f64A) || !isfinite(stResult.f64B) || !isfinite(stResult.f64C))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS twoLineToStationaryF64(double f64Ab, double f64Bc, f64Stationary* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64ThreePhase  stPhase;
    CONTROL_STATUS eStatus = twoLineToPhaseF64(f64Ab, f64Bc, &stPhase);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64Stationary stResult = {stPhase.f64A, CONTROL_INV_SQRT_THREE_F64 * f64Bc, 0.0};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS magnitudeStationaryF64(const f64Stationary* pstInput, double* pf64Output)
{
    if (pstInput == NULL || pf64Output == NULL || !isfinite(pstInput->f64Alpha) ||
        !isfinite(pstInput->f64Beta) || !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Magnitude = hypot(pstInput->f64Alpha, pstInput->f64Beta);
    if (!isfinite(f64Magnitude))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64Output = f64Magnitude;
    return CONTROL_OK;
}

CONTROL_STATUS normalizeStationaryF64(const f64Stationary* pstInput, f64Stationary* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Alpha) ||
        !isfinite(pstInput->f64Beta) || !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Scale = fmax(fabs(pstInput->f64Alpha), fabs(pstInput->f64Beta));
    if (f64Scale == 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Alpha = pstInput->f64Alpha / f64Scale;
    double f64Beta = pstInput->f64Beta / f64Scale;
    double f64Magnitude = hypot(f64Alpha, f64Beta);
    double f64Zero = pstInput->f64Zero / f64Scale;
    // Scale first to retain subnormal components; reduce first only if that ratio overflows.
    f64Zero =
        isfinite(f64Zero) ? f64Zero / f64Magnitude : (pstInput->f64Zero / f64Magnitude) / f64Scale;
    f64Stationary stResult = {f64Alpha / f64Magnitude, f64Beta / f64Magnitude, f64Zero};
    if (!isfinite(stResult.f64Zero))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS magnitudeRotatingF64(const f64Rotating* pstInput, double* pf64Output)
{
    if (pstInput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary stPlane = {pstInput->f64D, pstInput->f64Q, pstInput->f64Zero};
    return magnitudeStationaryF64(&stPlane, pf64Output);
}

CONTROL_STATUS normalizeRotatingF64(const f64Rotating* pstInput, f64Rotating* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary  stPlane = {pstInput->f64D, pstInput->f64Q, pstInput->f64Zero};
    f64Stationary  stUnit;
    CONTROL_STATUS eStatus = normalizeStationaryF64(&stPlane, &stUnit);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64Rotating stResult = {stUnit.f64Alpha, stUnit.f64Beta, stUnit.f64Zero};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkSinCosF64(const f64Stationary* pstInput, const f64SinCos* pstSinCos,
                             f64Rotating* pstOutput)
{
    if (pstInput == NULL || pstSinCos == NULL || pstOutput == NULL ||
        !isfinite(pstInput->f64Alpha) || !isfinite(pstInput->f64Beta) ||
        !isfinite(pstInput->f64Zero) || !isfinite(pstSinCos->f64Sin) ||
        !isfinite(pstSinCos->f64Cos))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Rotating stResult = {
        pstInput->f64Alpha * pstSinCos->f64Cos + pstInput->f64Beta * pstSinCos->f64Sin,
        -pstInput->f64Alpha * pstSinCos->f64Sin + pstInput->f64Beta * pstSinCos->f64Cos,
        pstInput->f64Zero};
    if (!isfinite(stResult.f64D) || !isfinite(stResult.f64Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS inverseParkSinCosF64(const f64Rotating* pstInput, const f64SinCos* pstSinCos,
                                    f64Stationary* pstOutput)
{
    if (pstInput == NULL || pstSinCos == NULL || pstOutput == NULL || !isfinite(pstInput->f64D) ||
        !isfinite(pstInput->f64Q) || !isfinite(pstInput->f64Zero) || !isfinite(pstSinCos->f64Sin) ||
        !isfinite(pstSinCos->f64Cos))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary stResult = {
        pstInput->f64D * pstSinCos->f64Cos - pstInput->f64Q * pstSinCos->f64Sin,
        pstInput->f64D * pstSinCos->f64Sin + pstInput->f64Q * pstSinCos->f64Cos, pstInput->f64Zero};
    if (!isfinite(stResult.f64Alpha) || !isfinite(stResult.f64Beta))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS parkNegativeF64(const f64Stationary* pstInput, double f64AngleRad,
                               f64Rotating* pstOutput)
{
    return parkF64(pstInput, -f64AngleRad, pstOutput);
}

CONTROL_STATUS inverseParkNegativeF64(const f64Rotating* pstInput, double f64AngleRad,
                                      f64Stationary* pstOutput)
{
    return inverseParkF64(pstInput, -f64AngleRad, pstOutput);
}

CONTROL_STATUS decoupleRotatingSinCosF64(const f64Rotating* pstInput,
                                         const f64Rotating* pstOpposite,
                                         const f64SinCos* pstRelative, f64Rotating* pstOutput)
{
    if (pstInput == NULL || pstOpposite == NULL || pstOutput == NULL || !isfinite(pstInput->f64D) ||
        !isfinite(pstInput->f64Q) || !isfinite(pstInput->f64Zero))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary  stOppositePlane = {pstOpposite->f64D, pstOpposite->f64Q, pstOpposite->f64Zero};
    f64Rotating    stLeakage;
    CONTROL_STATUS eStatus = parkSinCosF64(&stOppositePlane, pstRelative, &stLeakage);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64Rotating stResult = {pstInput->f64D - stLeakage.f64D, pstInput->f64Q - stLeakage.f64Q,
                            pstInput->f64Zero};
    if (!isfinite(stResult.f64D) || !isfinite(stResult.f64Q))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS decoupleRotatingF64(const f64Rotating* pstInput, const f64Rotating* pstOpposite,
                                   double f64RelativeAngleRad, f64Rotating* pstOutput)
{
    f64SinCos      stRelative;
    CONTROL_STATUS eStatus = trigonometricF64(f64RelativeAngleRad, &stRelative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    return decoupleRotatingSinCosF64(pstInput, pstOpposite, &stRelative, pstOutput);
}

CONTROL_STATUS stepAngleF64(const f64Angle* pstInput, double f64SampleTimeSec, f64Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Rad) ||
        !isfinite(pstInput->f64RadPerSec) || !isfinite(f64SampleTimeSec) || f64SampleTimeSec <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Increment = pstInput->f64RadPerSec * f64SampleTimeSec;
    if (!isfinite(f64Increment))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double f64Sum =
        fmod(pstInput->f64Rad, CONTROL_TWO_PI_F64) + fmod(f64Increment, CONTROL_TWO_PI_F64);
    f64Angle       stResult = {0.0, pstInput->f64RadPerSec};
    CONTROL_STATUS eStatus = wrapF64(f64Sum, 0.0, CONTROL_TWO_PI_F64, &stResult.f64Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS compensateAngleF64(const f64Angle* pstInput, double f64SpeedCorrectionRadSec,
                                  double f64AngleCorrectionRad, f64Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Rad) ||
        !isfinite(pstInput->f64RadPerSec) || !isfinite(f64SpeedCorrectionRadSec) ||
        !isfinite(f64AngleCorrectionRad))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Angle stResult = {0.0, pstInput->f64RadPerSec + f64SpeedCorrectionRadSec};
    if (!isfinite(stResult.f64RadPerSec))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double f64Sum = fmod(pstInput->f64Rad, CONTROL_TWO_PI_F64) +
                    fmod(f64AngleCorrectionRad, CONTROL_TWO_PI_F64);
    CONTROL_STATUS eStatus = wrapF64(f64Sum, 0.0, CONTROL_TWO_PI_F64, &stResult.f64Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS foldAngleHalfRangeF64(const f64Angle* pstInput, f64Angle* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Rad) ||
        !isfinite(pstInput->f64RadPerSec))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Angle       stResult = {0.0, pstInput->f64RadPerSec};
    CONTROL_STATUS eStatus = wrapF64(pstInput->f64Rad, 0.0, CONTROL_PI_F64, &stResult.f64Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS trigonometricF64(double f64AngleRad, f64SinCos* pstOutput)
{
    if (pstOutput == NULL || !isfinite(f64AngleRad))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SinCos stResult = {sin(f64AngleRad), cos(f64AngleRad)};
    if (!isfinite(stResult.f64Sin) || !isfinite(stResult.f64Cos))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS trigonometricDoubleAngleF64(double f64AngleRad, f64SinCos* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SinCos      stPair;
    CONTROL_STATUS eStatus = trigonometricF64(f64AngleRad, &stPair);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64SinCos stResult = {2.0 * stPair.f64Sin * stPair.f64Cos,
                          stPair.f64Cos * stPair.f64Cos - stPair.f64Sin * stPair.f64Sin};
    *pstOutput = stResult;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
