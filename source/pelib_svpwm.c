/*!
 * @file pelib_svpwm.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Scaled SVPWM and sinusoidal third-harmonic injection without device bindings.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_svpwm.h"
#include "pelib/pelib_limit.h"

static CONTROL_STATUS modulateStationaryF32(const f32Stationary* pstInput, float f32DcLink,
                                            uint16_t u16ThirdHarmonic, f32Duty3* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f32Alpha) ||
        !isfinite(pstInput->f32Beta) || !isfinite(pstInput->f32Zero) || !isfinite(f32DcLink) ||
        f32DcLink <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float    f32MagnitudeScale = fmaxf(fabsf(pstInput->f32Alpha), fabsf(pstInput->f32Beta));
    f32Duty3 stResult = {0.5F, 0.5F, 0.5F, 0};
    if (f32MagnitudeScale == 0.0F)
    {
        *pstOutput = stResult;
        return CONTROL_OK;
    }
    f32Stationary  stNormalized = {pstInput->f32Alpha / f32MagnitudeScale,
                                   pstInput->f32Beta / f32MagnitudeScale, 0.0F};
    f32ThreePhase  stPhases;
    CONTROL_STATUS eStatus = inverseClarkeF32(&stNormalized, &stPhases);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Offset;
    float f32MaximumScale;
    if (u16ThirdHarmonic == 1)
    {
        float f32AlphaSquare = stNormalized.f32Alpha * stNormalized.f32Alpha;
        float f32BetaSquare = stNormalized.f32Beta * stNormalized.f32Beta;
        f32Offset = -stNormalized.f32Alpha * (f32AlphaSquare - 3.0F * f32BetaSquare) /
                    (6.0F * (f32AlphaSquare + f32BetaSquare));
        float f32Peak =
            fmaxf(fabsf(stPhases.f32A + f32Offset),
                  fmaxf(fabsf(stPhases.f32B + f32Offset), fabsf(stPhases.f32C + f32Offset)));
        f32MaximumScale = 0.5F / f32Peak;
    }
    else
    {
        float f32Maximum = fmaxf(stPhases.f32A, fmaxf(stPhases.f32B, stPhases.f32C));
        float f32Minimum = fminf(stPhases.f32A, fminf(stPhases.f32B, stPhases.f32C));
        f32Offset = -0.5F * (f32Maximum + f32Minimum);
        f32MaximumScale = 1.0F / (f32Maximum - f32Minimum);
    }
    float f32Scale;
    if (f32MagnitudeScale > f32DcLink)
    {
        f32Scale = f32MaximumScale;
        stResult.u16Saturated = 1;
    }
    else
    {
        f32Scale = f32MagnitudeScale / f32DcLink;
        if (f32Scale > f32MaximumScale)
        {
            f32Scale = f32MaximumScale;
            stResult.u16Saturated = 1;
        }
    }
    eStatus = limitF32(0.5F + (stPhases.f32A + f32Offset) * f32Scale, 0.0F, 1.0F, &stResult.f32A);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = limitF32(0.5F + (stPhases.f32B + f32Offset) * f32Scale, 0.0F, 1.0F, &stResult.f32B);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = limitF32(0.5F + (stPhases.f32C + f32Offset) * f32Scale, 0.0F, 1.0F, &stResult.f32C);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS spaceVectorStationaryF32(const f32Stationary* pstInput, float f32DcLink,
                                        f32Duty3* pstOutput)
{
    return modulateStationaryF32(pstInput, f32DcLink, 0, pstOutput);
}

CONTROL_STATUS thirdHarmonicInjectionF32(const f32Stationary* pstInput, float f32DcLink,
                                         f32Duty3* pstOutput)
{
    return modulateStationaryF32(pstInput, f32DcLink, 1, pstOutput);
}

CONTROL_STATUS spaceVectorRotatingF32(const f32Rotating* pstInput, float f32AngleRad,
                                      float f32DcLink, f32Duty3* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Stationary  stStationary;
    CONTROL_STATUS eStatus = inverseParkF32(pstInput, f32AngleRad, &stStationary);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    return spaceVectorStationaryF32(&stStationary, f32DcLink, pstOutput);
}

#if PELIB_ENABLE_F64

static CONTROL_STATUS modulateStationaryF64(const f64Stationary* pstInput, double f64DcLink,
                                            uint16_t u16ThirdHarmonic, f64Duty3* pstOutput)
{
    if (pstInput == NULL || pstOutput == NULL || !isfinite(pstInput->f64Alpha) ||
        !isfinite(pstInput->f64Beta) || !isfinite(pstInput->f64Zero) || !isfinite(f64DcLink) ||
        f64DcLink <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double   f64MagnitudeScale = fmax(fabs(pstInput->f64Alpha), fabs(pstInput->f64Beta));
    f64Duty3 stResult = {0.5, 0.5, 0.5, 0};
    if (f64MagnitudeScale == 0.0)
    {
        *pstOutput = stResult;
        return CONTROL_OK;
    }
    f64Stationary  stNormalized = {pstInput->f64Alpha / f64MagnitudeScale,
                                   pstInput->f64Beta / f64MagnitudeScale, 0.0};
    f64ThreePhase  stPhases;
    CONTROL_STATUS eStatus = inverseClarkeF64(&stNormalized, &stPhases);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Offset;
    double f64MaximumScale;
    if (u16ThirdHarmonic == 1)
    {
        double f64AlphaSquare = stNormalized.f64Alpha * stNormalized.f64Alpha;
        double f64BetaSquare = stNormalized.f64Beta * stNormalized.f64Beta;
        f64Offset = -stNormalized.f64Alpha * (f64AlphaSquare - 3.0 * f64BetaSquare) /
                    (6.0 * (f64AlphaSquare + f64BetaSquare));
        double f64Peak =
            fmax(fabs(stPhases.f64A + f64Offset),
                 fmax(fabs(stPhases.f64B + f64Offset), fabs(stPhases.f64C + f64Offset)));
        f64MaximumScale = 0.5 / f64Peak;
    }
    else
    {
        double f64Maximum = fmax(stPhases.f64A, fmax(stPhases.f64B, stPhases.f64C));
        double f64Minimum = fmin(stPhases.f64A, fmin(stPhases.f64B, stPhases.f64C));
        f64Offset = -0.5 * (f64Maximum + f64Minimum);
        f64MaximumScale = 1.0 / (f64Maximum - f64Minimum);
    }
    double f64Scale;
    if (f64MagnitudeScale > f64DcLink)
    {
        f64Scale = f64MaximumScale;
        stResult.u16Saturated = 1;
    }
    else
    {
        f64Scale = f64MagnitudeScale / f64DcLink;
        if (f64Scale > f64MaximumScale)
        {
            f64Scale = f64MaximumScale;
            stResult.u16Saturated = 1;
        }
    }
    eStatus = limitF64(0.5 + (stPhases.f64A + f64Offset) * f64Scale, 0.0, 1.0, &stResult.f64A);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = limitF64(0.5 + (stPhases.f64B + f64Offset) * f64Scale, 0.0, 1.0, &stResult.f64B);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = limitF64(0.5 + (stPhases.f64C + f64Offset) * f64Scale, 0.0, 1.0, &stResult.f64C);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS spaceVectorStationaryF64(const f64Stationary* pstInput, double f64DcLink,
                                        f64Duty3* pstOutput)
{
    return modulateStationaryF64(pstInput, f64DcLink, 0, pstOutput);
}

CONTROL_STATUS thirdHarmonicInjectionF64(const f64Stationary* pstInput, double f64DcLink,
                                         f64Duty3* pstOutput)
{
    return modulateStationaryF64(pstInput, f64DcLink, 1, pstOutput);
}

CONTROL_STATUS spaceVectorRotatingF64(const f64Rotating* pstInput, double f64AngleRad,
                                      double f64DcLink, f64Duty3* pstOutput)
{
    if (pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Stationary  stStationary;
    CONTROL_STATUS eStatus = inverseParkF64(pstInput, f64AngleRad, &stStationary);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    return spaceVectorStationaryF64(&stStationary, f64DcLink, pstOutput);
}

#endif // PELIB_ENABLE_F64
