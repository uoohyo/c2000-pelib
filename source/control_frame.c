/*!
 * @file control_frame.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Checked amplitude-invariant Clarke and Park transforms.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_frame.h"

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
