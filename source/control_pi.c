/*!
 * @file control_pi.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief PI integration with conditional anti-windup and atomic updates.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_limit.h"
#include "control/control_pi.h"

CONTROL_STATUS initPiF32(f32PiState* pstState, const f32PiConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32Kp) ||
        !isfinite(pstConfig->f32Ki) || !isfinite(pstConfig->f32SampleTimeSec) ||
        !isfinite(pstConfig->f32OutputMin) || !isfinite(pstConfig->f32OutputMax) ||
        pstConfig->f32Kp < 0.0F || pstConfig->f32Ki < 0.0F || pstConfig->f32SampleTimeSec <= 0.0F ||
        pstConfig->f32OutputMin > 0.0F || pstConfig->f32OutputMax < 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PiState stCandidate = {*pstConfig, 0.0F};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPiF32(f32PiState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Integral = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepPiF32(f32PiState* pstState, float f32Error, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Proportional = pstState->stConfig.f32Kp * f32Error;
    float f32Increment =
        (pstState->stConfig.f32Ki * pstState->stConfig.f32SampleTimeSec) * f32Error;
    float f32Integral = pstState->f32Integral + f32Increment;
    float f32Candidate = f32Proportional + f32Integral;
    if (!isfinite(f32Proportional) || !isfinite(f32Increment) || !isfinite(f32Integral) ||
        !isfinite(f32Candidate))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    if ((f32Candidate > pstState->stConfig.f32OutputMax && f32Increment > 0.0F) ||
        (f32Candidate < pstState->stConfig.f32OutputMin && f32Increment < 0.0F))
    {
        f32Integral = pstState->f32Integral;
    }
    float f32Unbounded = f32Proportional + f32Integral;
    if (!isfinite(f32Unbounded))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    float          f32Result;
    CONTROL_STATUS eStatus = limitF32(f32Unbounded, pstState->stConfig.f32OutputMin,
                                      pstState->stConfig.f32OutputMax, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }

    pstState->f32Integral = f32Integral;
    *pf32Output = f32Result;
    return CONTROL_OK;
}
