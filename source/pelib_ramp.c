/*!
 * @file pelib_ramp.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Asymmetric rate limiting with caller-owned state.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_ramp.h"

CONTROL_STATUS initRampF32(f32RampState* pstState, const f32RampConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32RiseRatePerSec) ||
        !isfinite(pstConfig->f32FallRatePerSec) || !isfinite(pstConfig->f32SampleTimeSec) ||
        pstConfig->f32RiseRatePerSec < 0.0F || pstConfig->f32FallRatePerSec < 0.0F ||
        pstConfig->f32SampleTimeSec <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32RampState stCandidate = {*pstConfig, 0.0F};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetRampF32(f32RampState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Output = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepRampF32(f32RampState* pstState, float f32Target, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Target))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Difference = f32Target - pstState->f32Output;
    float f32Rate = f32Difference >= 0.0F ? pstState->stConfig.f32RiseRatePerSec
                                          : pstState->stConfig.f32FallRatePerSec;
    float f32Change = f32Rate * pstState->stConfig.f32SampleTimeSec;
    if (!isfinite(f32Difference) || !isfinite(f32Change))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    float f32Result = f32Target;
    if (f32Difference > f32Change)
    {
        f32Result = pstState->f32Output + f32Change;
    }
    else if (f32Difference < -f32Change)
    {
        f32Result = pstState->f32Output - f32Change;
    }
    if (!isfinite(f32Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f32Output = f32Result;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS initRampF64(f64RampState* pstState, const f64RampConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64RiseRatePerSec) ||
        !isfinite(pstConfig->f64FallRatePerSec) || !isfinite(pstConfig->f64SampleTimeSec) ||
        pstConfig->f64RiseRatePerSec < 0.0 || pstConfig->f64FallRatePerSec < 0.0 ||
        pstConfig->f64SampleTimeSec <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64RampState stCandidate = {*pstConfig, 0.0};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetRampF64(f64RampState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Output = 0.0;
    return CONTROL_OK;
}

CONTROL_STATUS stepRampF64(f64RampState* pstState, double f64Target, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Target))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Difference = f64Target - pstState->f64Output;
    double f64Rate = f64Difference >= 0.0 ? pstState->stConfig.f64RiseRatePerSec
                                          : pstState->stConfig.f64FallRatePerSec;
    double f64Change = f64Rate * pstState->stConfig.f64SampleTimeSec;
    if (!isfinite(f64Difference) || !isfinite(f64Change))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    double f64Result = f64Target;
    if (f64Difference > f64Change)
    {
        f64Result = pstState->f64Output + f64Change;
    }
    else if (f64Difference < -f64Change)
    {
        f64Result = pstState->f64Output - f64Change;
    }
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f64Output = f64Result;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
