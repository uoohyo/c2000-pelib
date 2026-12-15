/*!
 * @file control_filter.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief First-order low-pass processing with atomic state updates.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_filter.h"

CONTROL_STATUS initLpf1F32(f32Lpf1State* pstState, float f32CutoffHz, float f32SampleTimeSec)
{
    if (pstState == NULL || !isfinite(f32CutoffHz) || !isfinite(f32SampleTimeSec) ||
        f32CutoffHz <= 0.0F || f32SampleTimeSec <= 0.0F ||
        (double)f32CutoffHz * (double)f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Alpha = -expm1f(-6.283185307179586F * (f32CutoffHz * f32SampleTimeSec));
    if (!isfinite(f32Alpha) || f32Alpha <= 0.0F || f32Alpha >= 1.0F)
    {
        return CONTROL_NUMERIC_ERROR;
    }

    f32Lpf1State stCandidate = {f32Alpha, 0.0F};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetLpf1F32(f32Lpf1State* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Output = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepLpf1F32(f32Lpf1State* pstState, float f32Input, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Result = pstState->f32Output + pstState->f32Alpha * (f32Input - pstState->f32Output);
    if (!isfinite(f32Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f32Output = f32Result;
    *pf32Output = f32Result;
    return CONTROL_OK;
}
