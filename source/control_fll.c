/*!
 * @file control_fll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Independent bounded integration of an externally supplied frequency-error detector.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_fll.h"
#include "control/control_limit.h"

CONTROL_STATUS initFllF32(f32FllState* pstState, const f32FllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32InitialFrequencyHz) ||
        !isfinite(pstConfig->f32MinFrequencyHz) || !isfinite(pstConfig->f32MaxFrequencyHz) ||
        !isfinite(pstConfig->f32Gamma) || !isfinite(pstConfig->f32SampleTimeSec) ||
        !isfinite(pstConfig->f32MinAmplitudePu) || pstConfig->f32MinFrequencyHz <= 0.0F ||
        pstConfig->f32MinFrequencyHz > pstConfig->f32InitialFrequencyHz ||
        pstConfig->f32InitialFrequencyHz > pstConfig->f32MaxFrequencyHz ||
        pstConfig->f32Gamma <= 0.0F || pstConfig->f32SampleTimeSec <= 0.0F ||
        pstConfig->f32MinAmplitudePu <= 0.0F ||
        (double)pstConfig->f32MaxFrequencyHz * pstConfig->f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (!isfinite(6.283185307179586F * pstConfig->f32MaxFrequencyHz))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32FllState stCandidate = {*pstConfig, 6.283185307179586F * pstConfig->f32InitialFrequencyHz,
                               pstConfig->f32InitialFrequencyHz};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetFllF32(f32FllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32OmegaRadSec = 6.283185307179586F * pstState->stConfig.f32InitialFrequencyHz;
    pstState->f32EstimatedFrequencyHz = pstState->stConfig.f32InitialFrequencyHz;
    return CONTROL_OK;
}

CONTROL_STATUS stepFllF32(f32FllState* pstState, float f32ErrorProductPu2, float f32SignalPowerPu2,
                          f32FllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32ErrorProductPu2) ||
        !isfinite(f32SignalPowerPu2) || f32SignalPowerPu2 < 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32FllOutput stResult = {pstState->f32EstimatedFrequencyHz, 0};
    double       f64Threshold =
        (double)pstState->stConfig.f32MinAmplitudePu * pstState->stConfig.f32MinAmplitudePu;
    float f32Omega = pstState->f32OmegaRadSec;
    if ((double)f32SignalPowerPu2 >= f64Threshold)
    {
        float f32Delta =
            -pstState->stConfig.f32Gamma * f32ErrorProductPu2 * pstState->stConfig.f32SampleTimeSec;
        f32Omega += f32Delta;
        if (!isfinite(f32Delta) || !isfinite(f32Omega))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        CONTROL_STATUS eStatus =
            limitF32(f32Omega, 6.283185307179586F * pstState->stConfig.f32MinFrequencyHz,
                     6.283185307179586F * pstState->stConfig.f32MaxFrequencyHz, &f32Omega);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = limitF32(f32Omega / 6.283185307179586F, pstState->stConfig.f32MinFrequencyHz,
                           pstState->stConfig.f32MaxFrequencyHz, &stResult.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        stResult.u16AdaptationEnabled = 1;
    }
    pstState->f32OmegaRadSec = f32Omega;
    pstState->f32EstimatedFrequencyHz = stResult.f32EstimatedFrequencyHz;
    *pstOutput = stResult;
    return CONTROL_OK;
}
