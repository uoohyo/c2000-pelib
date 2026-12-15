/*!
 * @file control_sogi_fll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Transactional non-normalized SOGI frequency adaptation.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_limit.h"
#include "control/control_sogi_fll.h"
#include "control_sogi_internal.h"

CONTROL_STATUS initSogiFllF32(f32SogiFllState* pstState, const f32SogiFllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32InitialFrequencyHz) ||
        !isfinite(pstConfig->f32MinFrequencyHz) || !isfinite(pstConfig->f32MaxFrequencyHz) ||
        !isfinite(pstConfig->f32GainK) || !isfinite(pstConfig->f32Gamma) ||
        !isfinite(pstConfig->f32SampleTimeSec) || !isfinite(pstConfig->f32MinAmplitudePu) ||
        pstConfig->f32MinFrequencyHz <= 0.0F ||
        pstConfig->f32MinFrequencyHz > pstConfig->f32InitialFrequencyHz ||
        pstConfig->f32InitialFrequencyHz > pstConfig->f32MaxFrequencyHz ||
        pstConfig->f32GainK <= 0.0F || pstConfig->f32Gamma <= 0.0F ||
        pstConfig->f32SampleTimeSec <= 0.0F || pstConfig->f32MinAmplitudePu <= 0.0F ||
        (double)pstConfig->f32MaxFrequencyHz * pstConfig->f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (!isfinite(6.283185307179586F * pstConfig->f32MaxFrequencyHz))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32SogiFllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f32SogiConfig  stSogiConfig = {pstConfig->f32InitialFrequencyHz, pstConfig->f32GainK,
                                   pstConfig->f32SampleTimeSec};
    CONTROL_STATUS eStatus = initSogiF32(&stCandidate.stSogi, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.f32OmegaRadSec = 6.283185307179586F * pstConfig->f32InitialFrequencyHz;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiFllF32(f32SogiFllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiFllConfig stConfig = pstState->stConfig;
    return initSogiFllF32(pstState, &stConfig);
}

CONTROL_STATUS stepSogiFllF32(f32SogiFllState* pstState, float f32InputPu,
                              f32SogiFllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32InputPu))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiFllState  stCandidate = *pstState;
    f32SogiFllOutput stResult = {0};
    CONTROL_STATUS   eStatus = stepSogiF32(&stCandidate.stSogi, f32InputPu, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }

    float  f32D = stResult.stSignal.f32InPhase;
    float  f32Q = stResult.stSignal.f32Quadrature;
    double f64AmplitudeSquared = (double)f32D * f32D + (double)f32Q * f32Q;
    double f64Threshold =
        (double)stCandidate.stConfig.f32MinAmplitudePu * stCandidate.stConfig.f32MinAmplitudePu;
    stResult.f32EstimatedFrequencyHz = stCandidate.stSogi.stConfig.f32FrequencyHz;
    if (f64AmplitudeSquared >= f64Threshold)
    {
        float f32Error = f32InputPu - f32D;
        float f32Delta = -stCandidate.stConfig.f32Gamma * f32Error * f32Q *
                         stCandidate.stConfig.f32SampleTimeSec;
        float f32Omega = stCandidate.f32OmegaRadSec + f32Delta;
        if (!isfinite(f32Error) || !isfinite(f32Delta) || !isfinite(f32Omega))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        eStatus = limitF32(f32Omega, 6.283185307179586F * stCandidate.stConfig.f32MinFrequencyHz,
                           6.283185307179586F * stCandidate.stConfig.f32MaxFrequencyHz,
                           &stCandidate.f32OmegaRadSec);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = limitF32(
            stCandidate.f32OmegaRadSec / 6.283185307179586F, stCandidate.stConfig.f32MinFrequencyHz,
            stCandidate.stConfig.f32MaxFrequencyHz, &stResult.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = updateSogiFrequencyF32(&stCandidate.stSogi, stResult.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        stResult.u16AdaptationEnabled = 1;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}
