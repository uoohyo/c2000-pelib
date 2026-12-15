/*!
 * @file control_sogi_fll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Optional transactional composition of the independent SOGI and FLL APIs.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_sogi_fll.h"

CONTROL_STATUS initSogiFllF32(f32SogiFllState* pstState, const f32SogiFllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiFllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f32FllConfig   stFllConfig = {pstConfig->f32InitialFrequencyHz, pstConfig->f32MinFrequencyHz,
                                  pstConfig->f32MaxFrequencyHz,     pstConfig->f32Gamma,
                                  pstConfig->f32SampleTimeSec,      pstConfig->f32MinAmplitudePu};
    CONTROL_STATUS eStatus = initFllF32(&stCandidate.stFll, &stFllConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32SogiConfig stSogiConfig = {pstConfig->f32InitialFrequencyHz, pstConfig->f32GainK,
                                  pstConfig->f32SampleTimeSec};
    eStatus = initSogiF32(&stCandidate.stSogi, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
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
    float f32D = stResult.stSignal.f32InPhase;
    float f32Q = stResult.stSignal.f32Quadrature;
    float f32ErrorProduct = (f32InputPu - f32D) * f32Q;
    float f32SignalPower = f32D * f32D + f32Q * f32Q;
    if (!isfinite(f32ErrorProduct) || !isfinite(f32SignalPower))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32FllOutput stFrequency;
    eStatus = stepFllF32(&stCandidate.stFll, f32ErrorProduct, f32SignalPower, &stFrequency);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stFrequency.u16AdaptationEnabled == 1)
    {
        eStatus = updateSogiFrequencyF32(&stCandidate.stSogi, stFrequency.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    stResult.f32EstimatedFrequencyHz = stFrequency.f32EstimatedFrequencyHz;
    stResult.u16AdaptationEnabled = stFrequency.u16AdaptationEnabled;
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}
