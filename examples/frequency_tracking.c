/*!
 * @file frequency_tracking.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Two-axis SOGI-FLL composition using independent public filter objects.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Example
#include "frequency_tracking.h"

CONTROL_STATUS stepDualSogiFllExampleF32(f32SogiState* pstAlpha, f32SogiState* pstBeta,
                                         f32FllState* pstFll, float f32AlphaPu, float f32BetaPu,
                                         f32DualSogiOutput* pstOutput)
{
    if (pstAlpha == NULL || pstBeta == NULL || pstFll == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiState      stAlpha = *pstAlpha;
    f32SogiState      stBeta = *pstBeta;
    f32FllState       stFll = *pstFll;
    f32DualSogiOutput stResult;
    CONTROL_STATUS    eStatus = stepSogiF32(&stAlpha, f32AlphaPu, &stResult.stAlphaSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepSogiF32(&stBeta, f32BetaPu, &stResult.stBetaSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus =
        extractSequenceF32(&stResult.stAlphaSignal, &stResult.stBetaSignal, &stResult.stSequence);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32AlphaD = stResult.stAlphaSignal.f32InPhase;
    float f32AlphaQ = stResult.stAlphaSignal.f32Quadrature;
    float f32BetaD = stResult.stBetaSignal.f32InPhase;
    float f32BetaQ = stResult.stBetaSignal.f32Quadrature;
    // Mean weighting keeps the detector scaling comparable to a single unit-amplitude axis.
    float f32ErrorProduct =
        0.5F * ((f32AlphaPu - f32AlphaD) * f32AlphaQ + (f32BetaPu - f32BetaD) * f32BetaQ);
    float f32SignalPower = 0.5F * (f32AlphaD * f32AlphaD + f32AlphaQ * f32AlphaQ +
                                   f32BetaD * f32BetaD + f32BetaQ * f32BetaQ);
    if (!isfinite(f32ErrorProduct) || !isfinite(f32SignalPower))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    eStatus = stepFllF32(&stFll, f32ErrorProduct, f32SignalPower, &stResult.stFrequency);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stResult.stFrequency.u16AdaptationEnabled == 1)
    {
        eStatus = updateSogiFrequencyF32(&stAlpha, stResult.stFrequency.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = updateSogiFrequencyF32(&stBeta, stResult.stFrequency.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstAlpha = stAlpha;
    *pstBeta = stBeta;
    *pstFll = stFll;
    *pstOutput = stResult;
    return CONTROL_OK;
}
