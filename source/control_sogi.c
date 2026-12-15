/*!
 * @file control_sogi.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Prewarped SOGI coefficient design and transactional signal processing.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control_sogi_internal.h"

CONTROL_STATUS updateSogiFrequencyF32(f32SogiState* pstState, float f32FrequencyHz)
{
    if (pstState == NULL || !isfinite(f32FrequencyHz) || f32FrequencyHz <= 0.0F ||
        (double)f32FrequencyHz * pstState->stConfig.f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Tangent =
        tan(3.141592653589793 * (double)f32FrequencyHz * pstState->stConfig.f32SampleTimeSec);
    double f64Gain = pstState->stConfig.f32GainK;
    double f64Denominator = 1.0 + f64Gain * f64Tangent + f64Tangent * f64Tangent;
    float  f32B0 = (float)(f64Gain * f64Tangent / f64Denominator);
    float  f32Q0 = (float)(f64Gain * f64Tangent * f64Tangent / f64Denominator);
    float  f32A1 = (float)(2.0 * (f64Tangent * f64Tangent - 1.0) / f64Denominator);
    float  f32A2 = (float)((1.0 - f64Gain * f64Tangent + f64Tangent * f64Tangent) / f64Denominator);
    if (!isfinite(f32B0) || !isfinite(f32Q0) || !isfinite(f32A1) || !isfinite(f32A2) ||
        f32B0 <= 0.0F || f32Q0 <= 0.0F || fabsf(f32A2) >= 1.0F ||
        1.0 + (double)f32A1 + f32A2 <= 0.0 || 1.0 - (double)f32A1 + f32A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f32B0 = f32B0;
    pstState->f32Q0 = f32Q0;
    pstState->f32A1 = f32A1;
    pstState->f32A2 = f32A2;
    pstState->stConfig.f32FrequencyHz = f32FrequencyHz;
    return CONTROL_OK;
}

CONTROL_STATUS initSogiF32(f32SogiState* pstState, const f32SogiConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32GainK) ||
        !isfinite(pstConfig->f32SampleTimeSec) || pstConfig->f32GainK <= 0.0F ||
        pstConfig->f32SampleTimeSec <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = updateSogiFrequencyF32(&stCandidate, pstConfig->f32FrequencyHz);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiF32(f32SogiState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Input1 = 0.0F;
    pstState->f32Input2 = 0.0F;
    pstState->f32InPhase1 = 0.0F;
    pstState->f32InPhase2 = 0.0F;
    pstState->f32Quadrature1 = 0.0F;
    pstState->f32Quadrature2 = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepSogiF32(f32SogiState* pstState, float f32Input, f32SogiOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32InPhase = pstState->f32B0 * (f32Input - pstState->f32Input2) -
                       pstState->f32A1 * pstState->f32InPhase1 -
                       pstState->f32A2 * pstState->f32InPhase2;
    float f32Quadrature =
        pstState->f32Q0 * (f32Input + 2.0F * pstState->f32Input1 + pstState->f32Input2) -
        pstState->f32A1 * pstState->f32Quadrature1 - pstState->f32A2 * pstState->f32Quadrature2;
    if (!isfinite(f32InPhase) || !isfinite(f32Quadrature))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f32Input2 = pstState->f32Input1;
    pstState->f32Input1 = f32Input;
    pstState->f32InPhase2 = pstState->f32InPhase1;
    pstState->f32InPhase1 = f32InPhase;
    pstState->f32Quadrature2 = pstState->f32Quadrature1;
    pstState->f32Quadrature1 = f32Quadrature;
    pstOutput->f32InPhase = f32InPhase;
    pstOutput->f32Quadrature = f32Quadrature;
    return CONTROL_OK;
}
