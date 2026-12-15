/*!
 * @file pelib_filter.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Filter coefficient design, independent states, and transactional compositions.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_filter.h"
#include "pelib/pelib_limit.h"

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

/*! @enum FIRST_ORDER_KIND
 * @brief First-order bilinear numerator selection.
 */
typedef enum
{
    FIRST_ORDER_LOWPASS,
    FIRST_ORDER_HIGHPASS,
    FIRST_ORDER_ALLPASS
} FIRST_ORDER_KIND;

static CONTROL_STATUS initFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                        float f32SampleTimeSec, FIRST_ORDER_KIND eKind)
{
    if (pstState == NULL || !isfinite(f32CutoffHz) || !isfinite(f32SampleTimeSec) ||
        f32CutoffHz <= 0.0F || f32SampleTimeSec <= 0.0F ||
        (double)f32CutoffHz * f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double             f64Tangent = tan(3.141592653589793 * (double)f32CutoffHz * f32SampleTimeSec);
    double             f64Denominator = 1.0 + f64Tangent;
    f32FirstOrderState stCandidate = {0};
    stCandidate.f32A1 = (float)((f64Tangent - 1.0) / f64Denominator);
    if (eKind == FIRST_ORDER_LOWPASS)
    {
        stCandidate.f32B0 = (float)(f64Tangent / f64Denominator);
        stCandidate.f32B1 = stCandidate.f32B0;
    }
    else if (eKind == FIRST_ORDER_HIGHPASS)
    {
        stCandidate.f32B0 = (float)(1.0 / f64Denominator);
        stCandidate.f32B1 = -stCandidate.f32B0;
    }
    else
    {
        stCandidate.f32B0 = stCandidate.f32A1;
        stCandidate.f32B1 = 1.0F;
    }
    if (!isfinite(stCandidate.f32A1) || fabsf(stCandidate.f32A1) >= 1.0F ||
        !isfinite(stCandidate.f32B0) || !isfinite(stCandidate.f32B1))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS initLowpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                        float f32SampleTimeSec)
{
    return initFirstOrderF32(pstState, f32CutoffHz, f32SampleTimeSec, FIRST_ORDER_LOWPASS);
}

CONTROL_STATUS initHighpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                         float f32SampleTimeSec)
{
    return initFirstOrderF32(pstState, f32CutoffHz, f32SampleTimeSec, FIRST_ORDER_HIGHPASS);
}

CONTROL_STATUS initAllpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                        float f32SampleTimeSec)
{
    return initFirstOrderF32(pstState, f32CutoffHz, f32SampleTimeSec, FIRST_ORDER_ALLPASS);
}

CONTROL_STATUS seedFirstOrderF32(f32FirstOrderState* pstState, float f32Input, float f32Output)
{
    if (pstState == NULL || !isfinite(f32Input) || !isfinite(f32Output))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Input1 = f32Input;
    pstState->f32Output1 = f32Output;
    return CONTROL_OK;
}

CONTROL_STATUS resetFirstOrderF32(f32FirstOrderState* pstState)
{
    return seedFirstOrderF32(pstState, 0.0F, 0.0F);
}

CONTROL_STATUS stepFirstOrderF32(f32FirstOrderState* pstState, float f32Input, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Result = pstState->f32B0 * f32Input + pstState->f32B1 * pstState->f32Input1 -
                      pstState->f32A1 * pstState->f32Output1;
    if (!isfinite(f32Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f32Input1 = f32Input;
    pstState->f32Output1 = f32Result;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

/*! @enum BIQUAD_KIND
 * @brief Internal selection of coefficient design; sample processing is shared.
 */
typedef enum
{
    BIQUAD_LOWPASS,
    BIQUAD_HIGHPASS,
    BIQUAD_BANDPASS,
    BIQUAD_NOTCH,
    BIQUAD_ALLPASS
} BIQUAD_KIND;

static CONTROL_STATUS initBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                    float f32SampleTimeSec, BIQUAD_KIND eKind)
{
    if (pstState == NULL || !isfinite(f32FrequencyHz) || !isfinite(f32Q) ||
        !isfinite(f32SampleTimeSec) || f32FrequencyHz <= 0.0F || f32Q <= 0.0F ||
        f32SampleTimeSec <= 0.0F || (double)f32FrequencyHz * f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double         f64Angle = 6.283185307179586 * (double)f32FrequencyHz * f32SampleTimeSec;
    double         f64Cosine = cos(f64Angle);
    double         f64Alpha = sin(f64Angle) / (2.0 * f32Q);
    double         f64Denominator = 1.0 + f64Alpha;
    f32BiquadState stCandidate = {0};
    stCandidate.f32A1 = (float)(-2.0 * f64Cosine / f64Denominator);
    stCandidate.f32A2 = (float)((1.0 - f64Alpha) / f64Denominator);

    switch (eKind)
    {
    case BIQUAD_LOWPASS:
        stCandidate.f32B0 = (float)((1.0 - f64Cosine) / (2.0 * f64Denominator));
        stCandidate.f32B1 = 2.0F * stCandidate.f32B0;
        stCandidate.f32B2 = stCandidate.f32B0;
        break;
    case BIQUAD_HIGHPASS:
        stCandidate.f32B0 = (float)((1.0 + f64Cosine) / (2.0 * f64Denominator));
        stCandidate.f32B1 = -2.0F * stCandidate.f32B0;
        stCandidate.f32B2 = stCandidate.f32B0;
        break;
    case BIQUAD_BANDPASS:
        stCandidate.f32B0 = (float)(f64Alpha / f64Denominator);
        stCandidate.f32B1 = 0.0F;
        stCandidate.f32B2 = -stCandidate.f32B0;
        break;
    case BIQUAD_ALLPASS:
        stCandidate.f32B0 = stCandidate.f32A2;
        stCandidate.f32B1 = stCandidate.f32A1;
        stCandidate.f32B2 = 1.0F;
        break;
    case BIQUAD_NOTCH:
        stCandidate.f32B0 = (float)(1.0 / f64Denominator);
        stCandidate.f32B1 = stCandidate.f32A1;
        stCandidate.f32B2 = stCandidate.f32B0;
        break;
    }

    // Test the rounded coefficients, not only the ideal design.
    if (!isfinite(stCandidate.f32B0) || !isfinite(stCandidate.f32B1) ||
        !isfinite(stCandidate.f32B2) || !isfinite(stCandidate.f32A1) ||
        !isfinite(stCandidate.f32A2) || fabsf(stCandidate.f32A2) >= 1.0F ||
        1.0 + (double)stCandidate.f32A1 + stCandidate.f32A2 <= 0.0 ||
        1.0 - (double)stCandidate.f32A1 + stCandidate.f32A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }

    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS initLowpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                    float f32SampleTimeSec)
{
    return initBiquadF32(pstState, f32FrequencyHz, f32Q, f32SampleTimeSec, BIQUAD_LOWPASS);
}

CONTROL_STATUS initHighpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                     float f32SampleTimeSec)
{
    return initBiquadF32(pstState, f32FrequencyHz, f32Q, f32SampleTimeSec, BIQUAD_HIGHPASS);
}

CONTROL_STATUS initBandpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                     float f32SampleTimeSec)
{
    return initBiquadF32(pstState, f32FrequencyHz, f32Q, f32SampleTimeSec, BIQUAD_BANDPASS);
}

CONTROL_STATUS initNotchBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                  float f32SampleTimeSec)
{
    return initBiquadF32(pstState, f32FrequencyHz, f32Q, f32SampleTimeSec, BIQUAD_NOTCH);
}

CONTROL_STATUS initAllpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                    float f32SampleTimeSec)
{
    return initBiquadF32(pstState, f32FrequencyHz, f32Q, f32SampleTimeSec, BIQUAD_ALLPASS);
}

CONTROL_STATUS updateBiquadCoefficientsF32(f32BiquadState*              pstState,
                                           const f32BiquadCoefficients* pstCoefficients)
{
    if (pstState == NULL || pstCoefficients == NULL || !isfinite(pstCoefficients->f32B0) ||
        !isfinite(pstCoefficients->f32B1) || !isfinite(pstCoefficients->f32B2) ||
        !isfinite(pstCoefficients->f32A1) || !isfinite(pstCoefficients->f32A2))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (fabsf(pstCoefficients->f32A2) >= 1.0F ||
        1.0 + (double)pstCoefficients->f32A1 + pstCoefficients->f32A2 <= 0.0 ||
        1.0 - (double)pstCoefficients->f32A1 + pstCoefficients->f32A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f32B0 = pstCoefficients->f32B0;
    pstState->f32B1 = pstCoefficients->f32B1;
    pstState->f32B2 = pstCoefficients->f32B2;
    pstState->f32A1 = pstCoefficients->f32A1;
    pstState->f32A2 = pstCoefficients->f32A2;
    return CONTROL_OK;
}

CONTROL_STATUS initBiquadCoefficientsF32(f32BiquadState*              pstState,
                                         const f32BiquadCoefficients* pstCoefficients)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32BiquadState stCandidate = {0};
    CONTROL_STATUS eStatus = updateBiquadCoefficientsF32(&stCandidate, pstCoefficients);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedBiquadF32(f32BiquadState* pstState, const f32BiquadHistory* pstHistory)
{
    if (pstState == NULL || pstHistory == NULL || !isfinite(pstHistory->f32Input1) ||
        !isfinite(pstHistory->f32Input2) || !isfinite(pstHistory->f32Output1) ||
        !isfinite(pstHistory->f32Output2))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Input1 = pstHistory->f32Input1;
    pstState->f32Input2 = pstHistory->f32Input2;
    pstState->f32Output1 = pstHistory->f32Output1;
    pstState->f32Output2 = pstHistory->f32Output2;
    return CONTROL_OK;
}

static CONTROL_STATUS initBandEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz,
                                       float f32SampleTimeSec, BIQUAD_KIND eKind)
{
    if (pstState == NULL || !isfinite(f32LowerHz) || !isfinite(f32UpperHz) ||
        !isfinite(f32SampleTimeSec) || f32LowerHz <= 0.0F || f32LowerHz >= f32UpperHz ||
        f32SampleTimeSec <= 0.0F || (double)f32UpperHz * f32SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double                f64Lower = tan(3.141592653589793 * (double)f32LowerHz * f32SampleTimeSec);
    double                f64Upper = tan(3.141592653589793 * (double)f32UpperHz * f32SampleTimeSec);
    double                f64Product = f64Lower * f64Upper;
    double                f64Width = f64Upper - f64Lower;
    double                f64Denominator = 1.0 + f64Width + f64Product;
    f32BiquadCoefficients stCoefficients = {0};
    stCoefficients.f32A1 = (float)(2.0 * (f64Product - 1.0) / f64Denominator);
    stCoefficients.f32A2 = (float)((1.0 - f64Width + f64Product) / f64Denominator);
    if (eKind == BIQUAD_BANDPASS)
    {
        stCoefficients.f32B0 = (float)(f64Width / f64Denominator);
        stCoefficients.f32B2 = -stCoefficients.f32B0;
    }
    else
    {
        stCoefficients.f32B0 = (float)((1.0 + f64Product) / f64Denominator);
        stCoefficients.f32B1 = stCoefficients.f32A1;
        stCoefficients.f32B2 = stCoefficients.f32B0;
    }
    return initBiquadCoefficientsF32(pstState, &stCoefficients);
}

CONTROL_STATUS initBandpassEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz,
                                    float f32SampleTimeSec)
{
    return initBandEdgesF32(pstState, f32LowerHz, f32UpperHz, f32SampleTimeSec, BIQUAD_BANDPASS);
}

CONTROL_STATUS initBandstopEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz,
                                    float f32SampleTimeSec)
{
    return initBandEdgesF32(pstState, f32LowerHz, f32UpperHz, f32SampleTimeSec, BIQUAD_NOTCH);
}

CONTROL_STATUS resetBiquadF32(f32BiquadState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Input1 = 0.0F;
    pstState->f32Input2 = 0.0F;
    pstState->f32Output1 = 0.0F;
    pstState->f32Output2 = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepBiquadF32(f32BiquadState* pstState, float f32Input, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Result = pstState->f32B0 * f32Input + pstState->f32B1 * pstState->f32Input1 +
                      pstState->f32B2 * pstState->f32Input2 -
                      pstState->f32A1 * pstState->f32Output1 -
                      pstState->f32A2 * pstState->f32Output2;
    if (!isfinite(f32Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f32Input2 = pstState->f32Input1;
    pstState->f32Input1 = f32Input;
    pstState->f32Output2 = pstState->f32Output1;
    pstState->f32Output1 = f32Result;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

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

CONTROL_STATUS extractSequenceF32(const f32SogiOutput* pstAlpha, const f32SogiOutput* pstBeta,
                                  f32SequenceOutput* pstOutput)
{
    if (pstAlpha == NULL || pstBeta == NULL || pstOutput == NULL ||
        !isfinite(pstAlpha->f32InPhase) || !isfinite(pstAlpha->f32Quadrature) ||
        !isfinite(pstBeta->f32InPhase) || !isfinite(pstBeta->f32Quadrature))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SequenceOutput stResult = {
        {0.5F * pstAlpha->f32InPhase - 0.5F * pstBeta->f32Quadrature,
         0.5F * pstAlpha->f32Quadrature + 0.5F * pstBeta->f32InPhase, 0.0F},
        {0.5F * pstAlpha->f32InPhase + 0.5F * pstBeta->f32Quadrature,
         0.5F * pstBeta->f32InPhase - 0.5F * pstAlpha->f32Quadrature, 0.0F}};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initDsogiFllF32(f32DsogiFllState* pstState, const f32SogiFllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32DsogiFllState stCandidate = {0};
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
    eStatus = initSogiF32(&stCandidate.stAlpha, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stBeta = stCandidate.stAlpha;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetDsogiFllF32(f32DsogiFllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiFllConfig stConfig = pstState->stConfig;
    return initDsogiFllF32(pstState, &stConfig);
}

CONTROL_STATUS stepDsogiFllF32(f32DsogiFllState* pstState, float f32AlphaPu, float f32BetaPu,
                               f32DsogiFllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32AlphaPu) || !isfinite(f32BetaPu))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32DsogiFllState  stCandidate = *pstState;
    f32DsogiFllOutput stResult;
    CONTROL_STATUS eStatus = stepSogiF32(&stCandidate.stAlpha, f32AlphaPu, &stResult.stAlphaSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepSogiF32(&stCandidate.stBeta, f32BetaPu, &stResult.stBetaSignal);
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
    eStatus =
        stepFllF32(&stCandidate.stFll, f32ErrorProduct, f32SignalPower, &stResult.stFrequency);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stResult.stFrequency.u16AdaptationEnabled == 1)
    {
        eStatus = updateSogiFrequencyF32(&stCandidate.stAlpha,
                                         stResult.stFrequency.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = updateSogiFrequencyF32(&stCandidate.stBeta,
                                         stResult.stFrequency.f32EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS initLpf1F64(f64Lpf1State* pstState, double f64CutoffHz, double f64SampleTimeSec)
{
    if (pstState == NULL || !isfinite(f64CutoffHz) || !isfinite(f64SampleTimeSec) ||
        f64CutoffHz <= 0.0 || f64SampleTimeSec <= 0.0 || f64CutoffHz * f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Alpha = -expm1(-6.283185307179586 * (f64CutoffHz * f64SampleTimeSec));
    if (!isfinite(f64Alpha) || f64Alpha <= 0.0 || f64Alpha >= 1.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }

    f64Lpf1State stCandidate = {f64Alpha, 0.0};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetLpf1F64(f64Lpf1State* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Output = 0.0;
    return CONTROL_OK;
}

CONTROL_STATUS stepLpf1F64(f64Lpf1State* pstState, double f64Input, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Result = pstState->f64Output + pstState->f64Alpha * (f64Input - pstState->f64Output);
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f64Output = f64Result;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

static CONTROL_STATUS initFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                        double f64SampleTimeSec, FIRST_ORDER_KIND eKind)
{
    if (pstState == NULL || !isfinite(f64CutoffHz) || !isfinite(f64SampleTimeSec) ||
        f64CutoffHz <= 0.0 || f64SampleTimeSec <= 0.0 || f64CutoffHz * f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double             f64Tangent = tan(3.141592653589793 * f64CutoffHz * f64SampleTimeSec);
    double             f64Denominator = 1.0 + f64Tangent;
    f64FirstOrderState stCandidate = {0};
    stCandidate.f64A1 = ((f64Tangent - 1.0) / f64Denominator);
    if (eKind == FIRST_ORDER_LOWPASS)
    {
        stCandidate.f64B0 = (f64Tangent / f64Denominator);
        stCandidate.f64B1 = stCandidate.f64B0;
    }
    else if (eKind == FIRST_ORDER_HIGHPASS)
    {
        stCandidate.f64B0 = (1.0 / f64Denominator);
        stCandidate.f64B1 = -stCandidate.f64B0;
    }
    else
    {
        stCandidate.f64B0 = stCandidate.f64A1;
        stCandidate.f64B1 = 1.0;
    }
    if (!isfinite(stCandidate.f64A1) || fabs(stCandidate.f64A1) >= 1.0 ||
        !isfinite(stCandidate.f64B0) || !isfinite(stCandidate.f64B1))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS initLowpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                        double f64SampleTimeSec)
{
    return initFirstOrderF64(pstState, f64CutoffHz, f64SampleTimeSec, FIRST_ORDER_LOWPASS);
}

CONTROL_STATUS initHighpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                         double f64SampleTimeSec)
{
    return initFirstOrderF64(pstState, f64CutoffHz, f64SampleTimeSec, FIRST_ORDER_HIGHPASS);
}

CONTROL_STATUS initAllpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                        double f64SampleTimeSec)
{
    return initFirstOrderF64(pstState, f64CutoffHz, f64SampleTimeSec, FIRST_ORDER_ALLPASS);
}

CONTROL_STATUS seedFirstOrderF64(f64FirstOrderState* pstState, double f64Input, double f64Output)
{
    if (pstState == NULL || !isfinite(f64Input) || !isfinite(f64Output))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Input1 = f64Input;
    pstState->f64Output1 = f64Output;
    return CONTROL_OK;
}

CONTROL_STATUS resetFirstOrderF64(f64FirstOrderState* pstState)
{
    return seedFirstOrderF64(pstState, 0.0, 0.0);
}

CONTROL_STATUS stepFirstOrderF64(f64FirstOrderState* pstState, double f64Input, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Result = pstState->f64B0 * f64Input + pstState->f64B1 * pstState->f64Input1 -
                       pstState->f64A1 * pstState->f64Output1;
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f64Input1 = f64Input;
    pstState->f64Output1 = f64Result;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

static CONTROL_STATUS initBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                    double f64SampleTimeSec, BIQUAD_KIND eKind)
{
    if (pstState == NULL || !isfinite(f64FrequencyHz) || !isfinite(f64Q) ||
        !isfinite(f64SampleTimeSec) || f64FrequencyHz <= 0.0 || f64Q <= 0.0 ||
        f64SampleTimeSec <= 0.0 || f64FrequencyHz * f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double         f64Angle = 6.283185307179586 * f64FrequencyHz * f64SampleTimeSec;
    double         f64Cosine = cos(f64Angle);
    double         f64Alpha = sin(f64Angle) / (2.0 * f64Q);
    double         f64Denominator = 1.0 + f64Alpha;
    f64BiquadState stCandidate = {0};
    stCandidate.f64A1 = (-2.0 * f64Cosine / f64Denominator);
    stCandidate.f64A2 = ((1.0 - f64Alpha) / f64Denominator);

    switch (eKind)
    {
    case BIQUAD_LOWPASS:
        stCandidate.f64B0 = ((1.0 - f64Cosine) / (2.0 * f64Denominator));
        stCandidate.f64B1 = 2.0 * stCandidate.f64B0;
        stCandidate.f64B2 = stCandidate.f64B0;
        break;
    case BIQUAD_HIGHPASS:
        stCandidate.f64B0 = ((1.0 + f64Cosine) / (2.0 * f64Denominator));
        stCandidate.f64B1 = -2.0 * stCandidate.f64B0;
        stCandidate.f64B2 = stCandidate.f64B0;
        break;
    case BIQUAD_BANDPASS:
        stCandidate.f64B0 = (f64Alpha / f64Denominator);
        stCandidate.f64B1 = 0.0;
        stCandidate.f64B2 = -stCandidate.f64B0;
        break;
    case BIQUAD_ALLPASS:
        stCandidate.f64B0 = stCandidate.f64A2;
        stCandidate.f64B1 = stCandidate.f64A1;
        stCandidate.f64B2 = 1.0;
        break;
    case BIQUAD_NOTCH:
        stCandidate.f64B0 = (1.0 / f64Denominator);
        stCandidate.f64B1 = stCandidate.f64A1;
        stCandidate.f64B2 = stCandidate.f64B0;
        break;
    }

    // Test the rounded coefficients, not only the ideal design.
    if (!isfinite(stCandidate.f64B0) || !isfinite(stCandidate.f64B1) ||
        !isfinite(stCandidate.f64B2) || !isfinite(stCandidate.f64A1) ||
        !isfinite(stCandidate.f64A2) || fabs(stCandidate.f64A2) >= 1.0 ||
        1.0 + stCandidate.f64A1 + stCandidate.f64A2 <= 0.0 ||
        1.0 - stCandidate.f64A1 + stCandidate.f64A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }

    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS initLowpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                    double f64SampleTimeSec)
{
    return initBiquadF64(pstState, f64FrequencyHz, f64Q, f64SampleTimeSec, BIQUAD_LOWPASS);
}

CONTROL_STATUS initHighpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                     double f64SampleTimeSec)
{
    return initBiquadF64(pstState, f64FrequencyHz, f64Q, f64SampleTimeSec, BIQUAD_HIGHPASS);
}

CONTROL_STATUS initBandpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                     double f64SampleTimeSec)
{
    return initBiquadF64(pstState, f64FrequencyHz, f64Q, f64SampleTimeSec, BIQUAD_BANDPASS);
}

CONTROL_STATUS initNotchBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                  double f64SampleTimeSec)
{
    return initBiquadF64(pstState, f64FrequencyHz, f64Q, f64SampleTimeSec, BIQUAD_NOTCH);
}

CONTROL_STATUS initAllpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                    double f64SampleTimeSec)
{
    return initBiquadF64(pstState, f64FrequencyHz, f64Q, f64SampleTimeSec, BIQUAD_ALLPASS);
}

CONTROL_STATUS updateBiquadCoefficientsF64(f64BiquadState*              pstState,
                                           const f64BiquadCoefficients* pstCoefficients)
{
    if (pstState == NULL || pstCoefficients == NULL || !isfinite(pstCoefficients->f64B0) ||
        !isfinite(pstCoefficients->f64B1) || !isfinite(pstCoefficients->f64B2) ||
        !isfinite(pstCoefficients->f64A1) || !isfinite(pstCoefficients->f64A2))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (fabs(pstCoefficients->f64A2) >= 1.0 ||
        1.0 + pstCoefficients->f64A1 + pstCoefficients->f64A2 <= 0.0 ||
        1.0 - pstCoefficients->f64A1 + pstCoefficients->f64A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f64B0 = pstCoefficients->f64B0;
    pstState->f64B1 = pstCoefficients->f64B1;
    pstState->f64B2 = pstCoefficients->f64B2;
    pstState->f64A1 = pstCoefficients->f64A1;
    pstState->f64A2 = pstCoefficients->f64A2;
    return CONTROL_OK;
}

CONTROL_STATUS initBiquadCoefficientsF64(f64BiquadState*              pstState,
                                         const f64BiquadCoefficients* pstCoefficients)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64BiquadState stCandidate = {0};
    CONTROL_STATUS eStatus = updateBiquadCoefficientsF64(&stCandidate, pstCoefficients);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedBiquadF64(f64BiquadState* pstState, const f64BiquadHistory* pstHistory)
{
    if (pstState == NULL || pstHistory == NULL || !isfinite(pstHistory->f64Input1) ||
        !isfinite(pstHistory->f64Input2) || !isfinite(pstHistory->f64Output1) ||
        !isfinite(pstHistory->f64Output2))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Input1 = pstHistory->f64Input1;
    pstState->f64Input2 = pstHistory->f64Input2;
    pstState->f64Output1 = pstHistory->f64Output1;
    pstState->f64Output2 = pstHistory->f64Output2;
    return CONTROL_OK;
}

static CONTROL_STATUS initBandEdgesF64(f64BiquadState* pstState, double f64LowerHz,
                                       double f64UpperHz, double f64SampleTimeSec,
                                       BIQUAD_KIND eKind)
{
    if (pstState == NULL || !isfinite(f64LowerHz) || !isfinite(f64UpperHz) ||
        !isfinite(f64SampleTimeSec) || f64LowerHz <= 0.0 || f64LowerHz >= f64UpperHz ||
        f64SampleTimeSec <= 0.0 || f64UpperHz * f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double                f64Lower = tan(3.141592653589793 * f64LowerHz * f64SampleTimeSec);
    double                f64Upper = tan(3.141592653589793 * f64UpperHz * f64SampleTimeSec);
    double                f64Product = f64Lower * f64Upper;
    double                f64Width = f64Upper - f64Lower;
    double                f64Denominator = 1.0 + f64Width + f64Product;
    f64BiquadCoefficients stCoefficients = {0};
    stCoefficients.f64A1 = (2.0 * (f64Product - 1.0) / f64Denominator);
    stCoefficients.f64A2 = ((1.0 - f64Width + f64Product) / f64Denominator);
    if (eKind == BIQUAD_BANDPASS)
    {
        stCoefficients.f64B0 = (f64Width / f64Denominator);
        stCoefficients.f64B2 = -stCoefficients.f64B0;
    }
    else
    {
        stCoefficients.f64B0 = ((1.0 + f64Product) / f64Denominator);
        stCoefficients.f64B1 = stCoefficients.f64A1;
        stCoefficients.f64B2 = stCoefficients.f64B0;
    }
    return initBiquadCoefficientsF64(pstState, &stCoefficients);
}

CONTROL_STATUS initBandpassEdgesF64(f64BiquadState* pstState, double f64LowerHz, double f64UpperHz,
                                    double f64SampleTimeSec)
{
    return initBandEdgesF64(pstState, f64LowerHz, f64UpperHz, f64SampleTimeSec, BIQUAD_BANDPASS);
}

CONTROL_STATUS initBandstopEdgesF64(f64BiquadState* pstState, double f64LowerHz, double f64UpperHz,
                                    double f64SampleTimeSec)
{
    return initBandEdgesF64(pstState, f64LowerHz, f64UpperHz, f64SampleTimeSec, BIQUAD_NOTCH);
}

CONTROL_STATUS resetBiquadF64(f64BiquadState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Input1 = 0.0;
    pstState->f64Input2 = 0.0;
    pstState->f64Output1 = 0.0;
    pstState->f64Output2 = 0.0;
    return CONTROL_OK;
}

CONTROL_STATUS stepBiquadF64(f64BiquadState* pstState, double f64Input, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Result = pstState->f64B0 * f64Input + pstState->f64B1 * pstState->f64Input1 +
                       pstState->f64B2 * pstState->f64Input2 -
                       pstState->f64A1 * pstState->f64Output1 -
                       pstState->f64A2 * pstState->f64Output2;
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    pstState->f64Input2 = pstState->f64Input1;
    pstState->f64Input1 = f64Input;
    pstState->f64Output2 = pstState->f64Output1;
    pstState->f64Output1 = f64Result;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS updateSogiFrequencyF64(f64SogiState* pstState, double f64FrequencyHz)
{
    if (pstState == NULL || !isfinite(f64FrequencyHz) || f64FrequencyHz <= 0.0 ||
        f64FrequencyHz * pstState->stConfig.f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Tangent =
        tan(3.141592653589793 * f64FrequencyHz * pstState->stConfig.f64SampleTimeSec);
    double f64Gain = pstState->stConfig.f64GainK;
    double f64Denominator = 1.0 + f64Gain * f64Tangent + f64Tangent * f64Tangent;
    double f64B0 = (f64Gain * f64Tangent / f64Denominator);
    double f64Q0 = (f64Gain * f64Tangent * f64Tangent / f64Denominator);
    double f64A1 = (2.0 * (f64Tangent * f64Tangent - 1.0) / f64Denominator);
    double f64A2 = ((1.0 - f64Gain * f64Tangent + f64Tangent * f64Tangent) / f64Denominator);
    if (!isfinite(f64B0) || !isfinite(f64Q0) || !isfinite(f64A1) || !isfinite(f64A2) ||
        f64B0 <= 0.0 || f64Q0 <= 0.0 || fabs(f64A2) >= 1.0 || 1.0 + f64A1 + f64A2 <= 0.0 ||
        1.0 - f64A1 + f64A2 <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f64B0 = f64B0;
    pstState->f64Q0 = f64Q0;
    pstState->f64A1 = f64A1;
    pstState->f64A2 = f64A2;
    pstState->stConfig.f64FrequencyHz = f64FrequencyHz;
    return CONTROL_OK;
}

CONTROL_STATUS initSogiF64(f64SogiState* pstState, const f64SogiConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64GainK) ||
        !isfinite(pstConfig->f64SampleTimeSec) || pstConfig->f64GainK <= 0.0 ||
        pstConfig->f64SampleTimeSec <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = updateSogiFrequencyF64(&stCandidate, pstConfig->f64FrequencyHz);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiF64(f64SogiState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Input1 = 0.0;
    pstState->f64Input2 = 0.0;
    pstState->f64InPhase1 = 0.0;
    pstState->f64InPhase2 = 0.0;
    pstState->f64Quadrature1 = 0.0;
    pstState->f64Quadrature2 = 0.0;
    return CONTROL_OK;
}

CONTROL_STATUS stepSogiF64(f64SogiState* pstState, double f64Input, f64SogiOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64InPhase = pstState->f64B0 * (f64Input - pstState->f64Input2) -
                        pstState->f64A1 * pstState->f64InPhase1 -
                        pstState->f64A2 * pstState->f64InPhase2;
    double f64Quadrature =
        pstState->f64Q0 * (f64Input + 2.0 * pstState->f64Input1 + pstState->f64Input2) -
        pstState->f64A1 * pstState->f64Quadrature1 - pstState->f64A2 * pstState->f64Quadrature2;
    if (!isfinite(f64InPhase) || !isfinite(f64Quadrature))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    pstState->f64Input2 = pstState->f64Input1;
    pstState->f64Input1 = f64Input;
    pstState->f64InPhase2 = pstState->f64InPhase1;
    pstState->f64InPhase1 = f64InPhase;
    pstState->f64Quadrature2 = pstState->f64Quadrature1;
    pstState->f64Quadrature1 = f64Quadrature;
    pstOutput->f64InPhase = f64InPhase;
    pstOutput->f64Quadrature = f64Quadrature;
    return CONTROL_OK;
}

CONTROL_STATUS initFllF64(f64FllState* pstState, const f64FllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64InitialFrequencyHz) ||
        !isfinite(pstConfig->f64MinFrequencyHz) || !isfinite(pstConfig->f64MaxFrequencyHz) ||
        !isfinite(pstConfig->f64Gamma) || !isfinite(pstConfig->f64SampleTimeSec) ||
        !isfinite(pstConfig->f64MinAmplitudePu) || pstConfig->f64MinFrequencyHz <= 0.0 ||
        pstConfig->f64MinFrequencyHz > pstConfig->f64InitialFrequencyHz ||
        pstConfig->f64InitialFrequencyHz > pstConfig->f64MaxFrequencyHz ||
        pstConfig->f64Gamma <= 0.0 || pstConfig->f64SampleTimeSec <= 0.0 ||
        pstConfig->f64MinAmplitudePu <= 0.0 ||
        pstConfig->f64MaxFrequencyHz * pstConfig->f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (!isfinite(6.283185307179586 * pstConfig->f64MaxFrequencyHz))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f64FllState stCandidate = {*pstConfig, 6.283185307179586 * pstConfig->f64InitialFrequencyHz,
                               pstConfig->f64InitialFrequencyHz};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetFllF64(f64FllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64OmegaRadSec = 6.283185307179586 * pstState->stConfig.f64InitialFrequencyHz;
    pstState->f64EstimatedFrequencyHz = pstState->stConfig.f64InitialFrequencyHz;
    return CONTROL_OK;
}

CONTROL_STATUS stepFllF64(f64FllState* pstState, double f64ErrorProductPu2,
                          double f64SignalPowerPu2, f64FllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64ErrorProductPu2) ||
        !isfinite(f64SignalPowerPu2) || f64SignalPowerPu2 < 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64FllOutput stResult = {pstState->f64EstimatedFrequencyHz, 0};
    double       f64Omega = pstState->f64OmegaRadSec;
    // Compare amplitudes to avoid overflowing or underflowing the squared threshold.
    if (sqrt(f64SignalPowerPu2) >= pstState->stConfig.f64MinAmplitudePu)
    {
        double f64Delta =
            -pstState->stConfig.f64Gamma * f64ErrorProductPu2 * pstState->stConfig.f64SampleTimeSec;
        f64Omega += f64Delta;
        if (!isfinite(f64Delta) || !isfinite(f64Omega))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        CONTROL_STATUS eStatus =
            limitF64(f64Omega, 6.283185307179586 * pstState->stConfig.f64MinFrequencyHz,
                     6.283185307179586 * pstState->stConfig.f64MaxFrequencyHz, &f64Omega);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = limitF64(f64Omega / 6.283185307179586, pstState->stConfig.f64MinFrequencyHz,
                           pstState->stConfig.f64MaxFrequencyHz, &stResult.f64EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        stResult.u16AdaptationEnabled = 1;
    }
    pstState->f64OmegaRadSec = f64Omega;
    pstState->f64EstimatedFrequencyHz = stResult.f64EstimatedFrequencyHz;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initSogiFllF64(f64SogiFllState* pstState, const f64SogiFllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiFllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f64FllConfig   stFllConfig = {pstConfig->f64InitialFrequencyHz, pstConfig->f64MinFrequencyHz,
                                  pstConfig->f64MaxFrequencyHz,     pstConfig->f64Gamma,
                                  pstConfig->f64SampleTimeSec,      pstConfig->f64MinAmplitudePu};
    CONTROL_STATUS eStatus = initFllF64(&stCandidate.stFll, &stFllConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64SogiConfig stSogiConfig = {pstConfig->f64InitialFrequencyHz, pstConfig->f64GainK,
                                  pstConfig->f64SampleTimeSec};
    eStatus = initSogiF64(&stCandidate.stSogi, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiFllF64(f64SogiFllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiFllConfig stConfig = pstState->stConfig;
    return initSogiFllF64(pstState, &stConfig);
}

CONTROL_STATUS stepSogiFllF64(f64SogiFllState* pstState, double f64InputPu,
                              f64SogiFllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64InputPu))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiFllState  stCandidate = *pstState;
    f64SogiFllOutput stResult = {0};
    CONTROL_STATUS   eStatus = stepSogiF64(&stCandidate.stSogi, f64InputPu, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64D = stResult.stSignal.f64InPhase;
    double f64Q = stResult.stSignal.f64Quadrature;
    double f64ErrorProduct = (f64InputPu - f64D) * f64Q;
    double f64SignalPower = f64D * f64D + f64Q * f64Q;
    if (!isfinite(f64ErrorProduct) || !isfinite(f64SignalPower))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f64FllOutput stFrequency;
    eStatus = stepFllF64(&stCandidate.stFll, f64ErrorProduct, f64SignalPower, &stFrequency);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stFrequency.u16AdaptationEnabled == 1)
    {
        eStatus = updateSogiFrequencyF64(&stCandidate.stSogi, stFrequency.f64EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    stResult.f64EstimatedFrequencyHz = stFrequency.f64EstimatedFrequencyHz;
    stResult.u16AdaptationEnabled = stFrequency.u16AdaptationEnabled;
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS extractSequenceF64(const f64SogiOutput* pstAlpha, const f64SogiOutput* pstBeta,
                                  f64SequenceOutput* pstOutput)
{
    if (pstAlpha == NULL || pstBeta == NULL || pstOutput == NULL ||
        !isfinite(pstAlpha->f64InPhase) || !isfinite(pstAlpha->f64Quadrature) ||
        !isfinite(pstBeta->f64InPhase) || !isfinite(pstBeta->f64Quadrature))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SequenceOutput stResult = {{0.5 * pstAlpha->f64InPhase - 0.5 * pstBeta->f64Quadrature,
                                   0.5 * pstAlpha->f64Quadrature + 0.5 * pstBeta->f64InPhase, 0.0},
                                  {0.5 * pstAlpha->f64InPhase + 0.5 * pstBeta->f64Quadrature,
                                   0.5 * pstBeta->f64InPhase - 0.5 * pstAlpha->f64Quadrature, 0.0}};
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initDsogiFllF64(f64DsogiFllState* pstState, const f64SogiFllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64DsogiFllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f64FllConfig   stFllConfig = {pstConfig->f64InitialFrequencyHz, pstConfig->f64MinFrequencyHz,
                                  pstConfig->f64MaxFrequencyHz,     pstConfig->f64Gamma,
                                  pstConfig->f64SampleTimeSec,      pstConfig->f64MinAmplitudePu};
    CONTROL_STATUS eStatus = initFllF64(&stCandidate.stFll, &stFllConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64SogiConfig stSogiConfig = {pstConfig->f64InitialFrequencyHz, pstConfig->f64GainK,
                                  pstConfig->f64SampleTimeSec};
    eStatus = initSogiF64(&stCandidate.stAlpha, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stBeta = stCandidate.stAlpha;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetDsogiFllF64(f64DsogiFllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiFllConfig stConfig = pstState->stConfig;
    return initDsogiFllF64(pstState, &stConfig);
}

CONTROL_STATUS stepDsogiFllF64(f64DsogiFllState* pstState, double f64AlphaPu, double f64BetaPu,
                               f64DsogiFllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64AlphaPu) || !isfinite(f64BetaPu))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64DsogiFllState  stCandidate = *pstState;
    f64DsogiFllOutput stResult;
    CONTROL_STATUS eStatus = stepSogiF64(&stCandidate.stAlpha, f64AlphaPu, &stResult.stAlphaSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepSogiF64(&stCandidate.stBeta, f64BetaPu, &stResult.stBetaSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus =
        extractSequenceF64(&stResult.stAlphaSignal, &stResult.stBetaSignal, &stResult.stSequence);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64AlphaD = stResult.stAlphaSignal.f64InPhase;
    double f64AlphaQ = stResult.stAlphaSignal.f64Quadrature;
    double f64BetaD = stResult.stBetaSignal.f64InPhase;
    double f64BetaQ = stResult.stBetaSignal.f64Quadrature;
    // Mean weighting keeps the detector scaling comparable to a single unit-amplitude axis.
    double f64ErrorProduct =
        0.5 * ((f64AlphaPu - f64AlphaD) * f64AlphaQ + (f64BetaPu - f64BetaD) * f64BetaQ);
    double f64SignalPower = 0.5 * (f64AlphaD * f64AlphaD + f64AlphaQ * f64AlphaQ +
                                   f64BetaD * f64BetaD + f64BetaQ * f64BetaQ);
    if (!isfinite(f64ErrorProduct) || !isfinite(f64SignalPower))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    eStatus =
        stepFllF64(&stCandidate.stFll, f64ErrorProduct, f64SignalPower, &stResult.stFrequency);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stResult.stFrequency.u16AdaptationEnabled == 1)
    {
        eStatus = updateSogiFrequencyF64(&stCandidate.stAlpha,
                                         stResult.stFrequency.f64EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = updateSogiFrequencyF64(&stCandidate.stBeta,
                                         stResult.stFrequency.f64EstimatedFrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
