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
