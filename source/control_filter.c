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

/*! @enum BIQUAD_KIND
 * @brief Internal selection of coefficient design; sample processing is shared.
 */
typedef enum
{
    BIQUAD_LOWPASS,
    BIQUAD_HIGHPASS,
    BIQUAD_BANDPASS,
    BIQUAD_NOTCH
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
