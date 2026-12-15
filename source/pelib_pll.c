/*!
 * @file pelib_pll.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Transactional detector-independent phase tracking using public numerical primitives.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_pll.h"
#include "pelib/pelib_limit.h"
#include "pelib/pelib_util.h"

CONTROL_STATUS initPllF32(f32PllState* pstState, const f32PllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32NominalFrequencyHz) ||
        !isfinite(pstConfig->f32MinFrequencyHz) || !isfinite(pstConfig->f32MaxFrequencyHz) ||
        !isfinite(pstConfig->f32SampleTimeSec) || !isfinite(pstConfig->f32InitialAngleRad) ||
        pstConfig->f32MinFrequencyHz <= 0.0F ||
        pstConfig->f32NominalFrequencyHz < pstConfig->f32MinFrequencyHz ||
        pstConfig->f32NominalFrequencyHz > pstConfig->f32MaxFrequencyHz ||
        pstConfig->f32SampleTimeSec <= 0.0F ||
        pstConfig->f32MaxFrequencyHz * pstConfig->f32SampleTimeSec >= 0.5F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Lower =
        CONTROL_TWO_PI_F32 * (pstConfig->f32MinFrequencyHz - pstConfig->f32NominalFrequencyHz);
    float f32Upper =
        CONTROL_TWO_PI_F32 * (pstConfig->f32MaxFrequencyHz - pstConfig->f32NominalFrequencyHz);
    float f32Omega = CONTROL_TWO_PI_F32 * pstConfig->f32NominalFrequencyHz;
    if (!isfinite(f32Lower) || !isfinite(f32Upper) || !isfinite(f32Omega) ||
        !isfinite(CONTROL_TWO_PI_F32 * pstConfig->f32MaxFrequencyHz))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32PllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f32PiCtrlConfig stPiConfig = {
        {pstConfig->f32Kp},
        {pstConfig->f32Ki, pstConfig->f32SampleTimeSec, f32Lower, f32Upper},
        {1, f32Lower, f32Upper},
        CONTROL_INTEGRAL_CONDITIONAL};
    CONTROL_STATUS eStatus = initPiCtrlF32(&stCandidate.stController, &stPiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initLpf1F32(&stCandidate.stFrequencyFilter, pstConfig->f32FrequencyCutoffHz,
                          pstConfig->f32SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = wrapF32(pstConfig->f32InitialAngleRad, 0.0F, CONTROL_TWO_PI_F32,
                      &stCandidate.stAngle.f32Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stAngle.f32RadPerSec = f32Omega;
    stCandidate.f32FrequencyHz = pstConfig->f32NominalFrequencyHz;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPllF32(f32PllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PllConfig stConfig = pstState->stConfig;
    return initPllF32(pstState, &stConfig);
}

CONTROL_STATUS holdPllF32(f32PllState* pstState, f32PllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32Angle       stNext;
    CONTROL_STATUS eStatus =
        stepAngleF32(&pstState->stAngle, pstState->stConfig.f32SampleTimeSec, &stNext);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PllOutput stResult = {stNext.f32Rad, pstState->f32FrequencyHz};
    pstState->stAngle = stNext;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS stepPllF32(f32PllState* pstState, float f32DetectorError, f32PllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32DetectorError))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PllState    stCandidate = *pstState;
    float          f32Correction;
    CONTROL_STATUS eStatus =
        stepPiCtrlF32(&stCandidate.stController, f32DetectorError, 1.0F, 0.0F, &f32Correction);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Filtered;
    eStatus = stepLpf1F32(&stCandidate.stFrequencyFilter, f32Correction, &f32Filtered);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Frequency =
        stCandidate.stConfig.f32NominalFrequencyHz + f32Filtered / CONTROL_TWO_PI_F32;
    if (!isfinite(f32Frequency))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    eStatus = limitF32(f32Frequency, stCandidate.stConfig.f32MinFrequencyHz,
                       stCandidate.stConfig.f32MaxFrequencyHz, &stCandidate.f32FrequencyHz);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stAngle.f32RadPerSec = CONTROL_TWO_PI_F32 * stCandidate.f32FrequencyHz;
    if (!isfinite(stCandidate.stAngle.f32RadPerSec))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32PllOutput stResult;
    eStatus = holdPllF32(&stCandidate, &stResult);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS initPllF64(f64PllState* pstState, const f64PllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64NominalFrequencyHz) ||
        !isfinite(pstConfig->f64MinFrequencyHz) || !isfinite(pstConfig->f64MaxFrequencyHz) ||
        !isfinite(pstConfig->f64SampleTimeSec) || !isfinite(pstConfig->f64InitialAngleRad) ||
        pstConfig->f64MinFrequencyHz <= 0.0 ||
        pstConfig->f64NominalFrequencyHz < pstConfig->f64MinFrequencyHz ||
        pstConfig->f64NominalFrequencyHz > pstConfig->f64MaxFrequencyHz ||
        pstConfig->f64SampleTimeSec <= 0.0 ||
        pstConfig->f64MaxFrequencyHz * pstConfig->f64SampleTimeSec >= 0.5)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Lower =
        CONTROL_TWO_PI_F64 * (pstConfig->f64MinFrequencyHz - pstConfig->f64NominalFrequencyHz);
    double f64Upper =
        CONTROL_TWO_PI_F64 * (pstConfig->f64MaxFrequencyHz - pstConfig->f64NominalFrequencyHz);
    double f64Omega = CONTROL_TWO_PI_F64 * pstConfig->f64NominalFrequencyHz;
    if (!isfinite(f64Lower) || !isfinite(f64Upper) || !isfinite(f64Omega) ||
        !isfinite(CONTROL_TWO_PI_F64 * pstConfig->f64MaxFrequencyHz))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f64PllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    f64PiCtrlConfig stPiConfig = {
        {pstConfig->f64Kp},
        {pstConfig->f64Ki, pstConfig->f64SampleTimeSec, f64Lower, f64Upper},
        {1, f64Lower, f64Upper},
        CONTROL_INTEGRAL_CONDITIONAL};
    CONTROL_STATUS eStatus = initPiCtrlF64(&stCandidate.stController, &stPiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initLpf1F64(&stCandidate.stFrequencyFilter, pstConfig->f64FrequencyCutoffHz,
                          pstConfig->f64SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = wrapF64(pstConfig->f64InitialAngleRad, 0.0, CONTROL_TWO_PI_F64,
                      &stCandidate.stAngle.f64Rad);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stAngle.f64RadPerSec = f64Omega;
    stCandidate.f64FrequencyHz = pstConfig->f64NominalFrequencyHz;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPllF64(f64PllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PllConfig stConfig = pstState->stConfig;
    return initPllF64(pstState, &stConfig);
}

CONTROL_STATUS holdPllF64(f64PllState* pstState, f64PllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64Angle       stNext;
    CONTROL_STATUS eStatus =
        stepAngleF64(&pstState->stAngle, pstState->stConfig.f64SampleTimeSec, &stNext);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PllOutput stResult = {stNext.f64Rad, pstState->f64FrequencyHz};
    pstState->stAngle = stNext;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS stepPllF64(f64PllState* pstState, double f64DetectorError, f64PllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64DetectorError))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PllState    stCandidate = *pstState;
    double         f64Correction;
    CONTROL_STATUS eStatus =
        stepPiCtrlF64(&stCandidate.stController, f64DetectorError, 1.0, 0.0, &f64Correction);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Filtered;
    eStatus = stepLpf1F64(&stCandidate.stFrequencyFilter, f64Correction, &f64Filtered);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Frequency =
        stCandidate.stConfig.f64NominalFrequencyHz + f64Filtered / CONTROL_TWO_PI_F64;
    if (!isfinite(f64Frequency))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    eStatus = limitF64(f64Frequency, stCandidate.stConfig.f64MinFrequencyHz,
                       stCandidate.stConfig.f64MaxFrequencyHz, &stCandidate.f64FrequencyHz);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stAngle.f64RadPerSec = CONTROL_TWO_PI_F64 * stCandidate.f64FrequencyHz;
    if (!isfinite(stCandidate.stAngle.f64RadPerSec))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f64PllOutput stResult;
    eStatus = holdPllF64(&stCandidate, &stResult);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
