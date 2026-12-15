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

CONTROL_STATUS initSrfPllF32(f32SrfPllState* pstState, const f32SrfPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32MinAmplitude) ||
        pstConfig->f32MinAmplitude <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SrfPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initPllF32(&stCandidate.stLoop, &pstConfig->stLoop);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSrfPllF32(f32SrfPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SrfPllConfig stConfig = pstState->stConfig;
    return initSrfPllF32(pstState, &stConfig);
}

CONTROL_STATUS stepSrfPllF32(f32SrfPllState* pstState, const f32Stationary* pstInput,
                             f32SrfPllOutput* pstOutput)
{
    if (pstState == NULL || pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float          f32Magnitude;
    CONTROL_STATUS eStatus = magnitudeStationaryF32(pstInput, &f32Magnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32SrfPllState  stCandidate = *pstState;
    f32SrfPllOutput stResult = {0};
    eStatus = parkF32(pstInput, stCandidate.stLoop.stAngle.f32Rad, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (f32Magnitude >= stCandidate.stConfig.f32MinAmplitude)
    {
        float f32Error = stResult.stSignal.f32Q / f32Magnitude;
        eStatus = stepPllF32(&stCandidate.stLoop, f32Error, &stResult.stLoop);
        stResult.u16TrackingEnabled = 1;
    }
    else
    {
        eStatus = holdPllF32(&stCandidate.stLoop, &stResult.stLoop);
    }
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initSogiPllF32(f32SogiPllState* pstState, const f32SogiPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initSrfPllF32(&stCandidate.stSrf, &pstConfig->stSrf);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32SogiConfig stSogiConfig = {pstConfig->stSrf.stLoop.f32NominalFrequencyHz,
                                  pstConfig->f32GainK, pstConfig->stSrf.stLoop.f32SampleTimeSec};
    eStatus = initSogiF32(&stCandidate.stSogi, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiPllF32(f32SogiPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiPllConfig stConfig = pstState->stConfig;
    return initSogiPllF32(pstState, &stConfig);
}

CONTROL_STATUS stepSogiPllF32(f32SogiPllState* pstState, float f32Input,
                              f32SogiPllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SogiPllState  stCandidate = *pstState;
    f32SogiPllOutput stResult;
    CONTROL_STATUS   eStatus = stepSogiF32(&stCandidate.stSogi, f32Input, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32Stationary stStationary = {stResult.stSignal.f32InPhase, stResult.stSignal.f32Quadrature,
                                  0.0F};
    eStatus = stepSrfPllF32(&stCandidate.stSrf, &stStationary, &stResult.stTracking);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stResult.stTracking.u16TrackingEnabled == 1)
    {
        eStatus =
            updateSogiFrequencyF32(&stCandidate.stSogi, stResult.stTracking.stLoop.f32FrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initDsrfPllF32(f32DsrfPllState* pstState, const f32DsrfPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->stSrf.f32MinAmplitude) ||
        pstConfig->stSrf.f32MinAmplitude <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32DsrfPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initPllF32(&stCandidate.stLoop, &pstConfig->stSrf.stLoop);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initLpf1F32(&stCandidate.stPositiveD, pstConfig->f32SequenceCutoffHz,
                          pstConfig->stSrf.stLoop.f32SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stPositiveQ = stCandidate.stPositiveD;
    stCandidate.stNegativeD = stCandidate.stPositiveD;
    stCandidate.stNegativeQ = stCandidate.stPositiveD;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetDsrfPllF32(f32DsrfPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32DsrfPllConfig stConfig = pstState->stConfig;
    return initDsrfPllF32(pstState, &stConfig);
}

CONTROL_STATUS stepDsrfPllF32(f32DsrfPllState* pstState, const f32Stationary* pstInput,
                              f32DsrfPllOutput* pstOutput)
{
    if (pstState == NULL || pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float          f32InputMagnitude;
    CONTROL_STATUS eStatus = magnitudeStationaryF32(pstInput, &f32InputMagnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32DsrfPllState  stCandidate = *pstState;
    f32DsrfPllOutput stResult = {0};
    float            f32Angle = stCandidate.stLoop.stAngle.f32Rad;
    eStatus = parkF32(pstInput, f32Angle, &stResult.stPositiveRaw);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = parkNegativeF32(pstInput, f32Angle, &stResult.stNegativeRaw);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32Rotating stPreviousPositive = {pstState->stPositiveD.f32Output,
                                      pstState->stPositiveQ.f32Output, 0.0F};
    f32Rotating stPreviousNegative = {pstState->stNegativeD.f32Output,
                                      pstState->stNegativeQ.f32Output, 0.0F};
    f32SinCos   stRelative;
    eStatus = trigonometricDoubleAngleF32(f32Angle, &stRelative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = decoupleRotatingSinCosF32(&stResult.stPositiveRaw, &stPreviousNegative, &stRelative,
                                        &stResult.stPositive);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stRelative.f32Sin = -stRelative.f32Sin;
    eStatus = decoupleRotatingSinCosF32(&stResult.stNegativeRaw, &stPreviousPositive, &stRelative,
                                        &stResult.stNegative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F32(&stCandidate.stPositiveD, stResult.stPositive.f32D,
                          &stResult.stPositiveFiltered.f32D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F32(&stCandidate.stPositiveQ, stResult.stPositive.f32Q,
                          &stResult.stPositiveFiltered.f32Q);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F32(&stCandidate.stNegativeD, stResult.stNegative.f32D,
                          &stResult.stNegativeFiltered.f32D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F32(&stCandidate.stNegativeQ, stResult.stNegative.f32Q,
                          &stResult.stNegativeFiltered.f32Q);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stResult.stPositiveFiltered.f32Zero = pstInput->f32Zero;
    stResult.stNegativeFiltered.f32Zero = pstInput->f32Zero;
    float f32PositiveMagnitude;
    eStatus = magnitudeRotatingF32(&stResult.stPositiveFiltered, &f32PositiveMagnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Threshold = stCandidate.stConfig.stSrf.f32MinAmplitude;
    if (f32InputMagnitude >= f32Threshold && f32PositiveMagnitude >= f32Threshold)
    {
        float f32Error = stResult.stPositive.f32Q / f32PositiveMagnitude;
        if (!isfinite(f32Error))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        eStatus = stepPllF32(&stCandidate.stLoop, f32Error, &stResult.stLoop);
        stResult.u16TrackingEnabled = 1;
    }
    else
    {
        eStatus = holdPllF32(&stCandidate.stLoop, &stResult.stLoop);
    }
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

CONTROL_STATUS initSrfPllF64(f64SrfPllState* pstState, const f64SrfPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64MinAmplitude) ||
        pstConfig->f64MinAmplitude <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SrfPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initPllF64(&stCandidate.stLoop, &pstConfig->stLoop);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSrfPllF64(f64SrfPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SrfPllConfig stConfig = pstState->stConfig;
    return initSrfPllF64(pstState, &stConfig);
}

CONTROL_STATUS stepSrfPllF64(f64SrfPllState* pstState, const f64Stationary* pstInput,
                             f64SrfPllOutput* pstOutput)
{
    if (pstState == NULL || pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Magnitude;
    CONTROL_STATUS eStatus = magnitudeStationaryF64(pstInput, &f64Magnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64SrfPllState  stCandidate = *pstState;
    f64SrfPllOutput stResult = {0};
    eStatus = parkF64(pstInput, stCandidate.stLoop.stAngle.f64Rad, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (f64Magnitude >= stCandidate.stConfig.f64MinAmplitude)
    {
        double f64Error = stResult.stSignal.f64Q / f64Magnitude;
        eStatus = stepPllF64(&stCandidate.stLoop, f64Error, &stResult.stLoop);
        stResult.u16TrackingEnabled = 1;
    }
    else
    {
        eStatus = holdPllF64(&stCandidate.stLoop, &stResult.stLoop);
    }
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initSogiPllF64(f64SogiPllState* pstState, const f64SogiPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initSrfPllF64(&stCandidate.stSrf, &pstConfig->stSrf);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64SogiConfig stSogiConfig = {pstConfig->stSrf.stLoop.f64NominalFrequencyHz,
                                  pstConfig->f64GainK, pstConfig->stSrf.stLoop.f64SampleTimeSec};
    eStatus = initSogiF64(&stCandidate.stSogi, &stSogiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSogiPllF64(f64SogiPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiPllConfig stConfig = pstState->stConfig;
    return initSogiPllF64(pstState, &stConfig);
}

CONTROL_STATUS stepSogiPllF64(f64SogiPllState* pstState, double f64Input,
                              f64SogiPllOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SogiPllState  stCandidate = *pstState;
    f64SogiPllOutput stResult;
    CONTROL_STATUS   eStatus = stepSogiF64(&stCandidate.stSogi, f64Input, &stResult.stSignal);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64Stationary stStationary = {stResult.stSignal.f64InPhase, stResult.stSignal.f64Quadrature,
                                  0.0};
    eStatus = stepSrfPllF64(&stCandidate.stSrf, &stStationary, &stResult.stTracking);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (stResult.stTracking.u16TrackingEnabled == 1)
    {
        eStatus =
            updateSogiFrequencyF64(&stCandidate.stSogi, stResult.stTracking.stLoop.f64FrequencyHz);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS initDsrfPllF64(f64DsrfPllState* pstState, const f64DsrfPllConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->stSrf.f64MinAmplitude) ||
        pstConfig->stSrf.f64MinAmplitude <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64DsrfPllState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    CONTROL_STATUS eStatus = initPllF64(&stCandidate.stLoop, &pstConfig->stSrf.stLoop);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initLpf1F64(&stCandidate.stPositiveD, pstConfig->f64SequenceCutoffHz,
                          pstConfig->stSrf.stLoop.f64SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stCandidate.stPositiveQ = stCandidate.stPositiveD;
    stCandidate.stNegativeD = stCandidate.stPositiveD;
    stCandidate.stNegativeQ = stCandidate.stPositiveD;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetDsrfPllF64(f64DsrfPllState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64DsrfPllConfig stConfig = pstState->stConfig;
    return initDsrfPllF64(pstState, &stConfig);
}

CONTROL_STATUS stepDsrfPllF64(f64DsrfPllState* pstState, const f64Stationary* pstInput,
                              f64DsrfPllOutput* pstOutput)
{
    if (pstState == NULL || pstInput == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64InputMagnitude;
    CONTROL_STATUS eStatus = magnitudeStationaryF64(pstInput, &f64InputMagnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64DsrfPllState  stCandidate = *pstState;
    f64DsrfPllOutput stResult = {0};
    double           f64Angle = stCandidate.stLoop.stAngle.f64Rad;
    eStatus = parkF64(pstInput, f64Angle, &stResult.stPositiveRaw);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = parkNegativeF64(pstInput, f64Angle, &stResult.stNegativeRaw);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64Rotating stPreviousPositive = {pstState->stPositiveD.f64Output,
                                      pstState->stPositiveQ.f64Output, 0.0};
    f64Rotating stPreviousNegative = {pstState->stNegativeD.f64Output,
                                      pstState->stNegativeQ.f64Output, 0.0};
    f64SinCos   stRelative;
    eStatus = trigonometricDoubleAngleF64(f64Angle, &stRelative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = decoupleRotatingSinCosF64(&stResult.stPositiveRaw, &stPreviousNegative, &stRelative,
                                        &stResult.stPositive);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stRelative.f64Sin = -stRelative.f64Sin;
    eStatus = decoupleRotatingSinCosF64(&stResult.stNegativeRaw, &stPreviousPositive, &stRelative,
                                        &stResult.stNegative);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F64(&stCandidate.stPositiveD, stResult.stPositive.f64D,
                          &stResult.stPositiveFiltered.f64D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F64(&stCandidate.stPositiveQ, stResult.stPositive.f64Q,
                          &stResult.stPositiveFiltered.f64Q);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F64(&stCandidate.stNegativeD, stResult.stNegative.f64D,
                          &stResult.stNegativeFiltered.f64D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = stepLpf1F64(&stCandidate.stNegativeQ, stResult.stNegative.f64Q,
                          &stResult.stNegativeFiltered.f64Q);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    stResult.stPositiveFiltered.f64Zero = pstInput->f64Zero;
    stResult.stNegativeFiltered.f64Zero = pstInput->f64Zero;
    double f64PositiveMagnitude;
    eStatus = magnitudeRotatingF64(&stResult.stPositiveFiltered, &f64PositiveMagnitude);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Threshold = stCandidate.stConfig.stSrf.f64MinAmplitude;
    if (f64InputMagnitude >= f64Threshold && f64PositiveMagnitude >= f64Threshold)
    {
        double f64Error = stResult.stPositive.f64Q / f64PositiveMagnitude;
        if (!isfinite(f64Error))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        eStatus = stepPllF64(&stCandidate.stLoop, f64Error, &stResult.stLoop);
        stResult.u16TrackingEnabled = 1;
    }
    else
    {
        eStatus = holdPllF64(&stCandidate.stLoop, &stResult.stLoop);
    }
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
