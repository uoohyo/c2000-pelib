/*!
 * @file pelib_pid.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Controller terms, integral policies and transactional compositions.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_limit.h"
#include "pelib/pelib_pid.h"

CONTROL_STATUS initPiF32(f32PiState* pstState, const f32PiConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32Kp) ||
        !isfinite(pstConfig->f32Ki) || !isfinite(pstConfig->f32SampleTimeSec) ||
        !isfinite(pstConfig->f32OutputMin) || !isfinite(pstConfig->f32OutputMax) ||
        pstConfig->f32Kp < 0.0F || pstConfig->f32Ki < 0.0F || pstConfig->f32SampleTimeSec <= 0.0F ||
        pstConfig->f32OutputMin > 0.0F || pstConfig->f32OutputMax < 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PiState stCandidate = {*pstConfig, 0.0F};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPiF32(f32PiState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Integral = 0.0F;
    return CONTROL_OK;
}

CONTROL_STATUS stepPiF32(f32PiState* pstState, float f32Error, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Proportional = pstState->stConfig.f32Kp * f32Error;
    float f32Increment =
        (pstState->stConfig.f32Ki * pstState->stConfig.f32SampleTimeSec) * f32Error;
    float f32Integral = pstState->f32Integral + f32Increment;
    float f32Candidate = f32Proportional + f32Integral;
    if (!isfinite(f32Proportional) || !isfinite(f32Increment) || !isfinite(f32Integral) ||
        !isfinite(f32Candidate))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    if ((f32Candidate > pstState->stConfig.f32OutputMax && f32Increment > 0.0F) ||
        (f32Candidate < pstState->stConfig.f32OutputMin && f32Increment < 0.0F))
    {
        f32Integral = pstState->f32Integral;
    }
    float f32Unbounded = f32Proportional + f32Integral;
    if (!isfinite(f32Unbounded))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    float          f32Result;
    CONTROL_STATUS eStatus = limitF32(f32Unbounded, pstState->stConfig.f32OutputMin,
                                      pstState->stConfig.f32OutputMax, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }

    pstState->f32Integral = f32Integral;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS computePTermF32(const f32PTermConfig* pstConfig, float f32Error, float* pf32Output)
{
    if (pstConfig == NULL || pf32Output == NULL || !isfinite(pstConfig->f32Kp) ||
        !isfinite(f32Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Result = pstConfig->f32Kp * f32Error;
    if (!isfinite(f32Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32Output = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS initITermF32(f32ITermState* pstState, const f32ITermConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32Ki) ||
        !isfinite(pstConfig->f32SampleTimeSec) || pstConfig->f32SampleTimeSec <= 0.0F)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32ITermState  stCandidate = {*pstConfig, 0.0F};
    CONTROL_STATUS eStatus = limitF32(0.0F, pstConfig->f32IntegralMin, pstConfig->f32IntegralMax,
                                      &stCandidate.f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetITermF32(f32ITermState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    return limitF32(0.0F, pstState->stConfig.f32IntegralMin, pstState->stConfig.f32IntegralMax,
                    &pstState->f32Integral);
}

CONTROL_STATUS seedITermF32(f32ITermState* pstState, float f32Integral)
{
    if (pstState == NULL || !isfinite(f32Integral) ||
        f32Integral < pstState->stConfig.f32IntegralMin ||
        f32Integral > pstState->stConfig.f32IntegralMax)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f32Integral = f32Integral;
    return CONTROL_OK;
}

CONTROL_STATUS stepITermF32(f32ITermState* pstState, float f32Error, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Increment =
        (pstState->stConfig.f32Ki * pstState->stConfig.f32SampleTimeSec) * f32Error;
    float f32Integral = pstState->f32Integral + f32Increment;
    if (!isfinite(f32Increment) || !isfinite(f32Integral))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    CONTROL_STATUS eStatus = limitF32(f32Integral, pstState->stConfig.f32IntegralMin,
                                      pstState->stConfig.f32IntegralMax, &f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    pstState->f32Integral = f32Integral;
    *pf32Output = f32Integral;
    return CONTROL_OK;
}

CONTROL_STATUS initDTermF32(f32DTermState* pstState, const f32DTermConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32Kd) ||
        !isfinite(pstConfig->f32SampleTimeSec) || pstConfig->f32SampleTimeSec <= 0.0F ||
        pstConfig->u16FilterEnabled > 1)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32DTermState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    if (pstConfig->u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus =
            initLpf1F32(&stCandidate.stFilter, pstConfig->f32CutoffHz, pstConfig->f32SampleTimeSec);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedDTermF32(f32DTermState* pstState, float f32PreviousInput)
{
    if (pstState == NULL || !isfinite(f32PreviousInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = resetLpf1F32(&pstState->stFilter);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    pstState->f32PreviousInput = f32PreviousInput;
    return CONTROL_OK;
}

CONTROL_STATUS resetDTermF32(f32DTermState* pstState)
{
    return seedDTermF32(pstState, 0.0F);
}

CONTROL_STATUS stepDTermF32(f32DTermState* pstState, float f32Input, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Derivative = 0.0F;
    if (pstState->stConfig.f32Kd != 0.0F)
    {
        f32Derivative = pstState->stConfig.f32Kd * (f32Input - pstState->f32PreviousInput) /
                        pstState->stConfig.f32SampleTimeSec;
    }
    if (!isfinite(f32Derivative))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f32Lpf1State stFilter = pstState->stFilter;
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus = stepLpf1F32(&stFilter, f32Derivative, &f32Derivative);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    pstState->stFilter = stFilter;
    pstState->f32PreviousInput = f32Input;
    *pf32Output = f32Derivative;
    return CONTROL_OK;
}

static CONTROL_STATUS validateCtrlOutputF32(const f32CtrlOutputConfig* pstConfig)
{
    if (pstConfig->u16LimitEnabled > 1 ||
        (pstConfig->u16LimitEnabled == 1 &&
         (!isfinite(pstConfig->f32OutputMin) || !isfinite(pstConfig->f32OutputMax) ||
          pstConfig->f32OutputMin > pstConfig->f32OutputMax)))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    return CONTROL_OK;
}

static CONTROL_STATUS computeCtrlValueF32(float f32P, float f32I, float f32D, float f32Gain,
                                          float f32Correction, float* pf32Output)
{
    float f32Value = f32Correction;
    if (f32Gain != 0.0F)
    {
        float f32Sum = f32P + f32I + f32D;
        if (!isfinite(f32Sum))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        f32Value += f32Gain * f32Sum;
    }
    if (!isfinite(f32Value))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32Output = f32Value;
    return CONTROL_OK;
}

static CONTROL_STATUS boundCtrlValueF32(const f32CtrlOutputConfig* pstConfig, float f32Value,
                                        float* pf32Output)
{
    if (pstConfig->u16LimitEnabled == 1)
    {
        return limitF32(f32Value, pstConfig->f32OutputMin, pstConfig->f32OutputMax, pf32Output);
    }
    *pf32Output = f32Value;
    return CONTROL_OK;
}

static CONTROL_STATUS finishIntegralCtrlF32(const f32CtrlOutputConfig* pstConfig,
                                            CONTROL_INTEGRAL_POLICY ePolicy, float f32P, float f32D,
                                            float f32Gain, float f32Correction,
                                            float f32PreviousIntegral, f32ITermState* pstIntegral,
                                            float* pf32Output)
{
    float          f32Value;
    CONTROL_STATUS eStatus = computeCtrlValueF32(f32P, pstIntegral->f32Integral, f32D, f32Gain,
                                                 f32Correction, &f32Value);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (ePolicy == CONTROL_INTEGRAL_CONDITIONAL && pstConfig->u16LimitEnabled == 1 &&
        f32Gain != 0.0F)
    {
        float f32OutputIncrement = f32Gain * (pstIntegral->f32Integral - f32PreviousIntegral);
        if (!isfinite(f32OutputIncrement))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        if ((f32Value > pstConfig->f32OutputMax && f32OutputIncrement > 0.0F) ||
            (f32Value < pstConfig->f32OutputMin && f32OutputIncrement < 0.0F))
        {
            eStatus = seedITermF32(pstIntegral, f32PreviousIntegral);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
            eStatus = computeCtrlValueF32(f32P, f32PreviousIntegral, f32D, f32Gain, f32Correction,
                                          &f32Value);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
        }
    }
    return boundCtrlValueF32(pstConfig, f32Value, pf32Output);
}

CONTROL_STATUS initPCtrlF32(f32PCtrlState* pstState, const f32PCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF32(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Proportional;
    eStatus = computePTermF32(&pstConfig->stP, 0.0F, &f32Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPCtrlF32(f32PCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PCtrlConfig stConfig = pstState->stConfig;
    return initPCtrlF32(pstState, &stConfig);
}

CONTROL_STATUS stepPCtrlF32(f32PCtrlState* pstState, float f32Error, float f32Gain,
                            float f32Correction, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error) || !isfinite(f32Gain) ||
        !isfinite(f32Correction))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float          f32P;
    CONTROL_STATUS eStatus = computePTermF32(&pstState->stConfig.stP, f32Error, &f32P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Result;
    eStatus = computeCtrlValueF32(f32P, 0.0F, 0.0F, f32Gain, f32Correction, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = boundCtrlValueF32(&pstState->stConfig.stOutput, f32Result, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pf32Output = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPiCtrlF32(f32PiCtrlState* pstState, const f32PiCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF32(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CLAMP &&
        pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CONDITIONAL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Proportional;
    eStatus = computePTermF32(&pstConfig->stP, 0.0F, &f32Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PiCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initITermF32(&stCandidate.stI, &pstConfig->stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPiCtrlF32(f32PiCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PiCtrlConfig stConfig = pstState->stConfig;
    return initPiCtrlF32(pstState, &stConfig);
}

CONTROL_STATUS updatePiCtrlLimitsF32(f32PiCtrlState* pstState, float f32IntegralMin,
                                     float f32IntegralMax, const f32CtrlOutputConfig* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF32(pstOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Integral;
    eStatus = limitF32(pstState->stI.f32Integral, f32IntegralMin, f32IntegralMax, &f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PiCtrlState stCandidate = *pstState;
    stCandidate.stConfig.stI.f32IntegralMin = f32IntegralMin;
    stCandidate.stConfig.stI.f32IntegralMax = f32IntegralMax;
    stCandidate.stConfig.stOutput = *pstOutput;
    eStatus = initITermF32(&stCandidate.stI, &stCandidate.stConfig.stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedITermF32(&stCandidate.stI, f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedPiCtrlF32(f32PiCtrlState* pstState, float f32Integral)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PiCtrlState stCandidate = *pstState;
    CONTROL_STATUS eStatus;
    eStatus = seedITermF32(&stCandidate.stI, f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPiCtrlF32(f32PiCtrlState* pstState, float f32Error, float f32Gain,
                             float f32Correction, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error) || !isfinite(f32Gain) ||
        !isfinite(f32Correction))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PiCtrlState stCandidate = *pstState;
    float          f32P;
    CONTROL_STATUS eStatus = computePTermF32(&pstState->stConfig.stP, f32Error, &f32P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32I;
    eStatus = stepITermF32(&stCandidate.stI, f32Error, &f32I);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Result;
    eStatus = finishIntegralCtrlF32(
        &pstState->stConfig.stOutput, pstState->stConfig.eIntegralPolicy, f32P, 0.0F, f32Gain,
        f32Correction, pstState->stI.f32Integral, &stCandidate.stI, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPdCtrlF32(f32PdCtrlState* pstState, const f32PdCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF32(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Proportional;
    eStatus = computePTermF32(&pstConfig->stP, 0.0F, &f32Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PdCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initDTermF32(&stCandidate.stD, &pstConfig->stD);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPdCtrlF32(f32PdCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PdCtrlConfig stConfig = pstState->stConfig;
    return initPdCtrlF32(pstState, &stConfig);
}

CONTROL_STATUS seedPdCtrlF32(f32PdCtrlState* pstState, float f32DerivativeInput)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PdCtrlState stCandidate = *pstState;
    CONTROL_STATUS eStatus;
    eStatus = seedDTermF32(&stCandidate.stD, f32DerivativeInput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPdCtrlF32(f32PdCtrlState* pstState, float f32Error, float f32DerivativeInput,
                             float f32Gain, float f32Correction, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error) || !isfinite(f32Gain) ||
        !isfinite(f32Correction) || !isfinite(f32DerivativeInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PdCtrlState stCandidate = *pstState;
    float          f32P;
    CONTROL_STATUS eStatus = computePTermF32(&pstState->stConfig.stP, f32Error, &f32P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32D;
    eStatus = stepDTermF32(&stCandidate.stD, f32DerivativeInput, &f32D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Result;
    eStatus = computeCtrlValueF32(f32P, 0.0F, f32D, f32Gain, f32Correction, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = boundCtrlValueF32(&pstState->stConfig.stOutput, f32Result, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPidCtrlF32(f32PidCtrlState* pstState, const f32PidCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF32(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CLAMP &&
        pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CONDITIONAL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    float f32Proportional;
    eStatus = computePTermF32(&pstConfig->stP, 0.0F, &f32Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f32PidCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initITermF32(&stCandidate.stI, &pstConfig->stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initDTermF32(&stCandidate.stD, &pstConfig->stD);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPidCtrlF32(f32PidCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PidCtrlConfig stConfig = pstState->stConfig;
    return initPidCtrlF32(pstState, &stConfig);
}

CONTROL_STATUS seedPidCtrlF32(f32PidCtrlState* pstState, float f32Integral,
                              float f32DerivativeInput)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PidCtrlState stCandidate = *pstState;
    CONTROL_STATUS  eStatus;
    eStatus = seedITermF32(&stCandidate.stI, f32Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedDTermF32(&stCandidate.stD, f32DerivativeInput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPidCtrlF32(f32PidCtrlState* pstState, float f32Error, float f32DerivativeInput,
                              float f32Gain, float f32Correction, float* pf32Output)
{
    if (pstState == NULL || pf32Output == NULL || !isfinite(f32Error) || !isfinite(f32Gain) ||
        !isfinite(f32Correction) || !isfinite(f32DerivativeInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32PidCtrlState stCandidate = *pstState;
    float           f32P;
    CONTROL_STATUS  eStatus = computePTermF32(&pstState->stConfig.stP, f32Error, &f32P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32I;
    eStatus = stepITermF32(&stCandidate.stI, f32Error, &f32I);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32D;
    eStatus = stepDTermF32(&stCandidate.stD, f32DerivativeInput, &f32D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Result;
    eStatus = finishIntegralCtrlF32(
        &pstState->stConfig.stOutput, pstState->stConfig.eIntegralPolicy, f32P, f32D, f32Gain,
        f32Correction, pstState->stI.f32Integral, &stCandidate.stI, &f32Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf32Output = f32Result;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS initPiF64(f64PiState* pstState, const f64PiConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64Kp) ||
        !isfinite(pstConfig->f64Ki) || !isfinite(pstConfig->f64SampleTimeSec) ||
        !isfinite(pstConfig->f64OutputMin) || !isfinite(pstConfig->f64OutputMax) ||
        pstConfig->f64Kp < 0.0 || pstConfig->f64Ki < 0.0 || pstConfig->f64SampleTimeSec <= 0.0 ||
        pstConfig->f64OutputMin > 0.0 || pstConfig->f64OutputMax < 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PiState stCandidate = {*pstConfig, 0.0};
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPiF64(f64PiState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Integral = 0.0;
    return CONTROL_OK;
}

CONTROL_STATUS stepPiF64(f64PiState* pstState, double f64Error, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Proportional = pstState->stConfig.f64Kp * f64Error;
    double f64Increment =
        (pstState->stConfig.f64Ki * pstState->stConfig.f64SampleTimeSec) * f64Error;
    double f64Integral = pstState->f64Integral + f64Increment;
    double f64Candidate = f64Proportional + f64Integral;
    if (!isfinite(f64Proportional) || !isfinite(f64Increment) || !isfinite(f64Integral) ||
        !isfinite(f64Candidate))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    if ((f64Candidate > pstState->stConfig.f64OutputMax && f64Increment > 0.0) ||
        (f64Candidate < pstState->stConfig.f64OutputMin && f64Increment < 0.0))
    {
        f64Integral = pstState->f64Integral;
    }
    double f64Unbounded = f64Proportional + f64Integral;
    if (!isfinite(f64Unbounded))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double         f64Result;
    CONTROL_STATUS eStatus = limitF64(f64Unbounded, pstState->stConfig.f64OutputMin,
                                      pstState->stConfig.f64OutputMax, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }

    pstState->f64Integral = f64Integral;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS computePTermF64(const f64PTermConfig* pstConfig, double f64Error, double* pf64Output)
{
    if (pstConfig == NULL || pf64Output == NULL || !isfinite(pstConfig->f64Kp) ||
        !isfinite(f64Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Result = pstConfig->f64Kp * f64Error;
    if (!isfinite(f64Result))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS initITermF64(f64ITermState* pstState, const f64ITermConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64Ki) ||
        !isfinite(pstConfig->f64SampleTimeSec) || pstConfig->f64SampleTimeSec <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64ITermState  stCandidate = {*pstConfig, 0.0};
    CONTROL_STATUS eStatus = limitF64(0.0, pstConfig->f64IntegralMin, pstConfig->f64IntegralMax,
                                      &stCandidate.f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetITermF64(f64ITermState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    return limitF64(0.0, pstState->stConfig.f64IntegralMin, pstState->stConfig.f64IntegralMax,
                    &pstState->f64Integral);
}

CONTROL_STATUS seedITermF64(f64ITermState* pstState, double f64Integral)
{
    if (pstState == NULL || !isfinite(f64Integral) ||
        f64Integral < pstState->stConfig.f64IntegralMin ||
        f64Integral > pstState->stConfig.f64IntegralMax)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->f64Integral = f64Integral;
    return CONTROL_OK;
}

CONTROL_STATUS stepITermF64(f64ITermState* pstState, double f64Error, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Increment =
        (pstState->stConfig.f64Ki * pstState->stConfig.f64SampleTimeSec) * f64Error;
    double f64Integral = pstState->f64Integral + f64Increment;
    if (!isfinite(f64Increment) || !isfinite(f64Integral))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    CONTROL_STATUS eStatus = limitF64(f64Integral, pstState->stConfig.f64IntegralMin,
                                      pstState->stConfig.f64IntegralMax, &f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    pstState->f64Integral = f64Integral;
    *pf64Output = f64Integral;
    return CONTROL_OK;
}

CONTROL_STATUS initDTermF64(f64DTermState* pstState, const f64DTermConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64Kd) ||
        !isfinite(pstConfig->f64SampleTimeSec) || pstConfig->f64SampleTimeSec <= 0.0 ||
        pstConfig->u16FilterEnabled > 1)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64DTermState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    if (pstConfig->u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus =
            initLpf1F64(&stCandidate.stFilter, pstConfig->f64CutoffHz, pstConfig->f64SampleTimeSec);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedDTermF64(f64DTermState* pstState, double f64PreviousInput)
{
    if (pstState == NULL || !isfinite(f64PreviousInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = resetLpf1F64(&pstState->stFilter);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    pstState->f64PreviousInput = f64PreviousInput;
    return CONTROL_OK;
}

CONTROL_STATUS resetDTermF64(f64DTermState* pstState)
{
    return seedDTermF64(pstState, 0.0);
}

CONTROL_STATUS stepDTermF64(f64DTermState* pstState, double f64Input, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Derivative = 0.0;
    if (pstState->stConfig.f64Kd != 0.0)
    {
        f64Derivative = pstState->stConfig.f64Kd * (f64Input - pstState->f64PreviousInput) /
                        pstState->stConfig.f64SampleTimeSec;
    }
    if (!isfinite(f64Derivative))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    f64Lpf1State stFilter = pstState->stFilter;
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus = stepLpf1F64(&stFilter, f64Derivative, &f64Derivative);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }
    pstState->stFilter = stFilter;
    pstState->f64PreviousInput = f64Input;
    *pf64Output = f64Derivative;
    return CONTROL_OK;
}

static CONTROL_STATUS validateCtrlOutputF64(const f64CtrlOutputConfig* pstConfig)
{
    if (pstConfig->u16LimitEnabled > 1 ||
        (pstConfig->u16LimitEnabled == 1 &&
         (!isfinite(pstConfig->f64OutputMin) || !isfinite(pstConfig->f64OutputMax) ||
          pstConfig->f64OutputMin > pstConfig->f64OutputMax)))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    return CONTROL_OK;
}

static CONTROL_STATUS computeCtrlValueF64(double f64P, double f64I, double f64D, double f64Gain,
                                          double f64Correction, double* pf64Output)
{
    double f64Value = f64Correction;
    if (f64Gain != 0.0)
    {
        double f64Sum = f64P + f64I + f64D;
        if (!isfinite(f64Sum))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        f64Value += f64Gain * f64Sum;
    }
    if (!isfinite(f64Value))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64Output = f64Value;
    return CONTROL_OK;
}

static CONTROL_STATUS boundCtrlValueF64(const f64CtrlOutputConfig* pstConfig, double f64Value,
                                        double* pf64Output)
{
    if (pstConfig->u16LimitEnabled == 1)
    {
        return limitF64(f64Value, pstConfig->f64OutputMin, pstConfig->f64OutputMax, pf64Output);
    }
    *pf64Output = f64Value;
    return CONTROL_OK;
}

static CONTROL_STATUS finishIntegralCtrlF64(const f64CtrlOutputConfig* pstConfig,
                                            CONTROL_INTEGRAL_POLICY ePolicy, double f64P,
                                            double f64D, double f64Gain, double f64Correction,
                                            double f64PreviousIntegral, f64ITermState* pstIntegral,
                                            double* pf64Output)
{
    double         f64Value;
    CONTROL_STATUS eStatus = computeCtrlValueF64(f64P, pstIntegral->f64Integral, f64D, f64Gain,
                                                 f64Correction, &f64Value);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (ePolicy == CONTROL_INTEGRAL_CONDITIONAL && pstConfig->u16LimitEnabled == 1 &&
        f64Gain != 0.0)
    {
        double f64OutputIncrement = f64Gain * (pstIntegral->f64Integral - f64PreviousIntegral);
        if (!isfinite(f64OutputIncrement))
        {
            return CONTROL_NUMERIC_ERROR;
        }
        if ((f64Value > pstConfig->f64OutputMax && f64OutputIncrement > 0.0) ||
            (f64Value < pstConfig->f64OutputMin && f64OutputIncrement < 0.0))
        {
            eStatus = seedITermF64(pstIntegral, f64PreviousIntegral);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
            eStatus = computeCtrlValueF64(f64P, f64PreviousIntegral, f64D, f64Gain, f64Correction,
                                          &f64Value);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
        }
    }
    return boundCtrlValueF64(pstConfig, f64Value, pf64Output);
}

CONTROL_STATUS initPCtrlF64(f64PCtrlState* pstState, const f64PCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF64(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Proportional;
    eStatus = computePTermF64(&pstConfig->stP, 0.0, &f64Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPCtrlF64(f64PCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PCtrlConfig stConfig = pstState->stConfig;
    return initPCtrlF64(pstState, &stConfig);
}

CONTROL_STATUS stepPCtrlF64(f64PCtrlState* pstState, double f64Error, double f64Gain,
                            double f64Correction, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error) || !isfinite(f64Gain) ||
        !isfinite(f64Correction))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64P;
    CONTROL_STATUS eStatus = computePTermF64(&pstState->stConfig.stP, f64Error, &f64P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Result;
    eStatus = computeCtrlValueF64(f64P, 0.0, 0.0, f64Gain, f64Correction, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = boundCtrlValueF64(&pstState->stConfig.stOutput, f64Result, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPiCtrlF64(f64PiCtrlState* pstState, const f64PiCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF64(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CLAMP &&
        pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CONDITIONAL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Proportional;
    eStatus = computePTermF64(&pstConfig->stP, 0.0, &f64Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PiCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initITermF64(&stCandidate.stI, &pstConfig->stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPiCtrlF64(f64PiCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PiCtrlConfig stConfig = pstState->stConfig;
    return initPiCtrlF64(pstState, &stConfig);
}

CONTROL_STATUS updatePiCtrlLimitsF64(f64PiCtrlState* pstState, double f64IntegralMin,
                                     double f64IntegralMax, const f64CtrlOutputConfig* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF64(pstOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Integral;
    eStatus = limitF64(pstState->stI.f64Integral, f64IntegralMin, f64IntegralMax, &f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PiCtrlState stCandidate = *pstState;
    stCandidate.stConfig.stI.f64IntegralMin = f64IntegralMin;
    stCandidate.stConfig.stI.f64IntegralMax = f64IntegralMax;
    stCandidate.stConfig.stOutput = *pstOutput;
    eStatus = initITermF64(&stCandidate.stI, &stCandidate.stConfig.stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedITermF64(&stCandidate.stI, f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS seedPiCtrlF64(f64PiCtrlState* pstState, double f64Integral)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PiCtrlState stCandidate = *pstState;
    CONTROL_STATUS eStatus;
    eStatus = seedITermF64(&stCandidate.stI, f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPiCtrlF64(f64PiCtrlState* pstState, double f64Error, double f64Gain,
                             double f64Correction, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error) || !isfinite(f64Gain) ||
        !isfinite(f64Correction))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PiCtrlState stCandidate = *pstState;
    double         f64P;
    CONTROL_STATUS eStatus = computePTermF64(&pstState->stConfig.stP, f64Error, &f64P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64I;
    eStatus = stepITermF64(&stCandidate.stI, f64Error, &f64I);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Result;
    eStatus = finishIntegralCtrlF64(
        &pstState->stConfig.stOutput, pstState->stConfig.eIntegralPolicy, f64P, 0.0, f64Gain,
        f64Correction, pstState->stI.f64Integral, &stCandidate.stI, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPdCtrlF64(f64PdCtrlState* pstState, const f64PdCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF64(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Proportional;
    eStatus = computePTermF64(&pstConfig->stP, 0.0, &f64Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PdCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initDTermF64(&stCandidate.stD, &pstConfig->stD);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPdCtrlF64(f64PdCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PdCtrlConfig stConfig = pstState->stConfig;
    return initPdCtrlF64(pstState, &stConfig);
}

CONTROL_STATUS seedPdCtrlF64(f64PdCtrlState* pstState, double f64DerivativeInput)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PdCtrlState stCandidate = *pstState;
    CONTROL_STATUS eStatus;
    eStatus = seedDTermF64(&stCandidate.stD, f64DerivativeInput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPdCtrlF64(f64PdCtrlState* pstState, double f64Error, double f64DerivativeInput,
                             double f64Gain, double f64Correction, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error) || !isfinite(f64Gain) ||
        !isfinite(f64Correction) || !isfinite(f64DerivativeInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PdCtrlState stCandidate = *pstState;
    double         f64P;
    CONTROL_STATUS eStatus = computePTermF64(&pstState->stConfig.stP, f64Error, &f64P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64D;
    eStatus = stepDTermF64(&stCandidate.stD, f64DerivativeInput, &f64D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Result;
    eStatus = computeCtrlValueF64(f64P, 0.0, f64D, f64Gain, f64Correction, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = boundCtrlValueF64(&pstState->stConfig.stOutput, f64Result, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

CONTROL_STATUS initPidCtrlF64(f64PidCtrlState* pstState, const f64PidCtrlConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    CONTROL_STATUS eStatus = validateCtrlOutputF64(&pstConfig->stOutput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CLAMP &&
        pstConfig->eIntegralPolicy != CONTROL_INTEGRAL_CONDITIONAL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64Proportional;
    eStatus = computePTermF64(&pstConfig->stP, 0.0, &f64Proportional);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    f64PidCtrlState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    eStatus = initITermF64(&stCandidate.stI, &pstConfig->stI);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initDTermF64(&stCandidate.stD, &pstConfig->stD);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetPidCtrlF64(f64PidCtrlState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PidCtrlConfig stConfig = pstState->stConfig;
    return initPidCtrlF64(pstState, &stConfig);
}

CONTROL_STATUS seedPidCtrlF64(f64PidCtrlState* pstState, double f64Integral,
                              double f64DerivativeInput)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PidCtrlState stCandidate = *pstState;
    CONTROL_STATUS  eStatus;
    eStatus = seedITermF64(&stCandidate.stI, f64Integral);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedDTermF64(&stCandidate.stD, f64DerivativeInput);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS stepPidCtrlF64(f64PidCtrlState* pstState, double f64Error, double f64DerivativeInput,
                              double f64Gain, double f64Correction, double* pf64Output)
{
    if (pstState == NULL || pf64Output == NULL || !isfinite(f64Error) || !isfinite(f64Gain) ||
        !isfinite(f64Correction) || !isfinite(f64DerivativeInput))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64PidCtrlState stCandidate = *pstState;
    double          f64P;
    CONTROL_STATUS  eStatus = computePTermF64(&pstState->stConfig.stP, f64Error, &f64P);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64I;
    eStatus = stepITermF64(&stCandidate.stI, f64Error, &f64I);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64D;
    eStatus = stepDTermF64(&stCandidate.stD, f64DerivativeInput, &f64D);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Result;
    eStatus = finishIntegralCtrlF64(
        &pstState->stConfig.stOutput, pstState->stConfig.eIntegralPolicy, f64P, f64D, f64Gain,
        f64Correction, pstState->stI.f64Integral, &stCandidate.stI, &f64Result);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    *pf64Output = f64Result;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
