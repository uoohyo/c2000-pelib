/*!
 * @file pelib_pid.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief PI integration with conditional anti-windup and atomic updates.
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

#if PELIB_ENABLE_F64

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

#endif // PELIB_ENABLE_F64
