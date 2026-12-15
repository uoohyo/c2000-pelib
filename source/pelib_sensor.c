/*!
 * @file pelib_sensor.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Compose channel conversion and a shared low-pass filter.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "pelib/pelib_sensor.h"

CONTROL_STATUS initSensorF32(f32SensorState* pstState, const f32SensorConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32InputOffset) ||
        !isfinite(pstConfig->f32Scale) || !isfinite(pstConfig->f32Correction) ||
        pstConfig->u16FilterEnabled > 1)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    f32SensorState stCandidate = {0};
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

CONTROL_STATUS resetSensorF32(f32SensorState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        return resetLpf1F32(&pstState->stFilter);
    }
    return CONTROL_OK;
}

CONTROL_STATUS stepSensorF32(f32SensorState* pstState, float f32Input, f32SensorOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    float f32Value = pstState->stConfig.f32Correction;
    if (pstState->stConfig.f32Scale != 0.0F)
    {
        f32Value += (f32Input - pstState->stConfig.f32InputOffset) * pstState->stConfig.f32Scale;
    }
    if (!isfinite(f32Value))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    f32Lpf1State stFilter = pstState->stFilter;
    float        f32Filtered = f32Value;
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus = stepLpf1F32(&stFilter, f32Value, &f32Filtered);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }

    f32SensorOutput stResult = {f32Value, f32Filtered};
    pstState->stFilter = stFilter;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS setSensorOffsetF32(f32SensorState* pstState, float f32InputOffset)
{
    if (pstState == NULL || !isfinite(f32InputOffset))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->stConfig.f32InputOffset = f32InputOffset;
    return CONTROL_OK;
}

CONTROL_STATUS initSensorOffsetF32(f32SensorOffsetState*        pstState,
                                   const f32SensorOffsetConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32InitialOffset))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SensorOffsetState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    stCandidate.u32Remaining = pstConfig->u32SampleCount;
    CONTROL_STATUS eStatus = initLowpassFirstOrderF32(&stCandidate.stFilter, pstConfig->f32CutoffHz,
                                                      pstConfig->f32SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedFirstOrderF32(&stCandidate.stFilter, pstConfig->f32InitialOffset,
                                pstConfig->f32InitialOffset);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSensorOffsetF32(f32SensorOffsetState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SensorOffsetConfig stConfig = pstState->stConfig;
    return initSensorOffsetF32(pstState, &stConfig);
}

CONTROL_STATUS stepSensorOffsetF32(f32SensorOffsetState* pstState, float f32Input,
                                   f32SensorOffsetOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f32Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f32SensorOffsetState stCandidate = *pstState;
    float                f32Offset = stCandidate.stFilter.f32Output1;
    if (stCandidate.u32Remaining > 0)
    {
        CONTROL_STATUS eStatus = stepFirstOrderF32(&stCandidate.stFilter, f32Input, &f32Offset);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        --stCandidate.u32Remaining;
    }
    f32SensorOffsetOutput stResult = {f32Offset, stCandidate.u32Remaining,
                                      stCandidate.u32Remaining == 0 ? 1 : 0};
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#if PELIB_ENABLE_F64

CONTROL_STATUS initSensorF64(f64SensorState* pstState, const f64SensorConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64InputOffset) ||
        !isfinite(pstConfig->f64Scale) || !isfinite(pstConfig->f64Correction) ||
        pstConfig->u16FilterEnabled > 1)
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    f64SensorState stCandidate = {0};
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

CONTROL_STATUS resetSensorF64(f64SensorState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        return resetLpf1F64(&pstState->stFilter);
    }
    return CONTROL_OK;
}

CONTROL_STATUS stepSensorF64(f64SensorState* pstState, double f64Input, f64SensorOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }

    double f64Value = pstState->stConfig.f64Correction;
    if (pstState->stConfig.f64Scale != 0.0)
    {
        f64Value += (f64Input - pstState->stConfig.f64InputOffset) * pstState->stConfig.f64Scale;
    }
    if (!isfinite(f64Value))
    {
        return CONTROL_NUMERIC_ERROR;
    }

    f64Lpf1State stFilter = pstState->stFilter;
    double       f64Filtered = f64Value;
    if (pstState->stConfig.u16FilterEnabled == 1)
    {
        CONTROL_STATUS eStatus = stepLpf1F64(&stFilter, f64Value, &f64Filtered);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
    }

    f64SensorOutput stResult = {f64Value, f64Filtered};
    pstState->stFilter = stFilter;
    *pstOutput = stResult;
    return CONTROL_OK;
}

CONTROL_STATUS setSensorOffsetF64(f64SensorState* pstState, double f64InputOffset)
{
    if (pstState == NULL || !isfinite(f64InputOffset))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    pstState->stConfig.f64InputOffset = f64InputOffset;
    return CONTROL_OK;
}

CONTROL_STATUS initSensorOffsetF64(f64SensorOffsetState*        pstState,
                                   const f64SensorOffsetConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f64InitialOffset))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SensorOffsetState stCandidate = {0};
    stCandidate.stConfig = *pstConfig;
    stCandidate.u32Remaining = pstConfig->u32SampleCount;
    CONTROL_STATUS eStatus = initLowpassFirstOrderF64(&stCandidate.stFilter, pstConfig->f64CutoffHz,
                                                      pstConfig->f64SampleTimeSec);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = seedFirstOrderF64(&stCandidate.stFilter, pstConfig->f64InitialOffset,
                                pstConfig->f64InitialOffset);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    *pstState = stCandidate;
    return CONTROL_OK;
}

CONTROL_STATUS resetSensorOffsetF64(f64SensorOffsetState* pstState)
{
    if (pstState == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SensorOffsetConfig stConfig = pstState->stConfig;
    return initSensorOffsetF64(pstState, &stConfig);
}

CONTROL_STATUS stepSensorOffsetF64(f64SensorOffsetState* pstState, double f64Input,
                                   f64SensorOffsetOutput* pstOutput)
{
    if (pstState == NULL || pstOutput == NULL || !isfinite(f64Input))
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    f64SensorOffsetState stCandidate = *pstState;
    double               f64Offset = stCandidate.stFilter.f64Output1;
    if (stCandidate.u32Remaining > 0)
    {
        CONTROL_STATUS eStatus = stepFirstOrderF64(&stCandidate.stFilter, f64Input, &f64Offset);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        --stCandidate.u32Remaining;
    }
    f64SensorOffsetOutput stResult = {f64Offset, stCandidate.u32Remaining,
                                      stCandidate.u32Remaining == 0 ? 1 : 0};
    *pstState = stCandidate;
    *pstOutput = stResult;
    return CONTROL_OK;
}

#endif // PELIB_ENABLE_F64
