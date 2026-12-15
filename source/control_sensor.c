/*!
 * @file control_sensor.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Compose channel conversion and a shared low-pass filter.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_sensor.h"

CONTROL_STATUS initSensorF32(f32SensorState* pstState, const f32SensorConfig* pstConfig)
{
    if (pstState == NULL || pstConfig == NULL || !isfinite(pstConfig->f32InputOffset) ||
        !isfinite(pstConfig->f32Scale) || pstConfig->f32Scale == 0.0F ||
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

    float f32Value = (f32Input - pstState->stConfig.f32InputOffset) * pstState->stConfig.f32Scale;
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
