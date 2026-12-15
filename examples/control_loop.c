/*!
 * @file control_loop.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Synthetic 12-bit ADC voltage conversion, filtering, PI, and duty limiting.
 */

// Standard library
#include <math.h>
#include <stddef.h>

// Library
#include "control/control_limit.h"
#include "control/control_pi.h"
#include "control/control_sensor.h"

// Example
#include "control_loop.h"

CONTROL_STATUS runControlLoopF32(float* pf32FinalDuty)
{
    if (pf32FinalDuty == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    // ADC codes map to 0..3.3 V; the host supplies one sample per simulated millisecond.
    f32SensorConfig stSensorConfig = {0.0F, 3.3F / 4095.0F, 1, 20.0F, 0.001F};
    f32PiConfig     stPiConfig = {0.2F, 1.0F, 0.001F, 0.0F, 0.95F};
    f32SensorState  stSensor;
    f32PiState      stPi;
    CONTROL_STATUS  eStatus = initSensorF32(&stSensor, &stSensorConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    eStatus = initPiF32(&stPi, &stPiConfig);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    float f32Duty = 0.0F;
    for (int iSample = 0; iSample < 1000; ++iSample)
    {
        if (iSample == 500)
        {
            eStatus = resetSensorF32(&stSensor);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
            eStatus = resetPiF32(&stPi);
            if (eStatus != CONTROL_OK)
            {
                return eStatus;
            }
        }
        float           f32AdcCode = (float)(2048 + iSample % 500);
        f32SensorOutput stVoltage;
        eStatus = stepSensorF32(&stSensor, f32AdcCode, &stVoltage);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        float f32Command;
        eStatus = stepPiF32(&stPi, 2.5F - stVoltage.f32FilteredValue, &f32Command);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        eStatus = limitF32(f32Command, 0.0F, 0.95F, &f32Duty);
        if (eStatus != CONTROL_OK)
        {
            return eStatus;
        }
        if (!isfinite(f32Duty) || f32Duty < 0.0F || f32Duty > 0.95F)
        {
            return CONTROL_NUMERIC_ERROR;
        }
    }
    *pf32FinalDuty = f32Duty;
    return CONTROL_OK;
}
