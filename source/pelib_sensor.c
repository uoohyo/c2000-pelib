/*!
 * @file pelib_sensor.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Compose channel conversion and a shared low-pass filter.
 */

// Standard library
#include <float.h>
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

static CONTROL_STATUS computeDividerResistance(double f64Supply, double f64Series,
                                               double f64Voltage, double* pf64Resistance)
{
    if (!isfinite(f64Supply) || !isfinite(f64Series) || !isfinite(f64Voltage) || f64Supply <= 0.0 ||
        f64Series <= 0.0 || f64Voltage <= 0.0 || f64Voltage >= f64Supply)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    // Scale the product and quotient so representable resistance does not require an overflowing
    // product.
    int    iSeriesExponent;
    int    iVoltageExponent;
    int    iDropExponent;
    double f64SeriesMantissa = frexp(f64Series, &iSeriesExponent);
    double f64VoltageMantissa = frexp(f64Voltage, &iVoltageExponent);
    double f64DropMantissa = frexp(f64Supply - f64Voltage, &iDropExponent);
    double f64Resistance = ldexp(f64SeriesMantissa * f64VoltageMantissa / f64DropMantissa,
                                 iSeriesExponent + iVoltageExponent - iDropExponent);
    if (!isfinite(f64Resistance) || f64Resistance <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64Resistance = f64Resistance;
    return CONTROL_OK;
}

static CONTROL_STATUS computeBetaTemperature(double f64Resistance, double f64NominalResistance,
                                             double f64ReferenceTemperatureC, double f64BetaKelvin,
                                             double* pf64TemperatureC)
{
    if (!isfinite(f64NominalResistance) || !isfinite(f64ReferenceTemperatureC) ||
        !isfinite(f64BetaKelvin) || f64NominalResistance <= 0.0 ||
        f64ReferenceTemperatureC <= -273.15 || f64BetaKelvin <= 0.0)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double f64InverseTemperature = 1.0 / (f64ReferenceTemperatureC + 273.15) +
                                   (log(f64Resistance) - log(f64NominalResistance)) / f64BetaKelvin;
    if (!isfinite(f64InverseTemperature) || f64InverseTemperature <= 0.0)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    double f64Temperature = 1.0 / f64InverseTemperature - 273.15;
    if (!isfinite(f64Temperature))
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf64TemperatureC = f64Temperature;
    return CONTROL_OK;
}

CONTROL_STATUS computeNtcResistanceF32(float f32SupplyVoltage, float f32SeriesResistanceOhm,
                                       float f32Voltage, float* pf32ResistanceOhm)
{
    if (pf32ResistanceOhm == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Resistance;
    CONTROL_STATUS eStatus = computeDividerResistance(f32SupplyVoltage, f32SeriesResistanceOhm,
                                                      f32Voltage, &f64Resistance);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (f64Resistance > FLT_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    float f32Result = (float)f64Resistance;
    if (!isfinite(f32Result) || f32Result <= 0.0F)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32ResistanceOhm = f32Result;
    return CONTROL_OK;
}

CONTROL_STATUS convertNtcF32(const f32NtcConfig* pstConfig, float f32Voltage,
                             float* pf32TemperatureC)
{
    if (pstConfig == NULL || pf32TemperatureC == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Resistance;
    CONTROL_STATUS eStatus = computeDividerResistance(
        pstConfig->f32SupplyVoltage, pstConfig->f32SeriesResistanceOhm, f32Voltage, &f64Resistance);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    double f64Temperature;
    eStatus = computeBetaTemperature(f64Resistance, pstConfig->f32NominalResistanceOhm,
                                     pstConfig->f32ReferenceTemperatureC, pstConfig->f32BetaKelvin,
                                     &f64Temperature);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    if (fabs(f64Temperature) > FLT_MAX)
    {
        return CONTROL_NUMERIC_ERROR;
    }
    *pf32TemperatureC = (float)f64Temperature;
    return CONTROL_OK;
}

CONTROL_STATUS decodeAdc18(uint32_t u32Word, int32_t* pi32Code)
{
    if (pi32Code == NULL || u32Word > 262143U)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    *pi32Code = u32Word < 131072U ? (int32_t)u32Word : (int32_t)u32Word - 262144;
    return CONTROL_OK;
}

CONTROL_STATUS decodeAdc18Serial(uint16_t u16FirstWord, uint16_t u16SecondWord, int32_t* pi32Code)
{
    if (u16FirstWord > 1023U || u16SecondWord > 1023U)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    uint32_t u32Word = ((uint32_t)u16FirstWord << 10) | u16SecondWord;
    return decodeAdc18(u32Word >> 2, pi32Code);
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

CONTROL_STATUS computeNtcResistanceF64(double f64SupplyVoltage, double f64SeriesResistanceOhm,
                                       double f64Voltage, double* pf64ResistanceOhm)
{
    if (pf64ResistanceOhm == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    return computeDividerResistance(f64SupplyVoltage, f64SeriesResistanceOhm, f64Voltage,
                                    pf64ResistanceOhm);
}

CONTROL_STATUS convertNtcF64(const f64NtcConfig* pstConfig, double f64Voltage,
                             double* pf64TemperatureC)
{
    if (pstConfig == NULL || pf64TemperatureC == NULL)
    {
        return CONTROL_INVALID_ARGUMENT;
    }
    double         f64Resistance;
    CONTROL_STATUS eStatus = computeDividerResistance(
        pstConfig->f64SupplyVoltage, pstConfig->f64SeriesResistanceOhm, f64Voltage, &f64Resistance);
    if (eStatus != CONTROL_OK)
    {
        return eStatus;
    }
    return computeBetaTemperature(f64Resistance, pstConfig->f64NominalResistanceOhm,
                                  pstConfig->f64ReferenceTemperatureC, pstConfig->f64BetaKelvin,
                                  pf64TemperatureC);
}

#endif // PELIB_ENABLE_F64
