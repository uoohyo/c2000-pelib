/*!
 * @file pelib_sensor.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief ADC-independent conversion with optional owned low-pass filtering.
 */

#ifndef PELIB_SENSOR_H
#define PELIB_SENSOR_H

// Standard library
#include <stdint.h>

// Library
#include "pelib_filter.h"

/*!
 * @struct f32SensorConfig
 * @brief Channel conversion and optional filtering; no hardware settings.
 */
typedef struct
{
    float    f32InputOffset;   ///< Offset in input units.
    float    f32Scale;         ///< Output/input scale; zero selects correction only.
    uint16_t u16FilterEnabled; ///< Zero bypasses filtering; one enables the LPF.
    float    f32CutoffHz;      ///< Positive LPF cutoff below Nyquist; ignored when bypassed.
    float    f32SampleTimeSec; ///< Positive sample interval; ignored when bypassed.
    float    f32Correction;    ///< Additive correction in output units, applied before filtering.
} f32SensorConfig;

/*!
 * @struct f32SensorState
 * @brief Caller-owned channel object; do not modify or execute its nested filter directly.
 */
typedef struct
{
    f32SensorConfig stConfig; ///< Owned configuration copy.
    f32Lpf1State    stFilter; ///< Owned LPF; history starts at zero.
} f32SensorState;

/*!
 * @struct f32SensorOutput
 * @brief Converted and filtered values in the same application-defined physical unit.
 */
typedef struct
{
    float f32Value;         ///< Converted value before the LPF.
    float f32FilteredValue; ///< LPF output, or the converted value when bypassed.
} f32SensorOutput;

/*!
 * @fn initSensorF32
 * @brief Validate conversion and optional LPF settings, then copy and initialize them.
 * @param[out] pstState Object storage, separate from configuration and outputs.
 * @param[in] pstConfig Finite offset, scale and correction; filter flag must be zero or one.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR. Failure preserves state.
 */
CONTROL_STATUS initSensorF32(f32SensorState* pstState, const f32SensorConfig* pstConfig);

/*!
 * @fn resetSensorF32
 * @brief Clear LPF history while retaining conversion settings and coefficients.
 * @param[in,out] pstState Successfully initialized channel object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetSensorF32(f32SensorState* pstState);

/*!
 * @fn stepSensorF32
 * @brief Compute (input-offset)*scale+correction, then optionally filter the converted value.
 * @param[in,out] pstState Initialized channel object with serialized access.
 * @param[in] f32Input Finite decoded input; acquisition and sample validity belong to the caller.
 * @param[out] pstOutput Separate output storage; both values and state are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSensorF32(f32SensorState* pstState, float f32Input, f32SensorOutput* pstOutput);

/*!
 * @fn setSensorOffsetF32
 * @brief Apply a finite raw offset without changing measurement-filter history.
 * @param[in,out] pstState Initialized measurement channel.
 * @param[in] f32InputOffset New offset in input units.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT; failure preserves state.
 */
CONTROL_STATUS setSensorOffsetF32(f32SensorState* pstState, float f32InputOffset);

/*!
 * @struct f32SensorOffsetConfig
 * @brief Explicit calibration window and bilinear low-pass settings.
 */
typedef struct
{
    float    f32InitialOffset; ///< Initial estimate in raw input units.
    uint32_t u32SampleCount;   ///< Number of successful samples; zero starts complete.
    float    f32CutoffHz;      ///< Positive cutoff below Nyquist, including for a zero count.
    float    f32SampleTimeSec; ///< Positive sample period in seconds.
} f32SensorOffsetConfig;

/*!
 * @struct f32SensorOffsetState
 * @brief Independent calibration state; measurement objects are never modified implicitly.
 */
typedef struct
{
    f32SensorOffsetConfig stConfig;     ///< Owned configuration for reset.
    f32FirstOrderState    stFilter;     ///< Calibration filter, seeded to the initial estimate.
    uint32_t              u32Remaining; ///< Successful samples remaining.
} f32SensorOffsetState;

/*!
 * @struct f32SensorOffsetOutput
 * @brief Raw offset estimate and completion status.
 */
typedef struct
{
    float    f32InputOffset; ///< Current estimate in raw input units.
    uint32_t u32Remaining;   ///< Successful samples remaining.
    uint16_t u16Complete;    ///< One when the estimate is held; otherwise zero.
} f32SensorOffsetOutput;

/*!
 * @fn initSensorOffsetF32
 * @brief Initialize the sample count and seed both filter histories to the initial estimate.
 * @param[out] pstState Caller-owned calibration object, separate from configuration.
 * @param[in] pstConfig Finite initial offset and valid first-order LPF settings.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initSensorOffsetF32(f32SensorOffsetState*        pstState,
                                   const f32SensorOffsetConfig* pstConfig);

/*!
 * @fn resetSensorOffsetF32
 * @brief Restore the initial estimate and configured sample count.
 * @param[in,out] pstState Successfully initialized calibration object.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSensorOffsetF32(f32SensorOffsetState* pstState);

/*!
 * @fn stepSensorOffsetF32
 * @brief Consume one finite sample while active; hold the estimate exactly once complete.
 * @param[in,out] pstState Initialized calibration object with serialized access.
 * @param[in] f32Input Finite sample in raw input units, also required after completion.
 * @param[out] pstOutput Separate output storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSensorOffsetF32(f32SensorOffsetState* pstState, float f32Input,
                                   f32SensorOffsetOutput* pstOutput);

/*!
 * @struct f32NtcConfig
 * @brief Beta-model parameters for a series resistor above an NTC connected to ground.
 */
typedef struct
{
    float f32SupplyVoltage;        ///< Finite positive divider supply voltage.
    float f32SeriesResistanceOhm;  ///< Finite positive series resistance in ohms.
    float f32NominalResistanceOhm; ///< Finite positive NTC resistance at the reference temperature.
    float f32ReferenceTemperatureC; ///< Finite reference temperature above absolute zero.
    float f32BetaKelvin;            ///< Finite positive beta parameter in kelvin.
} f32NtcConfig;

/*!
 * @fn computeNtcResistanceF32
 * @brief Convert voltage across the grounded NTC to its resistance.
 * @param[in] f32SupplyVoltage Finite positive divider supply voltage.
 * @param[in] f32SeriesResistanceOhm Finite positive series resistance.
 * @param[in] f32Voltage Finite voltage strictly between zero and supply.
 * @param[out] pf32ResistanceOhm Positive resistance; separate storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS computeNtcResistanceF32(float f32SupplyVoltage, float f32SeriesResistanceOhm,
                                       float f32Voltage, float* pf32ResistanceOhm);

/*!
 * @fn convertNtcF32
 * @brief Convert divider voltage to beta-model temperature without acquisition or filtering.
 * @param[in] pstConfig Finite physical divider and beta-model parameters.
 * @param[in] f32Voltage Finite voltage strictly between zero and supply.
 * @param[out] pf32TemperatureC Celsius temperature; separate storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR for invalid model results.
 */
CONTROL_STATUS convertNtcF32(const f32NtcConfig* pstConfig, float f32Voltage,
                             float* pf32TemperatureC);

/*!
 * @fn decodeAdc18
 * @brief Decode an unsigned 18-bit two's-complement payload without bit fields.
 * @param[in] u32Word Payload in bits 17..0; upper bits must be zero.
 * @param[out] pi32Code Signed code in [-131072,131071], preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS decodeAdc18(uint32_t u32Word, int32_t* pi32Code);

/*!
 * @fn decodeAdc18Serial
 * @brief Decode high then low 10-bit receive words; ignore the two trailing padding bits.
 * @param[in] u16FirstWord First received word, containing payload bits 17..8.
 * @param[in] u16SecondWord Second received word, containing payload bits 7..0 and padding.
 * @param[out] pi32Code Signed code, preserved on failure. Acquisition remains external.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL or word bits above bit 9.
 */
CONTROL_STATUS decodeAdc18Serial(uint16_t u16FirstWord, uint16_t u16SecondWord, int32_t* pi32Code);

#if PELIB_ENABLE_F64

/*!
 * @struct f64SensorConfig
 * @brief Channel conversion and optional filtering; no hardware settings.
 */
typedef struct
{
    double   f64InputOffset;   ///< Offset in input units.
    double   f64Scale;         ///< Output/input scale; zero selects correction only.
    uint16_t u16FilterEnabled; ///< Zero bypasses filtering; one enables the LPF.
    double   f64CutoffHz;      ///< Positive LPF cutoff below Nyquist; ignored when bypassed.
    double   f64SampleTimeSec; ///< Positive sample interval; ignored when bypassed.
    double   f64Correction;    ///< Additive correction in output units, applied before filtering.
} f64SensorConfig;

/*!
 * @struct f64SensorState
 * @brief Caller-owned channel object; do not modify or execute its nested filter directly.
 */
typedef struct
{
    f64SensorConfig stConfig; ///< Owned configuration copy.
    f64Lpf1State    stFilter; ///< Owned LPF; history starts at zero.
} f64SensorState;

/*!
 * @struct f64SensorOutput
 * @brief Converted and filtered values in the same application-defined physical unit.
 */
typedef struct
{
    double f64Value;         ///< Converted value before the LPF.
    double f64FilteredValue; ///< LPF output, or the converted value when bypassed.
} f64SensorOutput;

/*!
 * @fn initSensorF64
 * @brief Validate conversion and optional LPF settings, then copy and initialize them.
 * @param[out] pstState Object storage, separate from configuration and outputs.
 * @param[in] pstConfig Finite offset, scale and correction; filter flag must be zero or one.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR. Failure preserves state.
 */
CONTROL_STATUS initSensorF64(f64SensorState* pstState, const f64SensorConfig* pstConfig);

/*!
 * @fn resetSensorF64
 * @brief Clear LPF history while retaining conversion settings and coefficients.
 * @param[in,out] pstState Successfully initialized channel object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetSensorF64(f64SensorState* pstState);

/*!
 * @fn stepSensorF64
 * @brief Compute (input-offset)*scale+correction, then optionally filter the converted value.
 * @param[in,out] pstState Initialized channel object with serialized access.
 * @param[in] f64Input Finite decoded input; acquisition and sample validity belong to the caller.
 * @param[out] pstOutput Separate output storage; both values and state are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSensorF64(f64SensorState* pstState, double f64Input, f64SensorOutput* pstOutput);

/*!
 * @fn setSensorOffsetF64
 * @brief Apply a finite raw offset without changing measurement-filter history.
 * @param[in,out] pstState Initialized measurement channel.
 * @param[in] f64InputOffset New offset in input units.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT; failure preserves state.
 */
CONTROL_STATUS setSensorOffsetF64(f64SensorState* pstState, double f64InputOffset);

/*!
 * @struct f64SensorOffsetConfig
 * @brief Explicit calibration window and bilinear low-pass settings.
 */
typedef struct
{
    double   f64InitialOffset; ///< Initial estimate in raw input units.
    uint32_t u32SampleCount;   ///< Number of successful samples; zero starts complete.
    double   f64CutoffHz;      ///< Positive cutoff below Nyquist, including for a zero count.
    double   f64SampleTimeSec; ///< Positive sample period in seconds.
} f64SensorOffsetConfig;

/*!
 * @struct f64SensorOffsetState
 * @brief Independent calibration state; measurement objects are never modified implicitly.
 */
typedef struct
{
    f64SensorOffsetConfig stConfig;     ///< Owned configuration for reset.
    f64FirstOrderState    stFilter;     ///< Calibration filter, seeded to the initial estimate.
    uint32_t              u32Remaining; ///< Successful samples remaining.
} f64SensorOffsetState;

/*!
 * @struct f64SensorOffsetOutput
 * @brief Raw offset estimate and completion status.
 */
typedef struct
{
    double   f64InputOffset; ///< Current estimate in raw input units.
    uint32_t u32Remaining;   ///< Successful samples remaining.
    uint16_t u16Complete;    ///< One when the estimate is held; otherwise zero.
} f64SensorOffsetOutput;

/*!
 * @fn initSensorOffsetF64
 * @brief Initialize the sample count and seed both filter histories to the initial estimate.
 * @param[out] pstState Caller-owned calibration object, separate from configuration.
 * @param[in] pstConfig Finite initial offset and valid first-order LPF settings.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initSensorOffsetF64(f64SensorOffsetState*        pstState,
                                   const f64SensorOffsetConfig* pstConfig);

/*!
 * @fn resetSensorOffsetF64
 * @brief Restore the initial estimate and configured sample count.
 * @param[in,out] pstState Successfully initialized calibration object.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSensorOffsetF64(f64SensorOffsetState* pstState);

/*!
 * @fn stepSensorOffsetF64
 * @brief Consume one finite sample while active; hold the estimate exactly once complete.
 * @param[in,out] pstState Initialized calibration object with serialized access.
 * @param[in] f64Input Finite sample in raw input units, also required after completion.
 * @param[out] pstOutput Separate output storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSensorOffsetF64(f64SensorOffsetState* pstState, double f64Input,
                                   f64SensorOffsetOutput* pstOutput);

/*!
 * @struct f64NtcConfig
 * @brief Beta-model parameters for a series resistor above an NTC connected to ground.
 */
typedef struct
{
    double f64SupplyVoltage;       ///< Finite positive divider supply voltage.
    double f64SeriesResistanceOhm; ///< Finite positive series resistance in ohms.
    double
        f64NominalResistanceOhm; ///< Finite positive NTC resistance at the reference temperature.
    double f64ReferenceTemperatureC; ///< Finite reference temperature above absolute zero.
    double f64BetaKelvin;            ///< Finite positive beta parameter in kelvin.
} f64NtcConfig;

/*!
 * @fn computeNtcResistanceF64
 * @brief Convert voltage across the grounded NTC to its resistance.
 * @param[in] f64SupplyVoltage Finite positive divider supply voltage.
 * @param[in] f64SeriesResistanceOhm Finite positive series resistance.
 * @param[in] f64Voltage Finite voltage strictly between zero and supply.
 * @param[out] pf64ResistanceOhm Positive resistance; separate storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS computeNtcResistanceF64(double f64SupplyVoltage, double f64SeriesResistanceOhm,
                                       double f64Voltage, double* pf64ResistanceOhm);

/*!
 * @fn convertNtcF64
 * @brief Convert divider voltage to beta-model temperature without acquisition or filtering.
 * @param[in] pstConfig Finite physical divider and beta-model parameters.
 * @param[in] f64Voltage Finite voltage strictly between zero and supply.
 * @param[out] pf64TemperatureC Celsius temperature; separate storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR for invalid model results.
 */
CONTROL_STATUS convertNtcF64(const f64NtcConfig* pstConfig, double f64Voltage,
                             double* pf64TemperatureC);

#endif // PELIB_ENABLE_F64

#endif // PELIB_SENSOR_H
