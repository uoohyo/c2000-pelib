/*!
 * @file control_sensor.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief ADC-independent conversion with optional owned low-pass filtering.
 */

#ifndef CONTROL_SENSOR_H
#define CONTROL_SENSOR_H

// Standard library
#include <stdint.h>

// Library
#include "control_filter.h"

/*!
 * @struct f32SensorConfig
 * @brief Channel conversion and optional filtering; no hardware settings.
 */
typedef struct
{
    float    f32InputOffset; ///< Offset in input units.
    float    f32Scale; ///< Nonzero scale in output units/input unit; negative reverses polarity.
    uint16_t u16FilterEnabled; ///< Zero bypasses filtering; one enables the LPF.
    float    f32CutoffHz;      ///< Positive LPF cutoff below Nyquist; ignored when bypassed.
    float    f32SampleTimeSec; ///< Positive sample interval; ignored when bypassed.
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
 * @param[in] pstConfig Finite offset and nonzero scale; filter flag must be zero or one.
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
 * @brief Compute (input-offset)*scale, then optionally filter the converted value.
 * @param[in,out] pstState Initialized channel object with serialized access.
 * @param[in] f32Input Finite decoded input; acquisition and sample validity belong to the caller.
 * @param[out] pstOutput Separate output storage; both values and state are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSensorF32(f32SensorState* pstState, float f32Input, f32SensorOutput* pstOutput);

#endif // CONTROL_SENSOR_H
