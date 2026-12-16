/*!
 * @file pelib_ramp.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Ramp object configuration and lifecycle.
 */

#ifndef PELIB_RAMP_H
#define PELIB_RAMP_H

// Library
#include "pelib_status.h"

/*!
 * @struct f32RampConfig
 * @brief Ramp config; fields are managed by the public API after init.
 */
typedef struct
{
    float f32RiseRatePerSec; ///< Nonnegative rise rate in output units/s.
    float f32FallRatePerSec; ///< Nonnegative fall rate in output units/s.
    float f32SampleTimeSec;  ///< Positive sample period in seconds.
} f32RampConfig;

/*!
 * @struct f32RampState
 * @brief Ramp state; fields are managed by the public API after init.
 */
typedef struct
{
    f32RampConfig stConfig;  ///< Owned configuration copy.
    float         f32Output; ///< Previous output; initially zero.
} f32RampState;

/*!
 * @fn initRampF32
 * @brief Validate and copy configuration, then clear state. Failure preserves the object.
 * @param[out] pstState Caller-owned object; must not overlap configuration or outputs.
 * @param[in] pstConfig Finite configuration, copied during this call.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initRampF32(f32RampState* pstState, const f32RampConfig* pstConfig);

/*!
 * @fn resetRampF32
 * @brief Clear accumulated state to zero while retaining configuration.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetRampF32(f32RampState* pstState);

/*!
 * @fn stepRampF32
 * @brief Process one sample. Failure preserves the complete object and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct field changes.
 * @param[in] f32Target Finite target value in application-defined units.
 * @param[out] pf32Output Output, separate from state storage; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR on overflow.
 * @details
 * @image html ramp.svg "stepRampF32"
 */
CONTROL_STATUS stepRampF32(f32RampState* pstState, float f32Target, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @struct f64RampConfig
 * @brief Ramp config; fields are managed by the public API after init.
 */
typedef struct
{
    double f64RiseRatePerSec; ///< Nonnegative rise rate in output units/s.
    double f64FallRatePerSec; ///< Nonnegative fall rate in output units/s.
    double f64SampleTimeSec;  ///< Positive sample period in seconds.
} f64RampConfig;

/*!
 * @struct f64RampState
 * @brief Ramp state; fields are managed by the public API after init.
 */
typedef struct
{
    f64RampConfig stConfig;  ///< Owned configuration copy.
    double        f64Output; ///< Previous output; initially zero.
} f64RampState;

/*!
 * @fn initRampF64
 * @brief Validate and copy configuration, then clear state. Failure preserves the object.
 * @param[out] pstState Caller-owned object; must not overlap configuration or outputs.
 * @param[in] pstConfig Finite configuration, copied during this call.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initRampF64(f64RampState* pstState, const f64RampConfig* pstConfig);

/*!
 * @fn resetRampF64
 * @brief Clear accumulated state to zero while retaining configuration.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetRampF64(f64RampState* pstState);

/*!
 * @fn stepRampF64
 * @brief Process one sample. Failure preserves the complete object and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct field changes.
 * @param[in] f64Target Finite target value in application-defined units.
 * @param[out] pf64Output Output, separate from state storage; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR on overflow.
 * @details
 * @image html ramp.svg "stepRampF64"
 */
CONTROL_STATUS stepRampF64(f64RampState* pstState, double f64Target, double* pf64Output);

#endif // PELIB_ENABLE_F64

#endif // PELIB_RAMP_H
