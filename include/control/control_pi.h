/*!
 * @file control_pi.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Pi object configuration and lifecycle.
 */

#ifndef CONTROL_PI_H
#define CONTROL_PI_H

// Library
#include "control_status.h"

/*!
 * @struct f32PiConfig
 * @brief Pi config; fields are managed by the public API after init.
 */
typedef struct
{
    float f32Kp;            ///< Nonnegative proportional gain.
    float f32Ki;            ///< Nonnegative integral gain per second.
    float f32SampleTimeSec; ///< Positive sample period in seconds.
    float f32OutputMin;     ///< Finite lower output bound, at most zero.
    float f32OutputMax;     ///< Finite upper output bound, at least zero.
} f32PiConfig;

/*!
 * @struct f32PiState
 * @brief Pi state; fields are managed by the public API after init.
 */
typedef struct
{
    f32PiConfig stConfig;    ///< Owned configuration copy.
    float       f32Integral; ///< Integral state; initially zero.
} f32PiState;

/*!
 * @fn initPiF32
 * @brief Validate and copy configuration, then clear state. Failure preserves the object.
 * @param[out] pstState Caller-owned object; must not overlap configuration or outputs.
 * @param[in] pstConfig Finite configuration, copied during this call.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initPiF32(f32PiState* pstState, const f32PiConfig* pstConfig);

/*!
 * @fn resetPiF32
 * @brief Clear accumulated state to zero while retaining configuration.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetPiF32(f32PiState* pstState);

/*!
 * @fn stepPiF32
 * @brief Process one sample. Failure preserves the complete object and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct field changes.
 * @param[in] f32Error Finite error value in application-defined units.
 * @param[out] pf32Output Output, separate from state storage; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR on overflow.
 */
CONTROL_STATUS stepPiF32(f32PiState* pstState, float f32Error, float* pf32Output);

#endif // CONTROL_PI_H
