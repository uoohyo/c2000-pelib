/*!
 * @file control_filter.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Common first-order low-pass filtering.
 */

#ifndef CONTROL_FILTER_H
#define CONTROL_FILTER_H

// Library
#include "control_status.h"

/*!
 * @struct f32Lpf1State
 * @brief Caller-owned filter state; configure and modify only through the API.
 */
typedef struct
{
    float f32Alpha;  ///< Positive step coefficient, less than one.
    float f32Output; ///< Previous output; initially zero.
} f32Lpf1State;

/*!
 * @fn initLpf1F32
 * @brief Design alpha = -expm1(-2*pi*fc*Ts) and clear history on success.
 * @param[out] pstState Object to initialize; preserved on failure.
 * @param[in] f32CutoffHz Finite positive cutoff below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unrepresentable
 * coefficients.
 */
CONTROL_STATUS initLpf1F32(f32Lpf1State* pstState, float f32CutoffHz, float f32SampleTimeSec);

/*!
 * @fn resetLpf1F32
 * @brief Retain the coefficient and reset output history to zero.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetLpf1F32(f32Lpf1State* pstState);

/*!
 * @fn stepLpf1F32
 * @brief Filter one sample; failure preserves state and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct modification.
 * @param[in] f32Input Finite input in application-defined units.
 * @param[out] pf32Output Filtered value; must not overlap the state.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepLpf1F32(f32Lpf1State* pstState, float f32Input, float* pf32Output);

#endif // CONTROL_FILTER_H
