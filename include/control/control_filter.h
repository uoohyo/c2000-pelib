/*!
 * @file control_filter.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Filter entry point with independent LPF, biquad, SOGI, and FLL APIs.
 */

#ifndef CONTROL_FILTER_H
#define CONTROL_FILTER_H

// Library
#include "control_status.h"
#include "control_sogi.h"
#include "control_fll.h"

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

/*!
 * @struct f32BiquadState
 * @brief Normalized direct-form-I coefficients and owned sample histories.
 */
typedef struct
{
    float f32B0;      ///< Current-input numerator coefficient.
    float f32B1;      ///< Previous-input numerator coefficient.
    float f32B2;      ///< Second-previous-input numerator coefficient.
    float f32A1;      ///< First denominator coefficient, subtracted in the recurrence.
    float f32A2;      ///< Second denominator coefficient, subtracted in the recurrence.
    float f32Input1;  ///< Previous input.
    float f32Input2;  ///< Second-previous input.
    float f32Output1; ///< Previous output.
    float f32Output2; ///< Second-previous output.
} f32BiquadState;

/*!
 * @fn initLowpassBiquadF32
 * @brief Design a low-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f32FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f32Q Finite positive quality factor.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initLowpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                    float f32SampleTimeSec);

/*!
 * @fn initHighpassBiquadF32
 * @brief Design a high-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f32FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f32Q Finite positive quality factor.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initHighpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                     float f32SampleTimeSec);

/*!
 * @fn initBandpassBiquadF32
 * @brief Design a unity-center-gain band-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f32FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f32Q Finite positive quality factor.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initBandpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                     float f32SampleTimeSec);

/*!
 * @fn initNotchBiquadF32
 * @brief Design a notch biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f32FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f32Q Finite positive quality factor.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initNotchBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                  float f32SampleTimeSec);

/*!
 * @fn resetBiquadF32
 * @brief Clear all input/output histories while retaining coefficients.
 * @param[in,out] pstState Successfully initialized filter.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetBiquadF32(f32BiquadState* pstState);

/*!
 * @fn stepBiquadF32
 * @brief Apply y=b0*x+b1*x1+b2*x2-a1*y1-a2*y2 with transactional history updates.
 * @param[in,out] pstState Initialized filter; no direct modification or concurrent access.
 * @param[in] f32Input Finite input in the same units as the output.
 * @param[out] pf32Output Separate output storage; preserved with state on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepBiquadF32(f32BiquadState* pstState, float f32Input, float* pf32Output);

#endif // CONTROL_FILTER_H
