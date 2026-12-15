/*!
 * @file control_sogi.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Prewarped second-order generalized integrator with two synchronous outputs.
 */

#ifndef CONTROL_SOGI_H
#define CONTROL_SOGI_H

// Library
#include "control_status.h"

/*!
 * @struct f32SogiConfig
 * @brief Fixed SOGI frequency, damping gain, and sample period.
 */
typedef struct
{
    float f32FrequencyHz;   ///< Positive center frequency below Nyquist.
    float f32GainK;         ///< Positive dimensionless damping gain.
    float f32SampleTimeSec; ///< Positive sample period in seconds.
} f32SogiConfig;

/*!
 * @struct f32SogiState
 * @brief Owned configuration, shared input history, and separate output histories.
 */
typedef struct
{
    f32SogiConfig stConfig;       ///< Configuration copy; do not modify directly.
    float         f32B0;          ///< In-phase numerator: b0, zero, -b0.
    float         f32Q0;          ///< Quadrature numerator: q0, 2*q0, q0.
    float         f32A1;          ///< First normalized denominator coefficient.
    float         f32A2;          ///< Second normalized denominator coefficient.
    float         f32Input1;      ///< Previous input.
    float         f32Input2;      ///< Second-previous input.
    float         f32InPhase1;    ///< Previous in-phase output.
    float         f32InPhase2;    ///< Second-previous in-phase output.
    float         f32Quadrature1; ///< Previous quadrature output.
    float         f32Quadrature2; ///< Second-previous quadrature output.
} f32SogiState;

/*!
 * @struct f32SogiOutput
 * @brief Signal pair in input units; quadrature lags in-phase by 90 degrees at center.
 */
typedef struct
{
    float f32InPhase;    ///< Band-pass output; zero steady-state DC gain.
    float f32Quadrature; ///< Quadrature output; steady-state DC gain is k.
} f32SogiOutput;

/*!
 * @fn initSogiF32
 * @brief Copy configuration, design stable rounded coefficients, and clear histories.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Finite positive frequency, gain, and sample period; frequency below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR. Failure preserves state.
 */
CONTROL_STATUS initSogiF32(f32SogiState* pstState, const f32SogiConfig* pstConfig);

/*!
 * @fn resetSogiF32
 * @brief Clear input and both output histories while preserving configuration and coefficients.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetSogiF32(f32SogiState* pstState);

/*!
 * @fn stepSogiF32
 * @brief Calculate and commit both outputs together; failures preserve state and output.
 * @param[in,out] pstState Initialized object with serialized access and no direct field
 * modification.
 * @param[in] f32Input Finite input sample.
 * @param[out] pstOutput Signal pair, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSogiF32(f32SogiState* pstState, float f32Input, f32SogiOutput* pstOutput);

/*!
 * @fn updateSogiFrequencyF32
 * @brief Update center frequency and coefficients without clearing sample histories.
 * @param[in,out] pstState Initialized state with serialized access; all histories remain unchanged.
 * @param[in] f32FrequencyHz Finite positive center frequency below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS updateSogiFrequencyF32(f32SogiState* pstState, float f32FrequencyHz);

#endif // CONTROL_SOGI_H
