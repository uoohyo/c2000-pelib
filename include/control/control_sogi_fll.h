/*!
 * @file control_sogi_fll.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Optional composition of independent SOGI and FLL objects.
 */

#ifndef CONTROL_SOGI_FLL_H
#define CONTROL_SOGI_FLL_H

// Standard library
#include <stdint.h>

// Library
#include "control_sogi.h"
#include "control_fll.h"

/*! @struct f32SogiFllConfig
 * @brief Frequency range and non-normalized adaptation settings; all values finite.
 */
typedef struct
{
    float f32InitialFrequencyHz; ///< Initial frequency within the inclusive limits.
    float f32MinFrequencyHz;     ///< Positive minimum frequency.
    float f32MaxFrequencyHz;     ///< Maximum frequency below Nyquist.
    float f32GainK;              ///< Positive SOGI damping gain.
    float f32Gamma;              ///< Positive adaptation gain in rad/s^2/pu^2.
    float f32SampleTimeSec;      ///< Positive sample period in seconds.
    float f32MinAmplitudePu;     ///< Positive filtered amplitude threshold for adaptation.
} f32SogiFllConfig;

/*! @struct f32SogiFllState
 * @brief Owned configuration, SOGI histories, and clamped angular frequency.
 */
typedef struct
{
    f32SogiFllConfig stConfig; ///< Configuration copy; do not modify directly.
    f32SogiState     stSogi;   ///< Signal filter with coefficients for the next sample.
    f32FllState      stFll;    ///< Owned instance of the independent frequency integrator.
} f32SogiFllState;

/*! @struct f32SogiFllOutput
 * @brief Current signal pair and frequency selected for the next sample.
 */
typedef struct
{
    f32SogiOutput stSignal;                ///< Current in-phase and quadrature signals in pu.
    float         f32EstimatedFrequencyHz; ///< Limited estimate; not a lock indication.
    uint16_t      u16AdaptationEnabled; ///< One if adaptation ran, zero if amplitude was too low.
} f32SogiFllOutput;

/*!
 * @fn initSogiFllF32
 * @brief Copy settings, initialize frequency, and clear all signal histories.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Positive settings with min <= initial <= max < Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initSogiFllF32(f32SogiFllState* pstState, const f32SogiFllConfig* pstConfig);

/*!
 * @fn resetSogiFllF32
 * @brief Clear histories and restore the configured initial frequency.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS resetSogiFllF32(f32SogiFllState* pstState);

/*!
 * @fn stepSogiFllF32
 * @brief Process a pu sample and adapt the next frequency; failures preserve state and output.
 * @param[in,out] pstState Initialized state; serialize access and do not modify fields.
 * @param[in] f32InputPu Finite input normalized by the application's reference amplitude.
 * @param[out] pstOutput Current signals and next frequency, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepSogiFllF32(f32SogiFllState* pstState, float f32InputPu,
                              f32SogiFllOutput* pstOutput);

#endif // CONTROL_SOGI_FLL_H
