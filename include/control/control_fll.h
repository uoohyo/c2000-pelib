/*!
 * @file control_fll.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Independent frequency adaptation driven by an external signal detector.
 */

#ifndef CONTROL_FLL_H
#define CONTROL_FLL_H

// Standard library
#include <stdint.h>

// Library
#include "control_status.h"

/*! @struct f32FllConfig
 * @brief Frequency bounds and non-normalized adaptation; no filter ownership.
 */
typedef struct
{
    float f32InitialFrequencyHz; ///< Initial estimate within the limits.
    float f32MinFrequencyHz;     ///< Positive minimum estimate.
    float f32MaxFrequencyHz;     ///< Maximum estimate below Nyquist.
    float f32Gamma;              ///< Positive adaptation gain in rad/s^2/pu^2.
    float f32SampleTimeSec;      ///< Positive detector sample period in seconds.
    float f32MinAmplitudePu;     ///< Positive amplitude threshold in the detector's scaling.
} f32FllConfig;

/*! @struct f32FllState
 * @brief Independent frequency integrator; update through the public API only.
 */
typedef struct
{
    f32FllConfig stConfig;                ///< Owned configuration copy.
    float        f32OmegaRadSec;          ///< Bounded angular-frequency state in rad/s.
    float        f32EstimatedFrequencyHz; ///< Last estimate, retained exactly during low signal.
} f32FllState;

/*! @struct f32FllOutput
 * @brief Frequency result with no signal-filter or phase-estimator state.
 */
typedef struct
{
    float    f32EstimatedFrequencyHz; ///< Frequency for the next detector sample.
    uint16_t u16AdaptationEnabled;    ///< One when the signal threshold permits adaptation.
} f32FllOutput;

/*!
 * @fn initFllF32
 * @brief Copy validated settings and initialize the angular-frequency integrator.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Finite positive settings, min <= initial <= max < Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initFllF32(f32FllState* pstState, const f32FllConfig* pstConfig);

/*!
 * @fn resetFllF32
 * @brief Restore the configured initial frequency without touching external filters.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetFllF32(f32FllState* pstState);

/*!
 * @fn stepFllF32
 * @brief Integrate -gamma*errorProduct*Ts when signal power reaches the threshold.
 * @param[in,out] pstState Initialized state with serialized access and no direct field changes.
 * @param[in] f32ErrorProductPu2 Finite detector error in pu^2; positive decreases frequency.
 * @param[in] f32SignalPowerPu2 Finite nonnegative detector signal power in pu^2.
 * @param[out] pstOutput Separate output storage; failures preserve state and output.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * For lagging SOGI quadrature use (input-inPhase)*quadrature and inPhase^2+quadrature^2.
 * Multiple axes may supply weighted sums using the same weights for both inputs.
 * This function does not execute, retune, or reset a signal filter.
 */
CONTROL_STATUS stepFllF32(f32FllState* pstState, float f32ErrorProductPu2, float f32SignalPowerPu2,
                          f32FllOutput* pstOutput);

#endif // CONTROL_FLL_H
