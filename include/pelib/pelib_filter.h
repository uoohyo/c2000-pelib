/*!
 * @file pelib_filter.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Filter entry point with independent LPF, biquad, SOGI, and FLL APIs.
 */

#ifndef PELIB_FILTER_H
#define PELIB_FILTER_H

// Standard library
#include <stdint.h>

// Library
#include "pelib_status.h"
#include "pelib_frame.h"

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
 * @details
 * @image html lpf.svg "stepLpf1F32"
 */
CONTROL_STATUS stepLpf1F32(f32Lpf1State* pstState, float f32Input, float* pf32Output);

/*!
 * @struct f32FirstOrderState
 * @brief Bilinear first-order coefficients and owned input/output histories.
 */
typedef struct
{
    float f32B0;      ///< Current-input coefficient.
    float f32B1;      ///< Previous-input coefficient.
    float f32A1;      ///< Denominator coefficient, subtracted in the recurrence.
    float f32Input1;  ///< Previous input.
    float f32Output1; ///< Previous output.
} f32FirstOrderState;

/*!
 * @fn initLowpassFirstOrderF32
 * @brief Design a prewarped bilinear low-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f32CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initLowpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                        float f32SampleTimeSec);

/*!
 * @fn initHighpassFirstOrderF32
 * @brief Design a prewarped bilinear high-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f32CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initHighpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                         float f32SampleTimeSec);

/*!
 * @fn initAllpassFirstOrderF32
 * @brief Design a prewarped bilinear all-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f32CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initAllpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz,
                                        float f32SampleTimeSec);

/*!
 * @fn stepFirstOrderF32
 * @brief Process one sample with subtractive feedback; failure preserves state and output.
 * @param[in,out] pstState Initialized state; serialize access and do not modify fields directly.
 * @param[in] f32Input Finite input sample.
 * @param[out] pf32Output Filtered result, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html first_order.svg "stepFirstOrderF32"
 */
CONTROL_STATUS stepFirstOrderF32(f32FirstOrderState* pstState, float f32Input, float* pf32Output);

/*!
 * @fn resetFirstOrderF32
 * @brief Clear both histories while retaining coefficients.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetFirstOrderF32(f32FirstOrderState* pstState);

/*!
 * @fn seedFirstOrderF32
 * @brief Set previous input/output values while retaining coefficients; failure preserves state.
 * @param[in,out] pstState Successfully initialized state.
 * @param[in] f32Input Finite previous input.
 * @param[in] f32Output Finite previous output.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedFirstOrderF32(f32FirstOrderState* pstState, float f32Input, float f32Output);

/*!
 * @struct f32BiquadCoefficients
 * @brief User-supplied numerator and normalized denominator; feedback is subtractive.
 */
typedef struct
{
    float f32B0; ///< Current-input numerator coefficient.
    float f32B1; ///< Previous-input numerator coefficient.
    float f32B2; ///< Second-previous-input numerator coefficient.
    float f32A1; ///< First denominator coefficient.
    float f32A2; ///< Second denominator coefficient.
} f32BiquadCoefficients;

/*!
 * @struct f32BiquadHistory
 * @brief Explicit previous samples for a filter warm start.
 */
typedef struct
{
    float f32Input1;  ///< Previous input.
    float f32Input2;  ///< Second-previous input.
    float f32Output1; ///< Previous output.
    float f32Output2; ///< Second-previous output.
} f32BiquadHistory;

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
 * @fn initAllpassBiquadF32
 * @brief Design a unity-magnitude all-pass biquad and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f32FrequencyHz Finite positive center frequency below Nyquist.
 * @param[in] f32Q Finite positive quality factor.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initAllpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q,
                                    float f32SampleTimeSec);

/*!
 * @fn initBandpassEdgesF32
 * @brief Design a two-pole filter from prewarped half-power edges and clear histories.
 * @param[out] pstState Caller-owned object; preserved on failure.
 * @param[in] f32LowerHz Finite positive lower edge.
 * @param[in] f32UpperHz Finite upper edge, above lower and below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initBandpassEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz,
                                    float f32SampleTimeSec);

/*!
 * @fn initBandstopEdgesF32
 * @brief Design a two-pole filter from prewarped half-power edges and clear histories.
 * @param[out] pstState Caller-owned object; preserved on failure.
 * @param[in] f32LowerHz Finite positive lower edge.
 * @param[in] f32UpperHz Finite upper edge, above lower and below Nyquist.
 * @param[in] f32SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initBandstopEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz,
                                    float f32SampleTimeSec);

/*!
 * @fn initBiquadCoefficientsF32
 * @brief Copy stable finite coefficients and clear histories; failure preserves state.
 * @param[in,out] pstState Caller-owned object; update requires successful initialization.
 * @param[in] pstCoefficients Separate normalized coefficients; all must be finite.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable coefficients.
 */
CONTROL_STATUS initBiquadCoefficientsF32(f32BiquadState*              pstState,
                                         const f32BiquadCoefficients* pstCoefficients);

/*!
 * @fn updateBiquadCoefficientsF32
 * @brief Copy stable finite coefficients while retaining all histories; failure preserves state.
 * @param[in,out] pstState Caller-owned object; update requires successful initialization.
 * @param[in] pstCoefficients Separate normalized coefficients; all must be finite.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable coefficients.
 */
CONTROL_STATUS updateBiquadCoefficientsF32(f32BiquadState*              pstState,
                                           const f32BiquadCoefficients* pstCoefficients);

/*!
 * @fn seedBiquadF32
 * @brief Set finite histories while retaining coefficients; failure preserves state.
 * @param[in,out] pstState Successfully initialized state.
 * @param[in] pstHistory Previous input/output values in separate storage.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedBiquadF32(f32BiquadState* pstState, const f32BiquadHistory* pstHistory);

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
 * @details
 * @image html biquad.svg "stepBiquadF32"
 */
CONTROL_STATUS stepBiquadF32(f32BiquadState* pstState, float f32Input, float* pf32Output);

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
 * @details
 * @image html sogi.svg "stepSogiF32"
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
 * @details
 * @image html fll.svg "stepFllF32"
 */
CONTROL_STATUS stepFllF32(f32FllState* pstState, float f32ErrorProductPu2, float f32SignalPowerPu2,
                          f32FllOutput* pstOutput);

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
 * @details
 * @image html sogi_fll.svg "stepSogiFllF32"
 */
CONTROL_STATUS stepSogiFllF32(f32SogiFllState* pstState, float f32InputPu,
                              f32SogiFllOutput* pstOutput);

/*! @struct f32SequenceOutput
 * @brief Positive/negative stationary planes from orthogonal SOGI values; zero sequence is zero.
 */
typedef struct
{
    f32Stationary stPositive; ///< Counterclockwise positive sequence in input units.
    f32Stationary stNegative; ///< Clockwise negative sequence in input units.
} f32SequenceOutput;

/*!
 * @fn extractSequenceF32
 * @brief Separate sequences from independent in-phase and lagging-quadrature axis values.
 * @param[in] pstAlpha Finite alpha-axis SOGI outputs.
 * @param[in] pstBeta Finite beta-axis SOGI outputs using the same units.
 * @param[out] pstOutput Separate sequence values, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html dsogi_fll.svg "extractSequenceF32"
 */
CONTROL_STATUS extractSequenceF32(const f32SogiOutput* pstAlpha, const f32SogiOutput* pstBeta,
                                  f32SequenceOutput* pstOutput);

/*! @struct f32DsogiFllState
 * @brief Optional composition owning two SOGIs and one independent frequency tracker.
 */
typedef struct
{
    f32SogiFllConfig stConfig; ///< Common axis tuning and initial frequency for reset.
    f32SogiState     stAlpha;  ///< Alpha-axis state, advanced only by the composition.
    f32SogiState     stBeta;   ///< Beta-axis state, advanced only by the composition.
    f32FllState      stFll;    ///< Common frequency integrator.
} f32DsogiFllState;

/*! @struct f32DsogiFllOutput
 * @brief Current filtered sequences and next-sample frequency.
 */
typedef struct
{
    f32SogiOutput     stAlphaSignal; ///< Alpha in-phase and lagging quadrature, in pu.
    f32SogiOutput     stBetaSignal;  ///< Beta in-phase and lagging quadrature, in pu.
    f32SequenceOutput stSequence;    ///< Sequences evaluated before coefficient retuning.
    f32FllOutput      stFrequency;   ///< Common estimate; not a lock or protection indication.
} f32DsogiFllOutput;

/*!
 * @fn initDsogiFllF32
 * @brief Initialize both axes at the same frequency using the shared SOGI/FLL tuning contract.
 * @param[out] pstState Caller-owned composition, preserved on failure.
 * @param[in] pstConfig Separate finite SOGI/FLL settings; configuration is copied.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDsogiFllF32(f32DsogiFllState* pstState, const f32SogiFllConfig* pstConfig);

/*!
 * @fn resetDsogiFllF32
 * @brief Clear both axis histories and restore their common initial frequency.
 * @param[in,out] pstState Successfully initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetDsogiFllF32(f32DsogiFllState* pstState);

/*!
 * @fn stepDsogiFllF32
 * @brief Process both axes, extract sequences and adapt using mean detector products.
 * @param[in,out] pstState Initialized composition, committed only after every operation succeeds.
 * @param[in] f32AlphaPu Finite alpha-axis sample in pu.
 * @param[in] f32BetaPu Finite beta-axis sample using the same base.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html dsogi_fll.svg "stepDsogiFllF32"
 */
CONTROL_STATUS stepDsogiFllF32(f32DsogiFllState* pstState, float f32AlphaPu, float f32BetaPu,
                               f32DsogiFllOutput* pstOutput);

#if PELIB_ENABLE_F64

/*!
 * @struct f64Lpf1State
 * @brief Caller-owned filter state; configure and modify only through the API.
 */
typedef struct
{
    double f64Alpha;  ///< Positive step coefficient, less than one.
    double f64Output; ///< Previous output; initially zero.
} f64Lpf1State;

/*!
 * @fn initLpf1F64
 * @brief Design alpha = -expm1(-2*pi*fc*Ts) and clear history on success.
 * @param[out] pstState Object to initialize; preserved on failure.
 * @param[in] f64CutoffHz Finite positive cutoff below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unrepresentable
 * coefficients.
 */
CONTROL_STATUS initLpf1F64(f64Lpf1State* pstState, double f64CutoffHz, double f64SampleTimeSec);

/*!
 * @fn resetLpf1F64
 * @brief Retain the coefficient and reset output history to zero.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetLpf1F64(f64Lpf1State* pstState);

/*!
 * @fn stepLpf1F64
 * @brief Filter one sample; failure preserves state and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct modification.
 * @param[in] f64Input Finite input in application-defined units.
 * @param[out] pf64Output Filtered value; must not overlap the state.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html lpf.svg "stepLpf1F64"
 */
CONTROL_STATUS stepLpf1F64(f64Lpf1State* pstState, double f64Input, double* pf64Output);

/*!
 * @struct f64FirstOrderState
 * @brief Bilinear first-order coefficients and owned input/output histories.
 */
typedef struct
{
    double f64B0;      ///< Current-input coefficient.
    double f64B1;      ///< Previous-input coefficient.
    double f64A1;      ///< Denominator coefficient, subtracted in the recurrence.
    double f64Input1;  ///< Previous input.
    double f64Output1; ///< Previous output.
} f64FirstOrderState;

/*!
 * @fn initLowpassFirstOrderF64
 * @brief Design a prewarped bilinear low-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f64CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initLowpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                        double f64SampleTimeSec);

/*!
 * @fn initHighpassFirstOrderF64
 * @brief Design a prewarped bilinear high-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f64CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initHighpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                         double f64SampleTimeSec);

/*!
 * @fn initAllpassFirstOrderF64
 * @brief Design a prewarped bilinear all-pass and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f64CutoffHz Finite positive digital cutoff below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initAllpassFirstOrderF64(f64FirstOrderState* pstState, double f64CutoffHz,
                                        double f64SampleTimeSec);

/*!
 * @fn stepFirstOrderF64
 * @brief Process one sample with subtractive feedback; failure preserves state and output.
 * @param[in,out] pstState Initialized state; serialize access and do not modify fields directly.
 * @param[in] f64Input Finite input sample.
 * @param[out] pf64Output Filtered result, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html first_order.svg "stepFirstOrderF64"
 */
CONTROL_STATUS stepFirstOrderF64(f64FirstOrderState* pstState, double f64Input, double* pf64Output);

/*!
 * @fn resetFirstOrderF64
 * @brief Clear both histories while retaining coefficients.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetFirstOrderF64(f64FirstOrderState* pstState);

/*!
 * @fn seedFirstOrderF64
 * @brief Set previous input/output values while retaining coefficients; failure preserves state.
 * @param[in,out] pstState Successfully initialized state.
 * @param[in] f64Input Finite previous input.
 * @param[in] f64Output Finite previous output.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedFirstOrderF64(f64FirstOrderState* pstState, double f64Input, double f64Output);

/*!
 * @struct f64BiquadCoefficients
 * @brief User-supplied numerator and normalized denominator; feedback is subtractive.
 */
typedef struct
{
    double f64B0; ///< Current-input numerator coefficient.
    double f64B1; ///< Previous-input numerator coefficient.
    double f64B2; ///< Second-previous-input numerator coefficient.
    double f64A1; ///< First denominator coefficient.
    double f64A2; ///< Second denominator coefficient.
} f64BiquadCoefficients;

/*!
 * @struct f64BiquadHistory
 * @brief Explicit previous samples for a filter warm start.
 */
typedef struct
{
    double f64Input1;  ///< Previous input.
    double f64Input2;  ///< Second-previous input.
    double f64Output1; ///< Previous output.
    double f64Output2; ///< Second-previous output.
} f64BiquadHistory;

/*!
 * @struct f64BiquadState
 * @brief Normalized direct-form-I coefficients and owned sample histories.
 */
typedef struct
{
    double f64B0;      ///< Current-input numerator coefficient.
    double f64B1;      ///< Previous-input numerator coefficient.
    double f64B2;      ///< Second-previous-input numerator coefficient.
    double f64A1;      ///< First denominator coefficient, subtracted in the recurrence.
    double f64A2;      ///< Second denominator coefficient, subtracted in the recurrence.
    double f64Input1;  ///< Previous input.
    double f64Input2;  ///< Second-previous input.
    double f64Output1; ///< Previous output.
    double f64Output2; ///< Second-previous output.
} f64BiquadState;

/*!
 * @fn initLowpassBiquadF64
 * @brief Design a low-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f64FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f64Q Finite positive quality factor.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initLowpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                    double f64SampleTimeSec);

/*!
 * @fn initHighpassBiquadF64
 * @brief Design a high-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f64FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f64Q Finite positive quality factor.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initHighpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                     double f64SampleTimeSec);

/*!
 * @fn initBandpassBiquadF64
 * @brief Design a unity-center-gain band-pass biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f64FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f64Q Finite positive quality factor.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initBandpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                     double f64SampleTimeSec);

/*!
 * @fn initNotchBiquadF64
 * @brief Design a notch biquad and clear history; failure preserves state.
 * @param[out] pstState Caller-owned object, separate from output storage.
 * @param[in] f64FrequencyHz Finite positive design frequency below Nyquist.
 * @param[in] f64Q Finite positive quality factor.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable rounded
 * coefficients.
 */
CONTROL_STATUS initNotchBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                  double f64SampleTimeSec);

/*!
 * @fn initAllpassBiquadF64
 * @brief Design a unity-magnitude all-pass biquad and clear histories; failure preserves state.
 * @param[out] pstState Caller-owned object.
 * @param[in] f64FrequencyHz Finite positive center frequency below Nyquist.
 * @param[in] f64Q Finite positive quality factor.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initAllpassBiquadF64(f64BiquadState* pstState, double f64FrequencyHz, double f64Q,
                                    double f64SampleTimeSec);

/*!
 * @fn initBandpassEdgesF64
 * @brief Design a two-pole filter from prewarped half-power edges and clear histories.
 * @param[out] pstState Caller-owned object; preserved on failure.
 * @param[in] f64LowerHz Finite positive lower edge.
 * @param[in] f64UpperHz Finite upper edge, above lower and below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initBandpassEdgesF64(f64BiquadState* pstState, double f64LowerHz, double f64UpperHz,
                                    double f64SampleTimeSec);

/*!
 * @fn initBandstopEdgesF64
 * @brief Design a two-pole filter from prewarped half-power edges and clear histories.
 * @param[out] pstState Caller-owned object; preserved on failure.
 * @param[in] f64LowerHz Finite positive lower edge.
 * @param[in] f64UpperHz Finite upper edge, above lower and below Nyquist.
 * @param[in] f64SampleTimeSec Finite positive sample period in seconds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for rounded coefficients.
 */
CONTROL_STATUS initBandstopEdgesF64(f64BiquadState* pstState, double f64LowerHz, double f64UpperHz,
                                    double f64SampleTimeSec);

/*!
 * @fn initBiquadCoefficientsF64
 * @brief Copy stable finite coefficients and clear histories; failure preserves state.
 * @param[in,out] pstState Caller-owned object; update requires successful initialization.
 * @param[in] pstCoefficients Separate normalized coefficients; all must be finite.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable coefficients.
 */
CONTROL_STATUS initBiquadCoefficientsF64(f64BiquadState*              pstState,
                                         const f64BiquadCoefficients* pstCoefficients);

/*!
 * @fn updateBiquadCoefficientsF64
 * @brief Copy stable finite coefficients while retaining all histories; failure preserves state.
 * @param[in,out] pstState Caller-owned object; update requires successful initialization.
 * @param[in] pstCoefficients Separate normalized coefficients; all must be finite.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unstable coefficients.
 */
CONTROL_STATUS updateBiquadCoefficientsF64(f64BiquadState*              pstState,
                                           const f64BiquadCoefficients* pstCoefficients);

/*!
 * @fn seedBiquadF64
 * @brief Set finite histories while retaining coefficients; failure preserves state.
 * @param[in,out] pstState Successfully initialized state.
 * @param[in] pstHistory Previous input/output values in separate storage.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedBiquadF64(f64BiquadState* pstState, const f64BiquadHistory* pstHistory);

/*!
 * @fn resetBiquadF64
 * @brief Clear all input/output histories while retaining coefficients.
 * @param[in,out] pstState Successfully initialized filter.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetBiquadF64(f64BiquadState* pstState);

/*!
 * @fn stepBiquadF64
 * @brief Apply y=b0*x+b1*x1+b2*x2-a1*y1-a2*y2 with transactional history updates.
 * @param[in,out] pstState Initialized filter; no direct modification or concurrent access.
 * @param[in] f64Input Finite input in the same units as the output.
 * @param[out] pf64Output Separate output storage; preserved with state on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html biquad.svg "stepBiquadF64"
 */
CONTROL_STATUS stepBiquadF64(f64BiquadState* pstState, double f64Input, double* pf64Output);

/*!
 * @struct f64SogiConfig
 * @brief Fixed SOGI frequency, damping gain, and sample period.
 */
typedef struct
{
    double f64FrequencyHz;   ///< Positive center frequency below Nyquist.
    double f64GainK;         ///< Positive dimensionless damping gain.
    double f64SampleTimeSec; ///< Positive sample period in seconds.
} f64SogiConfig;

/*!
 * @struct f64SogiState
 * @brief Owned configuration, shared input history, and separate output histories.
 */
typedef struct
{
    f64SogiConfig stConfig;       ///< Configuration copy; do not modify directly.
    double        f64B0;          ///< In-phase numerator: b0, zero, -b0.
    double        f64Q0;          ///< Quadrature numerator: q0, 2*q0, q0.
    double        f64A1;          ///< First normalized denominator coefficient.
    double        f64A2;          ///< Second normalized denominator coefficient.
    double        f64Input1;      ///< Previous input.
    double        f64Input2;      ///< Second-previous input.
    double        f64InPhase1;    ///< Previous in-phase output.
    double        f64InPhase2;    ///< Second-previous in-phase output.
    double        f64Quadrature1; ///< Previous quadrature output.
    double        f64Quadrature2; ///< Second-previous quadrature output.
} f64SogiState;

/*!
 * @struct f64SogiOutput
 * @brief Signal pair in input units; quadrature lags in-phase by 90 degrees at center.
 */
typedef struct
{
    double f64InPhase;    ///< Band-pass output; zero steady-state DC gain.
    double f64Quadrature; ///< Quadrature output; steady-state DC gain is k.
} f64SogiOutput;

/*!
 * @fn initSogiF64
 * @brief Copy configuration, design stable rounded coefficients, and clear histories.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Finite positive frequency, gain, and sample period; frequency below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR. Failure preserves state.
 */
CONTROL_STATUS initSogiF64(f64SogiState* pstState, const f64SogiConfig* pstConfig);

/*!
 * @fn resetSogiF64
 * @brief Clear input and both output histories while preserving configuration and coefficients.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetSogiF64(f64SogiState* pstState);

/*!
 * @fn stepSogiF64
 * @brief Calculate and commit both outputs together; failures preserve state and output.
 * @param[in,out] pstState Initialized object with serialized access and no direct field
 * modification.
 * @param[in] f64Input Finite input sample.
 * @param[out] pstOutput Signal pair, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html sogi.svg "stepSogiF64"
 */
CONTROL_STATUS stepSogiF64(f64SogiState* pstState, double f64Input, f64SogiOutput* pstOutput);

/*!
 * @fn updateSogiFrequencyF64
 * @brief Update center frequency and coefficients without clearing sample histories.
 * @param[in,out] pstState Initialized state with serialized access; all histories remain unchanged.
 * @param[in] f64FrequencyHz Finite positive center frequency below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS updateSogiFrequencyF64(f64SogiState* pstState, double f64FrequencyHz);

/*! @struct f64FllConfig
 * @brief Frequency bounds and non-normalized adaptation; no filter ownership.
 */
typedef struct
{
    double f64InitialFrequencyHz; ///< Initial estimate within the limits.
    double f64MinFrequencyHz;     ///< Positive minimum estimate.
    double f64MaxFrequencyHz;     ///< Maximum estimate below Nyquist.
    double f64Gamma;              ///< Positive adaptation gain in rad/s^2/pu^2.
    double f64SampleTimeSec;      ///< Positive detector sample period in seconds.
    double f64MinAmplitudePu;     ///< Positive amplitude threshold in the detector's scaling.
} f64FllConfig;

/*! @struct f64FllState
 * @brief Independent frequency integrator; update through the public API only.
 */
typedef struct
{
    f64FllConfig stConfig;                ///< Owned configuration copy.
    double       f64OmegaRadSec;          ///< Bounded angular-frequency state in rad/s.
    double       f64EstimatedFrequencyHz; ///< Last estimate, retained exactly during low signal.
} f64FllState;

/*! @struct f64FllOutput
 * @brief Frequency result with no signal-filter or phase-estimator state.
 */
typedef struct
{
    double   f64EstimatedFrequencyHz; ///< Frequency for the next detector sample.
    uint16_t u16AdaptationEnabled;    ///< One when the signal threshold permits adaptation.
} f64FllOutput;

/*!
 * @fn initFllF64
 * @brief Copy validated settings and initialize the angular-frequency integrator.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Finite positive settings, min <= initial <= max < Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initFllF64(f64FllState* pstState, const f64FllConfig* pstConfig);

/*!
 * @fn resetFllF64
 * @brief Restore the configured initial frequency without touching external filters.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetFllF64(f64FllState* pstState);

/*!
 * @fn stepFllF64
 * @brief Integrate -gamma*errorProduct*Ts when signal power reaches the threshold.
 * @param[in,out] pstState Initialized state with serialized access and no direct field changes.
 * @param[in] f64ErrorProductPu2 Finite detector error in pu^2; positive decreases frequency.
 * @param[in] f64SignalPowerPu2 Finite nonnegative detector signal power in pu^2.
 * @param[out] pstOutput Separate output storage; failures preserve state and output.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * For lagging SOGI quadrature use (input-inPhase)*quadrature and inPhase^2+quadrature^2.
 * Multiple axes may supply weighted sums using the same weights for both inputs.
 * This function does not execute, retune, or reset a signal filter.
 * @details
 * @image html fll.svg "stepFllF64"
 */
CONTROL_STATUS stepFllF64(f64FllState* pstState, double f64ErrorProductPu2,
                          double f64SignalPowerPu2, f64FllOutput* pstOutput);

/*! @struct f64SogiFllConfig
 * @brief Frequency range and non-normalized adaptation settings; all values finite.
 */
typedef struct
{
    double f64InitialFrequencyHz; ///< Initial frequency within the inclusive limits.
    double f64MinFrequencyHz;     ///< Positive minimum frequency.
    double f64MaxFrequencyHz;     ///< Maximum frequency below Nyquist.
    double f64GainK;              ///< Positive SOGI damping gain.
    double f64Gamma;              ///< Positive adaptation gain in rad/s^2/pu^2.
    double f64SampleTimeSec;      ///< Positive sample period in seconds.
    double f64MinAmplitudePu;     ///< Positive filtered amplitude threshold for adaptation.
} f64SogiFllConfig;

/*! @struct f64SogiFllState
 * @brief Owned configuration, SOGI histories, and clamped angular frequency.
 */
typedef struct
{
    f64SogiFllConfig stConfig; ///< Configuration copy; do not modify directly.
    f64SogiState     stSogi;   ///< Signal filter with coefficients for the next sample.
    f64FllState      stFll;    ///< Owned instance of the independent frequency integrator.
} f64SogiFllState;

/*! @struct f64SogiFllOutput
 * @brief Current signal pair and frequency selected for the next sample.
 */
typedef struct
{
    f64SogiOutput stSignal;                ///< Current in-phase and quadrature signals in pu.
    double        f64EstimatedFrequencyHz; ///< Limited estimate; not a lock indication.
    uint16_t      u16AdaptationEnabled; ///< One if adaptation ran, zero if amplitude was too low.
} f64SogiFllOutput;

/*!
 * @fn initSogiFllF64
 * @brief Copy settings, initialize frequency, and clear all signal histories.
 * @param[out] pstState Caller-owned state, separate from configuration and output.
 * @param[in] pstConfig Positive settings with min <= initial <= max < Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS initSogiFllF64(f64SogiFllState* pstState, const f64SogiFllConfig* pstConfig);

/*!
 * @fn resetSogiFllF64
 * @brief Clear histories and restore the configured initial frequency.
 * @param[in,out] pstState Successfully initialized state.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves state.
 */
CONTROL_STATUS resetSogiFllF64(f64SogiFllState* pstState);

/*!
 * @fn stepSogiFllF64
 * @brief Process a pu sample and adapt the next frequency; failures preserve state and output.
 * @param[in,out] pstState Initialized state; serialize access and do not modify fields.
 * @param[in] f64InputPu Finite input normalized by the application's reference amplitude.
 * @param[out] pstOutput Current signals and next frequency, separate from state storage.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html sogi_fll.svg "stepSogiFllF64"
 */
CONTROL_STATUS stepSogiFllF64(f64SogiFllState* pstState, double f64InputPu,
                              f64SogiFllOutput* pstOutput);

/*! @struct f64SequenceOutput
 * @brief Positive/negative stationary planes from orthogonal SOGI values; zero sequence is zero.
 */
typedef struct
{
    f64Stationary stPositive; ///< Counterclockwise positive sequence in input units.
    f64Stationary stNegative; ///< Clockwise negative sequence in input units.
} f64SequenceOutput;

/*!
 * @fn extractSequenceF64
 * @brief Separate sequences from independent in-phase and lagging-quadrature axis values.
 * @param[in] pstAlpha Finite alpha-axis SOGI outputs.
 * @param[in] pstBeta Finite beta-axis SOGI outputs using the same units.
 * @param[out] pstOutput Separate sequence values, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html dsogi_fll.svg "extractSequenceF64"
 */
CONTROL_STATUS extractSequenceF64(const f64SogiOutput* pstAlpha, const f64SogiOutput* pstBeta,
                                  f64SequenceOutput* pstOutput);

/*! @struct f64DsogiFllState
 * @brief Optional composition owning two SOGIs and one independent frequency tracker.
 */
typedef struct
{
    f64SogiFllConfig stConfig; ///< Common axis tuning and initial frequency for reset.
    f64SogiState     stAlpha;  ///< Alpha-axis state, advanced only by the composition.
    f64SogiState     stBeta;   ///< Beta-axis state, advanced only by the composition.
    f64FllState      stFll;    ///< Common frequency integrator.
} f64DsogiFllState;

/*! @struct f64DsogiFllOutput
 * @brief Current filtered sequences and next-sample frequency.
 */
typedef struct
{
    f64SogiOutput     stAlphaSignal; ///< Alpha in-phase and lagging quadrature, in pu.
    f64SogiOutput     stBetaSignal;  ///< Beta in-phase and lagging quadrature, in pu.
    f64SequenceOutput stSequence;    ///< Sequences evaluated before coefficient retuning.
    f64FllOutput      stFrequency;   ///< Common estimate; not a lock or protection indication.
} f64DsogiFllOutput;

/*!
 * @fn initDsogiFllF64
 * @brief Initialize both axes at the same frequency using the shared SOGI/FLL tuning contract.
 * @param[out] pstState Caller-owned composition, preserved on failure.
 * @param[in] pstConfig Separate finite SOGI/FLL settings; configuration is copied.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDsogiFllF64(f64DsogiFllState* pstState, const f64SogiFllConfig* pstConfig);

/*!
 * @fn resetDsogiFllF64
 * @brief Clear both axis histories and restore their common initial frequency.
 * @param[in,out] pstState Successfully initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetDsogiFllF64(f64DsogiFllState* pstState);

/*!
 * @fn stepDsogiFllF64
 * @brief Process both axes, extract sequences and adapt using mean detector products.
 * @param[in,out] pstState Initialized composition, committed only after every operation succeeds.
 * @param[in] f64AlphaPu Finite alpha-axis sample in pu.
 * @param[in] f64BetaPu Finite beta-axis sample using the same base.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html dsogi_fll.svg "stepDsogiFllF64"
 */
CONTROL_STATUS stepDsogiFllF64(f64DsogiFllState* pstState, double f64AlphaPu, double f64BetaPu,
                               f64DsogiFllOutput* pstOutput);

#endif // PELIB_ENABLE_F64

#endif // PELIB_FILTER_H
