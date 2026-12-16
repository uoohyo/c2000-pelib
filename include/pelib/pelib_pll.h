/*!
 * @file pelib_pll.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Detector-independent phase tracking and public synchronization compositions.
 */

#ifndef PELIB_PLL_H
#define PELIB_PLL_H

// Library
#include "pelib_filter.h"
#include "pelib_pid.h"

/*! @struct f32PllConfig
 * @brief Physical loop settings; PI output and integral bounds follow the frequency range.
 */
typedef struct
{
    float f32NominalFrequencyHz; ///< Positive nominal frequency within the inclusive limits.
    float f32MinFrequencyHz;     ///< Positive minimum frequency.
    float f32MaxFrequencyHz;     ///< Maximum frequency below Nyquist; may equal the minimum.
    float f32SampleTimeSec;      ///< Positive sample period.
    float f32Kp;                 ///< Finite proportional gain in rad/s per detector unit.
    float f32Ki;                 ///< Finite integral gain in rad/s squared per detector unit.
    float f32FrequencyCutoffHz;  ///< Positive frequency-correction LPF cutoff below Nyquist.
    float f32InitialAngleRad;    ///< Finite initial phase, wrapped into [0,2*pi).
} f32PllConfig;

/*! @struct f32PllState
 * @brief Caller-owned controller, correction filter and phase state.
 */
typedef struct
{
    f32PllConfig   stConfig;          ///< Owned settings for reset.
    f32PiCtrlState stController;      ///< Conditional integral with frequency-correction limits.
    f32Lpf1State   stFrequencyFilter; ///< Filtered angular-frequency correction, initially zero.
    f32Angle       stAngle;           ///< Phase and speed; phase applies to the next input sample.
    float          f32FrequencyHz; ///< Last bounded frequency; held exactly during hold operation.
} f32PllState;

/*! @struct f32PllOutput
 * @brief Phase advanced by one sample and its bounded frequency.
 */
typedef struct
{
    float f32AngleRad;    ///< Next-sample phase in [0,2*pi).
    float f32FrequencyHz; ///< Frequency used to advance this sample.
} f32PllOutput;

/*!
 * @fn initPllF32
 * @brief Initialize zero frequency correction and the configured nominal phase trajectory.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Finite settings; nominal within positive limits below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPllF32(f32PllState* pstState, const f32PllConfig* pstConfig);

/*!
 * @fn resetPllF32
 * @brief Clear correction histories and restore configured nominal frequency and initial phase.
 * @param[in,out] pstState Initialized loop, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPllF32(f32PllState* pstState);

/*!
 * @fn stepPllF32
 * @brief Apply detector error, filter bounded PI correction and advance phase by one sample.
 * @param[in,out] pstState Initialized loop with serialized access.
 * @param[in] f32DetectorError Finite detector error; positive error increases frequency for
 * positive gains.
 * @param[out] pstOutput Separate next-sample result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pll.svg "stepPllF32"
 */
CONTROL_STATUS stepPllF32(f32PllState* pstState, float f32DetectorError, f32PllOutput* pstOutput);

/*!
 * @fn holdPllF32
 * @brief Advance phase at the last frequency while preserving controller and filter histories.
 * @param[in,out] pstState Initialized loop with serialized access.
 * @param[out] pstOutput Separate next-sample result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS holdPllF32(f32PllState* pstState, f32PllOutput* pstOutput);

/*! @struct f32SrfPllConfig
 * @brief Positive-sequence phase detector settings in application input units.
 */
typedef struct
{
    f32PllConfig stLoop;   ///< Detector-independent loop tuning.
    float f32MinAmplitude; ///< Positive planar magnitude threshold; equality enables tracking.
} f32SrfPllConfig;

/*! @struct f32SrfPllState
 * @brief Configured SRF detector and owned phase loop.
 */
typedef struct
{
    f32SrfPllConfig stConfig; ///< Owned configuration for reset.
    f32PllState     stLoop;   ///< Phase trajectory and correction histories.
} f32SrfPllState;

/*! @struct f32SrfPllOutput
 * @brief Current detector-frame values and next-sample phase trajectory.
 */
typedef struct
{
    f32PllOutput stLoop; ///< Next-sample angle and bounded frequency.
    f32Rotating
             stSignal; ///< Current signal rotated using the entry phase; zero sequence preserved.
    uint16_t u16TrackingEnabled; ///< One when amplitude permits correction; not a lock indication.
} f32SrfPllOutput;

/*! @struct f32SogiPllConfig
 * @brief Single-channel orthogonal-signal and phase-loop configuration.
 */
typedef struct
{
    f32SrfPllConfig stSrf;    ///< Normalized detector and phase loop.
    float           f32GainK; ///< Positive SOGI damping gain.
} f32SogiPllConfig;

/*! @struct f32SogiPllState
 * @brief Optional single-channel SOGI and SRF-PLL composition.
 */
typedef struct
{
    f32SogiPllConfig stConfig; ///< Owned configuration for coordinated reset.
    f32SogiState     stSogi;   ///< Signal filter, retuned for the next sample.
    f32SrfPllState   stSrf;    ///< Normalized detector and loop state.
} f32SogiPllState;

/*! @struct f32SogiPllOutput
 * @brief Orthogonal current-sample signals and next-sample phase estimate.
 */
typedef struct
{
    f32SogiOutput   stSignal;   ///< In-phase alpha and lagging-quadrature beta.
    f32SrfPllOutput stTracking; ///< Current detector frame, next phase and amplitude gate.
} f32SogiPllOutput;

/*!
 * @fn initSrfPllF32
 * @brief Initialize configured detector and phase trajectory with cleared histories.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate detector and loop configuration, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initSrfPllF32(f32SrfPllState* pstState, const f32SrfPllConfig* pstConfig);

/*!
 * @fn resetSrfPllF32
 * @brief Restore configured initial phase/frequency and clear all histories together.
 * @param[in,out] pstState Initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSrfPllF32(f32SrfPllState* pstState);

/*!
 * @fn stepSrfPllF32
 * @brief Normalize the detector above its amplitude threshold; otherwise hold correction and
 * advance phase.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] pstInput Finite stationary input in consistent application units.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html srf_sogi_pll.svg "stepSrfPllF32"
 */
CONTROL_STATUS stepSrfPllF32(f32SrfPllState* pstState, const f32Stationary* pstInput,
                             f32SrfPllOutput* pstOutput);

/*!
 * @fn initSogiPllF32
 * @brief Initialize configured detector and phase trajectory with cleared histories.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate detector and loop configuration, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initSogiPllF32(f32SogiPllState* pstState, const f32SogiPllConfig* pstConfig);

/*!
 * @fn resetSogiPllF32
 * @brief Restore configured initial phase/frequency and clear all histories together.
 * @param[in,out] pstState Initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSogiPllF32(f32SogiPllState* pstState);

/*!
 * @fn stepSogiPllF32
 * @brief Normalize the detector above its amplitude threshold; otherwise hold correction and
 * advance phase.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] f32Input Finite single-channel sample; cosine input has zero phase at its positive
 * peak.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html srf_sogi_pll.svg "stepSogiPllF32"
 */
CONTROL_STATUS stepSogiPllF32(f32SogiPllState* pstState, float f32Input,
                              f32SogiPllOutput* pstOutput);

/*! @struct f32DsrfPllConfig
 * @brief Dual-frame sequence filtering and positive-sequence phase detector settings.
 */
typedef struct
{
    f32SrfPllConfig stSrf;     ///< Phase-loop tuning and positive amplitude threshold.
    float f32SequenceCutoffHz; ///< Positive common cutoff for four sequence LPFs, below Nyquist.
} f32DsrfPllConfig;

/*! @struct f32DsrfPllState
 * @brief Caller-owned dual-frame histories and basic phase loop.
 */
typedef struct
{
    f32DsrfPllConfig stConfig;    ///< Owned settings for coordinated reset.
    f32PllState      stLoop;      ///< Positive-sequence phase trajectory.
    f32Lpf1State     stPositiveD; ///< Filtered positive-frame direct component.
    f32Lpf1State     stPositiveQ; ///< Filtered positive-frame quadrature component.
    f32Lpf1State     stNegativeD; ///< Filtered negative-frame direct component.
    f32Lpf1State     stNegativeQ; ///< Filtered negative-frame quadrature component.
} f32DsrfPllState;

/*! @struct f32DsrfPllOutput
 * @brief Current raw, decoupled and filtered frame values with next-sample phase.
 */
typedef struct
{
    f32PllOutput stLoop;        ///< Next-sample phase and frequency.
    f32Rotating  stPositiveRaw; ///< Input rotated by minus the entry phase.
    f32Rotating  stNegativeRaw; ///< Input rotated by plus the entry phase.
    f32Rotating  stPositive; ///< Positive plane after subtracting the previous opposite estimate.
    f32Rotating  stNegative; ///< Negative plane after subtracting the previous opposite estimate.
    f32Rotating  stPositiveFiltered; ///< Updated positive d/q LPFs; zero sequence passes through.
    f32Rotating  stNegativeFiltered; ///< Updated negative d/q LPFs; zero sequence passes through.
    uint16_t     u16TrackingEnabled; ///< Amplitude gate only; not a lock/protection indication.
} f32DsrfPllOutput;

/*!
 * @fn initDsrfPllF32
 * @brief Initialize four zero sequence-filter histories and the configured phase trajectory.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate finite detector and loop settings, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDsrfPllF32(f32DsrfPllState* pstState, const f32DsrfPllConfig* pstConfig);

/*!
 * @fn resetDsrfPllF32
 * @brief Clear all histories and restore the configured initial phase/frequency together.
 * @param[in,out] pstState Initialized composition, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetDsrfPllF32(f32DsrfPllState* pstState);

/*!
 * @fn stepDsrfPllF32
 * @brief Decouple with previous opposite-frame estimates, update four LPFs and advance the loop.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] pstInput Finite stationary values in consistent application units.
 * @param[out] pstOutput Separate current frames and next phase; state/output preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html dsrf_pll.svg "stepDsrfPllF32"
 */
CONTROL_STATUS stepDsrfPllF32(f32DsrfPllState* pstState, const f32Stationary* pstInput,
                              f32DsrfPllOutput* pstOutput);

#if PELIB_ENABLE_F64

/*! @struct f64PllConfig
 * @brief Physical loop settings; PI output and integral bounds follow the frequency range.
 */
typedef struct
{
    double f64NominalFrequencyHz; ///< Positive nominal frequency within the inclusive limits.
    double f64MinFrequencyHz;     ///< Positive minimum frequency.
    double f64MaxFrequencyHz;     ///< Maximum frequency below Nyquist; may equal the minimum.
    double f64SampleTimeSec;      ///< Positive sample period.
    double f64Kp;                 ///< Finite proportional gain in rad/s per detector unit.
    double f64Ki;                 ///< Finite integral gain in rad/s squared per detector unit.
    double f64FrequencyCutoffHz;  ///< Positive frequency-correction LPF cutoff below Nyquist.
    double f64InitialAngleRad;    ///< Finite initial phase, wrapped into [0,2*pi).
} f64PllConfig;

/*! @struct f64PllState
 * @brief Caller-owned controller, correction filter and phase state.
 */
typedef struct
{
    f64PllConfig   stConfig;          ///< Owned settings for reset.
    f64PiCtrlState stController;      ///< Conditional integral with frequency-correction limits.
    f64Lpf1State   stFrequencyFilter; ///< Filtered angular-frequency correction, initially zero.
    f64Angle       stAngle;           ///< Phase and speed; phase applies to the next input sample.
    double         f64FrequencyHz; ///< Last bounded frequency; held exactly during hold operation.
} f64PllState;

/*! @struct f64PllOutput
 * @brief Phase advanced by one sample and its bounded frequency.
 */
typedef struct
{
    double f64AngleRad;    ///< Next-sample phase in [0,2*pi).
    double f64FrequencyHz; ///< Frequency used to advance this sample.
} f64PllOutput;

/*!
 * @fn initPllF64
 * @brief Initialize zero frequency correction and the configured nominal phase trajectory.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Finite settings; nominal within positive limits below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPllF64(f64PllState* pstState, const f64PllConfig* pstConfig);

/*!
 * @fn resetPllF64
 * @brief Clear correction histories and restore configured nominal frequency and initial phase.
 * @param[in,out] pstState Initialized loop, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPllF64(f64PllState* pstState);

/*!
 * @fn stepPllF64
 * @brief Apply detector error, filter bounded PI correction and advance phase by one sample.
 * @param[in,out] pstState Initialized loop with serialized access.
 * @param[in] f64DetectorError Finite detector error; positive error increases frequency for
 * positive gains.
 * @param[out] pstOutput Separate next-sample result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pll.svg "stepPllF64"
 */
CONTROL_STATUS stepPllF64(f64PllState* pstState, double f64DetectorError, f64PllOutput* pstOutput);

/*!
 * @fn holdPllF64
 * @brief Advance phase at the last frequency while preserving controller and filter histories.
 * @param[in,out] pstState Initialized loop with serialized access.
 * @param[out] pstOutput Separate next-sample result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS holdPllF64(f64PllState* pstState, f64PllOutput* pstOutput);

/*! @struct f64SrfPllConfig
 * @brief Positive-sequence phase detector settings in application input units.
 */
typedef struct
{
    f64PllConfig stLoop;    ///< Detector-independent loop tuning.
    double f64MinAmplitude; ///< Positive planar magnitude threshold; equality enables tracking.
} f64SrfPllConfig;

/*! @struct f64SrfPllState
 * @brief Configured SRF detector and owned phase loop.
 */
typedef struct
{
    f64SrfPllConfig stConfig; ///< Owned configuration for reset.
    f64PllState     stLoop;   ///< Phase trajectory and correction histories.
} f64SrfPllState;

/*! @struct f64SrfPllOutput
 * @brief Current detector-frame values and next-sample phase trajectory.
 */
typedef struct
{
    f64PllOutput stLoop; ///< Next-sample angle and bounded frequency.
    f64Rotating
             stSignal; ///< Current signal rotated using the entry phase; zero sequence preserved.
    uint16_t u16TrackingEnabled; ///< One when amplitude permits correction; not a lock indication.
} f64SrfPllOutput;

/*! @struct f64SogiPllConfig
 * @brief Single-channel orthogonal-signal and phase-loop configuration.
 */
typedef struct
{
    f64SrfPllConfig stSrf;    ///< Normalized detector and phase loop.
    double          f64GainK; ///< Positive SOGI damping gain.
} f64SogiPllConfig;

/*! @struct f64SogiPllState
 * @brief Optional single-channel SOGI and SRF-PLL composition.
 */
typedef struct
{
    f64SogiPllConfig stConfig; ///< Owned configuration for coordinated reset.
    f64SogiState     stSogi;   ///< Signal filter, retuned for the next sample.
    f64SrfPllState   stSrf;    ///< Normalized detector and loop state.
} f64SogiPllState;

/*! @struct f64SogiPllOutput
 * @brief Orthogonal current-sample signals and next-sample phase estimate.
 */
typedef struct
{
    f64SogiOutput   stSignal;   ///< In-phase alpha and lagging-quadrature beta.
    f64SrfPllOutput stTracking; ///< Current detector frame, next phase and amplitude gate.
} f64SogiPllOutput;

/*!
 * @fn initSrfPllF64
 * @brief Initialize configured detector and phase trajectory with cleared histories.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate detector and loop configuration, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initSrfPllF64(f64SrfPllState* pstState, const f64SrfPllConfig* pstConfig);

/*!
 * @fn resetSrfPllF64
 * @brief Restore configured initial phase/frequency and clear all histories together.
 * @param[in,out] pstState Initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSrfPllF64(f64SrfPllState* pstState);

/*!
 * @fn stepSrfPllF64
 * @brief Normalize the detector above its amplitude threshold; otherwise hold correction and
 * advance phase.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] pstInput Finite stationary input in consistent application units.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html srf_sogi_pll.svg "stepSrfPllF64"
 */
CONTROL_STATUS stepSrfPllF64(f64SrfPllState* pstState, const f64Stationary* pstInput,
                             f64SrfPllOutput* pstOutput);

/*!
 * @fn initSogiPllF64
 * @brief Initialize configured detector and phase trajectory with cleared histories.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate detector and loop configuration, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initSogiPllF64(f64SogiPllState* pstState, const f64SogiPllConfig* pstConfig);

/*!
 * @fn resetSogiPllF64
 * @brief Restore configured initial phase/frequency and clear all histories together.
 * @param[in,out] pstState Initialized composition; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetSogiPllF64(f64SogiPllState* pstState);

/*!
 * @fn stepSogiPllF64
 * @brief Normalize the detector above its amplitude threshold; otherwise hold correction and
 * advance phase.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] f64Input Finite single-channel sample; cosine input has zero phase at its positive
 * peak.
 * @param[out] pstOutput Separate result; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html srf_sogi_pll.svg "stepSogiPllF64"
 */
CONTROL_STATUS stepSogiPllF64(f64SogiPllState* pstState, double f64Input,
                              f64SogiPllOutput* pstOutput);

/*! @struct f64DsrfPllConfig
 * @brief Dual-frame sequence filtering and positive-sequence phase detector settings.
 */
typedef struct
{
    f64SrfPllConfig stSrf;      ///< Phase-loop tuning and positive amplitude threshold.
    double f64SequenceCutoffHz; ///< Positive common cutoff for four sequence LPFs, below Nyquist.
} f64DsrfPllConfig;

/*! @struct f64DsrfPllState
 * @brief Caller-owned dual-frame histories and basic phase loop.
 */
typedef struct
{
    f64DsrfPllConfig stConfig;    ///< Owned settings for coordinated reset.
    f64PllState      stLoop;      ///< Positive-sequence phase trajectory.
    f64Lpf1State     stPositiveD; ///< Filtered positive-frame direct component.
    f64Lpf1State     stPositiveQ; ///< Filtered positive-frame quadrature component.
    f64Lpf1State     stNegativeD; ///< Filtered negative-frame direct component.
    f64Lpf1State     stNegativeQ; ///< Filtered negative-frame quadrature component.
} f64DsrfPllState;

/*! @struct f64DsrfPllOutput
 * @brief Current raw, decoupled and filtered frame values with next-sample phase.
 */
typedef struct
{
    f64PllOutput stLoop;        ///< Next-sample phase and frequency.
    f64Rotating  stPositiveRaw; ///< Input rotated by minus the entry phase.
    f64Rotating  stNegativeRaw; ///< Input rotated by plus the entry phase.
    f64Rotating  stPositive; ///< Positive plane after subtracting the previous opposite estimate.
    f64Rotating  stNegative; ///< Negative plane after subtracting the previous opposite estimate.
    f64Rotating  stPositiveFiltered; ///< Updated positive d/q LPFs; zero sequence passes through.
    f64Rotating  stNegativeFiltered; ///< Updated negative d/q LPFs; zero sequence passes through.
    uint16_t     u16TrackingEnabled; ///< Amplitude gate only; not a lock/protection indication.
} f64DsrfPllOutput;

/*!
 * @fn initDsrfPllF64
 * @brief Initialize four zero sequence-filter histories and the configured phase trajectory.
 * @param[out] pstState Separate caller-owned state, preserved on failure.
 * @param[in] pstConfig Separate finite detector and loop settings, copied on success.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDsrfPllF64(f64DsrfPllState* pstState, const f64DsrfPllConfig* pstConfig);

/*!
 * @fn resetDsrfPllF64
 * @brief Clear all histories and restore the configured initial phase/frequency together.
 * @param[in,out] pstState Initialized composition, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetDsrfPllF64(f64DsrfPllState* pstState);

/*!
 * @fn stepDsrfPllF64
 * @brief Decouple with previous opposite-frame estimates, update four LPFs and advance the loop.
 * @param[in,out] pstState Initialized composition, updated transactionally.
 * @param[in] pstInput Finite stationary values in consistent application units.
 * @param[out] pstOutput Separate current frames and next phase; state/output preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html dsrf_pll.svg "stepDsrfPllF64"
 */
CONTROL_STATUS stepDsrfPllF64(f64DsrfPllState* pstState, const f64Stationary* pstInput,
                              f64DsrfPllOutput* pstOutput);

#endif // PELIB_ENABLE_F64

#endif // PELIB_PLL_H
