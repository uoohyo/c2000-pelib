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

#endif // PELIB_ENABLE_F64

#endif // PELIB_PLL_H
