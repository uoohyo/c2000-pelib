/*!
 * @file pelib_pid.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Pi object configuration and lifecycle.
 */

#ifndef PELIB_PID_H
#define PELIB_PID_H

// Library
#include "pelib_filter.h"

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

/*!
 * @struct f32PTermConfig
 * @brief Stateless proportional-term configuration.
 */
typedef struct
{
    float f32Kp; ///< Finite signed proportional gain.
} f32PTermConfig;

/*!
 * @struct f32ITermConfig
 * @brief Forward integral gain, sample period and independent bounds.
 */
typedef struct
{
    float f32Ki;            ///< Finite signed integral gain per second.
    float f32SampleTimeSec; ///< Finite positive sample period.
    float f32IntegralMin;   ///< Finite inclusive lower bound.
    float f32IntegralMax;   ///< Finite inclusive upper bound, at least the lower bound.
} f32ITermConfig;

/*!
 * @struct f32ITermState
 * @brief Owned configuration and bounded integral state.
 */
typedef struct
{
    f32ITermConfig stConfig;    ///< Owned configuration, changed only through the API.
    float          f32Integral; ///< Current integral; initialized to zero clamped to its bounds.
} f32ITermState;

/*!
 * @struct f32DTermConfig
 * @brief Physical derivative gain and optional exponential low-pass settings.
 */
typedef struct
{
    float    f32Kd; ///< Finite signed gain applied to the input difference divided by Ts.
    float    f32SampleTimeSec; ///< Finite positive sample period in seconds.
    uint16_t u16FilterEnabled; ///< Zero bypasses filtering; one enables filtering.
    float    f32CutoffHz;      ///< Finite positive cutoff below Nyquist; ignored when bypassed.
} f32DTermConfig;

/*!
 * @struct f32DTermState
 * @brief Independent derivative history and owned optional low-pass filter.
 */
typedef struct
{
    f32DTermConfig stConfig;         ///< Owned configuration.
    float          f32PreviousInput; ///< Previous derivative input; initially zero.
    f32Lpf1State   stFilter;         ///< Filter of the derivative, initially zero.
} f32DTermState;

/*!
 * @fn computePTermF32
 * @brief Compute Kp*error with no mutable state.
 * @param[in] pstConfig Finite signed gain.
 * @param[in] f32Error Finite error in application-defined units.
 * @param[out] pf32Output Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS computePTermF32(const f32PTermConfig* pstConfig, float f32Error, float* pf32Output);

/*!
 * @fn initITermF32
 * @brief Copy validated configuration and initialize I to zero clamped to its bounds.
 * @param[out] pstState Separate object storage, preserved on failure.
 * @param[in] pstConfig Finite signed gain, positive Ts and ordered integral bounds.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initITermF32(f32ITermState* pstState, const f32ITermConfig* pstConfig);

/*!
 * @fn resetITermF32
 * @brief Restore zero clamped to the configured integral bounds.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS resetITermF32(f32ITermState* pstState);

/*!
 * @fn seedITermF32
 * @brief Set a finite integral within its configured bounds.
 * @param[in,out] pstState Initialized object, preserved on failure.
 * @param[in] f32Integral Integral seed; out-of-bounds values are invalid.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedITermF32(f32ITermState* pstState, float f32Integral);

/*!
 * @fn stepITermF32
 * @brief Integrate Ki*Ts*error and clamp to the independent integral bounds.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Error Finite error.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepITermF32(f32ITermState* pstState, float f32Error, float* pf32Output);

/*!
 * @fn initDTermF32
 * @brief Copy validated configuration and clear previous input and filter history.
 * @param[out] pstState Separate object storage, preserved on failure.
 * @param[in] pstConfig Finite signed gain, positive Ts and optional valid LPF settings.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDTermF32(f32DTermState* pstState, const f32DTermConfig* pstConfig);

/*!
 * @fn resetDTermF32
 * @brief Restore a zero previous input and clear derivative-filter history.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS resetDTermF32(f32DTermState* pstState);

/*!
 * @fn seedDTermF32
 * @brief Set the previous input and clear derivative-filter history to avoid an initial kick.
 * @param[in,out] pstState Initialized object, preserved on failure.
 * @param[in] f32PreviousInput Finite previous derivative input.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedDTermF32(f32DTermState* pstState, float f32PreviousInput);

/*!
 * @fn stepDTermF32
 * @brief Compute Kd*(input-previous)/Ts and optionally low-pass the derivative.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Input Finite derivative input, such as error or negative measurement.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepDTermF32(f32DTermState* pstState, float f32Input, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @struct f64PTermConfig
 * @brief Stateless proportional-term configuration.
 */
typedef struct
{
    double f64Kp; ///< Finite signed proportional gain.
} f64PTermConfig;

/*!
 * @struct f64ITermConfig
 * @brief Forward integral gain, sample period and independent bounds.
 */
typedef struct
{
    double f64Ki;            ///< Finite signed integral gain per second.
    double f64SampleTimeSec; ///< Finite positive sample period.
    double f64IntegralMin;   ///< Finite inclusive lower bound.
    double f64IntegralMax;   ///< Finite inclusive upper bound, at least the lower bound.
} f64ITermConfig;

/*!
 * @struct f64ITermState
 * @brief Owned configuration and bounded integral state.
 */
typedef struct
{
    f64ITermConfig stConfig;    ///< Owned configuration, changed only through the API.
    double         f64Integral; ///< Current integral; initialized to zero clamped to its bounds.
} f64ITermState;

/*!
 * @struct f64DTermConfig
 * @brief Physical derivative gain and optional exponential low-pass settings.
 */
typedef struct
{
    double   f64Kd; ///< Finite signed gain applied to the input difference divided by Ts.
    double   f64SampleTimeSec; ///< Finite positive sample period in seconds.
    uint16_t u16FilterEnabled; ///< Zero bypasses filtering; one enables filtering.
    double   f64CutoffHz;      ///< Finite positive cutoff below Nyquist; ignored when bypassed.
} f64DTermConfig;

/*!
 * @struct f64DTermState
 * @brief Independent derivative history and owned optional low-pass filter.
 */
typedef struct
{
    f64DTermConfig stConfig;         ///< Owned configuration.
    double         f64PreviousInput; ///< Previous derivative input; initially zero.
    f64Lpf1State   stFilter;         ///< Filter of the derivative, initially zero.
} f64DTermState;

/*!
 * @fn computePTermF64
 * @brief Compute Kp*error with no mutable state.
 * @param[in] pstConfig Finite signed gain.
 * @param[in] f64Error Finite error in application-defined units.
 * @param[out] pf64Output Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS computePTermF64(const f64PTermConfig* pstConfig, double f64Error,
                               double* pf64Output);

/*!
 * @fn initITermF64
 * @brief Copy validated configuration and initialize I to zero clamped to its bounds.
 * @param[out] pstState Separate object storage, preserved on failure.
 * @param[in] pstConfig Finite signed gain, positive Ts and ordered integral bounds.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initITermF64(f64ITermState* pstState, const f64ITermConfig* pstConfig);

/*!
 * @fn resetITermF64
 * @brief Restore zero clamped to the configured integral bounds.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS resetITermF64(f64ITermState* pstState);

/*!
 * @fn seedITermF64
 * @brief Set a finite integral within its configured bounds.
 * @param[in,out] pstState Initialized object, preserved on failure.
 * @param[in] f64Integral Integral seed; out-of-bounds values are invalid.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedITermF64(f64ITermState* pstState, double f64Integral);

/*!
 * @fn stepITermF64
 * @brief Integrate Ki*Ts*error and clamp to the independent integral bounds.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Error Finite error.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepITermF64(f64ITermState* pstState, double f64Error, double* pf64Output);

/*!
 * @fn initDTermF64
 * @brief Copy validated configuration and clear previous input and filter history.
 * @param[out] pstState Separate object storage, preserved on failure.
 * @param[in] pstConfig Finite signed gain, positive Ts and optional valid LPF settings.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initDTermF64(f64DTermState* pstState, const f64DTermConfig* pstConfig);

/*!
 * @fn resetDTermF64
 * @brief Restore a zero previous input and clear derivative-filter history.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS resetDTermF64(f64DTermState* pstState);

/*!
 * @fn seedDTermF64
 * @brief Set the previous input and clear derivative-filter history to avoid an initial kick.
 * @param[in,out] pstState Initialized object, preserved on failure.
 * @param[in] f64PreviousInput Finite previous derivative input.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS seedDTermF64(f64DTermState* pstState, double f64PreviousInput);

/*!
 * @fn stepDTermF64
 * @brief Compute Kd*(input-previous)/Ts and optionally low-pass the derivative.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Input Finite derivative input, such as error or negative measurement.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS stepDTermF64(f64DTermState* pstState, double f64Input, double* pf64Output);

#endif // PELIB_ENABLE_F64

#endif // PELIB_PID_H
