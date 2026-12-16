/*!
 * @file pelib_pid.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Independent controller terms and P/PI/PD/PID compositions.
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
 * @details
 * @image html pi.svg "stepPiF32"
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
 * @details
 * @image html pid_terms.svg "computePTermF32"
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
 * @details
 * @image html pid_terms.svg "stepITermF32"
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
 * @details
 * @image html pid_terms.svg "stepDTermF32"
 */
CONTROL_STATUS stepDTermF32(f32DTermState* pstState, float f32Input, float* pf32Output);

/*!
 * @enum CONTROL_INTEGRAL_POLICY
 * @brief Integral behavior when a full controller reaches its final output bounds.
 */
typedef enum
{
    CONTROL_INTEGRAL_CLAMP = 0, ///< Clamp only to the independent integral bounds.
    CONTROL_INTEGRAL_CONDITIONAL =
        1 ///< Reject integral changes that push output farther into saturation.
} CONTROL_INTEGRAL_POLICY;

/*!
 * @struct f32CtrlOutputConfig
 * @brief Optional final controller output bounds.
 */
typedef struct
{
    uint16_t u16LimitEnabled; ///< Zero bypasses limiting; one enables finite ordered bounds.
    float    f32OutputMin;    ///< Inclusive lower output bound; ignored when limiting is disabled.
    float    f32OutputMax;    ///< Inclusive upper output bound; ignored when limiting is disabled.
} f32CtrlOutputConfig;

/*!
 * @struct f32PCtrlConfig
 * @brief Configuration for the P controller.
 */
typedef struct
{
    f32PTermConfig      stP;      ///< Proportional term.
    f32CtrlOutputConfig stOutput; ///< Final output limits, independent of term limits.
} f32PCtrlConfig;

/*!
 * @struct f32PCtrlState
 * @brief Independent P controller with transactional updates.
 */
typedef struct
{
    f32PCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
} f32PCtrlState;

/*!
 * @fn initPCtrlF32
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPCtrlF32(f32PCtrlState* pstState, const f32PCtrlConfig* pstConfig);

/*!
 * @fn resetPCtrlF32
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPCtrlF32(f32PCtrlState* pstState);

/*!
 * @fn stepPCtrlF32
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Error Finite proportional/integral error.
 * @param[in] f32Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f32Correction Finite additive correction before final limiting.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPCtrlF32"
 */
CONTROL_STATUS stepPCtrlF32(f32PCtrlState* pstState, float f32Error, float f32Gain,
                            float f32Correction, float* pf32Output);

/*!
 * @struct f32PiCtrlConfig
 * @brief Configuration for the PI controller.
 */
typedef struct
{
    f32PTermConfig          stP;             ///< Proportional term.
    f32ITermConfig          stI;             ///< Independent integral term and bounds.
    f32CtrlOutputConfig     stOutput;        ///< Final output limits, independent of term limits.
    CONTROL_INTEGRAL_POLICY eIntegralPolicy; ///< Integral-clamp or conditional-integration policy.
} f32PiCtrlConfig;

/*!
 * @struct f32PiCtrlState
 * @brief Independent PI controller with transactional updates.
 */
typedef struct
{
    f32PiCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f32ITermState   stI;      ///< Owned integral state.
} f32PiCtrlState;

/*!
 * @fn initPiCtrlF32
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPiCtrlF32(f32PiCtrlState* pstState, const f32PiCtrlConfig* pstConfig);

/*!
 * @fn resetPiCtrlF32
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPiCtrlF32(f32PiCtrlState* pstState);

/*!
 * @fn updatePiCtrlLimitsF32
 * @brief Update integral/output bounds atomically, retaining gains and clamping the current
 * integral.
 * @param[in,out] pstState Initialized controller; reset subsequently uses these updated limits.
 * @param[in] f32IntegralMin Finite inclusive lower integral bound.
 * @param[in] f32IntegralMax Finite inclusive upper integral bound, at least the lower bound.
 * @param[in] pstOutput Separate optional-output-limit configuration using the normal controller
 * contract.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT; failure preserves every field.
 */
CONTROL_STATUS updatePiCtrlLimitsF32(f32PiCtrlState* pstState, float f32IntegralMin,
                                     float f32IntegralMax, const f32CtrlOutputConfig* pstOutput);

/*!
 * @fn seedPiCtrlF32
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f32Integral Finite seed within the integral bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPiCtrlF32(f32PiCtrlState* pstState, float f32Integral);

/*!
 * @fn stepPiCtrlF32
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Error Finite proportional/integral error.
 * @param[in] f32Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f32Correction Finite additive correction before final limiting.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPiCtrlF32"
 */
CONTROL_STATUS stepPiCtrlF32(f32PiCtrlState* pstState, float f32Error, float f32Gain,
                             float f32Correction, float* pf32Output);

/*!
 * @struct f32PdCtrlConfig
 * @brief Configuration for the PD controller.
 */
typedef struct
{
    f32PTermConfig      stP;      ///< Proportional term.
    f32DTermConfig      stD;      ///< Derivative input gain and optional filter.
    f32CtrlOutputConfig stOutput; ///< Final output limits, independent of term limits.
} f32PdCtrlConfig;

/*!
 * @struct f32PdCtrlState
 * @brief Independent PD controller with transactional updates.
 */
typedef struct
{
    f32PdCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f32DTermState   stD;      ///< Owned derivative state.
} f32PdCtrlState;

/*!
 * @fn initPdCtrlF32
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPdCtrlF32(f32PdCtrlState* pstState, const f32PdCtrlConfig* pstConfig);

/*!
 * @fn resetPdCtrlF32
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPdCtrlF32(f32PdCtrlState* pstState);

/*!
 * @fn seedPdCtrlF32
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f32DerivativeInput Finite previous derivative input; derivative-filter history is
 * cleared.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPdCtrlF32(f32PdCtrlState* pstState, float f32DerivativeInput);

/*!
 * @fn stepPdCtrlF32
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Error Finite proportional/integral error.
 * @param[in] f32DerivativeInput Finite error or negative measurement for the derivative term.
 * @param[in] f32Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f32Correction Finite additive correction before final limiting.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPdCtrlF32"
 */
CONTROL_STATUS stepPdCtrlF32(f32PdCtrlState* pstState, float f32Error, float f32DerivativeInput,
                             float f32Gain, float f32Correction, float* pf32Output);

/*!
 * @struct f32PidCtrlConfig
 * @brief Configuration for the PID controller.
 */
typedef struct
{
    f32PTermConfig          stP;             ///< Proportional term.
    f32ITermConfig          stI;             ///< Independent integral term and bounds.
    f32DTermConfig          stD;             ///< Derivative input gain and optional filter.
    f32CtrlOutputConfig     stOutput;        ///< Final output limits, independent of term limits.
    CONTROL_INTEGRAL_POLICY eIntegralPolicy; ///< Integral-clamp or conditional-integration policy.
} f32PidCtrlConfig;

/*!
 * @struct f32PidCtrlState
 * @brief Independent PID controller with transactional updates.
 */
typedef struct
{
    f32PidCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f32ITermState    stI;      ///< Owned integral state.
    f32DTermState    stD;      ///< Owned derivative state.
} f32PidCtrlState;

/*!
 * @fn initPidCtrlF32
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPidCtrlF32(f32PidCtrlState* pstState, const f32PidCtrlConfig* pstConfig);

/*!
 * @fn resetPidCtrlF32
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPidCtrlF32(f32PidCtrlState* pstState);

/*!
 * @fn seedPidCtrlF32
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f32Integral Finite seed within the integral bounds.
 * @param[in] f32DerivativeInput Finite previous derivative input; derivative-filter history is
 * cleared.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPidCtrlF32(f32PidCtrlState* pstState, float f32Integral,
                              float f32DerivativeInput);

/*!
 * @fn stepPidCtrlF32
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f32Error Finite proportional/integral error.
 * @param[in] f32DerivativeInput Finite error or negative measurement for the derivative term.
 * @param[in] f32Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f32Correction Finite additive correction before final limiting.
 * @param[out] pf32Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPidCtrlF32"
 */
CONTROL_STATUS stepPidCtrlF32(f32PidCtrlState* pstState, float f32Error, float f32DerivativeInput,
                              float f32Gain, float f32Correction, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @struct f64PiConfig
 * @brief Pi config; fields are managed by the public API after init.
 */
typedef struct
{
    double f64Kp;            ///< Nonnegative proportional gain.
    double f64Ki;            ///< Nonnegative integral gain per second.
    double f64SampleTimeSec; ///< Positive sample period in seconds.
    double f64OutputMin;     ///< Finite lower output bound, at most zero.
    double f64OutputMax;     ///< Finite upper output bound, at least zero.
} f64PiConfig;

/*!
 * @struct f64PiState
 * @brief Pi state; fields are managed by the public API after init.
 */
typedef struct
{
    f64PiConfig stConfig;    ///< Owned configuration copy.
    double      f64Integral; ///< Integral state; initially zero.
} f64PiState;

/*!
 * @fn initPiF64
 * @brief Validate and copy configuration, then clear state. Failure preserves the object.
 * @param[out] pstState Caller-owned object; must not overlap configuration or outputs.
 * @param[in] pstConfig Finite configuration, copied during this call.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS initPiF64(f64PiState* pstState, const f64PiConfig* pstConfig);

/*!
 * @fn resetPiF64
 * @brief Clear accumulated state to zero while retaining configuration.
 * @param[in,out] pstState Successfully initialized object.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT for NULL.
 */
CONTROL_STATUS resetPiF64(f64PiState* pstState);

/*!
 * @fn stepPiF64
 * @brief Process one sample. Failure preserves the complete object and output.
 * @param[in,out] pstState Initialized object; no concurrent access or direct field changes.
 * @param[in] f64Error Finite error value in application-defined units.
 * @param[out] pf64Output Output, separate from state storage; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR on overflow.
 * @details
 * @image html pi.svg "stepPiF64"
 */
CONTROL_STATUS stepPiF64(f64PiState* pstState, double f64Error, double* pf64Output);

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
 * @details
 * @image html pid_terms.svg "computePTermF64"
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
 * @details
 * @image html pid_terms.svg "stepITermF64"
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
 * @details
 * @image html pid_terms.svg "stepDTermF64"
 */
CONTROL_STATUS stepDTermF64(f64DTermState* pstState, double f64Input, double* pf64Output);

/*!
 * @struct f64CtrlOutputConfig
 * @brief Optional final controller output bounds.
 */
typedef struct
{
    uint16_t u16LimitEnabled; ///< Zero bypasses limiting; one enables finite ordered bounds.
    double   f64OutputMin;    ///< Inclusive lower output bound; ignored when limiting is disabled.
    double   f64OutputMax;    ///< Inclusive upper output bound; ignored when limiting is disabled.
} f64CtrlOutputConfig;

/*!
 * @struct f64PCtrlConfig
 * @brief Configuration for the P controller.
 */
typedef struct
{
    f64PTermConfig      stP;      ///< Proportional term.
    f64CtrlOutputConfig stOutput; ///< Final output limits, independent of term limits.
} f64PCtrlConfig;

/*!
 * @struct f64PCtrlState
 * @brief Independent P controller with transactional updates.
 */
typedef struct
{
    f64PCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
} f64PCtrlState;

/*!
 * @fn initPCtrlF64
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPCtrlF64(f64PCtrlState* pstState, const f64PCtrlConfig* pstConfig);

/*!
 * @fn resetPCtrlF64
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPCtrlF64(f64PCtrlState* pstState);

/*!
 * @fn stepPCtrlF64
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Error Finite proportional/integral error.
 * @param[in] f64Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f64Correction Finite additive correction before final limiting.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPCtrlF64"
 */
CONTROL_STATUS stepPCtrlF64(f64PCtrlState* pstState, double f64Error, double f64Gain,
                            double f64Correction, double* pf64Output);

/*!
 * @struct f64PiCtrlConfig
 * @brief Configuration for the PI controller.
 */
typedef struct
{
    f64PTermConfig          stP;             ///< Proportional term.
    f64ITermConfig          stI;             ///< Independent integral term and bounds.
    f64CtrlOutputConfig     stOutput;        ///< Final output limits, independent of term limits.
    CONTROL_INTEGRAL_POLICY eIntegralPolicy; ///< Integral-clamp or conditional-integration policy.
} f64PiCtrlConfig;

/*!
 * @struct f64PiCtrlState
 * @brief Independent PI controller with transactional updates.
 */
typedef struct
{
    f64PiCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f64ITermState   stI;      ///< Owned integral state.
} f64PiCtrlState;

/*!
 * @fn initPiCtrlF64
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPiCtrlF64(f64PiCtrlState* pstState, const f64PiCtrlConfig* pstConfig);

/*!
 * @fn resetPiCtrlF64
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPiCtrlF64(f64PiCtrlState* pstState);

/*!
 * @fn updatePiCtrlLimitsF64
 * @brief Update integral/output bounds atomically, retaining gains and clamping the current
 * integral.
 * @param[in,out] pstState Initialized controller; reset subsequently uses these updated limits.
 * @param[in] f64IntegralMin Finite inclusive lower integral bound.
 * @param[in] f64IntegralMax Finite inclusive upper integral bound, at least the lower bound.
 * @param[in] pstOutput Separate optional-output-limit configuration using the normal controller
 * contract.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT; failure preserves every field.
 */
CONTROL_STATUS updatePiCtrlLimitsF64(f64PiCtrlState* pstState, double f64IntegralMin,
                                     double f64IntegralMax, const f64CtrlOutputConfig* pstOutput);

/*!
 * @fn seedPiCtrlF64
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f64Integral Finite seed within the integral bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPiCtrlF64(f64PiCtrlState* pstState, double f64Integral);

/*!
 * @fn stepPiCtrlF64
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Error Finite proportional/integral error.
 * @param[in] f64Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f64Correction Finite additive correction before final limiting.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPiCtrlF64"
 */
CONTROL_STATUS stepPiCtrlF64(f64PiCtrlState* pstState, double f64Error, double f64Gain,
                             double f64Correction, double* pf64Output);

/*!
 * @struct f64PdCtrlConfig
 * @brief Configuration for the PD controller.
 */
typedef struct
{
    f64PTermConfig      stP;      ///< Proportional term.
    f64DTermConfig      stD;      ///< Derivative input gain and optional filter.
    f64CtrlOutputConfig stOutput; ///< Final output limits, independent of term limits.
} f64PdCtrlConfig;

/*!
 * @struct f64PdCtrlState
 * @brief Independent PD controller with transactional updates.
 */
typedef struct
{
    f64PdCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f64DTermState   stD;      ///< Owned derivative state.
} f64PdCtrlState;

/*!
 * @fn initPdCtrlF64
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPdCtrlF64(f64PdCtrlState* pstState, const f64PdCtrlConfig* pstConfig);

/*!
 * @fn resetPdCtrlF64
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPdCtrlF64(f64PdCtrlState* pstState);

/*!
 * @fn seedPdCtrlF64
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f64DerivativeInput Finite previous derivative input; derivative-filter history is
 * cleared.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPdCtrlF64(f64PdCtrlState* pstState, double f64DerivativeInput);

/*!
 * @fn stepPdCtrlF64
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Error Finite proportional/integral error.
 * @param[in] f64DerivativeInput Finite error or negative measurement for the derivative term.
 * @param[in] f64Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f64Correction Finite additive correction before final limiting.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPdCtrlF64"
 */
CONTROL_STATUS stepPdCtrlF64(f64PdCtrlState* pstState, double f64Error, double f64DerivativeInput,
                             double f64Gain, double f64Correction, double* pf64Output);

/*!
 * @struct f64PidCtrlConfig
 * @brief Configuration for the PID controller.
 */
typedef struct
{
    f64PTermConfig          stP;             ///< Proportional term.
    f64ITermConfig          stI;             ///< Independent integral term and bounds.
    f64DTermConfig          stD;             ///< Derivative input gain and optional filter.
    f64CtrlOutputConfig     stOutput;        ///< Final output limits, independent of term limits.
    CONTROL_INTEGRAL_POLICY eIntegralPolicy; ///< Integral-clamp or conditional-integration policy.
} f64PidCtrlConfig;

/*!
 * @struct f64PidCtrlState
 * @brief Independent PID controller with transactional updates.
 */
typedef struct
{
    f64PidCtrlConfig stConfig; ///< Owned configuration; modify only through the API.
    f64ITermState    stI;      ///< Owned integral state.
    f64DTermState    stD;      ///< Owned derivative state.
} f64PidCtrlState;

/*!
 * @fn initPidCtrlF64
 * @brief Validate configuration and initialize every term; failure preserves state.
 * @param[out] pstState Separate caller-owned object.
 * @param[in] pstConfig Term configuration and optional output bounds.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS initPidCtrlF64(f64PidCtrlState* pstState, const f64PidCtrlConfig* pstConfig);

/*!
 * @fn resetPidCtrlF64
 * @brief Restore configured term initialization and retain configuration.
 * @param[in,out] pstState Initialized object with serialized access.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS resetPidCtrlF64(f64PidCtrlState* pstState);

/*!
 * @fn seedPidCtrlF64
 * @brief Seed applicable term histories atomically.
 * @param[in,out] pstState Initialized object; all state is preserved on failure.
 * @param[in] f64Integral Finite seed within the integral bounds.
 * @param[in] f64DerivativeInput Finite previous derivative input; derivative-filter history is
 * cleared.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS seedPidCtrlF64(f64PidCtrlState* pstState, double f64Integral,
                              double f64DerivativeInput);

/*!
 * @fn stepPidCtrlF64
 * @brief Evaluate applicable terms, apply gain/correction and enforce final output limits.
 * @param[in,out] pstState Initialized object with serialized access.
 * @param[in] f64Error Finite proportional/integral error.
 * @param[in] f64DerivativeInput Finite error or negative measurement for the derivative term.
 * @param[in] f64Gain Finite signed or zero multiplier after the term sum.
 * @param[in] f64Correction Finite additive correction before final limiting.
 * @param[out] pf64Output Separate result storage; state and output are preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html pid.svg "stepPidCtrlF64"
 */
CONTROL_STATUS stepPidCtrlF64(f64PidCtrlState* pstState, double f64Error, double f64DerivativeInput,
                              double f64Gain, double f64Correction, double* pf64Output);

#endif // PELIB_ENABLE_F64

#endif // PELIB_PID_H
