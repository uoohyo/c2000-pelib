/*!
 * @file pelib_pwm.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Portable timer counts and PWM value calculations.
 */

#ifndef PELIB_PWM_H
#define PELIB_PWM_H

// Standard library
#include <stdint.h>

// Library
#include "pelib_status.h"

/*!
 * @fn dutyToCompareF32
 * @brief Saturate duty and round to the nearest timer count, with half-count ties upward.
 * @param[in] f32Duty Finite normalized duty; values outside [0,1] saturate to the endpoints.
 * @param[in] u32Period Nonzero full-scale compare count; no device register offset is included.
 * @param[out] pu32Compare Separate result in [0,period], preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS dutyToCompareF32(float f32Duty, uint32_t u32Period, uint32_t* pu32Compare);

#if PELIB_ENABLE_F64

/*!
 * @fn dutyToCompareF64
 * @brief Saturate duty and round to the nearest timer count, with half-count ties upward.
 * @param[in] f64Duty Finite normalized duty; values outside [0,1] saturate to the endpoints.
 * @param[in] u32Period Nonzero full-scale compare count; no device register offset is included.
 * @param[out] pu32Compare Separate result in [0,period], preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 */
CONTROL_STATUS dutyToCompareF64(double f64Duty, uint32_t u32Period, uint32_t* pu32Compare);

#endif // PELIB_ENABLE_F64

#endif // PELIB_PWM_H
