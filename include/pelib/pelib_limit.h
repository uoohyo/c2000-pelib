/*!
 * @file pelib_limit.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Finite scalar limiting with explicit error reporting.
 */

#ifndef PELIB_LIMIT_H
#define PELIB_LIMIT_H

// Library
#include "pelib_status.h"

/*!
 * @fn limitF32
 * @brief Clamp a finite scalar to finite ordered bounds; equal bounds are valid.
 * @param[in] f32Input Input value in the same unit as the bounds.
 * @param[in] f32Min Inclusive lower bound.
 * @param[in] f32Max Inclusive upper bound.
 * @param[out] pf32Output Result; preserved on failure. Must not be NULL.
 * @return CONTROL_OK, or CONTROL_INVALID_ARGUMENT for invalid input or bounds.
 * @details
 * @image html limit.svg "limitF32"
 */
CONTROL_STATUS limitF32(float f32Input, float f32Min, float f32Max, float* pf32Output);

/*!
 * @fn limitUpperF32
 * @brief Apply one finite inclusive upper bound.
 * @param[in] f32Input Finite scalar.
 * @param[in] f32Max Finite upper bound in input units.
 * @param[out] pf32Output Result, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html limit.svg "limitUpperF32"
 */
CONTROL_STATUS limitUpperF32(float f32Input, float f32Max, float* pf32Output);

/*!
 * @fn limitLowerF32
 * @brief Apply one finite inclusive lower bound.
 * @param[in] f32Input Finite scalar.
 * @param[in] f32Min Finite lower bound in input units.
 * @param[out] pf32Output Result, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html limit.svg "limitLowerF32"
 */
CONTROL_STATUS limitLowerF32(float f32Input, float f32Min, float* pf32Output);

/*!
 * @fn wrapF32
 * @brief Wrap a finite scalar into [lower,upper) over any number of turns.
 * @param[in] f32Input Finite scalar; in-range inputs are returned unchanged.
 * @param[in] f32Lower Finite inclusive lower endpoint.
 * @param[in] f32Upper Finite exclusive upper endpoint, greater than lower.
 * @param[out] pf32Output Wrapped scalar, preserved on failure; a rounded upper endpoint maps to
 * lower.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unrepresentable width.
 * @details
 * @image html limit.svg "wrapF32"
 */
CONTROL_STATUS wrapF32(float f32Input, float f32Lower, float f32Upper, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @fn limitF64
 * @brief Clamp a finite scalar to finite ordered bounds; equal bounds are valid.
 * @param[in] f64Input Input value in the same unit as the bounds.
 * @param[in] f64Min Inclusive lower bound.
 * @param[in] f64Max Inclusive upper bound.
 * @param[out] pf64Output Result; preserved on failure. Must not be NULL.
 * @return CONTROL_OK, or CONTROL_INVALID_ARGUMENT for invalid input or bounds.
 * @details
 * @image html limit.svg "limitF64"
 */
CONTROL_STATUS limitF64(double f64Input, double f64Min, double f64Max, double* pf64Output);

/*!
 * @fn limitUpperF64
 * @brief Apply one finite inclusive upper bound.
 * @param[in] f64Input Finite scalar.
 * @param[in] f64Max Finite upper bound in input units.
 * @param[out] pf64Output Result, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html limit.svg "limitUpperF64"
 */
CONTROL_STATUS limitUpperF64(double f64Input, double f64Max, double* pf64Output);

/*!
 * @fn limitLowerF64
 * @brief Apply one finite inclusive lower bound.
 * @param[in] f64Input Finite scalar.
 * @param[in] f64Min Finite lower bound in input units.
 * @param[out] pf64Output Result, preserved on failure.
 * @return CONTROL_OK or CONTROL_INVALID_ARGUMENT.
 * @details
 * @image html limit.svg "limitLowerF64"
 */
CONTROL_STATUS limitLowerF64(double f64Input, double f64Min, double* pf64Output);

/*!
 * @fn wrapF64
 * @brief Wrap a finite scalar into [lower,upper) over any number of turns.
 * @param[in] f64Input Finite scalar; in-range inputs are returned unchanged.
 * @param[in] f64Lower Finite inclusive lower endpoint.
 * @param[in] f64Upper Finite exclusive upper endpoint, greater than lower.
 * @param[out] pf64Output Wrapped scalar, preserved on failure; a rounded upper endpoint maps to
 * lower.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR for unrepresentable width.
 * @details
 * @image html limit.svg "wrapF64"
 */
CONTROL_STATUS wrapF64(double f64Input, double f64Lower, double f64Upper, double* pf64Output);

#endif // PELIB_ENABLE_F64

#endif // PELIB_LIMIT_H
