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
 */
CONTROL_STATUS limitF32(float f32Input, float f32Min, float f32Max, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @fn limitF64
 * @brief Clamp a finite scalar to finite ordered bounds; equal bounds are valid.
 * @param[in] f64Input Input value in the same unit as the bounds.
 * @param[in] f64Min Inclusive lower bound.
 * @param[in] f64Max Inclusive upper bound.
 * @param[out] pf64Output Result; preserved on failure. Must not be NULL.
 * @return CONTROL_OK, or CONTROL_INVALID_ARGUMENT for invalid input or bounds.
 */
CONTROL_STATUS limitF64(double f64Input, double f64Min, double f64Max, double* pf64Output);

#endif // PELIB_ENABLE_F64

#endif // PELIB_LIMIT_H
