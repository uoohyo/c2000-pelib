/*!
 * @file control_status.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Common status values and numeric-format requirements for the C11 API.
 */

#ifndef CONTROL_STATUS_H
#define CONTROL_STATUS_H

// Standard library
#include <float.h>

#ifndef PELIB_ENABLE_F64
#define PELIB_ENABLE_F64 1 ///< Enable the binary64 public API; use the same setting in consumers.
#endif

_Static_assert(PELIB_ENABLE_F64 == 0 || PELIB_ENABLE_F64 == 1,
               "PELIB_ENABLE_F64 must be zero or one.");
_Static_assert(FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "The f32 API requires binary32 float precision and range.");
_Static_assert(DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024,
               "Coefficient design and the f64 API require binary64 double precision and range.");

/*!
 * @enum CONTROL_STATUS
 * @brief Result of a control operation; failures preserve state and outputs.
 */
typedef enum
{
    CONTROL_OK = 0,           ///< Success, including normal saturation.
    CONTROL_INVALID_ARGUMENT, ///< A pointer, input, or configuration is invalid.
    CONTROL_NUMERIC_ERROR     ///< A calculation or coefficient is not representable.
} CONTROL_STATUS;

#endif // CONTROL_STATUS_H
