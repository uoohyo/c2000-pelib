/*!
 * @file control_status.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Common status values and binary32 requirements for the C11 API.
 */

#ifndef CONTROL_STATUS_H
#define CONTROL_STATUS_H

// Standard library
#include <float.h>

_Static_assert(FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "The f32 API requires binary32 float precision and range.");

/*!
 * @enum CONTROL_STATUS
 * @brief Result of a control operation; failures preserve state and outputs.
 */
typedef enum
{
    CONTROL_OK = 0,           ///< The operation completed, including normal saturation.
    CONTROL_INVALID_ARGUMENT, ///< A pointer, input, or configuration is invalid.
    CONTROL_NUMERIC_ERROR     ///< A calculation or coefficient is not representable.
} CONTROL_STATUS;

#endif // CONTROL_STATUS_H
