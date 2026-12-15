/*!
 * @file control_loop.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Host-only synthetic sensor-to-duty demonstration.
 */

#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

// Library
#include "pelib/pelib_status.h"

/*!
 * @fn runControlLoopF32
 * @brief Process two 500-sample synthetic sensor ramps with a public-API reset between them.
 * @param[out] pf32FinalDuty Final dimensionless duty in [0, 0.95]; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS runControlLoopF32(float* pf32FinalDuty);

#endif // CONTROL_LOOP_H
