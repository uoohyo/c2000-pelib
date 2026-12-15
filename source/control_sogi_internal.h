/*!
 * @file control_sogi_internal.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Private coefficient update shared by SOGI and SOGI-FLL.
 */

#ifndef CONTROL_SOGI_INTERNAL_H
#define CONTROL_SOGI_INTERNAL_H

// Library
#include "control/control_sogi.h"

/*!
 * @fn updateSogiFrequencyF32
 * @brief Update center frequency and coefficients without clearing sample histories.
 * @param[in,out] pstState Initialized state; preserved on failure.
 * @param[in] f32FrequencyHz Finite positive center frequency below Nyquist.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS updateSogiFrequencyF32(f32SogiState* pstState, float f32FrequencyHz);

#endif // CONTROL_SOGI_INTERNAL_H
