/*!
 * @file frequency_tracking.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Compose caller-owned orthogonal SOGI channels with one independent FLL.
 */

#ifndef FREQUENCY_TRACKING_H
#define FREQUENCY_TRACKING_H

// Library
#include "pelib/pelib_filter.h"

/*! @struct f32DualSogiOutput
 * @brief Two filtered signal pairs and their common estimated frequency.
 */
typedef struct
{
    f32SogiOutput     stAlphaSignal; ///< Alpha-axis in-phase and lagging quadrature, in pu.
    f32SogiOutput     stBetaSignal;  ///< Beta-axis in-phase and lagging quadrature, in pu.
    f32SequenceOutput stSequence;  ///< Independently extracted positive/negative stationary planes.
    f32FllOutput      stFrequency; ///< Common next-sample frequency.
} f32DualSogiOutput;

/*!
 * @fn stepDualSogiFllExampleF32
 * @brief Process two axes with mean detector products and commit all three objects together.
 * @param[in,out] pstAlpha Initialized independent alpha-axis SOGI.
 * @param[in,out] pstBeta Initialized independent beta-axis SOGI.
 * @param[in,out] pstFll Initialized independent FLL with the same sample period and initial
 * frequency.
 * @param[in] f32AlphaPu Finite stationary alpha sample in pu.
 * @param[in] f32BetaPu Finite stationary beta sample using the same pu base.
 * @param[out] pstOutput Separate output; all objects and output remain unchanged on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR.
 * All state and output storage must be distinct. Initialize or reset the three objects together;
 * restore both SOGI center frequencies to the FLL initial frequency when restarting adaptation.
 * The example uses public filtering, sequence extraction and frequency-tracking operations.
 */
CONTROL_STATUS stepDualSogiFllExampleF32(f32SogiState* pstAlpha, f32SogiState* pstBeta,
                                         f32FllState* pstFll, float f32AlphaPu, float f32BetaPu,
                                         f32DualSogiOutput* pstOutput);

#endif // FREQUENCY_TRACKING_H
