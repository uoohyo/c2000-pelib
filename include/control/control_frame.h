/*!
 * @file control_frame.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Amplitude-invariant Clarke and Park coordinate transforms.
 */

#ifndef CONTROL_FRAME_H
#define CONTROL_FRAME_H

// Library
#include "control_status.h"

/*! @struct f32ThreePhase
 * @brief Phase quantities in the same application-defined physical unit.
 */
typedef struct
{
    float f32A; ///< Phase A.
    float f32B; ///< Phase B, lagging A by 120 degrees for positive sequence.
    float f32C; ///< Phase C, leading A by 120 degrees for positive sequence.
} f32ThreePhase;

/*! @struct f32Stationary
 * @brief Amplitude-invariant stationary axes in the input physical unit.
 */
typedef struct
{
    float f32Alpha; ///< Alpha axis aligned with phase A.
    float f32Beta;  ///< Beta axis in the positive rotation direction.
    float f32Zero;  ///< Zero sequence, equal to the three-phase mean.
} f32Stationary;

/*! @struct f32Rotating
 * @brief Rotating axes in the input physical unit, with unchanged zero sequence.
 */
typedef struct
{
    float f32D;    ///< Direct axis at the supplied angle from alpha toward beta.
    float f32Q;    ///< Quadrature axis 90 degrees ahead of the direct axis.
    float f32Zero; ///< Zero sequence carried unchanged.
} f32Rotating;

/*!
 * @fn clarkeF32
 * @brief Apply amplitude-invariant Clarke: alpha=2/3*(a-b/2-c/2), beta=(b-c)/sqrt(3).
 * @param[in] pstInput Finite phase quantities.
 * @param[out] pstOutput Separate stationary result with zero=(a+b+c)/3.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS clarkeF32(const f32ThreePhase* pstInput, f32Stationary* pstOutput);

/*!
 * @fn inverseClarkeF32
 * @brief Recover all three phase quantities including common mode.
 * @param[in] pstInput Finite stationary quantities.
 * @param[out] pstOutput Separate three-phase result.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS inverseClarkeF32(const f32Stationary* pstInput, f32ThreePhase* pstOutput);

/*!
 * @fn parkF32
 * @brief Rotate by minus theta: d=alpha*cos(theta)+beta*sin(theta),
 * q=-alpha*sin(theta)+beta*cos(theta).
 * @param[in] pstInput Finite stationary quantities.
 * @param[in] f32AngleRad Finite angle in radians from alpha toward beta.
 * @param[out] pstOutput Separate rotating result; zero sequence unchanged.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS parkF32(const f32Stationary* pstInput, float f32AngleRad, f32Rotating* pstOutput);

/*!
 * @fn inverseParkF32
 * @brief Rotate by plus theta to recover stationary quantities.
 * @param[in] pstInput Finite rotating quantities.
 * @param[in] f32AngleRad Finite angle in radians from alpha toward beta.
 * @param[out] pstOutput Separate stationary result; zero sequence unchanged.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS inverseParkF32(const f32Rotating* pstInput, float f32AngleRad,
                              f32Stationary* pstOutput);

#endif // CONTROL_FRAME_H
