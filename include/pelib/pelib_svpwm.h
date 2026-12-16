/*!
 * @file pelib_svpwm.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Portable three-phase voltage modulation with explicit duty saturation.
 */

#ifndef PELIB_SVPWM_H
#define PELIB_SVPWM_H

// Standard library
#include <stdint.h>

// Library
#include "pelib_frame.h"

/*! @struct f32Duty3
 * @brief Normalized three-phase duties and an explicit radial-saturation indication.
 */
typedef struct
{
    float    f32A;         ///< Phase A duty in [0,1].
    float    f32B;         ///< Phase B duty in [0,1].
    float    f32C;         ///< Phase C duty in [0,1].
    uint16_t u16Saturated; ///< One if radial voltage scaling was required; otherwise zero.
} f32Duty3;

/*!
 * @fn spaceVectorStationaryF32
 * @brief Compute symmetric SVPWM with min/max common mode and one radial overmodulation scale.
 * @param[in] pstInput Finite stationary voltage values; common mode does not affect duties.
 * @param[in] f32DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties; zero vector is centered; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "spaceVectorStationaryF32"
 */
CONTROL_STATUS spaceVectorStationaryF32(const f32Stationary* pstInput, float f32DcLink,
                                        f32Duty3* pstOutput);

/*!
 * @fn spaceVectorRotatingF32
 * @brief Transform the complete d/q voltage vector before computing symmetric SVPWM.
 * @param[in] pstInput Finite rotating voltage values; common mode does not affect duties.
 * @param[in] f32AngleRad Finite rotating-frame angle in radians.
 * @param[in] f32DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "spaceVectorRotatingF32"
 */
CONTROL_STATUS spaceVectorRotatingF32(const f32Rotating* pstInput, float f32AngleRad,
                                      float f32DcLink, f32Duty3* pstOutput);

/*!
 * @fn thirdHarmonicInjectionF32
 * @brief Inject minus one-sixth cosine third harmonic, then scale all phases if a rail is exceeded.
 * @param[in] pstInput Finite stationary voltage vector defining fundamental magnitude and angle.
 * @param[in] f32DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties; zero vector is centered; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "thirdHarmonicInjectionF32"
 */
CONTROL_STATUS thirdHarmonicInjectionF32(const f32Stationary* pstInput, float f32DcLink,
                                         f32Duty3* pstOutput);

#if PELIB_ENABLE_F64

/*! @struct f64Duty3
 * @brief Normalized three-phase duties and an explicit radial-saturation indication.
 */
typedef struct
{
    double   f64A;         ///< Phase A duty in [0,1].
    double   f64B;         ///< Phase B duty in [0,1].
    double   f64C;         ///< Phase C duty in [0,1].
    uint16_t u16Saturated; ///< One if radial voltage scaling was required; otherwise zero.
} f64Duty3;

/*!
 * @fn spaceVectorStationaryF64
 * @brief Compute symmetric SVPWM with min/max common mode and one radial overmodulation scale.
 * @param[in] pstInput Finite stationary voltage values; common mode does not affect duties.
 * @param[in] f64DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties; zero vector is centered; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "spaceVectorStationaryF64"
 */
CONTROL_STATUS spaceVectorStationaryF64(const f64Stationary* pstInput, double f64DcLink,
                                        f64Duty3* pstOutput);

/*!
 * @fn spaceVectorRotatingF64
 * @brief Transform the complete d/q voltage vector before computing symmetric SVPWM.
 * @param[in] pstInput Finite rotating voltage values; common mode does not affect duties.
 * @param[in] f64AngleRad Finite rotating-frame angle in radians.
 * @param[in] f64DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "spaceVectorRotatingF64"
 */
CONTROL_STATUS spaceVectorRotatingF64(const f64Rotating* pstInput, double f64AngleRad,
                                      double f64DcLink, f64Duty3* pstOutput);

/*!
 * @fn thirdHarmonicInjectionF64
 * @brief Inject minus one-sixth cosine third harmonic, then scale all phases if a rail is exceeded.
 * @param[in] pstInput Finite stationary voltage vector defining fundamental magnitude and angle.
 * @param[in] f64DcLink Finite positive DC-link voltage in the same units.
 * @param[out] pstOutput Separate normalized duties; zero vector is centered; preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html svpwm.svg "thirdHarmonicInjectionF64"
 */
CONTROL_STATUS thirdHarmonicInjectionF64(const f64Stationary* pstInput, double f64DcLink,
                                         f64Duty3* pstOutput);

#endif // PELIB_ENABLE_F64

#endif // PELIB_SVPWM_H
