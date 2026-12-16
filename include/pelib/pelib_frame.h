/*!
 * @file pelib_frame.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Phase, line and rotating coordinates with reusable numerical operations.
 */

#ifndef PELIB_FRAME_H
#define PELIB_FRAME_H

// Library
#include "pelib_status.h"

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
 * @details
 * @image html frame.svg "clarkeF32"
 */
CONTROL_STATUS clarkeF32(const f32ThreePhase* pstInput, f32Stationary* pstOutput);

/*!
 * @fn inverseClarkeF32
 * @brief Recover all three phase quantities including common mode.
 * @param[in] pstInput Finite stationary quantities.
 * @param[out] pstOutput Separate three-phase result.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "inverseClarkeF32"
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
 * @details
 * @image html frame.svg "parkF32"
 */
CONTROL_STATUS parkF32(const f32Stationary* pstInput, float f32AngleRad, f32Rotating* pstOutput);

/*!
 * @fn inverseParkF32
 * @brief Rotate by plus theta to recover stationary quantities.
 * @param[in] pstInput Finite rotating quantities.
 * @param[in] f32AngleRad Finite angle in radians from alpha toward beta.
 * @param[out] pstOutput Separate stationary result; zero sequence unchanged.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "inverseParkF32"
 */
CONTROL_STATUS inverseParkF32(const f32Rotating* pstInput, float f32AngleRad,
                              f32Stationary* pstOutput);

/*! @struct f32Line
 * @brief Ordered line differences in the same physical unit.
 */
typedef struct
{
    float f32Ab; ///< Phase A minus B.
    float f32Bc; ///< Phase B minus C.
    float f32Ca; ///< Phase C minus A.
} f32Line;

/*! @struct f32SinCos
 * @brief Reusable sine/cosine coefficients; the zero-angle pair is {0,1}.
 */
typedef struct
{
    float f32Sin; ///< Sine coefficient.
    float f32Cos; ///< Cosine coefficient.
} f32SinCos;

/*!
 * @fn phaseToLineF32
 * @brief Compute ab=a-b, bc=b-c and ca=c-a.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS phaseToLineF32(const f32ThreePhase* pstInput, f32Line* pstOutput);

/*!
 * @fn lineToPhaseF32
 * @brief Reconstruct zero-common-mode phases; require abs(ab+bc+ca)/maxAbs <= 8*FLT_EPSILON.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS lineToPhaseF32(const f32Line* pstInput, f32ThreePhase* pstOutput);

/*!
 * @fn twoLineToPhaseF32
 * @brief Reconstruct zero-common-mode phases from ab and bc without storing the third line.
 * @param[in] f32Ab Finite phase A minus B.
 * @param[in] f32Bc Finite phase B minus C.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS twoLineToPhaseF32(float f32Ab, float f32Bc, f32ThreePhase* pstOutput);

/*!
 * @fn twoLineToStationaryF32
 * @brief Compute zero-common-mode stationary axes from ab and bc.
 * @param[in] f32Ab Finite phase A minus B.
 * @param[in] f32Bc Finite phase B minus C.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS twoLineToStationaryF32(float f32Ab, float f32Bc, f32Stationary* pstOutput);

/*!
 * @fn magnitudeStationaryF32
 * @brief Return hypot(alpha,beta), excluding zero sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pf32Output Separate magnitude result, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS magnitudeStationaryF32(const f32Stationary* pstInput, float* pf32Output);

/*!
 * @fn normalizeStationaryF32
 * @brief Divide all three components by planar magnitude using scaled arithmetic; reject a zero
 * plane.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS normalizeStationaryF32(const f32Stationary* pstInput, f32Stationary* pstOutput);

/*!
 * @fn magnitudeRotatingF32
 * @brief Return hypot(d,q), excluding zero sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pf32Output Separate magnitude result, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS magnitudeRotatingF32(const f32Rotating* pstInput, float* pf32Output);

/*!
 * @fn normalizeRotatingF32
 * @brief Divide all three components by planar magnitude using scaled arithmetic; reject a zero
 * plane.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS normalizeRotatingF32(const f32Rotating* pstInput, f32Rotating* pstOutput);

/*!
 * @fn parkSinCosF32
 * @brief Apply Park using supplied finite coefficients; zero sequence passes through.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstSinCos Finite sine/cosine coefficients; use a unit pair for a pure rotation.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS parkSinCosF32(const f32Stationary* pstInput, const f32SinCos* pstSinCos,
                             f32Rotating* pstOutput);

/*!
 * @fn inverseParkSinCosF32
 * @brief Apply the transpose Park matrix; it is an inverse for a unit sine/cosine pair.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstSinCos Finite sine/cosine coefficients; use a unit pair for a pure rotation.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS inverseParkSinCosF32(const f32Rotating* pstInput, const f32SinCos* pstSinCos,
                                    f32Stationary* pstOutput);

/*!
 * @fn parkNegativeF32
 * @brief Rotate stationary axes by plus theta for a negative-sequence frame.
 * @param[in] pstInput Finite input quantities.
 * @param[in] f32AngleRad Finite positive-frame angle in radians.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS parkNegativeF32(const f32Stationary* pstInput, float f32AngleRad,
                               f32Rotating* pstOutput);

/*!
 * @fn inverseParkNegativeF32
 * @brief Rotate negative-sequence axes by minus theta to stationary axes.
 * @param[in] pstInput Finite input quantities.
 * @param[in] f32AngleRad Finite positive-frame angle in radians.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS inverseParkNegativeF32(const f32Rotating* pstInput, float f32AngleRad,
                                      f32Stationary* pstOutput);

/*!
 * @fn decoupleRotatingSinCosF32
 * @brief Subtract opposite-frame leakage using reusable relative-angle coefficients.
 * @param[in] pstInput Finite measured frame; its zero sequence is preserved.
 * @param[in] pstOpposite Finite opposite-frame estimate; filtering is external.
 * @param[in] pstRelative Finite sine/cosine of target angle minus source angle; a unit pair gives a
 * pure rotation.
 * @param[out] pstOutput Separate decoupled frame, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS decoupleRotatingSinCosF32(const f32Rotating* pstInput,
                                         const f32Rotating* pstOpposite,
                                         const f32SinCos* pstRelative, f32Rotating* pstOutput);

/*!
 * @fn decoupleRotatingF32
 * @brief Subtract the opposite-frame plane rotated by minus the relative angle; preserve input zero
 * sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstOpposite Finite opposite-frame estimate; filtering and state are external.
 * @param[in] f32RelativeAngleRad Target-frame angle minus source-frame angle; normally plus/minus
 * twice the positive angle.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS decoupleRotatingF32(const f32Rotating* pstInput, const f32Rotating* pstOpposite,
                                   float f32RelativeAngleRad, f32Rotating* pstOutput);

/*! @struct f32Angle
 * @brief Phase angle and angular speed; {0} is a valid stationary zero-angle value.
 */
typedef struct
{
    float f32Rad;       ///< Finite angle in radians.
    float f32RadPerSec; ///< Finite signed angular speed in radians per second.
} f32Angle;

/*!
 * @fn stepAngleF32
 * @brief Advance by omega*Ts and wrap into [0,2*pi); angular speed is unchanged.
 * @param[in] pstInput Finite angle and angular speed.
 * @param[in] f32SampleTimeSec Finite positive sample period.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html frame.svg "stepAngleF32"
 */
CONTROL_STATUS stepAngleF32(const f32Angle* pstInput, float f32SampleTimeSec, f32Angle* pstOutput);

/*!
 * @fn compensateAngleF32
 * @brief Add speed and phase corrections, wrapping the corrected phase into [0,2*pi).
 * @param[in] pstInput Finite angle and angular speed.
 * @param[in] f32SpeedCorrectionRadSec Finite additive angular-speed correction.
 * @param[in] f32AngleCorrectionRad Finite additive phase correction.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS compensateAngleF32(const f32Angle* pstInput, float f32SpeedCorrectionRadSec,
                                  float f32AngleCorrectionRad, f32Angle* pstOutput);

/*!
 * @fn foldAngleHalfRangeF32
 * @brief Fold angle modulo pi into [0,pi); angular speed is unchanged.
 * @param[in] pstInput Finite angle and angular speed.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS foldAngleHalfRangeF32(const f32Angle* pstInput, f32Angle* pstOutput);

/*!
 * @fn trigonometricF32
 * @brief Compute a reusable sine/cosine pair for the supplied angle.
 * @param[in] f32AngleRad Finite angle in radians; argument reduction follows the math library.
 * @param[out] pstOutput Separate sine/cosine pair, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS trigonometricF32(float f32AngleRad, f32SinCos* pstOutput);

/*!
 * @fn trigonometricDoubleAngleF32
 * @brief Compute sin(2*angle) and cos(2*angle) without overflowing twice the input angle.
 * @param[in] f32AngleRad Finite angle in radians.
 * @param[out] pstOutput Separate sine/cosine pair, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS trigonometricDoubleAngleF32(float f32AngleRad, f32SinCos* pstOutput);

#if PELIB_ENABLE_F64

/*! @struct f64ThreePhase
 * @brief Phase quantities in the same application-defined physical unit.
 */
typedef struct
{
    double f64A; ///< Phase A.
    double f64B; ///< Phase B, lagging A by 120 degrees for positive sequence.
    double f64C; ///< Phase C, leading A by 120 degrees for positive sequence.
} f64ThreePhase;

/*! @struct f64Stationary
 * @brief Amplitude-invariant stationary axes in the input physical unit.
 */
typedef struct
{
    double f64Alpha; ///< Alpha axis aligned with phase A.
    double f64Beta;  ///< Beta axis in the positive rotation direction.
    double f64Zero;  ///< Zero sequence, equal to the three-phase mean.
} f64Stationary;

/*! @struct f64Rotating
 * @brief Rotating axes in the input physical unit, with unchanged zero sequence.
 */
typedef struct
{
    double f64D;    ///< Direct axis at the supplied angle from alpha toward beta.
    double f64Q;    ///< Quadrature axis 90 degrees ahead of the direct axis.
    double f64Zero; ///< Zero sequence carried unchanged.
} f64Rotating;

/*!
 * @fn clarkeF64
 * @brief Apply amplitude-invariant Clarke: alpha=2/3*(a-b/2-c/2), beta=(b-c)/sqrt(3).
 * @param[in] pstInput Finite phase quantities.
 * @param[out] pstOutput Separate stationary result with zero=(a+b+c)/3.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "clarkeF64"
 */
CONTROL_STATUS clarkeF64(const f64ThreePhase* pstInput, f64Stationary* pstOutput);

/*!
 * @fn inverseClarkeF64
 * @brief Recover all three phase quantities including common mode.
 * @param[in] pstInput Finite stationary quantities.
 * @param[out] pstOutput Separate three-phase result.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "inverseClarkeF64"
 */
CONTROL_STATUS inverseClarkeF64(const f64Stationary* pstInput, f64ThreePhase* pstOutput);

/*!
 * @fn parkF64
 * @brief Rotate by minus theta: d=alpha*cos(theta)+beta*sin(theta),
 * q=-alpha*sin(theta)+beta*cos(theta).
 * @param[in] pstInput Finite stationary quantities.
 * @param[in] f64AngleRad Finite angle in radians from alpha toward beta.
 * @param[out] pstOutput Separate rotating result; zero sequence unchanged.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "parkF64"
 */
CONTROL_STATUS parkF64(const f64Stationary* pstInput, double f64AngleRad, f64Rotating* pstOutput);

/*!
 * @fn inverseParkF64
 * @brief Rotate by plus theta to recover stationary quantities.
 * @param[in] pstInput Finite rotating quantities.
 * @param[in] f64AngleRad Finite angle in radians from alpha toward beta.
 * @param[out] pstOutput Separate stationary result; zero sequence unchanged.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT, or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html frame.svg "inverseParkF64"
 */
CONTROL_STATUS inverseParkF64(const f64Rotating* pstInput, double f64AngleRad,
                              f64Stationary* pstOutput);

/*! @struct f64Line
 * @brief Ordered line differences in the same physical unit.
 */
typedef struct
{
    double f64Ab; ///< Phase A minus B.
    double f64Bc; ///< Phase B minus C.
    double f64Ca; ///< Phase C minus A.
} f64Line;

/*! @struct f64SinCos
 * @brief Reusable sine/cosine coefficients; the zero-angle pair is {0,1}.
 */
typedef struct
{
    double f64Sin; ///< Sine coefficient.
    double f64Cos; ///< Cosine coefficient.
} f64SinCos;

/*!
 * @fn phaseToLineF64
 * @brief Compute ab=a-b, bc=b-c and ca=c-a.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS phaseToLineF64(const f64ThreePhase* pstInput, f64Line* pstOutput);

/*!
 * @fn lineToPhaseF64
 * @brief Reconstruct zero-common-mode phases; require abs(ab+bc+ca)/maxAbs <= 8*DBL_EPSILON.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS lineToPhaseF64(const f64Line* pstInput, f64ThreePhase* pstOutput);

/*!
 * @fn twoLineToPhaseF64
 * @brief Reconstruct zero-common-mode phases from ab and bc without storing the third line.
 * @param[in] f64Ab Finite phase A minus B.
 * @param[in] f64Bc Finite phase B minus C.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS twoLineToPhaseF64(double f64Ab, double f64Bc, f64ThreePhase* pstOutput);

/*!
 * @fn twoLineToStationaryF64
 * @brief Compute zero-common-mode stationary axes from ab and bc.
 * @param[in] f64Ab Finite phase A minus B.
 * @param[in] f64Bc Finite phase B minus C.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS twoLineToStationaryF64(double f64Ab, double f64Bc, f64Stationary* pstOutput);

/*!
 * @fn magnitudeStationaryF64
 * @brief Return hypot(alpha,beta), excluding zero sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pf64Output Separate magnitude result, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS magnitudeStationaryF64(const f64Stationary* pstInput, double* pf64Output);

/*!
 * @fn normalizeStationaryF64
 * @brief Divide all three components by planar magnitude using scaled arithmetic; reject a zero
 * plane.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS normalizeStationaryF64(const f64Stationary* pstInput, f64Stationary* pstOutput);

/*!
 * @fn magnitudeRotatingF64
 * @brief Return hypot(d,q), excluding zero sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pf64Output Separate magnitude result, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS magnitudeRotatingF64(const f64Rotating* pstInput, double* pf64Output);

/*!
 * @fn normalizeRotatingF64
 * @brief Divide all three components by planar magnitude using scaled arithmetic; reject a zero
 * plane.
 * @param[in] pstInput Finite input quantities.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS normalizeRotatingF64(const f64Rotating* pstInput, f64Rotating* pstOutput);

/*!
 * @fn parkSinCosF64
 * @brief Apply Park using supplied finite coefficients; zero sequence passes through.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstSinCos Finite sine/cosine coefficients; use a unit pair for a pure rotation.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS parkSinCosF64(const f64Stationary* pstInput, const f64SinCos* pstSinCos,
                             f64Rotating* pstOutput);

/*!
 * @fn inverseParkSinCosF64
 * @brief Apply the transpose Park matrix; it is an inverse for a unit sine/cosine pair.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstSinCos Finite sine/cosine coefficients; use a unit pair for a pure rotation.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS inverseParkSinCosF64(const f64Rotating* pstInput, const f64SinCos* pstSinCos,
                                    f64Stationary* pstOutput);

/*!
 * @fn parkNegativeF64
 * @brief Rotate stationary axes by plus theta for a negative-sequence frame.
 * @param[in] pstInput Finite input quantities.
 * @param[in] f64AngleRad Finite positive-frame angle in radians.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS parkNegativeF64(const f64Stationary* pstInput, double f64AngleRad,
                               f64Rotating* pstOutput);

/*!
 * @fn inverseParkNegativeF64
 * @brief Rotate negative-sequence axes by minus theta to stationary axes.
 * @param[in] pstInput Finite input quantities.
 * @param[in] f64AngleRad Finite positive-frame angle in radians.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS inverseParkNegativeF64(const f64Rotating* pstInput, double f64AngleRad,
                                      f64Stationary* pstOutput);

/*!
 * @fn decoupleRotatingSinCosF64
 * @brief Subtract opposite-frame leakage using reusable relative-angle coefficients.
 * @param[in] pstInput Finite measured frame; its zero sequence is preserved.
 * @param[in] pstOpposite Finite opposite-frame estimate; filtering is external.
 * @param[in] pstRelative Finite sine/cosine of target angle minus source angle; a unit pair gives a
 * pure rotation.
 * @param[out] pstOutput Separate decoupled frame, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS decoupleRotatingSinCosF64(const f64Rotating* pstInput,
                                         const f64Rotating* pstOpposite,
                                         const f64SinCos* pstRelative, f64Rotating* pstOutput);

/*!
 * @fn decoupleRotatingF64
 * @brief Subtract the opposite-frame plane rotated by minus the relative angle; preserve input zero
 * sequence.
 * @param[in] pstInput Finite input quantities.
 * @param[in] pstOpposite Finite opposite-frame estimate; filtering and state are external.
 * @param[in] f64RelativeAngleRad Target-frame angle minus source-frame angle; normally plus/minus
 * twice the positive angle.
 * @param[out] pstOutput Separate result storage, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS decoupleRotatingF64(const f64Rotating* pstInput, const f64Rotating* pstOpposite,
                                   double f64RelativeAngleRad, f64Rotating* pstOutput);

/*! @struct f64Angle
 * @brief Phase angle and angular speed; {0} is a valid stationary zero-angle value.
 */
typedef struct
{
    double f64Rad;       ///< Finite angle in radians.
    double f64RadPerSec; ///< Finite signed angular speed in radians per second.
} f64Angle;

/*!
 * @fn stepAngleF64
 * @brief Advance by omega*Ts and wrap into [0,2*pi); angular speed is unchanged.
 * @param[in] pstInput Finite angle and angular speed.
 * @param[in] f64SampleTimeSec Finite positive sample period.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 * @details
 * @image html frame.svg "stepAngleF64"
 */
CONTROL_STATUS stepAngleF64(const f64Angle* pstInput, double f64SampleTimeSec, f64Angle* pstOutput);

/*!
 * @fn compensateAngleF64
 * @brief Add speed and phase corrections, wrapping the corrected phase into [0,2*pi).
 * @param[in] pstInput Finite angle and angular speed.
 * @param[in] f64SpeedCorrectionRadSec Finite additive angular-speed correction.
 * @param[in] f64AngleCorrectionRad Finite additive phase correction.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS compensateAngleF64(const f64Angle* pstInput, double f64SpeedCorrectionRadSec,
                                  double f64AngleCorrectionRad, f64Angle* pstOutput);

/*!
 * @fn foldAngleHalfRangeF64
 * @brief Fold angle modulo pi into [0,pi); angular speed is unchanged.
 * @param[in] pstInput Finite angle and angular speed.
 * @param[out] pstOutput Separate angle value, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS foldAngleHalfRangeF64(const f64Angle* pstInput, f64Angle* pstOutput);

/*!
 * @fn trigonometricF64
 * @brief Compute a reusable sine/cosine pair for the supplied angle.
 * @param[in] f64AngleRad Finite angle in radians; argument reduction follows the math library.
 * @param[out] pstOutput Separate sine/cosine pair, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS trigonometricF64(double f64AngleRad, f64SinCos* pstOutput);

/*!
 * @fn trigonometricDoubleAngleF64
 * @brief Compute sin(2*angle) and cos(2*angle) without overflowing twice the input angle.
 * @param[in] f64AngleRad Finite angle in radians.
 * @param[out] pstOutput Separate sine/cosine pair, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR.
 */
CONTROL_STATUS trigonometricDoubleAngleF64(double f64AngleRad, f64SinCos* pstOutput);

#endif // PELIB_ENABLE_F64

#endif // PELIB_FRAME_H
