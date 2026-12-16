/*!
 * @file pelib_util.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Checked affine mapping, exact code quantization and numerical constants.
 */

#ifndef PELIB_UTIL_H
#define PELIB_UTIL_H

// Standard library
#include <stdint.h>

// Library
#include "pelib_status.h"

#define CONTROL_PI_F32                3.141592653589793F  ///< Pi.
#define CONTROL_HALF_PI_F32           1.5707963267948966F ///< Pi divided by two.
#define CONTROL_TWO_PI_F32            6.283185307179586F  ///< Two times pi.
#define CONTROL_TWENTY_FOUR_PI_F32    75.39822368615503F  ///< Twenty-four times pi.
#define CONTROL_TWELVE_PI_F32         37.69911184307752F  ///< Twelve times pi.
#define CONTROL_TWO_PI_OVER_THREE_F32 2.0943951023931953F ///< Two pi divided by three.
#define CONTROL_RPM_TO_RAD_PER_SEC_F32                                                             \
    0.10471975511965977F ///< Multiply revolutions per minute to obtain rad/s.
#define CONTROL_SQRT_TWO_F32     1.4142135623730951F ///< Square root of two.
#define CONTROL_INV_SQRT_TWO_F32 0.7071067811865475F ///< Inverse square root of two.
#define CONTROL_SQRT_TWO_OVER_THREE_F32                                                            \
    0.47140452079103173F                               ///< Square root of two divided by three.
#define CONTROL_SQRT_THREE_F32     1.7320508075688772F ///< Square root of three.
#define CONTROL_INV_SQRT_THREE_F32 0.5773502691896258F ///< Inverse square root of three.
#define CONTROL_TWO_OVER_SQRT_THREE_F32                                                            \
    1.1547005383792517F ///< Two divided by square root of three.
#define CONTROL_SQRT_THREE_OVER_TWO_F32                                                            \
    0.8660254037844386F                                    ///< Square root of three divided by two.
#define CONTROL_SQRT_THREE_HALVES_F32 1.224744871391589F   ///< Square root of three halves.
#define CONTROL_ONE_THIRD_F32         0.3333333333333333F  ///< One third.
#define CONTROL_TWO_THIRDS_F32        0.6666666666666666F  ///< Two thirds.
#define CONTROL_THREE_HALVES_F32      1.5F                 ///< Three halves.
#define CONTROL_DEG_0_RAD_F32         0.0F                 ///< 0 degrees in radians.
#define CONTROL_DEG_5_RAD_F32         0.08726646259971647F ///< 5 degrees in radians.
#define CONTROL_DEG_8_RAD_F32         0.13962634015954636F ///< 8 degrees in radians.
#define CONTROL_DEG_10_RAD_F32        0.17453292519943295F ///< 10 degrees in radians.
#define CONTROL_DEG_15_RAD_F32        0.2617993877991494F  ///< 15 degrees in radians.
#define CONTROL_DEG_30_RAD_F32        0.5235987755982988F  ///< 30 degrees in radians.
#define CONTROL_DEG_60_RAD_F32        1.0471975511965976F  ///< 60 degrees in radians.
#define CONTROL_DEG_90_RAD_F32        1.5707963267948966F  ///< 90 degrees in radians.
#define CONTROL_DEG_120_RAD_F32       2.0943951023931953F  ///< 120 degrees in radians.
#define CONTROL_DEG_150_RAD_F32       2.6179938779914944F  ///< 150 degrees in radians.
#define CONTROL_DEG_165_RAD_F32       2.8797932657906435F  ///< 165 degrees in radians.
#define CONTROL_DEG_173_RAD_F32       3.01941960595019F    ///< 173 degrees in radians.
#define CONTROL_DEG_180_RAD_F32       3.141592653589793F   ///< 180 degrees in radians.

#if PELIB_ENABLE_F64
#define CONTROL_PI_F64                3.141592653589793  ///< Pi.
#define CONTROL_HALF_PI_F64           1.5707963267948966 ///< Pi divided by two.
#define CONTROL_TWO_PI_F64            6.283185307179586  ///< Two times pi.
#define CONTROL_TWENTY_FOUR_PI_F64    75.39822368615503  ///< Twenty-four times pi.
#define CONTROL_TWELVE_PI_F64         37.69911184307752  ///< Twelve times pi.
#define CONTROL_TWO_PI_OVER_THREE_F64 2.0943951023931953 ///< Two pi divided by three.
#define CONTROL_RPM_TO_RAD_PER_SEC_F64                                                             \
    0.10471975511965977 ///< Multiply revolutions per minute to obtain rad/s.
#define CONTROL_SQRT_TWO_F64     1.4142135623730951 ///< Square root of two.
#define CONTROL_INV_SQRT_TWO_F64 0.7071067811865475 ///< Inverse square root of two.
#define CONTROL_SQRT_TWO_OVER_THREE_F64                                                            \
    0.47140452079103173                                    ///< Square root of two divided by three.
#define CONTROL_SQRT_THREE_F64          1.7320508075688772 ///< Square root of three.
#define CONTROL_INV_SQRT_THREE_F64      0.5773502691896258 ///< Inverse square root of three.
#define CONTROL_TWO_OVER_SQRT_THREE_F64 1.1547005383792517 ///< Two divided by square root of three.
#define CONTROL_SQRT_THREE_OVER_TWO_F64 0.8660254037844386 ///< Square root of three divided by two.
#define CONTROL_SQRT_THREE_HALVES_F64   1.224744871391589  ///< Square root of three halves.
#define CONTROL_ONE_THIRD_F64           0.3333333333333333 ///< One third.
#define CONTROL_TWO_THIRDS_F64          0.6666666666666666 ///< Two thirds.
#define CONTROL_THREE_HALVES_F64        1.5                ///< Three halves.
#define CONTROL_DEG_0_RAD_F64           0.0                ///< 0 degrees in radians.
#define CONTROL_DEG_5_RAD_F64           0.08726646259971647 ///< 5 degrees in radians.
#define CONTROL_DEG_8_RAD_F64           0.13962634015954636 ///< 8 degrees in radians.
#define CONTROL_DEG_10_RAD_F64          0.17453292519943295 ///< 10 degrees in radians.
#define CONTROL_DEG_15_RAD_F64          0.2617993877991494  ///< 15 degrees in radians.
#define CONTROL_DEG_30_RAD_F64          0.5235987755982988  ///< 30 degrees in radians.
#define CONTROL_DEG_60_RAD_F64          1.0471975511965976  ///< 60 degrees in radians.
#define CONTROL_DEG_90_RAD_F64          1.5707963267948966  ///< 90 degrees in radians.
#define CONTROL_DEG_120_RAD_F64         2.0943951023931953  ///< 120 degrees in radians.
#define CONTROL_DEG_150_RAD_F64         2.6179938779914944  ///< 150 degrees in radians.
#define CONTROL_DEG_165_RAD_F64         2.8797932657906435  ///< 165 degrees in radians.
#define CONTROL_DEG_173_RAD_F64         3.01941960595019    ///< 173 degrees in radians.
#define CONTROL_DEG_180_RAD_F64         3.141592653589793   ///< 180 degrees in radians.
#endif                                                      // PELIB_ENABLE_F64

/*!
 * @fn mapI16
 * @brief Map endpoint pairs with representability checks.
 * @param[in] i16Input Finite input; extrapolation is allowed.
 * @param[in] i16InputStart Input endpoint corresponding to outputStart.
 * @param[in] i16InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] i16OutputStart Output at inputStart.
 * @param[in] i16OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pi16Output Mapped value; the complete affine result is truncated toward zero.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapI16"
 */
CONTROL_STATUS mapI16(int16_t i16Input, int16_t i16InputStart, int16_t i16InputEnd,
                      int16_t i16OutputStart, int16_t i16OutputEnd, int16_t* pi16Output);

/*!
 * @fn mapI32
 * @brief Map endpoint pairs with representability checks.
 * @param[in] i32Input Finite input; extrapolation is allowed.
 * @param[in] i32InputStart Input endpoint corresponding to outputStart.
 * @param[in] i32InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] i32OutputStart Output at inputStart.
 * @param[in] i32OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pi32Output Mapped value; the complete affine result is truncated toward zero.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapI32"
 */
CONTROL_STATUS mapI32(int32_t i32Input, int32_t i32InputStart, int32_t i32InputEnd,
                      int32_t i32OutputStart, int32_t i32OutputEnd, int32_t* pi32Output);

/*!
 * @fn mapU16
 * @brief Map endpoint pairs with representability checks.
 * @param[in] u16Input Finite input; extrapolation is allowed.
 * @param[in] u16InputStart Input endpoint corresponding to outputStart.
 * @param[in] u16InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] u16OutputStart Output at inputStart.
 * @param[in] u16OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pu16Output Mapped value; the complete affine result is truncated toward zero.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapU16"
 */
CONTROL_STATUS mapU16(uint16_t u16Input, uint16_t u16InputStart, uint16_t u16InputEnd,
                      uint16_t u16OutputStart, uint16_t u16OutputEnd, uint16_t* pu16Output);

/*!
 * @fn mapU32
 * @brief Map endpoint pairs with representability checks.
 * @param[in] u32Input Finite input; extrapolation is allowed.
 * @param[in] u32InputStart Input endpoint corresponding to outputStart.
 * @param[in] u32InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] u32OutputStart Output at inputStart.
 * @param[in] u32OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pu32Output Mapped value; the complete affine result is truncated toward zero.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapU32"
 */
CONTROL_STATUS mapU32(uint32_t u32Input, uint32_t u32InputStart, uint32_t u32InputEnd,
                      uint32_t u32OutputStart, uint32_t u32OutputEnd, uint32_t* pu32Output);

/*!
 * @fn mapF32
 * @brief Map endpoint pairs with representability checks.
 * @param[in] f32Input Finite input; extrapolation is allowed.
 * @param[in] f32InputStart Input endpoint corresponding to outputStart.
 * @param[in] f32InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] f32OutputStart Output at inputStart.
 * @param[in] f32OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pf32Output Mapped value.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapF32"
 */
CONTROL_STATUS mapF32(float f32Input, float f32InputStart, float f32InputEnd, float f32OutputStart,
                      float f32OutputEnd, float* pf32Output);

#if PELIB_ENABLE_F64

/*!
 * @fn mapF64
 * @brief Map endpoint pairs with representability checks.
 * @param[in] f64Input Finite input; extrapolation is allowed.
 * @param[in] f64InputStart Input endpoint corresponding to outputStart.
 * @param[in] f64InputEnd Distinct second input endpoint; reversed order is allowed.
 * @param[in] f64OutputStart Output at inputStart.
 * @param[in] f64OutputEnd Output at inputEnd; may equal outputStart.
 * @param[out] pf64Output Mapped value.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "mapF64"
 */
CONTROL_STATUS mapF64(double f64Input, double f64InputStart, double f64InputEnd,
                      double f64OutputStart, double f64OutputEnd, double* pf64Output);

#endif // PELIB_ENABLE_F64

/*!
 * @fn quantizeU64ToU32
 * @brief Saturate and quantize with exact full-width integer arithmetic.
 * @param[in] u64Input Sample, saturated to the input interval.
 * @param[in] u64Min Inclusive lower endpoint.
 * @param[in] u64Max Inclusive upper endpoint, greater than min.
 * @param[in] u32MaxCode Code at the upper endpoint; lower endpoint maps to zero.
 * @param[out] pu32Code Code rounded toward zero, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS quantizeU64ToU32(uint64_t u64Input, uint64_t u64Min, uint64_t u64Max,
                                uint32_t u32MaxCode, uint32_t* pu32Code);

/*!
 * @fn quantizeI64ToU32
 * @brief Saturate and quantize with exact full-width integer arithmetic.
 * @param[in] i64Input Sample, saturated to the input interval.
 * @param[in] i64Min Inclusive lower endpoint.
 * @param[in] i64Max Inclusive upper endpoint, greater than min.
 * @param[in] u32MaxCode Code at the upper endpoint; lower endpoint maps to zero.
 * @param[out] pu32Code Code rounded toward zero, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 */
CONTROL_STATUS quantizeI64ToU32(int64_t i64Input, int64_t i64Min, int64_t i64Max,
                                uint32_t u32MaxCode, uint32_t* pu32Code);

/*!
 * @fn quantizeF32ToU32
 * @brief Saturate and quantize with binary64 intermediate arithmetic.
 * @param[in] f32Input Sample, saturated to the input interval.
 * @param[in] f32Min Inclusive lower endpoint.
 * @param[in] f32Max Inclusive upper endpoint, greater than min.
 * @param[in] u32MaxCode Code at the upper endpoint; lower endpoint maps to zero.
 * @param[out] pu32Code Code rounded toward zero, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "quantizeF32ToU32"
 */
CONTROL_STATUS quantizeF32ToU32(float f32Input, float f32Min, float f32Max, uint32_t u32MaxCode,
                                uint32_t* pu32Code);

#if PELIB_ENABLE_F64

/*!
 * @fn quantizeF64ToU32
 * @brief Saturate and quantize with binary64 intermediate arithmetic.
 * @param[in] f64Input Sample, saturated to the input interval.
 * @param[in] f64Min Inclusive lower endpoint.
 * @param[in] f64Max Inclusive upper endpoint, greater than min.
 * @param[in] u32MaxCode Code at the upper endpoint; lower endpoint maps to zero.
 * @param[out] pu32Code Code rounded toward zero, preserved on failure.
 * @return CONTROL_OK, CONTROL_INVALID_ARGUMENT or CONTROL_NUMERIC_ERROR; failure preserves output.
 * @details
 * @image html util.svg "quantizeF64ToU32"
 */
CONTROL_STATUS quantizeF64ToU32(double f64Input, double f64Min, double f64Max, uint32_t u32MaxCode,
                                uint32_t* pu32Code);

#endif // PELIB_ENABLE_F64

#endif // PELIB_UTIL_H
