/*!
 * @file test_util.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify exact integer affine maps, real maps and full-width code quantization.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdint.h>

// Library
#include "pelib/pelib_util.h"

// Test support
#include "test_support.h"

static int checkReference(void)
{
    FILE* pstFile = fopen(CONTROL_REFERENCE_DIR "/util_mapping_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    char pcHeader[160];
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstFile) != NULL);
    int     iKind;
    int     iStatus;
    int     iRows = 0;
    int64_t ai64Values[5];
    int64_t i64Expected;
    while (fscanf(pstFile,
                  "%d,%" SCNd64 ",%" SCNd64 ",%" SCNd64 ",%" SCNd64 ",%" SCNd64 ",%d,%" SCNd64,
                  &iKind, &ai64Values[0], &ai64Values[1], &ai64Values[2], &ai64Values[3],
                  &ai64Values[4], &iStatus, &i64Expected) == 8)
    {
        CONTROL_STATUS eExpected = iStatus == 0 ? CONTROL_OK : CONTROL_NUMERIC_ERROR;
        if (iKind == 0)
        {
            int32_t i32Result = 99;
            TEST_CHECK(mapI32((int32_t)ai64Values[0], (int32_t)ai64Values[1],
                              (int32_t)ai64Values[2], (int32_t)ai64Values[3],
                              (int32_t)ai64Values[4], &i32Result) == eExpected);
            TEST_CHECK(i32Result == i64Expected);
        }
        else
        {
            TEST_CHECK(iKind == 1);
            uint32_t u32Result = 99;
            TEST_CHECK(mapU32((uint32_t)ai64Values[0], (uint32_t)ai64Values[1],
                              (uint32_t)ai64Values[2], (uint32_t)ai64Values[3],
                              (uint32_t)ai64Values[4], &u32Result) == eExpected);
            TEST_CHECK(u32Result == (uint32_t)i64Expected);
        }
        ++iRows;
    }
    TEST_CHECK(feof(pstFile) && iRows == 512);
    TEST_CHECK(fclose(pstFile) == 0);
    pstFile = fopen(CONTROL_REFERENCE_DIR "/util_quantization_vectors.csv", "r");
    TEST_CHECK(pstFile != NULL);
    TEST_CHECK(fgets(pcHeader, sizeof(pcHeader), pstFile) != NULL);
    uint64_t u64Input;
    uint64_t u64Min;
    uint64_t u64Max;
    uint32_t u32MaxCode;
    uint32_t u32Expected;
    iRows = 0;
    while (fscanf(pstFile, "%" SCNu64 ",%" SCNu64 ",%" SCNu64 ",%" SCNu32 ",%" SCNu32, &u64Input,
                  &u64Min, &u64Max, &u32MaxCode, &u32Expected) == 5)
    {
        uint32_t u32Result;
        TEST_CHECK(quantizeU64ToU32(u64Input, u64Min, u64Max, u32MaxCode, &u32Result) ==
                   CONTROL_OK);
        TEST_CHECK(u32Result == u32Expected);
        ++iRows;
    }
    TEST_CHECK(feof(pstFile) && iRows == 256);
    TEST_CHECK(fclose(pstFile) == 0);
    return EXIT_SUCCESS;
}

static int checkConstants(void)
{
    double       f64Pi = acos(-1.0);
    const double af64Expected[] = {f64Pi,
                                   f64Pi / 2.0,
                                   2.0 * f64Pi,
                                   24.0 * f64Pi,
                                   12.0 * f64Pi,
                                   2.0 * f64Pi / 3.0,
                                   2.0 * f64Pi / 60.0,
                                   sqrt(2.0),
                                   1.0 / sqrt(2.0),
                                   sqrt(2.0) / 3.0,
                                   sqrt(3.0),
                                   1.0 / sqrt(3.0),
                                   2.0 / sqrt(3.0),
                                   sqrt(3.0) / 2.0,
                                   sqrt(1.5),
                                   1.0 / 3.0,
                                   2.0 / 3.0,
                                   1.5,
                                   0.0 * f64Pi / 180.0,
                                   5.0 * f64Pi / 180.0,
                                   8.0 * f64Pi / 180.0,
                                   10.0 * f64Pi / 180.0,
                                   15.0 * f64Pi / 180.0,
                                   30.0 * f64Pi / 180.0,
                                   60.0 * f64Pi / 180.0,
                                   90.0 * f64Pi / 180.0,
                                   120.0 * f64Pi / 180.0,
                                   150.0 * f64Pi / 180.0,
                                   165.0 * f64Pi / 180.0,
                                   173.0 * f64Pi / 180.0,
                                   180.0 * f64Pi / 180.0};
    const float  af32Values[] = {CONTROL_PI_F32,
                                 CONTROL_HALF_PI_F32,
                                 CONTROL_TWO_PI_F32,
                                 CONTROL_TWENTY_FOUR_PI_F32,
                                 CONTROL_TWELVE_PI_F32,
                                 CONTROL_TWO_PI_OVER_THREE_F32,
                                 CONTROL_RPM_TO_RAD_PER_SEC_F32,
                                 CONTROL_SQRT_TWO_F32,
                                 CONTROL_INV_SQRT_TWO_F32,
                                 CONTROL_SQRT_TWO_OVER_THREE_F32,
                                 CONTROL_SQRT_THREE_F32,
                                 CONTROL_INV_SQRT_THREE_F32,
                                 CONTROL_TWO_OVER_SQRT_THREE_F32,
                                 CONTROL_SQRT_THREE_OVER_TWO_F32,
                                 CONTROL_SQRT_THREE_HALVES_F32,
                                 CONTROL_ONE_THIRD_F32,
                                 CONTROL_TWO_THIRDS_F32,
                                 CONTROL_THREE_HALVES_F32,
                                 CONTROL_DEG_0_RAD_F32,
                                 CONTROL_DEG_5_RAD_F32,
                                 CONTROL_DEG_8_RAD_F32,
                                 CONTROL_DEG_10_RAD_F32,
                                 CONTROL_DEG_15_RAD_F32,
                                 CONTROL_DEG_30_RAD_F32,
                                 CONTROL_DEG_60_RAD_F32,
                                 CONTROL_DEG_90_RAD_F32,
                                 CONTROL_DEG_120_RAD_F32,
                                 CONTROL_DEG_150_RAD_F32,
                                 CONTROL_DEG_165_RAD_F32,
                                 CONTROL_DEG_173_RAD_F32,
                                 CONTROL_DEG_180_RAD_F32};
    for (int iIndex = 0; iIndex < 31; ++iIndex)
    {
        TEST_CHECK(checkNearF32(af32Values[iIndex], (float)af64Expected[iIndex], 1e-7F, 1e-7F));
    }
#if PELIB_ENABLE_F64
    const double af64Values[] = {CONTROL_PI_F64,
                                 CONTROL_HALF_PI_F64,
                                 CONTROL_TWO_PI_F64,
                                 CONTROL_TWENTY_FOUR_PI_F64,
                                 CONTROL_TWELVE_PI_F64,
                                 CONTROL_TWO_PI_OVER_THREE_F64,
                                 CONTROL_RPM_TO_RAD_PER_SEC_F64,
                                 CONTROL_SQRT_TWO_F64,
                                 CONTROL_INV_SQRT_TWO_F64,
                                 CONTROL_SQRT_TWO_OVER_THREE_F64,
                                 CONTROL_SQRT_THREE_F64,
                                 CONTROL_INV_SQRT_THREE_F64,
                                 CONTROL_TWO_OVER_SQRT_THREE_F64,
                                 CONTROL_SQRT_THREE_OVER_TWO_F64,
                                 CONTROL_SQRT_THREE_HALVES_F64,
                                 CONTROL_ONE_THIRD_F64,
                                 CONTROL_TWO_THIRDS_F64,
                                 CONTROL_THREE_HALVES_F64,
                                 CONTROL_DEG_0_RAD_F64,
                                 CONTROL_DEG_5_RAD_F64,
                                 CONTROL_DEG_8_RAD_F64,
                                 CONTROL_DEG_10_RAD_F64,
                                 CONTROL_DEG_15_RAD_F64,
                                 CONTROL_DEG_30_RAD_F64,
                                 CONTROL_DEG_60_RAD_F64,
                                 CONTROL_DEG_90_RAD_F64,
                                 CONTROL_DEG_120_RAD_F64,
                                 CONTROL_DEG_150_RAD_F64,
                                 CONTROL_DEG_165_RAD_F64,
                                 CONTROL_DEG_173_RAD_F64,
                                 CONTROL_DEG_180_RAD_F64};
    for (int iIndex = 0; iIndex < 31; ++iIndex)
    {
        TEST_CHECK(checkNearF64(af64Values[iIndex], af64Expected[iIndex], 1e-15, 1e-15));
    }
#endif
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkConstants() == EXIT_SUCCESS);
    TEST_CHECK(checkReference() == EXIT_SUCCESS);
    for (int iCase = 0; iCase < 16807; ++iCase)
    {
        int iDigits = iCase;
        int aiValues[5];
        for (int iIndex = 0; iIndex < 5; ++iIndex)
        {
            aiValues[iIndex] = iDigits % 7 - 3;
            iDigits /= 7;
        }
        int iInput = aiValues[0];
        int iStart = aiValues[1];
        int iEnd = aiValues[2];
        int iOutputStart = aiValues[3];
        int iOutputEnd = aiValues[4];
        if (iStart == iEnd)
        {
            continue;
        }
        int iExpected =
            (iOutputStart * (iEnd - iStart) + (iInput - iStart) * (iOutputEnd - iOutputStart)) /
            (iEnd - iStart);
        int32_t i32Result;
        int16_t i16Result;
        TEST_CHECK(mapI32(iInput, iStart, iEnd, iOutputStart, iOutputEnd, &i32Result) ==
                   CONTROL_OK);
        TEST_CHECK(mapI16((int16_t)iInput, (int16_t)iStart, (int16_t)iEnd, (int16_t)iOutputStart,
                          (int16_t)iOutputEnd, &i16Result) == CONTROL_OK);
        TEST_CHECK(i32Result == iExpected && i16Result == iExpected);
        iInput += 3;
        iStart += 3;
        iEnd += 3;
        iOutputStart += 3;
        iOutputEnd += 3;
        iExpected =
            (iOutputStart * (iEnd - iStart) + (iInput - iStart) * (iOutputEnd - iOutputStart)) /
            (iEnd - iStart);
        uint32_t       u32Result = 99;
        uint16_t       u16Result = 99;
        CONTROL_STATUS eExpected = iExpected < 0 ? CONTROL_NUMERIC_ERROR : CONTROL_OK;
        TEST_CHECK(mapU32((uint32_t)iInput, (uint32_t)iStart, (uint32_t)iEnd,
                          (uint32_t)iOutputStart, (uint32_t)iOutputEnd, &u32Result) == eExpected);
        TEST_CHECK(mapU16((uint16_t)iInput, (uint16_t)iStart, (uint16_t)iEnd,
                          (uint16_t)iOutputStart, (uint16_t)iOutputEnd, &u16Result) == eExpected);
        TEST_CHECK(u32Result == (iExpected < 0 ? 99U : (uint32_t)iExpected));
        TEST_CHECK(u16Result == (iExpected < 0 ? 99U : (uint16_t)iExpected));
    }
    int32_t i32Result = 99;
    TEST_CHECK(mapI32(INT32_MAX, INT32_MIN, INT32_MAX, INT32_MIN, INT32_MAX, &i32Result) ==
                   CONTROL_OK &&
               i32Result == INT32_MAX);
    TEST_CHECK(mapI32(INT32_MIN + 1, INT32_MIN, INT32_MAX, INT32_MAX, INT32_MIN, &i32Result) ==
                   CONTROL_OK &&
               i32Result == INT32_MAX - 1);
    i32Result = 99;
    TEST_CHECK(mapI32(INT32_MAX, 0, 1, 0, 2, &i32Result) == CONTROL_NUMERIC_ERROR &&
               i32Result == 99);
    TEST_CHECK(mapI32(0, 1, 1, 0, 2, &i32Result) == CONTROL_INVALID_ARGUMENT && i32Result == 99);
    TEST_CHECK(mapI32(0, 0, 1, 0, 2, NULL) == CONTROL_INVALID_ARGUMENT);
    uint32_t u32Result = 99;
    TEST_CHECK(mapU32(UINT32_MAX - 1, 0, UINT32_MAX, 0, UINT32_MAX, &u32Result) == CONTROL_OK &&
               u32Result == UINT32_MAX - 1);
    u32Result = 99;
    TEST_CHECK(mapU32(UINT32_MAX, 0, 1, 0, UINT32_MAX, &u32Result) == CONTROL_NUMERIC_ERROR &&
               u32Result == 99);
    int16_t  i16Result = 99;
    uint16_t u16Result = 99;
    TEST_CHECK(mapI16(INT16_MAX, 0, 1, 0, 2, &i16Result) == CONTROL_NUMERIC_ERROR &&
               i16Result == 99);
    TEST_CHECK(mapU16(UINT16_MAX, 0, 1, 0, 2, &u16Result) == CONTROL_NUMERIC_ERROR &&
               u16Result == 99);

    float f32Result = 99.0F;
    TEST_CHECK(mapF32(0.25F, 0.0F, 1.0F, -2.0F, 2.0F, &f32Result) == CONTROL_OK &&
               f32Result == -1.0F);
    TEST_CHECK(mapF32(2.0F, 1.0F, 0.0F, 0.0F, 2.0F, &f32Result) == CONTROL_OK &&
               f32Result == -2.0F);
    TEST_CHECK(mapF32(0.0F, -FLT_MAX, FLT_MAX, -FLT_MAX, FLT_MAX, &f32Result) == CONTROL_OK &&
               f32Result == 0.0F);
    TEST_CHECK(mapF32(FLT_MAX, 0.0F, 1.0F, 7.0F, 7.0F, &f32Result) == CONTROL_OK &&
               f32Result == 7.0F);
    f32Result = 99.0F;
    TEST_CHECK(mapF32(FLT_MAX, 0.0F, 1.0F, 0.0F, FLT_MAX, &f32Result) == CONTROL_NUMERIC_ERROR &&
               f32Result == 99.0F);
    TEST_CHECK(mapF32(NAN, 0.0F, 1.0F, 0.0F, 1.0F, &f32Result) == CONTROL_INVALID_ARGUMENT &&
               f32Result == 99.0F);
    TEST_CHECK(mapF32(0.0F, 1.0F, 1.0F, 0.0F, 1.0F, &f32Result) == CONTROL_INVALID_ARGUMENT &&
               f32Result == 99.0F);
    TEST_CHECK(mapF32(0.0F, 0.0F, 1.0F, 0.0F, 1.0F, NULL) == CONTROL_INVALID_ARGUMENT);

    for (uint32_t u32Code = 0; u32Code <= 4095U; ++u32Code)
    {
        TEST_CHECK(quantizeU64ToU32(UINT64_MAX - 4095U + u32Code, UINT64_MAX - 4095U, UINT64_MAX,
                                    4095, &u32Result) == CONTROL_OK &&
                   u32Result == u32Code);
        TEST_CHECK(quantizeI64ToU32(INT64_MIN + u32Code, INT64_MIN, INT64_MIN + 4095, 4095,
                                    &u32Result) == CONTROL_OK &&
                   u32Result == u32Code);
    }
    TEST_CHECK(quantizeU64ToU32(UINT64_MAX - 1, 0, UINT64_MAX, 4095, &u32Result) == CONTROL_OK &&
               u32Result == 4094);
    TEST_CHECK(quantizeI64ToU32(INT64_MAX - 1, INT64_MIN, INT64_MAX, 4095, &u32Result) ==
                   CONTROL_OK &&
               u32Result == 4094);
    TEST_CHECK(quantizeU64ToU32(UINT64_MAX - 1, 0, UINT64_MAX, UINT32_MAX, &u32Result) ==
                   CONTROL_OK &&
               u32Result == UINT32_MAX - 1);
    TEST_CHECK(quantizeU64ToU32(0, 1, 2, 4095, &u32Result) == CONTROL_OK && u32Result == 0);
    TEST_CHECK(quantizeI64ToU32(INT64_MAX, -1, 1, 4095, &u32Result) == CONTROL_OK &&
               u32Result == 4095);
    TEST_CHECK(quantizeF32ToU32(0.5F, 0.0F, 1.0F, 4095, &u32Result) == CONTROL_OK &&
               u32Result == 2047);
    TEST_CHECK(quantizeF32ToU32(1.0F, 0.0F, 1.0F, UINT32_MAX, &u32Result) == CONTROL_OK &&
               u32Result == UINT32_MAX);
    TEST_CHECK(quantizeF32ToU32(-1.0F, 0.0F, 1.0F, 4095, &u32Result) == CONTROL_OK &&
               u32Result == 0);
    u32Result = 99;
    TEST_CHECK(quantizeF32ToU32(NAN, 0.0F, 1.0F, 4095, &u32Result) == CONTROL_INVALID_ARGUMENT &&
               u32Result == 99);
    TEST_CHECK(quantizeU64ToU32(0, 1, 1, 4095, &u32Result) == CONTROL_INVALID_ARGUMENT &&
               u32Result == 99);
    TEST_CHECK(quantizeI64ToU32(0, 1, -1, 4095, &u32Result) == CONTROL_INVALID_ARGUMENT &&
               u32Result == 99);
    TEST_CHECK(quantizeU64ToU32(0, 0, 1, 4095, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(checkNearF32(CONTROL_PI_F32, (float)acos(-1.0), 0.0F, 0.0F));
    TEST_CHECK(checkNearF32(CONTROL_SQRT_THREE_F32, (float)sqrt(3.0), 0.0F, 0.0F));
#if PELIB_ENABLE_F64
    double f64Result;
    TEST_CHECK(mapF64(1e-200, 0.0, 1e200, 0.0, 1e200, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, 1e-200, 0.0, 1e-15));
    TEST_CHECK(mapF64(1e-200, 0.0, 1e200, 0.0, -2e200, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, -2e-200, 0.0, 1e-15));
    TEST_CHECK(mapF64(1e-10, 0.0, 1e300, 0.0, 1e300, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, 1e-10, 0.0, 1e-15));
    TEST_CHECK(mapF64(-1e-200, 0.0, -1e200, 0.0, 1e200, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, 1e-200, 0.0, 1e-15));
    TEST_CHECK(mapF64(-1e-200, 0.0, 1e200, 0.0, 1e200, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, -1e-200, 0.0, 1e-15));
    TEST_CHECK(mapF64(DBL_TRUE_MIN, 0.0, 1e10, 0.0, 1e300, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, (DBL_TRUE_MIN * 1e300) / 1e10, 0.0, 1e-15));
    TEST_CHECK(mapF64(DBL_TRUE_MIN, 0.0, 1e-10, 0.0, DBL_MAX, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, (DBL_TRUE_MIN * DBL_MAX) / 1e-10, 0.0, 1e-15));
    TEST_CHECK(mapF64(1e-200, -1e-200, 1e200, -1e-200, 1e200, &f64Result) == CONTROL_OK);
    TEST_CHECK(checkNearF64(f64Result, 1e-200, 0.0, 1e-15));
    TEST_CHECK(mapF64(DBL_TRUE_MIN, 0.0, 1.0, -DBL_MAX, DBL_MAX, &f64Result) == CONTROL_OK);
    TEST_CHECK(f64Result == -DBL_MAX);
    TEST_CHECK(mapF64(0.0, -DBL_MAX, DBL_MAX, -DBL_MAX, DBL_MAX, &f64Result) == CONTROL_OK &&
               f64Result == 0.0);
    TEST_CHECK(mapF64(0.25, 0.0, 1.0, -2.0, 2.0, &f64Result) == CONTROL_OK && f64Result == -1.0);
    TEST_CHECK(quantizeF64ToU32(0.5, 0.0, 1.0, 4095, &u32Result) == CONTROL_OK &&
               u32Result == 2047);
    TEST_CHECK(quantizeF64ToU32(DBL_MAX, 0.0, DBL_MAX, UINT32_MAX, &u32Result) == CONTROL_OK &&
               u32Result == UINT32_MAX);
    TEST_CHECK(checkNearF64(CONTROL_PI_F64, acos(-1.0), 0.0, 0.0));
    TEST_CHECK(checkNearF64(CONTROL_RPM_TO_RAD_PER_SEC_F64 * 60.0, 2.0 * acos(-1.0), 1e-15, 0.0));
#endif
    return EXIT_SUCCESS;
}
