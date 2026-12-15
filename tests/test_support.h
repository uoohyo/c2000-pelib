/*!
 * @file test_support.h
 * @author uoohyo
 * @date 2026-12-15
 * @brief Test assertions that remain active when NDEBUG is defined.
 */

#ifndef TEST_SUPPORT_H
#define TEST_SUPPORT_H

// Standard library
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

/// Check once and return failure from an int-valued test function.
#define TEST_CHECK(bCondition)                                                                     \
    do                                                                                             \
    {                                                                                              \
        if (!(bCondition))                                                                         \
        {                                                                                          \
            fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #bCondition);         \
            return EXIT_FAILURE;                                                                   \
        }                                                                                          \
    } while (0)

/*!
 * @fn checkNearF32
 * @brief Compare finite values using absolute and relative error budgets.
 * @param[in] f32Actual Observed value.
 * @param[in] f32Reference Independent expected value.
 * @param[in] f32AbsoluteTolerance Nonnegative finite absolute error budget.
 * @param[in] f32RelativeTolerance Nonnegative finite relative error budget.
 * @return true if the difference is within the combined error budget.
 */
static inline bool checkNearF32(float f32Actual, float f32Reference, float f32AbsoluteTolerance,
                                float f32RelativeTolerance)
{
    if (!isfinite(f32Actual) || !isfinite(f32Reference) || !isfinite(f32AbsoluteTolerance) ||
        !isfinite(f32RelativeTolerance) || f32AbsoluteTolerance < 0.0F ||
        f32RelativeTolerance < 0.0F)
    {
        return false;
    }

    // Host double arithmetic avoids overflow when comparing opposite float extremes.
    double f64Difference = fabs((double)f32Actual - (double)f32Reference);
    double f64Tolerance =
        (double)f32AbsoluteTolerance + (double)f32RelativeTolerance * fabs((double)f32Reference);

    return f64Difference <= f64Tolerance;
}

/*!
 * @fn checkNearF64
 * @brief Compare finite double values without accepting overflowed differences as equal.
 * @param[in] f64Actual Observed value.
 * @param[in] f64Reference Independent expected value.
 * @param[in] f64AbsoluteTolerance Nonnegative finite absolute error budget.
 * @param[in] f64RelativeTolerance Nonnegative finite relative error budget.
 * @return true if the difference is within the combined error budget.
 */
static inline bool checkNearF64(double f64Actual, double f64Reference, double f64AbsoluteTolerance,
                                double f64RelativeTolerance)
{
    if (!isfinite(f64Actual) || !isfinite(f64Reference) || !isfinite(f64AbsoluteTolerance) ||
        !isfinite(f64RelativeTolerance) || f64AbsoluteTolerance < 0.0 || f64RelativeTolerance < 0.0)
    {
        return false;
    }

    double f64Difference = fabs(f64Actual - f64Reference);
    if (isfinite(f64Difference))
    {
        return f64Difference <= f64AbsoluteTolerance + f64RelativeTolerance * fabs(f64Reference);
    }

    // Scale only overflowing differences, preserving subnormal comparisons in the normal path.
    return fabs(f64Actual * 0.5 - f64Reference * 0.5) <=
           f64AbsoluteTolerance * 0.5 + f64RelativeTolerance * (fabs(f64Reference) * 0.5);
}

#endif // TEST_SUPPORT_H
