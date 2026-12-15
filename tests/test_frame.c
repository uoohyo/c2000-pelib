/*!
 * @file test_frame.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Check transform normalization, signs, zero sequence, round trips, and atomic errors.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "control/control_frame.h"

// Test support
#include "test_support.h"

int main(void)
{
    f32ThreePhase stInput = {1.0F, -0.5F, -0.5F};
    f32Stationary stStationary;
    f32Rotating   stRotating;
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stStationary.f32Alpha, 1.0F, 1e-6F, 1e-5F));
    TEST_CHECK(stStationary.f32Beta == 0.0F && stStationary.f32Zero == 0.0F);
    TEST_CHECK(parkF32(&stStationary, 0.0F, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f32D == 1.0F && stRotating.f32Q == 0.0F);
    TEST_CHECK(parkF32(&stStationary, 1.5707963267948966F, &stRotating) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stRotating.f32D, 0.0F, 1e-6F, 1e-5F));
    TEST_CHECK(checkNearF32(stRotating.f32Q, -1.0F, 1e-6F, 1e-5F));
    stInput = (f32ThreePhase){1.0F, 1.0F, 1.0F};
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(stStationary.f32Alpha == 0.0F && stStationary.f32Beta == 0.0F &&
               stStationary.f32Zero == 1.0F);
    f32ThreePhase stRestored;
    TEST_CHECK(inverseClarkeF32(&stStationary, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f32A == 1.0F && stRestored.f32B == 1.0F && stRestored.f32C == 1.0F);
    stInput = (f32ThreePhase){0.0F, 1.0F, 0.0F};
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(checkNearF32(stStationary.f32Alpha, -1.0F / 3.0F, 1e-6F, 1e-5F));
    TEST_CHECK(checkNearF32(stStationary.f32Beta, 0.5773502691896258F, 1e-6F, 1e-5F));
    TEST_CHECK(checkNearF32(stStationary.f32Zero, 1.0F / 3.0F, 1e-6F, 1e-5F));
    for (int iIndex = -100; iIndex <= 100; ++iIndex)
    {
        float f32Angle = 0.061F * iIndex;
        stInput = (f32ThreePhase){sinf(f32Angle), 0.4F * cosf(2.0F * f32Angle),
                                  -0.7F * sinf(3.0F * f32Angle)};
        TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_OK);
        TEST_CHECK(parkF32(&stStationary, f32Angle, &stRotating) == CONTROL_OK);
        float f32D = (float)((double)stStationary.f32Alpha * cos(f32Angle) +
                             (double)stStationary.f32Beta * sin(f32Angle));
        float f32Q = (float)(-(double)stStationary.f32Alpha * sin(f32Angle) +
                             (double)stStationary.f32Beta * cos(f32Angle));
        TEST_CHECK(checkNearF32(stRotating.f32D, f32D, 1e-6F, 1e-5F));
        TEST_CHECK(checkNearF32(stRotating.f32Q, f32Q, 1e-6F, 1e-5F));
        TEST_CHECK(stRotating.f32Zero == stStationary.f32Zero);
        f32Rotating stPeriodic;
        TEST_CHECK(parkF32(&stStationary, f32Angle + 6.283185307179586F, &stPeriodic) ==
                   CONTROL_OK);
        TEST_CHECK(checkNearF32(stPeriodic.f32D, stRotating.f32D, 1e-6F, 1e-5F));
        TEST_CHECK(checkNearF32(stPeriodic.f32Q, stRotating.f32Q, 1e-6F, 1e-5F));
        f32Stationary stBack;
        TEST_CHECK(inverseParkF32(&stRotating, f32Angle, &stBack) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stBack.f32Alpha, stStationary.f32Alpha, 1e-6F, 1e-5F));
        TEST_CHECK(checkNearF32(stBack.f32Beta, stStationary.f32Beta, 1e-6F, 1e-5F));
        TEST_CHECK(inverseClarkeF32(&stBack, &stRestored) == CONTROL_OK);
        TEST_CHECK(checkNearF32(stRestored.f32A, stInput.f32A, 1e-6F, 1e-5F));
        TEST_CHECK(checkNearF32(stRestored.f32B, stInput.f32B, 1e-6F, 1e-5F));
        TEST_CHECK(checkNearF32(stRestored.f32C, stInput.f32C, 1e-6F, 1e-5F));
    }
    stInput = (f32ThreePhase){0};
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(parkF32(&stStationary, -2.0F, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f32D == 0.0F && stRotating.f32Q == 0.0F && stRotating.f32Zero == 0.0F);
    f32Stationary stSavedStationary = stStationary;
    f32Rotating   stSavedRotating = stRotating;
    f32ThreePhase stSavedPhase = stRestored;
    stInput.f32B = NAN;
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    stInput = (f32ThreePhase){FLT_MAX, FLT_MAX, FLT_MAX};
    TEST_CHECK(clarkeF32(&stInput, &stStationary) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    TEST_CHECK(parkF32(&stStationary, INFINITY, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stRotating, &stSavedRotating, sizeof(stRotating)) == 0);
    stStationary = (f32Stationary){FLT_MAX, FLT_MAX, FLT_MAX};
    TEST_CHECK(parkF32(&stStationary, 0.7853981633974483F, &stRotating) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stRotating, &stSavedRotating, sizeof(stRotating)) == 0);
    TEST_CHECK(inverseClarkeF32(&stStationary, &stRestored) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stRestored, &stSavedPhase, sizeof(stRestored)) == 0);
    stStationary.f32Zero = -INFINITY;
    TEST_CHECK(inverseClarkeF32(&stStationary, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF32(&stStationary, 0.0F, &stRotating) == CONTROL_INVALID_ARGUMENT);
    stStationary = stSavedStationary;
    stRotating = (f32Rotating){FLT_MAX, FLT_MAX, 0.0F};
    TEST_CHECK(inverseParkF32(&stRotating, 0.7853981633974483F, &stStationary) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    stRotating.f32Q = INFINITY;
    TEST_CHECK(inverseParkF32(&stRotating, 0.0F, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(clarkeF32(NULL, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(clarkeF32(&stInput, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseClarkeF32(NULL, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseClarkeF32(&stStationary, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF32(NULL, 0.0F, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF32(&stStationary, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseParkF32(NULL, 0.0F, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseParkF32(&stRotating, 0.0F, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
