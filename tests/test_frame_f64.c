/*!
 * @file test_frame_f64.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Check transform normalization, signs, zero sequence, round trips, and atomic errors.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Library
#include "pelib/pelib_frame.h"

// Test support
#include "test_support.h"

int main(void)
{
    f64ThreePhase stInput = {1.0, -0.5, -0.5};
    f64Stationary stStationary;
    f64Rotating   stRotating;
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stStationary.f64Alpha, 1.0, 1e-13, 1e-13));
    TEST_CHECK(stStationary.f64Beta == 0.0 && stStationary.f64Zero == 0.0);
    TEST_CHECK(parkF64(&stStationary, 0.0, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f64D == 1.0 && stRotating.f64Q == 0.0);
    TEST_CHECK(parkF64(&stStationary, 1.5707963267948966, &stRotating) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stRotating.f64D, 0.0, 1e-13, 1e-13));
    TEST_CHECK(checkNearF64(stRotating.f64Q, -1.0, 1e-13, 1e-13));
    stInput = (f64ThreePhase){1.0, 1.0, 1.0};
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(stStationary.f64Alpha == 0.0 && stStationary.f64Beta == 0.0 &&
               stStationary.f64Zero == 1.0);
    f64ThreePhase stRestored;
    TEST_CHECK(inverseClarkeF64(&stStationary, &stRestored) == CONTROL_OK);
    TEST_CHECK(stRestored.f64A == 1.0 && stRestored.f64B == 1.0 && stRestored.f64C == 1.0);
    stInput = (f64ThreePhase){0.0, 1.0, 0.0};
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(checkNearF64(stStationary.f64Alpha, -1.0 / 3.0, 1e-13, 1e-13));
    TEST_CHECK(checkNearF64(stStationary.f64Beta, 0.5773502691896258, 1e-13, 1e-13));
    TEST_CHECK(checkNearF64(stStationary.f64Zero, 1.0 / 3.0, 1e-13, 1e-13));
    for (int iIndex = -100; iIndex <= 100; ++iIndex)
    {
        double f64Angle = 0.061 * iIndex;
        stInput =
            (f64ThreePhase){sin(f64Angle), 0.4 * cos(2.0 * f64Angle), -0.7 * sin(3.0 * f64Angle)};
        TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_OK);
        TEST_CHECK(parkF64(&stStationary, f64Angle, &stRotating) == CONTROL_OK);
        double f64D = (double)((double)stStationary.f64Alpha * cos(f64Angle) +
                               (double)stStationary.f64Beta * sin(f64Angle));
        double f64Q = (double)(-(double)stStationary.f64Alpha * sin(f64Angle) +
                               (double)stStationary.f64Beta * cos(f64Angle));
        TEST_CHECK(checkNearF64(stRotating.f64D, f64D, 1e-13, 1e-13));
        TEST_CHECK(checkNearF64(stRotating.f64Q, f64Q, 1e-13, 1e-13));
        TEST_CHECK(stRotating.f64Zero == stStationary.f64Zero);
        f64Rotating stPeriodic;
        TEST_CHECK(parkF64(&stStationary, f64Angle + 6.283185307179586, &stPeriodic) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stPeriodic.f64D, stRotating.f64D, 1e-13, 1e-13));
        TEST_CHECK(checkNearF64(stPeriodic.f64Q, stRotating.f64Q, 1e-13, 1e-13));
        f64Stationary stBack;
        TEST_CHECK(inverseParkF64(&stRotating, f64Angle, &stBack) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stBack.f64Alpha, stStationary.f64Alpha, 1e-13, 1e-13));
        TEST_CHECK(checkNearF64(stBack.f64Beta, stStationary.f64Beta, 1e-13, 1e-13));
        TEST_CHECK(inverseClarkeF64(&stBack, &stRestored) == CONTROL_OK);
        TEST_CHECK(checkNearF64(stRestored.f64A, stInput.f64A, 1e-13, 1e-13));
        TEST_CHECK(checkNearF64(stRestored.f64B, stInput.f64B, 1e-13, 1e-13));
        TEST_CHECK(checkNearF64(stRestored.f64C, stInput.f64C, 1e-13, 1e-13));
    }
    stInput = (f64ThreePhase){0};
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_OK);
    TEST_CHECK(parkF64(&stStationary, -2.0, &stRotating) == CONTROL_OK);
    TEST_CHECK(stRotating.f64D == 0.0 && stRotating.f64Q == 0.0 && stRotating.f64Zero == 0.0);
    f64Stationary stSavedStationary = stStationary;
    f64Rotating   stSavedRotating = stRotating;
    f64ThreePhase stSavedPhase = stRestored;
    stInput.f64B = NAN;
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    stInput = (f64ThreePhase){DBL_MAX, DBL_MAX, DBL_MAX};
    TEST_CHECK(clarkeF64(&stInput, &stStationary) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    TEST_CHECK(parkF64(&stStationary, INFINITY, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&stRotating, &stSavedRotating, sizeof(stRotating)) == 0);
    stStationary = (f64Stationary){DBL_MAX, DBL_MAX, DBL_MAX};
    TEST_CHECK(parkF64(&stStationary, 0.7853981633974483, &stRotating) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stRotating, &stSavedRotating, sizeof(stRotating)) == 0);
    TEST_CHECK(inverseClarkeF64(&stStationary, &stRestored) == CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stRestored, &stSavedPhase, sizeof(stRestored)) == 0);
    stStationary.f64Zero = -INFINITY;
    TEST_CHECK(inverseClarkeF64(&stStationary, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF64(&stStationary, 0.0, &stRotating) == CONTROL_INVALID_ARGUMENT);
    stStationary = stSavedStationary;
    stRotating = (f64Rotating){DBL_MAX, DBL_MAX, 0.0};
    TEST_CHECK(inverseParkF64(&stRotating, 0.7853981633974483, &stStationary) ==
               CONTROL_NUMERIC_ERROR);
    TEST_CHECK(memcmp(&stStationary, &stSavedStationary, sizeof(stStationary)) == 0);
    stRotating.f64Q = INFINITY;
    TEST_CHECK(inverseParkF64(&stRotating, 0.0, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(clarkeF64(NULL, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(clarkeF64(&stInput, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseClarkeF64(NULL, &stRestored) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseClarkeF64(&stStationary, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF64(NULL, 0.0, &stRotating) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(parkF64(&stStationary, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseParkF64(NULL, 0.0, &stStationary) == CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(inverseParkF64(&stRotating, 0.0, NULL) == CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
