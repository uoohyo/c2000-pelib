/*!
 * @file test_frequency_tracking.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Verify independently owned SOGI channels share an FLL without partial updates.
 */

// Standard library
#include <float.h>
#include <math.h>
#include <string.h>

// Example
#include "frequency_tracking.h"

// Test support
#include "test_support.h"

static int checkTracking(float f32InitialHz, float f32Unbalance)
{
    f32SogiConfig stSogiConfig = {f32InitialHz, 1.41421356237F, 0.0001F};
    f32FllConfig  stFllConfig = {f32InitialHz, 40.0F, 70.0F, 10000.0F, 0.0001F, 0.05F};
    f32SogiState  stAlpha;
    f32SogiState  stBeta;
    f32FllState   stFll;
    TEST_CHECK(initSogiF32(&stAlpha, &stSogiConfig) == CONTROL_OK);
    TEST_CHECK(initSogiF32(&stBeta, &stSogiConfig) == CONTROL_OK);
    TEST_CHECK(initFllF32(&stFll, &stFllConfig) == CONTROL_OK);
    f32SogiFllConfig  stCombinedConfig = {f32InitialHz, 40.0F,   70.0F, 1.41421356237F,
                                          10000.0F,     0.0001F, 0.05F};
    f32DsogiFllState  stCombined;
    f32DsogiFllOutput stCombinedOutput;
    TEST_CHECK(initDsogiFllF32(&stCombined, &stCombinedConfig) == CONTROL_OK);
    double            f64Phase = 0.0;
    f32DualSogiOutput stOutput;
    for (int iSegment = 0; iSegment < 3; ++iSegment)
    {
        float f32Target = f32InitialHz + (iSegment == 1 ? 5.0F : 0.0F);
        for (int iSample = 0; iSample < 15000; ++iSample)
        {
            f64Phase += 6.283185307179586 * f32Target * stSogiConfig.f32SampleTimeSec;
            float f32Alpha = (1.0F + f32Unbalance) * (float)cos(f64Phase);
            float f32Beta = (1.0F - f32Unbalance) * (float)sin(f64Phase);
            TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, f32Alpha, f32Beta,
                                                 &stOutput) == CONTROL_OK);
            TEST_CHECK(stepDsogiFllF32(&stCombined, f32Alpha, f32Beta, &stCombinedOutput) ==
                       CONTROL_OK);
            TEST_CHECK(stCombinedOutput.stFrequency.f32EstimatedFrequencyHz ==
                       stOutput.stFrequency.f32EstimatedFrequencyHz);
            TEST_CHECK(stCombinedOutput.stSequence.stPositive.f32Alpha ==
                       stOutput.stSequence.stPositive.f32Alpha);
            TEST_CHECK(stCombinedOutput.stSequence.stPositive.f32Beta ==
                       stOutput.stSequence.stPositive.f32Beta);
            TEST_CHECK(stCombinedOutput.stSequence.stNegative.f32Alpha ==
                       stOutput.stSequence.stNegative.f32Alpha);
            TEST_CHECK(stCombinedOutput.stSequence.stNegative.f32Beta ==
                       stOutput.stSequence.stNegative.f32Beta);
            TEST_CHECK(stAlpha.stConfig.f32FrequencyHz ==
                       stOutput.stFrequency.f32EstimatedFrequencyHz);
            TEST_CHECK(stBeta.stConfig.f32FrequencyHz ==
                       stOutput.stFrequency.f32EstimatedFrequencyHz);
            if (iSample >= 10000)
            {
                TEST_CHECK(fabsf(stOutput.stFrequency.f32EstimatedFrequencyHz - f32Target) <= 0.1F);
                TEST_CHECK(fabsf(stOutput.stAlphaSignal.f32InPhase - f32Alpha) < 0.01F);
                TEST_CHECK(fabsf(stOutput.stBetaSignal.f32InPhase - f32Beta) < 0.01F);
            }
        }
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 0.0F, 0.0F, &stOutput) ==
                   CONTROL_OK);
    }
    TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 0);
    float f32Held = stOutput.stFrequency.f32EstimatedFrequencyHz;
    for (int iSample = 0; iSample < 100; ++iSample)
    {
        TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 0.0F, 0.0F, &stOutput) ==
                   CONTROL_OK);
        TEST_CHECK(stOutput.stFrequency.f32EstimatedFrequencyHz == f32Held);
    }
    for (int iSample = 0; iSample < 10000; ++iSample)
    {
        f64Phase += 6.283185307179586 * f32InitialHz * stSogiConfig.f32SampleTimeSec;
        TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, (float)cos(f64Phase),
                                             (float)sin(f64Phase), &stOutput) == CONTROL_OK);
    }
    TEST_CHECK(stOutput.stFrequency.u16AdaptationEnabled == 1);
    TEST_CHECK(fabsf(stOutput.stFrequency.f32EstimatedFrequencyHz - f32InitialHz) <= 0.1F);
    TEST_CHECK(resetSogiF32(&stAlpha) == CONTROL_OK);
    TEST_CHECK(resetSogiF32(&stBeta) == CONTROL_OK);
    TEST_CHECK(resetFllF32(&stFll) == CONTROL_OK);
    TEST_CHECK(updateSogiFrequencyF32(&stAlpha, stFllConfig.f32InitialFrequencyHz) == CONTROL_OK);
    TEST_CHECK(updateSogiFrequencyF32(&stBeta, stFllConfig.f32InitialFrequencyHz) == CONTROL_OK);
    TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 0.0F, 0.0F, &stOutput) ==
               CONTROL_OK);
    TEST_CHECK(stOutput.stAlphaSignal.f32InPhase == 0.0F &&
               stOutput.stAlphaSignal.f32Quadrature == 0.0F);
    TEST_CHECK(stOutput.stBetaSignal.f32InPhase == 0.0F &&
               stOutput.stBetaSignal.f32Quadrature == 0.0F);
    TEST_CHECK(stOutput.stFrequency.f32EstimatedFrequencyHz == f32InitialHz);
    return EXIT_SUCCESS;
}

int main(void)
{
    TEST_CHECK(checkTracking(50.0F, 0.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.0F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(50.0F, 0.3F) == EXIT_SUCCESS);
    TEST_CHECK(checkTracking(60.0F, 0.3F) == EXIT_SUCCESS);
    f32SogiConfig stSogiConfig = {50.0F, 1.41421356237F, 0.0001F};
    f32FllConfig  stFllConfig = {50.0F, 40.0F, 70.0F, 10000.0F, 0.0001F, 0.05F};
    f32SogiState  stAlpha;
    f32SogiState  stBeta;
    f32FllState   stFll;
    TEST_CHECK(initSogiF32(&stAlpha, &stSogiConfig) == CONTROL_OK);
    TEST_CHECK(initSogiF32(&stBeta, &stSogiConfig) == CONTROL_OK);
    TEST_CHECK(initFllF32(&stFll, &stFllConfig) == CONTROL_OK);
    f32DualSogiOutput stOutput;
    TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 1.0F, 0.0F, &stOutput) ==
               CONTROL_OK);
    for (int iCase = 0; iCase < 4; ++iCase)
    {
        if (iCase >= 2)
        {
            stFllConfig.f32MinFrequencyHz = iCase == 2 ? FLT_MIN : 1.0F;
            stFllConfig.f32Gamma = 1e12F;
            stFllConfig.f32MinAmplitudePu = 0.001F;
            TEST_CHECK(initSogiF32(&stAlpha, &stSogiConfig) == CONTROL_OK);
            f32SogiConfig stBetaConfig = stSogiConfig;
            if (iCase == 3)
            {
                stBetaConfig.f32GainK = 0.00001F;
                f32SogiState stProbe;
                TEST_CHECK(initSogiF32(&stProbe, &stSogiConfig) == CONTROL_OK);
                TEST_CHECK(updateSogiFrequencyF32(&stProbe, 1.0F) == CONTROL_OK);
                TEST_CHECK(initSogiF32(&stProbe, &stBetaConfig) == CONTROL_OK);
                TEST_CHECK(updateSogiFrequencyF32(&stProbe, 1.0F) == CONTROL_NUMERIC_ERROR);
            }
            TEST_CHECK(initSogiF32(&stBeta, &stBetaConfig) == CONTROL_OK);
            TEST_CHECK(initFllF32(&stFll, &stFllConfig) == CONTROL_OK);
        }
        f32SogiState      stAlphaBefore;
        f32SogiState      stBetaBefore;
        f32FllState       stFllBefore;
        f32DualSogiOutput stOutputBefore;
        memcpy(&stAlphaBefore, &stAlpha, sizeof(stAlpha));
        memcpy(&stBetaBefore, &stBeta, sizeof(stBeta));
        memcpy(&stFllBefore, &stFll, sizeof(stFll));
        memcpy(&stOutputBefore, &stOutput, sizeof(stOutput));
        float f32Beta = iCase == 0 ? NAN : (iCase == 1 ? FLT_MAX : 1.0F);
        TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 1.0F, f32Beta, &stOutput) ==
                   (iCase == 0 ? CONTROL_INVALID_ARGUMENT : CONTROL_NUMERIC_ERROR));
        TEST_CHECK(memcmp(&stAlphaBefore, &stAlpha, sizeof(stAlpha)) == 0);
        TEST_CHECK(memcmp(&stBetaBefore, &stBeta, sizeof(stBeta)) == 0);
        TEST_CHECK(memcmp(&stFllBefore, &stFll, sizeof(stFll)) == 0);
        TEST_CHECK(memcmp(&stOutputBefore, &stOutput, sizeof(stOutput)) == 0);
    }
    TEST_CHECK(stepDualSogiFllExampleF32(NULL, &stBeta, &stFll, 0.0F, 0.0F, &stOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, NULL, &stFll, 0.0F, 0.0F, &stOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, NULL, 0.0F, 0.0F, &stOutput) ==
               CONTROL_INVALID_ARGUMENT);
    TEST_CHECK(stepDualSogiFllExampleF32(&stAlpha, &stBeta, &stFll, 0.0F, 0.0F, NULL) ==
               CONTROL_INVALID_ARGUMENT);
    return EXIT_SUCCESS;
}
