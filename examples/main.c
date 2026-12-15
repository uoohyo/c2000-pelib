/*!
 * @file main.c
 * @author uoohyo
 * @date 2026-12-15
 * @brief Run the host-only control-loop demonstration.
 */

// Standard library
#include <stdio.h>
#include <stdlib.h>

// Example
#include "control_loop.h"

int main(void)
{
    float          f32Duty;
    CONTROL_STATUS eStatus = runControlLoopF32(&f32Duty);
    if (eStatus != CONTROL_OK)
    {
        fprintf(stderr, "Control-loop error: %d\n", (int)eStatus);
        return EXIT_FAILURE;
    }
    printf("Final duty: %.6f\n", (double)f32Duty);
    return EXIT_SUCCESS;
}
