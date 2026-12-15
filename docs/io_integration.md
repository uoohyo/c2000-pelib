# Application integration

The library accepts numerical values and owns numerical histories. The application
owns acquisition, scheduling, device configuration and output transport. No library
object stores a register address or performs acquisition.

## Sensor values and NTC conversion

Supply each decoded scalar sample to `stepSensorF32/F64`. Sensor configuration
specifies gain, offset, correction, sample period and optional low-pass filtering.
The application defines physical units and validates sample freshness and clipping.

Offset calibration is independently callable through `init/step/resetSensorOffsetF32/F64`.
Collect the configured number of valid samples under the intended zero-input
condition, then apply the resulting offset using `setSensorOffsetF32/F64`.
Ordinary measurement stepping does not start calibration.

NTC processing uses `computeNtcResistanceF32/F64` and `convertNtcF32/F64` with
physical divider voltages and beta-model parameters. Configuration contains
physical parameters and owns no acquisition reference.

## Scheduling and outputs

Process each fresh sample once at the configured sample period. Keep independent
state for each signal and loop. If a multi-object operation must be atomic, use
candidate copies and publish them only after every status succeeds.

PID and PLL outputs are numerical values. SVPWM returns normalized phase duties.
The consuming application maps these values to its device interface and owns
fault handling, protection and execution timing.

Host tests verify conversion, calibration, resistance, temperature and numerical
composition. CCS checks compilation and linking; neither qualifies device execution.
