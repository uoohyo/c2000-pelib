# Portable control library roadmap

The goal is a DSP- and MCU-independent control library built around explicit C object lifecycles and composition. No compatibility layer is provided for an existing library's API, ABI, or types.

## Current scope

All v0.1 core modules and the host integration example are implemented. Acceptance checks pass on the environments listed in [portability.md](portability.md). [validation.md](validation.md) records numerical conditions, tolerances, and measured limits. This completion covers source and host behavior, not a published release or MCU qualification.

## Implemented v0.1 scope

| Stage | Deliverable | Acceptance criteria |
| --- | --- | --- |
| Public API | State objects, value operations, ownership, error and output contracts | Initialization, execution, and reset through public functions alone |
| Limiter | Scalar lower and upper bounds | Equal/reversed bounds, NaN, Infinity, NULL, and output preservation on failure |
| Ramp and PI | Rise/fall rate limiting, PI integration, output limits, and anti-windup | Sample timing, saturation recovery, instance independence, reset, and failure preservation |
| Basic filters | LPF1 and shared biquad LPF, HPF, BPF, and Notch processing | Stable coefficients, time/frequency responses, and independent double-precision references |
| Sensor | Offset correction, linear scaling, and optional LPF | Units, polarity, bypass, filter composition, and complete preservation on failure |
| SOGI | In-phase and quadrature outputs | Prewarped discretization, amplitude, phase, DC response, and reference-model agreement |
| SOGI-FLL | Frequency estimation and center-frequency adaptation | Tracking, bounds, adaptation suspension/resumption on input loss, and history preservation |
| Coordinate transforms | Clarke/Park and inverse transforms | Amplitude invariance, zero sequence, known values, and round trips |
| Integration | Synthetic ADC input → sensor → PI → limited output | Public API use, error handling, host GCC/Clang, and Debug/Release checks |

Use the `control_` file prefix and the `F32` precision suffix for numerical functions. Follow numerical type naming such as `f32PiState`. The coordinate types are `f32ThreePhase`, `f32Stationary`, and `f32Rotating`. State structure layouts are not a stable ABI.

Place implementations in `source/control_<module>.c`, public headers in `include/control/control_<module>.h`, and tests in `tests/test_<module>.c`. The CMake `pelib` target is `STATIC` with explicit source files. Add reference generators under `tools/` and fixed vectors under `tests/reference/` when needed.

## Scope boundaries

PID, SVPWM, PLL, automatic zero calibration, and advanced SOGI combinations require separate requirements and acceptance criteria. TI application examples and real-time performance targets depend on selecting an MCU and board.

Optional TI examples build independently under `examples/ti_c2000/<board>/`. The application calls DriverLib and the core separately and owns ADC sample readiness, PWM updates, and hardware protection. The default core build neither searches for nor downloads an SDK.

Follow [CODE_STYLE.md](../CODE_STYLE.md) for code presentation, [numerical_contract.md](numerical_contract.md) for common numerical contracts, and [portability.md](portability.md) for validation environments.
