# Numerical foundation implementation plan

**Goal:** Complete v0.2 without dropping original capabilities or changing validated behavior during file-only migrations.

**Architecture / tech stack:** Family-based C11 header/source pairs, independent state, F32/F64, existing CMake/CTest and Python reference tooling.

**Specification:** [Design](../../remake_design.md), [review](../../eptlib_capability_review.md), [inventory](../../eptlib_inventory.csv). Apply the global constraints and verification cycle in the [parent plan](2026-12-15-eptlib-remake.md).

**Review focus:** Physical filter consolidation, dual precision, first-order versus band order, independent PID terms, sensor calibration, overflow and exact caller migration.

## Filter consolidation

Modify `include/pelib/pelib_filter.h`, `source/pelib_filter.c`, `CMakeLists.txt`, `tests/test_headers.c`, algorithm tests that include the moved headers, `examples/frequency_tracking.h/.c`, and affected docs. Locate every other dependency before moving:

```sh
rg -n 'pelib_(sogi|fll|sogi_fll)' include source tests examples CMakeLists.txt README.md docs .github
```

Move public types/declarations from `pelib_sogi.h`, `pelib_fll.h`, `pelib_sogi_fll.h` into `pelib_filter.h`. Move their implementations and private helpers into `pelib_filter.c`; resolve private-helper name collisions locally. Preserve public function names, state layouts, arithmetic order, validation, reset, low-signal behavior and transaction semantics in this work unit.

Delete all six original header/source files. Remove their explicit source entries and header-isolation entries from CMake. Update every include to `pelib/pelib_filter.h` (or the established local form inside library headers). Keep `test_sogi.c`, `test_fll.c` and `test_sogi_fll.c` as separate algorithm tests. Do not leave umbrella includes, forwarding headers or implementation `.c` includes.

Establish the current passing Debug/Release baseline, perform the move, then run the same tests and format/dependency checks. Link minimal FLL-only, SOGI-only, single-channel and two-axis consumers using the unified source/header and its actual dependencies. Independence means independent state/API, not a separate object file; document any archive code-size effect and measure target section elimination during qualification.

Acceptance: no old filter files remain, no active include/build references remain, all current numerical fixtures pass unchanged. Historical evidence and this deletion checklist may still name removed paths. Update standalone commands in `docs/portability.md` to actual unified dependencies and clearly distinguish historical validation records from new results.

Commit: `♻️ Consolidate filter implementations and public APIs`.

## Precision foundation

Modify `pelib_status.h`, CMake public definitions, header tests, numerical/portability docs and test support. Add `tests/test_precision.c`; register its compile/link checks. Keep checks independent of byte size. Define `PELIB_ENABLE_F64` default ON consistently for CMake and direct consumers. Validate F32 format and, when enabled, binary64 `double`; guard F64 declarations/definitions consistently. Verify F32 coefficient-design intermediate requirements as specified in the design.

Test enabled and disabled builds, repeated standalone headers and a consumer linked against the corresponding configuration. A deliberately unsupported numeric format must fail compilation with a useful diagnostic. Do not claim a target ABI works without an actual compiler check.

Extend test helpers with meaningful F64 comparisons, including extreme finite subtraction without overflow-induced false acceptance. Preserve checks under `NDEBUG`. Use exact/analytical expected values and greater-precision offline vectors where cancellation or recurrence error needs them; the production implementation is never its own oracle.

Commit: `✨ Define dual-precision build and validation contracts`.

## Complete filters

Only production files: `pelib_filter.h/.c`. Extend `tests/test_filter.c`, `test_lpf1.c`, `test_sogi.c`, `test_fll.c`, `test_sogi_fll.c`; add `tests/test_filter_f64.c`. Extend `tools/generate_filter_reference.py`, `tools/generate_sogi_reference.py`, `tools/generate_sogi_fll_reference.py` and their `tests/reference/` fixtures as the corresponding behavior expands. Do not create a second coefficient engine or a separate APF/SOGI/FLL source.

Required public surface (F64 counterparts replace F32/float/f32 consistently):

```c
CONTROL_STATUS initLowpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz, float f32SampleTimeSec);
CONTROL_STATUS initHighpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz, float f32SampleTimeSec);
CONTROL_STATUS initAllpassFirstOrderF32(f32FirstOrderState* pstState, float f32CutoffHz, float f32SampleTimeSec);
CONTROL_STATUS stepFirstOrderF32(f32FirstOrderState* pstState, float f32Input, float* pf32Output);
CONTROL_STATUS resetFirstOrderF32(f32FirstOrderState* pstState);
CONTROL_STATUS initAllpassBiquadF32(f32BiquadState* pstState, float f32FrequencyHz, float f32Q, float f32SampleTimeSec);
CONTROL_STATUS initBandpassEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz, float f32SampleTimeSec);
CONTROL_STATUS initBandstopEdgesF32(f32BiquadState* pstState, float f32LowerHz, float f32UpperHz, float f32SampleTimeSec);
CONTROL_STATUS initBiquadCoefficientsF32(f32BiquadState* pstState, const f32BiquadCoefficients* pstCoefficients);
CONTROL_STATUS updateBiquadCoefficientsF32(f32BiquadState* pstState, const f32BiquadCoefficients* pstCoefficients);
CONTROL_STATUS seedBiquadF32(f32BiquadState* pstState, const f32BiquadHistory* pstHistory);
```

`f32FirstOrderState` owns normalized coefficients and previous input/output. Existing `initLpf1F32`, biquad constructors, SOGI/FLL and optional composition APIs retain their contracts and gain matching F64 types/functions. The first-order bilinear constructors are explicitly distinct from exponential LPF1. All initialization/reset operations fill history deterministically.

`f32BiquadCoefficients` holds normalized b0/b1/b2/a1/a2; `f32BiquadHistory` holds the two prior inputs and outputs. Validate coefficients with the same finite/stability rules as preset constructors, preserve histories on coefficient update and validate seed values. Test a user-designed gain-scaled stable section, rejection of unstable coefficients, warm-start continuation and rollback. This replaces the original public coefficient fields' configurability with an explicit safe API; presets are not the only supported use.

Publish the chosen transfer functions before implementation. Use bilinear prewarping for first-order designs and both band edges. Center/Q constructors stay available independently. Original band APIs accept edges and, for some variants, Q: explain that two exact edges determine a two-pole bandwidth/Q, so inconsistent edge/Q triples cannot define three independent shape constraints. Preserve independently selectable center, bandwidth/Q and gain through explicit documented parameterization rather than copying dimensionally inconsistent coefficients or falsely claiming exact original response equivalence.

Checks: DC/Nyquist and center gain, APF magnitude and phase, known cutoff response, band edges, impulse/step/sine response, pole stability after stored-precision rounding, low/high cutoff and Q, long-run bounded output, invalid/reversed edges, nonfinite/overflow, state preservation and instances. APF tests must verify phase, not merely unity amplitude. Use analytical transfer functions for frequency checks; use separately derived recurrence/high-precision vectors for transients. Set per-case tolerances before comparing production results; retain existing tolerances for unchanged behavior.

Split commits into first-order/APF, band-edge coverage, and F64/current tracking parity. Each commit must compile and pass its own focused tests. Closing this unit requires every filter inventory row mapped, not just APF added.

## Complete sensors

Modify `pelib_sensor.h/.c`, `tests/test_sensor.c`, `examples/control_loop.c` configuration, related reference fixtures and contracts. Add `tests/test_sensor_calibration.c`, `test_ntc.c` and precision cases; update CMake test lists. Keep hardware acquisition external.

Extend sensor config with an additive correction field, explicitly initialized by every caller. Preserve the zero-correction behavior. Add F64 conversion/filtering. Define `f32SensorOffsetConfig` with initial raw offset, sample count, cutoff and Ts; `f32SensorOffsetState` with owned LPF and remaining count; output contains raw offset and completion. Provide `initSensorOffsetF32`, `stepSensorOffsetF32`, `resetSensorOffsetF32` and F64 counterparts. Successful steps decrement once; exhausted calibration holds exactly; count zero means already complete. Invalid samples do not consume count. Seed calibration LPF to the configured initial estimate through a public filter-seed operation in `pelib_filter`, not direct external history writes.

Provide `setSensorOffsetF32(state, offset)` and F64 to apply a finite raw offset while preserving measurement-filter history. The application chooses when to apply calibration. Add a public `seedFirstOrderF32(state, input, output)` with F64 equivalent if used by calibration; validate both history values and keep coefficients unchanged.

`convertNtcF32(config, voltage, temperatureOut)` and F64 use a config with supply voltage, series resistance, nominal resistance, reference temperature in Celsius and positive beta in kelvin. For the audited divider orientation, compute resistance from measured voltage, then temperature. Reject zero/full-supply voltage, nonpositive resistance/beta, invalid absolute temperature and nonfinite results with unchanged output. The measurement LPF and ADC are composed externally.

Expose divider resistance through `computeNtcResistanceF32/F64` as well as temperature conversion. The original NTC state exposes both quantities. Add `decodeAdc18Serial` for high/low 10-bit receive words with two trailing padding bits, preserving the audited module payload layout independently of acquisition.

Add `decodeAdc18` to convert an explicit unsigned 18-bit word to a signed `int32_t`; reject upper bits rather than depending on compiler bit-field layout. Validate original module bit ordering in the portable serial-word decoder before feeding this operation; acquisition remains in the application.

Checks: independent offset/gain/correction, negative/zero gain, filter bypass, initial calibration estimate, exact count/end/restart, invalid sample rollback, repeated application of offset, known NTC reference point and divider extremes, signed-code min/zero/max and sign extension, F64 integer-resolution preservation. Run the integration example after config changes.

Commits: correction/F64 conversion; offset calibration; NTC/ADC decoding, each with its own tests.

## Complete controller family

First move `pelib_pi.h/.c` into `pelib_pid.h/.c`, preserving all current public PI behavior. Delete the original pair, update CMake/header isolation and all includes in tests/examples/docs. Run current PI/example tests unchanged. Commit this migration independently.

Then add independent `f32PTermConfig`, `f32ITermConfig/State`, `f32DTermConfig/State` (and F64). P stores Kp in config and uses a stateless `computePTermF32(config, error, output)` operation. I and D have public `init`, `step`, `reset` and `seed` operations. I has Ki/Ts/independent bounds and accumulated value; D has Kd/Ts, optional cutoff and prior input/filter history. D filtering reuses public filter primitives. The original P term's stored result maps to the caller-owned output; it does not require extra mutable state.

Full controller types are `f32PCtrlState`, `f32PiCtrlState`, `f32PdCtrlState`, `f32PidCtrlState` and corresponding configs/F64 types. Each config contains only applicable term configs, optional final bounds, and the applicable integral policy. Full step calls take error, derivative input where applicable, gain, correction and output. Example signature:

```c
CONTROL_STATUS stepPidCtrlF32(f32PidCtrlState* pstState, float f32Error, float f32DerivativeInput,
                             float f32Gain, float f32Correction, float* pf32Output);
CONTROL_STATUS seedPidCtrlF32(f32PidCtrlState* pstState, float f32Integral, float f32DerivativeInput);
```

P/PI omit derivative input; P/PD omit integral policy. Use `initPCtrlF32`, `initPiCtrlF32`, `initPdCtrlF32`, `initPidCtrlF32` and matching reset/step names. Full term configs accept finite signed gains; conditional integration uses the actual signed integral/output increment. The simple existing `initPiF32/stepPiF32/resetPiF32` remains available in the unified header with its existing behavior. Share arithmetic where contracts match; do not change that API's anti-windup during the file move.

Implement the equations and bounds from the design: physical Kd/Ts, gain/correction after summation, independent integral and final bounds, integral-clamp and conditional modes, signed/zero gain support, deterministic derivative history and explicit seeding. Define behavior for bounds excluding zero and for a seed outside integral bounds (reject). Preserve all state/output on any invalid intermediate.

Checks: pure P/I/D analytical cases; P/PI/PD/PID equivalence to term composition; original-style sample-gain conversion; distinct correction versus gain; negative/zero gain; output and integral saturation independently; recovery with reversed error; derivative kick with error versus negative measurement; filter attenuation; seeded first sample; nonzero-filled initialization; F32/F64; overflow rollback after a term has calculated successfully. Test simple PI regressions throughout.

Commit terms, full compositions, and integration/docs in separately passing units. Do not add back-calculation or runtime controller switching in this baseline work.

## Limits, utilities and ramp

Modify `pelib_limit.h/.c`, `pelib_ramp.h/.c` and their tests. Add `pelib_util.h/.c`, `tests/test_util.c` and CMake/header entries. Reuse standard math; no new runtime dependency.

Provide `limitUpperF32/F64`, `limitLowerF32/F64`, `wrapF32/F64` and F64 bounded clamp. Wrap takes value/lower/upper/output, requires positive finite representable width, returns `[lower,upper)` for multiple turns; equal saturation bounds remain valid. Extend ramp to F64 without changing asymmetric rate or reset contracts.

Provide `mapI16`, `mapI32`, `mapU16`, `mapU32`, `mapF32`, `mapF64`, with input, input endpoints, output endpoints and an output pointer. Allow reversed endpoints, reject equal input endpoints, specify extrapolation and integer rounding toward zero, and reject unrepresentable results. Use checked wider arithmetic; signed 32-bit full-range products can exceed signed 64-bit, so a naive int64 multiply is not sufficient. Include quotient/remainder or checked unsigned-magnitude handling. Add checked real-to-code quantization used by DAC and modulation, including `0..4095` endpoint cases and supported signed/unsigned 64-bit sample inputs without float truncation.

Map numerical macros to named `CONTROL_` constants at the relevant precision. Map generic TRUE/FALSE/type tags to standard boolean and explicit sample types rather than recreating global macro pollution. Every such inventory row records this replacement. Preserve RPM/radian and degree constants as documented values or conversion operations.

Checks: endpoint/reversed/extrapolated maps, integer extrema/overflow, zero-width domains, negative/multi-turn wrapping, upper endpoint convention, NaN/Infinity, DAC code endpoints and quantization; ramp zero-rate, asymmetric steps, reset and failure cases in both precisions.

Commit limits/wrapping, maps/constants, and ramp F64 separately.

## Frames and angles

Modify `pelib_frame.h/.c`, `tests/test_frame.c`; add `tests/test_frame_f64.c` and `test_angle.c`. Use complete types in this family: three-phase, line (`ab/bc/ca`), stationary, rotating, angle (`rad/radPerSec`) and sin/cos pair. Preserve current zero-sequence contracts.

Provide F64 counterparts of existing transforms; `phaseToLineF32`, `lineToPhaseF32`, `twoLineToPhaseF32`, `twoLineToStationaryF32`; stationary/rotating magnitude and normalization; `stepAngleF32`, `compensateAngleF32`, `foldAngleHalfRangeF32`, `trigonometricF32`, `trigonometricDoubleAngleF32`, all with F64 counterparts. Scalar inputs are values, compound inputs const pointers, results output pointers; return `CONTROL_STATUS`. Constructors in the inventory map to documented zero-value initialization or an init operation where a valid nonzero invariant is necessary (sin/cos at zero angle is 0/1).

For three supplied line values require consistency within a published scale-relative tolerance or reject; two supplied line values reconstruct the third. Line-to-phase sets zero common mode. Magnitude uses stable hypot-style calculation; zero normalization is invalid. Angle stepping/compensation wraps to `[0,2*pi)`; half-range folding is modulo pi, not angle/2. Provide positive/negative Park and decoupling value operations needed by DSRF without requiring PLL state.

Checks: balanced/unbalanced/zero-sequence round trips, valid and inconsistent line triples, exact angle axes, negative speed/multiple revolutions, half-range endpoints, zero/extreme normalization, both sequence rotations, state/output preservation, both precisions. Close v0.2 with the parent plan's full matrix and inventory review.
