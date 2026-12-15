# EPTLIB remake design

Status: planned, 2026-12-15. This document specifies the destination architecture. [Numerical contracts](numerical_contract.md) describe the currently implemented subset until each planned change is delivered.

## Goal and constraints

Preserve every reusable capability in the [EPTLIB inventory](eptlib_inventory.csv), independent of application usage, and retain the remake's existing ramp and SOGI/FLL operations. Algorithms and mechanisms may improve; their available functional scope must not shrink. Remove DSP device dependencies. Each original operation has a numerical/value-processing destination or an explicit application-owned device responsibility. No original API, ABI, register layout or erroneous arithmetic must be reproduced merely for compatibility.

Use C11, caller-owned storage, explicit initialization/reset/step operations, no dynamic allocation, no mutable global control state, and no SDK dependencies in the numerical library. Follow [CODE_STYLE.md](../CODE_STYLE.md) without unrelated reformatting. Documentation and comments are English. Public numerical operations return `CONTROL_STATUS` and preserve state and outputs on failure. Saturation within a specified policy is success. Application device operations have separate failure contracts because hardware writes cannot generally be undone.

Independent objects are the unit of composition. Files group related algorithms; file separation is not a condition of independence. No generic runtime algorithm registry, virtual interface, or universal HAL is needed.

## Target files and build ownership

| Public header / source basename | Responsibility |
| --- | --- |
| `pelib_status` | Status and numeric-format checks |
| `pelib_limit` | Two-sided/one-sided saturation and periodic wrapping |
| `pelib_util` | Typed affine maps, numerical constants and checked quantization |
| `pelib_ramp` | Independent rise/fall slew state |
| `pelib_filter` | All first/second-order filters, SOGI, FLL, sequence extraction and optional SOGI-FLL/DSOGI-FLL compositions; future MAF/DC-SOGI/MSOGI filter operations also belong here |
| `pelib_pid` | P/I/D primitives, P/PI/PD/PID compositions, derivative filtering and saturation policies |
| `pelib_sensor` | Linear conversion, offset calibration, NTC conversion and external-ADC value decoding |
| `pelib_frame` | Phase/line/alpha-beta/dq transforms, magnitude, normalization, sequence-frame transforms, angles and trigonometry |
| `pelib_pll` | Detector-independent phase loop, SRF/SOGI/DSRF synchronization compositions; uses public filters, controllers and frame operations |
| `pelib_svpwm` | Modulation and third-harmonic injection; normalized duties |
| `pelib_pwm` | Device-independent period/duty/phase/dead-time calculations and checked timer-count conversion |
| `pelib_io` | Typed sample conversion, CAN payload/DAC word encoding and bus timing values; no actual I/O |
| `pelib_buck`, `pelib_buckboost` | Reusable converter loops and modulation commands |
| `pelib_pfc_1p`, `pelib_pfc_3p` | Reusable estimator/current/voltage algorithms and their value structures |

These headers live in `include/pelib/`; their `.c` files live in `source/`. Both precisions reside in the same family pair. Keep algorithm-specific tests and reference generators separate for readability. Private filter helpers also stay in `pelib_filter.c`; do not recreate per-filter implementation files through includes.

The library contains no TI adapter target, register wrapper or DSP-specific header. Applications supply decoded samples and clocks/count constraints, consume computed values/frames, and perform device configuration, transport and interrupts using their chosen SDK. CPU ownership, GPIO selection, PWM action qualifiers/SOC/ISR/sync routing and peripheral start/stop remain explicit application responsibilities. Preserve these integration requirements in `docs/io_integration.md`, not through empty library stubs or an invented universal HAL.

All `pelib` sources are explicit in CMake. The dependency scanner continues to scan the complete `include/pelib/` and `source/` tree. CCS is an optional development environment; retain unrelated user settings and do not introduce SDK includes into the library project. Project visibility and compilation exclusion are different concerns. Core build/test completion must not depend on selecting a DSP or a board.

## Precision and numerical policy

F32 means binary32 `float`. F64 means binary64 `double`, checked through `FLT_RADIX`, `DBL_MANT_DIG == 53` and `DBL_MAX_EXP == 1024`; do not infer precision from a type name or byte size. F64 is a required host capability for every numerical family, including current remake additions. Do not silently route F64 through float or assume `long double` is wider than double.

Provide `PELIB_ENABLE_F64`, default ON, as a build/public-header definition. With it OFF, F64 declarations and definitions are unavailable. The implemented F32 coefficient-design path still requires binary64 `double`, so disabling F64 does not qualify a narrower-double ABI. Such a configuration is rejected until a separately validated intermediate-precision path is implemented. Test both build settings. Selecting an ABI is part of target qualification, not a hidden cast workaround.

Use seconds, Hz, rad and rad/s in public names and documentation. Fixed-width integer mapping operations require the corresponding standard types; reject unsupported widths at compile time. Never assume `CHAR_BIT == 8` for wire data or C2000 memory. CAN octets and ADC bit fields are encoded with masks/shifts, not union layout.

## Filter contracts

All declarations and definitions move into `pelib_filter.h/.c`. Retain `f32SogiState`, `f32FllState` and their separate APIs. FLL takes detector error product and signal power, with no SOGI pointer or axis count. Retuning preserves histories. Resetting SOGI and resetting FLL retain their documented distinct behavior; a composed reset coordinates them explicitly.

Use the existing direct-form-I biquad denominator convention, `1 + a1*z^-1 + a2*z^-2`, with subtractive feedback. Add APF2 to the existing biquad design family. Provide a first-order state/config family for bilinear LPF1, HPF1 and APF1; preserve the existing exponential `f32Lpf1State` contract under its current API. The difference must be explicit in names/documentation, rather than silently changing sensor responses.

Preserve the generic filter state's custom-coefficient capability through public coefficient initialization/update operations, not application mutation of state internals. A normalized coefficient value type carries b0/b1/b2/a1/a2. Validate finite coefficients and stored-precision stability; a successful update preserves histories. Explicit history seeding enables warm starts. These operations also permit independently specified numerator gain without forcing all uses through a preset constructor.

| Design | Required specification |
| --- | --- |
| Exponential LPF1 | Existing matched-pole alpha and lifecycle retained |
| Bilinear LPF1 / HPF1 / APF1 | Positive cutoff and Ts, cutoff below Nyquist; prewarp the requested digital cutoff; publish transfer function and sign convention |
| Biquad LPF2 / HPF2 / BPF2 / Notch2 / APF2 | Center/cutoff Hz, positive Q and Ts; unity passband/center convention as applicable; APF has unit magnitude |
| Band-pass/stop by edges | `0 < lowerHz < upperHz < Fs/2`; prewarp both edges, derive center and bandwidth, then transform the analog two-pole prototype. Original “1st” and “2st” entry points map to documented band capabilities, not fictitious one-pole bands. Center/Q remains independently available. |
| SOGI and FLL | Existing signal polarity, adaptation, low-signal gate, retuning and failure contracts; F64 counterparts |
| Sequence extraction | From in-phase/lagging-quadrature alpha/beta values, return positive and negative stationary vectors without owning any filter or FLL |

For sequence extraction, with positive rotation `alpha=cos(theta)`, `beta=sin(theta)` and lagging quadrature: `alpha+=(dAlpha-qBeta)/2`, `beta+=(qAlpha+dBeta)/2`, `alpha-=(dAlpha+qBeta)/2`, `beta-=(dBeta-qAlpha)/2`. Validate reconstruction and sign using both rotation directions before connecting tracking. Convenience compositions must use these public primitives, with candidate-copy transactions across participating states.

MAF, DC-rejecting SOGI and MSOGI are retained in the extension roadmap. They will use this same file pair; no new filter source is allowed merely to host one object.

## Controller contracts

Move PI to `pelib_pid.h/.c` and preserve the current PI API behavior during the file move. Expose independent P, I and D term operations and named P/PI/PD/PID compositions in F32/F64. A caller can use terms directly; a composite owns its term states and invokes the same term equations. No hidden global scratch space.

The expanded controller contract is:

- P: `Kp*error`; term gains may be finite signed values in the full API. I: forward integration `I += Ki*Ts*error` with independently specified integral bounds.
- D: `Kd*(input-previous)/Ts`, optionally followed by the shared LPF primitive. The caller can supply error or negative measurement as the derivative input; no forced setpoint differentiation. A sample-difference gain converts as `KdPhysical = KdSample*Ts`.
- Composition: `rawOutput = gain*(P+I+D)+correction`, followed by optional final output bounds. Gain and correction are per-step finite values; gain may be negative or zero.
- Offer integral clamping and conditional integration explicitly. Integral clamping alone retains the original capability. Conditional integration checks the actual output effect `gain*deltaI`; it must work for negative gain. Final output limiting is independent of integral limiting.
- Bounds need not contain zero. Initialize or reset I to a documented feasible seed (zero clamped to its bounds); expose a seed operation for I and previous derivative input. An unfiltered derivative initialized at zero may kick on its first nonzero input; seeding deliberately avoids it.
- A failed composite operation commits none of its term states or outputs. Initialization fills every field, including derivative history. Preserve current `stepPiF32` as the documented simple configuration and add explicit full-controller entry points without silently changing its behavior.

Back-calculation, manual/automatic tracking and gain scheduling are not present in the audited original API. Record them as extension requirements, not as excuses to omit the complete P/PI/PD/PID family. Derivative filter implementation belongs to `pelib_filter`, even when its state is owned by a D term.

## Sensors, utilities and frames

Sensor conversion is `(raw-offset)*gain+correction`; offset and correction are distinct values. The expanded contract accepts zero gain, producing the correction value, as well as either gain polarity. Keep optional measurement filtering. A separate calibration state accepts raw samples for an explicit count, filters the offset estimate, exposes remaining count/completion and applies the result only through public operations. Calibration must not silently start during ordinary measurement stepping. NTC resistance and temperature conversion accept physical divider voltage and beta-model parameters; acquisition stays outside the core. The 18-bit ADC decoder accepts either a payload or two ordered 10-bit receive words with trailing padding, without compiler bit fields.

Two-sided and one-sided limits, affine maps, angle wrapping, half-circle folding, line conversions and normalization are separately available operations. Range wrapping uses `[lower,upper)` for a positive finite width and handles multiple turns; saturation still permits equal bounds. Line-to-phase conversion declares zero common mode because line measurements cannot recover it. Existing Clarke/Park zero-sequence preservation remains intact. Normalization divides every component, including zero sequence, by the planar magnitude; a zero plane returns an argument error and preserves output. Cached sine/cosine pairs are accepted through explicit Park operations, alongside angle-based calls.

Integer maps define endpoint ordering, extrapolation, rounding toward zero and overflow errors; use checked wider integer arithmetic or quotient/remainder decomposition. Do not route all integers through float. Expose float/double maps separately. DAC value processing accepts typed samples and uses checked mapping to a configured code range; applications transmit the resulting words. No generic untyped data registry is required.

## Synchronization, modulation and converter composition

PLL owns a controller, frequency filter and angle state; nominal frequency, limits, cutoff and Ts are configuration. The basic loop accepts detector error. SRF/SOGI/DSRF compositions use public transforms and filters. DSRF positive/negative decoupling is not hidden inside an inaccessible monolithic PLL. FLL and PLL remain separate frequency and phase operations.

SVPWM accepts stationary-vector input directly and rotating-vector plus angle through a separate public entry point. Determine sector from the requested voltage vector. Preserve the angle-oriented use case through explicit conversion, not an assumption that voltage-vector angle equals frame angle. Normalized duties are the primary result. A separate checked count conversion handles timer period, rounding and endpoint saturation. Third-harmonic injection has its own specified waveform and duty contract. Overmodulation uses one scale calculated before either dwell time changes.

Buck, buck-boost, PFC1 and PFC3 remain reusable numerical modules. Preserve independently callable outer loop, inner loop, estimator, feedforward and duty operations identified in the inventory. Publish intermediate value outputs needed for composition instead of requiring applications to mutate nested state. Sampling and loop-rate scheduling belong to the application. Physical parameters, nominal frequency and tuning constants must be explicit. Host models demonstrate numerical behavior; only board tests can qualify plant control and timing.

## Migration and completion

The filter migration deletes `include/pelib/pelib_sogi.h`, `pelib_fll.h`, `pelib_sogi_fll.h` and their three `source/` counterparts after moving their contents. The controller migration deletes `pelib_pi.h/.c` after moving its content. Do not leave forwarding headers or duplicate implementations. These are intentional include-path changes, documented with replacement includes.

Update source/header lists, tests, examples, standalone compile commands, README and contracts in the same migration commits. Keep test names by algorithm. Move first, verify unchanged behavior, then extend algorithms in separate commits. No stage is complete just because a declaration, convenience wrapper, example, or roadmap entry exists.
