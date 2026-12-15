# Composing independent filters and frequency tracking

SOGI and FLL are independent objects. Applications own their instances and connect numeric signals between them. All filter types and declarations are in `pelib/pelib_filter.h`, and all implementations are in `source/pelib_filter.c`, including the optional SOGI-FLL and DSOGI-FLL compositions.

Use the unified header for each primitive or composition. Independent objects do not require separate source files. A static-library consumer may retain the complete filter object unless its toolchain eliminates unused sections; no target code-size reduction is assumed. See the [target design](remake_design.md) for subsequent numerical extensions.

| Object | Inputs | Outputs | Ownership |
| --- | --- | --- | --- |
| `f32SogiState` | Input sample; center frequency through `updateSogiFrequencyF32` | In-phase and lagging quadrature | Its own coefficients and signal histories |
| `f32FllState` | Frequency-error product and signal power, both in pu² | Estimated frequency and adaptation flag | Its own frequency integrator |
| `f32SogiFllState` | One pu input sample | Signal pair and frequency | Optional convenience composition of one SOGI and one FLL |
| `f32DsogiFllState` | Alpha/beta pu samples | Signal pairs, positive/negative sequences and frequency | Optional composition of two SOGIs and one FLL |
| `extractSequenceF32` | Independent alpha/beta SOGI values | Positive/negative stationary planes | Stateless; owns no filters |

Each primitive and both optional compositions also has an `F64`/`f64` API
with binary64 state when `PELIB_ENABLE_F64=1`. The same composition and reset rules apply.

The FLL has no SOGI pointer, axis count, damping-gain setting, or callbacks. The application chooses the error detector, axis weights, and destination filters. All connected signals must use consistent units, sample periods, scaling, and sign conventions. This interface does not automatically make an arbitrary detector a stable frequency loop.

## Single-channel composition

For a SOGI with a quadrature output that lags by 90 degrees, form:

```text
errorProduct = (input - inPhase) * quadrature
signalPower  = inPhase² + quadrature²
```

Call `stepFllF32` with those two values. A positive error product reduces the estimated frequency; a negative product increases it. The FLL integrates `-gamma*errorProduct*Ts`, limits its angular-frequency state, and holds the estimate if signal power is below `minAmplitude²`.

Apply the successful frequency result using `updateSogiFrequencyF32`. This changes coefficients and center frequency without clearing any input/output histories. Current outputs use current coefficients; the updated frequency affects the next sample. `initSogiF32` changes configuration and clears histories, so it is not the per-sample retuning operation.

Applications can call these public APIs directly. [pelib_filter.c](../source/pelib_filter.c) provides a ready-made single-channel transaction using the same independent APIs. Its frequency integrator is an `f32FllState`; it contains no separate FLL algorithm.

## Two-axis DSOGI-FLL composition

Instantiate two `f32SogiState` objects for stationary alpha and beta inputs and one `f32FllState` for their common frequency. Initialize both SOGIs at the FLL initial frequency with matching sample periods. For a three-phase source, [Clarke](../include/pelib/pelib_frame.h) can provide alpha and beta; the application sets the pu base before frequency tracking.

The [two-axis example](../examples/frequency_tracking.c) uses mean detector values:

```text
errorProduct = 0.5 * ((alpha - dAlpha)*qAlpha + (beta - dBeta)*qBeta)
signalPower  = 0.5 * (dAlpha² + qAlpha² + dBeta² + qBeta²)
```

Here `dAlpha` and `qAlpha` are the alpha SOGI's in-phase and quadrature outputs, not Park-frame d/q components. The same interpretation applies to beta.

Both axis errors influence one FLL. Apply its frequency to both SOGIs after each successful adaptation. Mean weighting keeps the detector scale comparable to one unit-amplitude axis. Using a sum instead doubles both detector inputs; gamma and the amplitude threshold must be chosen for that scaling. Weighting is an application choice, not an axis mode hidden inside FLL.

```mermaid
flowchart LR
    A[alpha input] --> SA[Independent SOGI alpha]
    B[beta input] --> SB[Independent SOGI beta]
    A --> E[Mean error product and signal power]
    B --> E
    SA --> E
    SB --> E
    E --> F[Independent FLL]
    F -->|next frequency| SA
    F -->|next frequency| SB
```

The example accepts caller-owned objects rather than owning a combined state. It demonstrates two-axis filtering, independent sequence extraction and common-frequency adaptation. PLL phase estimation, DC rejection and harmonic decoupling remain separate signal-processing operations. The [Imperix DSOGI discussion](https://imperix.com/doc/implementation/sogi-pll) describes the distinction between orthogonal filters and sequence extraction.

## Atomic updates and reset

Each primitive preserves its own state and output on error. A series of successful calls followed by a failed call does not automatically undo the earlier calls. For an all-or-nothing composition:

1. Copy the participating state objects to local candidates.
2. Process signals, form and validate detector inputs, run FLL, and update candidate coefficients.
3. Commit all candidates and outputs only after every operation succeeds.

Both optional compositions and the two-axis example implement this sequence. Tests include a failure in the second axis after the first axis processed a sample, detector overflow, and a second-axis retuning failure after the first axis retuned successfully.

`resetSogiF32` clears histories and retains the current center frequency. `resetFllF32` restores the configured initial frequency without modifying any filter. To restart a composed loop, reset each object and call `updateSogiFrequencyF32` on each SOGI with the FLL's configured initial frequency. Alternatively, reinitialize all objects from the application's saved configurations. Serialize access to all participating objects during a composition or reset.

## Verification

`test_fll` checks independent detector signs, known angular-frequency increments, bounds without windup, threshold equality, low-signal hold, reset, configuration copies, and failure preservation. `test_sogi` checks public retuning and history preservation. Existing single-channel reference tests validate the optional composition.

`test_frequency_tracking` runs 50→55→50 Hz and 60→65→60 Hz with balanced inputs and with `alpha=1.3*cos(theta)`, `beta=0.7*sin(theta)`. After each transition, frequency must stay within ±0.1 Hz from one second onward in a 1.5-second segment; in-phase sample errors must stay below 0.01 pu over that interval. It also tests signal loss/restart, coordinated reset, and complete rollback. These are host checks for the stated conditions, not qualification of every DSOGI-FLL design.


## Optional DSOGI-FLL object

`initDsogiFllF32/F64` accepts the same `f32SogiFllConfig`/`f64SogiFllConfig` used by
single-channel tracking: one common damping gain, period, frequency range and adaptation
tuning. `stepDsogiFllF32/F64` calls the public SOGI, sequence-extraction and FLL primitives.
Signals and sequences use the coefficients active at the start of the sample; frequency
retuning affects the next sample. Reset restores the configured initial frequency for
both axes and clears every history. Applications needing different axis gains or detector
weights own and connect independent objects as shown in the example.

The composition's mean detector is not amplitude-normalized. Lower amplitude slows
adaptation; below the configured threshold it holds frequency while filters keep advancing.
Both precision tests verify 50→55→50 and 60→65→60 Hz, 30% negative sequence, half-amplitude
tracking, amplitude changes, signal loss/restart, DC quadrature leakage and complete rollback.
At unit amplitude, frequency error stays below 0.1 Hz after one second and sequence error
below 0.01 pu. Half-amplitude scenarios allow 12 seconds per frequency segment. The direct
F32 composition and optional object produce identical sequence/frequency outputs for the
same inputs and settings. An individual-axis retuning failure is exercised in the independent
example, where axis damping can differ.
