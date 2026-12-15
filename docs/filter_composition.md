# Composing independent filters and frequency tracking

SOGI and FLL are independent objects. Applications own their instances and connect numeric signals between them. The current `control/control_filter.h` exposes LPF, biquad, SOGI and FLL through direct declarations and included headers. Individual SOGI/FLL files still exist in the implemented baseline.

The [target design](remake_design.md) requires all filter declarations and implementations in `control_filter.h/.c`, with the individual files removed. This physical consolidation preserves independent objects and public operations; it does not imply separate object files at link time. The [execution plan](superpowers/plans/2026-12-15-eptlib-numerical-foundations.md) covers migration of callers, tests and build lists. The contracts and results below describe current implemented behavior, not completion of that migration.

| Object | Inputs | Outputs | Ownership |
| --- | --- | --- | --- |
| `f32SogiState` | Input sample; center frequency through `updateSogiFrequencyF32` | In-phase and lagging quadrature | Its own coefficients and signal histories |
| `f32FllState` | Frequency-error product and signal power, both in pu² | Estimated frequency and adaptation flag | Its own frequency integrator |
| `f32SogiFllState` | One pu input sample | Signal pair and frequency | Optional convenience composition of one SOGI and one FLL |

The FLL has no SOGI pointer, axis count, damping-gain setting, or callbacks. The application chooses the error detector, axis weights, and destination filters. All connected signals must use consistent units, sample periods, scaling, and sign conventions. This interface does not automatically make an arbitrary detector a stable frequency loop.

## Single-channel composition

For a SOGI with a quadrature output that lags by 90 degrees, form:

```text
errorProduct = (input - inPhase) * quadrature
signalPower  = inPhase² + quadrature²
```

Call `stepFllF32` with those two values. A positive error product reduces the estimated frequency; a negative product increases it. The FLL integrates `-gamma*errorProduct*Ts`, limits its angular-frequency state, and holds the estimate if signal power is below `minAmplitude²`.

Apply the successful frequency result using `updateSogiFrequencyF32`. This changes coefficients and center frequency without clearing any input/output histories. Current outputs use current coefficients; the updated frequency affects the next sample. `initSogiF32` changes configuration and clears histories, so it is not the per-sample retuning operation.

Applications can call these public APIs directly. [control_sogi_fll.c](../source/control_sogi_fll.c) provides a ready-made single-channel transaction using the same independent APIs. Its frequency integrator is an `f32FllState`; it contains no separate FLL algorithm.

## Two-axis DSOGI-FLL composition

Instantiate two `f32SogiState` objects for stationary alpha and beta inputs and one `f32FllState` for their common frequency. Initialize both SOGIs at the FLL initial frequency with matching sample periods. For a three-phase source, [Clarke](../include/control/control_frame.h) can provide alpha and beta; the application sets the pu base before frequency tracking.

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

The example accepts caller-owned objects rather than owning a combined state. It demonstrates two-axis filtering and common-frequency adaptation. Positive/negative-sequence extraction, PLL phase estimation, DC rejection, and harmonic decoupling are separate signal-processing operations. The [Imperix DSOGI discussion](https://imperix.com/doc/implementation/sogi-pll) describes the distinction between orthogonal filters and sequence extraction.

## Atomic updates and reset

Each primitive preserves its own state and output on error. A series of successful calls followed by a failed call does not automatically undo the earlier calls. For an all-or-nothing composition:

1. Copy the participating state objects to local candidates.
2. Process signals, form and validate detector inputs, run FLL, and update candidate coefficients.
3. Commit all candidates and outputs only after every operation succeeds.

Both the optional single-channel composition and the two-axis example implement this sequence. Tests include a failure in the second axis after the first axis processed a sample, detector overflow, and a second-axis retuning failure after the first axis retuned successfully.

`resetSogiF32` clears histories and retains the current center frequency. `resetFllF32` restores the configured initial frequency without modifying any filter. To restart a composed loop, reset each object and call `updateSogiFrequencyF32` on each SOGI with the FLL's configured initial frequency. Alternatively, reinitialize all objects from the application's saved configurations. Serialize access to all participating objects during a composition or reset.

## Verification

`test_fll` checks independent detector signs, known angular-frequency increments, bounds without windup, threshold equality, low-signal hold, reset, configuration copies, and failure preservation. `test_sogi` checks public retuning and history preservation. Existing single-channel reference tests validate the optional composition.

`test_frequency_tracking` runs 50→55→50 Hz and 60→65→60 Hz with balanced inputs and with `alpha=1.3*cos(theta)`, `beta=0.7*sin(theta)`. After each transition, frequency must stay within ±0.1 Hz from one second onward in a 1.5-second segment; in-phase sample errors must stay below 0.01 pu over that interval. It also tests signal loss/restart, coordinated reset, and complete rollback. These are host checks for the stated conditions, not qualification of every DSOGI-FLL design.
