# Numerical and object contracts

Common status codes are defined in `include/control/control_status.h`. The contracts below describe the implemented v0.1 API. Public headers specify argument ownership and return values.

## Platform and types

- Use C11 and standard `float` for the initial API. Check `FLT_RADIX == 2`, `FLT_MANT_DIG == 24`, and `FLT_MAX_EXP == 128` at compile time.
- Do not assume `sizeof(float) == 4` or eight-bit bytes. Do not use structure layouts as file, communication, or binary ABI formats.
- The core uses only standard C and its own headers. It has no TI SDK, register, OS, I/O, dynamic allocation, or hidden mutable global-state dependencies.
- Express sample periods in seconds, frequencies in Hz, angles in rad, and angular frequencies in rad/s. Callers define physical units and per-unit bases.
- Do not use fast-math in baseline validation. Optimizations that change nonfinite-input checks or operation ordering require contract verification.

## State and return values

| Return value | Meaning |
| --- | --- |
| `CONTROL_OK` | Successful processing, including saturation at specified limits |
| `CONTROL_INVALID_ARGUMENT` | A NULL argument, nonfinite input, or out-of-range configuration |
| `CONTROL_NUMERIC_ERROR` | A nonfinite calculation result or coefficients that fail representability or stability requirements |

A failed call preserves the existing state and output arguments. Stateless operations accept values without unnecessary state objects. Pass read-only scalars by value, configurations through `const` pointers, and the object being modified as the first state-pointer argument. Calculations that report errors use a status code and output arguments.

The caller owns storage for state objects. `init` copies validated configuration and clears history to zero, preserving an existing object on failure. `step` processes one sample. `reset` clears history while retaining configuration. Call `step` and `reset` only on successfully initialized objects.

Public structures expose storage, not permission for applications to modify coefficients or accumulated state directly. Change configuration through `init`. Applications serialize concurrent access to the same object; distinct instances do not share state. State, configuration, and output storage must not overlap.

## Composition boundaries

A sensor object owns `(input - offset) * scale` conversion and an optional shared LPF. The application owns ADC acquisition, code decoding, units, and conversion coefficients. With filtering disabled, the converted and filtered outputs are equal. With filtering enabled, history starts at zero. Failure in the nested LPF preserves the entire sensor object and its outputs.

A SOGI-FLL object owns its nested SOGI. It processes the current sample using the current coefficients; coefficients derived from the updated frequency apply to the next sample. Coefficient updates preserve history. Commit candidate state only when the entire candidate is valid. Applications must not execute nested state independently.

Use direct calls and object composition. The current scope does not require runtime algorithm switching, inheritance, virtual function tables, or a generic HAL.

## Validation rules

Use `abs(actual-reference) <= atol + rtol*abs(reference)` for numerical comparisons. Initial tolerances for normalized basic operations are `atol=1e-6` and `rtol=1e-5`. Long-running filter responses require separately justified error budgets. NaN and Infinity always fail comparison regardless of tolerance.

Test helpers require finite inputs, references, and tolerances, with nonnegative tolerances. Host comparisons use `double` intermediates to avoid overflow when subtracting opposite single-precision extremes. Each module tests error returns, state preservation, reinitialization, configuration copying, and instance independence. Do not generate expected values by calling the production functions being tested.

## Limiter, ramp, and PI

`limitF32(x, min, max, out)` accepts finite values with `min <= max`; equal limits are valid. It returns the bounded value without state. Saturation is successful processing.

The ramp starts at zero. For `delta = target - previous`, it advances by at most `riseRate*Ts` when positive or `fallRate*Ts` when negative, without crossing the target. Rates are finite and nonnegative; `Ts` is finite and positive. A zero rate holds that direction. Nonfinite intermediate differences or increments return a numeric error even if the target itself is finite.

PI uses finite `Kp >= 0`, `Ki >= 0`, `Ts > 0`, and `min <= 0 <= max`. Its integral starts at zero. Each sample evaluates:

```text
P = Kp * error
increment = (Ki * Ts) * error
candidateIntegral = integral + increment
candidateOutput = P + candidateIntegral
```

If the candidate exceeds the upper limit with a positive increment, or falls below the lower limit with a negative increment, retain the previous integral. Otherwise accept the candidate integral. Return `limit(P + acceptedIntegral, min, max)`. Thus a rejected increment does not contribute to the current output; this conditional scheme can stop just inside a limit. Both bounds may be zero. Overflow is a numeric error, not a request to saturate an infinite value. Reset clears the integral.

## Sensor and LPF1

Sensor conversion is `(input - inputOffset) * scale`. Offset uses input units; scale uses output units per input unit and may be negative but not zero. The application supplies ADC decoding, calibration, and units. Integers through magnitude `2^24` are exactly representable by binary32; larger ADC values can lose low bits.

`u16FilterEnabled` is exactly zero or one. Bypass ignores cutoff and sample-period fields and returns identical converted and filtered values. Enabled filtering owns the shared LPF1 and applies it after conversion. Both output fields and the nested state are preserved on any failure. Reset preserves conversion settings and clears LPF history. Digital filtering does not replace analog anti-aliasing or validate ADC freshness, clipping, or sensor faults.

For finite `fc > 0`, `Ts > 0`, and `fc*Ts < 0.5`, LPF1 uses:

```text
alpha = -expm1(-2*pi*fc*Ts)
y[n] = y[n-1] + alpha * (x[n] - y[n-1])
```

Initialization rejects an alpha rounded outside `(0, 1)`. This is exponential pole matching, not a guarantee of an exact digital -3 dB frequency. Zero history creates a startup transient. The unit-step response is `1 - exp(-2*pi*fc*Ts*n)` after n samples in exact arithmetic.

## Shared biquad

Finite frequency and Q must be positive, with `frequency*Ts < 0.5`. Design uses `w = 2*pi*frequency*Ts`, `a = sin(w)/(2*Q)`, and `d = 1+a`. The normalized denominator is `1 + a1*z^-1 + a2*z^-2`, with `a1 = -2*cos(w)/d` and `a2 = (1-a)/d`.

| Response | b0 | b1 | b2 |
| --- | --- | --- | --- |
| Low-pass | `(1-cos(w))/(2*d)` | `2*b0` | `b0` |
| High-pass | `(1+cos(w))/(2*d)` | `-2*b0` | `b0` |
| Band-pass, unity center gain | `a/d` | `0` | `-b0` |
| Notch | `1/d` | `a1` | `b0` |

These designs follow the [W3C Audio EQ Cookbook](https://www.w3.org/TR/audio-eq-cookbook/). Initialization computes coefficients with `double` intermediates and validates the stored float values: all finite, `abs(a2) < 1`, `1+a1+a2 > 0`, and `1-a1+a2 > 0`. The same rounded-coefficient stability checks apply to SOGI. Mathematically valid settings can be unrepresentable in float and return `CONTROL_NUMERIC_ERROR`.

Processing uses direct form I:

```text
y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
```

Reset clears both input and output histories without redesigning coefficients. All four responses share the processing implementation. BPF unity center gain does not imply constant bandwidth across Q values. A notch's finite-precision center attenuation is measured, not assumed infinite.

## SOGI

The continuous reference is `D(s)=k*w0*s/(s²+k*w0*s+w0²)` and `Q(s)=k*w0²/(s²+k*w0*s+w0²)`. Both outputs use input units. Quadrature lags in-phase by 90 degrees at center frequency. Off-center amplitudes generally differ. The basic DC response is `D(0)=0`, `Q(0)=k`; see the [SOGI transfer-function and DC discussion](https://imperix.com/doc/implementation/sogi-pll).

The implemented discretization prewarps the center frequency before applying the bilinear transform. With `t=tan(pi*f0*Ts)` and `d=1+k*t+t²`:

```text
b0 = k*t/d             D numerator = [b0, 0, -b0]
q0 = k*t*t/d           Q numerator = [q0, 2*q0, q0]
a1 = 2*(t*t-1)/d       shared denominator = [1, a1, a2]
a2 = (1-k*t+t*t)/d
```

Frequency, k, and Ts must be finite and positive, with `f0*Ts < 0.5`. Coefficients must be finite and stable after float rounding; b0 and q0 must remain positive. Input history is shared and each output has its own history. Calculate both outputs before committing either one. Public reinitialization changes frequency and clears histories. The private FLL coefficient update preserves all histories.

## SOGI-FLL

Input is pu relative to an application-defined amplitude. The non-normalized adaptation law uses `gamma` in rad/s²/pu²:

```text
error = input - inPhase
omegaCandidate = omega - gamma * error * quadrature * Ts
omega = limit(omegaCandidate, 2*pi*minHz, 2*pi*maxHz)
nextHz = limit(omega/(2*pi), minHz, maxHz)
```

The negative adaptation sign assumes the lagging quadrature convention above; the [TI FLL equations](https://software-dl.ti.com/C2000/c2000_apps_public_sw/c2000ware_sdk/digitalpowersdk/5_03_00_00/html_guide/spll__1ph__sogi__fll_8h_source.html) provide the adaptation reference. This library uses its own prewarped SOGI and does not claim TI implementation equivalence.

All configuration fields must be finite; `0 < minHz <= initialHz <= maxHz < 1/(2*Ts)` and k, gamma, Ts, and minimum amplitude must be positive. Angular-frequency limits must be representable. The angular integrator itself is bounded, preventing accumulation beyond the range. Reported Hz is also bounded against conversion rounding.

Current SOGI coefficients process the current sample. If `inPhase² + quadrature² >= minAmplitude²`, adapt frequency and design the next sample's coefficients without clearing histories. Otherwise hold the last estimate and continue signal filtering. This filtered-amplitude rule is not an immediate input-loss protection mechanism. Reset restores the configured initial frequency and clears all histories.

Signal processing, frequency adaptation, and coefficient update form one transaction. Any failure preserves the entire state and output. A configured frequency range can contain frequencies unrepresentable by the float filter; encountering one during adaptation returns a numeric error. Basic SOGI DC sensitivity remains. The output provides frequency and an adaptation flag, not PLL phase or lock detection. Low amplitudes reduce convergence speed and float updates may become too small to advance the integrator. See [measured results](validation.md#fll-tracking) for the tested conditions.

## Coordinate transforms

All components retain the input physical unit. Clarke is amplitude invariant, with phase A aligned to alpha and positive-sequence phase B lagging A by 120 degrees:

```text
alpha = (2/3)*(a - b/2 - c/2)
beta  = (b-c)/sqrt(3)
zero  = (a+b+c)/3

a = alpha + zero
b = -alpha/2 + sqrt(3)*beta/2 + zero
c = -alpha/2 - sqrt(3)*beta/2 + zero
```

Park uses theta in radians, measured from alpha toward beta:

```text
d =  alpha*cos(theta) + beta*sin(theta)
q = -alpha*sin(theta) + beta*cos(theta)

alpha = d*cos(theta) - q*sin(theta)
beta  = d*sin(theta) + q*cos(theta)
```

Zero sequence passes through unchanged. Inputs and angle must be finite; output storage is separate from input storage. A nonfinite intermediate result preserves the entire output and returns a numeric error. Large finite angles depend on the platform math library's argument reduction; validation covers the documented bounded-angle cases.
