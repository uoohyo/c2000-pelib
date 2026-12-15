# Numerical and object contracts

Common status codes are defined in `include/pelib/pelib_status.h`. The contracts below describe the implemented API. Public headers specify argument ownership and return values.

The [remake design](remake_design.md) specifies the complete families and remaining restoration. Those planned contracts do not replace the implemented behavior below until their corresponding implementation and tests land.

## Platform and types

- Use C11, standard binary32 `float` and optional binary64 `double` APIs. Check `FLT_RADIX == 2`, `FLT_MANT_DIG == 24`, and `FLT_MAX_EXP == 128` at compile time.
- Coefficient design requires binary64 `double` (`DBL_MANT_DIG == 53`, `DBL_MAX_EXP == 1024`). `PELIB_ENABLE_F64` defaults to 1 and must be 0 or 1 consistently in the library and its consumers. Setting it to 0 disables F64 public APIs; it does not remove the F32 coefficient-design requirement.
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

The caller owns storage for state objects. `init` copies validated configuration and initializes every history to its documented seed, preserving an existing object on failure. `step` processes one sample. `reset` restores the documented initial history while retaining configuration. Call `step` and `reset` only on successfully initialized objects.

Public structures expose storage, not permission for applications to modify coefficients or accumulated state directly. Change configuration through `init`. Applications serialize concurrent access to the same object; distinct instances do not share state. State, configuration, and output storage must not overlap.

## Composition boundaries

A sensor object owns `(input - offset) * scale + correction` conversion and an optional shared LPF. The application owns ADC acquisition, units and conversion coefficients, and selects the applicable value decoder. With filtering disabled, the converted and filtered outputs are equal. With filtering enabled, history starts at zero. Failure in the nested LPF preserves the entire sensor object and its outputs.

SOGI and FLL are independent primitives. FLL consumes external detector values and does not own or execute any SOGI. Applications may connect one or more SOGIs to one FLL. The optional SOGI-FLL convenience object owns one instance of each primitive; applications must not execute its nested state independently.

A composed sample processes current signals, evaluates the detector, adapts frequency, and retunes coefficients for the next sample while preserving history. Each primitive is transactional for its own state. An application requiring a transaction across several objects calculates on candidate copies and commits only if all operations succeed. See [filter composition](filter_composition.md).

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

Sensor conversion is `(input - inputOffset) * scale + correction`. Offset uses input units; correction uses output units and is applied before the optional LPF. Scale uses output units per input unit and may have either sign. Zero scale returns correction without evaluating the offset difference. Configurations must explicitly initialize correction, normally to zero. The application supplies acquisition and units. Integers through magnitude `2^24` are exactly representable by binary32; F64 sensor conversion preserves integers through magnitude `2^53`. Larger values can lose low bits. Both precision APIs preserve state and outputs on invalid input or nonfinite conversion/filter results.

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

Frequency, k, and Ts must be finite and positive, with `f0*Ts < 0.5`. Coefficients must be finite and stable after float rounding; b0 and q0 must remain positive. Input history is shared and each output has its own history. Calculate both outputs before committing either one. Public reinitialization changes frequency and clears histories. The public `updateSogiFrequencyF32` function updates frequency and coefficients while preserving all histories; failed updates preserve the entire object.

## Independent FLL

`f32FllState` contains frequency configuration, a bounded angular-frequency integrator, and the last Hz estimate. It has no SOGI, axis-count, or filter-gain dependency. `stepFllF32` accepts finite `errorProductPu2` and finite nonnegative `signalPowerPu2`. Gamma uses rad/s²/pu²:

```text
omegaCandidate = omega - gamma * errorProductPu2 * Ts
omega = limit(omegaCandidate, 2*pi*minHz, 2*pi*maxHz)
nextHz = limit(omega/(2*pi), minHz, maxHz)
```

For lagging SOGI quadrature, the application forms `errorProductPu2=(input-inPhase)*quadrature` and `signalPowerPu2=inPhase²+quadrature²`. The [TI FLL equations](https://software-dl.ti.com/C2000/c2000_apps_public_sw/c2000ware_sdk/digitalpowersdk/5_03_00_00/html_guide/spll__1ph__sogi__fll_8h_source.html) provide the single-channel adaptation reference. This library uses its own prewarped SOGI and does not claim TI implementation equivalence.

Multiple axes can supply weighted sums of detector products and powers using the same nonnegative weights. The two-axis example uses the mean. The application owns detector polarity, input normalization, weighting, and destination-filter updates. Positive detector error decreases frequency. This interface does not normalize by signal power, so adaptation speed remains amplitude dependent.

All FLL configuration fields must be finite; `0 < minHz <= initialHz <= maxHz < 1/(2*Ts)`, with positive gamma, Ts, and minimum amplitude. Angular-frequency limits must be representable. The angular integrator itself is bounded, and reported Hz is bounded against conversion rounding. Init and reset restore the configured initial frequency; reset does not touch external filters.

Adapt only if `signalPowerPu2 >= minAmplitude²`; otherwise retain the frequency exactly. Invalid detector values are rejected even during low-signal hold. A numeric failure preserves the FLL and its output. Detector arithmetic in a surrounding composition must also be checked before calling FLL. The output is frequency and an adaptation flag, not PLL phase or lock detection.

## SOGI-FLL composition

The optional `f32SogiFllState` owns independent SOGI and FLL instances. Current SOGI coefficients process the current sample, then the composition forms the single-channel detector inputs. Successful adaptation retunes SOGI for the next sample without clearing history. During low-signal hold, filtering continues. This filtered-amplitude rule is not an immediate input-loss protection mechanism.

Signal processing, detector calculation, frequency adaptation, and coefficient update form one transaction. Any failure preserves the entire state and output. Reset restores the configured initial frequency and clears all histories. A configured frequency range can contain frequencies unrepresentable by the float filter; encountering one during retuning returns a numeric error and cancels the complete transaction.

Basic SOGI DC sensitivity remains. Low amplitudes reduce convergence speed and float updates may become too small to advance the integrator. See [measured results](validation.md#fll-tracking). A two-axis application can compose two SOGIs with the same independent FLL using the same transaction pattern; it does not require the single-channel convenience object.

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

## Bilinear first-order and all-pass filters

`initLowpassFirstOrderF32`, `initHighpassFirstOrderF32` and `initAllpassFirstOrderF32`
use a separate first-order state. They do not change the exponential `initLpf1F32` contract.
For `t = tan(pi*fc*Ts)`, the denominator is `1+a1*z^-1`, with `a1=(t-1)/(t+1)`.
The numerator is `[t/(1+t), t/(1+t)]` for LPF, `[1/(1+t), -1/(1+t)]` for HPF,
and `[a1, 1]` for APF. Processing subtracts `a1*y[n-1]`.

Cutoff and sample period must be finite and positive, with cutoff below Nyquist.
Stored coefficients must be finite and `abs(a1)<1`; unrepresentable stable poles return a
numeric error. Initialization/reset clears histories. `seedFirstOrderF32` sets finite previous
input/output values without changing coefficients. Failed initialization, seeding or processing
preserves the complete state and output.

`initAllpassBiquadF32` uses the shared biquad denominator and numerator `[a2,a1,1]`.
Both APFs have unit magnitude and frequency-dependent phase. Quarter-sample-rate APF1 is a
one-sample delay; APF2 at that frequency with Q=0.5 is a two-sample delay. Independent
analog-response tests cover DC, cutoff, intermediate frequencies and Nyquist, checking signed
sample outputs after settling with a 5e-6 absolute F32 budget.

## Band edges and custom biquads

`initBandpassEdgesF32` and `initBandstopEdgesF32` accept ordered positive half-power edges
below Nyquist. With `l=tan(pi*lower*Ts)`, `u=tan(pi*upper*Ts)`, `p=l*u`, `w=u-l`, and
`d=1+w+p`, the denominator coefficients are `a1=2*(p-1)/d`, `a2=(1-w+p)/d`.
BPF numerator is `[w/d,0,-w/d]`; band-stop numerator is `[(1+p)/d,a1,(1+p)/d]`.
The digital center is `atan(sqrt(p))/(pi*Ts)`. Both edges have magnitude `1/sqrt(2)`;
BPF center gain is one and band-stop center gain is zero. Center/Q constructors remain available.

`initBiquadCoefficientsF32` accepts explicit normalized finite coefficients and clears histories.
`updateBiquadCoefficientsF32` preserves every history sample. Both reject a denominator failing
the stored-coefficient stability checks with `CONTROL_NUMERIC_ERROR`; nonfinite coefficients
are invalid arguments. `seedBiquadF32` supplies all four finite history values. Coefficient
updates and seeding use separate input storage and preserve the entire state on failure.

## Filter precision

Every filter API above has an `F64` counterpart with `f64` state/configuration types and
`double` scalar arguments when `PELIB_ENABLE_F64=1`. This includes exponential LPF1,
first-order LPF/HPF/APF, all five biquad presets, edge-based BPF/BSF, custom coefficients
and histories, independent SOGI/FLL and the optional SOGI-FLL composition. The equations,
units, initialization, reset and transactional error contracts are shared. F64 FLL compares
`sqrt(signalPowerPu2)` with the amplitude threshold to avoid overflow or underflow in its square.

F64 uses binary64 storage and arithmetic. No higher internal precision or universal tolerance
is promised. Designs whose stored poles cannot be represented as strictly stable are rejected.
Filter initialization requires the caller to check its return status in either precision.

## Sensor offset calibration

`f32SensorOffsetState` and `f64SensorOffsetState` are separate from measurement channels.
Initialization seeds both histories of a bilinear first-order LPF to the finite initial raw
offset and loads the unsigned sample count. Each successful active step consumes exactly
one sample. At zero remaining samples, the estimate is held exactly; input must still be
finite. A zero configured count starts complete. Filter settings are validated even then.
Reset restores the configured initial estimate and count. Errors preserve state, count and output.

The application applies an estimate with `setSensorOffsetF32/F64`. This changes only the
raw offset in the measurement configuration, preserving the current measurement LPF history,
scale and correction. Acquisition and the decision to start or apply calibration are external.

## NTC and ADC values

`computeNtcResistanceF32/F64` models a positive series resistor from supply to the divider
node and an NTC from that node to ground: `Rntc = Rseries*V/(Vsupply-V)`. Supply and
resistance must be finite and positive, with `0<V<Vsupply`. Scaled binary64 arithmetic
avoids overflowing the numerator when the resistance is representable. A nonpositive or
unrepresentable result is a numeric error. `convertNtcF32/F64` uses the same divider and
`1/T = 1/(TrefC+273.15) + (log(Rntc)-log(Rnom))/beta`, returning Celsius. Nominal
resistance and beta must be finite and positive; reference temperature must be finite and
above absolute zero. Nonpositive inverse temperature and nonfinite results are rejected.
F32 temperature conversion uses binary64 intermediate resistance without storing it in F32.
Both APIs preserve output on failure. Measurement filtering and calibration compose externally.

`decodeAdc18` accepts only bits 17..0 of a two's-complement code and returns an `int32_t`
in `[-131072,131071]`. `decodeAdc18Serial` accepts high then low 10-bit receive words,
combines them, discards the two trailing padding bits and decodes the remaining 18 bits.
Bits above bit 9 in either receive word are invalid; padding bits may have either value.
Word acquisition, channel order, readiness, pin timing and SPI errors belong to the application.
The decoder uses explicit masks/shifts and does not depend on compiler bit-field layout.

Controller declarations are provided by `pelib/pelib_pid.h`; simple PI keeps its documented configuration and update equations.

## Independent controller terms

`computePTermF32/F64` is stateless and computes a finite signed gain times error. Integral
terms implement `I += Ki*Ts*error` with independently configured finite ordered bounds.
Initialization/reset selects zero clamped to those bounds, including bounds excluding zero.
`seedITermF32/F64` accepts only finite in-range seeds. Numerical overflow is an error
before saturation, preserving the state and result.

Derivative terms implement `Kd*(input-previous)/Ts`; `Kd` is a physical derivative gain
and `Ts` is mandatory and positive. To express a per-sample difference gain, multiply it
by Ts when configuring Kd. The input may be error or negative measurement. Optional
exponential low-pass filtering uses `pelib_filter`; disabled filter cutoff is ignored.
Initialization/reset clears the previous input and filter history; `seedDTermF32/F64`
sets a finite previous input and clears filter history, avoiding the initial derivative kick.
Zero Kd yields a zero unfiltered derivative while updating previous input. Signed and zero
gains are supported. Every failed term call preserves its state and separate output storage.

## Full controller compositions

`f32PCtrlState`, `f32PiCtrlState`, `f32PdCtrlState` and `f32PidCtrlState` compose the
applicable independent terms; each has an F64 counterpart. P/PI take an error, gain and
correction at each step. PD/PID additionally take a separate derivative input. Output is
`gain*(P+I+D)+correction`, followed by optional finite ordered output bounds; terms absent
from a controller contribute zero. Equal output bounds are valid, and bounds may exclude
zero. Disabled output-bound values are ignored. Choose term sample periods consistently
with the calling schedule. Term states belong to the controller and must not be stepped
separately while it is in use.

`CONTROL_INTEGRAL_CLAMP` always retains the bounded integral update.
`CONTROL_INTEGRAL_CONDITIONAL` rejects an integral update only if the provisional final
output exceeds an enabled bound and `gain*(newI-oldI)` pushes farther into that saturation.
It uses the actual integral change after integral clamping, supporting negative Ki and gain.
It allows changes that recover from saturation. With output limiting disabled, both policies
retain the bounded integral update.

Zero gain selects correction before output limiting; valid term histories still advance.
Nonfinite term results are errors even when the gain is zero. Initialization/reset restores
applicable term defaults. PI/PID seeding validates the integral; PD/PID seeding sets previous
derivative input and clears its LPF history. Every full operation is transactional, including
a late derivative, sum, output-effect or output-limit failure.

The simple `f32PiState` API retains its nonnegative gains and zero-containing output-bound
contract; `f64PiState` provides the same simple contract in binary64.

## One-sided limits and wrapping

`limitUpperF32/F64` and `limitLowerF32/F64` accept finite input and one finite inclusive
bound. `wrapF32/F64` requires finite endpoints with `lower<upper` and a positive width
representable in the selected precision. Its result belongs to `[lower,upper)` after any
number of turns. Input already in range is preserved exactly; the upper endpoint maps
to lower. Separate modulo reductions avoid overflowing `input-lower`. If rounding lands
on the exclusive upper endpoint, return lower. This operation is wrapping, not saturation.
All functions reject nonfinite arguments and preserve output on error.

## Mapping, quantization and constants

`pelib_util.h/.c` provides `mapI16/I32/U16/U32/F32/F64`. Endpoint pairs define
`out = outputStart + (input-inputStart)*(outputEnd-outputStart)/(inputEnd-inputStart)`.
Input endpoints must differ; either pair may be reversed. Equal output endpoints produce a
constant. Inputs outside the interval extrapolate. Integer functions truncate the complete
affine result toward zero, then reject values outside the destination type. Unsigned-magnitude
products and quotient/remainder arithmetic preserve all 32-bit endpoint bits without signed
64-bit multiplication overflow. Real maps require finite arguments, use binary64 intermediates
and explicit fused multiply-add. When the intermediate ratio is subnormal or rounds to zero,
the span product uses separate binary mantissas and exponents to preserve representable
results. Nonfinite intermediate ratios or results are rejected.

`quantizeI64ToU32`, `quantizeU64ToU32`, `quantizeF32ToU32` and `quantizeF64ToU32`
saturate to ordered input bounds, map to `[0,maxCode]` and truncate toward zero. A zero
maxCode is valid. The integer paths preserve all 64 input bits; modular division avoids a
96-bit product and requires no floating conversion or compiler-specific integer extension.
Real quantization uses binary64 intermediates and validates nonfinite inputs. The original
16/32-bit sample kinds widen exactly to the corresponding signed/unsigned 64-bit operation.
Applications supply typed values instead of an unchecked data-type tag and void pointer.

`CONTROL_*_F32` and optional `CONTROL_*_F64` constants cover pi multiples, roots, rational
coefficients, RPM-to-rad/s and the specified degree angles. Generic true/false and hardware
set/clear macros are not global aliases; use standard `<stdbool.h>` values or an explicit
application state. The source inventory records every mathematical constant replacement.

`test_util` checks all 16,807 small signed/unsigned mapping tuples (excluding equal input
endpoints), full-width boundaries, 512 Python arbitrary-precision mapping references and
256 exact unsigned-64 quantization references. Near-limit code sweeps retain one-code
resolution where conversion through binary64 would lose input bits. Reference fixtures
reproduce with `python3 tools/generate_util_reference.py`.

`f64RampConfig` and `f64RampState` provide the asymmetric rate limiter in binary64.
`initRampF64`, `stepRampF64` and `resetRampF64` share the F32 units, zero-history reset,
nonnegative-rate/positive-period validation and atomic numeric-error contract.

## Line frames and reusable rotations

`f32Line`/`f64Line` store `ab=a-b`, `bc=b-c`, `ca=c-a`. Phase-to-line conversion
removes common mode. Inverting a line triple returns zero common mode and requires
`abs(ab/scale + bc/scale + ca/scale) <= 8*epsilon`, where scale is the largest absolute
line value and epsilon belongs to the selected storage precision; the all-zero triple is valid.
Two-line conversion takes ab and bc, reconstructs the zero-common-mode phases or stationary
axes directly, and does not require storage for ca. Unrepresentable results preserve output.

Planar magnitude is `hypot(alpha,beta)` or `hypot(d,q)`. Normalization divides every frame
component, including zero sequence, by that planar magnitude. It rejects a zero plane.
Scaled evaluation can normalize a finite vector even when its magnitude exceeds the storage
range. Zero sequence is scaled before magnitude reduction to retain subnormal precision;
if that ratio overflows, magnitude reduction precedes scaling instead. An unrepresentable
normalized zero component still fails without replacing the output.

`parkSinCosF32/F64` and `inverseParkSinCosF32/F64` accept a reusable finite `f32SinCos`/
`f64SinCos` pair. The matrix pair is a pure rotation and its inverse when the pair has unit
norm. Arbitrary finite coefficient pairs are accepted as linear transformations. Zero sequence
passes through unchanged. `parkNegativeF32/F64` rotates by plus theta and its inverse by
minus theta, sharing the positive-sequence angle reference.

`decoupleRotatingF32/F64` subtracts an externally supplied opposite-frame plane rotated
by minus `relativeAngle=targetAngle-sourceAngle`. Use +2*theta for the positive frame and
-2*theta for the negative frame in a dual synchronous-frame construction. The input zero
sequence is preserved; filtering, history and feedback ordering belong to the composition.
All existing Clarke/Park operations also have F64 counterparts.


## Angles and trigonometry

`f32Angle`/`f64Angle` contain radians and angular speed in rad/s. Zero-value initialization
is valid for angle, phase/line and stationary/rotating values. Initialize a cached sine/cosine
pair to `{0,1}` for a zero-angle rotation, or obtain it from `trigonometricF32/F64`.

`stepAngleF32/F64` advances by `omega*Ts` for finite positive Ts. `compensateAngleF32/F64`
adds independent speed and angle corrections. Both return the angle in `[0,2*pi)`;
`foldAngleHalfRangeF32/F64` folds modulo pi into `[0,pi)` without changing speed.
Use `wrapF32/F64` separately when an application needs another interval. Each addend is
reduced before addition so finite angle sums do not overflow. An unrepresentable speed
sum or speed-times-period product is a numeric error. Reduction uses the stored precision's
pi constant; very large inputs retain only their representable phase information.

`trigonometricF32/F64` uses the C math library's argument reduction. The double-angle
operation computes `2*sin(theta)*cos(theta)` and `cos(theta)^2-sin(theta)^2`, avoiding
an overflowing `2*theta`. It does not reconstruct phase information lost in an input value.
All angle operations preserve outputs on failure and have no hidden state.

## Independent sequence extraction

`extractSequenceF32/F64` accepts alpha/beta SOGI value pairs with lagging quadrature and
returns positive/negative stationary planes. For positive rotation alpha=cos(theta),
beta=sin(theta), the equations are:

```text
alphaPositive = (alphaInPhase - betaQuadrature)/2
betaPositive  = (alphaQuadrature + betaInPhase)/2
alphaNegative = (alphaInPhase + betaQuadrature)/2
betaNegative  = (betaInPhase - alphaQuadrature)/2
```

Both zero-sequence components are zero because two axes contain no common-mode input.
The operation has no filter/tracker state and no frequency adaptation. Scaling operands
by one half before addition avoids intermediate overflow for finite large inputs. Signals
must have matching units and quadrature convention. Pure/mixed rotations and reconstruction
are checked against 640 independently generated rotating-phasor vectors in each precision.
Sequence extraction does not remove SOGI's DC quadrature response.


## Detector-independent PLL

`pelib_pll.h/.c` owns synchronization compositions; all filters remain in `pelib_filter`.
`f32PllConfig`/`f64PllConfig` specifies nominal/minimum/maximum Hz, sample period, signed
Kp/Ki, correction-filter cutoff and initial phase. Minimum frequency is positive, nominal
lies inside the inclusive range, and maximum lies below Nyquist. The corresponding
angular speeds and correction limits must be representable. Kp uses rad/s per detector
unit, and Ki uses rad/s squared per detector unit.

The public full PI controller uses conditional integration with integral and output limits
`2*pi*(minHz-nominalHz)` and `2*pi*(maxHz-nominalHz)`. Its correction passes through the
shared exponential LPF1. Frequency is `nominalHz + filteredCorrection/(2*pi)`, bounded to
the configured range. Reset clears both histories and restores nominal frequency and the
wrapped initial angle. No nominal frequency or cutoff is embedded in the implementation.

The phase stored at entry corresponds to the current input sample. `stepPllF32/F64`
returns the phase advanced by the estimated frequency times Ts, for the next sample.
`holdPllF32/F64` advances that phase at the last frequency without changing PI or filter
histories. A zero detector error is not equivalent to hold because it can change correction
filter output. Compositions use hold when their amplitude gate is closed. Neither operation
claims phase lock or protection status. Failures preserve the entire state and result.

## SRF and SOGI phase detectors

`f32SrfPllConfig`/`f64SrfPllConfig` adds a positive minimum planar amplitude to basic
loop settings. SRF rotates the current stationary input using the entry phase and supplies
`q/hypot(alpha,beta)` to the basic loop. A magnitude equal to the threshold enables tracking;
below it, `holdPll` advances phase while preserving correction histories. Zero sequence
passes through the detector-frame output and does not affect normalization. An unrepresentable
magnitude or rotated component returns a numeric error, with no state changes.

The SOGI-PLL composition uses in-phase output as alpha and lagging quadrature as beta.
A scalar cosine has zero phase at its positive peak. The SOGI is initialized at the loop's
nominal frequency and retuned through its public API after successful tracking; current
outputs use the entry coefficients. Low-signal decisions use the filtered pair, so after
input loss the gate can remain enabled during SOGI decay. This is signal processing, not
instantaneous loss detection. Reset restores the initial SOGI frequency and phase together.

Both compositions expose current detector signals, next-sample phase/frequency and the
amplitude-gate flag. The flag does not assert lock. A failure after signal filtering, loop
advancement or retuning preserves all participating state and outputs.


## Dual synchronous-frame PLL

DSRF-PLL owns the basic loop and four shared LPF1 histories. Its config reuses the SRF
loop/amplitude settings and adds a sequence-filter cutoff. Current input is rotated by
minus and plus the entry phase. Each frame subtracts the previous filtered opposite
estimate rotated through its relative angle: +2*theta for positive, -2*theta for negative.
Both subtractions use the previous sample's opposite estimate, then all four d/q LPFs
advance. `decoupleRotatingSinCosF32/F64` also exposes this stateless subtraction with
caller-supplied relative-angle sine/cosine; angle-based subtraction remains available.

The detector uses decoupled positive q divided by the updated filtered positive planar
magnitude. Correction runs only when both current input magnitude and filtered positive
magnitude reach the configured threshold. Otherwise the basic loop holds correction and
advances phase; sequence filters continue processing. The normalized transient detector
can exceed unit magnitude because numerator and denominator have different filtering.
PI output/integral limits still constrain frequency correction.

Raw, decoupled and filtered positive/negative d/q values are returned independently.
Their zero components pass through the input common mode, without filtering or influence
on the detector. Reconstruct the two sequence planes using d/q; do not add two copies of
the passed-through common mode. All frames use the entry phase, while loop output is for
the next sample. Reset restores initial phase/frequency and clears all four LPF histories.
Any later controller/filter failure preserves the entire composition and output.

## Modulation and compare counts

`spaceVectorStationaryF32/F64` accepts physical stationary alpha/beta voltages and a finite
positive DC-link voltage. Zero sequence is finite but does not affect the three-wire line
voltages. The rotating entry point first transforms the complete d/q vector using the
supplied angle; vector direction can differ from frame direction. Returned `f32Duty3` /
`f64Duty3` contains normalized A/B/C duties and a saturation flag.

Symmetric SVPWM is evaluated through its equivalent phase min/max common mode. With
zero-common-mode phase voltages vA/vB/vC, let span=max(v)-min(v), offset=-(max(v)+min(v))/2.
For span<=Vdc, duty=0.5+(v+offset)/Vdc. Otherwise all requested phase voltages use the single
factor Vdc/span before computing duties. This is the same normalization of both active
vector dwells by their original sum. It preserves requested vector direction in overmodulation.
Zero input produces three 0.5 duties. The full-cycle linear range is planar amplitude
A<=Vdc/sqrt(3), although the instantaneous hexagon boundary depends on vector angle.

`thirdHarmonicInjectionF32/F64` independently accepts stationary voltage values. For vector
angle phi and magnitude A, its three phase requests are
`A*cos(phi-2*k*pi/3) - (A/6)*cos(3*phi)`, k=0,1,2. The third harmonic is common to all phases
and cancels from line voltages. The implementation evaluates that common mode algebraically
from scaled alpha/beta without requiring an angle or overflowing squared physical values.
If any phase exceeds Vdc/2 in magnitude, one radial scale brings the largest absolute phase
to Vdc/2. The full-cycle linear range is again A<=Vdc/sqrt(3). This is sinusoidal third-harmonic
injection; it is distinct from SVPWM's min/max common mode. Both outputs stay within [0,1].
A set saturation flag means radial scaling occurred, not an error.

`dutyToCompareF32/F64` converts one finite duty and a nonzero unsigned 32-bit period count
to an unsigned compare count. Duty is saturated to [0,1], multiplication uses binary64,
and rounding chooses the nearest count with half-count ties upward. Zero and unity map
exactly to zero and period, including UINT32_MAX. The period is an abstract full-scale
compare count, not a register encoding; counter direction, register offsets and polarity
belong to the application. Invalid inputs preserve outputs before any integer conversion.

## Runtime PI limits

`updatePiCtrlLimitsF32/F64` atomically replaces integral and final-output limits without
changing gains, period or integration policy. The current integral is retained inside an
expanded range and clamped when the range shrinks. Reset uses the updated bounds and
starts at zero clamped into them. Output limiting remains independently enabled/disabled.
Converter code uses this public operation when voltage-dependent limits change; application
code must not modify nested controller state directly.
